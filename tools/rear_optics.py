"""S1.1 rear-light experiment, stationary at s=10 m. No chassis command publisher."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
VIEWS = ('front', 'L_wall', 'L_arch', 'R_wall', 'R_arch', 'rear')
MODES = {
    'front_only': ('off', 'off'),
    'four_white': ('white', 'white'),
    'rear_ir': ('ir', 'ir'),
    'upper_ir': ('ir', 'off'),
    'lower_ir': ('off', 'ir'),
    'front_only_repeat': ('off', 'off'),
}
TOPICS = {'fixed':'/s1/camera/image', 'ptz':'/s1/inspection/image',
          'upper':'/s1/rear/upper/image', 'lower':'/s1/rear/lower/image'}


def stamp_ns(t):
    return t.sec*1_000_000_000+t.nanosec


def nearest(history, ns):
    return min(history, key=lambda entry: abs(entry[0]-ns)) if history else None


def save_json(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False)+'\n')


def gray_image(path):
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise OSError(path)
    return image


def stats(values):
    if not values.size:
        return {'pixels':0}
    quantiles = np.percentile(values, [5,25,50,75,95])
    return dict(pixels=int(values.size), mean=float(values.mean()),
                **{f'p{p}':float(x) for p,x in zip([5,25,50,75,95],quantiles)},
                under_16_fraction=float(np.mean(values<16)),
                at_least_32_fraction=float(np.mean(values>=32)),
                at_least_64_fraction=float(np.mean(values>=64)),
                over_245_fraction=float(np.mean(values>245)))


def diff_stats(candidate, baseline, mask=None):
    a,b = (candidate,baseline) if mask is None else (candidate[mask],baseline[mask])
    if not a.size:
        return {'pixels':0}
    d = a.astype(np.float32)-b.astype(np.float32)
    return dict(pixels=int(d.size),mean_signed_dn=float(d.mean()),mean_abs_dn=float(abs(d).mean()),
                median_signed_dn=float(np.median(d)),p95_abs_dn=float(np.percentile(abs(d),95)),
                brighter_over_4_dn_fraction=float(np.mean(d>4)),abs_over_4_dn_fraction=float(np.mean(abs(d)>4)),
                gained_32_dn_coverage_fraction=float(np.mean(a>=32)-np.mean(b>=32)))


def noise_limited(change,repeat):
    return (change['mean_abs_dn']<=repeat['mean_abs_dn']+1. and
            change['abs_over_4_dn_fraction']<=repeat['abs_over_4_dn_fraction']+.015)


def rotation(q):
    x,y,z,w=q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def quat_delta_deg(a,b):
    cosine=abs(float(np.dot(a,b)))/(np.linalg.norm(a)*np.linalg.norm(b))
    return math.degrees(2*math.acos(min(1.,cosine)))


def surface_mask(capture, resolved, view, shape):
    """Pixels looking at the named analytic wall/arch, excluding floor, portal and branch union."""
    side = 1 if view.startswith('L') else -1
    scene, inspection = resolved['scene'], resolved['inspection']
    height,width=shape
    fy=fx=width/(2*math.tan(inspection['camera']['horizontal_fov']/2))
    v,u=np.mgrid[:height,:width]
    rays=np.stack([np.ones_like(u),-(u-(width-1)/2)/fx,-(v-(height-1)/2)/fy],axis=-1)
    yaw,pitch=capture['joints']['yaw_pitch_rad']
    cp,sp,cy,sy=math.cos(pitch),math.sin(pitch),math.cos(yaw),math.sin(yaw)
    Ry=np.array([[cy,-sy,0],[sy,cy,0],[0,0,1.]])
    Rp=np.array([[cp,0,-sp],[0,1,0],[sp,0,cp]])
    pose=capture['eval_pose']
    R=rotation(pose['quaternion_xyzw'])
    origin=np.asarray(pose['xyz'])+R@(np.asarray(inspection['yaw_origin'])+
           Ry@(np.asarray(inspection['pitch_origin'])+Rp@inspection['camera_offset']))
    direction=rays@(R@Ry@Rp).T
    gx,gy,gz=origin
    dz=direction[:,:,2]-scene['grade']*direction[:,:,0]
    z0=gz-scene['grade']*gx
    dy=direction[:,:,1]
    half=scene['width']/2
    with np.errstate(divide='ignore', invalid='ignore'):
        lateral=(side*half-gy)/dy
        hit_z=z0+lateral*dz
        is_wall=(lateral>0)&(hit_z>scene['water_depth'])&(hit_z<=1.)
        aa=dy*dy+dz*dz
        bb=gy*dy+(z0-1)*dz
        cc=gy*gy+(z0-1)**2-half*half
        roof=(-bb+np.sqrt(np.maximum(0,bb*bb-aa*cc)))/aa
        hit_y=gy+roof*dy
        is_roof=(bb*bb>=aa*cc)&(roof>0)&(z0+roof*dz>=1.)&(side*hit_y>=0.)
    target_wall=view.endswith('wall')
    mask=is_wall if target_wall else is_roof
    d=lateral if target_wall else roof
    xx=gx+d*direction[:,:,0]
    mask &= (xx>0)&(xx<scene['length'])
    for b in scene['branches']:
        if b['side']==side:
            mask &= abs(xx-b['x'])>b['width']/2+.1
    # Keep the central field; near-image margins can see housings and complex side surfaces.
    mask &= (u>=width*.18)&(u<width*.82)&(v>=height*.18)&(v<height*.82)
    return mask


def sheet(out, name, rows, columns, cells):
    tw,th=224,146
    margin=110
    canvas=np.full((30+len(rows)*(th+2),margin+len(columns)*(tw+2),3),28,np.uint8)
    def label(text,x,y):
        cv2.putText(canvas,text,(x,y),cv2.FONT_HERSHEY_SIMPLEX,.51,(234,234,234),1,cv2.LINE_AA)
    for col,title in enumerate(columns):
        label(title,margin+col*(tw+2)+3,21)
    for i,row in enumerate(rows):
        label(row,3,30+i*(th+2)+th//2)
        for j,col in enumerate(columns):
            img=cv2.imread(str(out/cells[(row,col)]))
            if img is None:
                raise OSError(cells[(row,col)])
            h,w=img.shape[:2]
            k=min(tw/w,th/h)
            tile=cv2.resize(img,(round(w*k),round(h*k)),interpolation=cv2.INTER_AREA)
            y=30+i*(th+2)+(th-tile.shape[0])//2
            x=margin+j*(tw+2)+(tw-tile.shape[1])//2
            canvas[y:y+tile.shape[0],x:x+tile.shape[1]]=tile
    if not cv2.imwrite(str(out/name),canvas):
        raise OSError(out/name)


def compare(out, captures, resolved):
    by_key={(c['view'],c['mode']):c for c in captures}
    result={'by_view':{},'direct_target_surface':{},'individual_rear_modes':{}}
    for view in VIEWS:
        by_mode={m:by_key[(view,m)] for m in ('front_only','four_white','rear_ir','front_only_repeat')}
        view_metrics={}
        for cam in TOPICS:
            images={m:gray_image(out/c['images'][cam]['file']) for m,c in by_mode.items()}
            off=images['front_only']
            repeat=diff_stats(images['front_only_repeat'],off)
            ir=diff_stats(images['rear_ir'],off)
            visible=diff_stats(images['four_white'],off)
            readings=dict(white_minus_front_only=visible,ir_minus_front_only=ir,off_repeat=repeat)
            if cam in ('fixed','ptz'):
                # Includes temporal water ripple and readout noise in the same pose.
                readings['visible_ir_isolation_pass']=noise_limited(ir,repeat)
            view_metrics[cam]=readings
            if cam=='ptz' and '_' in view:
                mask=surface_mask(by_mode['front_only'],resolved,view,off.shape)
                for m in ('four_white','rear_ir','front_only_repeat'):
                    mask &=surface_mask(by_mode[m],resolved,view,off.shape)
                result['direct_target_surface'][view]=dict(
                    mask='intersection of projected target-side wall or half-arch in central 64% field across captures',
                    mask_image_fraction=float(mask.mean()),
                    front_only=stats(off[mask]),four_white=stats(images['four_white'][mask]),
                    white_minus_front_only=diff_stats(images['four_white'],off,mask),
                    ir_minus_front_only=diff_stats(images['rear_ir'],off,mask))
        result['by_view'][view]=view_metrics
    for m in ('upper_ir','lower_ir'):
        c=by_key[('rear',m)]
        result['individual_rear_modes'][m]={}
        for cam in TOPICS:
            img=gray_image(out/c['images'][cam]['file'])
            dark=gray_image(out/by_key[('rear','front_only')]['images'][cam]['file'])
            delta=diff_stats(img,dark)
            repeat=result['by_view']['rear'][cam]['off_repeat']
            active=m==cam+'_ir'
            encoding=c['images'][cam]['encoding']
            effect=(delta['mean_signed_dn']>max(1.5,repeat['mean_abs_dn']) and
                    delta['brighter_over_4_dn_fraction']>.02) if active else noise_limited(delta,repeat)
            result['individual_rear_modes'][m][cam]=dict(encoding=encoding,active_ir_channel=active,
                difference=delta,expected_response=effect and encoding==('mono8' if active else 'rgb8'))
    result['visible_ir_isolation_pass']=all(result['by_view'][v][c]['visible_ir_isolation_pass']
                                            for v in VIEWS for c in ('fixed','ptz'))
    result['independent_channels_pass']=all(c['expected_response'] for mode in
            result['individual_rear_modes'].values() for c in mode.values())
    result['ir_active_criterion']='active mono8 rear port must gain >1.5 DN and above mean repeat variation with >2% pixels brighter by >4 DN; off peers must stay within the repeat-frame criterion'
    result['ir_check_criterion']='mean absolute IR/off difference <= off/off repeat + 1 DN; absolute pixel change >4 DN fraction <= repeat + 1.5 percentage points'
    modes=('front_only','four_white','rear_ir')
    sheet(out,'PTZ_views.png',VIEWS,modes,{(v,m):by_key[v,m]['images']['ptz']['file'] for v in VIEWS for m in modes})
    rear_modes=(*modes,'upper_ir','lower_ir')
    sheet(out,'rear_cameras.png',tuple(TOPICS),rear_modes,
          {(c,m):by_key['rear',m]['images'][c]['file'] for c in TOPICS for m in rear_modes})
    return result


class Station:
    def __init__(self, out, resolved):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import Vector3
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Image, JointState
        from std_msgs.msg import Bool, String

        self.out=out
        self.resolved=resolved
        self.node=rclpy.create_node('s11_stationary_rear_optics')
        self.rclpy=rclpy
        self.msg_types=Bool,String,Vector3
        qos=QoSProfile(depth=3,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.frames={cam:deque(maxlen=18) for cam in TOPICS}
        self.status={cam:deque(maxlen=100) for cam in ('upper','lower')}
        self.angles=deque(maxlen=200)
        self.front=deque(maxlen=100)
        self.front_times=[]
        self.front_false_times=[]
        self.eval_poses=deque(maxlen=500)
        self.mode_cmd={}
        self.clock=0
        self.captures=[]
        self.report={'completed':False,'captures':self.captures,'main_chainage_requested_m':10.,
                     'chassis_command_publisher':False,'continuous_localization_status':None,
                     'intensity_basis':'raw delivered 8-bit luma; native RGB or synthetic rear mono8 IR; no exposure normalization'}
        self.node.create_subscription(Clock,'/clock',lambda m:setattr(self,'clock',stamp_ns(m.clock)),qos)
        def front_state(msg):
            if not msg.data and self.clock:
                self.front_false_times.append(self.clock)
            if self.clock:
                self.front_times.append(self.clock)
            self.front.append((self.clock,bool(msg.data)))
        self.node.create_subscription(Bool,'/s1/headlights/state',front_state,10)
        self.front_cmd=self.node.create_publisher(Bool,'/s1/headlights/enable',1)
        self.ptz_cmd=self.node.create_publisher(Vector3,'/s1/inspection/command',1)
        for cam,topic in TOPICS.items():
            self.node.create_subscription(Image,topic,lambda m,c=cam:
                self.frames[c].append((stamp_ns(m.header.stamp),m)),qos)
        for cam in ('upper','lower'):
            topic='/s1/rear/'+cam
            self.mode_cmd[cam]=self.node.create_publisher(String,topic+'/mode_cmd',1)
            self.node.create_subscription(DiagnosticArray,topic+'/status',lambda m,c=cam:self.on_status(c,m),10)
        self.node.create_subscription(JointState,'/s1/inspection/joint_states',self.on_joints,20)
        # Stored only for retrospective stationarity/field-of-view scoring; no chassis input publisher.
        self.node.create_subscription(Odometry,'/s1/eval/truth',self.on_truth,qos)

    def on_joints(self,msg):
        if 'ptz_yaw' in msg.name and 'ptz_pitch' in msg.name:
            self.angles.append((stamp_ns(msg.header.stamp),msg.position[msg.name.index('ptz_yaw')],
                                msg.position[msg.name.index('ptz_pitch')]))

    def on_truth(self,msg):
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        self.eval_poses.append((stamp_ns(msg.header.stamp),[p.x,p.y,p.z],[q.x,q.y,q.z,q.w]))

    def on_status(self,cam,msg):
        for st in msg.status:
            if st.name=='rear_'+cam:
                values={p.key:p.value for p in st.values}
                self.status[cam].append((stamp_ns(msg.header.stamp),values))

    def spin(self,deadline):
        if time.monotonic()>deadline:
            raise TimeoutError('wall-clock deadline')
        self.rclpy.spin_once(self.node,timeout_sec=.025)

    def command(self,angles,modes):
        Bool,String,Vector3=self.msg_types
        self.front_cmd.publish(Bool(data=True))
        for cam,mode in zip(('upper','lower'),modes):
            self.mode_cmd[cam].publish(String(data=mode))
        self.ptz_cmd.publish(Vector3(x=float(angles[0]),y=float(angles[1])))

    def ready(self):
        return (self.clock and self.angles and self.front and all(self.status.values())
                and all(self.frames.values()) and self.ptz_cmd.get_subscription_count()
                and all(pub.get_subscription_count() for pub in self.mode_cmd.values()))

    def group(self,angles,modes,since,skew_ns):
        # Search latest complete sensor bursts, including older ones awaiting slower DDS topics.
        for ref,_ in reversed(self.frames['ptz']):
            if ref<since:
                break
            frames={c:nearest(h,ref) for c,h in self.frames.items()}
            stamps=[s for s,_ in frames.values()]
            if min(stamps)<since or max(stamps)-min(stamps)>skew_ns:
                continue
            if any(frames[c][1].encoding!=('mono8' if mode=='ir' else 'rgb8')
                   for c,mode in zip(('upper','lower'),modes)):
                continue
            if any(frames[c][1].encoding!='rgb8' for c in ('fixed','ptz')):
                raise ValueError('visible camera changed encoding')
            # Require a history window before each frame with the expected actual lamp and joint state.
            lo,hi=min(stamps)-350_000_000,max(stamps)+40_000_000
            angle_rows=[r for r in self.angles if lo<=r[0]<=hi]
            if (len(angle_rows)<3 or angle_rows[0][0]>lo+110_000_000 or angle_rows[-1][0]<ref-100_000_000
                    or any(abs(math.remainder(r[1]-angles[0],2*math.pi))>.02 or abs(r[2]-angles[1])>.02
                           for r in angle_rows)):
                continue
            fronts=[r for r in self.front if lo<=r[0]<=hi]
            if not fronts or not all(v for _,v in fronts) or min(abs(t-ref) for t,_ in fronts)>180_000_000:
                continue
            states={}
            for cam,mode in zip(('upper','lower'),modes):
                rows=[r for r in self.status[cam] if lo<=r[0]<=hi]
                if (not rows or rows[0][0]>lo+175_000_000 or rows[-1][0]<ref-155_000_000 or
                    any(v.get('mode')!=mode or str(v.get('white_light_on')).lower() !=
                        ('true' if mode=='white' else 'false') for _,v in rows)):
                    break
                ts,vals=nearest(rows,ref)
                states[cam]={'sim_stamp_ns':ts,'values':vals}
            if len(states)!=2:
                continue
            return frames,ref,nearest(angle_rows,ref),states,nearest(fronts,ref)
        return None

    def capture(self,view,mode,angles,group):
        frames,t,j,states,front=group
        pose=nearest(self.eval_poses,t)
        if not pose or abs(pose[0]-t)>120_000_000:
            raise RuntimeError('no evaluation pose near image time for retrospective stationarity score')
        record=dict(view=view,mode=mode,reference_sim_ns=t,requested_angles_rad=list(angles),
                    physical_side=view[0] if '_' in view else None,joints=dict(sim_stamp_ns=j[0],yaw_pitch_rad=list(j[1:])),
                    applied_rear_modes=states,front_feedback=dict(enabled=front[1],clock_at_receipt_ns=front[0]),
                    eval_pose=dict(sim_stamp_ns=pose[0],xyz=pose[1],quaternion_xyzw=pose[2]),images={})
        for cam,(ts,msg) in frames.items():
            raw=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)
            if msg.encoding=='mono8':
                pixels=raw[:,:msg.width]
                gray=pixels
            else:
                rgb=raw[:,:msg.width*3].reshape(msg.height,msg.width,3)
                pixels=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
                gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
            file='frames/'+view+'_'+mode+'_'+cam+'.png'
            if not cv2.imwrite(str(self.out/file),pixels):
                raise OSError(file)
            record['images'][cam]=dict(file=file,topic=TOPICS[cam],frame_id=msg.header.frame_id,
                sim_stamp_ns=ts,encoding=msg.encoding,width=msg.width,height=msg.height,luma_dn=stats(gray))
        times=[v[0] for v in frames.values()]
        record['frame_span_ms']=(max(times)-min(times))/1e6
        self.captures.append(record)
        save_json(self.out/'report.json',self.report)
        print(view,mode,'sim_ns=',t,'span_ms=',record['frame_span_ms'],flush=True)

    def run(self,wall_cap,max_skew_ms):
        from inspection_model import ptz_target

        deadline=time.monotonic()+wall_cap
        settings=json.loads((ROOT/'config/inspection.json').read_text())
        scene=self.resolved['scene']
        x,y,_,yaw=scene['spawn']
        pose=(x,y,yaw)
        startup=min(deadline,time.monotonic()+70)
        while not self.ready():
            try:
                self.spin(startup)
            except TimeoutError as exc:
                raise TimeoutError(f'startup: frame counts={ {c:len(v) for c,v in self.frames.items()} }, '
                    f'joints={len(self.angles)}, front={len(self.front)}, rear status='
                    f'{ {c:len(v) for c,v in self.status.items()} }') from exc
        self.report['startup_applied_modes']={k:v[-1][1] for k,v in self.status.items()}
        self.report['front_state_at_start']=self.front[-1][1]
        self.report['run_start_ns']=self.clock
        for view in VIEWS:
            angles=ptz_target(view,pose,scene,settings)
            modes=['front_only','four_white','rear_ir']
            if view=='rear':
                modes.extend(['upper_ir','lower_ir'])
            modes.append('front_only_repeat')
            for mode in modes:
                desired=MODES[mode]
                begin=self.clock
                last_send=-1.
                phase_limit=min(deadline,time.monotonic()+50)
                while True:
                    if time.monotonic()-last_send>=.25:
                        self.command(angles,desired)
                        last_send=time.monotonic()
                    try:
                        self.spin(phase_limit)
                    except TimeoutError as exc:
                        raise TimeoutError(f'{view}/{mode}: last status '
                           f'{ {c:v[-1] if v else None for c,v in self.status.items()} }, '
                           f'joints={self.angles[-1] if self.angles else None}, '
                           f'stamps={ {c:[r[0] for r in list(v)[-4:]] for c,v in self.frames.items()} }') from exc
                    group=self.group(angles,desired,begin+750_000_000,round(max_skew_ms*1e6))
                    if group:
                        self.capture(view,mode,angles,group)
                        break
        self.report['comparison']=compare(self.out,self.captures,self.resolved)
        poses=[np.array(c['eval_pose']['xyz']) for c in self.captures]
        self.report['station_check']=dict(max_horizontal_distance_from_s10_y0_m=max(
            float(np.hypot(p[0]-10,p[1])) for p in poses),
            max_3d_displacement_from_first_capture_m=max(float(np.linalg.norm(p-poses[0])) for p in poses))
        matches={}
        for view in VIEWS:
            rows=[c for c in self.captures if c['view']==view]
            q=rows[0]['eval_pose']['quaternion_xyzw']
            j=rows[0]['joints']['yaw_pitch_rad']
            matches[view]=dict(max_body_angle_delta_deg=max(quat_delta_deg(q,c['eval_pose']['quaternion_xyzw'])
                for c in rows), max_joint_delta_deg=max(math.degrees(abs(math.remainder(a-b,2*math.pi)))
                for c in rows for a,b in zip(j,c['joints']['yaw_pitch_rad'])))
        self.report['station_check']['matched_view_angles']=matches
        self.report['max_capture_skew_ms']=max(c['frame_span_ms'] for c in self.captures)
        self.report['zero_front_state_observations_during_run']=[
            t for t in self.front_false_times if t>=self.report['run_start_ns']]
        first=self.report['run_start_ns']
        end=self.captures[-1]['reference_sim_ns']
        feedback=[t for t in self.front_times if first<=t<=end]
        gap=max(b-a for a,b in zip([first]+feedback,feedback+[end]))/1e6
        self.report['front_feedback_timing']=dict(samples=len(feedback),max_gap_ms=gap,
            basis='headerless applied Bool; simulation /clock observed at DDS receipt')
        self.report['completed']=True
        self.report['comparison_conditions_met']=(self.report['station_check']['max_horizontal_distance_from_s10_y0_m']<.025
            and self.report['station_check']['max_3d_displacement_from_first_capture_m']<.015
            and all(max(angles.values())<1. for angles in matches.values())
            and self.report['front_state_at_start'] and not self.report['zero_front_state_observations_during_run']
            and gap<=350.
            and all(v.get('mode')=='white' for v in self.report['startup_applied_modes'].values()))

    def restore(self):
        end=time.monotonic()+1.0
        while time.monotonic()<end and self.rclpy.ok():
            self.command((0.,0.),MODES['four_white'])
            self.rclpy.spin_once(self.node,timeout_sec=.04)
        self.report['exit_requested']=dict(upper='white',lower='white',front_on=True,ptz_rad=[0.,0.])
        self.report['last_feedback_at_exit']={k:v[-1][1] if v else None for k,v in self.status.items()}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out',type=Path)
    ap.add_argument('--resolved',type=Path,required=True)
    ap.add_argument('--wall-cap',type=float,default=540.)
    ap.add_argument('--max-skew-ms',type=float,default=20.,
                    help='maximum actual four-image intra-capture timestamp spread, milliseconds')
    args=ap.parse_args()
    resolved=json.loads(args.resolved.read_text())
    scene=resolved['scene']
    if (resolved['world']!='real-short' or scene['alignment']!='straight' or
            abs(scene['spawn_s']-10.)>.001 or scene['gate']!='open'):
        ap.error('requires real-short, open gate, straight alignment, --spawn-s 10')
    if not 0<=args.max_skew_ms<=100 or args.wall_cap<=0:
        ap.error('invalid capture timing')
    import rclpy
    args.out.mkdir(parents=True,exist_ok=False)
    (args.out/'frames').mkdir()
    save_json(args.out/'resolved.json',resolved)
    rclpy.init()
    station=Station(args.out,resolved)
    try:
        station.run(args.wall_cap,args.max_skew_ms)
    except (Exception,KeyboardInterrupt) as exc:
        station.report['error']=repr(exc)
        raise
    finally:
        try:
            station.restore()
        finally:
            save_json(args.out/'report.json',station.report)
            station.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__=='__main__':
    main()
