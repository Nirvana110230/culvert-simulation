"""Independent post-run scoring. Never publishes a message or imports the mission controller."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path


def wrap(angle):
    return math.atan2(math.sin(angle),math.cos(angle))


def read_json(path,default=None):
    return json.loads(path.read_text()) if path.exists() else default


def rectangle(p,width,length,heights=(0.,0.)):
    """Project all corners of the actual chassis case; on level ground this is a rectangle."""
    c,s = math.cos(p['yaw']),math.sin(p['yaw'])
    cr,sr=math.cos(p.get('roll',0.)),math.sin(p.get('roll',0.))
    cp,sp=math.cos(p.get('pitch',0.)),math.sin(p.get('pitch',0.))
    corners=set()
    for u in (-length/2,length/2):
        for v in (-width/2,width/2):
            for h in heights:
                bx=cp*u+sp*sr*v+sp*cr*h
                by=cr*v-sr*h
                corners.add((p['x']+c*bx-s*by,p['y']+s*bx+c*by))
    ordered=sorted(corners)
    def half_hull(points):
        hull=[]
        for x,y in points:
            while len(hull)>=2:
                (a,b),(d,e)=hull[-2:]
                if (d-a)*(y-b)-(e-b)*(x-a)>1.e-12:
                    break
                hull.pop()
            hull.append((x,y))
        return hull[:-1]
    return half_hull(ordered)+half_hull(reversed(ordered))


def branch_clearance(p,branch,main_half,width,length,heights=(0.,0.)):
    """Clip the oriented footprint at the mouth before testing the two finite side walls."""
    poly=rectangle(p,width,length,heights)
    side=branch['side']
    depth=lambda q: side*q[1]-main_half
    clipped=[]
    for a,b in zip(poly,poly[1:]+poly[:1]):
        da,db=depth(a),depth(b)
        if da>=0:
            clipped.append(a)
        if da*db<0:
            k=da/(da-db)
            clipped.append((a[0]+k*(b[0]-a[0]),a[1]+k*(b[1]-a[1])))
    if not clipped:
        return None
    x=[q[0] for q in clipped]
    return dict(lower_chainage_wall_m=min(x)-(branch['x']-branch['width']/2),
                higher_chainage_wall_m=branch['x']+branch['width']/2-max(x),
                end_wall_m=branch['length']-max(depth(q) for q in clipped))


def full_contacts(path,start,end):
    rows=[]
    if path.exists():
        with path.open() as f:
            for line in f:
                r=json.loads(line)
                if start<=r['t']<=end:
                    rows.append(r)
    times=[]
    stale=0
    hit_frames=0
    matches={}
    for row in rows:
        states=[s for s in row['statuses'] if s['name']=='robot_external_contacts']
        if not states or any(s['level']!=0 for s in states):
            stale+=1
        else:
            times.append(row['t'])
        pairs=[tuple(p) for s in states for p in s['pairs']]
        hit_frames+=bool(pairs)
        for pair in pairs:
            record=matches.setdefault(pair,dict(own=pair[0],other=pair[1],first_s=row['t'],count=0))
            record['count']+=1
    gaps=[b-a for a,b in zip([start]+times,times+[end])]
    coverage=bool(times) and max(gaps)<=.5 and stale==0
    return dict(published_frames=len(rows),valid_heartbeats=len(times),stale_or_invalid_frames=stale,
                largest_gap_s=max(gaps),evidence_continuous=coverage,contact_frames=hit_frames,
                collision_pairs=list(matches.values()),clear=coverage and not hit_frames)


def light_response(out,photos):
    """Same stationary front look and measured joints, before/off/after. Raw 8-bit luma."""
    import cv2
    import numpy as np
    selected={p['stage']:p for p in photos}
    names=('station_front','station_dark','station_relit')
    if not all(n in selected for n in names):
        return {'observed_both_cameras':False,'reason':'missing front lamp comparison frames'}
    result={}
    for sensor in ('ptz','fixed'):
        frames=[cv2.imread(str(out/selected[n][sensor]['file']),cv2.IMREAD_GRAYSCALE) for n in names]
        if any(frame is None for frame in frames):
            result[sensor]={'observed':False}
            continue
        before,off,after=(v.astype(float) for v in frames)
        on_delta=(before+after)/2.-off
        fraction=float(np.mean(on_delta>4.))
        change=float(np.mean(on_delta))
        repeat=float(np.mean(abs(after-before)))
        result[sensor]=dict(on_before_mean=float(before.mean()),off_mean=float(off.mean()),
                            on_after_mean=float(after.mean()),mean_on_minus_off_dn=change,
                            fraction_brighter_by_4_dn=fraction,on_repeat_mean_abs_difference_dn=repeat,
                            observed=change>max(1.5,repeat) and fraction>.02)
    result['observed_both_cameras']=all(result[s]['observed'] for s in ('ptz','fixed'))
    result['criterion']='stationary front frames, >2% of pixels gain >4 DN and mean on/off contrast exceeds 1.5 DN and repeat-frame difference'
    return result


def evaluate(out):
    inputs=read_json(out/'mission_input.json')
    report=read_json(out/'mission.json')
    scene=inputs['resolved']['scene']
    cfg=inputs['settings']
    robot=inputs['resolved']['robot']
    heights=(robot['height']-robot.get('case_height',robot['height']),robot['height'])
    if (out/'truth.csv').exists():
        with (out/'truth.csv').open() as f:
            truth=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    else:
        truth=[]
    times=[r['t'] for r in truth]
    photos=read_json(out/'photos.json',[])
    phases=report['phases']
    begin=phases[0]['start'] if phases else 0
    end=(phases[-1].get('end',times[-1] if times else begin)) if phases else begin
    relevant=truth[bisect.bisect_left(times,begin):bisect.bisect_right(times,end)]
    gt_t=[r['t'] for r in relevant]
    gaps=[b-a for a,b in zip([begin]+gt_t,gt_t+[end])]
    score=dict(route=inputs['route'],script_completed=report['completed'],error=report['error'],
               sim_elapsed_s=end-begin,truth_samples=len(relevant),max_truth_gap_s=max(gaps),
               truth_coverage=bool(relevant) and max(gaps)<=.22,
               traveled_truth_planar_m=sum(math.hypot(b['x']-a['x'],b['y']-a['y'])
                                      for a,b in zip(relevant,relevant[1:])),
               contacts=full_contacts(out/'contacts.jsonl',begin,end),phases={},photos=[])
    b=scene['branches'][0]
    branch_points=[]
    for phase in phases:
        name,mode=phase['name'],phase['mode']
        samples=truth[bisect.bisect_left(times,phase['start']):bisect.bisect_right(times,phase.get('end',end))]
        if not samples:
            score['phases'][name]={'samples':0,'pass':False}
            continue
        first,last=samples[0],samples[-1]
        phase_score=dict(samples=len(samples),start_pose=[first[k] for k in ('x','y','yaw')],
                         end_pose=[last[k] for k in ('x','y','yaw')])
        passed='end' in phase
        if mode in ('stop','photo'):
            tail=[s for s in samples if s['t']>=last['t']-.38]
            speed=max(math.hypot(p['vx'],p['vy']) for p in tail)
            spin=max(abs(p['wz']) for p in tail)
            phase_score.update(final_window_s=last['t']-tail[0]['t'],
                               final_window_max_speed_mps=speed,final_window_max_yaw_rate_rps=spin)
            passed &= last['t']-tail[0]['t']>=.25 and speed<.025 and spin<.04
        if mode=='turn':
            unwrapped=sum(wrap(b1['yaw']-a['yaw']) for a,b1 in zip(samples,samples[1:]))
            radius=max(math.hypot(p['x']-first['x'],p['y']-first['y']) for p in samples)
            err=abs(wrap(last['yaw']-phase['axis']))
            phase_score.update(actual_signed_turn_deg=math.degrees(unwrapped),
                               max_center_displacement_m=radius,final_heading_error_deg=math.degrees(err))
            passed &= radius<.15 and err<math.radians(4)
            if name=='terminal_turn':
                passed &= abs(abs(unwrapped)-math.pi)<math.radians(7)
                half=scene['width']/2
                footprints=[q for s in samples for q in rectangle(s,robot['width'],robot['length'],heights)]
                phase_score.update(min_main_side_clearance_m=min(half-abs(q[1]) for q in footprints),
                                   min_main_end_wall_clearance_m=min(scene['length']-q[0] for q in footprints))
                passed &= min(phase_score['min_main_side_clearance_m'],phase_score['min_main_end_wall_clearance_m'])>0
            else:
                full_in_main=all(abs(q[1])<scene['width']/2 for p in samples
                                 for q in rectangle(p,robot['width'],robot['length'],heights))
                phase_score['whole_footprint_in_main']=full_in_main
                passed &= full_in_main
        if mode=='drive':
            c,s=math.cos(phase['axis']),math.sin(phase['axis'])
            cross=max(abs(-s*p['x']+c*p['y']-phase['center']) for p in samples)
            endpoint_error=abs(c*last['x']+s*last['y']-phase['goal'])
            phase_score.update(max_abs_cross_track_m=cross,final_axial_error_m=endpoint_error)
            passed &= endpoint_error<.12 and cross<(.085 if name.startswith('branch_') else .2)
            if inputs.get('mapping_only'):
                direction=math.copysign(1,phase['speed'])
                opposite=max(0.,max(-direction*p['vx'] for p in samples))
                projected=direction*(c*(last['x']-first['x'])+s*(last['y']-first['y']))
                phase_score.update(commanded_body_direction=int(direction),
                                   max_opposite_body_vx_mps=opposite,signed_progress_m=projected)
                passed &= opposite<.06 and projected>0
        if name in ('branch_enter','branch_enter_stop','branch_front','branch_reverse','branch_reverse_stop'):
            for p in samples:
                if abs(p['x']-b['x'])>1.5:
                    continue
                gaps_at_p=branch_clearance(p,b,scene['width']/2,robot['width'],robot['length'],heights)
                if gaps_at_p:
                    branch_points.append((p,gaps_at_p))
            if name in ('branch_enter','branch_reverse'):
                direction=1 if name=='branch_enter' else -1
                worst=max(abs(wrap(p['yaw']-b['side']*math.pi/2)) for p in samples)
                along=direction*b['side']*(last['y']-first['y'])
                opposite=max(0,max(-direction*p['vx'] for p in samples))
                phase_score.update(max_abs_heading_error_deg=math.degrees(worst),
                                   signed_progress_m=along,max_opposite_body_vx_mps=opposite)
                expected=scene['width']/2+b['length']-cfg['branch_end_standoff_m']
                passed &= along>expected-.2 and worst<math.radians(8) and opposite<.06
        phase_score['pass']=bool(passed)
        score['phases'][name]=phase_score
    if branch_points:
        result={}
        for side in ('lower_chainage_wall_m','higher_chainage_wall_m','end_wall_m'):
            p,d=min(branch_points,key=lambda item:item[1][side])
            result[side]=dict(min_m=d[side],sim_s=p['t'],x=p['x'],y=p['y'],yaw=p['yaw'])
        result['min_side_m']=min(result[k]['min_m'] for k in ('lower_chainage_wall_m','higher_chainage_wall_m'))
        result['samples_intersecting_branch']=len(branch_points)
        result['method']='truth pose and chassis case corners clipped at branch mouth; external contacts scored separately for all model colliders'
        result['uses_roll_pitch']=all('roll' in p and 'pitch' in p for p,_ in branch_points)
        sensitivity=[]
        for p,_ in branch_points:
            enlarged=branch_clearance(p,b,scene['width']/2,robot['width']+.01,robot['length'],
                                      (heights[0],heights[1]+.02))
            if enlarged:
                sensitivity.append(min(enlarged['lower_chainage_wall_m'],enlarged['higher_chainage_wall_m']))
        result['enlarged_case_width_plus_10mm_height_plus_20mm_min_side_m']=min(sensitivity,default=None)
        result['pass']=min(result['min_side_m'],result['end_wall_m']['min_m'])>0
        score['branch_footprint_clearance']=result
    for photo in photos:
        t=photo['sim_time_s']
        i=bisect.bisect_left(times,t)
        candidates=truth[max(0,i-1):i+1]
        entry=dict(stage=photo['stage'],target=photo['target'],image_stamp_s=t)
        good=False
        if candidates:
            p=min(candidates,key=lambda q:abs(q['t']-t))
            yaw,pitch=photo['measured_joint_yaw_pitch_rad']
            world_yaw=wrap(yaw+p['yaw'])
            side=photo['physical_side']
            lateral=math.sin(world_yaw)*math.cos(pitch)
            good=(abs(p['t']-t)<.12 and math.hypot(p['vx'],p['vy'])<.025 and abs(p['wz'])<.04
                  and all((out/photo[k]['file']).is_file() for k in ('ptz','fixed')))
            if side:
                good &= (1 if side=='L' else -1)*lateral>.5
                good &= pitch>.35 if photo['target'].endswith('arch') else abs(pitch)<.25
            elif photo['target']=='front':
                good &= abs(wrap(yaw))<.05 and abs(pitch)<.05
            entry.update(physical_ray_world_yaw_deg=math.degrees(world_yaw),physical_ray_lateral=lateral,
                         joint_pitch_deg=math.degrees(pitch),truth_chainage_m=p['x'],
                         truth_body_speed_mps=math.hypot(p['vx'],p['vy']))
            if photo['stage']=='branch_front':
                entry['truth_branch_chainage_from_mouth_m']=b['side']*p['y']-scene['width']/2
        entry['pass']=bool(good)
        score['photos'].append(entry)
    score['fixed_camera_tf']=dict(observed=bool(report['static_tf']),violations=report['static_tf_violations'])
    if inputs['route']=='optics':
        score['headlight_front_on_off_on']=light_response(out,photos)
    required_photos={p['name'] for p in phases if p['mode']=='photo'}
    score['finite_checks_pass']=bool(score['script_completed'] and score['truth_coverage'] and
         score['contacts']['clear'] and report['static_tf'] and not report['static_tf_violations'] and
         required_photos=={p['stage'] for p in photos} and all(p['pass'] for p in score['photos']) and
         all(p['pass'] for p in score['phases'].values()) and
         (inputs['route']!='optics' or score['headlight_front_on_off_on']['observed_both_cameras']) and
         (inputs['route'] not in ('branch','representative') or
          score.get('branch_footprint_clearance',{}).get('pass',False)))
    return score


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    out=parser.parse_args().out
    score=evaluate(out)
    (out/'score.json').write_text(json.dumps(score,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(json.dumps({k:score[k] for k in ('script_completed','finite_checks_pass','sim_elapsed_s',
                                         'traveled_truth_planar_m','truth_samples')}))


if __name__=='__main__':
    main()
