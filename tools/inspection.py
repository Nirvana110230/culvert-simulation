"""S1.1 scripted mission. Control inputs are track odometry, IMU, GPU LiDAR, and design map."""
import argparse
from collections import deque
import csv
from dataclasses import replace
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, JointState, PointCloud2
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

from inspection_model import motion, plan, ptz_target, rot3, segments, wall_correction, wrap
from s2.guard_stop_request import StopRequested, check_request

ROOT = Path(__file__).resolve().parents[1]
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def stamp(t):
    return t.sec+t.nanosec*1.e-9


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)+'\n')


def nearest(items, t):
    return min(items, key=lambda entry: abs(entry[0]-t)) if items else None


class Mission:
    def __init__(self, out, resolved, cfg, mapping_only=False):
        self.out, self.scene, self.cfg = out, resolved['scene'], cfg
        self.mapping_only = mapping_only
        self.node = rclpy.create_node('s11_inspection_control')
        self.drive = self.node.create_publisher(Twist, '/s1/control/cmd_vel', 1)
        self.ptz = self.node.create_publisher(Vector3, '/s1/inspection/command', 1)
        self.lamps = self.node.create_publisher(Bool, '/s1/headlights/enable', 1)
        self.t = None
        self.clock_wall = time.monotonic()
        x,y,_,yaw = self.scene['spawn']
        self.pose = np.array([x,y,yaw], dtype=float)
        self.wall_map = segments(self.scene)
        self.rotation = rot3(resolved['frames']['sim_livox'])
        self.offset = np.array(resolved['frames']['sim_livox'][:3])
        self.gyro_axis = rot3(resolved['frames']['sim_imu'])[2,:]
        self.gyro_bias = None
        self.calib = []
        self.last_imu = self.last_track = self.last_scan = None
        self.velocity = self.yaw_rate = 0.
        self.matches = 0
        self.traveled = 0.
        self.angles = deque(maxlen=150)
        self.pose_history = deque(maxlen=100)
        self.images = {k: deque(maxlen=5) for k in ('ptz','fixed')}
        self.photos, self.static, self.phases = [], {}, []
        self.sensor_recoveries = []
        self.static_violations = []
        self.node.create_subscription(Clock,'/clock',self.clock,LATEST)
        self.node.create_subscription(Imu,'/s1/imu',self.imu,50)
        self.node.create_subscription(Odometry,'/s1/track/odom',self.track,15)
        self.node.create_subscription(PointCloud2,'/s1/livox/points',self.cloud,LATEST)
        if not mapping_only:
            self.node.create_subscription(JointState,'/s1/inspection/joint_states',self.joints,20)
            for k, topic in [('ptz','/s1/inspection/image'),('fixed','/s1/camera/image')]:
                self.node.create_subscription(Image,topic,lambda msg,k=k: self.images[k].append(
                    (stamp(msg.header.stamp),msg)), LATEST)
        static_qos = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(TFMessage, '/tf_static', self.static_tf, static_qos)
        self.node.create_subscription(TFMessage, '/tf', self.dynamic_tf, qos_profile_sensor_data)

    def static_tf(self,msg):
        for tf in msg.transforms:
            if tf.child_frame_id != 'sim_camera_optical':
                continue
            v, q = tf.transform.translation, tf.transform.rotation
            values = [tf.header.frame_id,v.x,v.y,v.z,q.x,q.y,q.z,q.w]
            if self.static and self.static['transform'] != values:
                self.static_violations.append({'kind':'changed_static','t':self.t})
            self.static = {'frame':tf.child_frame_id,'transform':values}

    def dynamic_tf(self,msg):
        for tf in msg.transforms:
            if tf.child_frame_id == 'sim_camera_optical':
                self.static_violations.append({'kind':'fixed_camera_on_dynamic_tf','t':stamp(tf.header.stamp)})

    def clock(self,msg):
        self.t=stamp(msg.clock)
        self.clock_wall=time.monotonic()

    def track(self,msg):
        t = stamp(msg.header.stamp)
        self.velocity = msg.twist.twist.linear.x
        if self.last_track is not None and 0 < t-self.last_track < .25 and self.gyro_bias is not None:
            ds = self.velocity*(t-self.last_track)
            self.pose[:2] += ds*np.array([math.cos(self.pose[2]),math.sin(self.pose[2])])
            self.traveled += abs(ds)
        self.last_track = t

    def imu(self,msg):
        t = stamp(msg.header.stamp)
        w = msg.angular_velocity
        rate = float(np.dot(self.gyro_axis, [w.x,w.y,w.z]))
        if self.gyro_bias is None:
            self.calib.append((t,rate))
            if t-self.calib[0][0] > 1.2 and len(self.calib) > 25:
                self.gyro_bias = float(np.median([v for _,v in self.calib]))
        else:
            self.yaw_rate = rate-self.gyro_bias
            if self.last_imu is not None and 0 < t-self.last_imu < .15:
                self.pose[2] = wrap(self.pose[2]+self.yaw_rate*(t-self.last_imu))
        self.last_imu = t

    def cloud(self,msg):
        if self.gyro_bias is None or not msg.width:
            return
        # Do not infer field packing from point_step. The bridge also appends intensity/time/line.
        fields = {f.name:f for f in msg.fields}
        dtype = np.dtype(dict(names=['x','y','z'],formats=['>f4' if msg.is_bigendian else '<f4']*3,
                              offsets=[fields[k].offset for k in ('x','y','z')],itemsize=msg.point_step))
        buf = np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,strides=(msg.row_step,msg.point_step))
        xyz = np.column_stack([buf[k].reshape(-1) for k in ('x','y','z')])
        xyz = xyz[::max(1,len(xyz)//7500)] @ self.rotation.T + self.offset
        # A 100 ms composite scan is skewed during a pivot. Gyro supplies the pivot angle.
        if abs(self.yaw_rate) < .16:
            delta, self.matches = wall_correction(xyz, self.pose, self.wall_map)
            self.pose += delta
            self.pose[2] = wrap(self.pose[2])
        self.last_scan = stamp(msg.header.stamp)

    def joints(self,msg):
        if not {'ptz_yaw','ptz_pitch'}.issubset(msg.name):
            return
        self.angles.append((stamp(msg.header.stamp),msg.position[msg.name.index('ptz_yaw')],
                            msg.position[msg.name.index('ptz_pitch')]))

    def command(self,v,w,a=None,lights=True):
        cmd = Twist()
        cmd.linear.x,cmd.angular.z = float(v),float(w)
        self.drive.publish(cmd)
        if a is not None and not self.mapping_only:
            self.ptz.publish(Vector3(x=float(a[0]),y=float(a[1])))
            self.lamps.publish(Bool(data=lights))

    def ready(self):
        return (self.t is not None and self.gyro_bias is not None and self.last_track is not None
                and self.last_scan is not None and self.drive.get_subscription_count() > 0)

    def capture(self,stage,begin,cmd):
        if not self.images['ptz'] or not self.images['fixed'] or not self.angles:
            return False
        t, ptz = self.images['ptz'][-1]
        ft, fixed = nearest(self.images['fixed'],t)
        jt, yaw, pitch = nearest(self.angles,t)
        state = nearest(self.pose_history,t)
        tol = self.cfg['max_frame_pair_skew_s']
        if min(t,ft,jt) < begin+.4 or max(abs(t-ft),abs(t-jt),abs(t-state[0])) > tol:
            return False
        if abs(wrap(yaw-cmd[0])) > .045 or abs(pitch-cmd[1]) > .045:
            return False
        meta = dict(stage=stage.name, target=stage.target, physical_side=(
            stage.target[0] if '_' in stage.target else None), sim_time_s=t,
            main_chainage_estimate_m=state[1], branch_lateral_world_estimate_m=state[2],
            traveled_track_estimate_m=state[4], body_yaw_estimate_rad=state[3],
            measured_joint_yaw_pitch_rad=[yaw,pitch], measured_joint_sim_s=jt,
            commanded_joint_yaw_pitch_rad=list(cmd), commanded_headlights=stage.lights,
            continuous_localization_status=None, fixed_camera_static_tf=self.static.copy(),
            control_pose_source='configured spawn + track odometry, IMU and finite-wall LiDAR fit')
        for key, msg, ts in [('ptz',ptz,t),('fixed',fixed,ft)]:
            if msg.encoding != 'rgb8':
                raise ValueError('unexpected image encoding '+msg.encoding)
            pixels = np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:3*msg.width]
            rgb = pixels.reshape(msg.height,msg.width,3)
            gray = cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
            filename = f'{stage.name}_{key}.png'
            if not cv2.imwrite(str(self.out/filename), cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)):
                raise OSError(filename)
            meta[key] = dict(file=filename,frame=msg.header.frame_id,stamp_s=ts,
                             width=msg.width,height=msg.height,gray_mean=float(np.mean(gray)),
                             gray_std=float(np.std(gray)),gray_p95=float(np.percentile(gray,95)),
                             under_16_fraction=float(np.mean(gray<16)),over_245_fraction=float(np.mean(gray>245)))
        self.photos.append(meta)
        write_json(self.out/'photos.json',self.photos)
        return True

    def run(self,stages,wall_cap,trace,stop_request=None):
        deadline = time.monotonic()+wall_cap
        warm_deadline = min(deadline,time.monotonic()+50)
        while not self.ready():
            check_request(stop_request)
            if time.monotonic()>warm_deadline:
                raise TimeoutError('startup needs clock, track, gyro, GPU LiDAR and cmd subscriber')
            self.command(0,0)
            rclpy.spin_once(self.node,timeout_sec=.04)
        for stage in stages:
            begin,last_tick,still = self.t,-1,None
            interruption = None
            fresh_since = None
            phase = dict(name=stage.name,mode=stage.mode,start=begin,goal=stage.goal,axis=stage.axis,
                         center=stage.center,speed=stage.speed,start_estimate=self.pose.tolist())
            self.phases.append(phase)
            print(stage.name,round(begin,3),self.pose.round(3).tolist(),flush=True)
            if stage.mode == 'drive':
                projection = self.pose[0]*math.cos(stage.axis)+self.pose[1]*math.sin(stage.axis)
                cap = 20+2.5*abs(stage.goal-projection)/abs(stage.speed)
            else:
                cap = 30 if stage.mode in ('photo','turn') else 15
            while True:
                rclpy.spin_once(self.node,timeout_sec=.012)
                check_request(stop_request)
                if time.monotonic()>deadline or time.monotonic()-self.clock_wall>6 or self.t-begin>cap:
                    raise TimeoutError(f'{stage.name} deadline, pose={self.pose.tolist()}, sim={self.t}')
                if self.t-last_tick < .06:
                    continue
                last_tick=self.t
                ages = {name: self.t - ts for name, ts in (
                    ('imu', self.last_imu), ('lidar', self.last_scan), ('track', self.last_track))}
                stale = [name for name, age in ages.items() if age > .7]
                if stale or interruption is not None:
                    self.command(0,0)
                    still = None
                    if not self.mapping_only:
                        raise RuntimeError(f'stale motion sensor: {ages}')
                    if interruption is None:
                        interruption = dict(phase=stage.name, start_sim_s=self.t, initial_ages_s=ages)
                        self.sensor_recoveries.append(interruption)
                        print('survey hold', interruption, flush=True)
                    if self.t - interruption['start_sim_s'] > 5.:
                        raise RuntimeError(f'survey motion inputs did not recover: {ages}')
                    if stale:
                        fresh_since = None
                    else:
                        if fresh_since is None:
                            fresh_since = self.t
                        if self.t - fresh_since >= .30:
                            interruption['end_sim_s'] = self.t
                            print('survey inputs recovered', interruption, flush=True)
                            interruption = fresh_since = None
                    continue
                self.pose_history.append((self.t,*self.pose,self.traveled))
                a = ptz_target(stage.target,self.pose,self.scene,self.cfg)
                v,w,done = motion(stage,self.pose,self.cfg)
                self.command(v,w,a,stage.lights)
                trace.writerow([self.t,stage.name,*self.pose,self.traveled,self.velocity,
                                self.yaw_rate,self.matches,v,w,*a])
                if stage.mode in ('stop','photo'):
                    quiet=abs(self.velocity)<.017 and abs(self.yaw_rate)<.025
                    if quiet and still is None:
                        still=self.t
                    if not quiet:
                        still=None
                    if still is not None and self.t-still >= self.cfg['still_s']:
                        done = stage.mode == 'stop' or self.capture(stage,still,a)
                if done:
                    phase.update(end=self.t,end_estimate=self.pose.tolist())
                    break


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out',type=Path)
    ap.add_argument('--resolved',type=Path,required=True)
    ap.add_argument('--config',type=Path,default=ROOT/'config/inspection.json')
    ap.add_argument('--route',choices=['representative','branch','terminal','short','optics'],default='representative')
    ap.add_argument('--wall-cap',type=float,default=2400)
    ap.add_argument('--mapping-only', action='store_true',
                    help='keep representative motion and stops without inspection images or PTZ commands')
    ap.add_argument('--stop-after-branch-return', action='store_true',
                    help='finish the existing representative prefix after settling back in the main culvert')
    ap.add_argument('--stop-request', type=Path, help='read a cooperative stop request from the online trial guard')
    args=ap.parse_args()
    cfg=json.loads(args.config.read_text())
    if args.mapping_only:
        cfg=json.loads((ROOT/'config/inspection.json').read_text()) | cfg
    resolved=json.loads(args.resolved.read_text())
    stages=plan(args.route,resolved,cfg)
    if args.stop_after_branch_return:
        if not args.mapping_only or args.route != 'representative':
            ap.error('--stop-after-branch-return requires a representative mapping run')
        end = next(i for i, stage in enumerate(stages) if stage.name == 'rejoin_in_main_settle')
        stages = stages[:end + 1]
    if args.mapping_only:
        if args.route != 'representative':
            ap.error('--mapping-only requires the representative route')
        stages = [replace(stage, mode='stop') if stage.mode == 'photo' else stage for stage in stages]
    args.out.mkdir(parents=True,exist_ok=False)
    write_json(args.out/'mission_input.json',dict(route=args.route,settings=cfg,resolved=resolved,
                                                mapping_only=args.mapping_only,
                                                stop_after_branch_return=args.stop_after_branch_return))
    recorder_command = [sys.executable,str(ROOT/'tools/inspection_record.py'),str(args.out)]
    if args.mapping_only:
        recorder_command.append('--imu')
    recorder=subprocess.Popen(recorder_command)
    run=None
    error=None
    stopped_by_guard=None
    try:
        rclpy.init()
        run=Mission(args.out,resolved,cfg,args.mapping_only)
        deadline=time.monotonic()+15
        while not (args.out/'evaluation_ready').exists():
            check_request(args.stop_request)
            if recorder.poll() is not None or time.monotonic()>deadline:
                raise RuntimeError('passive evaluation process failed to start')
            time.sleep(.05)
        with (args.out/'control.csv').open('w',newline='',buffering=1) as stream:
            trace=csv.writer(stream)
            trace.writerow(['t','phase','x','y','yaw','track_traveled','measured_v','gyro_w',
                            'matched_wall_returns','command_v','command_w','ptz_yaw','ptz_pitch'])
            run.run(stages,args.wall_cap,trace,args.stop_request)
    except StopRequested as exc:
        stopped_by_guard=exc.record
        error=str(exc)
    except (Exception,KeyboardInterrupt) as exc:
        error=repr(exc)
    finally:
        try:
            if run:
                zero_published=False
                zero_acked=None
                try:
                    if rclpy.ok():
                        run.command(0,0)
                        zero_published=True
                        if stopped_by_guard and run.drive.get_subscription_count() > 0:
                            zero_acked=run.drive.wait_for_all_acked(Duration(seconds=.5))
                except Exception as exc:
                    error=error or repr(exc)
                    print(f'zero command cleanup: {exc!r}', file=sys.stderr)
                report=dict(route=args.route,completed=error is None,error=error,
                            phases=run.phases,gyro_bias_rps=run.gyro_bias,static_tf=run.static,
                            static_tf_violations=run.static_violations,sensor_recoveries=run.sensor_recoveries)
                if stopped_by_guard:
                    report['guard_stop']=dict(request=stopped_by_guard, zero_published=zero_published,
                                              zero_delivery_acknowledged=zero_acked)
                write_json(args.out/'mission.json',report)
                run.node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
            if recorder.poll() is None:
                recorder.terminate()
                recorder.wait(timeout=8)
    if run:
        subprocess.run([sys.executable,str(ROOT/'tools/inspection_score.py'),str(args.out)],check=True)
    if error:
        raise SystemExit(error)


if __name__=='__main__':
    main()
