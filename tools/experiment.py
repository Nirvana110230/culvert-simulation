"""Collect bounded physical runs and independent evaluation output."""
import argparse
from collections import defaultdict
import csv
import json
import math
import os
import pty
import sys
from pathlib import Path
import struct
import subprocess
import time

import cv2
from geometry_msgs.msg import Twist
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy

CLOCK_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2


SENSORS = {'/s1/livox/custom': CustomMsg, '/s1/livox/points': PointCloud2,
           '/s1/imu': Imu, '/s1/camera/image': Image,
           '/s1/camera/camera_info': CameraInfo}


def stamp(s):
    return s.sec+s.nanosec*1e-9


def position(odom):
    p = odom.pose.pose.position
    return (p.x, p.y, p.z)


def pose_row(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    v, w = msg.twist.twist.linear, msg.twist.twist.angular
    return [stamp(msg.header.stamp), p.x, p.y, p.z, q.x, q.y, q.z, q.w,
            v.x, v.y, v.z, w.x, w.y, w.z]


def write_csv(path, head, rows):
    with path.open('w', newline='') as output:
        csv.writer(output).writerows([head, *rows])


def stats(stamps):
    if len(stamps) < 2:
        return dict(count=len(stamps))
    gaps = np.diff(stamps)
    return dict(count=len(stamps), first_s=stamps[0], last_s=stamps[-1],
                hz=(len(stamps)-1)/(stamps[-1]-stamps[0]) if stamps[-1]>stamps[0] else 0,
                largest_gap_s=float(max(gaps)), monotonic=bool(np.all(gaps > 0)))


def vector(v):
    return (v.x, v.y, v.z)


def csv_stat(lines):
    result = {}
    for name in ('cpu_percent', 'mem_mib', 'gpu_percent', 'vram_mib'):
        v = [r[name] for r in lines if isinstance(r.get(name), (int, float))]
        result[name] = dict(mean=float(np.mean(v)), peak=float(max(v))) if v else None
    return result


class Resources:
    def __init__(self):
        self.previous = None
        self.gpu_process = None
        self.gpu_sample = None
        self.rows = []

    def sample(self, now, sim):
        parts = Path('/proc/stat').read_text().splitlines()[0].split()[1:9]
        counts = [int(x) for x in parts]
        total, idle = sum(counts), counts[3]+counts[4]
        cpu = None
        if self.previous is not None and total > self.previous[0]:
            cpu = 100*(1-(idle-self.previous[1])/(total-self.previous[0]))
        self.previous = total, idle
        mem = {line.split(':')[0]: int(line.split()[1])
               for line in Path('/proc/meminfo').read_text().splitlines()}
        if self.gpu_process and self.gpu_process.poll() is not None:
            data, _ = self.gpu_process.communicate()
            try:
                self.gpu_sample = [float(x) if x.strip().isdigit() else None
                                   for x in data.splitlines()[0].split(',')]
            except (IndexError, ValueError):
                self.gpu_sample = None
            self.gpu_process = None
        if self.gpu_process is None:
            try:
                self.gpu_process = subprocess.Popen(
                    ['nvidia-smi', '--query-gpu=utilization.gpu,memory.used',
                     '--format=csv,noheader,nounits'], stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL, text=True)
            except FileNotFoundError:
                pass
        g, vm = (self.gpu_sample or [None, None])[:2]
        self.rows.append(dict(wall_s=now, sim_s=sim, cpu_percent=cpu,
                              mem_mib=(mem['MemTotal']-mem['MemAvailable'])/1024,
                              gpu_percent=g, vram_mib=vm))

    def close(self):
        if self.gpu_process and self.gpu_process.poll() is None:
            self.gpu_process.terminate()
            self.gpu_process.wait(timeout=3)


class Recorder:
    def __init__(self, output, motion):
        self.out = output
        self.motion = motion
        self.node = rclpy.create_node('s1_experiment')
        self.count = defaultdict(list)
        self.truth, self.p1, self.track, self.imu = [], [], [], []
        self.scan, self.image, self.cloud = [], [], []
        self.scan_sample_bytes = []
        self.camera_info = None
        self.p1_cloud = None
        self.collect = False
        self.clock = None
        self.first_wall = None
        self.last_wall = None
        self.phase = 'warmup'
        self.pub = self.node.create_publisher(Twist, '/s1/control/cmd_vel', 1)
        self.node.create_subscription(Clock, '/clock', self.on_clock, CLOCK_QOS)
        self.node.create_subscription(Odometry, '/s1/eval/truth', self.on_truth, 50)
        self.node.create_subscription(Odometry, '/s1/track/odom', self.on_track, 25)
        self.node.create_subscription(Odometry, '/s1/p1/odom', self.on_p1, 50)
        self.node.create_subscription(PointCloud2, '/s1/p1/cloud', self.on_p1_cloud, 5, raw=True)
        for topic, fn in [('/s1/livox/custom', self.on_scan), ('/s1/livox/points', self.on_cloud),
                          ('/s1/camera/image', self.on_image), ('/s1/camera/camera_info', self.on_info),
                          ('/s1/imu', self.on_imu)]:
            raw = topic in ('/s1/livox/custom', '/s1/livox/points', '/s1/camera/image')
            self.node.create_subscription(SENSORS[topic], topic, fn, 25, raw=raw)

    def on_clock(self, msg):
        self.clock = stamp(msg.clock)
        if self.collect:
            self.count['clock'].append(self.clock)
            self.last_wall = time.monotonic()
            if self.first_wall is None:
                self.first_wall = self.last_wall

    def on_truth(self, msg):
        if self.collect:
            self.truth.append([*pose_row(msg), self.phase])

    def on_track(self, msg):
        if self.collect:
            self.track.append(pose_row(msg))

    def on_p1(self, msg):
        if self.collect:
            self.p1.append(pose_row(msg))

    def on_p1_cloud(self, raw):
        if self.collect:
            self.p1_cloud = raw

    @staticmethod
    def cdr_stamp(raw):
        end = '<' if raw[1] & 1 else '>'
        secs, nsecs = struct.unpack_from(end+'iI', raw, 4)
        return secs+nsecs*1e-9

    def on_scan(self, raw):
        if not self.collect:
            return
        stamps = self.count['livox']
        stamps.append(self.cdr_stamp(raw))
        if len(stamps) in (1, 2, 4, 7, 12):
            self.scan_sample_bytes.append(raw)

    def decode_scan_sample(self, raw):
        msg = deserialize_message(raw, CustomMsg)
        xyz = np.array([(p.x, p.y, p.z) for p in msg.points], dtype=np.float32)
        dt = np.array([p.offset_time for p in msg.points], dtype=np.int64)
        if not len(xyz):
            return
        distance = np.linalg.norm(xyz, axis=1)
        yaw = np.arctan2(xyz[:, 1], xyz[:, 0])
        pitch = np.arcsin(xyz[:, 2]/distance)
        bins = set(zip(np.rint(np.rad2deg(yaw)).astype(int), np.rint(np.rad2deg(pitch)).astype(int)))
        self.scan.append((dict(stamp_s=self.cdr_stamp(raw), header_equals_timebase=(
            msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec == msg.timebase),
            declared_count=msg.point_num, actual_count=len(xyz), range_m=[float(min(distance)), float(max(distance))],
            frame=msg.header.frame_id, offset_values_ns=[int(t) for t in np.unique(dt)],
            offsets_sorted=bool(np.all(np.diff(dt) >= 0)), elevation_deg=[
                float(np.rad2deg(min(pitch))), float(np.rad2deg(max(pitch)))],
            azimuth_sectors=len(set(((yaw+np.pi)*12/(2*np.pi)).astype(int)))), xyz, bins))

    def on_cloud(self, raw):
        if self.collect:
            self.count['pointcloud2'].append(self.cdr_stamp(raw))
            if not self.cloud:
                msg = deserialize_message(raw, PointCloud2)
                self.cloud.append(dict(fields=[f.name for f in msg.fields],
                                       count=msg.width*msg.height, frame=msg.header.frame_id))

    def on_imu(self, msg):
        if self.collect:
            t = stamp(msg.header.stamp)
            self.count['imu'].append(t)
            self.imu.append([t, *vector(msg.linear_acceleration), *vector(msg.angular_velocity),
                             msg.orientation_covariance[0], self.phase])

    def on_image(self, raw):
        if not self.collect:
            return
        rows = self.count['image']
        rows.append(self.cdr_stamp(raw))
        if len(rows) in (1, 10, 20, 45, 85):
            msg = deserialize_message(raw, Image)
            pixels = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            pixels = pixels[:, :msg.width*3].reshape(msg.height, msg.width, 3).copy()
            self.image.append((rows[-1], msg.header.frame_id, pixels))

    def on_info(self, msg):
        if self.collect:
            self.count['camera_info'].append(stamp(msg.header.stamp))
            self.camera_info = dict(k=list(msg.k), d=list(msg.d), width=msg.width, height=msg.height,
                                    frame=msg.header.frame_id)

    def command(self, v, w):
        value = Twist()
        value.linear.x, value.angular.z = float(v), float(w)
        self.pub.publish(value)

    def save(self, resources, phases, complete):
        for raw in self.scan_sample_bytes:
            self.decode_scan_sample(raw)
        header = 't,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz'.split(',')
        write_csv(self.out/'truth.csv', header+['phase'], self.truth)
        write_csv(self.out/'track.csv', header, self.track)
        write_csv(self.out/'p1.csv', header, self.p1)
        write_csv(self.out/'imu.csv', 't,ax,ay,az,gx,gy,gz,orientation_cov00,phase'.split(','), self.imu)
        for name, data in [('truth', self.truth), ('p1', self.p1)]:
            with (self.out/(name+'.tum')).open('w') as out:
                for row in data:
                    out.write(' '.join(f'{v:.9f}' for v in row[:8])+'\n')
        if resources.rows:
            keys = list(resources.rows[0])
            write_csv(self.out/'resources.csv', keys, [[r[k] for k in keys] for r in resources.rows])
        report = dict(complete=complete, phases=phases, topics={k: stats(v) for k, v in self.count.items()},
                      truth_rows=len(self.truth), p1_rows=len(self.p1), track_rows=len(self.track),
                      resources=csv_stat(resources.rows), images=[], cloud=self.cloud,
                      scans=[s for s, _, _ in self.scan], camera_info=self.camera_info)
        if self.first_wall is not None and self.last_wall > self.first_wall:
            cs = self.count['clock']
            report.update(real_seconds=self.last_wall-self.first_wall, sim_seconds=cs[-1]-cs[0],
                          real_time_factor=(cs[-1]-cs[0])/(self.last_wall-self.first_wall))
        for i, (t, frame, pixels) in enumerate(self.image):
            cv2.imwrite(str(self.out/f'image_{i}.png'), cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR))
            report['images'].append(dict(t=t, frame=frame, shape=pixels.shape,
                                         mean=float(np.mean(pixels)), std=float(np.std(pixels))))
        if self.scan:
            bins = [p[2] for p in self.scan]
            report['scan_angle_jaccard_first_pairs'] = [
                len(a & b)/len(a | b) for a, b in zip(bins, bins[1:])]
            np.savez_compressed(self.out/'scan_samples.npz',
                                **{f'scan_{i}': p[1] for i, p in enumerate(self.scan)})
        if self.p1_cloud is not None:
            cloud = deserialize_message(self.p1_cloud, PointCloud2)
            (self.out/'p1_cloud.json').write_text(json.dumps(
                dict(width=cloud.width, height=cloud.height, frame=cloud.header.frame_id,
                     point_step=cloud.point_step, fields=[x.name for x in cloud.fields]), indent=2))
        if len(self.truth) > 2:
            by_phase = defaultdict(list)
            for row in self.truth:
                by_phase[row[-1]].append(row)
            report['motion'] = {key: dict(samples=len(rows), start=rows[0][1:8],
                                           end=rows[-1][1:8], body_vx_mean=float(np.mean([r[8] for r in rows])),
                                           body_wz_mean=float(np.mean([r[13] for r in rows])))
                                for key, rows in by_phase.items()}
        report['orientation_unavailable'] = bool(self.imu) and all(row[7] == -1 for row in self.imu)
        if self.imu:
            by_phase = defaultdict(list)
            for row in self.imu:
                by_phase[row[-1]].append(row[1:7])
            report['imu_phase_mean'] = {k: np.mean(v, axis=0).tolist() for k, v in by_phase.items()}
        (self.out/'metrics.json').write_text(json.dumps(report, indent=2)+'\n')
        return report


class Keyboard:
    keys = {'static': ' ', 'forward': 'w', 'reverse': 's', 'turn': 'a', 'stop': ' '}

    def __init__(self):
        self.master, slave = pty.openpty()
        self.proc = subprocess.Popen(
            [sys.executable, str(Path(__file__).with_name('teleop.py'))],
            stdin=slave, stdout=slave, stderr=slave, env=os.environ | {'TERM': 'xterm'})
        os.close(slave)

    def update(self, phase):
        if self.proc.poll() is not None:
            raise RuntimeError('keyboard teleop stopped early')
        os.write(self.master, self.keys[phase].encode())

    def close(self):
        try:
            if self.proc.poll() is None:
                os.write(self.master, b'x')
                self.proc.wait(timeout=3)
        finally:
            if self.proc.poll() is None:
                self.proc.terminate()
                self.proc.wait(timeout=3)
            os.close(self.master)


MOTIONS = {
    'control': [('static', 2, 0, 0), ('forward', 3, .27, 0), ('reverse', 2, -.24, 0),
                ('turn', 2, 0, .42), ('stop', 2, 0, 0)],
    'mapping': [('static', 3, 0, 0), ('forward', 6, .28, 0), ('arc_left', 2, .19, .20),
                ('arc_right', 2, .19, -.20), ('stop', 3, 0, 0), ('reverse', 3, -.22, 0),
                ('park', 2, 0, 0)],
    'branch': [('static', 2, 0, 0), ('enter', 7, .31, 0), ('park', 2, 0, 0),
               ('exit_reverse', 7, -.31, 0), ('stop', 2, 0, 0)],
    'ramp': [('static', 2, 0, 0), ('ascend', 7, .30, 0), ('slope_stop', 2, 0, 0)],
    'collision': [('static', 2, 0, 0), ('wall', 6, .35, 0), ('stop', 2, 0, 0)],
    'static': [('static', 8, 0, 0)],
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out', type=Path)
    parser.add_argument('--motion', choices=MOTIONS, default='control')
    parser.add_argument('--motion-file', type=Path)
    parser.add_argument('--wall-cap', type=float, default=150)
    parser.add_argument('--keyboard', action='store_true')
    options = parser.parse_args()
    motion = MOTIONS[options.motion]
    if options.motion_file:
        motion = json.loads(options.motion_file.read_text())
        if not isinstance(motion, list) or not motion or any(
            not isinstance(row, list) or len(row) != 4 or not isinstance(row[0], str)
            or not all(isinstance(value, (int, float)) and math.isfinite(value) for value in row[1:])
            or row[1] <= 0 for row in motion
        ):
            parser.error('motion file expects non-empty [name, seconds, linear_x, angular_z] rows')
    if options.keyboard and (options.motion != 'control' or options.motion_file):
        parser.error('--keyboard requires --motion control')
    options.out.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    recorder = Recorder(options.out, options.motion)
    resources = Resources()
    phases = []
    keyboard = Keyboard() if options.keyboard else None
    finished = False
    try:
        deadline = time.monotonic()+options.wall_cap
        while recorder.clock is None or recorder.pub.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                raise TimeoutError('Gazebo /clock and bridge command input did not become ready')
            rclpy.spin_once(recorder.node, timeout_sec=.25)
        recorder.collect = True
        for name, duration, v, w in motion:
            recorder.phase = name
            begin = recorder.clock
            command_time = 0
            resource_time = 0
            phases.append(dict(name=name, start_sim_s=begin, duration_sim_s=duration, v=v, w=w))
            while recorder.clock-begin < duration:
                now = time.monotonic()
                if now >= deadline:
                    raise TimeoutError('run exceeded wall-clock cap')
                if now-command_time >= .08:
                    if keyboard:
                        keyboard.update(name)
                    else:
                        recorder.command(v, w)
                    command_time = now
                if now-resource_time >= 1:
                    resources.sample(now, recorder.clock)
                    resource_time = now
                rclpy.spin_once(recorder.node, timeout_sec=.006)
        finished = True
    finally:
        if keyboard:
            keyboard.close()
        recorder.command(0, 0)
        resources.close()
        report = recorder.save(resources, phases, finished)
        recorder.node.destroy_node()
        rclpy.shutdown()
        print(json.dumps({k: report.get(k) for k in ('complete', 'topics', 'real_time_factor',
                                                     'truth_rows', 'p1_rows')}, indent=2))
    if not report['truth_rows'] or any(report['topics'].get(k, {}).get('count', 0) < 10
                                       for k in ('livox', 'pointcloud2', 'imu', 'image', 'camera_info')):
        raise SystemExit('insufficient sensor or truth messages')


if __name__ == '__main__':
    main()
