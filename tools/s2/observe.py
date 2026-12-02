"""Collect independent SIL evidence and optionally request the configured FollowPath task."""
import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from culvert_livo_adapter.msg import LocalizationStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from experiment import Resources, pose_row, stamp, write_csv


def xyz(v):
    return np.array([v.x, v.y, v.z])


def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


class Monitor(Node):
    def __init__(self, stream):
        super().__init__('s2_independent_evaluation')
        self.stream = stream
        self.clock = None
        self.truth, self.odom, self.map_pose = [], [], []
        self.gate, self.route = {}, {}
        self.last_status = None
        self.last = {}
        self.motion = {'nav2': [], 'safe': []}
        for name, target in [('/s1/eval/truth', self.truth), ('/culvert/odom', self.odom)]:
            self.create_subscription(Odometry, name, lambda msg, rows=target: rows.append(pose_row(msg)),
                                     qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf', self.on_tf, qos_profile_sensor_data)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(LocalizationStatus, '/culvert/localization/status', self.on_loc, 5)
        self.create_subscription(String, '/culvert/navigation/gate_state', self.on_gate, 8)
        self.create_subscription(String, '/culvert/navigation/route_state', self.on_route, 8)
        for name, topic in [('nav2', '/culvert_test/nav2/cmd_vel'), ('safe', '/s1/control/cmd_vel')]:
            self.create_subscription(Twist, topic, lambda msg, k=name: self.on_command(k, msg), 8)
        self.start = self.create_client(Trigger, '/culvert/navigation/start')
        self.resume = self.create_client(Trigger, '/culvert/navigation/resume')

    def event(self, kind, info):
        self.stream.write(json.dumps(dict(topic=kind, wall_s=time.monotonic(), sim_s=self.clock,
                                          **info)) + '\n')

    def change(self, kind, info, keys):
        state = tuple(info.get(k) for k in keys)
        if self.last.get(kind) != state:
            self.last[kind] = state
            self.event(kind, info)

    def on_clock(self, msg):
        self.clock = stamp(msg.clock)

    def on_loc(self, msg):
        self.last_status = msg
        self.change('localization', dict(state=msg.state, eligible=msg.localization_eligible,
                    reason=msg.reason, fix=msg.fix_decision), ('state', 'eligible', 'reason', 'fix'))

    def on_gate(self, msg):
        self.gate = json.loads(msg.data)
        self.change('gate', self.gate, ('reason', 'inhibit', 'armed', 'ready'))

    def on_route(self, msg):
        self.route = json.loads(msg.data)
        self.change('route', self.route, ('state', 'reason', 'segment_index'))

    def on_command(self, name, msg):
        self.motion[name].append([self.clock, time.monotonic(), msg.linear.x, msg.angular.z])

    def on_tf(self, msg):
        edges = {(edge.header.frame_id, edge.child_frame_id): edge for edge in msg.transforms}
        a = edges.get(('map', 'odom'))
        b = edges.get(('odom', 'base_link'))
        if a is None or b is None or a.header.stamp != b.header.stamp:
            return
        Ra = rotation(a.transform.rotation)
        Rb = rotation(b.transform.rotation)
        pos = xyz(a.transform.translation) + Ra.apply(xyz(b.transform.translation))
        self.map_pose.append([stamp(a.header.stamp), *pos, *(Ra * Rb).as_quat()])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--seconds', type=float, default=85)
    parser.add_argument('--request-start', action='store_true')
    parser.add_argument('--request-resume', action='store_true', help='explicitly request one restart after a recoverable stop')
    args = parser.parse_args()
    out = args.run / 'autonomous'
    out.mkdir()
    rclpy.init()
    with (out / 'events.jsonl').open('w', buffering=1) as stream:
        node = Monitor(stream)
        resources = Resources()
        future = None
        response = None
        next_start = next_resume = 0.0
        resume_future = resume_response = None
        blocked_at = None
        begin = time.monotonic()
        try:
            while time.monotonic() - begin < args.seconds:
                rclpy.spin_once(node, timeout_sec=.05)
                now = time.monotonic()
                if node.clock is not None and (not resources.rows or now - resources.rows[-1]['wall_s'] >= 1):
                    resources.sample(now, node.clock)
                if (args.request_start and future is None and response is None and now >= next_start
                        and node.start.service_is_ready()):
                    if node.gate.get('ready') and node.route.get('state') == 'IDLE':
                        future = node.start.call_async(Trigger.Request())
                        node.event('service', {'state': 'requested_start'})
                if future is not None and future.done() and response is None:
                    answer = future.result()
                    response = {'success': answer.success, 'message': answer.message}
                    node.event('service', {'state': 'start_response', **response})
                    transient = ('await confirmed standstill', 'await tracking and explicit permission',
                                 'await control services', 'stale localization state')
                    if not answer.success and answer.message in transient:
                        future = response = None
                        next_start = now + .5
                route_state = node.route.get('state')
                if route_state == 'BLOCKED':
                    blocked_at = now if blocked_at is None else blocked_at
                    if not args.request_resume:
                        break
                    if (resume_future is None and resume_response is None and now >= next_resume
                            and node.resume.service_is_ready() and now - blocked_at >= .9
                            and node.gate.get('ready') and node.last_status is not None
                            and node.last_status.state == LocalizationStatus.TRACKING):
                        resume_future = node.resume.call_async(Trigger.Request())
                        node.event('service', {'state': 'requested_resume'})
                else:
                    blocked_at = None
                if resume_future is not None and resume_future.done() and resume_response is None:
                    answer = resume_future.result()
                    resume_response = {'success': answer.success, 'message': answer.message}
                    node.event('service', {'state': 'resume_response', **resume_response})
                    if not answer.success and answer.message in (
                        'await confirmed standstill', 'await tracking and explicit permission',
                        'await control services', 'stale localization state'
                    ):
                        resume_future = resume_response = None
                        next_resume = now + .5
                if route_state == 'COMPLETED':
                    break
        finally:
            resources.close()
            header = 't,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz'.split(',')
            write_csv(out / 'truth.csv', header, node.truth)
            write_csv(out / 'local_odom.csv', header, node.odom)
            write_csv(out / 'map_base.csv', header[:8], node.map_pose)
            for name, rows in node.motion.items():
                write_csv(out / (name + '_cmd.csv'), ['sim_s', 'steady_s', 'v', 'w'], rows)
            if resources.rows:
                write_csv(out / 'resources.csv', list(resources.rows[0]),
                          [list(item.values()) for item in resources.rows])
            evidence = dict(start_response=response, resume_response=resume_response, route_final=node.route, observed_map_pose_rows=len(node.map_pose),
                            observed_odom_rows=len(node.odom), truth_rows=len(node.truth),
                            safe_reverse_rows=sum(row[2] < -.01 for row in node.motion['safe']),
                            safe_forward_rows=sum(row[2] > .01 for row in node.motion['safe']),
                            rtf=(resources.rows[-1]['sim_s']-resources.rows[0]['sim_s']) /
                                (resources.rows[-1]['wall_s']-resources.rows[0]['wall_s'])
                                if len(resources.rows) > 1 else None)
            (out / 'summary.json').write_text(json.dumps(evidence, indent=2) + '\n')
            node.destroy_node()
            rclpy.try_shutdown()
            print(json.dumps(evidence, indent=2))


if __name__ == '__main__':
    main()
