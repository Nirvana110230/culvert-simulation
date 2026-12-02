"""Passive evaluation process. Writes timestamped telemetry, has no command publisher."""
import csv
import json
import math
from pathlib import Path
import signal
import sys

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data


def stamp(t):
    return t.sec + t.nanosec*1.e-9


def main(out):
    rclpy.init()
    node = rclpy.create_node('s11_passive_motion_evaluation')
    running = True
    def stop(*_):
        nonlocal running
        running = False
    signal.signal(signal.SIGTERM, stop)
    with (out/'truth.csv').open('w', newline='') as poses, (out/'contacts.jsonl').open('w') as contacts:
        rows = csv.writer(poses)
        rows.writerow(['t','x','y','z','yaw','vx','vy','vz','wz','roll','pitch'])
        def odom(msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            twist = msg.twist.twist
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            roll = math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
            pitch = math.asin(max(-1,min(1,2*(q.w*q.y-q.z*q.x))))
            rows.writerow([stamp(msg.header.stamp), p.x, p.y, p.z, yaw, twist.linear.x,
                           twist.linear.y, twist.linear.z, twist.angular.z,roll,pitch])
        def contact(msg):
            contacts.write(json.dumps(dict(t=stamp(msg.header.stamp),
                statuses=[dict(name=s.name, level=int.from_bytes(s.level,'little') if isinstance(s.level,bytes)
                               else int(s.level), message=s.message,
                               pairs=[[v.key, v.value] for v in s.values]) for s in msg.status]))+'\n')
        node.create_subscription(Odometry, '/s1/eval/truth', odom, 100)
        node.create_subscription(DiagnosticArray, '/s1/eval/contacts', contact, 100)
        (out/'evaluation_ready').touch()
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.12)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main(Path(sys.argv[1]))
