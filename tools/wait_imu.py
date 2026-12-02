"""Wait for the simulator's measured IMU to settle before starting frozen P1."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time

import rclpy
from sensor_msgs.msg import Imu


def timestamp(msg):
    return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9


def norm(vector):
    return math.sqrt(vector.x**2+vector.y**2+vector.z**2)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('report', type=Path)
    p.add_argument('--timeout', type=float, default=30)
    args = p.parse_args()
    queue = deque(maxlen=80)
    rclpy.init()
    node = rclpy.create_node('s1_p1_imu_settle')

    def receive(msg):
        t = timestamp(msg)
        a = norm(msg.linear_acceleration)
        g = norm(msg.angular_velocity)
        if t < .5 or abs(a-9.80665) > .28 or g > .035:
            queue.clear()
            return
        if queue and not 0 < t-queue[-1][0] <= .015:
            queue.clear()
        queue.append((t, a, g))

    subscription = node.create_subscription(Imu, '/s1/imu', receive, 160)
    deadline = time.monotonic()+args.timeout
    print('P1 等待静止 IMU 窗口，请保持虚拟机器人停车', flush=True)
    try:
        while len(queue) < queue.maxlen:
            if time.monotonic() >= deadline:
                raise SystemExit('静止 IMU 窗口超时，请停车后重新启动 P1')
            rclpy.spin_once(node, timeout_sec=.1)
        t, a, g = zip(*queue)
        result = dict(samples=len(t), first_s=t[0], last_s=t[-1],
                      acceleration_norm_mean=sum(a)/len(a), max_gyro_norm=max(g))
        args.report.write_text(json.dumps(result, indent=2)+'\n')
        print(result, flush=True)
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
