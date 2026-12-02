"""Retain obstacle returns from virtual LiDAR in the actual sensor frame."""
import argparse
import json
from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('resolved', type=Path)
    args = parser.parse_args()
    resolved = json.loads(args.resolved.read_text())
    source = resolved['frames']['sim_livox']
    vertical = Rotation.from_euler('xyz', source[3:]).as_matrix()[2]
    rclpy.init()
    node = rclpy.create_node('s2_obstacles')
    pub = node.create_publisher(PointCloud2, '/culvert/navigation/obstacles', qos_profile_sensor_data)

    def convert(msg):
        if msg.header.frame_id != 'sim_livox':
            return
        arr = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.column_stack([arr[key] for key in ('x', 'y', 'z')])
        height = xyz @ vertical + source[2]
        distance = np.linalg.norm(xyz, axis=1)
        keep = (height >= .16) & (height <= 1.08) & (distance >= .10) & (distance <= 3.2)
        points = xyz[keep]
        if len(points):
            result = point_cloud2.create_cloud_xyz32(
                Header(stamp=msg.header.stamp, frame_id='livo_lidar'), points)
            pub.publish(result)

    node.create_subscription(PointCloud2, '/s1/livox/points', convert, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
