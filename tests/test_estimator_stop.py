"""Exercise the online estimator stop handoff with no simulator."""
import json
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

TOOLS = Path(__file__).resolve().parents[1]/'tools'
sys.path[:0] = [str(TOOLS), str(TOOLS/'s2')]
from estimator_online_guard import gravity_to_down, monitor
from guard_stop_request import StopRequested, check_request, publish_request

try:
    import rclpy
except ImportError:
    rclpy = None


class StopHandoffTest(unittest.TestCase):
    def test_first_reason_is_preserved(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'stop.json'
            self.assertIsNone(check_request(path))
            trigger = {'reason': 'persistent_state_degradation', 'stamp_s': 574.4}
            self.assertTrue(publish_request(path, trigger))
            self.assertFalse(publish_request(path, {'reason': 'guard_process_error'}))
            self.assertEqual(json.loads(path.read_text()), trigger)
            with self.assertRaises(StopRequested) as raised:
                check_request(path)
            self.assertEqual(raised.exception.record, trigger)

    def test_alignment_requires_valid_gravity(self):
        for gravity in ([3.495, 0.023, -9.166], [0, 0, -9.8], [0, 0, 9.8]):
            with self.subTest(gravity=gravity):
                vector = gravity / np.linalg.norm(gravity)
                np.testing.assert_allclose(gravity_to_down(gravity).apply(vector), [0, 0, -1], atol=1e-12)
        for invalid in ([np.nan, 0, -9.8], [0, 0, 0]):
            with self.assertRaises(ValueError):
                gravity_to_down(invalid)

    def test_guard_preserves_trigger_and_aligned_trace(self):
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            (run/'p1/keyframes').mkdir(parents=True)
            (run/'evaluation').mkdir()
            (run/'resolved.json').write_text(json.dumps({'frames': {'sim_imu': [0]*6}}))
            (run/'p1/gravity_events.jsonl').write_text(json.dumps({
                'session_id': run.name, 'event': 'initialized', 'gravity_camera_init_m_s2': [0, 0, -9.8]}))
            (run/'evaluation/truth.csv').write_text('t,x,y,z,roll,pitch,yaw\n1,0,0,0,0,0,0\n2,0,0,0,0,0,0\n3,0,0,0,0,0,0\n')
            (run/'evaluation/control.csv').write_text('t,phase\n1,main_to_turn\n')
            (run/'p1/keyframes/states.csv').write_text(
                'stamp_ns,stage,x,y,z,qx,qy,qz,qw,vx,vy,vz\n'
                '1000000000,LIO,0,0,0,0,0,0,1,0,0,0\n'
                '2000000000,LIO,4,0,0,0,0,0,1,0,0,0\n'
                '3000000000,LIO,5,0,0,0,0,0,1,0,0,0\n')
            request = run/'online_guard_stop.json'
            self.assertEqual(monitor(run, request), 1)
            self.assertEqual(json.loads(request.read_text())['stamp_s'], 3.)
            trace = (run/'online_guard.csv').read_bytes()
            with self.assertRaises(FileExistsError):
                monitor(run, request)
            self.assertEqual((run/'online_guard.csv').read_bytes(), trace)

    @unittest.skipIf(rclpy is None, 'source ROS Humble to exercise real publisher shutdown')
    def test_controller_delivers_zero_before_ros_shutdown(self):
        import inspection
        from geometry_msgs.msg import Twist

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            output = root/'evaluation'
            resolved = root/'resolved.json'
            resolved.write_text('{}')
            stop = root/'online_guard_stop.json'
            reason = {'reason': 'persistent_state_degradation', 'stamp_s': 574.4}
            self.assertTrue(publish_request(stop, reason))
            delivered = []
            receivers = []

            class Survey:
                run = inspection.Mission.run

                def __init__(self, *_):
                    self.node = rclpy.create_node('guard_stop_test_controller')
                    self.sink = rclpy.create_node('guard_stop_test_receiver')
                    receivers.append(self.sink)
                    self.drive = self.node.create_publisher(Twist, '/estimator_guard_test/cmd_vel', 1)
                    self.sink.create_subscription(Twist, '/estimator_guard_test/cmd_vel',
                                                  lambda msg: delivered.append((msg.linear.x, msg.angular.z)), 1)
                    deadline = time.monotonic()+3.
                    while self.drive.get_subscription_count() < 1 and time.monotonic() < deadline:
                        time.sleep(.01)
                    self.t, self.pose = 1., np.zeros(3)
                    self.phases, self.static, self.static_violations, self.sensor_recoveries = [], {}, [], []
                    self.gyro_bias = 0.

                def ready(self):
                    return True

                def command(self, speed, yaw, *_):
                    msg = Twist()
                    msg.linear.x, msg.angular.z = float(speed), float(yaw)
                    self.drive.publish(msg)
                    rclpy.spin_once(self.sink, timeout_sec=.5)

            def recorder(*_):
                (output/'evaluation_ready').touch()
                return SimpleNamespace(poll=lambda: 0)

            stage = SimpleNamespace(name='initialize', mode='stop', goal=0., axis=0., center=0., speed=0.)
            with (patch.object(inspection, 'Mission', Survey), patch.object(inspection, 'plan', return_value=[stage]),
                  patch.object(inspection.subprocess, 'Popen', side_effect=recorder),
                  patch.object(inspection.subprocess, 'run'),
                  patch.object(sys, 'argv', ['inspection.py', str(output), '--resolved', str(resolved),
                                            '--stop-request', str(stop)]), self.assertRaises(SystemExit)):
                inspection.main()
            for node in receivers:
                node.destroy_node()
            self.assertEqual(delivered, [(0., 0.)])
            report = json.loads((output/'mission.json').read_text())
            self.assertFalse(report['completed'])
            self.assertEqual(report['guard_stop']['request'], reason)
            self.assertTrue(report['guard_stop']['zero_published'])
            self.assertTrue(report['guard_stop']['zero_delivery_acknowledged'])
            self.assertFalse(rclpy.ok())


if __name__ == '__main__':
    unittest.main()
