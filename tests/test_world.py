import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location(
    'world', Path(__file__).resolve().parents[1] / 'tools' / 'world.py')
world = importlib.util.module_from_spec(spec)
spec.loader.exec_module(world)


class WorldTest(unittest.TestCase):
    def test_real_openings_and_full_width_vehicle(self):
        tree, metadata = world.generate('03', 'standard', 42)
        self.assertEqual(metadata['robot']['width'], 0.60)
        for branch in metadata['branches']:
            self.assertAlmostEqual(branch['width'], 0.8)
            self.assertGreaterEqual(branch['length'], 10)
            self.assertFalse(any(
                box['x0'] < branch['x'] < box['x1']
                for box in metadata['wall_segments'][str(branch['side'])]))
        self.assertIsNotNone(tree.find('.//plugin[@name="gz::sim::systems::TrackedVehicle"]'))

    def test_camera_profile_and_sensor_frame(self):
        tree, meta = world.generate('01', 'low', 42)
        self.assertEqual(tree.findtext('.//sensor[@name="camera"]/camera/image/width'), '640')
        self.assertAlmostEqual(meta['camera']['fx'], 648.8774501219765)
        self.assertEqual(tree.findtext('.//sensor[@name="imu"]/update_rate'), '200')
        self.assertEqual(meta['lidar']['subframes'], 2)
        self.assertEqual(len(meta['branches']), 0)

    def test_seed_repeatability(self):
        self.assertEqual(world.generate('03', 'low', 42)[1], world.generate('03', 'low', 42)[1])
