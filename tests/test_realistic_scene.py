"""Ray-intersect actual exported vault triangles (also the collision mesh)."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
import realistic_scene as real


def triangles(path):
    root = ET.parse(path)
    pos = list(map(float, root.find(".//{*}float_array[@id='posArray']").text.split()))
    pts = [tuple(pos[i:i+3]) for i in range(0, len(pos), 3)]
    ids = list(map(int, root.find('.//{*}triangles/{*}p').text.split()))[::3]
    return [[pts[i] for i in ids[j:j+3]] for j in range(0, len(ids), 3)]


def nearest(faces, origin, axis, direction=1):
    # Barycentric intersection of an axis ray and projected triangles.
    x, y = (axis+1)%3, (axis+2)%3
    hits = []
    for a, b, c in faces:
        bx, by, cx, cy = b[x]-a[x], b[y]-a[y], c[x]-a[x], c[y]-a[y]
        determinant = bx*cy-by*cx
        if abs(determinant) < 1e-12:
            continue
        dx, dy = origin[x]-a[x], origin[y]-a[y]
        u, v = (dx*cy-dy*cx)/determinant, (bx*dy-by*dx)/determinant
        dist = direction*(a[axis]+u*(b[axis]-a[axis])+v*(c[axis]-a[axis])-origin[axis])
        if u >= -1e-6 and v >= -1e-6 and u+v <= 1+1e-6 and dist > 1e-5:
            hits.append(dist)
    return min(hits, default=math.inf)


class RealisticGeometry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.world = ET.Element('world')
        cls.scene = real.scene_config('real-short')
        real.build(cls.world, cls.scene, 42, cls.temp.name)
        cls.folder = Path(cls.temp.name)/'scene_assets'
        cls.vault = triangles(cls.folder/'vault.dae')

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_branch_clearance_and_intersection(self):
        # Test all the way through the junction at vehicle roof and deck height
        # and near the upright branch spring line. Nominal opening is 800 mm.
        s, g = 12., self.scene['grade']
        for y in (1.001, 1.07, 1.145, 8., 25.8):
            for z in (.45, 1.02, 1.58):
                origin = (s, y, s*g+z)
                self.assertAlmostEqual(nearest(self.vault, origin, 0, 1), .4, places=5)
                self.assertAlmostEqual(nearest(self.vault, origin, 0, -1), .4, places=5)
        for dx in (-.399, -.30, 0., .31, .399):
            x = s+dx
            self.assertAlmostEqual(nearest(self.vault, (x,0,x*g+.90), 1), 26., places=5)
            for y in (.13, .65, .84, .98, 1.13, 7.):
                main = 1+math.sqrt(max(0,1-y*y)) if y <= 1 else 0.
                branch = 1.6+math.sqrt(.4**2-dx**2)
                measured = nearest(self.vault, (x,y,x*g+.2), 2)+.2
                # The discretized curve is bounded by the mesh error.
                self.assertAlmostEqual(measured, max(main, branch), delta=.0035)
        for x in (s-.42,s+.42):
            self.assertAlmostEqual(nearest(self.vault, (x,0,x*g+.9), 1), 1., places=5)

    def test_main_and_terminal(self):
        for s in (2., 90.):
            z = s*self.scene['grade']
            for direction in (-1,1):
                self.assertAlmostEqual(nearest(self.vault, (s,0,z+.80), 1, direction), 1., places=5)
            for y in (.0,.31,.63,.98):
                self.assertAlmostEqual(nearest(self.vault, (s,y,z+.2), 2)+.2,
                                       1+math.sqrt(1-y*y), delta=.0035)
        self.assertAlmostEqual(nearest(self.vault, (98,0,.9), 0), 2., places=6)
        # Depth intersections alone cannot detect a back-facing cap in Ogre2.
        # Find its front skin, excluding the longitudinal shell end rims.
        end = self.scene['length']
        floor_z = end*self.scene['grade']
        cap = [tri for tri in self.vault
               if all(abs(p[0]-end)<1e-6 and abs(p[1])<=1.000001
                      and floor_z-1e-6<=p[2]<=floor_z+2.000001 for p in tri)
               and min(p[2] for p in tri)<floor_z+1e-6
               and max(p[1] for p in tri)-min(p[1] for p in tri)>1e-6]
        areas = [((b[1]-a[1])*(c[2]-a[2])-(b[2]-a[2])*(c[1]-a[1]))/2 for a,b,c in cap]
        self.assertTrue(areas and all(area < 0 for area in areas))
        self.assertAlmostEqual(-sum(areas), 2+math.pi/2, delta=.002)

    def test_sensor_skin_and_physical_bed(self):
        model = self.world.find("model[@name='shallow_water']")
        self.assertIsNone(model.find('.//collision'))
        self.assertEqual(model.findtext('.//visibility_flags'), '2')
        self.assertEqual(model.findtext('.//laser_retro'), '937')
        self.assertIsNotNone(model.find("plugin[@name='culvert::WaterSurface']"))
        self.assertTrue(self.world.findall(".//collision[@name='bed_branch_0']"))
        self.assertEqual(self.world.findtext(".//collision[@name='vault_collision']/geometry/mesh/uri"),
                         self.world.findtext(".//visual[@name='vault']/geometry/mesh/uri"))
        self.assertEqual([l.get('name') for l in self.world.findall('light')], ['portal_daylight'])
        for field in ('uri', 'albedo_map','normal_map'):
            for uri in self.world.findall('.//'+field):
                self.assertTrue((Path(self.temp.name)/uri.text).is_file())
        floor, water = [triangles(self.folder/f) for f in ('floor.dae','water.dae')]
        for x, y in [(-4., .3), (2., -.42), (97., .63), (12.2, 24.)]:
            origin = (x,y,-1.)
            bottom = nearest(floor, origin, 2)-1.
            self.assertAlmostEqual(bottom, x*self.scene['grade'], places=6)
            self.assertAlmostEqual(nearest(water, origin, 2)-1.-bottom, .10, places=6)
        bed = self.world.find(".//collision[@name='bed_main_0']")
        self.assertEqual(float(bed.findtext('surface/friction/ode/mu')), self.scene['wet_bed_mu'])

    def test_closed_gate_and_layout_variants(self):
        scene = real.scene_config('real-full', dict(branch_count=4, grade=-.01, alignment='gentle',
                                  branch_chainages=[300.,760.,1250.,2100.], gate='closed',
                                  water_visible=False, water_lidar='bottom'))
        world = ET.Element('world')
        with tempfile.TemporaryDirectory() as run:
            real.build(world, scene, 44, run)
            self.assertIsNone(world.find("model[@name='shallow_water']"))
            for n in (0,4,9):
                pose = [float(v) for v in world.findtext(f".//collision[@name='gate_bar_{n}_collision']/pose").split()]
                self.assertAlmostEqual(pose[0], -.085, places=5)
                self.assertAlmostEqual(pose[5], 0, places=5)
            for n in (0,4,9):
                pose = [float(v) for v in self.world.findtext(f".//collision[@name='gate_bar_{n}_collision']/pose").split()]
                self.assertGreater(pose[1], 1.)
        self.assertEqual(scene['branches'][0]['x'], 300.)
        x,y,z,yaw = real.centerline_pose(scene, scene['length'])
        self.assertGreater(y, 0)
        self.assertLess(x, scene['length'])
        self.assertAlmostEqual(z, -25.)
        self.assertAlmostEqual(yaw, math.radians(8))


if __name__ == '__main__':
    unittest.main()
