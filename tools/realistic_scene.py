"""Metric S1.1 culvert shells, analytic branch unions and local visual assets."""
import math
from pathlib import Path
import random
import shutil
import xml.etree.ElementTree as ET


SURFACES = Path(__file__).resolve().parents[1] / 'config' / 'surfaces'
WATER_BIT = 2


def scene_config(name, overrides=None):
    """Build a resolved runtime scene, with survey unknowns kept explicit."""
    if name not in ('real-short', 'real-full'):
        raise ValueError('unknown real culvert scale')
    full = name == 'real-full'
    scene = dict(length=2500.0 if full else 100.0, width=2., height=2.,
                 ambient=.04, grade=.005, alignment='straight', gate='open',
                 water_visible=True, water_lidar='surface', water_dynamic=True,
                 water_depth=.10, wet_bed_mu=.72, branch_length=25., branch_height=2.,
                 branch_count=5 if full else 1, spawn_s=1.25, bend_angle_deg=8.,
                 obstacles=[], features=False, projection_target=False)
    scene.update({k: v for k, v in (overrides or {}).items() if v is not None})
    length, count = scene['length'], scene['branch_count']
    if (scene['width'] != 2. or scene['height'] != 2.
            or not math.isfinite(length) or not (80 <= length <= 120 if not full else length >= 80)
            or count not in ((4, 5) if full else (1,))
            or not 20 <= scene['branch_length'] <= 30
            or not 1.4 <= scene['branch_height'] <= 2.
            or not math.isfinite(scene['grade']) or abs(scene['grade']) > .01
            or scene['alignment'] not in ('straight', 'gentle')
            or scene['gate'] not in ('open', 'closed')
            or scene['water_lidar'] not in ('bottom', 'surface')
            or not 0 < scene['water_depth'] < .3 or scene['wet_bed_mu'] <= 0):
        raise ValueError('invalid real culvert dimensions or environment settings')
    positions = scene.get('branch_chainages', [400.*i for i in range(1, count+1)] if full else [12.])
    sides = scene.get('branch_sides', [1 if i % 2 == 0 else -1 for i in range(count)])
    if (len(positions) != count or len(sides) != count or
            any(not math.isfinite(p) or not 2 < p < length-2 for p in positions) or
            any(b-a < 2 for a, b in zip(positions, positions[1:])) or
            any(side not in (-1, 1) for side in sides)):
        raise ValueError('invalid branch chainages or sides')
    scene['branches'] = [dict(x=p, side=side, width=.8, length=scene['branch_length'],
                              height=scene['branch_height']) for p, side in zip(positions, sides)]
    # Put the alternative alignment in the largest uninterrupted interval so
    # all 90-degree junctions retain their metric local Cartesian sections.
    edges = [0., *positions, length]
    a, b = max(zip(edges, edges[1:]), key=lambda span: span[1]-span[0])
    scene['bend_start'], scene['bend_end'] = a+.2*(b-a), a+.8*(b-a)
    if (not math.isfinite(scene['bend_angle_deg']) or not 0 < abs(scene['bend_angle_deg']) <= 20
            or not 0 <= scene['spawn_s'] <= length):
        raise ValueError('invalid bend angle or spawn chainage')
    x, y, z, yaw = centerline_pose(scene, scene['spawn_s'])
    scene['spawn'] = [x, y, z+.008, yaw]
    scene['field_unknowns'] = dict(surveyed_grade=None, flow_speed_mps=None,
                                   flow_direction=None, surveyed_alignment=None,
                                   actual_branch_layout=None, actual_branch_height=None,
                                   wet_friction=None, interior_material=None)
    scene['assumptions'] = dict(branch_layout='synthetic perpendicular branches',
                                grade='dz per horizontal plan chainage',
                                branch_bed='continues main crossfall across opening',
                                water='local vertical depth above the bed; moving lighting normals',
                                shell_thickness_m=.14, branch_roof_radius_m=.4,
                                branch_wall_height_m=scene['branch_height']-.4)
    return scene


def centerline_pose(scene, s):
    """Plan chainage and horizontal local-left frame, with constant dz/ds."""
    if scene['alignment'] == 'straight' or s <= scene['bend_start']:
        return s, 0., s*scene['grade'], 0.
    a, b = scene['bend_start'], scene['bend_end']
    k = math.radians(scene['bend_angle_deg'])/(b-a)
    theta = (min(s, b)-a)*k
    extra = max(0., s-b)
    return (a+math.sin(theta)/k+extra*math.cos(theta),
            (1-math.cos(theta))/k+extra*math.sin(theta), s*scene['grade'], theta)


def _node(parent, tag, val=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if val is not None:
        node.text = (' '.join(format(float(v), '.10g') for v in val)
                     if isinstance(val, (list, tuple)) else str(val))
    return node


def _at(scene, s, y, z):
    x0, y0, z0, yaw = centerline_pose(scene, s)
    return x0-math.sin(yaw)*y, y0+math.cos(yaw)*y, z0+z


def _cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


class Mesh:
    """Indexed Collada mesh; per-face normals and UVs keep contact/render geometry aligned."""
    def __init__(self):
        self.positions, self.normals, self.uvs, self.faces = {}, {}, {}, []

    def face(self, points, tex, facing):
        for a, b, c in ((0, 1, 2), (0, 2, 3)) if len(points) == 4 else ((0, 1, 2),):
            indices = [a, b, c]
            d = [tuple(v-u for u, v in zip(points[a], points[i])) for i in (b, c)]
            normal = _cross(*d)
            length = math.sqrt(sum(v*v for v in normal))
            if length < 1e-10:
                continue
            direction = 1 if sum(v*w for v, w in zip(normal, facing)) > 0 else -1
            if direction < 0:
                indices.reverse()
            n = tuple(round(direction*v/length, 7) for v in normal)
            ni = self.normals.setdefault(n, len(self.normals))
            for i in indices:
                pos = tuple(round(v, 7) for v in points[i])
                uv = tuple(round(v, 7) for v in tex[i])
                self.faces.extend((self.positions.setdefault(pos, len(self.positions)), ni,
                                   self.uvs.setdefault(uv, len(self.uvs))))

    def save(self, path):
        # Z-up metres, with explicit normals on every triangle for Ogre and UV
        # coordinates in physical units to maintain texel density at both scales.
        root = ET.Element('COLLADA', xmlns='http://www.collada.org/2005/11/COLLADASchema', version='1.4.1')
        asset = _node(root, 'asset')
        _node(asset, 'unit', name='meter', meter='1')
        _node(asset, 'up_axis', 'Z_UP')
        mesh = _node(_node(_node(root, 'library_geometries'), 'geometry', id='shape', name='shape'), 'mesh')
        for name, data, fields in [('pos', self.positions, 'XYZ'), ('norm', self.normals, 'XYZ'), ('uv', self.uvs, 'ST')]:
            source = _node(mesh, 'source', id=name)
            values = ' '.join(format(i, '.8f').rstrip('0').rstrip('.') or '0' for row in data for i in row)
            _node(source, 'float_array', values, id=name+'Array', count=str(len(data)*len(fields)))
            acc = _node(_node(source, 'technique_common'), 'accessor', source='#'+name+'Array',
                        count=str(len(data)), stride=str(len(fields)))
            for field in fields:
                _node(acc, 'param', name=field, type='float')
        _node(_node(mesh, 'vertices', id='vtx'), 'input', semantic='POSITION', source='#pos')
        triangles = _node(mesh, 'triangles', count=str(len(self.faces)//9))
        for n, sem, src in [(0, 'VERTEX', '#vtx'), (1, 'NORMAL', '#norm'), (2, 'TEXCOORD', '#uv')]:
            _node(triangles, 'input', semantic=sem, source=src, offset=str(n), **({'set': '0'} if n == 2 else {}))
        _node(triangles, 'p', ' '.join(map(str, self.faces)))
        vs = _node(_node(root, 'library_visual_scenes'), 'visual_scene', id='Scene')
        _node(_node(vs, 'node', id='part', name='part'), 'instance_geometry', url='#shape')
        _node(_node(root, 'scene'), 'instance_visual_scene', url='#Scene')
        ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def _model(world, name, link):
    model = _node(world, 'model', name=name)
    _node(model, 'static', 'true')
    return model, _node(model, 'link', name=link)


def _material(visual, color, texture=None, normal=None, rough=.86, metal=0.):
    m = _node(visual, 'material')
    for key in ('ambient', 'diffuse'):
        _node(m, key, color)
    _node(m, 'specular', (.055, .06, .055, 1) if normal else (.06, .06, .06, 1))
    if texture or normal:
        pbr = _node(_node(m, 'pbr'), 'metal')
        _node(pbr, 'roughness', rough)
        _node(pbr, 'metalness', metal)
        if texture:
            _node(pbr, 'albedo_map', 'scene_assets/'+texture)
        if normal:
            _node(pbr, 'normal_map', 'scene_assets/'+normal)


def _shape(parent, name, geometry, pos=None, size=None, color=None, collide=False):
    if collide:
        node = _node(parent, 'collision', name=name)
    else:
        node = _node(parent, 'visual', name=name)
        if color:
            _material(node, color)
    if pos is not None:
        _node(node, 'pose', pos)
    g = _node(_node(node, 'geometry'), 'mesh' if geometry.endswith('.dae') else geometry)
    if geometry.endswith('.dae'):
        _node(g, 'uri', 'scene_assets/'+geometry)
    else:
        _node(g, 'size', size)
    return node


def _box(parent, name, pos, size, color, collide=True):
    if collide:
        _shape(parent, name+'_collision', 'box', pos, size, collide=True)
    return _shape(parent, name, 'box', pos, size, color)


def _bed(solid, name, pos, size, friction):
    collision = _shape(solid, name, 'box', pos, size, collide=True)
    ode = _node(_node(_node(collision, 'surface'), 'friction'), 'ode')
    _node(ode, 'mu', friction)
    _node(ode, 'mu2', friction)


def _range(a, b, n):
    return [a+(b-a)*i/n for i in range(n+1)]


def _water_uv(s, y, z):
    # Same physical area as the irregular crest field in realistic_textures.
    return (s/3.67, y/2.23)


def _branch_angles():
    # Denser near the spring lines; a small radial error on a near-vertical
    # facet otherwise causes centimetres of vertical error at the jamb.
    ends = (.012, .027, .046, .069, .096)
    return sorted(set(_range(0., math.pi, 32)) | set(ends) | {math.pi-a for a in ends})


def _surface(mesh, scene, rows, facing, uv, outer=None):
    """Rows are in (chainage, local left, local height). Offset per patch is
    outside the usable volume. End rims close the thickness at each patch."""
    def quad(p, direction, coords=None):
        _, _, _, yaw = centerline_pose(scene, p[0][0])
        dx, dy, dz = direction
        world_dir = (dx*math.cos(yaw)-dy*math.sin(yaw), dx*math.sin(yaw)+dy*math.cos(yaw), dz)
        mesh.face([_at(scene, *pt) for pt in p], [uv(*pt) for pt in (coords or p)], world_dir)

    def offset(p):
        return tuple(a+b for a, b in zip(p, outer))

    for i in range(len(rows)-1):
        for j in range(len(rows[0])-1):
            p = [rows[i][j], rows[i+1][j], rows[i+1][j+1], rows[i][j+1]]
            quad(p, facing)
            if outer:
                quad([offset(pt) for pt in p], tuple(-v for v in facing), p)
    if outer:
        rim = [*rows[0], *[r[-1] for r in rows[1:]], *rows[-1][-2::-1],
               *[r[0] for r in rows[-2:0:-1]], rows[0][0]]
        for a, b in zip(rim, rim[1:]):
            axis = tuple(y-x for x, y in zip(a, b))
            quad([a, b, offset(b), offset(a)], _cross(axis, outer))


def _main_stations(scene):
    stations = {0., scene['length']}
    if scene['alignment'] == 'gentle':
        a, b = scene['bend_start'], scene['bend_end']
        stations.update(_range(a, b, max(8, math.ceil((b-a)/4))))
    for b in scene['branches']:
        stations.update((b['x']-.4, b['x']+.4))
    return sorted(stations)


def _geometry(scene, solid):
    shell, floor, water = Mesh(), Mesh(), Mesh()
    segs = {}
    stations = _main_stations(scene)
    # UVs have metric longitudinal density. Walls use height for damp staining,
    # roofs blend continuously away from the spring line across each arch.
    def wall_uv(s, y, z):
        return (s/7.7+.15*math.sin(.023*s)+(.43 if y < 0 else 0), z/2.18)

    def roof_uv(s, y, z):
        return (s/7.7+.15*math.sin(.023*s), (z+.31*abs(y))/2.65)

    def bed_uv(s, y, z):
        return (s/3.31, y/2.21)

    def deck(a, b, half, mesh, height, uv):
        rows = [[(s, -half, height), (s, half, height)] for s in (a, b)]
        _surface(mesh, scene, rows, (0, 0, 1), uv)

    for n, (a, b) in enumerate(zip(stations, stations[1:])):
        start, end = _at(scene, a, 0, 0), _at(scene, b, 0, 0)
        dx, dy, dz = (v-u for u, v in zip(start, end))
        yaw, pitch = math.atan2(dy, dx), -math.atan2(dz, math.hypot(dx, dy))
        thick = .13
        center = [(u+v)/2 for u, v in zip(start, end)]
        center[0] -= .5*thick*math.sin(pitch)*math.cos(yaw)
        center[1] -= .5*thick*math.sin(pitch)*math.sin(yaw)
        center[2] -= .5*thick*math.cos(pitch)
        before, after = (centerline_pose(scene, s)[3] for s in (a, b))
        # A rotated joint between bed slabs opens a wedge at the outside
        # radius. Extend both ends far enough to support the whole width.
        seam = .002 + 2.04*math.tan(abs(after-before)/2)
        _bed(solid, f'bed_main_{n}', (*center, 0, pitch, yaw),
             (math.sqrt(dx*dx+dy*dy+dz*dz)+seam, 2.04, thick), scene['wet_bed_mu'])
        deck(a, b, 1., floor, 0., bed_uv)
        deck(a, b, 1.025, water, scene['water_depth'], _water_uv)

    for side in (-1, 1):
        slots = [br for br in scene['branches'] if br['side'] == side]
        segs[str(side)] = []
        for a, b in zip([0.]+[br['x']+.4 for br in slots],
                        [br['x']-.4 for br in slots]+[scene['length']]):
            segs[str(side)].append(dict(x0=a, x1=b))
        for a, b in zip(stations, stations[1:]):
            branch = next((br for br in slots if a < br['x'] < b), None)
            ring = .4
            spring = scene['branch_height']-ring
            join = math.acos(max(-1., min(1., spring-1)))
            if branch:
                samples = [(branch['x']-ring*math.cos(t), spring+ring*math.sin(t))
                           for t in _branch_angles()]
                rows = []
                for s, h in samples:
                    cut = math.acos(max(-1., min(1., h-1)))
                    rows.append([(s, side*math.sin(t), 1+math.cos(t)) for t in _range(0., cut, 16)])
                _surface(shell, scene, rows, (0, -side*.25, -1), roof_uv, (0, 0, .14))
                # Beyond the exact intersection of vaults the higher branch
                # roof is the interior boundary, through the whole wall depth.
                rows = [[(s, side*math.sqrt(max(0., 1-(h-1)**2)), h),
                         (s, side*(1+branch['length']), h)] for s, h in samples]
                buv = lambda s, y, z: (abs(y)/7.7, (z+.24*(s-branch['x']))/2.45)
                _surface(shell, scene, rows, (0, 0, -1), buv, (0, 0, .14))
                for edge in (-1, 1):
                    s = branch['x']+edge*ring
                    rows = [[(s, side*math.sin(t), 1+math.cos(t)), (s, side*math.sin(t), spring)]
                            for t in _range(join, math.pi/2, 10)]
                    # At the boundary of the main sidewall (y=1), the wall
                    # rises above z=1 only. The lower part starts outside the
                    # main corridor and is supplied by the branch walls below.
                    _surface(shell, scene, rows, (-edge, 0, 0), buv, (.14*edge, 0, 0))
                    rows = [[(s, side*y, 0), (s, side*y, spring)] for y in (1., 1+branch['length'])]
                    _surface(shell, scene, rows, (-edge, 0, 0),
                             lambda s, y, z: (abs(y)/7.7, z/2.18), (.14*edge, 0, 0))
            else:
                angles = _range(0, join, 16) + _range(join, math.pi/2, 10)[1:]
                rows = [[(s, side*math.sin(t), 1+math.cos(t)) for t in angles] for s in (a, b)]
                _surface(shell, scene, rows, (0, -side*.25, -1), roof_uv, (0, 0, .14))
                rows = [[(s, side, 0), (s, side, 1)] for s in (a, b)]
                _surface(shell, scene, rows, (0, -side, 0), wall_uv, (0, side*.14, 0))

    for i, branch in enumerate(scene['branches']):
        s, side, length = branch['x'], branch['side'], branch['length']
        y0, y1 = side, side*(1+length)
        for mesh, z, pad, uv in ((floor, 0., 0., bed_uv), (water, scene['water_depth'], .026, _water_uv)):
            # No overlapping water mesh over the main bed; reduce z-fighting
            # by keeping one shared edge at the outer boundary of main water.
            start_y = side*(1+pad) if pad else y0
            rows = [[(s+dx, start_y, z), (s+dx, y1+side*pad, z)] for dx in (-.4-pad, .4+pad)]
            _surface(mesh, scene, rows, (0, 0, 1), uv)
        x, y, z = _at(scene, s, (y0+y1)/2, 0)
        yaw = centerline_pose(scene, s)[3]
        pitch = -math.atan(scene['grade'])
        _bed(solid, f'bed_branch_{i}',
             (x-.065*math.sin(pitch)*math.cos(yaw), y-.065*math.sin(pitch)*math.sin(yaw),
              z-.065*math.cos(pitch), 0, pitch, yaw),
             (.84/math.cos(pitch), length+.008, .13), scene['wet_bed_mu'])
        rows = [[(s-.4*math.cos(t), y1, 0.), (s-.4*math.cos(t), y1,
                 branch['height']-.4+.4*math.sin(t))] for t in _branch_angles()]
        _surface(shell, scene, rows, (0, -side, 0), lambda s,y,z: (s/7.7, z/2.18), (0, side*.14, 0))
    end = scene['length']
    rows = [[(end, math.sin(t), 0), (end, math.sin(t), 1+math.cos(t))]
            for t in _range(-math.pi/2, math.pi/2, 54)]
    _surface(shell, scene, rows, (-1, 0, 0), lambda s,y,z: (y/7.7, z/2.18), (.14, 0, 0))
    return shell, floor, water, segs


def _portal(world, solid, scene, floor, water, rng):
    """Weathered concrete headwall, hinged barred gate and short open channel."""
    facade, vegetation = Mesh(), Mesh()
    def front_uv(s, y, z):
        return (y/4.7+.48, z/3.5)
    rows = [[(0, math.sin(t), 1+math.cos(t)), (0, math.sin(t), 3.28)]
            for t in _range(-math.pi/2, math.pi/2, 52)]
    _surface(facade, scene, rows, (-1, 0, 0), front_uv, (.23, 0, 0))
    for side in (-1, 1):
        rows = [[(0, side*y, -.12), (0, side*y, 3.28)] for y in (1., 3.4)]
        _surface(facade, scene, rows, (-1, 0, 0), front_uv, (.23, 0, 0))
    # The hydraulic reach and its deck are finite. Banks / rails stay outside
    # the entrance clearance. No sun or directional light leaks into the vault.
    for mesh, z, pad in ((floor, 0., 0.), (water, scene['water_depth'], .025)):
        rows = [[(s, -1.52-pad, z), (s, 1.52+pad, z)] for s in (-8.5, 0.)]
        uv = _water_uv if mesh is water else lambda s,y,z: (s/3.31, y/2.21)
        _surface(mesh, scene, rows, (0, 0, 1), uv)
    pitch = -math.atan(scene['grade'])
    _bed(solid, 'bed_exterior_0', (-4.25-.065*math.sin(pitch), 0, -4.25*scene['grade']-.065*math.cos(pitch),
         0, pitch, 0), (8.5/math.cos(pitch)+.002, 3.08, .13), scene['wet_bed_mu'])
    for side in (-1, 1):
        rows = [[(s, 1.52*side, 0), (s, 1.52*side, 1.45)] for s in (-8.5, 0.)]
        _surface(facade, scene, rows, (0, -side, 0), lambda s,y,z: (s/4.1, z/2.5), (0, .24*side, 0))
        _box(solid, f'bank_{side}', (-4.25, 2.52*side, .68-4.25*scene['grade'], 0,pitch,0),
             (8.5, 1.56, 1.42), (.29,.29,.20,1))
        blue, white = (.16,.37,.61,1), (.78,.80,.77,1)
        for i in range(7):
            x = -.46-1.25*i
            base = 1.42+x*scene['grade']
            _box(solid, f'railpost_{side}_{i}', (x,side*1.72,base+.43,0,0,0),
                 (.052,.052,.86), blue)
        for i, (h, c) in enumerate(((1.86, white), (2.23, blue))):
            _box(solid, f'crossrail_{side}_{i}', (-4.21,side*1.72,h-4.21*scene['grade'],0,pitch,0),
                 (7.6,.038,.047), c)
        # Small individual leaflets cluster around arching stems on both banks.
        for i in range(42):
            base = (rng.uniform(-8.3,.15), side*rng.uniform(1.87,3.1), 1.39)
            angle, height = rng.uniform(0, math.tau), rng.uniform(.18,.67)
            lean = rng.uniform(.10,.29)
            stem = []
            for t in _range(0, 1., 4):
                x = base[0]+t*t*lean*math.cos(angle)
                y = base[1]+t*t*lean*math.sin(angle)
                radius = .0045-.0025*t
                stem.append([(x+radius*math.cos(a), y+radius*math.sin(a), base[2]+t*height)
                             for a in _range(0, math.tau, 3)])
            for lo, hi in zip(stem, stem[1:]):
                for k in range(3):
                    facing = (math.cos((k+.5)*math.tau/3), math.sin((k+.5)*math.tau/3), 0)
                    vegetation.face([lo[k],lo[k+1],hi[k+1],hi[k]],
                                    [(0,0),(1,0),(1,1),(0,1)], facing)
            for j in range(2, 13):
                t = j/13
                sx = base[0]+t*t*lean*math.cos(angle)
                sy = base[1]+t*t*lean*math.sin(angle)
                sz = base[2]+t*height
                ang = angle + (1 if j%2 else -1)*.98
                span = (1-.48*t)*rng.uniform(.055,.13)
                dx, dy = span*math.cos(ang), span*math.sin(ang)
                pts = [(sx,sy,sz), (sx+.56*dx-.17*dy,sy+.56*dy+.17*dx,sz+.018),
                       (sx+dx,sy+dy,sz-.010), (sx+.56*dx+.17*dy,sy+.56*dy-.17*dx,sz+.018)]
                # Both sides are visible when looking down into the channel.
                tex = [(0,0),(.5,1),(1,0),(.5,-1)]
                for facing in ((0, 0, 1),(0, 0, -1)):
                    vegetation.face(pts, tex, facing)
    # Hinge at the left jamb. The open leaf swings toward the exterior and
    # lies parallel to the channel. The closed leaf has matching solid bars.
    opened = scene['gate'] == 'open'
    hinge = (-.085, 1.13)
    angle = -math.pi/2 if opened else 0.
    yellow = (.68,.48,.12,1)
    def gatepos(y, z):
        d = y-hinge[1]
        return (hinge[0]-math.sin(angle)*d, hinge[1]+math.cos(angle)*d, z,0,0,angle)
    for i, offset in enumerate(_range(-1.09,1.09,9)):
        _box(solid, f'gate_bar_{i}', gatepos(offset,1.10), (.039,.033,2.14), yellow)
    for i, z in enumerate((.045, 2.15)):
        _box(solid, f'gate_rail_{i}', gatepos(0.,z), (.046,2.23,.044), yellow)
    for i, z in enumerate((.33, 1.74)):
        _box(solid, f'gate_hinge_{i}', (-.065,1.135,z,0,0,0),(.135,.10,.14), yellow)
    light = _node(world, 'light', type='point', name='portal_daylight')
    _node(light, 'pose', (-3.8,-.4,3.45,0,0,0))
    _node(light, 'diffuse', (.91,.94,.95,1))
    _node(light, 'specular', (.26,.26,.26,1))
    _node(light, 'cast_shadows', 'true')
    att = _node(light, 'attenuation')
    for k,v in dict(range=9., constant=.58, linear=.030, quadratic=.075).items():
        _node(att,k,v)
    return facade, vegetation


def build(world, scene, seed, output_dir):
    """Write portable meshes and maps next to world.sdf; append only real environment entities."""
    if output_dir is None:
        raise ValueError('real culverts need an output_dir for their geometry and material maps')
    folder = Path(output_dir)/'scene_assets'
    folder.mkdir(parents=True, exist_ok=True)
    for name in ('concrete.png','facade.png','bed.png','ripples.png'):
        shutil.copyfile(SURFACES/name, folder/name)
    _, solid = _model(world, 'culvert_structure', 'shell')
    shell, bed, water, segments = _geometry(scene, solid)
    facade, plants = _portal(world, solid, scene, bed, water, random.Random(seed))
    for name, mesh, color, texture, collision in (
            ('vault', shell, (.75,.75,.75,1), 'concrete.png', True),
            ('floor', bed, (.69,.68,.65,1), 'bed.png', False),
            ('headwall', facade, (.90,.90,.88,1), 'facade.png', True),
            ('shrubs', plants, (.18,.28,.12,1), None, False)):
        mesh.save(folder/(name+'.dae'))
        if collision:
            _shape(solid, name+'_collision', name+'.dae', collide=True)
        visual = _shape(solid, name, name+'.dae')
        _material(visual, color, texture)
    if scene['water_visible'] or scene['water_lidar'] == 'surface':
        water.save(folder/'water.dae')
        model, link = _model(world,'shallow_water','skin')
        visual = _shape(link, 'water_surface', 'water.dae')
        _node(visual, 'visibility_flags', WATER_BIT)
        _node(visual, 'laser_retro', 937)
        _node(visual, 'cast_shadows', 'false')
        _node(visual, 'transparency', .49)
        _material(visual, (.20,.23,.21,1), normal='ripples.png', rough=.56, metal=0.)
        if scene['water_dynamic']:
            plugin = _node(model, 'plugin', name='culvert::WaterSurface', filename='libculvert_water.so')
            _node(plugin, 'excursion_m', .018)
            _node(plugin, 'frequency_hz', .38)
    return segments
