"""Generate a self-contained SDF, calibration metadata and static TF from one input."""
import argparse
import copy
import json
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def add(parent, tag, value=None, **attrs):
    el = ET.SubElement(parent, tag, attrs)
    if value is not None:
        if isinstance(value, (list, tuple)):
            value = ' '.join(str(part) for part in value)
        el.text = str(value).lower() if isinstance(value, bool) else str(value)
    return el


def plugin(parent, name, library=None, **params):
    el = add(parent, 'plugin', name='gz::sim::systems::' + name,
             filename='gz-sim-' + library + '-system')
    for key, value in params.items():
        add(el, key, value)
    return el


def box(parent, name, pos, size, color, collide=True, friction=None):
    if collide:
        collision = add(parent, 'collision', name=name + '_collision')
        add(collision, 'pose', pos)
        add(add(add(collision, 'geometry'), 'box'), 'size', size)
        if friction is not None:
            surface = add(collision, 'surface')
            ode = add(add(surface, 'friction'), 'ode')
            add(ode, 'mu', friction)
            add(ode, 'mu2', friction * 0.64)
            add(add(add(surface, 'contact'), 'ode'), 'max_vel', 0.3)
    visual = add(parent, 'visual', name=name + '_visual')
    add(visual, 'pose', pos)
    add(add(add(visual, 'geometry'), 'box'), 'size', size)
    material = add(visual, 'material')
    add(material, 'ambient', color)
    add(material, 'diffuse', color)


def inertial(link, mass, size, height):
    item = add(link, 'inertial')
    add(item, 'pose', (0, 0, height, 0, 0, 0))
    add(item, 'mass', mass)
    inertia = add(item, 'inertia')
    a, b, c = size
    for key, value in zip(('ixx', 'iyy', 'izz'),
                          (b*b + c*c, a*a + c*c, a*a + b*b)):
        add(inertia, key, mass * value / 12)
    for key in ('ixy', 'ixz', 'iyz'):
        add(inertia, key, 0)


def transpose(m):
    return [m[row + 3*col] for row in range(3) for col in range(3)]


def mul(a, b):
    return [sum(a[3*r+k] * b[3*k+c] for k in range(3)) for r in range(3) for c in range(3)]


def apply(r, v):
    return [sum(r[3*i+k] * v[k] for k in range(3)) for i in range(3)]


def offset(p, r, d):
    return [a+b for a, b in zip(p, apply(r, d))]


def rpy(r):
    return [math.atan2(r[7], r[8]), math.atan2(-r[6], math.hypot(r[0], r[3])),
            math.atan2(r[3], r[0])]


def frames(cfg):
    lidar = cfg['lidar']
    ang = math.radians(lidar['pitch_deg'])
    c, s = math.cos(ang), math.sin(ang)
    r_bl = [c, 0, s, 0, 1, 0, -s, 0, c]
    p_bl = lidar['base_position']
    r_bi = mul(r_bl, transpose(lidar['R_IL']))
    p_bi = offset(p_bl, r_bi, [-x for x in lidar['T_IL']])
    r_bc = mul(r_bl, transpose(lidar['R_CL']))
    p_bc = offset(p_bl, r_bc, [-x for x in lidar['T_CL']])
    # Gazebo camera (forward, left, up) versus ROS optical (right, down, forward).
    r_cg = [0, -1, 0, 0, 0, -1, 1, 0, 0]
    return dict(sim_livox=p_bl + rpy(r_bl), sim_imu=p_bi + rpy(r_bi),
                sim_camera_optical=p_bc + rpy(r_bc),
                gz_camera=p_bc + rpy(mul(r_bc, r_cg)))


def sensor(link, name, kind, pose, rate, topic):
    node = add(link, 'sensor', name=name, type=kind)
    add(node, 'pose', pose)
    add(node, 'always_on', True)
    add(node, 'update_rate', rate)
    add(node, 'topic', topic)
    return node


def robot(world, cfg, profile, scene, transforms):
    r, lid, cam, imu = (cfg[k] for k in ('robot', 'lidar', 'camera', 'imu'))
    p = cfg['channel_prefix'] + '/gz'
    model = add(world, 'model', name='culvert_robot', canonical_link='base_link')
    x, y, z, yaw = scene['spawn']
    add(model, 'pose', (x, y, z, 0, 0, yaw))
    base = add(model, 'link', name='base_link')
    w, length, tw = r['width'], r['length'], r['track_width']
    if not 0 < tw < w/2 or r['height'] < 0.35:
        raise ValueError('invalid robot envelope')
    body = (length * .95, w - 2*tw, .32)
    inertial(base, r['mass'] * .8, body, .32)
    box(base, 'body', (0, 0, .32, 0, 0, 0), body, '.71 .38 .11 1')
    box(base, 'rack', (.08, 0, (r['height']+.48)/2, 0, 0, 0),
        (.24, .17, r['height']-.48), '.25 .31 .34 1')
    for name, side in (('left', 1), ('right', -1)):
        tname = name + '_track'
        link = add(model, 'link', name=tname)
        add(link, 'pose', (0, side*(w-tw)/2, .09, 0, 0, 0))
        inertial(link, r['mass'] * .1, (length, tw, .18), 0)
        box(link, 'belt', (0, 0, 0, 0, 0, 0), (length, tw, .18), '.12 .13 .14 1',
            friction=r['friction'])
        for j in range(13):
            box(link, f'tread_{j}', (-length*.46+j*length*.077, 0, .091, 0, 0, 0),
                (.022, tw*.98, .012), '.23 .24 .26 1', collide=False)
        joint = add(model, 'joint', type='fixed', name=tname + '_joint')
        add(joint, 'parent', 'base_link')
        add(joint, 'child', tname)
        plugin(model, 'TrackController', 'track-controller', link=tname)
    drive = plugin(model, 'TrackedVehicle', 'tracked-vehicle',
                   tracks_separation=w-tw, steering_efficiency=r['steering_efficiency'],
                   topic=p+'/cmd_vel', odom_topic=p+'/track_odom', odom_publish_frequency=30,
                   frame_id='sim_track_odom', child_frame_id='sim_base_link')
    for name in ('left', 'right'):
        add(add(drive, name+'_track'), 'link', name+'_track')
    for axis, limit in (('linear', r['maximum_speed']), ('angular', r['maximum_yaw_rate'])):
        lim = add(drive, axis+'_velocity')
        add(lim, 'max_velocity', limit)
        add(lim, 'min_velocity', -limit)
        add(lim, 'max_acceleration', 1.0)
        add(lim, 'min_acceleration', -1.0)
    pnode = sensor(base, 'lidar', 'gpu_lidar', transforms['sim_livox'],
                   10*profile['subframes'], p+'/lidar_depth')
    ray = add(pnode, 'lidar')
    scan = add(ray, 'scan')
    for axis, samples, lo, hi in (
            ('horizontal', profile['h_samples'], -math.pi,
             math.pi - 2*math.pi/profile['h_samples']),
            ('vertical', profile['v_samples'], math.radians(lid['vertical_min_deg']),
             math.radians(lid['vertical_max_deg']))):
        dims = add(scan, axis)
        for key, value in dict(samples=samples, resolution=1, min_angle=lo, max_angle=hi).items():
            add(dims, key, value)
    range_ = add(ray, 'range')
    for key, value in dict(min=lid['min_range'], max=lid['max_range'], resolution=.001).items():
        add(range_, key, value)
    sensor(base, 'imu', 'imu', transforms['sim_imu'], imu['rate'], p+'/imu')
    cn = add(sensor(base, 'camera', 'camera', transforms['gz_camera'], cam['rate'], p+'/image'), 'camera')
    add(cn, 'horizontal_fov', 2*math.atan(cam['width']/(2*cam['fx'])))
    im = add(cn, 'image')
    for key in ('width', 'height'):
        add(im, key, cam[key])
    add(im, 'format', 'R8G8B8')
    clip = add(cn, 'clip')
    add(clip, 'near', .07)
    add(clip, 'far', 45)
    lens = add(cn, 'lens')
    add(lens, 'type', 'gnomonical')
    intrinsics = add(lens, 'intrinsics')
    for k in ('fx', 'fy', 'cx', 'cy'):
        add(intrinsics, k, cam[k])
    add(intrinsics, 's', 0)


def corridor(world, scene, generator):
    structure = add(world, 'model', name='concrete')
    add(structure, 'static', True)
    solid = add(structure, 'link', name='shell')
    length, width, height = (scene[k] for k in ('length', 'width', 'height'))
    shell, floor, roof = '.55 .54 .50 1', '.45 .44 .41 1', '.57 .57 .54 1'
    if length <= 3 or width <= 0 or height <= 0:
        raise ValueError('invalid main corridor dimensions')

    def slab(label, x, y, z, dx, dy, dz, color, collision=True):
        box(solid, label, (x, y, z, 0, 0, 0), (dx, dy, dz), color, collision)

    slab('floor', length/2, 0, -.075, length, width, .15, floor)
    slab('roof', length/2, 0, height+.08, length, width, .16, roof)
    for end, x in enumerate((-.08, length+.08)):
        slab(f'endwall_{end}', x, 0, height/2, .16, width+.32, height, shell)
    segments = {}
    for side in (-1, 1):
        wall_y = side*(width/2+.08)
        slots = sorted((b for b in scene['branches'] if b['side'] == side), key=lambda b: b['x'])
        sections = []
        start = 0.0
        for n, b in enumerate(slots):
            lo, hi = b['x']-b['width']/2, b['x']+b['width']/2
            if lo <= start or hi >= length or b['length'] <= 0:
                raise ValueError('invalid or overlapping branch entrances')
            sections.append((start, lo))
            start = hi
            branch = f'branch_{side}_{n}'
            d, bw = b['length'], b['width']
            extension = b.get('turn', 0)
            turn_open = min(bw, d/2) if extension else 0
            if extension and extension < bw:
                raise ValueError('turn extension is shorter than corridor width')
            y = side*(width/2+d/2)
            slab(branch+'_ground', b['x'], y, -.075, bw, d, .15, floor)
            slab(branch+'_roof', b['x'], y, height+.08, bw, d, .16, roof)
            slab(branch+'_end', b['x']+extension/2, side*(width/2+d+.08), height/2,
                 bw+.32+extension, .16, height, shell)
            for edge in (-1, 1):
                omit = turn_open if edge == 1 else 0
                slab(branch+f'_wall_{edge}', b['x']+edge*(bw/2+.08), y-side*omit/2, height/2,
                     .16, d-omit, height, shell)
            if extension:
                tx = b['x']+bw/2+extension/2
                ty = side*(width/2+d-turn_open/2)
                slab(branch+'_turn_floor', tx, ty, -.075, extension, turn_open, .15, floor)
                slab(branch+'_turn_roof', tx, ty, height+.08, extension, turn_open, .16, roof)
                slab(branch+'_turn_far', tx+extension/2+.08, ty, height/2,
                     .16, turn_open+.16, height, shell)
                slab(branch+'_turn_inner', tx, ty-side*(turn_open/2+.08), height/2,
                     extension, .16, height, shell)
        sections.append((start, length))
        segments[str(side)] = [dict(x0=a, x1=b) for a, b in sections]
        for j, (a, b) in enumerate(sections):
            slab(f'wall_{side}_{j}', (a+b)/2, wall_y, height/2, b-a, .16, height, shell)
            if scene['features']:
                for k in range(scene.get('texture_density', 32)):
                    span = b-a
                    if span < .12:
                        continue
                    x = a+.06+generator.random()*(span-.12)
                    z = generator.uniform(.12, height-.12)
                    v = generator.uniform(.18, .83)
                    slab(f'texture_{side}_{j}_{k}', x, side*(width/2-.002), z,
                         generator.uniform(.05, .115), .004, generator.uniform(.04, .18),
                         f'{v} {v*.93} {v*.81} 1', False)
                for k in range(2):
                    x = a+(b-a)*(k+1)/3
                    slab(f'relief_{side}_{j}_{k}', x, side*(width/2-.031), .42,
                         .12, .062, .84, '.32 .31 .29 1')
    if scene['features']:
        for k in range(18):
            slab(f'floor_mark_{k}', .80+k*.12, -.23, .001, .04, .14, .002,
                 '.31 .36 .30 1' if k%2 else '.67 .64 .37 1', False)
        for k in range(5):
            slab(f'datum_{k}', 3.0+k*.68, width/2-.058, .30+k*.065, .13, .116, .16,
                 '.20 .36 .54 1')
    if scene.get('projection_target', True):
        slab('projection_target', 3.9, .67, .69, .06, .18, .18, '.96 .04 .02 1')
    slab('parking_mark', length-1, 0, .001, 1.0, .7, .002, '.54 .50 .25 1', False)
    if 'ramp' in scene:
        ramp = scene['ramp']
        angle = math.radians(ramp['angle_deg'])
        run, thick = ramp['length'], .10
        pose = (ramp['start_x']+run/2, 0, math.tan(angle)*run/2-thick/2, 0, -angle, 0)
        box(solid, 'ramp', pose, (run/math.cos(angle), ramp['width'], thick), '.60 .58 .51 1')
    for k, obstacle in enumerate(scene['obstacles']):
        x, y, a, b, h = obstacle
        slab(f'obstacle_{k}', x, y, h/2, a, b, h, '.72 .22 .14 1')
    return segments


REALISTIC = ('real-short', 'real-full')
WORLD_NAMES = ('01', '03', *REALISTIC)


def scene_arguments(parser):
    parser.add_argument('--world', choices=WORLD_NAMES, default='real-short')
    parser.add_argument('--inspection-cameras', action='store_true', default=None,
                        help='显式启用 PTZ、上下后摄及其红外辅助深度传感器')
    parser.add_argument('--grade', type=float, help='dz/ds，正值为去程上坡')
    parser.add_argument('--alignment', choices=('straight', 'gentle'))
    parser.add_argument('--gate', choices=('open', 'closed'))
    parser.add_argument('--water-lidar', choices=('surface', 'bottom'))
    parser.add_argument('--water-drop', type=float, help='水材质合成额外丢失概率 [0,1]')
    parser.add_argument('--water-noise', type=float, help='水材质合成测距噪声标准差 m')
    parser.add_argument('--water-visible', action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument('--spawn-s', type=float)
    parser.add_argument('--length', type=float)
    parser.add_argument('--branch-count', type=int)
    parser.add_argument('--branch-length', type=float)


def scene_overrides(args):
    keys = ('grade', 'alignment', 'gate', 'water_lidar', 'water_visible', 'spawn_s',
            'length', 'branch_count', 'branch_length', 'water_drop', 'water_noise', 'inspection_cameras')
    return {key: getattr(args, key) for key in keys if getattr(args, key) is not None}


def generate(name, profile, seed, config=None, *, output_dir=None, overrides=None):
    cfg = copy.deepcopy(config) if config is not None else json.loads((ROOT/'config/s1.json').read_text())
    realistic = name in REALISTIC
    if realistic:
        from realistic_scene import scene_config
        from realistic_robot import configure_robot
        configure_robot(cfg)
        values = {**cfg.get('realistic_scene', {}), **(overrides or {})}
        cfg['inspection']['render_cameras'] = values.pop('inspection_cameras', False)
        if not isinstance(cfg['inspection']['render_cameras'], bool):
            raise ValueError('inspection_cameras must be boolean')
        drop, noise = values.pop('water_drop', 0.), values.pop('water_noise', 0.)
        if not 0 <= drop <= 1 or not math.isfinite(noise) or noise < 0:
            raise ValueError('invalid synthetic water response')
        cfg['lidar'].update(water_drop=drop, water_noise=noise)
        scene = scene_config(name, values)
        if output_dir is None:
            raise ValueError('Realistic requires output_dir for its scene meshes')
    else:
        if overrides:
            raise ValueError('场景覆盖参数仅用于 Realistic 世界')
        scene = cfg['worlds'][name]
    options = cfg['profiles'][profile]
    cam = cfg['camera']
    scale = options['scale']
    for key in ('width', 'height'):
        cam[key] = round(cam[key]*scale)
    for key in ('fx', 'fy', 'cx', 'cy'):
        cam[key] *= scale
    sdf = ET.Element('sdf', version='1.9')
    world = add(sdf, 'world', name='culvert')
    add(world, 'gravity', (0, 0, -9.80665))
    physics = add(world, 'physics', name='culvert_physics', type='ignored')
    add(physics, 'max_step_size', .001)
    add(physics, 'real_time_factor', 1.0)
    for name_, lib in (('Physics', 'physics'), ('UserCommands', 'user-commands'),
                       ('SceneBroadcaster', 'scene-broadcaster'), ('Imu', 'imu')):
        plugin(world, name_, lib)
    plugin(world, 'Sensors', 'sensors', render_engine='ogre2')
    scene_el = add(world, 'scene')
    amb = scene['ambient']
    add(scene_el, 'ambient', (amb, amb, amb, 1))
    add(scene_el, 'background', (.17, .21, .25, 1))
    add(scene_el, 'shadows', realistic)
    if realistic:
        from realistic_scene import build
        segs = build(world, scene, seed, Path(output_dir))
    else:
        for k, x in enumerate(range(1, math.ceil(scene['length']), 4)):
            light = add(world, 'light', name=f'ceiling_{k}', type='point')
            add(light, 'pose', (x, 0, scene['height']-.035, 0, 0, 0))
            add(light, 'diffuse', (.80, .77, .72, 1))
            add(light, 'specular', (.12, .12, .12, 1))
            add(light, 'cast_shadows', False)
            a = add(light, 'attenuation')
            for key, value in dict(range=9, constant=.8, linear=.04, quadratic=.035).items():
                add(a, key, value)
        segs = corridor(world, scene, random.Random(seed))
    transforms = frames(cfg)
    if realistic:
        from realistic_robot import build_robot
        build_robot(world, cfg, options, scene, transforms)
        for camera_node in world.findall(".//sensor[@type='camera']/camera"):
            camera_node.find('clip/far').text = str(scene['length'] + 40.)
            if not scene['water_visible']:
                add(camera_node, 'visibility_mask', 0xfffffffd)
        if scene['water_lidar'] == 'bottom':
            ray = world.find(".//sensor[@type='gpu_lidar']/lidar")
            add(ray, 'visibility_mask', 0xfffffffd)
    else:
        robot(world, cfg, options, scene, transforms)
    add(world, 'plugin', name='culvert::TruthSystem', filename='libculvert_truth.so')
    gui = add(world, 'gui', fullscreen='0')
    camera = add(gui, 'camera', name='user_camera')
    add(camera, 'pose', (.45, -.68, 1.6, 0, .28, .36))
    metadata = dict(**{k: v for k, v in cfg.items() if k not in ('worlds', 'profiles', 'lidar')},
                    lidar={**cfg['lidar'], **options}, world=name, profile=profile,
                    seed=seed, scene=scene, branches=scene['branches'],
                    wall_segments=segs, frames=transforms)
    ET.indent(sdf)
    return sdf, metadata


def main():
    parser = argparse.ArgumentParser()
    scene_arguments(parser)
    parser.add_argument('--profile', choices=['standard', 'low'], default='low')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--config', type=Path, default=ROOT/'config/s1.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree, metadata = generate(args.world, args.profile, args.seed, json.loads(args.config.read_text()),
                              output_dir=args.output, overrides=scene_overrides(args))
    ET.ElementTree(tree).write(args.output/'world.sdf', encoding='utf-8', xml_declaration=True)
    (args.output/'resolved.json').write_text(json.dumps(metadata, indent=2)+'\n')


if __name__ == '__main__':
    main()
