"""Tracked chassis, fixed P1 rig and a separate articulated inspection camera."""
import copy
import json
import math
from pathlib import Path

from world import add, box, inertial, plugin, robot, sensor

DEFAULTS = Path(__file__).resolve().parents[1] / 'config' / 'realistic_robot.json'


def merge(base, updates):
    for key, value in updates.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = copy.deepcopy(value)


def configure_robot(cfg):
    """Apply Realistic-only defaults and optional cfg.realistic_robot overrides."""
    spec = json.loads(DEFAULTS.read_text(encoding='utf-8'))
    merge(spec, cfg.get('realistic_robot', {}))
    cfg['robot'].update(spec['robot'])
    r = cfg['robot']
    r['track_center_distance'] = round(r['track_outer_span'] - r['track_width'], 6)
    if not 0 < r['track_width'] < r['track_center_distance'] < r['width']:
        raise ValueError('invalid track geometry')
    cfg['lidar']['base_position'] = spec['lidar_base_position']
    cfg['inspection'] = spec['inspection']


def cylinder(link, name, xyzrpy, radius, length, color, collide=False):
    for tag in (('visual', 'collision') if collide else ('visual',)):
        node = add(link, tag, name=f'{name}_{tag}')
        add(node, 'pose', xyzrpy)
        shape = add(add(node, 'geometry'), 'cylinder')
        add(shape, 'radius', radius)
        add(shape, 'length', length)
        if tag == 'visual':
            mat = add(node, 'material')
            add(mat, 'ambient', color)
            add(mat, 'diffuse', color)


def build_tracks(model, r):
    radius = 0.126
    half_straight = r['length']/2 - radius - .007
    belt_width = r['track_width']
    for side, sign in (('left', 1), ('right', -1)):
        link = model.find(f"link[@name='{side}_track']")
        link.find('pose').text = f'0 {sign*r["track_center_distance"]/2} {radius} 0 0 0'
        for old in list(link):
            if old.tag in ('visual', 'collision', 'inertial'):
                link.remove(old)
        inertial(link, r['mass']*.10, (r['length'], belt_width, 2*radius), 0)
        rubber, cleat, hub = '.056 .061 .060 1', '.125 .133 .130 1', '.19 .20 .20 1'
        box(link, 'belt', (0, 0, 0, 0, 0, 0), (2*half_straight, belt_width, 2*radius),
            rubber, friction=r['friction'])
        for end, x in enumerate((-half_straight, half_straight)):
            cylinder(link, f'end_{end}', (x, 0, 0, math.pi/2, 0, 0), radius, belt_width,
                     rubber, collide=True)
            end_col = link.find(f"collision[@name='end_{end}_collision']")
            ode = add(add(add(end_col, 'surface'), 'friction'), 'ode')
            add(ode, 'mu', r['friction'])
            add(ode, 'mu2', r['friction']*.64)
        for idx, x in enumerate((-half_straight, -.080, .080, half_straight)):
            wheel_r = radius*.79 if idx in (0, 3) else radius*.45
            z = -.015 if idx in (0, 3) else -.052
            cylinder(link, f'hub_{idx}', (x, sign*(belt_width*.5+.001), z, math.pi/2, 0, 0),
                     wheel_r, .004, hub)
        # Decorative ribs stop above the support surface.
        for idx in range(15):
            x = -half_straight + 2*half_straight*idx/14
            box(link, f'cleat_{idx}', (x, 0, radius, 0, 0, 0),
                (.018, belt_width, .010), cleat, collide=False)
    drive = model.find("plugin[@name='gz::sim::systems::TrackedVehicle']")
    drive.find('tracks_separation').text = str(r['effective_drive_separation'])


def headlights(base, lamps):
    for idx, (x, y, z) in enumerate(lamps['positions']):
        yaw = math.copysign(lamps['toe_out_rad'], y)
        pitch = lamps['downward_rad']
        box(base, f'light_bracket_{idx}', (x-.022, y, z-.031, 0, 0, 0),
            (.035, .035, .022), '.145 .15 .145 1')
        cylinder(base, f'light_housing_{idx}', (x-.02, y, z, 0, math.pi/2, 0),
                 .031, .042, '.13 .14 .13 1', collide=True)
        cylinder(base, f'light_glass_{idx}', (x+.002, y, z, 0, math.pi/2, 0),
                 .025, .003, '.69 .67 .56 1')
        lamp = add(base, 'light', type='spot', name=f'headlight_{idx}')
        add(lamp, 'pose', (x+.005, y, z, 0, 0, 0))
        add(lamp, 'direction', (math.cos(yaw)*math.cos(pitch), math.sin(yaw)*math.cos(pitch),
                                -math.sin(pitch)))
        add(lamp, 'diffuse', (1, .93, .80, 1))
        add(lamp, 'specular', (.27, .25, .22, 1))
        add(lamp, 'intensity', lamps['intensity'])
        add(lamp, 'light_on', lamps['enabled'])
        add(lamp, 'cast_shadows', lamps['cast_shadows'])
        att = add(lamp, 'attenuation')
        for key in ('range', 'constant', 'linear', 'quadratic'):
            add(att, key, lamps[key])
        spot = add(lamp, 'spot')
        for key in ('inner_angle', 'outer_angle', 'falloff'):
            add(spot, key, lamps[key])


def ptz_joint(model, name, parent, origin, axis, limits, prefix):
    link = add(model, 'link', name=name+'_link')
    add(link, 'pose', [*origin, 0, 0, 0], relative_to=parent)
    joint = add(model, 'joint', type='revolute', name=name)
    add(joint, 'parent', parent)
    add(joint, 'child', name+'_link')
    axis_el = add(joint, 'axis')
    add(axis_el, 'xyz', axis)
    bound = add(axis_el, 'limit')
    for key, val in zip(('lower', 'upper', 'effort', 'velocity'), (*limits, 25, 2.4)):
        add(bound, key, val)
    plugin(model, 'JointPositionController', 'joint-position-controller', joint_name=name,
           topic=f'{prefix}/{name}', use_velocity_commands=True, cmd_max=2.4, cmd_min=-2.4)
    return link


def build_robot(world, cfg, profile, scene, transforms):
    """Reuse the Benchmark's unchanged P1 sensor and actuation implementations."""
    robot(world, cfg, profile, scene, transforms)
    model = world.find("model[@name='culvert_robot']")
    base = model.find("link[@name='base_link']")
    # Keep sensor elements and their Gazebo topics exactly as built by S1.
    for old in list(base):
        if old.tag in ('visual', 'collision', 'inertial'):
            base.remove(old)
    r, ip = cfg['robot'], cfg['inspection']
    prefix = cfg['channel_prefix']+'/gz'
    length, width, top, case_h = (r[k] for k in ('length', 'width', 'height', 'case_height'))
    case_size = (length, width, case_h)
    inertial(base, r['mass']*.76, case_size, top-case_h*.62)
    box(base, 'case', (0, 0, top-case_h/2, 0, 0, 0), case_size, '.22 .24 .235 1')
    box(base, 'underbody', (0, 0, .235, 0, 0, 0), (.64, .215, .16), '.14 .15 .15 1')
    build_tracks(model, r)
    # Both origins are in front of their own housings. Returns from the actual
    # chassis and PTZ stay visible to the GPU LiDAR.
    lx, ly, lz = transforms['sim_livox'][:3]
    cx, cy, cz = transforms['gz_camera'][:3]
    cylinder(base, 'lidar_pedestal', (lx-.040, ly, (top+lz)/2-.009, 0, 0, 0),
             .026, lz-top-.016, '.17 .185 .18 1', collide=True)
    cylinder(base, 'mid360s_body', (lx, ly, lz-.028, 0, 0, 0),
             .034, .046, '.29 .32 .315 1', collide=True)
    box(base, 'front_camera_housing', (cx-.025, cy, cz, 0, 0, 0),
        (.041, .050, .045), '.085 .095 .095 1')
    cylinder(base, 'front_camera_lens', (cx-.004, cy, cz, 0, math.pi/2, 0),
             .016, .006, '.050 .075 .083 1', collide=True)
    headlights(base, ip['headlights'])
    yaw = ptz_joint(model, 'ptz_yaw', 'base_link', ip['yaw_origin'], (0, 0, 1),
                    ip['yaw_limits'], prefix)
    pitch = ptz_joint(model, 'ptz_pitch', 'ptz_yaw_link', ip['pitch_origin'], (0, -1, 0),
                      ip['pitch_limits'], prefix)
    inertial(yaw, r['mass']*.020, (.205, .375, .18), .01)
    inertial(pitch, r['mass']*.020, (.20, .245, .20), 0)
    cylinder(base, 'ptz_mount', (0, 0, (top+ip['yaw_origin'][2])/2, 0, 0, 0),
             .093, ip['yaw_origin'][2]-top, '.23 .24 .235 1', collide=True)
    box(yaw, 'yoke_floor', (0, 0, .014, 0, 0, 0), (.215, .375, .032), '.28 .29 .29 1')
    for side in (-1, 1):
        box(yaw, f'yoke_{side}', (0, side*.174, .079, 0, 0, 0),
            (.097, .027, .166), '.27 .285 .28 1')
    box(pitch, 'inspection_head', (-.006, 0, 0, 0, 0, 0), (.198, .248, .20),
        '.34 .355 .355 1')
    cylinder(pitch, 'inspection_lens', (.100, 0, 0, 0, math.pi/2, 0),
             .052, .015, '.065 .095 .102 1', collide=True)
    if ip['render_cameras']:
        cam = ip['camera']
        cn = add(sensor(pitch, 'inspection_camera', 'camera', [*ip['camera_offset'], 0, 0, 0],
                        cam['rate'], prefix+'/inspection_image'), 'camera')
        add(cn, 'horizontal_fov', cam['horizontal_fov'])
        im = add(cn, 'image')
        add(im, 'width', cam['width'])
        add(im, 'height', cam['height'])
        add(im, 'format', 'R8G8B8')
        clip = add(cn, 'clip')
        add(clip, 'near', .025)
        add(clip, 'far', 45)
        lens = add(cn, 'lens')
        add(lens, 'type', 'gnomonical')
        intrinsic = add(lens, 'intrinsics')
        focal = cam['width']/(2*math.tan(cam['horizontal_fov']/2))
        for key, value in dict(fx=focal, fy=focal, cx=(cam['width']-1)/2,
                               cy=(cam['height']-1)/2, s=0).items():
            add(intrinsic, key, value)
    states = plugin(model, 'JointStatePublisher', 'joint-state-publisher',
                    topic=prefix+'/inspection_joints', update_rate=30)
    for name in ('ptz_yaw', 'ptz_pitch'):
        add(states, 'joint_name', name)
    control = add(model, 'plugin', name='culvert::InspectionSystem', filename='libculvert_inspection.so')
    from rear_cameras import add_rear_cameras
    add_rear_cameras(base, control, ip['rear'], profile, scene, transforms, prefix, ip['render_cameras'])
