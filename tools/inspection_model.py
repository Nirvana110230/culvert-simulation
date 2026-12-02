"""Straight-segment controlled S1.1 mission. No ROS or evaluation data dependency."""
from dataclasses import dataclass
import math

import numpy as np


def wrap(yaw):
    return math.atan2(math.sin(yaw), math.cos(yaw))


def rot3(pose):
    r, p, y = pose[3:]
    a, b, c = math.cos(r), math.cos(p), math.cos(y)
    d, e, f = math.sin(r), math.sin(p), math.sin(y)
    return np.array([[c*b, c*e*d-f*a, c*e*a+f*d],
                     [f*b, f*e*d+c*a, f*e*a-c*d], [-e, b*d, b*a]])


@dataclass(frozen=True)
class Stage:
    name: str
    mode: str
    axis: float = 0.0
    goal: float = 0.0
    center: float = 0.0
    speed: float = 0.0
    target: str = "front"
    lights: bool = True


def plan(route, resolved, cfg):
    scene = resolved['scene']
    if (resolved['world'] != 'real-short' or scene.get('gate', 'open') == 'closed'
            or scene.get('alignment', 'straight') != 'straight'):
        raise ValueError("受控任务只支持开放入口的 real-short 直线代表段")
    start, y, _, yaw = scene['spawn']
    if abs(y) > 0.015 or abs(wrap(yaw)) > 0.015:
        raise ValueError("本任务要求从直线主洞中心线、入口朝终点方向启动")
    main = cfg['main_speed_mps']
    terminal = scene['length'] - cfg['end_standoff_m']
    stages = [Stage('initialize', 'stop')]
    def photos(label, targets):
        stages.extend(Stage(label+'_'+t, 'photo', target=t) for t in targets)
    def drive(name, axis, goal, center, speed, target='front'):
        stages.append(Stage(name, 'drive', axis, goal, center, speed, target))
        stages.append(Stage(name+'_stop', 'stop', target=target))
    def turn(name, axis):
        stages.extend([Stage(name, 'turn', axis), Stage(name+'_settle', 'stop')])
    if route == 'optics':
        photos('station', ['front', 'L_wall', 'L_arch', 'R_wall', 'rear'])
        stages += [Stage('station_dark', 'photo', lights=False), Stage('station_relit', 'photo')]
        return stages
    if route in ('representative', 'short'):
        drive('outbound_sample', 0, start+1, 0, main, 'L_wall')
        photos('outbound', ['L_wall', 'L_arch'])
    if route in ('branch', 'representative'):
        branch = scene['branches'][0]
        x, side = branch['x'], branch['side']
        if start > x or (route == 'representative' and start+1 > x):
            raise ValueError("出生点须在支洞口前方")
        axis = side*math.pi/2
        depth = scene['width']/2 + branch['length'] - cfg['branch_end_standoff_m']
        drive('main_approach', 0, x, 0, main, 'L_wall')
        turn('align_in_main', axis)
        drive('branch_enter', axis, depth, -side*x, cfg['branch_speed_mps'])
        photos('branch', ['front'])
        drive('branch_reverse', axis, 0, -side*x, -cfg['reverse_speed_mps'])
        turn('rejoin_in_main', 0)
        if route == 'branch':
            drive('resume_main', 0, x+0.7, 0, main, 'L_wall')
    if route in ('terminal', 'representative', 'short'):
        goal = start+cfg['short_leg_m'] if route == 'short' else terminal
        if goal <= start or goal > terminal+1e-6:
            raise ValueError("终点停车位必须在出生点前方，且留出端墙扫掠空间")
        stations = []
        if route == 'representative':
            spacing = float(cfg['representative_photo_spacing_m'])
            if spacing <= 0:
                raise ValueError("拍摄站间距必须为正数")
            stations = [i*spacing for i in range(1,math.ceil(terminal/spacing))
                        if scene['branches'][0]['x']+.8 < i*spacing < terminal-.8]
            for i, station in enumerate(stations,1):
                name = f'outbound_station_{i}'
                drive(name,0,station,0,main,'L_wall')
                photos(name,['L_wall','L_arch'])
        drive('main_to_turn', 0, goal, 0, main, 'L_wall')
        turn('terminal_turn', math.pi)
        for i, station in reversed(list(enumerate(stations,1))):
            name = f'return_station_{i}'
            drive(name,math.pi,-station,0,main,'R_wall')
            photos(name,['R_wall','R_arch'])
        # The goal and cross-track origin are projections on the commanded axis.
        return_x = start if route == 'terminal' else start+1
        drive('main_return', math.pi, -return_x, 0, main, 'R_wall')
        photos('return', ['R_wall', 'R_arch'])
        if route != 'terminal':
            drive('return_to_entry', math.pi, -start, 0, main, 'R_wall')
    stages.append(Stage('park', 'stop'))
    return stages


def ptz_target(target, pose, scene, cfg):
    x, y, yaw = pose
    if target in ('front', 'rear'):
        return (0.0 if target == 'front' else math.pi), 0.0
    side, surface = target.split('_')
    sign = 1 if side == 'L' else -1
    target_y = sign*(scene['width']/2 if surface == 'wall' else cfg['arch_target_lateral_m'])
    target_z = cfg['wall_target_height_m' if surface == 'wall' else 'arch_target_height_m']
    dy = target_y-y
    return wrap(math.atan2(dy, 0)-yaw), math.atan2(target_z-cfg['ptz_reference_height_m'], abs(dy))


def motion(stage, pose, cfg):
    x, y, yaw = pose
    if stage.mode == 'turn':
        error = wrap(stage.axis-yaw)
        if abs(error) <= cfg['turn_arrival_rad']:
            return 0., 0., True
        return 0., float(np.clip(1.7*error, -cfg['turn_rate_rps'], cfg['turn_rate_rps'])), False
    if stage.mode != 'drive':
        return 0., 0., False
    c, s = math.cos(stage.axis), math.sin(stage.axis)
    along = c*x+s*y
    lateral = -s*x+c*y-stage.center
    direction = math.copysign(1, stage.speed)
    remaining = direction*(stage.goal-along)
    if remaining <= cfg['arrival_m']:
        return 0., 0., True
    speed = min(abs(stage.speed), max(.025, remaining*.9))
    angle = float(np.clip(math.atan2(-direction*lateral, .58), -.20, .20))
    error = wrap(stage.axis+angle-yaw)
    return direction*speed, float(np.clip(2.2*error, -.38, .38)), False


def segments(scene):
    """Plan-view finite wall planes. Each entry is (normal axis, value, low, high)."""
    h = scene['width']/2
    result = [(0, scene['length'], -h, h)]
    for side in (-1, 1):
        cursor = 0.
        for b in sorted((b for b in scene['branches'] if b['side'] == side), key=lambda b: b['x']):
            lo, hi = b['x']-b['width']/2, b['x']+b['width']/2
            result.append((1, side*h, cursor, lo))
            cross = sorted((side*h, side*(h+b['length'])))
            result.extend([(0, lo, *cross), (0, hi, *cross), (1, side*(h+b['length']), lo, hi)])
            cursor = hi
        result.append((1, side*h, cursor, scene['length']))
    return result


def wall_correction(body_points, pose, walls):
    """Robust local fit of *sensor returns* against known finite walls, in SE(2)."""
    x, y, yaw = pose
    if not len(body_points):
        return np.zeros(3), 0
    points = body_points[(body_points[:, 2] > .28) & (body_points[:, 2] < .92) &
                         (np.hypot(body_points[:, 0], body_points[:, 1]) < 8.0)]
    c, s = math.cos(yaw), math.sin(yaw)
    rel = points[:, :2] @ np.array([[c, s], [-s, c]])
    world = rel + [x, y]
    rows, errors = [], []
    for axis, value, low, high in walls:
        if not (low-8 < pose[1-axis] < high+8 and abs(pose[axis]-value) < 8):
            continue
        along = world[:, 1-axis]
        dist = world[:, axis]-value
        keep = (along > low+.06) & (along < high-.06) & (abs(dist) < .12)
        idx = np.flatnonzero(keep)
        if len(idx) < 10:
            continue
        # Bound the influence of an individual wall and trim nonplanar edge returns.
        idx = idx[::max(1, len(idx)//160)]
        median = np.median(dist[idx])
        idx = idx[abs(dist[idx]-median) < .033]
        if len(idx) < 8:
            continue
        design = np.zeros((len(idx), 3))
        design[:, axis] = 1
        design[:, 2] = rel[idx, 0] if axis == 1 else -rel[idx, 1]
        rows.append(design)
        errors.append(-dist[idx])
    if not rows:
        return np.zeros(3), 0
    design = np.concatenate(rows)
    change, _, _, _ = np.linalg.lstsq(design, np.concatenate(errors), rcond=1.e-3)
    return np.clip(change*.65, [-.045,-.045,-.018], [.045,.045,.018]), len(design)
