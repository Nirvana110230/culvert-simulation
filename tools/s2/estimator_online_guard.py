"""Observe measurement-stamped LIO state and offline-only truth during the simulation trial."""
import argparse
from bisect import bisect_left, bisect_right
from collections import deque
from contextlib import ExitStack
import csv
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
from guard_stop_request import publish_request


class Follow:
    def __init__(self, path, files):
        self.path = path
        self.files = files
        self.file = None
        self.names = None

    def rows(self):
        if self.file is None:
            if not self.path.is_file():
                return
            self.file = self.files.enter_context(self.path.open())
        while True:
            start = self.file.tell()
            line = self.file.readline()
            if not line.endswith('\n'):
                self.file.seek(start)
                return
            values = next(csv.reader([line]))
            if self.names is None:
                self.names = values
            else:
                yield dict(zip(self.names, values, strict=True))


def values(row, keys):
    return np.array([float(row[key]) for key in keys])


def heading(rotation):
    forward = rotation.apply([1., 0., 0.])
    return math.atan2(forward[1], forward[0])


def gravity_to_down(gravity):
    gravity = np.asarray(gravity, dtype=float)
    magnitude = np.linalg.norm(gravity)
    if gravity.shape != (3,) or not np.isfinite(magnitude) or magnitude < 8.:
        raise ValueError('invalid P1 initialization gravity')
    direction = gravity/magnitude
    down = np.array([0., 0., -1.])
    axis = np.cross(direction, down)
    sine = np.linalg.norm(axis)
    cosine = np.dot(direction, down)
    if sine < 1e-12:
        return Rotation.identity() if cosine > 0 else Rotation.from_rotvec([math.pi, 0., 0.])
    return Rotation.from_rotvec(axis*(math.atan2(sine, cosine)/sine))


def monitor(run, request):
    out = run/'evaluation'
    frame = json.loads((run/'resolved.json').read_text())['frames']['sim_imu']
    imu_in_body = Rotation.from_euler('xyz', frame[3:])
    event = json.loads((run/'p1/gravity_events.jsonl').read_text().splitlines()[0])
    if event.get('session_id') != run.name or event.get('event') != 'initialized':
        raise ValueError('P1 gravity event does not match the running session')
    gravity = np.array(event['gravity_camera_init_m_s2'])
    tilt = gravity_to_down(gravity)
    ground_stamps, ground, phase_stamps, phases = [], [], [], []
    pending = deque()
    rotation = offset = bad_since = latest = None
    startup_wall = time.monotonic()
    last_common_wall = startup_wall
    with ExitStack() as files, (run/'online_guard.csv').open('x', buffering=1, newline='') as stream:
        truth_log = Follow(out/'truth.csv', files)
        control_log = Follow(out/'control.csv', files)
        estimator_log = Follow(run/'p1/keyframes/states.csv', files)
        trace = csv.writer(stream)
        trace.writerow(['stamp_s','phase','truth_stamp_s','error_x_m','error_y_m','error_z_m',
                        'axial_error_m','speed_mps','unhealthy_since_s'])
        while not (out/'mission.json').is_file():
            for row in truth_log.rows():
                ground_stamps.append(float(row['t']))
                ground.append(row)
            for row in control_log.rows():
                phase_stamps.append(float(row['t']))
                phases.append(row['phase'])
            pending.extend(row for row in estimator_log.rows() if row['stage'] == 'LIO')
            failure = None
            while ground and pending:
                row = pending[0]
                stamp = int(row['stamp_ns'])/1e9
                if stamp > ground_stamps[-1]:
                    break
                pending.popleft()
                upper = bisect_left(ground_stamps, stamp)
                match = min((max(0, upper-1), upper), key=lambda i: abs(ground_stamps[i]-stamp))
                time_gt, gt = ground_stamps[match], ground[match]
                if abs(time_gt-stamp) > .035:
                    continue
                p_est = values(row, ('x','y','z'))
                q_est = values(row, ('qx','qy','qz','qw'))
                v_est = values(row, ('vx','vy','vz'))
                if not all(np.isfinite(item).all() for item in (p_est, q_est, v_est)) or np.linalg.norm(q_est) < .5:
                    failure = {'reason': 'nonfinite_or_invalid_state', 'stamp_s': stamp}
                    break
                body = Rotation.from_euler('xyz', values(gt, ('roll','pitch','yaw')))
                p_gt = values(gt, ('x','y','z')) + body.apply(frame[:3])
                if rotation is None:
                    yaw = heading(body*imu_in_body)-heading(tilt*Rotation.from_quat(q_est))
                    rotation = Rotation.from_euler('z', yaw)*tilt
                    offset = p_gt-rotation.apply(p_est)
                    alignment = {'stamp_s': stamp, 'truth_stamp_s': time_gt, 'gravity_input_mps2': gravity.tolist(),
                                 'camera_init_to_world_xyzw': rotation.as_quat().tolist(),
                                 'camera_init_to_world_xyz_m': offset.tolist()}
                    with (run/'online_guard_alignment.json').open('x', encoding='utf-8') as output:
                        json.dump(alignment, output, indent=2, allow_nan=False)
                        output.write('\n')
                error = rotation.apply(p_est)+offset-p_gt
                speed = float(np.linalg.norm(v_est))
                phase_idx = bisect_right(phase_stamps, stamp)-1
                phase = phases[phase_idx] if phase_idx >= 0 else 'startup'
                axial = float(error[1] if phase.startswith('branch_') else error[0])
                unhealthy = abs(axial) > 3. or speed > 1.
                bad_since = (stamp if bad_since is None else bad_since) if unhealthy else None
                trace.writerow([stamp, phase, time_gt, *error, axial, speed, bad_since])
                latest = stamp
                last_common_wall = time.monotonic()
                if bad_since is not None and stamp-bad_since >= 1.:
                    failure = {'reason':'persistent_state_degradation', 'phase':phase, 'stamp_s':stamp,
                               'unhealthy_since_s':bad_since, 'axial_error_m':axial, 'speed_mps':speed}
                    break
            if failure is None and latest is not None and (time.monotonic()-last_common_wall > 8.
                                                           or ground_stamps[-1]-latest > 3.):
                failure = {'reason':'no_recent_comparable_lio', 'last_stamp_s': latest}
            if failure is None and latest is None and time.monotonic()-startup_wall > 45.:
                failure = {'reason':'no_initial_comparable_lio'}
            if failure:
                publish_request(request, failure)
                return 1
            time.sleep(.15)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('stop_request', type=Path)
    args = parser.parse_args()
    return monitor(args.run, args.stop_request)


if __name__ == '__main__':
    raise SystemExit(main())
