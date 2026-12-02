"""Adapt the S1 sensor-time IMU CSV to the frozen velocity-balance backend."""
import argparse
import csv
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np


def read_imu(path):
    stamps, sample = [], []
    with path.open(newline='') as stream:
        for row in csv.DictReader(stream):
            stamps.append(round(float(row['t']) * 1e9))
            sample.append([float(row[k]) for k in ('gx', 'gy', 'gz', 'ax', 'ay', 'az')])
    stamps = np.array(stamps, dtype=np.int64)
    if len(stamps) < 2 or np.any(np.diff(stamps) <= 0):
        raise ValueError('IMU sensor stamps must be strictly increasing')
    return stamps, np.array(sample)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pgo', type=Path)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    front = args.run / 'p1'
    sys.path.insert(0, str(args.pgo / 'backend'))
    from frame_io import session_gravity

    _, gravity = session_gravity(front / 'keyframes/index.csv', front / 'gravity_events.jsonl')
    with (front / 'gravity_transform.json').open('w') as stream:
        json.dump({'transform': gravity}, stream, indent=2)
    with (front / 'keyframes/states.csv').open(newline='') as stream:
        lio_times = [int(row['stamp_ns']) * 1e-9 for row in csv.DictReader(stream)
                     if row['stage'] == 'LIO']
    imu = read_imu(args.run / 'evaluation/imu.csv')
    evaluation = args.run / 'evaluation'
    mission_path = evaluation / 'mission.json'
    if mission_path.is_file():
        mission = json.loads(mission_path.read_text())
        capture = {
            'complete': mission['completed'],
            'phases': [{'v': 0., 'w': 0., 'start_sim_s': p['start'],
                        'duration_sim_s': p['end'] - p['start']}
                       for p in mission['phases'] if p['mode'] == 'stop' and 'end' in p],
        }
    else:
        capture = json.loads((evaluation / 'metrics.json').read_text())
    if not capture['complete']:
        raise ValueError('mapping motion did not finish')
    static = []
    for phase in capture['phases']:
        if phase['v'] or phase['w']:
            continue
        lo = max(phase['start_sim_s'] + .6, lio_times[0], imu[0][0] * 1e-9)
        hi = min(phase['start_sim_s'] + phase['duration_sim_s'] - .2,
                 lio_times[-1], imu[0][-1] * 1e-9)
        if hi - lo >= .7:
            static.extend((lo - lio_times[0], hi - lio_times[0]))
    spec = importlib.util.spec_from_file_location('imu_velocity_balance',
                                                   args.pgo / 'tools/imu_velocity_balance.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.imu_samples = lambda _: imu
    module.analyze(SimpleNamespace(session=front, bag=None, out=args.output,
                                  static=static, init_norm=None))


if __name__ == '__main__':
    main()
