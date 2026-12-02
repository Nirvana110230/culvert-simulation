"""Build R3.4 and continuous localization ROS parameters from measured P1 artifacts."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


def matrix(translation, rotation):
    result = np.eye(4)
    result[:3, :3] = rotation.as_matrix()
    result[:3, 3] = translation
    return result


def pose(row):
    return matrix(row[1:4], Rotation.from_quat(row[4:8]))


def extrinsics(resolved):
    lidar = resolved['lidar']
    imu = resolved['frames']['sim_imu']
    base_imu = matrix(imu[:3], Rotation.from_euler('xyz', imu[3:]))
    imu_lidar = matrix(lidar['T_IL'], Rotation.from_matrix(np.array(lidar['R_IL']).reshape(3, 3)))
    return np.linalg.inv(base_imu), imu_lidar


def dump(path, data):
    path.write_text(yaml.safe_dump(data, sort_keys=False))


def prepare(run, optimization, entry_m, seed_y_m, seed_yaw_deg):
    manifest_path = optimization / 'prior/manifest.json'
    manifest = json.loads(manifest_path.read_text())
    track_path = optimization / 'structure/trajectory_dense_after.tum'
    digest = hashlib.sha256(track_path.read_bytes()).hexdigest()
    if digest != manifest['source_dense_trajectory_sha256']:
        raise ValueError('frozen prior trajectory checksum mismatch')
    track = np.loadtxt(track_path, ndmin=2)
    imu_base, imu_lidar = extrinsics(json.loads((run / 'resolved.json').read_text()))
    distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(track[:, 1:3], axis=0), axis=1))]
    if not 0.0 <= entry_m <= distance[-1]:
        raise ValueError('entry must lie on the frozen survey trajectory')
    index = int(np.argmin(np.abs(distance - entry_m)))
    position = pose(track[index])
    offset = position.copy()
    offset[:3, 3] += position[:3, :3] @ np.array([.20, seed_y_m, 0.0])
    offset[:3, :3] = Rotation.from_euler('z', seed_yaw_deg, degrees=True).as_matrix() @ position[:3, :3]
    entry = dict(map_id=manifest['id'], version=manifest['version'], sha256=manifest['sha256'],
                 cue_id='surveyed_entry', entries=[
        dict(id=name, place_id='surveyed_entry', matrix=(item @ imu_lidar).tolist())
        for name, item in [('survey_station', position), ('survey_offset', offset)]
    ])
    session = json.loads((run / 'p1/gravity_events.jsonl').read_text().splitlines()[0])
    if session['event'] != 'initialized' or session['session_id'] != run.name:
        raise ValueError('P1 gravity identity mismatch')
    (run / 'entry_used.json').write_text(json.dumps(entry, indent=2) + '\n')
    r34 = dict(use_sim_time=True, mode='A', backend='gicp', map_manifest=str(manifest_path),
               prior_trajectory=str(track_path), prior_trajectory_sha=digest,
               entry_priors_json=json.dumps(entry), imu_from_lidar_json=json.dumps(imu_lidar.tolist()),
               r33_enabled=True, r34_enabled=True, r34_parallel_search=True,
               r34_window_s=1.65, threads=2, match_hz=3.0, radius=8.0, budget_ms=520.0,
               group_budget_ms=1150.0, max_stamp_age_s=.65, group_max_stamp_age_s=1.02,
               validity_s=1.05, publish_test_tf=False, record_path=str(run / 'localization.jsonl'))
    dump(run / 'localizer.yaml', {'culvert_localization_r3': {'ros__parameters': r34}})
    continuous = dict(use_sim_time=True, profile='replay', extrinsics_verified=False,
                      enable_live_motion=False, p1_world_gravity=session['gravity_camera_init_m_s2'])
    for key, transform in [('imu_from_base', imu_base), ('imu_from_lidar', imu_lidar)]:
        continuous[key + '_xyz_m'] = transform[:3, 3].tolist()
        continuous[key + '_xyzw'] = Rotation.from_matrix(transform[:3, :3]).as_quat().tolist()
    dump(run / 'continuous.yaml', {'culvert_continuous_localization': {'ros__parameters': continuous}})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('prior', type=Path)
    parser.add_argument('entry_m', type=float)
    parser.add_argument('seed_y_m', type=float)
    parser.add_argument('seed_yaw_deg', type=float)
    args = parser.parse_args()
    prepare(args.run, args.prior, args.entry_m, args.seed_y_m, args.seed_yaw_deg)


if __name__ == '__main__':
    main()
