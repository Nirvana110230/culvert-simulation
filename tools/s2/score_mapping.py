"""Score mapping against the independent base truth in a single initial alignment."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def read_track(path):
    return np.loadtxt(path, ndmin=2)


def sample(track, time):
    xyz = np.column_stack([np.interp(time, track[:, 0], col) for col in track[:, 1:4].T])
    rot = Slerp(track[:, 0], Rotation.from_quat(track[:, 4:8]))(time)
    return xyz, rot


def rmse(values, axis=0):
    return np.sqrt(np.mean(np.square(values), axis=axis))


def yaw(rot):
    x = rot.as_matrix()[..., :, 0]
    return np.arctan2(x[..., 1], x[..., 0])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    truth = read_track(args.run / 'evaluation/truth.tum')
    imu = json.loads((args.run / 'resolved.json').read_text())['frames']['sim_imu']
    imu_rotation = Rotation.from_euler('xyz', imu[3:])
    tracks = {key: read_track(args.out / name) for key, name in {
        'p1': 'pgo/trajectory_dense_before.tum',
        'loop': 'pgo/trajectory_dense_after.tum',
        'structure': 'structure/trajectory_dense_after.tum',
    }.items()}
    time = tracks['p1'][:, 0]
    valid = (time >= truth[0, 0]) & (time <= truth[-1, 0])
    time = time[valid]
    base_xyz, base_rot = sample(truth, time)
    reference_xyz = base_xyz + base_rot.apply(imu[:3])
    reference_rot = base_rot * imu_rotation
    before_xyz, before_rot = sample(tracks['p1'], time)
    align_yaw = Rotation.from_euler('z', yaw(reference_rot[0]) - yaw(before_rot[0]))
    shift = reference_xyz[0] - align_yaw.apply(before_xyz[0])
    moving = (base_xyz[:, 0] > np.min(base_xyz[:, 0]) + .3)
    result = {
        'frame': 'Gazebo world, initial yaw and translation only',
        'initial_stamp_s': float(time[0]),
        'rotation_xyzw': align_yaw.as_quat().tolist(),
        'translation_m': shift.tolist(),
        'samples': len(time),
        'ground_truth_imu_initial_to_final_xyz_m': (reference_xyz[-1] - reference_xyz[0]).tolist(),
        'ground_truth_trajectory_grade_percent': float(100 * np.polyfit(
            reference_xyz[moving, 0], reference_xyz[moving, 2], 1)[0]),
        'stages': {},
    }
    figures, ax = plt.subplots(3, 1, figsize=(9, 8))
    ax[0].plot(reference_xyz[:, 0], reference_xyz[:, 1], label='truth')
    ax[1].plot(reference_xyz[:, 0], reference_xyz[:, 2], label='truth')
    columns = [time, *reference_xyz.T]
    header = ['time_s', 'truth_x_m', 'truth_y_m', 'truth_z_m']
    for key, track in tracks.items():
        xyz, rot = sample(track, time)
        xyz = align_yaw.apply(xyz) + shift
        error = xyz - reference_xyz
        norm = np.linalg.norm(error, axis=1)
        closure = error[-1] - error[0]
        result['stages'][key] = {
            'position_rmse_m': float(rmse(norm)),
            'longitudinal_lateral_vertical_rmse_m': rmse(error).tolist(),
            'attitude_rmse_deg': float(rmse((reference_rot.inv() * align_yaw * rot).magnitude()) * 180 / np.pi),
            'position_p95_m': float(np.quantile(norm, .95)),
            'closure_error_xyz_m': closure.tolist(),
            'closure_error_m': float(np.linalg.norm(closure)),
            'trajectory_grade_percent': float(100 * np.polyfit(xyz[moving, 0], xyz[moving, 2], 1)[0]),
        }
        columns.extend((*xyz.T, *error.T))
        header.extend([f'{key}_{name}_m' for name in ('x', 'y', 'z', 'error_x', 'error_y', 'error_z')])
        ax[0].plot(xyz[:, 0], xyz[:, 1], label=key)
        ax[1].plot(xyz[:, 0], xyz[:, 2], label=key)
        ax[2].plot(time, norm, label=key)
    for axes, names in zip(ax, [('world X (m)', 'world Y (m)'), ('world X (m)', 'Z (m)'),
                               ('simulation time (s)', '3D position error (m)')]):
        axes.set(xlabel=names[0], ylabel=names[1])
        axes.grid(alpha=.3)
        axes.legend()
    figures.tight_layout()
    figures.savefig(args.out / 'tracks.png', dpi=155)
    plt.close(figures)
    np.savetxt(args.out / 'trajectory_comparison.csv', np.column_stack(columns), delimiter=',',
               header=','.join(header), comments='', fmt='%.8f')
    (args.out / 'truth_score.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
