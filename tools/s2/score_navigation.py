"""Score continuous navigation without fitting to the revisit trajectory."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from score_mapping import rmse, sample


def read_csv(path):
    return np.loadtxt(path, delimiter=',', skiprows=1, ndmin=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('optimization', type=Path)
    parser.add_argument('--route', type=Path)
    args = parser.parse_args()
    out = args.run / 'autonomous'
    with (out / 'events.jsonl').open() as stream:
        events = [json.loads(line) for line in stream]
    route = json.loads((args.route or args.optimization / 'route/route.json').read_text())
    alignment = json.loads((args.optimization / 'truth_score.json').read_text())
    rotate = Rotation.from_quat(alignment['rotation_xyzw'])
    shift = alignment['translation_m']
    truth = read_csv(out / 'truth.csv')
    track = read_csv(out / 'map_base.csv')
    summary = json.loads((out / 'summary.json').read_text())
    if not len(track):
        raise ValueError('no global pose available for independent scoring')
    track = track[(track[:, 0] >= truth[0, 0]) & (track[:, 0] <= truth[-1, 0])]
    reference, reference_rot = sample(truth, track[:, 0])
    track_world = rotate.apply(track[:, 1:4]) + shift
    error = track_world - reference
    angle = (reference_rot.inv() * rotate * Rotation.from_quat(track[:, 4:8])).magnitude()
    path = np.asarray(route['segments'][0]['points'])
    path_xyz = rotate.apply(np.column_stack([path[:, :2], np.zeros(len(path))])) + shift
    axis = path_xyz[-1, :2] - path_xyz[0, :2]
    axis /= np.linalg.norm(axis)
    lateral = (reference[:, :2] - path_xyz[0, :2]) @ [-axis[1], axis[0]]
    phases = [event for event in events if event['topic'] == 'route' and event['sim_s'] is not None]
    active = np.zeros(len(track), dtype=bool)
    for earlier, later in zip(phases, phases[1:]):
        if earlier['state'] == 'RUNNING':
            active |= (track[:, 0] >= earlier['sim_s']) & (track[:, 0] < later['sim_s'])
    status = [event for event in events if event['topic'] == 'localization' and event['sim_s'] is not None]
    span = truth[-1, 0] - truth[0, 0]
    eligible = 0.0
    for index, entry in enumerate(status):
        hi = status[index + 1]['sim_s'] if index + 1 < len(status) else truth[-1, 0]
        if entry['eligible']:
            eligible += max(0.0, min(hi, truth[-1, 0]) - max(entry['sim_s'], truth[0, 0]))
    result = dict(summary=summary, samples=len(track), trusted_status_available_fraction=eligible / span,
                  position_rmse_m=float(rmse(np.linalg.norm(error, axis=1))),
                  longitudinal_lateral_vertical_rmse_m=rmse(error).tolist(),
                  attitude_rmse_deg=float(rmse(angle) * 180 / np.pi),
                  tracking_lateral_rmse_m=float(rmse(lateral[active])) if np.any(active) else None,
                  tracking_lateral_p95_m=float(np.quantile(abs(lateral[active]), .95)) if np.any(active) else None)
    (out / 'truth_score.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    values = np.column_stack((track[:, 0], reference, track_world, error, lateral))
    np.savetxt(out / 'track_comparison.csv', values, delimiter=',', comments='', fmt='%.8f',
               header='time_s,truth_x,truth_y,truth_z,estimated_x,estimated_y,estimated_z,error_x,error_y,error_z,track_lateral')
    fig, axes = plt.subplots(2, 1, figsize=(8, 6))
    axes[0].plot(path_xyz[:, 0], path_xyz[:, 1], '--', label='route')
    axes[0].plot(reference[:, 0], reference[:, 1], label='truth')
    axes[0].plot(track_world[:, 0], track_world[:, 1], label='composed map estimate')
    axes[0].set(xlabel='world X (m)', ylabel='world Y (m)')
    axes[1].plot(track[:, 0], error)
    axes[1].set(xlabel='simulation time (s)', ylabel='XYZ localization error (m)')
    axes[0].legend()
    fig.tight_layout()
    fig.savefig(out / 'navigation_tracks.png', dpi=155)
    plt.close(fig)


if __name__ == '__main__':
    main()
