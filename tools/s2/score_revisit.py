"""Score R3.4 decisions and accepted LiDAR poses against isolated world truth."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from localization_params import extrinsics
from score_mapping import read_track, rmse, sample


def score_poses(run, prior, accepted):
    truth = read_track(run / 'evaluation/truth.tum')
    valid = [row for row in accepted if truth[0, 0] <= row['stamp_ns'] * 1e-9 <= truth[-1, 0]]
    if not valid:
        return None
    params = json.loads((run / 'resolved.json').read_text())
    imu_base, imu_lidar = extrinsics(params)
    alignment = json.loads((prior / 'truth_score.json').read_text())
    rotate = Rotation.from_quat(alignment['rotation_xyzw'])
    shift = alignment['translation_m']
    stamps = np.array([row['stamp_ns'] * 1e-9 for row in valid])
    base = np.array([row['T_map_source'] for row in valid]) @ np.linalg.inv(imu_lidar) @ imu_base
    estimate = rotate.apply(base[:, :3, 3]) + shift
    reference, reference_rot = sample(truth, stamps)
    error = estimate - reference
    pos_error = np.linalg.norm(error, axis=1)
    orient_error = (reference_rot.inv() * rotate * Rotation.from_matrix(base[:, :3, :3])).magnitude()
    steps = np.linalg.norm(np.diff(error, axis=0), axis=1)
    file = run / 'r34_truth_comparison.csv'
    np.savetxt(file, np.column_stack((stamps, reference, estimate, error)), delimiter=',',
               header='time_s,truth_x,truth_y,truth_z,r34_x,r34_y,r34_z,error_x,error_y,error_z',
               comments='', fmt='%.8f')
    return dict(samples=len(stamps), position_rmse_m=float(rmse(pos_error)),
                longitudinal_lateral_vertical_rmse_m=rmse(error).tolist(),
                attitude_rmse_deg=float(rmse(orient_error) * 180 / np.pi),
                max_position_error_m=float(pos_error.max()),
                max_successive_error_step_m=float(steps.max()) if len(steps) else None)


def summarize(run, prior):
    with (run / 'localization.jsonl').open() as stream:
        events = [json.loads(line) for line in stream]
    attempts = [row for row in events if row['kind'] == 'match']
    accepted = [row for row in attempts if row['accepted']]
    candidates = [item for row in attempts for item in row.get('candidates', [])]
    states = [row for row in events if row['measurement_clock_ns'] and 'localization_valid' in row]
    clock = [row['measurement_clock_ns'] for row in events if row['measurement_clock_ns']]
    end = max(clock)
    trusted = 0
    for index, state in enumerate(states):
        if state['localization_valid'] and state['valid_until_ns']:
            next_stamp = states[index + 1]['measurement_clock_ns'] if index + 1 < len(states) else end
            limit = min(next_stamp, state['valid_until_ns'])
            trusted += max(0, limit - state['measurement_clock_ns'])
    span = end - min(clock)
    decision_times = np.array([row['stamp_ns'] for row in accepted]) * 1e-9
    captures = json.loads((run / 'evaluation/metrics.json').read_text())
    weak = [item['weak_ratio'] for item in candidates if item.get('weak_ratio') is not None]
    evidence = {
        'map_sha256': attempts[0]['map_sha256'] if attempts else None,
        'run': run.name,
        'match_groups': len(attempts),
        'candidate_count': len(candidates),
        'accepted_groups': len(accepted),
        'first_lock_measurement_stamp_sim_s': float(decision_times[0]) if accepted else None,
        'first_lock_decision_sim_s': accepted[0]['measurement_clock_ns'] * 1e-9 if accepted else None,
        'trusted_estimator_availability_fraction': trusted / span if span else None,
        'measurement_observed_duration_s': span * 1e-9,
        'global_update_hz': float((len(accepted) - 1) / (decision_times[-1] - decision_times[0]))
            if len(accepted) > 1 else 0.0,
        'absolute_precision': score_poses(run, prior, accepted),
        'reason_counts': dict(Counter(row['reason'] for row in attempts)),
        'weak_ratio_p50_p95': np.quantile(weak, [.5, .95]).tolist() if weak else None,
        'reason_counts_candidates': dict(Counter(item['reason'] for item in candidates)),
        'resources': captures['resources'],
        'rtf': captures['real_time_factor'],
    }
    (run / 'revisit_score.json').write_text(json.dumps(evidence, indent=2, allow_nan=False) + '\n')
    print(json.dumps(evidence, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('prior', type=Path)
    args = parser.parse_args()
    summarize(args.run, args.prior)
