"""Audit capture timing and compare sensor data with separately recorded simulation truth."""
import argparse
import csv
import json
from pathlib import Path
import re
import sqlite3
import struct

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


NS = 1_000_000_000
WINDOW = (148., 160.)
LIDAR = '/s1/livox/custom'
IMAGE = '/s1/camera/image'
IMU = '/s1/imu'
POINT_DTYPE = np.dtype({'names': ['offset', 'x', 'y', 'z', 'line'],
                        'formats': ['<u4', '<f4', '<f4', '<f4', 'u1'],
                        'offsets': [0, 4, 8, 12, 18], 'itemsize': 20})


def summary(values):
    values = np.asarray(values)
    if not values.size:
        return None
    return dict(zip(('min', 'median', 'p95', 'max'), np.percentile(values, [0, 50, 95, 100]).tolist()))


def timestamps(stamps, scale=1):
    stamps = np.asarray(stamps)
    if not stamps.size:
        return {'count': 0}
    lengths = np.diff(stamps)*scale
    return {'count': len(stamps), 'first_s': float(stamps[0]*scale), 'last_s': float(stamps[-1]*scale),
            'nonpositive': int(np.count_nonzero(lengths <= 0)), 'gap_ms': summary(lengths*1000)}


def read_csv(path):
    return np.genfromtxt(path, names=True, delimiter=',', encoding='utf-8')


def matrix(rows, names):
    return np.column_stack([rows[name] for name in names])


def pose_truth(samples):
    t = samples['t']
    xyz = matrix(samples, ('x', 'y', 'z'))
    rotation = Rotation.from_euler('xyz', matrix(samples, ('roll', 'pitch', 'yaw')))
    return t, xyz, rotation


def extrinsics(resolved):
    frames = resolved['frames']
    lidar = resolved['lidar']
    laser, imu, camera, gz_camera = [frames[key] for key in
                                   ('sim_livox', 'sim_imu', 'sim_camera_optical', 'gz_camera')]
    r_bl, r_bi, r_bc, r_bg = (Rotation.from_euler('xyz', item[3:]) for item in (laser, imu, camera, gz_camera))
    pairs = {}
    for name, rotation, translation, target, r_key, t_key in (
            ('lidar_to_imu', r_bi, imu[:3], laser[:3], 'R_IL', 'T_IL'),
            ('lidar_to_camera_optical', r_bc, camera[:3], laser[:3], 'R_CL', 'T_CL')):
        recomputed_r = (rotation.inv()*r_bl).as_matrix()
        recomputed_t = rotation.inv().apply(np.subtract(target, translation))
        pairs[name] = {
            'rotation_max_abs': float(np.abs(recomputed_r-np.array(lidar[r_key]).reshape(3, 3)).max()),
            'translation_error_m': float(np.linalg.norm(recomputed_t-lidar[t_key])),
        }
    pairs['gz_camera_forward_to_ros_optical'] = r_bc.inv().apply(r_bg.apply([1., 0., 0.])).tolist()
    pairs['lidar_forward_down_deg'] = float(np.degrees(np.arcsin(-r_bl.apply([1., 0., 0.])[2])))
    return pairs


def physical(run, resolved, truth, mission):
    imu = read_csv(run/'evaluation/imu.csv')
    t, xyz, rotation = pose_truth(truth)
    evaluation_t = imu['t']
    gyro = matrix(imu, ('gx', 'gy', 'gz'))
    acceleration = matrix(imu, ('ax', 'ay', 'az'))
    frame = resolved['frames']['sim_imu']
    r_bi = Rotation.from_euler('xyz', frame[3:])
    r_wi = rotation*r_bi
    imu_xyz = xyz + rotation.apply(frame[:3])
    # Differentiate world linear velocity, plus the rigid lever arm including angular acceleration.
    lever = rotation.apply(frame[:3])
    linear_w = rotation.apply(matrix(truth, ('vx', 'vy', 'vz')))
    acceleration_w = np.gradient(linear_w + np.gradient(lever, t, axis=0), t, axis=0)
    predicted_f = r_wi.inv().apply(acceleration_w + [0., 0., 9.80665])
    dt = t[2:] - t[:-2]
    predicted_w = (r_wi[:-2].inv()*r_wi[2:]).as_rotvec()/dt[:, None]
    interpolated_f = np.column_stack([np.interp(evaluation_t, t, column) for column in predicted_f.T])
    interpolated_w = np.column_stack([np.interp(evaluation_t, t[1:-1], column) for column in predicted_w.T])
    result = {'imu_csv': timestamps(evaluation_t), 'truth_csv': timestamps(t), 'windows': {}, 'holds': []}
    windows = {'148_160': WINDOW}
    phases = {phase['name']: phase for phase in mission['phases'] if 'end' in phase}
    if 'branch_reverse' in phases:
        reverse_start = phases['branch_reverse']['start']
        windows['reverse_aligned_12s'] = (reverse_start - 4., reverse_start + 8.)
    for name in ('initialize', 'branch_enter_stop', 'branch_front', 'branch_reverse', 'rejoin_in_main_settle'):
        if name in phases:
            windows[name] = (phases[name]['start'], phases[name]['end'])
    for name, (start, end) in windows.items():
        take = (evaluation_t >= max(start, t[1])) & (evaluation_t <= min(end, t[-2]))
        take_truth = (t >= start) & (t <= end)
        if not take.any() or not take_truth.any():
            continue
        residual_f = acceleration[take]-interpolated_f[take]
        norm_f = np.linalg.norm(acceleration[take], axis=1)
        spikes = np.flatnonzero(np.abs(norm_f-9.80665) > 1.)
        sensor_t = evaluation_t[take]
        spike_records = []
        for i in spikes:
            nearest = int(np.searchsorted(t, sensor_t[i]))
            bracket = slice(max(0, nearest-1), min(len(t), nearest+1))
            spike_records.append({'stamp_s': float(sensor_t[i]), 'f_mps2': acceleration[take][i].tolist(),
                                  'norm_mps2': float(norm_f[i]),
                                  'truth_bracket_s': t[bracket].tolist(),
                                  'truth_body_vx_mps': truth['vx'][bracket].tolist(),
                                  'truth_body_vz_mps': truth['vz'][bracket].tolist()})
        result['windows'][name] = {
            'sim_s': [start, end], 'sample_count': int(take.sum()),
            'imu_mean_f_mps2': acceleration[take].mean(0).tolist(),
            'truth_mean_f_mps2': interpolated_f[take].mean(0).tolist(),
            'f_residual_median_each_mps2': np.median(residual_f, axis=0).tolist(),
            'f_residual_norm_mps2': summary(np.linalg.norm(residual_f, axis=1)),
            'f_norm_deviation_gt_1_mps2': spike_records,
            'gyro_residual_norm_rps': summary(np.linalg.norm(gyro[take]-interpolated_w[take], axis=1)),
            'body_wz_rps': summary(truth['wz'][take_truth]), 'body_vx_mps': summary(truth['vx'][take_truth]),
            'base_rpy_span_deg': np.rad2deg(np.ptp(np.unwrap(matrix(truth[take_truth], ('roll', 'pitch', 'yaw')), axis=0), axis=0)).tolist(),
            'imu_position_span_m': np.ptp(imu_xyz[take_truth], axis=0).tolist(),
        }
    for hold in mission['sensor_recoveries']:
        start = hold['start_sim_s']
        end = hold.get('end_sim_s', start+.3)
        expected = evaluation_t[(evaluation_t >= start-hold['initial_ages_s']['imu']-.01)
                                & (evaluation_t <= end+.01)]
        result['holds'].append(hold | {'passive_imu_during_and_before': timestamps(expected)})
    return result


def string(data, at):
    length = struct.unpack_from('<I', data, at)[0]
    at += 4
    return data[at:at+length-1].decode(), at+length


def align(offset, alignment):
    return 4 + ((offset-4+alignment-1)//alignment)*alignment


def parse_scan(data):
    frame, at = string(data, 12)
    at = align(at, 8)
    base, claimed = struct.unpack_from('<QI', data, at)
    count = struct.unpack_from('<I', data, at+16)[0]
    at += 20
    if len(data) not in (at+20*count, at+20*count-1) or count != claimed or not count:
        raise ValueError(f'Invalid CustomMsg count {count}/{claimed} and length {len(data)-at}')
    # DDS CDR pads consecutive custom points to four bytes, and may omit the final padding.
    padded = data if len(data) == at+20*count else data+b'\0'
    return frame, base, np.frombuffer(padded, dtype=POINT_DTYPE, count=count, offset=at)


def stamped(data):
    if data[:2] != b'\x00\x01':
        raise ValueError(f'Expected little-endian CDR encapsulation, got {data[:4].hex()}')
    sec, ns = struct.unpack_from('<iI', data, 4)
    return sec*NS+ns


def lidar_pose_metrics(points, stamp, first_offsets, t, xyz, rotation, lever, fixed):
    offsets = stamp/NS + first_offsets/NS
    if offsets[0] < t[0] or offsets[-1] > t[-1]:
        return None
    poses = rotation(offsets)
    p = np.column_stack([np.interp(offsets, t, a) for a in xyz.T])+poses.apply(lever)
    poses = poses*fixed
    sampled = np.arange(0, len(points), 17)
    local = np.column_stack([points[name][sampled] for name in ('x', 'y', 'z')])
    lookup = np.searchsorted(first_offsets, points['offset'][sampled])
    corrected = poses[lookup].apply(local)+p[lookup]
    uncorrected = poses[0].apply(local)+p[0]
    return [np.linalg.norm(p[-1]-p[0]), np.degrees((poses[0].inv()*poses[-1]).magnitude()),
            np.percentile(np.linalg.norm(corrected-uncorrected, axis=1), 95)]


def inspect_bag(run, resolved, truth, mission):
    path, = sorted((run/'raw_bag').glob('*.db3'))
    rows = {}
    scan_points, scan_offsets, scan_pose, scan_pose_aligned, bad_offsets = [], [], [], [], 0
    image_formats = set()
    camera_models = set()
    reverse = next((p['start'] for p in mission['phases'] if p['name'] == 'branch_reverse'), None)
    t, xyz, rotation = pose_truth(truth)
    interpolate_rot = Slerp(t, rotation)
    laser = resolved['frames']['sim_livox']
    laser_rot = Rotation.from_euler('xyz', laser[3:])
    with sqlite3.connect(path.as_uri()+'?mode=ro', uri=True) as db:
        integrity = db.execute('PRAGMA quick_check').fetchone()[0]
        topic_rows = db.execute('SELECT id,name,type FROM topics').fetchall()
        for identifier, name, kind in topic_rows:
            extraction = 'data' if name == LIDAR else 'substr(data,1,192)'
            times, receives = [], []
            for receive, data in db.execute(f'SELECT timestamp,{extraction} FROM messages '
                                            'WHERE topic_id=? ORDER BY timestamp,id', (identifier,)):
                receives.append(receive)
                if name == '/tf_static':
                    continue
                stamp = stamped(data)
                times.append(stamp)
                if name == LIDAR:
                    frame, base, points = parse_scan(data)
                    offset = points['offset']
                    slice_starts = np.r_[True, offset[1:] != offset[:-1]]
                    slices = offset[slice_starts]
                    bad_offsets += int(base != stamp or frame != 'sim_livox' or slices[0] != 0
                                       or slices[-1] > 88_000_000 or len(slices) > 5
                                       or bool(np.any(np.diff(slices.astype('int64')) <= 0)))
                    scan_points.append(len(points))
                    scan_offsets.append((len(slices), int(slices[-1])))
                    if WINDOW[0] <= stamp/NS <= WINDOW[1]:
                        record = lidar_pose_metrics(points, stamp, slices, t, xyz, interpolate_rot, laser[:3], laser_rot)
                        if record:
                            scan_pose.append(record)
                    if reverse is not None and reverse - 4. <= stamp/NS <= reverse + 8.:
                        record = lidar_pose_metrics(points, stamp, slices, t, xyz, interpolate_rot, laser[:3], laser_rot)
                        if record:
                            scan_pose_aligned.append(record)
                elif name == IMAGE:
                    frame, at = string(data, 12)
                    height, width = struct.unpack_from('<II', data, align(at, 4))
                    encoding, at = string(data, align(at, 4)+8)
                    step, length = struct.unpack_from('<II', data, align(at+1, 4))
                    image_formats.add((frame, width, height, encoding, step, length))
                elif name == '/s1/camera/camera_info':
                    frame, at = string(data, 12)
                    at = align(at, 4)
                    height, width = struct.unpack_from('<II', data, at)
                    model, at = string(data, at+8)
                    d_size = struct.unpack_from('<I', data, align(at, 4))[0]
                    at = align(align(at, 4)+4, 8)+8*d_size
                    k = struct.unpack_from('<9d', data, at)
                    camera_models.add((frame, width, height, model, d_size, k[0], k[4], k[2], k[5]))
            rows[name] = kind, np.asarray(times, dtype='int64'), np.asarray(receives, dtype='int64')
    clock, arrival_clock = rows['/clock'][1:]
    topics = {}
    for name, (kind, times, receives) in rows.items():
        entry = {'type': kind, 'count': len(receives), 'full': timestamps(times, 1/NS)}
        if len(times):
            key = (times >= WINDOW[0]*NS) & (times <= WINDOW[1]*NS)
            got = np.searchsorted(arrival_clock, receives, side='right')-1
            comparable = got >= 0
            age = (clock[got[comparable]]-times[comparable])/1e6
            entry |= {'window_148_160': timestamps(times[key], 1/NS),
                      'relative_to_last_received_clock_ms': summary(age),
                      'relative_to_last_received_clock_ms_148_160': summary(age[key[comparable]])}
            if reverse is not None:
                key = (times >= (reverse-4.)*NS) & (times <= (reverse+8.)*NS)
                entry['window_reverse_aligned_12s'] = timestamps(times[key], 1/NS)
        topics[name] = entry
    camera_t = rows[IMAGE][1]
    lidar_t = rows[LIDAR][1]
    imu_t = rows[IMU][1]
    following = np.searchsorted(lidar_t, camera_t)
    common = (following > 0) & (following < len(lidar_t))
    idx = following[common]
    camera_lidar_delay = np.minimum(np.abs(camera_t[common]-lidar_t[idx-1]), np.abs(camera_t[common]-lidar_t[idx]))
    imu_indices = np.searchsorted(imu_t, camera_t[common])
    imu_indices = imu_indices[(imu_indices > 0) & (imu_indices < len(imu_t))]
    loss_episodes = []
    for hold in mission['sensor_recoveries']:
        start = hold['start_sim_s']
        end = hold.get('end_sim_s', start+.3)
        indices = (imu_t >= (start-hold['initial_ages_s']['imu']-.01)*NS) & (imu_t <= (end+.01)*NS)
        loss_episodes.append({'start_s': start, 'recorded_imu': timestamps(imu_t[indices], 1/NS),
                              'receive_gap_ms': summary(np.diff(rows[IMU][2][indices])/1e6)})
    return {'quick_check': integrity, 'size_bytes': path.stat().st_size, 'topics': topics,
            'clock_sim_elapsed_s': float((clock[-1]-clock[0])/NS),
            'clock_receive_wall_elapsed_s': float((arrival_clock[-1]-arrival_clock[0])/NS),
            'clock_sim_per_receive_wall': float((clock[-1]-clock[0])/(arrival_clock[-1]-arrival_clock[0])),
            'lidar': {'point_count': summary(scan_points), 'noncompliant_scan_count': bad_offsets,
                      'slice_count': summary(np.array(scan_offsets)[:, 0]),
                      'last_offset_ms': summary(np.array(scan_offsets)[:, 1]/1e6),
                      'source_origin_motion_m_148_160': summary(np.array(scan_pose)[:, 0]) if scan_pose else None,
                      'source_rotation_deg_148_160': summary(np.array(scan_pose)[:, 1]) if scan_pose else None,
                      'point_p95_motion_impact_m_148_160': summary(np.array(scan_pose)[:, 2]) if scan_pose else None,
                      'source_origin_motion_m_reverse_aligned': summary(np.array(scan_pose_aligned)[:, 0]) if scan_pose_aligned else None,
                      'source_rotation_deg_reverse_aligned': summary(np.array(scan_pose_aligned)[:, 1]) if scan_pose_aligned else None,
                      'point_p95_motion_impact_m_reverse_aligned': summary(np.array(scan_pose_aligned)[:, 2]) if scan_pose_aligned else None},
            'camera': {'formats': [list(fmt) for fmt in sorted(image_formats)],
                       'camera_info': [list(model) for model in sorted(camera_models)],
                       'image_stamps_not_in_camera_info': int(len(np.setdiff1d(camera_t, rows['/s1/camera/camera_info'][1]))),
                       'closest_scan_start_ms': summary(camera_lidar_delay/1e6),
                       'imu_bracket_ms': summary((imu_t[imu_indices]-imu_t[imu_indices-1])/1e6)},
            'imu_during_holds': loss_episodes}


def synchronization_log(run):
    with (run/'p1/diagnostics/preprocess_timing.csv').open() as stream:
        scans = list(csv.DictReader(stream))
    point_log = re.compile(r'Input point number: (\d+)')
    warning_log = re.compile(r'\[([0-9.]+)\].*IMU and LiDAR not synced! delta time: ([+-]?[0-9.]+)')
    count = 0
    previous_stamp = None
    groups = {}
    with (run/'p1.log').open() as stream:
        for line in stream:
            points = point_log.search(line)
            if points:
                if count >= len(scans) or int(points[1]) != int(scans[count]['input_points']):
                    return {'paired_preprocess_rows': count, 'exact_match': False}
                previous_stamp = float(scans[count]['scan_s'])
                count += 1
            warning = warning_log.search(line)
            if warning:
                groups.setdefault(previous_stamp, []).append((float(warning[1]), float(warning[2])))
    return {'paired_preprocess_rows': count, 'exact_match': count == len(scans),
            'count': sum(map(len, groups.values())),
            'clusters': [{'last_preprocessed_scan_s': key, 'count': len(series),
                          'sampled_delta_lidar_minus_imu_s': summary([s[1] for s in series]),
                          'logged_realtime_epoch_s': [series[0][0], series[-1][0]]}
                         for key, series in groups.items()]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    run = args.run.resolve()
    resolved = json.loads((run/'resolved.json').read_text())
    mission = json.loads((run/'evaluation/mission.json').read_text())
    truth = read_csv(run/'evaluation/truth.csv')
    result = {'run': run.name, 'motion_completed': mission['completed'], 'phases': [
        (p['name'], p['start'], p.get('end')) for p in mission['phases']],
              'physical': physical(run, resolved, truth, mission), 'extrinsics': extrinsics(resolved),
              'p1_sync_log': synchronization_log(run)}
    if (run/'raw_bag/metadata.yaml').is_file():
        result['bag'] = inspect_bag(run, resolved, truth, mission)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
