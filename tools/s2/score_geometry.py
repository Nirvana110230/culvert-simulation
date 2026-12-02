"""Score each wall and the observed low surface in the independent world frame."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from score_mapping import read_truth


def pcd_xyz(path):
    with path.open('rb') as stream:
        header = {}
        for line in stream:
            items = line.decode('ascii').split()
            if items and not items[0].startswith('#'):
                header[items[0]] = items[1:]
            if items[:1] == ['DATA']:
                break
        if header['DATA'] != ['binary'] or header['FIELDS'][:3] != ['x', 'y', 'z']:
            raise ValueError('expected four float fields from the optimized backend')
        if header['SIZE'] != ['4'] * 4:
            raise ValueError('unexpected PCD element size')
        xyz = np.fromfile(stream, '<f4').reshape(-1, 4)[:, :3]
        if len(xyz) != int(header['POINTS'][0]):
            raise ValueError('PCD point count mismatch')
        return xyz


def summarize_cloud(xyz, scene, s0, s1):
    grade = scene['grade']
    all_x, all_y, all_z = xyz.T
    near_main = ((all_x >= np.floor(s0)) & (all_x < np.ceil(s1))
                 & (abs(all_y) <= max(.5, scene['width'] / 2 + .24)))
    x, y, z = xyz[near_main].T
    z_local = z - grade * x
    x_bins = np.arange(np.floor(s0), np.ceil(s1) + 1)
    slices = []
    floor = []
    for lo, hi in zip(x_bins, x_bins[1:]):
        interval = (x >= lo) & (x < hi)
        if any(lo - .4 <= branch['x'] <= hi + .4 for branch in scene['branches']):
            continue
        low = interval & (abs(y) <= .5) & (abs(z_local - scene['water_depth']) <= .12)
        if low.sum() >= 20:
            floor.append((float(np.median(x[low])), float(np.median(z[low])), int(low.sum())))
        for sign in (-1, 1):
            offset = sign * y - scene['width'] / 2
            keep = interval & (abs(offset) < .24) & (z_local >= .26) & (z_local <= .92)
            if keep.sum() >= 20:
                q = np.quantile(offset[keep], [.10, .50, .90])
                slices.append(dict(x_m=float(lo), side=sign, samples=int(keep.sum()),
                                   offset_p10_p50_p90_m=q.tolist(),
                                   transverse_band_p90_minus_p10_m=float(q[2] - q[0])))
    branch_walls = []
    for branch in scene['branches']:
        depth = branch['side'] * all_y - scene['width'] / 2
        near_branch = (abs(all_x - branch['x']) <= branch['width'] / 2 + .16) & (
            (depth >= 0) & (depth < np.ceil(branch['length'])))
        bx, bz, depth = all_x[near_branch], all_z[near_branch], depth[near_branch]
        local_z = bz - grade * bx
        for lo in range(int(np.ceil(branch['length']))):
            band = (depth >= lo) & (depth < lo + 1) & (local_z >= .26) & (local_z <= .92)
            for side in (-1, 1):
                offset = side * (bx - branch['x']) - branch['width'] / 2
                keep = band & (abs(offset) < .16)
                if keep.sum() >= 20:
                    q = np.quantile(offset[keep], [.10, .50, .90])
                    branch_walls.append(dict(branch_mouth_x_m=branch['x'], depth_m=lo,
                                             side=side, samples=int(keep.sum()),
                                             offset_p10_p50_p90_m=q.tolist(),
                                             transverse_band_p90_minus_p10_m=float(q[2] - q[0])))
    return dict(walls=slices, observed_surface_bins=floor, branch_wall_slices=branch_walls,
                median_slice_wall_band_m=float(np.median([
                    row['transverse_band_p90_minus_p10_m'] for row in slices])) if slices else None,
                median_branch_wall_band_m=float(np.median([
                    row['transverse_band_p90_minus_p10_m'] for row in branch_walls]))
                if branch_walls else None,
                observed_surface_grade_percent=float(100 * np.polyfit(
                    [row[0] for row in floor], [row[1] for row in floor], 1)[0]) if len(floor) >= 3 else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    alignment = json.loads((args.out / 'truth_score.json').read_text())
    scene = json.loads((args.run / 'resolved.json').read_text())['scene']
    if scene['alignment'] != 'straight':
        raise ValueError('straight reference section required')
    truth = read_truth(args.run)
    limits = [0., 1.] if (args.run / 'evaluation/mission.json').is_file() else [.03, .97]
    begin, end = np.quantile(truth[:, 1], limits)
    rotate = Rotation.from_quat(alignment['rotation_xyzw'])
    shift = alignment['translation_m']
    result = {'route_reference_range_x_m': [float(begin), float(end)],
              'scene_grade_percent': 100 * scene['grade'],
              'wall_width_method': 'P90−P10 per 1 m slice near each independent wall reference; '
              'missing slices may indicate lack of returns or offsets outside the evaluation band',
              'stages': {}}
    for key, path in [('p1', 'pgo/map_before.pcd'), ('pgo', 'pgo/map_after.pcd'),
                      ('structure', 'structure/map_after.pcd')]:
        world = rotate.apply(pcd_xyz(args.out / path)) + shift
        result['stages'][key] = summarize_cloud(world, scene, begin, end)
    (args.out / 'geometry_score.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
