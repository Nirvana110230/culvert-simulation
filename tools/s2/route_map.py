"""Project the frozen survey map and validate short directed routes for the full footprint."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from localization_params import extrinsics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('navigation', type=Path)
    parser.add_argument('optimization', type=Path)
    parser.add_argument('--start-m', type=float, default=.30)
    parser.add_argument('--length-m', type=float, default=3.0)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.navigation / 'scripts/route_navigation'))
    from build_map import (Grid, digest, encode_map, make_ground_model, map_state,
                           original_scans, project_obstacles, raster_footprint, ray_support, read_pcd)

    prior = args.optimization / 'prior'
    structure = args.optimization / 'structure'
    survey_run = args.optimization.parent
    manifest = json.loads((prior / 'manifest.json').read_text())
    cloud = prior / manifest['path']
    dense = structure / 'trajectory_dense_after.tum'
    if digest(cloud) != manifest['sha256'] or digest(dense) != manifest['source_dense_trajectory_sha256']:
        raise ValueError('frozen survey checksums do not match')
    points = read_pcd(cloud)
    survey = np.loadtxt(dense, ndmin=2)
    resolved = json.loads((survey_run / 'resolved.json').read_text())
    imu_base, _ = extrinsics(resolved)
    base = survey[:, 1:4] + Rotation.from_quat(survey[:, 4:8]).apply(imu_base[:3, 3])
    length = resolved['robot']['length']
    width = resolved['robot']['width']
    half = (length / 2, width / 2)
    grid = Grid.covering(points, .05)
    nearest, index = cKDTree(base[::4, :2]).query(points[:, :2])
    height = points[:, 2] - base[::4, 2][index]
    surface = height[(nearest <= .55) & (height >= -.08) & (height <= .20)]
    if len(surface) < 30:
        raise ValueError('insufficient surveyed ground or water-surface returns')
    observed_surface = float(np.median(surface))
    floor, tree, floor_points = make_ground_model(points, survey[::4, 1:4],
                                                 resolved['frames']['sim_imu'][2] - observed_surface)
    occupied, _ = project_obstacles(grid, points, tree, floor[:, 2], .16, 1.08)
    scans = original_scans(survey_run / 'p1/keyframes/index.csv',
                           structure / 'trajectory_after.tum', 1)
    rays, scan_count, ray_count = ray_support(grid, occupied, tree, floor[:, 2], scans, 1.08)
    state, counts = map_state(grid, floor_points, base[:, :2], occupied, rays, .60)
    xy = base[:, :2]
    distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    center = xy[0].copy()
    window = xy[(distance >= args.start_m) & (distance <= args.start_m + args.length_m + .45)]
    if len(window) < 12 or args.length_m <= 0.0:
        raise ValueError('insufficient surveyed route samples')
    _, _, axis = np.linalg.svd(window - window.mean(axis=0), full_matrices=False)
    direction = axis[0]
    if direction @ (window[-1] - window[0]) < 0:
        direction = -direction
    yaw = float(np.arctan2(direction[1], direction[0]))
    lateral = np.array([-direction[1], direction[0]])
    center += lateral * np.median((window - center) @ lateral)
    path = center + np.linspace(args.start_m, args.start_m + args.length_m,
                                int(np.ceil(args.length_m / .02)) + 1)[:, None] * direction
    fail = [float(s * .02) for s, xy in enumerate(path)
            if not raster_footprint(grid, state, *xy, yaw, margin=.01, half_size=half)]
    out = args.output or args.optimization / 'route'
    out.mkdir()
    evidence = dict(map_sha256=manifest['sha256'], footprint_m=[length, width],
                    padding_m=.01, height_band_above_surface_m=[.16, 1.08], cells=counts,
                    observed_surface_above_base_m=observed_surface, surface_support=len(surface),
                    scans=scan_count, rays=ray_count, invalid_path_samples_m=fail)
    (out / 'map_evidence.json').write_text(json.dumps(evidence, indent=2) + '\n')
    encode_map(out, grid, state)
    if fail:
        raise ValueError(f'{len(fail)} route samples fail the known-free footprint check')
    waypoints = [[float(x), float(y), yaw] for x, y in path[::2]]
    if len(path) % 2 == 0:
        waypoints.append([*path[-1].tolist(), yaw])
    route = dict(frame='map', id=manifest['version'] + '-short',
                 segments=[dict(name='main_forward', points=waypoints, direction=1, speed=.15, dwell_s=1.5),
                           dict(name='main_reverse', points=waypoints[::-1], direction=-1, speed=.12, dwell_s=1.5)])
    (out / 'route.json').write_text(json.dumps(route, indent=2) + '\n')


if __name__ == '__main__':
    main()
