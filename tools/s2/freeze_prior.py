"""Freeze a registration map from the optimized native P1 PCD."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('navigation', type=Path)
    parser.add_argument('optimization', type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.navigation / 'scripts/r3'))
    from map_prior import sha256, voxels, write_cloud, xyz_memmap

    src = args.optimization / 'structure/map_after.pcd'
    frame_doc = json.loads((src.parent / 'map_to_odom.json').read_text())
    if (frame_doc['parent'], frame_doc['child']) != ('map_gravity', 'camera_init'):
        raise ValueError('unexpected optimized map frame')
    out = args.optimization / 'prior'
    out.mkdir()
    cloud = out / 'map.pcd'
    points = voxels(xyz_memmap(src), .06)
    write_cloud(cloud, points)
    track = np.loadtxt(src.parent / 'trajectory_after.tum', ndmin=2)
    manifest = {
        'id': 's2-real-short',
        'version': args.optimization.parent.name + '-' + args.optimization.name,
        'path': cloud.name,
        'sha256': sha256(cloud),
        'frame': 'map_gravity',
        'units': 'm',
        'gravity': 'Native P1 initialization and existing GTSAM structure optimizer, +Z up',
        'origin': 'Initial gravity-aligned optimized P1 IMU pose',
        'first_optimized_imu_pose_tum': track[0].tolist(),
        'source_dense_trajectory_sha256': sha256(src.parent / 'trajectory_dense_after.tum'),
        'points': len(points),
        'voxel_leaf_m': .06,
        'source_optimized_pcd_sha256': sha256(src),
        'source_optimized_trajectory_sha256': sha256(src.parent / 'trajectory_after.tum'),
    }
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')


if __name__ == '__main__':
    main()
