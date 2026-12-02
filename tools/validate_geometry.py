"""Check surface returns and optical projection against authored dimensions."""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np


def rotrpy(r, p, y):
    cr, cp, cy = np.cos([r, p, y])
    sr, sp, sy = np.sin([r, p, y])
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def rotquat(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('record', type=Path)
    args = parser.parse_args()
    cfg = json.loads((args.run/'resolved.json').read_text())
    metrics = json.loads((args.record/'metrics.json').read_text())
    if cfg['world'] != '01':
        raise SystemExit('geometry reference is World 01')
    with (args.record/'truth.csv').open() as inp:
        truth = np.array([[float(row[k]) for k in ('t','x','y','z','qx','qy','qz','qw')]
                          for row in csv.DictReader(inp)])
    samples = np.load(args.record/'scan_samples.npz')
    lidar = cfg['frames']['sim_livox']
    camera = cfg['frames']['sim_camera_optical']
    map_r = rotrpy(*lidar[3:])
    camera_r = rotrpy(*camera[3:])
    scene = cfg['scene']
    nearest = lambda t: truth[int(np.argmin(np.abs(truth[:,0]-t)))]
    scans = []
    for i, scan in enumerate(metrics['scans']):
        row = nearest(scan['stamp_s'])
        r = rotquat(*row[4:])
        world_xyz = (samples[f'scan_{i}']@map_r.T+lidar[:3])@r.T+row[1:4]
        x, y, z = world_xyz.T
        faces = np.stack([np.abs(z), np.abs(z-scene['height']),
                          np.abs(y-scene['width']/2), np.abs(y+scene['width']/2),
                          np.abs(x), np.abs(x-scene['length'])])
        error = np.min(faces, axis=0)
        target = (abs(x-3.9)<.07)&(abs(y-.67)<.12)&(abs(z-.69)<.12)
        scans.append(dict(n=len(x), shell_inlier_fraction=float(np.mean(error<.045)),
                          shell_residual_median_m=float(np.median(error)),
                          projection_target_range_hits=int(sum(target)),
                          nearest_surface_count=np.bincount(np.argmin(faces, axis=0),
                                                            minlength=6).tolist()))
    first = metrics['images'][0]['t']
    row = nearest(first)
    r = rotquat(*row[4:])
    # Face centre, not the centre of its enclosing collision box.
    target = (np.array([3.87, .67, .69])-row[1:4])@r
    cam = (target-camera[:3])@camera_r
    intr = cfg['camera']
    predicted = np.array([intr['cx'] + intr['fx']*cam[0]/cam[2],
                          intr['cy'] + intr['fy']*cam[1]/cam[2]])
    image = cv2.imread(str(args.record/'image_0.png'))
    b, g, red = image.astype(np.float32).transpose(2,0,1)
    py, px = np.where((red>65)&(red>2*g)&(red>2*b))
    measured = np.array([np.mean(px), np.mean(py)]) if len(px) else None
    result = dict(shell_faces=['floor','roof','+Y','-Y','near','far'], scans=scans,
                  projected_pixel=predicted.tolist(), detected_red_pixels=len(px),
                  measured_pixel=measured.tolist() if measured is not None else None,
                  pixel_error=float(np.linalg.norm(measured-predicted)) if measured is not None else None)
    if measured is not None:
        cv2.drawMarker(image, tuple(np.rint(predicted).astype(int)), (0,240,255), cv2.MARKER_CROSS, 26, 2)
        cv2.circle(image, tuple(np.rint(measured).astype(int)), 8, (255,220,0), 2)
        cv2.imwrite(str(args.record/'projection.png'), image)
    output = json.dumps(result, indent=2)
    (args.record/'geometry.json').write_text(output+'\n')
    print(output)


if __name__ == '__main__':
    main()
