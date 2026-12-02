"""Export geometry-only XYZ and plots from a native P1 binary RGB map."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    p = argparse.ArgumentParser()
    p.add_argument('pcd', type=Path)
    p.add_argument('out', type=Path)
    options = p.parse_args()
    options.out.mkdir(parents=True, exist_ok=True)
    with options.pcd.open('rb') as source:
        header = {}
        for line in source:
            if not line.startswith(b'#'):
                tag, *values = line.decode('ascii').split()
                header[tag] = values
                if tag == 'DATA':
                    break
        if header['FIELDS'] != ['x','y','z','rgb'] or header['DATA'] != ['binary'] or header['SIZE'] != ['4']*4:
            raise ValueError('expected P1 x y z rgb in 32-bit binary PCD')
        points = np.frombuffer(source.read(), dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('rgb','<u4')])
    if len(points) != int(header['POINTS'][0]):
        raise ValueError('P1 map point count mismatch')
    xyz = np.column_stack([points[k] for k in ('x','y','z')]).astype('<f4')
    rgb = np.column_stack([(points['rgb']>>s)&255 for s in (16,8,0)]).astype(np.uint8)
    with (options.out/'p1_xyz.pcd').open('wb') as out:
        out.write(('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                   f'WIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(xyz)}\n'
                   'DATA binary\n').encode())
        out.write(xyz.tobytes())
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout='constrained')
    for axis, i, label in zip(axes, [1,2], ['Y','Z']):
        axis.scatter(xyz[:,0], xyz[:,i], c=rgb/255, s=2, linewidths=0)
        axis.set(xlabel='P1 X (m)', ylabel=f'P1 {label} (m)', aspect='equal')
        axis.grid(alpha=.25)
    fig.savefig(options.out/'p1_colour_map.png', dpi=170)
    result = dict(points=len(xyz), finite=bool(np.isfinite(xyz).all()),
                  unique_rgb=len(np.unique(points['rgb'])), ranges_m=np.ptp(xyz, axis=0).tolist())
    (options.out/'p1_map.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
