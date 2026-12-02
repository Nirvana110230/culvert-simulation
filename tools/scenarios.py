"""Generate repeatable branch, wall-collision, and ramp configurations."""
import argparse
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser()
    p.add_argument('out', type=Path)
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    for kind in ('branch', 'collision', 'ramp'):
        cfg = json.loads((ROOT/'config/s1.json').read_text())
        if kind == 'branch':
            cfg['worlds']['03']['spawn'] = [7.0, 0.0, .008, math.pi/2]
        elif kind == 'collision':
            cfg['worlds']['01']['obstacles'] = [[2.40, 0.0, .20, 1.3, .60]]
        elif kind == 'ramp':
            cfg['worlds']['01']['ramp'] = {'start_x': 1.90, 'length': 2.5, 'width': 1.6,
                                          'angle_deg': 8.0}
        (args.out/(kind+'.json')).write_text(json.dumps(cfg, indent=2)+'\n')


if __name__ == '__main__':
    main()
