"""Resolve the tracked P1 configuration against the actual S1 sensor profile."""
import argparse
import hashlib
import json
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[1]
PIN = '076411d4aae7a640e225b3b59b3da32dc0255d14'


def verify(source):
    origin = json.loads((source/'.p1-origin.json').read_text())
    if origin['commit'] != PIN or not origin['files']:
        raise ValueError('incorrect P1 source provenance')
    actual = {path.relative_to(source).as_posix() for root in ('src', 'deps', 'include')
              for path in (source/root).rglob('*') if path.is_file()}
    if actual != set(origin['files']):
        raise ValueError('unexpected or missing P1 build source files')
    for name, git_hash in origin['files'].items():
        data = (source/name).read_bytes()
        blob = hashlib.sha1(f'blob {len(data)}\0'.encode()+data).hexdigest()
        if blob != git_hash or hashlib.sha256(data).hexdigest() != origin['sha256'][name]:
            raise ValueError(f'P1 blob changed: {name}')


def convert(config, dest):
    sim = json.loads(config.read_text())
    data = yaml.safe_load((ROOT/'config/p1_field_defaults.yaml').read_text(encoding='utf-8-sig'))
    p = data['/**']['ros__parameters']
    p.update({'common.lid_topic': '/s1/livox/custom', 'common.imu_topic': '/s1/imu',
              'common.img_topic': '/s1/camera/image', 'use_sim_time': True,
              'time_offset.img_time_offset': 0.0, 'time_offset.imu_time_offset': 0.0,
              'time_offset.lidar_time_offset': 0.0, 'time_offset.exposure_time_init': 0.0,
              'pcd_save.pcd_save_en': True, 'pcd_save.type': 0,
              'pcd_save.interval': -1, 'pcd_save.filter_size_pcd': 0.08,
              'publish.dense_map_en': True, 'evo.pose_output_en': True, 'evo.seq_name': 's1'})
    lidar = sim['lidar']
    for name, key in [('extrinsic_R','R_IL'), ('extrinsic_T','T_IL'),
                      ('Rcl','R_CL'), ('Pcl','T_CL')]:
        p['extrin_calib.'+name] = [float(x) for x in lidar[key]]
    for name in ('width', 'height', 'fx', 'fy', 'cx', 'cy'):
        p['parameter_blackboard.'+name] = sim['camera'][name]
    for i in range(4):
        p[f'parameter_blackboard.d{i}'] = 0.0
    p['parameter_blackboard.scale'] = 1.0
    dest.write_text(yaml.safe_dump(data, sort_keys=False))


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    commands = p.add_subparsers(dest='command', required=True)
    commands.add_parser('verify').add_argument('source', type=Path)
    cfg = commands.add_parser('config')
    cfg.add_argument('resolved', type=Path)
    cfg.add_argument('output', type=Path)
    a = p.parse_args()
    if a.command == 'verify':
        verify(a.source)
    else:
        convert(a.resolved, a.output)
