"""Generate and open a static engineering view with its own Gazebo transport."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

from world import ROOT, add, generate


def local_point(origin, yaw, x, y, z):
    return (origin[0]+x*math.cos(yaw)-y*math.sin(yaw),
            origin[1]+x*math.sin(yaw)+y*math.cos(yaw), origin[2]+z)


def static_gui(path, pose):
    template = (ROOT/'config/gazebo.gui').read_text(encoding='utf-8')
    template = template[template.index('<window>'):].replace('@CAMERA_POSE@', pose)
    config = ET.fromstring('<cfg>'+template+'</cfg>')
    keep = {'MinimalScene', 'GzSceneManager', 'InteractiveViewControl'}
    for plugin in config.findall('plugin'):
        if plugin.get('filename') not in keep:
            config.remove(plugin)
        elif plugin.get('filename') == 'MinimalScene':
            plugin.find('ambient_light').text = '.14 .14 .14'
            plugin.set('name', 'Realistic engineering view')
    path.write_text('<?xml version="1.0"?>\n' +
                    '\n'.join(ET.tostring(el, encoding='unicode') for el in config),
                    encoding='utf-8')


def generate_preview(out, position, seed, angle='front'):
    marker = out/'engineering-preview.json'
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()) and not marker.exists():
        raise ValueError('请选择空目录或现有工程预览目录，避免覆盖采集文件')
    station, yaw = (.62, math.pi) if position == 'portal' else (3.0, 0.)
    sdf, resolved = generate('real-short', 'low', seed, output_dir=out,
                             overrides=dict(spawn_s=station, water_dynamic=False))
    world = sdf.find('world')
    world.set('name', 'engineering_preview')
    # Retain the scene publisher alone. The static world has no acquisition,
    # controller, contact, truth, physics or custom simulation systems.
    for parent in world.iter():
        for el in list(parent):
            if el.tag == 'sensor' or (el.tag == 'plugin' and
                                       el.get('name') != 'gz::sim::systems::SceneBroadcaster'):
                parent.remove(el)
    robot = world.find("model[@name='culvert_robot']")
    add(robot, 'static', True)
    bed_height = station*resolved['scene']['grade']
    origin = (station, 0., bed_height)
    slope_pitch = -math.atan(resolved['scene']['grade'])*math.cos(yaw)
    robot.find('pose').text = ' '.join(map(str, (*origin, 0., slope_pitch, yaw)))
    for lamp in world.findall('light'):
        world.remove(lamp)
    world.find('scene/ambient').text = '.14 .14 .14 1'
    keys = (('key', (1.05, -.67, 1.50), (1., .91, .80, 1), 2.3),
            ('fill', (.44, .79, 1.12), (.80, .89, 1., 1), 1.1),
            ('rim', (-.84, .25, 1.42), (.85, .91, 1., 1), 1.0))
    view_sign = 1 if angle == 'front' else -1
    for name, local, color, intensity in keys:
        lamp = add(world, 'light', name='engineering_'+name, type='point')
        add(lamp, 'pose', (*local_point(origin, yaw, local[0]*view_sign, local[1], local[2]), 0, 0, 0))
        add(lamp, 'diffuse', color)
        add(lamp, 'specular', (.16, .16, .16, 1))
        add(lamp, 'intensity', intensity)
        add(lamp, 'cast_shadows', name == 'key')
        att = add(lamp, 'attenuation')
        for key, val in dict(range=4.0, constant=1., linear=.24, quadratic=.38).items():
            add(att, key, val)
    for lamp in world.findall('.//light'):
        visible = lamp.find('visualize')
        if visible is None:
            visible = add(lamp, 'visualize')
        visible.text = 'false'
    camera = local_point(origin, yaw, view_sign*1.26, -.86, 1.14)
    target = local_point(origin, yaw, 0., 0., .50)
    dx, dy, dz = [b-a for a, b in zip(camera, target)]
    pose = (*camera, 0., math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy,dx))
    camera_text = ' '.join(format(v, '.10g') for v in pose)
    world.find('gui/camera/pose').text = camera_text
    ET.indent(sdf)
    model_path = out/'engineering-preview.sdf'
    ET.ElementTree(sdf).write(model_path, encoding='utf-8', xml_declaration=True)
    static_gui(out/'engineering-preview.gui', camera_text)
    marker.write_text(json.dumps(dict(
        purpose='仅用于结构展示与工程截图，附加局部工作灯',
        source_world='real-short', seed=seed, position=position, robot_pose=robot.findtext('pose'),
        viewer_pose=pose, angle=angle, local_work_lights=[k[0] for k in keys],
        sensors=len(world.findall('.//sensor')), systems=[p.get('name') for p in world.findall('.//plugin')],
        sdf_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest()),
        indent=2, ensure_ascii=False)+'\n', encoding='utf-8')


def show(out, seconds):
    partition = 'culvert_engineering_' + uuid.uuid4().hex
    home = out/'viewer_home'
    home.mkdir(exist_ok=True)
    env = os.environ.copy()
    env.update(HOME=str(home), GZ_PARTITION=partition, GZ_IP='127.0.0.1')
    env.setdefault('QT_QPA_PLATFORM', 'xcb')
    core = Path('/usr/lib/wsl/lib/libd3d12core.so')
    if Path('/dev/dxg').exists():
        env.setdefault('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'NVIDIA')
        if core.is_file() and env.get('S1_GZ_D3D12_PIN', '1') != '0':
            env['LD_PRELOAD'] = str(core)+' '+env.get('LD_PRELOAD', '')
    command = ['gz', 'sim', '-v', '3', '--gui-config', str(out/'engineering-preview.gui'),
               str(out/'engineering-preview.sdf')]
    interrupted = False

    def stop(*_):
        nonlocal interrupted
        interrupted = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    with (out/'viewer.log').open('w') as log:
        proc = subprocess.Popen(command, cwd=out, env=env, stdout=log, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True)
        deadline = time.monotonic()+seconds
        print(f'工程视图 {partition}，最长显示 {seconds} 秒。关闭窗口或按 Ctrl+C 可结束。', flush=True)
        try:
            while proc.poll() is None and not interrupted and time.monotonic() < deadline:
                time.sleep(.20)
            ended = proc.poll()
        finally:
            # gz sim may have separate server / GUI children after its launcher exits.
            for sig, grace in ((signal.SIGINT, 2.), (signal.SIGTERM, 1.), (signal.SIGKILL, .4)):
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    break
                limit = time.monotonic()+grace
                while time.monotonic() < limit:
                    proc.poll()
                    try:
                        os.killpg(proc.pid, 0)
                    except ProcessLookupError:
                        break
                    time.sleep(.10)
            proc.wait(timeout=2.)
    return ended or 0


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--position', choices=('portal','interior'), default='portal')
    p.add_argument('--angle', choices=('front','rear'), default='front')
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--seconds', type=int, default=120)
    p.add_argument('--generate-only', action='store_true')
    args = p.parse_args()
    if args.seconds <= 0:
        p.error('--seconds 应为正数')
    out = args.output.resolve()
    generate_preview(out, args.position, args.seed, args.angle)
    print(out/'engineering-preview.sdf', flush=True)
    return 0 if args.generate_only else show(out, args.seconds)


if __name__ == '__main__':
    sys.exit(main())
