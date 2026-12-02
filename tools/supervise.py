"""Own one S1 run, its process groups, logs and GUI clients."""
import argparse
import datetime as dt
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

from world import REALISTIC, scene_arguments, scene_overrides

ROOT = Path(__file__).resolve().parents[1]
WORK = Path(os.environ['S1_WORK'])
CONTROL = WORK / 'control.sock'
BRIDGE = WORK / 'sim/install/lib/culvert_s1/sensor_bridge'


def send(command, timeout=15):
    with socket.socket(socket.AF_UNIX) as client:
        client.settimeout(timeout)
        client.connect(str(CONTROL))
        client.sendall(command.encode())
        return client.makefile().read()


def start(args):
    if not BRIDGE.is_file():
        raise SystemExit(f'请先执行 build.sh，缺少 {BRIDGE}')
    WORK.mkdir(parents=True, exist_ok=True)
    with (WORK/'supervisor.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        label = dt.datetime.now(dt.timezone(dt.timedelta(hours=8))).strftime('%Y%m%d-%H%M%S-%f')
        run = WORK/'runs'/label
        run.mkdir(parents=True)
        gen = [sys.executable, str(ROOT/'tools/world.py'), '--world', args.world, '--profile',
               args.profile, '--seed', str(args.seed), '--output', str(run)]
        for key, value in scene_overrides(args).items():
            flag = '--' + key.replace('_', '-')
            if isinstance(value, bool):
                gen.append(flag if value else '--no-' + flag[2:])
            else:
                gen.extend([flag, str(value)])
        if args.config:
            gen.extend(['--config', str(Path(args.config).resolve())])
        subprocess.run(gen, check=True)
        options = vars(args) | {'run': str(run)}
        (run/'options.json').write_text(json.dumps(options, indent=2)+'\n')
        (WORK/'latest.txt').write_text(str(run)+'\n')
        serv = [sys.executable, __file__, 'serve', str(run), str(lock.fileno())]
        print(run, flush=True)
        if args.foreground:
            return serve(run)
        with (run/'supervisor.log').open('a') as log:
            process = subprocess.Popen(serv, stdin=subprocess.DEVNULL, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True,
                                       pass_fds=(lock.fileno(),))
        for _ in range(50):
            if process.poll() is not None:
                raise SystemExit(f'启动退出，请查看 {run}/supervisor.log')
            try:
                print(send('status', 1).strip())
                return 0
            except (ConnectionError, FileNotFoundError, TimeoutError):
                time.sleep(.1)
        raise SystemExit(f'等待管理进程超时，请查看 {run}/supervisor.log')


def serve(run):
    args = json.loads((run/'options.json').read_text())
    proc = {}
    running = True

    def end(*_):
        nonlocal running
        running = False

    ros_env = os.environ | {'ROS_LOG_DIR': str(run/'ros')}
    resolved = json.loads((run/'resolved.json').read_text())
    x, y, z, yaw = resolved['scene']['spawn']
    c, s = math.cos(yaw), math.sin(yaw)
    pose = (x-.96*c+.53*s, y-.96*s-.53*c, 1.35, 0, .63, yaw+.50)
    if resolved['world'] in REALISTIC:
        pose = (x-1.35*c+.22*s, y-1.35*s-.22*c, z+1.46, 0, .36, yaw+.1)
    gui = (ROOT/'config/gazebo.gui').read_text().replace('@CAMERA_POSE@', ' '.join(map(str, pose)))
    (run/'gui.config').write_text(gui)

    def gazebo_env(kind):
        home = run/(kind+'_home')
        home.mkdir(exist_ok=True)
        env = ros_env | {'HOME': str(home)}
        core = Path('/usr/lib/wsl/lib/libd3d12core.so')
        # Ogre closes its renderer before the WSLg driver threads finish TLS teardown.
        if Path('/dev/dxg').exists() and core.is_file() and os.environ.get('S1_GZ_D3D12_PIN', '1') != '0':
            env['LD_PRELOAD'] = f"{core} " + env.get('LD_PRELOAD', '')
        return env

    def launch(name, cmd, env=None, cwd=ROOT):
        if name in proc and proc[name].poll() is None:
            return proc[name].pid
        with (run/(name+'.log')).open('a') as log:
            proc[name] = subprocess.Popen(cmd, cwd=cwd, env=env or ros_env, stdin=subprocess.DEVNULL,
                                          stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        return proc[name].pid

    def viewer(which):
        if which == 'gazebo':
            return launch('gazebo_gui', ['gz', 'sim', '-g', '-v', '3', '--gui-config',
                                         str(run/'gui.config')], env=gazebo_env('gazebo_gui'))
        if which in ('rviz', 'p1-rviz'):
            config = 'view.rviz' if which == 'rviz' else 'p1.rviz'
            command = ['rviz2', '-d', str(ROOT/'config'/config),
                       '--ros-args', '-p', 'use_sim_time:=true']
            if which == 'p1-rviz':
                command += ['-r', '/tf:=/s1/p1/tf', '-r', '/tf_static:=/s1/p1/tf_static']
            return launch(which, command)
        if which == 'p1':
            return launch('p1', ['bash', str(ROOT/'p1.sh'), 'run', str(run)])
        raise ValueError(f'未知视图 {which}')

    signal.signal(signal.SIGINT, end)
    signal.signal(signal.SIGTERM, end)
    CONTROL.unlink(missing_ok=True)
    with socket.socket(socket.AF_UNIX) as server:
        server.bind(str(CONTROL))
        CONTROL.chmod(0o600)
        server.listen(4)
        server.settimeout(.4)
        try:
            gz = ['gz', 'sim', '-v', '4', '-s', '-r']
            if args['egl']:
                gz.append('--headless-rendering')
            gz.append(str(run/'world.sdf'))
            if args.get('capture_estimator_inputs'):
                launch('rosbag', ['ros2', 'bag', 'record', '-p', '20',
                       '--storage-preset-profile', 'resilient',
                       '--qos-profile-overrides-path', str(ROOT/'config/bag_qos.yaml'),
                       '-o', str(run/'raw_bag'), '/clock', '/tf_static', '/s1/livox/custom',
                       '/s1/imu', '/s1/camera/image', '/s1/camera/camera_info', '/s1/p1/odom',
                       '/s1/track/odom'])
                deadline = time.monotonic() + 15
                while not (run/'raw_bag/raw_bag_0.db3').exists():
                    if proc['rosbag'].poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError('estimator input recorder did not open its database')
                    time.sleep(.05)
            launch('bridge', [str(BRIDGE), str(run/'resolved.json')])
            launch('gazebo', gz, env=gazebo_env('gazebo'))
            if args['gui']:
                viewer('gazebo')
            if args['rviz']:
                viewer('rviz')
            watched = ['bridge', 'gazebo']
            if args.get('capture_estimator_inputs'):
                watched.append('rosbag')
            if args['p1']:
                viewer('p1')
                if os.environ.get('S2_SIM_TIME') == '1':
                    watched.append('p1')
            if args.get('s2_prior'):
                launch('localization', ['bash', str(ROOT/'tools/s2/revisit.sh'), str(run),
                                        args['s2_prior'], str(args['s2_entry_m']),
                                        str(args['s2_seed_y_m']), str(args['s2_seed_yaw_deg'])])
                watched.append('localization')
            if args.get('s2_navigation'):
                launch('navigation', ['bash', str(ROOT/'tools/s2/navigation.sh'), str(run),
                                      args['s2_route'] or str(Path(args['s2_prior'])/'route'),
                                      args['s2_prior']])
                watched.append('navigation')
            while running:
                if any(proc[name].poll() is not None for name in watched):
                    print({name: p.poll() for name, p in proc.items()}, flush=True)
                    return 1
                try:
                    client, _ = server.accept()
                except TimeoutError:
                    continue
                with client:
                    client.settimeout(2)
                    try:
                        request = client.recv(256).decode().strip()
                        if request == 'stop':
                            end()
                            reply = '正在停止 Gazebo、桥接及查看器'
                        elif request == 'status':
                            reply = json.dumps({
                                'run': str(run),
                                'processes': {name: {'pid': p.pid, 'exit': p.poll()}
                                              for name, p in proc.items()},
                            }, ensure_ascii=False)
                        elif request in ('gazebo', 'rviz', 'p1', 'p1-rviz'):
                            reply = f'{request} PID {viewer(request)}'
                        else:
                            reply = '未知命令'
                        client.sendall((reply+'\n').encode())
                    except (OSError, ValueError) as error:
                        print(error, flush=True)
        finally:
            for sig, seconds in ((signal.SIGINT, 9), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
                active = []
                for process in reversed(list(proc.values())):
                    try:
                        os.killpg(process.pid, sig)
                        active.append(process)
                    except ProcessLookupError:
                        pass
                if not active:
                    break
                deadline = time.monotonic()+seconds
                for process in active:
                    try:
                        process.wait(timeout=max(deadline-time.monotonic(), 0))
                    except subprocess.TimeoutExpired:
                        pass
            report = {name: {'pid': p.pid, 'exit': p.poll()} for name, p in proc.items()}
            (run/'stop.json').write_text(json.dumps(report, indent=2)+'\n')
            CONTROL.unlink(missing_ok=True)
    return 0


def main():
    parser = argparse.ArgumentParser()
    commands = parser.add_subparsers(dest='command', required=True)
    run = commands.add_parser('start')
    scene_arguments(run)
    run.add_argument('--profile', choices=['low', 'standard'], default='low')
    run.add_argument('--config')
    run.add_argument('--seed', type=int, default=42)
    mode = run.add_mutually_exclusive_group()
    mode.add_argument('--gui', action='store_true')
    mode.add_argument('--headless', action='store_true')
    run.add_argument('--egl', action='store_true')
    run.add_argument('--rviz', action='store_true')
    run.add_argument('--p1', action='store_true')
    if os.environ.get('S2_SIM_TIME') == '1':
        run.add_argument('--capture-estimator-inputs', action='store_true')
        run.add_argument('--s2-prior', help='path to a completed S2.1 optimization directory')
        run.add_argument('--s2-navigation', action='store_true')
        run.add_argument('--s2-route', help='explicit directory for a validated route variant')
        run.add_argument('--s2-entry-m', type=float, default=0.0)
        run.add_argument('--s2-seed-y-m', type=float, default=-0.08)
        run.add_argument('--s2-seed-yaw-deg', type=float, default=5.0)
    run.add_argument('--foreground', action='store_true')
    commands.add_parser('stop')
    commands.add_parser('status')
    commands.add_parser('view').add_argument('viewer', choices=['gazebo', 'rviz', 'p1', 'p1-rviz'])
    serve_parser = commands.add_parser('serve')
    serve_parser.add_argument('run', type=Path)
    serve_parser.add_argument('lock', type=int)
    args = parser.parse_args()
    if getattr(args, 's2_navigation', False) and not args.s2_prior:
        parser.error('--s2-navigation requires --s2-prior')
    try:
        if args.command == 'start':
            return start(args)
        if args.command == 'serve':
            os.fstat(args.lock)
            return serve(args.run)
        print(send(args.viewer if args.command == 'view' else args.command).strip())
        if args.command == 'stop':
            deadline = time.monotonic()+15
            while CONTROL.exists() and time.monotonic() < deadline:
                time.sleep(.1)
            return int(CONTROL.exists())
        return 0
    except BlockingIOError:
        print('已有 S1 运行，请先执行 status.sh 或 stop.sh', file=sys.stderr)
        return 1
    except (ConnectionError, FileNotFoundError, TimeoutError):
        print('当前没有可连接的 S1 运行', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
