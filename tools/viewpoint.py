"""Gazebo GUI camera presets; these requests never change the sensor scene."""
import argparse
import math
import subprocess


def gz(*args):
    subprocess.run(['gz', *args], check=True, timeout=12)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('view', choices=('portal', 'follow'))
    mode = parser.parse_args().view
    if mode == 'follow':
        message = ('track_mode: FOLLOW_LOOK_AT, follow_target: {name: "culvert_robot"}, '
                   'track_target: {name: "culvert_robot::ptz_yaw_link"}, follow_offset: {x:-1.5,y:-0.18,z:1.45}, '
                   'track_offset: {z:0.66}, follow_pgain:1.0, track_pgain:1.0')
        gz('topic', '-t', '/gui/track', '-m', 'gz.msgs.CameraTrack', '-p', message)
    else:
        gz('topic', '-t', '/gui/track', '-m', 'gz.msgs.CameraTrack', '-p',
           'track_mode: TRACK, track_target: {name:"culvert_structure"}, track_offset: {z:1.1}')
        pitch, yaw = .24, .13
        cp, sp, cy, sy = math.cos(pitch/2), math.sin(pitch/2), math.cos(yaw/2), math.sin(yaw/2)
        pose = ('pose: {position: {x:-6.0,y:-0.90,z:2.32}, orientation: '
                f'{{w:{cp*cy},x:{-sp*sy},y:{sp*cy},z:{cp*sy}}}}}')
        gz('service', '-s', '/gui/move_to/pose', '--reqtype', 'gz.msgs.GUICamera',
           '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', pose)


if __name__ == '__main__':
    main()
