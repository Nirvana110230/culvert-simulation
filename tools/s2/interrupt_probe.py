"""Interrupt one S2 process during an active task and restore its execution."""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import time


def read_pid(run, kind):
    if kind == 'command':
        log = (run / 'navigation.log').read_text()
        matches = re.findall(r'\[controller_server-\d+\]: process started with pid \[(\d+)\]', log)
        if len(matches) != 1:
            raise ValueError('expected exactly one S2 controller_server')
        pid = int(matches[0])
        command = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
        if not command[0].endswith(b'/nav2_controller/controller_server'):
            raise ValueError('controller PID identity mismatch')
    else:
        path = run / 'p1/gravity_events.jsonl'
        event = json.loads(path.read_text().splitlines()[0])
        pid = event['pid']
        command = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
        if (event['session_id'] != run.name or not command[0].endswith(b'/fastlivo_mapping')
                or os.fsencode(run / 'p1/p1.yaml') not in command):
            raise ValueError('P1 PID identity mismatch')
    return pid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('kind', choices=('command', 'p1'))
    args = parser.parse_args()
    out = args.run / (args.kind + '_probe.jsonl')
    events = args.run / 'autonomous/events.jsonl'
    deadline = time.monotonic() + 32
    while time.monotonic() < deadline:
        if events.is_file() and '"state": "RUNNING"' in events.read_text():
            break
        time.sleep(.10)
    else:
        raise TimeoutError('no active FollowPath to probe')
    time.sleep(1.30)
    pid = read_pid(args.run, args.kind)
    with out.open('x', buffering=1) as stream:
        def save(kind):
            stream.write(json.dumps(dict(event=kind, steady_s=time.monotonic(), pid=pid)) + '\n')
        os.kill(pid, signal.SIGSTOP)
        try:
            save('interrupted')
            time.sleep(1.25)
        finally:
            os.kill(pid, signal.SIGCONT)
            save('restored')


if __name__ == '__main__':
    main()
