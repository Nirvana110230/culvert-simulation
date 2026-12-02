"""Audit a ROS Humble sqlite3 bag against the S1 measurement clock."""
import argparse
import json
from pathlib import Path
import sqlite3
import struct


def main():
    p = argparse.ArgumentParser()
    p.add_argument('bag', type=Path)
    p.add_argument('report', type=Path)
    args = p.parse_args()
    dbs = sorted(args.bag.glob('*.db3'))
    if len(dbs) != 1:
        raise ValueError('expected one SQLite bag shard')
    result = {'size_bytes': dbs[0].stat().st_size}
    with sqlite3.connect(dbs[0].as_uri()+'?mode=ro', uri=True) as db:
        result['sqlite_integrity'] = db.execute('PRAGMA integrity_check').fetchone()[0]
        result['receive_wall_ns'] = db.execute('SELECT min(timestamp),max(timestamp) FROM messages').fetchone()
        counts = {}
        for topic, topic_id, kind in db.execute('SELECT name,id,type FROM topics'):
            times = []
            for payload, in db.execute('SELECT substr(data,1,12) FROM messages WHERE topic_id=? ORDER BY timestamp,id', (topic_id,)):
                if kind == 'tf2_msgs/msg/TFMessage':
                    times.append(None)
                elif len(payload) == 12:
                    s, ns = struct.unpack_from(('<' if payload[1]&1 else '>')+'iI', payload, 4)
                    times.append(s*10**9+ns)
            row = {'type': kind, 'count': len(times)}
            if len(times)>1 and times[0] is not None:
                gaps = [b-a for a,b in zip(times, times[1:])]
                row.update(first_ns=times[0], last_ns=times[-1],
                           max_gap_ms=max(gaps)/1e6, nonpositive_gaps=sum(x<=0 for x in gaps),
                           rate_hz=(len(times)-1)*1e9/(times[-1]-times[0]))
            counts[topic] = row
        result['topics'] = counts
    args.report.write_text(json.dumps(result, indent=2)+'\n')
    if result['sqlite_integrity'] != 'ok' or len(counts) != 6 or any('/eval/' in x for x in counts):
        raise SystemExit('expected a valid six-topic sensor-only bag')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
