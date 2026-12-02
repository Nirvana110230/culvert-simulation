"""Publish a single complete, immutable stop reason to the survey controller."""
import json
import os
from pathlib import Path
import sys
import tempfile


class StopRequested(RuntimeError):
    def __init__(self, record):
        super().__init__(f"online guard requested stop: {record['reason']}")
        self.record = record


def publish_request(path, record):
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, encoding='utf-8', delete=False) as stream:
        temporary = Path(stream.name)
        try:
            json.dump(record, stream, indent=2, allow_nan=False)
            stream.write('\n')
            stream.close()
            # Link a complete file with create-only semantics, including concurrent requests.
            os.link(temporary, path)
        except FileExistsError:
            return False
        finally:
            temporary.unlink()
    return True


def check_request(path):
    if path is None:
        return
    try:
        record = json.loads(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        return
    raise StopRequested(record)


if __name__ == '__main__':
    publish_request(Path(sys.argv[1]), {'reason': 'guard_process_error', 'exit_code': int(sys.argv[2])})
