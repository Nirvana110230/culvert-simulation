"""Prefetch package payloads with bounded concurrency and APT's signed SHA256."""
import concurrent.futures
import hashlib
import pathlib
import re
import shlex
import subprocess
import sys
import tempfile

ARCHIVES = pathlib.Path('/var/cache/apt/archives')


def sha256(path):
    with path.open('rb') as inp:
        digest = hashlib.sha256()
        for data in iter(lambda: inp.read(1024 * 1024), b''):
            digest.update(data)
    return digest.hexdigest()


def package(line):
    url, basename, size, checksum = shlex.split(line)
    if not re.fullmatch(r'[a-zA-Z0-9._+%:~-]+\.deb', basename):
        raise RuntimeError(f'unexpected APT filename {basename}')
    expected = checksum.removeprefix('SHA256:')
    if not re.fullmatch('[0-9a-f]{64}', expected):
        raise RuntimeError(f'missing APT SHA256 for {basename}')
    return url, ARCHIVES/basename, int(size), expected


def download(url, path, byte_span=None):
    cmd = ['curl', '-fsSL', '--noproxy', '*', '--retry', '2', '--connect-timeout', '12',
           '--max-time', '75', '-o', str(path)]
    if byte_span:
        start, stop = byte_span
        cmd.extend(['-r', f'{start}-{stop-1}', '-w', '%{http_code}'])
    code = subprocess.check_output([*cmd, url], text=True)
    if byte_span and (code != '206' or path.stat().st_size != stop-start):
        raise RuntimeError(f'repository did not honor byte range for {path.name}')


def main():
    args = ['apt-get', '-o', 'Acquire::ForceHash=sha256', '--print-uris',
            '--yes', 'install', *sys.argv[1:]]
    output = subprocess.check_output(args, text=True)
    wanted = []
    for line in output.splitlines():
        if line.startswith("'"):
            url, dest, size, expected = package(line)
            if not dest.is_file() or dest.stat().st_size != size or sha256(dest) != expected:
                wanted.append((url, dest, size, expected))
    with tempfile.TemporaryDirectory(prefix='culvert-s1-prefetch-', dir=ARCHIVES) as directory:
        work = pathlib.Path(directory)
        jobs = {}
        with concurrent.futures.ThreadPoolExecutor(max_workers=20) as pool:
            for url, dest, size, expected in wanted:
                width = 384 * 1024
                spans = [(x, min(x+width, size)) for x in range(0, size, width)] if size > 2*width else [None]
                jobs[dest] = []
                for i, span in enumerate(spans):
                    part = work/f'{dest.name}.{i}'
                    jobs[dest].append((part, pool.submit(download, url, part, span)))
            for _, dest, size, expected in wanted:
                assembled = work/dest.name
                with assembled.open('wb') as out:
                    for part, task in jobs[dest]:
                        task.result()
                        out.write(part.read_bytes())
                if assembled.stat().st_size != size or sha256(assembled) != expected:
                    raise RuntimeError(f'APT signature-derived hash/size mismatch for {dest.name}')
                assembled.replace(dest)
                print(dest.name, flush=True)


if __name__ == '__main__':
    main()
