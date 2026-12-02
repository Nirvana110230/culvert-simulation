"""Materialize and verify only the build trees at the pinned P1 Git revision."""
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess

REPO = 'Nirvana110230/culvert-fast-livo2'
PIN = '076411d4aae7a640e225b3b59b3da32dc0255d14'
TREES = ('src/fast_livo/', 'src/vikit_common/', 'src/vikit_ros/', 'deps/sophus/', 'include/')


def github(url):
    return json.loads(subprocess.check_output(['gh', 'api', 'repos/'+REPO+'/'+url]))


def blob_sha(data):
    return hashlib.sha1(f'blob {len(data)}\0'.encode()+data).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('out', type=Path)
    p.add_argument('--objects', type=Path, action='append', default=[])
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    commit = github(f'git/commits/{PIN}')
    tree_sha = commit['tree']['sha']
    listing = github(f'git/trees/{tree_sha}?recursive=1')
    if listing.get('truncated') or listing['sha'] == PIN:
        raise ValueError('unexpected Git tree response')
    if commit['sha'] != PIN or commit['tree']['sha'] != listing['sha']:
        raise ValueError('Git commit and recursive tree mismatch')
    items = [item for item in listing['tree'] if item['type']=='blob' and item['path'].startswith(TREES)]

    def get_blob(item):
        sha, name = item['sha'], item['path']
        path = args.out/name
        if path.is_file() and blob_sha(path.read_bytes()) == sha:
            return
        data = None
        for repository in args.objects:
            check = subprocess.run(['git', '-C', str(repository), 'cat-file', 'blob', sha],
                                   stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            if check.returncode == 0:
                data = check.stdout
                break
        if data is None:
            data = base64.b64decode(github('git/blobs/'+sha)['content'])
        if len(data) != item['size'] or blob_sha(data) != sha:
            raise ValueError(f'blob integrity error: {name}')
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        if item['mode'] == '100755':
            path.chmod(0o755)

    with ThreadPoolExecutor(max_workers=10) as pool:
        list(pool.map(get_blob, items))
    manifest = dict(source=f'https://github.com/{REPO}', commit=PIN,
                    tree=listing['sha'], files={i['path']: i['sha'] for i in items})
    manifest['sha256'] = {i['path']: hashlib.sha256((args.out/i['path']).read_bytes()).hexdigest()
                          for i in items}
    (args.out/'.p1-origin.json').write_text(json.dumps(manifest, indent=2)+'\n')
    print(f'{PIN} {len(items)} blobs verified')


if __name__ == '__main__':
    main()
