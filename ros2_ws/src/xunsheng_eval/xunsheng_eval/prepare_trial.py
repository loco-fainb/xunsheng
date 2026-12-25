"""Reuse the verified build and development map within one serial batch invocation."""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time


def install_digest(root):
    """Include installed configuration, launch scripts and symlink targets."""
    digest = hashlib.sha256()
    for path in sorted(root.rglob('*')):
        if '__pycache__' in path.parts or path.suffix == '.pyc' or path.is_dir():
            continue
        digest.update(os.fsencode(path.relative_to(root)) + b'\0')
        digest.update(hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def prepare(run, workspace, session, map_path=None):
    """Build or generate on cache misses. Every trial keeps its own copy and timing."""
    started = time.monotonic()
    cache = run.parents[2] / 'preparation'
    install = workspace / 'install'
    stage = 'observability' if map_path else 'build'
    stamp = cache / (stage + '.json')
    artifact = cache / 'observability_map.json'
    target = run / 'observability_map.json'
    previous = {}
    if session and stamp.is_file():
        try:
            previous = json.loads(stamp.read_bytes())
        except (ValueError, OSError):
            pass
    hit = bool(session and isinstance(previous, dict) and previous.get('session') == session)
    if hit:
        try:
            if map_path:
                payload = artifact.read_bytes()
                hit = hashlib.sha256(payload).hexdigest() == previous['sha256']
            else:
                hit = (install / 'setup.bash').is_file() and (
                    install_digest(install) == previous['sha256']
                )
        except (KeyError, OSError):
            hit = False
    if hit:
        sha = previous['sha256']
        if map_path:
            target.write_bytes(payload)
        print(f'Reused {stage} sha256={sha}')
    else:
        if session:
            cache.mkdir(exist_ok=True)
            stamp.unlink(missing_ok=True)
        if map_path:
            subprocess.run([
                'ros2', 'run', 'xunsheng_observability', 'generate_map',
                '--map', str(map_path), '--output', str(target),
            ], check=True)
            payload = target.read_bytes()
            document = json.loads(payload)
            if document['partition'] != 'development_only' or not document['records']:
                raise ValueError('invalid development map')
            sha = hashlib.sha256(payload).hexdigest()
            if session:
                artifact.write_bytes(payload)
        else:
            if session:
                (cache / 'observability.json').unlink(missing_ok=True)
            subprocess.run([
                'colcon', 'build', '--packages-up-to', 'xunsheng_bringup', 'xunsheng_eval',
                'xunsheng_observability', '--symlink-install',
            ], cwd=workspace, check=True)
            sha = install_digest(install)
        if session:
            stamp.write_text(json.dumps({'session': session, 'sha256': sha}))
    elapsed = time.monotonic() - started
    print(f'Preparation {stage} cached={int(hit)} elapsed_s={elapsed:.4f} sha256={sha}')


if __name__ == '__main__':
    # The runner verifies the code, map and configuration digest before each launch.
    prepare(Path(os.environ['XUNSHENG_RUN_DIR']), Path.cwd() / 'ros2_ws',
            os.environ.get('XUNSHENG_PREP_SESSION'), *sys.argv[1:])
