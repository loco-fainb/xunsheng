"""Read-only local monitor for the two release batches. Run python3 -m tools.monitor."""

import argparse
import csv
from functools import lru_cache
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
from pathlib import Path
import re
import shutil
from statistics import median
import subprocess
from threading import Lock
import time
from urllib.parse import urlsplit

from PIL import Image
import psutil
import yaml


ROOT = Path(__file__).resolve().parents[1]
WEB = Path(__file__).with_name('dashboard')
BATCHES = ('release-check-01', 'formal-01')
RECOVERY = Path('watch-formal-01.2oswYi/formal-01-resumed-124-155')
UNIT = 'xunsheng-stage7-1220'
SCORED = ('PASSED', 'FAILED')


def read(path):
    """Read an atomic summary or manifest."""
    return json.loads(path.read_bytes())


def batch_folders(base):
    """Pin status and traces to the same documented continuation at startup."""
    release, original = (base / name for name in BATCHES)
    recovery = base.parent / RECOVERY
    if not recovery.exists():
        return release, original
    try:
        provenance = read(recovery / 'continuation.json')
        for name in ('manifest', 'summary'):
            digest = hashlib.sha256((original / f'{name}.json').read_bytes()).hexdigest()
            if digest != provenance['original_' + name]:
                raise ValueError(f'original {name} changed')
        before = read(original / 'manifest.json')
        after = read(recovery / 'manifest.json')
        if (before['repository']['commit'] != after['repository']['commit']
                or before['repository']['commit'] != provenance['revision']
                or before['trials'] != after['trials']
                or before['matrix_sha256'] != after['matrix_sha256']
                or before['inputs_sha256'] != after['inputs_sha256']):
            raise ValueError('different experiment inputs')
        summary = read(recovery / 'summary.json')
        if not summary['execution_complete']:
            return release, original
        previous = read(original / 'summary.json')['trials']
        for task, old, new in zip(before['trials'], previous, summary['trials'], strict=True):
            if (new['status'] not in SCORED or any(new[k] != v for k, v in task.items())
                    or (old['status'] in SCORED and old != new)):
                raise ValueError('recovered task or original score changed')
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f'Ignoring incompatible continuation: {exc}', flush=True)
        return release, original
    return release, recovery


def replay_verified(folder, trials):
    """Require one matching, complete replay per scored attempt, in any order."""
    expected = {t['trial_id']: t for t in trials}
    if not expected or len(expected) != len(trials):
        return False
    try:
        with (folder / 'replay.csv').open(newline='', encoding='utf-8') as stream:
            for row in csv.DictReader(stream, strict=True):
                trial = expected.pop(row['trial_id'])
                if (row['batch'] != folder.name or trial['status'] not in SCORED
                        or row['attempt'] != f"attempt-{trial['attempt_count']:02d}"
                        or row['terminal_status'] != trial['terminal_status']
                        or row['near_confirm_success'] != str(trial['near_confirm_success'])
                        or row['eligibility_mismatches'] != '0'
                        or row['first_missing_window_id'] != ''
                        or any(row[k] != 'True' for k in (
                            'replay_matches', 'data_complete', 'synchronized_timeline',
                            'stopped_cleanly',
                        ))):
                    return False
    except (OSError, csv.Error, KeyError, TypeError, ValueError):
        return False
    return not expected


def service_status():
    """Allow inspecting archived results without a service."""
    try:
        result = subprocess.run(
            ['systemctl', '--user', 'is-active', UNIT], timeout=2,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
        )
        return result.stdout.strip() or 'unknown'
    except (OSError, subprocess.TimeoutExpired):
        return 'unknown'


def phase(folder):
    """Derive the active stage from files written by the runner."""
    for name, label in [('summary.json', '收尾清理'), ('events.jsonl', '仿真采样'),
                        ('search.log', '启动搜索'), ('navigation.log', '导航初始化'),
                        ('config.yaml', '生成观测地图'), ('build.log', '构建工作区')]:
        if (folder / name).exists():
            return label
    return '准备中'


def timeout_note(summary):
    """Use counts over eligible windows only. Rejection categories can overlap."""
    eligible = summary.get('eligible_windows')
    longest = summary.get('max_confirmation_streak', 0)
    if longest:
        return f'未达连续三窗，最长 {longest} 窗'
    if eligible == 0:
        return '没有合格停听窗'
    if eligible:
        rejected = summary.get('confirmation_gate_rejections', {})
        if rejected.get('not_detected') == eligible:
            return '所有停听窗均未检出声音'
        if rejected.get('low_evidence') == eligible:
            return '所有停听窗的声学证据均不足'
        if rejected.get('insufficient_viewpoints') == eligible:
            return '没有满足间距、时限和方向要求的配对窗'
        if rejected.get('low_robot_posterior') == eligible:
            return '所有停听窗的机器人附近后验均不足'
    return '时限内未完成连续确认'


def comparison_groups(rows):
    """Compare scored arms on common tasks, borrowing the matching core reference."""
    arms = {
        'core': ('observability', 'passive_bearing', 'fixed_route'),
        'moving': ('observability', 'passive_bearing'),
        'ablation': ('observability', 'ablation_no_position_conditioning',
                     'ablation_no_activity_model'),
    }
    tasks = {}
    for row in rows:
        group = row.get('group')
        if group not in arms:
            continue
        key = tuple(row.get(k) for k in (
            'geometry', 'activity_pattern', 'block', 'scenario', 'seed', 'moving_source',
            'start_x', 'start_y', 'start_yaw', 'deadline_s',
        ))
        task = tasks.setdefault((group, key), {})
        if row['strategy'] in task:
            raise ValueError('duplicate strategy for comparison')
        task[row['strategy']] = row
    comparisons = {}
    for group, strategies in arms.items():
        complete = []
        total = 0
        for (source, key), task in tasks.items():
            if group != source:
                continue
            total += 1
            if group == 'ablation':
                task = {**task, 'observability': tasks.get(('core', key), {}).get('observability')}
            if all(task.get(s) and task[s]['status'] in SCORED for s in strategies):
                complete.extend(task[s]['index'] for s in strategies)
        comparisons[group] = {
            'total': total, 'done': len(complete) // len(strategies),
            'indices': complete, 'strategies': strategies,
        }
    return comparisons


@lru_cache(maxsize=320)
def metrics(folder, modified):
    """Keep only display fields, keyed by the result revision."""
    attempts = read(folder / 'result.json')['attempts']
    if not attempts:
        return {}
    last = attempts[-1]
    summary = last.get('summary') or {}
    path = folder / f"attempt-{last['number']:02d}"
    health = []
    if last.get('status') in SCORED:
        for key, label in [('replay_matches', '重放'), ('data_complete', '完整性'),
                           ('synchronized_timeline', '同步'), ('stopped_cleanly', '停机')]:
            if not summary.get(key):
                health.append(label)
        if (summary.get('eligibility_mismatches')
                or summary.get('first_missing_window_id') is not None):
            health.append('观测窗')
        for key, label in [('false_stop', '误停'), ('collision_excursions', '接触'),
                           ('emergency_excursions', '急停')]:
            if summary.get(key):
                health.append(label)
    times = {}
    total = last.get('duration_wall_s')
    task = summary.get('duration_wall_s')
    if total and task is not None and total >= task:
        times.update(total=total, task=task, overhead=total-task)
    build = path / 'build.log'
    grid = path / 'observability_map.json'
    if build.exists() and grid.exists():
        match = re.search(r'packages? finished \[([\d.]+)s\]', build.read_text(errors='replace'))
        if match:
            times['build'] = float(match[1])
        delta = grid.stat().st_mtime - build.stat().st_mtime
        if delta > 0:
            times['grid'] = delta
    for key, filename in [('build', 'build.log'), ('grid', 'observability.log')]:
        log = path / filename
        if log.exists():
            elapsed = re.search(
                r'Preparation .* elapsed_s=([\d.]+)', log.read_text(errors='replace')
            )
            if elapsed:
                times[key] = float(elapsed[1])
                if key == 'grid':
                    times['grid_measured'] = True
    reason = ''
    if summary.get('terminal_status') == 'TIMEOUT':
        log = path / 'search.log'
        if log.exists() and 'insufficient time to reach and listen' in log.read_text(
                errors='replace') and not summary.get('action_counts', {}).get('NAVIGATE'):
            reason = '首站行程与停听超出预算，全程未导航'
        else:
            reason = timeout_note(summary)
    return {
        'health': health, 'times': times, 'note': reason,
        'contacts': (summary.get('collision_excursions')
                     if summary.get('scoring_version', 1) >= 2 else None),
        'windows': summary.get('observed_windows'), 'distance': summary.get('travel_distance_m'),
        'clearance': summary.get('minimum_clearance_m'),
    }


def batch_snapshot(folder, running):
    """Distinguish an open attempt from pending rows and from a paused batch."""
    summary = read(folder / 'summary.json')
    manifest = read(folder / 'manifest.json')
    rows = []
    for index, entry in enumerate(summary['trials']):
        name = entry['trial_id']
        if not re.fullmatch(r'[a-zA-Z0-9_-]+', name):
            raise ValueError('unexpected trial identifier')
        base = folder / 'trials' / name
        row = {k: entry.get(k) for k in (
            'group', 'block', 'start_x', 'start_y', 'start_yaw', 'deadline_s',
            'strategy', 'scenario', 'geometry', 'activity_pattern', 'seed', 'status',
            'terminal_status', 'reason', 'duration_sim_s', 'attempt_count', 'moving_source',
        )}
        row.update(index=index, attempt=entry['attempt_count'], health=[], times={})
        result = base / 'result.json'
        if result.is_file():
            try:
                row.update(metrics(base, result.stat().st_mtime_ns))
            except (OSError, ValueError, KeyError, TypeError):
                row['health'] = ['结果不可读']
        elif entry['status'] in SCORED:
            row['health'] = ['结果缺失']
        if entry['status'] not in SCORED and base.is_dir():
            attempts = sorted(base.glob('attempt-[0-9][0-9]'))
            if attempts and int(attempts[-1].name[-2:]) > entry['attempt_count']:
                last_change = max((p.stat().st_mtime for p in attempts[-1].glob('*.log')),
                                  default=attempts[-1].stat().st_mtime)
                events = attempts[-1] / 'events.jsonl'
                if events.exists():
                    last_change = max(last_change, events.stat().st_mtime)
                if running and time.time() - last_change > 300:
                    row['health'].append('超过 5 分钟未更新')
                row.update(status='RUNNING' if running else 'OPEN', phase=phase(attempts[-1]),
                           attempt=int(attempts[-1].name[-2:]))
        rows.append(row)
    scored = [r for r in rows if r['status'] in SCORED]
    successes = [r for r in scored if r['status'] == 'PASSED']
    clean = (sum(r['contacts'] == 0 for r in successes)
             if all(r.get('contacts') is not None for r in successes) else None)
    times = {}
    for key in ('total', 'task', 'overhead', 'build', 'grid'):
        values = [r['times'][key] for r in scored if key in r['times']]
        if values:
            times[key] = round(median(values), 1)
    return {
        'name': folder.name, 'rows': rows, 'total': len(rows), 'done': len(scored),
        'contact_free_successes': clean,
        'comparisons': comparison_groups(rows),
        'estimated_grid': any('grid' in r['times'] and not r['times'].get('grid_measured')
                              for r in scored),
        'timed': sum('total' in r['times'] for r in scored),
        'times': times, 'revision': manifest['repository']['commit'],
        'verified': (summary['execution_complete']
                     and len(rows) == summary.get('total') == len(manifest.get('trials', []))
                     and replay_verified(folder, summary['trials'])),
        'complete': summary['execution_complete'],
    }


class EventReader:
    """Follow an append-only log, consuming complete lines once per cached trial."""

    def __init__(self, path):
        self.path = path
        self.lock = Lock()
        self.reset()

    def reset(self):
        """Forget offsets when the log is truncated or replaced."""
        self.points = []
        self.frames = []
        self.start = None
        self.action = ''
        self.offset = 0
        self.identity = None

    def read(self, after=0):
        """Return only new frames when the browser already has the initial grid."""
        with self.lock, self.path.open('rb') as stream:
            stat = self.path.stat()
            identity = (stat.st_dev, stat.st_ino)
            if self.identity != identity or stat.st_size < self.offset:
                self.reset()
                self.identity = identity
                after = 0
            stream.seek(self.offset)
            for line in stream:
                if not line.endswith(b'\n'):
                    break
                self.consume(json.loads(line))
                self.offset += len(line)
            if after > len(self.frames):
                after = 0
            return {'after': after, 'points': [] if after else self.points,
                    'frames': self.frames[after:]}

    def consume(self, event):
        """Keep only map-frame estimates and robot observations."""
        kind = event['event']
        if kind == 'epoch':
            self.start = event['stamp_ns']
        elif kind == 'decision':
            self.action = event['action']
        elif kind == 'window':
            if self.start is None:
                self.start = event['stamp_ns']
            if not self.points:
                self.points = [[round(x, 3), round(y, 3)] for x, y in event['positions']]
            probabilities = event['probabilities']
            if len(self.points) != len(probabilities):
                raise ValueError('grid mismatch')
            self.frames.append({
                't': round((event['stamp_ns'] - self.start) / 1e9, 2),
                'pose': event['pose'], 'action': self.action, 'detected': event['detected'],
                'eligible': event.get('eligible'),
                **{k: (event.get('gate') or {}).get(k) for k in (
                    'streak', 'viewpoint_count', 'evidence', 'robot_posterior', 'posterior',
                )},
                'p': [round(p, 6) for p in probabilities],
            })


reader = lru_cache(maxsize=3)(EventReader)


def encoded(obj):
    return json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode()


def map_asset(root):
    """Use the map in the actual batch worktree, including its world origin."""
    folder = root / 'existing_map'
    meta = yaml.safe_load((folder / 'apartment_v9_furnished_map.yaml').read_text())
    with Image.open(folder / meta['image']) as raster:
        img = raster.convert('P', palette=Image.Palette.ADAPTIVE, colors=3)
        colors = img.getpalette()
        palette = []
        for value in colors[::3]:
            palette.extend((52, 76, 98) if value < 80 else
                           (226, 235, 242) if value < 230 else (255, 255, 255))
        img.putpalette(palette)
        buf = io.BytesIO()
        img.save(buf, format='PNG')
    return buf.getvalue(), {'origin': meta['origin'], 'resolution': meta['resolution']}


class Handler(BaseHTTPRequestHandler):
    """Serve a fixed asset list and two read-only data endpoints."""

    def log_message(self, *args):
        pass

    def do_GET(self):
        name = urlsplit(self.path).path
        try:
            content, mime = self.lookup(name)
        except (FileNotFoundError, IndexError):
            return self.send_error(404)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            return self.send_error(503, type(exc).__name__)
        self.send_response(200)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(content)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Security-Policy', "default-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        try:
            self.wfile.write(content)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def lookup(self, name):
        assets = {'/': ('index.html', 'text/html'), '/app.js': ('app.js', 'text/javascript'),
                  '/style.css': ('style.css', 'text/css')}
        if name in assets:
            path, mime = assets[name]
            return (WEB / path).read_bytes(), mime + '; charset=utf-8'
        if name == '/map.png':
            return self.server.map_png, 'image/png'
        if name == '/api/status':
            service = service_status()
            batches = [batch_snapshot(path, service == 'active') for path in self.server.folders]
            return encoded({
                'batches': batches, 'service': service, 'timestamp': time.time(),
                'cpu': psutil.cpu_percent(interval=0.12),
                'memory': psutil.virtual_memory().percent, 'map': self.server.info,
                'disk': round(shutil.disk_usage(self.server.base).free / 2**30, 2),
            }), 'application/json'
        match = re.fullmatch(r'/api/trace/([01])/([0-9]{1,3})(?:/([0-9]{1,6}))?', name)
        if match:
            folder = self.server.folders[int(match[1])]
            entry = read(folder / 'summary.json')['trials'][int(match[2])]
            trial = entry['trial_id']
            if re.fullmatch(r'[a-zA-Z0-9_-]+', trial):
                base = folder / 'trials' / trial
                if entry['status'] in SCORED:
                    attempts = [base / f"attempt-{entry['attempt_count']:02d}"]
                else:
                    attempts = sorted(base.glob('attempt-[0-9][0-9]'))
                if attempts:
                    path = attempts[-1] / 'events.jsonl'
                    if path.exists():
                        delta = reader(path).read(int(match[3] or 0))
                        return encoded(delta), 'application/json'
                return encoded({'after': 0, 'points': [], 'frames': []}), 'application/json'
        raise FileNotFoundError


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default=8765, type=int)
    args = parser.parse_args()
    base = ROOT / 'results/stage7/batches'
    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    server.base = base
    server.folders = batch_folders(base)
    frozen = (base / BATCHES[0]).resolve().parents[3]
    server.map_png, server.info = map_asset(frozen)
    print(f'http://127.0.0.1:{server.server_port}', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
