"""Exercise cache isolation, corruption detection and output independence."""

import json
from pathlib import Path

from xunsheng_eval import prepare_trial


def test_preparation_checks_build_and_map_before_reuse(tmp_path, monkeypatch):
    """One fresh invocation builds once and resumes with a new cache identity."""
    workspace = tmp_path / 'ros2_ws'
    install = workspace / 'install'
    install.mkdir(parents=True)
    launches = []
    payload = json.dumps({'partition': 'development_only', 'records': [1]})

    def simulate(command, **kwargs):
        assert kwargs['check']
        launches.append(command[0])
        if command[0] == 'colcon':
            (install / 'setup.bash').write_text('original')
        else:
            Path(command[-1]).write_text(payload)

    monkeypatch.setattr(prepare_trial.subprocess, 'run', simulate)

    def run(number, session):
        dest = tmp_path / 'trials' / str(number) / 'attempt-01'
        dest.mkdir(parents=True)
        prepare_trial.prepare(dest, workspace, session)
        prepare_trial.prepare(dest, workspace, session, 'map.yaml')
        output = dest / 'observability_map.json'
        assert output.read_text() == payload
        return output

    first = run(1, 'original')
    first.write_text('corrupted trial copy')
    run(2, 'original')
    assert launches == ['colcon', 'ros2']
    (tmp_path / 'preparation/observability_map.json').write_text('corrupted cache')
    run(3, 'original')
    assert launches == ['colcon', 'ros2', 'ros2']
    (install / 'setup.bash').write_text('changed')
    run(4, 'original')
    run(5, 'resumed')
    run(6, None)
    assert launches[3:] == ['colcon', 'ros2'] * 3
