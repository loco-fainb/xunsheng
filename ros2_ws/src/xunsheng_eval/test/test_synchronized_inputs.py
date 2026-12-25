"""Test timing faults without Gazebo, replacing only ROS transports."""

from types import SimpleNamespace
from unittest.mock import Mock


def test_timeout_identifies_missing_channels():
    from xunsheng_eval.experiment_trial import ExperimentTrial
    trial = SimpleNamespace(
        epoch_ns=100, start_ns=None, observations={100: object()}, beliefs={},
        _pose=lambda stamp: None, _finish=Mock(),
    )
    ExperimentTrial._flush_windows(trial, 999_999_999)
    trial._finish.assert_not_called()
    ExperimentTrial._flush_windows(trial, 1_000_000_100)
    assert trial._finish.call_args.kwargs['missing_stamp_ns'] == 100
    assert trial._finish.call_args.kwargs['missing_inputs'] == ['belief', 'map TF']
