"""Read serialized trial evidence back through the ROS storage plugin."""

import json

import pytest

from xunsheng_eval.replay_bag import ReplayBag


def test_retain_first_success_all_failures_and_incomplete_runs(tmp_path):
    rosbag = pytest.importorskip('rosbag2_py')
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message

    success = {'data_complete': True, 'replay_matches': True, 'stopped_cleanly': True,
               'near_confirm_success': True, 'scenario': 'door'}
    for trial, summary, keep in (
        ('one', success, True), ('two', success, False),
        ('three', dict(success, near_confirm_success=False), True),
        ('four', dict(success, scenario='corner'), True), ('five', None, True),
    ):
        run = tmp_path / trial / 'attempt-01'
        run.mkdir(parents=True)
        bag = ReplayBag(run, (summary or success)['scenario'])
        message = Odometry()
        message.pose.pose.position.x = 3.25
        bag.write('/odom', message, 500000000)
        if summary:
            (run / 'summary.json').write_text(json.dumps(summary))
        bag.close()
        assert (run / 'replay/metadata.yaml').is_file() == keep
        if keep:
            reader = rosbag.SequentialReader()
            reader.open(rosbag.StorageOptions(uri=str(run / 'replay'), storage_id='mcap'),
                        rosbag.ConverterOptions('', ''))
            topic, data, stamp = reader.read_next()
            assert topic == '/odom' and stamp == 500000000
            assert deserialize_message(data, Odometry) == message
            assert not reader.has_next()


def test_reading_live_recorder_ignores_only_unfinished_last_line(tmp_path):
    """A concurrent final write must leave historical replay strict."""
    from xunsheng_eval.trial_evaluator import _read_events
    path = tmp_path / 'truth.jsonl'
    path.write_text('{"event":"robot"}\n{"event":')
    assert _read_events(path, live=True) == [{'event': 'robot'}]
    with pytest.raises(json.JSONDecodeError):
        _read_events(path)
    path.write_text('bad\n')
    with pytest.raises(json.JSONDecodeError):
        _read_events(path, live=True)


def test_recorder_stops_between_callbacks_even_with_a_paused_clock(tmp_path):
    """A stop request finishes the current callback and never starts another."""
    from unittest.mock import Mock
    from xunsheng_eval.trial_evaluator import _record_until_stop

    stop = tmp_path / 'recorder.stop'
    node, ros = object(), Mock()
    completed = []

    def callback(instance, timeout_sec):
        assert instance is node and timeout_sec == .1
        stop.touch(exist_ok=False)
        completed.append(True)

    ros.spin_once.side_effect = callback
    _record_until_stop(node, stop, ros)
    _record_until_stop(node, stop, ros)
    assert completed == [True]
    ros.spin_once.assert_called_once()


def test_recorder_propagates_real_conversion_failures(tmp_path):
    """Never treat a failed subscription as a clean recorder shutdown."""
    from unittest.mock import Mock
    from xunsheng_eval.trial_evaluator import _record_until_stop

    ros = Mock()
    ros.spin_once.side_effect = RuntimeError('conversion failed')
    with pytest.raises(RuntimeError, match='conversion failed'):
        _record_until_stop(object(), tmp_path / 'recorder.stop', ros)
    ros.ok.return_value = False
    _record_until_stop(object(), tmp_path / 'recorder.stop', ros)
    ros.spin_once.assert_called_once()
