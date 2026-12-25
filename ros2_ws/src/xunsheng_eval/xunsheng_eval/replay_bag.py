"""Keep compact, trial-local MCAP evidence for failures and representative successes."""

import json
from pathlib import Path
import tempfile


class ReplayBag:
    """Stage only newly recorded messages and never reopen an existing recording."""

    def __init__(self, run_dir, scenario):
        import rosbag2_py

        self.run = Path(run_dir)
        self.scenario = scenario
        self.stage = tempfile.TemporaryDirectory(dir=self.run, prefix='recording-')
        self.path = Path(self.stage.name) / 'replay'
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(
            rosbag2_py.StorageOptions(uri=str(self.path), storage_id='mcap'),
            rosbag2_py.ConverterOptions('', ''),
        )
        self.topics = set()

    def write(self, topic, message, stamp):
        """Record a received ROS message using simulation time."""
        from rclpy.serialization import serialize_message
        from rosbag2_py import TopicMetadata

        if topic not in self.topics:
            kind = type(message)
            ros_type = f"{kind.__module__.split('.')[0]}/msg/{kind.__name__}"
            self.writer.create_topic(TopicMetadata(
                id=len(self.topics), name=topic, type=ros_type, serialization_format='cdr',
            ))
            self.topics.add(topic)
        self.writer.write(topic, serialize_message(message), stamp)

    def _already_represented(self):
        """Use the first confirmed success for each source scenario in a serial batch."""
        def successful(folder):
            try:
                row = json.loads((folder / 'summary.json').read_text())
            except (OSError, ValueError):
                return False
            return (
                row.get('scenario') == self.scenario and row.get('near_confirm_success') is True
                and all(row.get(k) for k in ('data_complete', 'replay_matches', 'stopped_cleanly'))
            )

        if not successful(self.run):
            return False
        for previous in self.run.parents[1].glob('*/attempt-*/replay/metadata.yaml'):
            if successful(previous.parent.parent):
                return True
        return False

    def close(self):
        """Preserve failures, incomplete recordings and the first success per site."""
        self.writer.close()
        if not self._already_represented():
            self.path.rename(self.run / 'replay')
        self.stage.cleanup()
