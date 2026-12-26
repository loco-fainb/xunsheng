"""Verify the required Gazebo and drive guard exit policy."""

from pathlib import Path
import runpy
from types import SimpleNamespace


def test_required_exit_only_initiates_shutdown_while_running():
    """Keep the fail-safe exit without re-entering ROS adapter shutdown."""
    path = Path(__file__).resolve().parents[1] / 'launch' / 'simulation.launch.py'
    handler = runpy.run_path(str(path))['_required_process_exited']
    for name in ('gazebo', 'drive_guard'):
        event = SimpleNamespace(process_name=name)
        assert len(handler(event, SimpleNamespace(is_shutdown=False))) == 1
        assert handler(event, SimpleNamespace(is_shutdown=True)) == []


def test_headless_flag_only_adds_the_gazebo_server_option():
    """The visible mode must start the GUI client as well as the server."""
    path = Path(__file__).resolve().parents[1] / 'launch' / 'simulation.launch.py'
    command = runpy.run_path(str(path))['_gazebo_command']
    world = Path('/tmp/apartment.world')
    assert '-s' in command(world, True)
    assert '-s' not in command(world, False)
