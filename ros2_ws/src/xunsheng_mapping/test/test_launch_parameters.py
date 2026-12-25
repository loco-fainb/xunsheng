"""Check the ROS parameter types produced by both online launch files."""

from pathlib import Path
import runpy
from types import SimpleNamespace
from unittest.mock import patch

from launch import LaunchContext
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest


@pytest.mark.parametrize('filename,executable', [
    ('active_acoustic_search.launch.py', 'active_seeker'),
    ('online_acoustic_mapping.launch.py', 'frontier_explorer'),
])
@pytest.mark.parametrize('value', ['900', '10.5'])
def test_launch_converts_time_limit_to_double(filename, executable, value):
    directory = Path(__file__).resolve().parents[1] / 'launch'
    with patch('ament_index_python.packages.get_package_share_path', return_value=directory), \
            patch('launch_ros.actions.Node', wraps=Node) as nodes:
        runpy.run_path(str(directory / filename))['generate_launch_description']()
    params, = [call.kwargs['parameters'] for call in nodes.call_args_list
               if call.kwargs['executable'] == executable]
    context = LaunchContext()
    context.launch_configurations.update(max_simulation_seconds=value, map_output='/tmp/test')
    evaluated, = evaluate_parameters(context, normalize_parameters(params))
    assert type(evaluated['max_simulation_seconds']) is float
    assert evaluated['max_simulation_seconds'] == float(value)


def test_seeker_exit_does_not_repeat_shutdown():
    directory = Path(__file__).resolve().parents[1] / 'launch'
    handler = runpy.run_path(str(directory / 'active_acoustic_search.launch.py'))['_search_exited']
    context = SimpleNamespace(is_shutdown=False)
    event = SimpleNamespace(returncode=0)
    assert len(handler(event, context)) == 1
    context.is_shutdown = True
    assert handler(event, context) == []
