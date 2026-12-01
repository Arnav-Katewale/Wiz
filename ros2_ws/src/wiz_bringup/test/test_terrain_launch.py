"""terrain.launch.py: arguments, and which nodes it starts."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

LAUNCH_FILE = Path(__file__).resolve().parents[1] / 'launch' / 'terrain.launch.py'


def _description():
    spec = importlib.util.spec_from_file_location('terrain_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def _arguments(description):
    return {
        e.name: ''.join(str(p.perform(LaunchContext())) for p in e.default_value)
        for e in description.entities if isinstance(e, DeclareLaunchArgument)
    }


def _started_executables(description, **arguments):
    context = LaunchContext()
    for name, value in {**_arguments(description), **arguments}.items():
        context.launch_configurations[name] = value
    return sorted(
        e.node_executable for e in description.entities
        if isinstance(e, Node) and (e.condition is None or e.condition.evaluate(context))
    )


def test_terrain_launch_declares_map_arguments():
    args = _arguments(_description())
    assert args['simulated_telemetry'] == 'true'
    assert args['map_save_path'] == ''
    assert args['map_load_path'] == ''


def test_terrain_launch_starts_simulated_telemetry_by_default():
    assert _started_executables(_description()) == [
        'camera_node', 'status_publisher', 'terrain_node',
    ]


def test_terrain_launch_can_leave_out_simulated_telemetry():
    assert _started_executables(_description(), simulated_telemetry='false') == [
        'camera_node', 'terrain_node',
    ]
