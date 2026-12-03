"""terrain.launch.py: arguments, and which nodes it starts."""

import importlib.util
from pathlib import Path

import yaml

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
    assert args['rviz'] == 'false'


def test_terrain_launch_starts_simulated_telemetry_by_default():
    assert _started_executables(_description()) == [
        'camera_node', 'status_publisher', 'telemetry_tf', 'terrain_node',
    ]


def test_terrain_launch_can_leave_out_simulated_telemetry():
    assert _started_executables(_description(), simulated_telemetry='false') == [
        'camera_node', 'telemetry_tf', 'terrain_node',
    ]


def test_terrain_launch_starts_rviz_only_when_asked():
    assert 'rviz2' not in _started_executables(_description())
    assert 'rviz2' in _started_executables(_description(), rviz='true')


def test_rviz_view_shows_the_terrain_map_topics():
    config = yaml.safe_load((LAUNCH_FILE.parents[1] / 'rviz' / 'terrain.rviz').read_text())
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    topics = {d['Topic']['Value'] for d in manager['Displays'] if 'Topic' in d}
    assert topics == {
        '/wiz/terrain/map', '/wiz/terrain/map_confidence', '/wiz/terrain/grid',
        '/wiz/terrain/overlay',
    }
    assert any(d['Class'] == 'rviz_default_plugins/TF' for d in manager['Displays'])
