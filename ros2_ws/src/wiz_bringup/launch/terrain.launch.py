import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    source_type = LaunchConfiguration('source_type')
    source_path = LaunchConfiguration('source_path')
    frame_rate = LaunchConfiguration('frame_rate')
    grid_rows = LaunchConfiguration('grid_rows')
    grid_cols = LaunchConfiguration('grid_cols')
    assumed_altitude_m = LaunchConfiguration('assumed_altitude_m')
    camera_hfov_deg = LaunchConfiguration('camera_hfov_deg')
    simulated_telemetry = LaunchConfiguration('simulated_telemetry')
    map_save_path = LaunchConfiguration('map_save_path')
    map_load_path = LaunchConfiguration('map_load_path')
    rviz = LaunchConfiguration('rviz')
    rviz_config = os.path.join(
        get_package_share_directory('wiz_bringup'), 'rviz', 'terrain.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('source_type', default_value='synthetic'),
        DeclareLaunchArgument('source_path', default_value=''),
        DeclareLaunchArgument('frame_rate', default_value='15.0'),
        DeclareLaunchArgument('grid_rows', default_value='24'),
        DeclareLaunchArgument('grid_cols', default_value='32'),
        # Ground scale for the camera model; terrain_node rescales it by the
        # telemetry height (use_telemetry_altitude, on by default).
        DeclareLaunchArgument('assumed_altitude_m', default_value='3.0'),
        DeclareLaunchArgument('camera_hfov_deg', default_value='70.0'),
        # The map needs a pose on /wiz/telemetry. With no flight controller
        # attached, status_publisher supplies SIMULATED telemetry (a slow
        # 1 m circle), so the map fills; turn it off when real telemetry runs.
        DeclareLaunchArgument('simulated_telemetry', default_value='true'),
        # Map persistence; empty = off (see terrain_node).
        DeclareLaunchArgument('map_save_path', default_value=''),
        DeclareLaunchArgument('map_load_path', default_value=''),
        # rviz2 with the saved terrain view (map, confidence, overlay).
        DeclareLaunchArgument('rviz', default_value='false'),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            condition=IfCondition(rviz),
        ),

        # Telemetry pose -> TF map -> base_link, so rviz2 can place base_link data.
        Node(
            package='wiz_status',
            executable='telemetry_tf',
            name='telemetry_tf',
            output='screen',
        ),
        Node(
            package='wiz_status',
            executable='status_publisher',
            name='status_publisher',
            output='screen',
            condition=IfCondition(simulated_telemetry),
        ),

        Node(
            package='wiz_vision',
            executable='camera_node',
            name='camera_node',
            output='screen',
            parameters=[{
                'source_type': source_type,
                'source_path': source_path,
                'frame_rate': frame_rate,
            }],
        ),
        Node(
            package='wiz_terrain',
            executable='terrain_node',
            name='terrain_node',
            output='screen',
            parameters=[{
                'grid_rows': grid_rows,
                'grid_cols': grid_cols,
                'assumed_altitude_m': assumed_altitude_m,
                'camera_hfov_deg': camera_hfov_deg,
                # Typed as strings so an empty path stays '' (off).
                'map_save_path': ParameterValue(map_save_path, value_type=str),
                'map_load_path': ParameterValue(map_load_path, value_type=str),
            }],
        ),
    ])
