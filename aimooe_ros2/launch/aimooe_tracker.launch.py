import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    tools_to_track_arg = DeclareLaunchArgument(
        'tools_to_track',
        default_value="['']",
        description="List of specific tools to track (e.g. \"['robot_base', 'target_platform']\")"
    )

    config_dir = os.path.join(
        get_package_share_directory('aimooe_ros2'),
        'config',
        'tracker_params.yaml'
    )

    tracker_node = Node(
        package='aimooe_ros2',
        executable='aimooe_tracker_node',
        name='aimooe_tracker_node',
        parameters=[
            config_dir,
            {'tools_to_track': LaunchConfiguration('tools_to_track')}
        ],
        output='screen',
        respawn=True,
        respawn_delay=2.0
    )

    return LaunchDescription([
        tools_to_track_arg,
        tracker_node
    ])