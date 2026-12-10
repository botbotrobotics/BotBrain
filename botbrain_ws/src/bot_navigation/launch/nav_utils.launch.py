from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    nav2_utils_node = Node(
        package='bot_navigation',
        executable='nav2_utils.py',
        name='nav2_utils',
        output='screen',
    )

    return LaunchDescription([
        nav2_utils_node,
    ])
