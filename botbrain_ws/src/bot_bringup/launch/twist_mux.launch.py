import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    use_sim_time_arg = DeclareLaunchArgument(
            'use_sim_time',
            default_value='False',
            description='Use simulation time')

    # Configure and launch twist mux
    config_file = os.path.join(get_package_share_directory('bot_bringup'), 'config', 'twist_mux.yaml')

    twist_mux_launch = Node(
            package='twist_mux',
            executable='twist_mux',
            output='screen',
            parameters=[
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
                config_file
            ]
    )

    return LaunchDescription([
        use_sim_time_arg,
        twist_mux_launch,
    ])
