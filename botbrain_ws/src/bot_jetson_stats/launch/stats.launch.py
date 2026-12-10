#!/usr/bin/env python3
# file: jetson_suite.launch.py

import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.events import matches_action
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch.substitutions import LaunchConfiguration
from lifecycle_msgs.msg import Transition


def _load_robot_config():
    launch_dir = os.path.dirname(os.path.abspath(__file__))
    workspace_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(launch_dir)))))
    config_file = os.path.join(workspace_dir, 'robot_config.yaml')
    with open(config_file, 'r') as f:
        return yaml.safe_load(f)['robot_configuration']


def generate_launch_description():
    # --- Launch args ---
    jtop_exec_arg = DeclareLaunchArgument(
        'jtop_exec',
        default_value='ros2_jtop_node.py',
        description='Executable for the JTOP lifecycle node'
    )
    wifi_services_exec_arg = DeclareLaunchArgument(
        'wifi_services_exec',
        default_value='wifi_services.py',
        description='Executable for the Wi-Fi services lifecycle node'
    )


    jtop_exec = LaunchConfiguration('jtop_exec')
    wifi_services_exec = LaunchConfiguration('wifi_services_exec')

    # --- Config from robot_config.yaml ---
    config = _load_robot_config()
    wifi_interface = config.get('wifi_interface', '')
    robot_interface = config.get('robot_interface', '')
    wifi_ssid = config.get('wifi_ssid', '')
    wifi_password = config.get('wifi_password', '')

    # --- Lifecycle nodes ---
    jtop_node = LifecycleNode(
        package='bot_jetson_stats',
        executable=jtop_exec,
        name='jtop_publisher',
        namespace='',
        output='screen',
        emulate_tty=True,
    )

    wifi_services_node = LifecycleNode(
        package='bot_jetson_stats',
        executable=wifi_services_exec,
        name='wifi_services',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[
            # --- Required parameters ---
            {"wifi_interface": wifi_interface},
            {"default_timeout": 30.0},
            {"force_rescan": False},
            {"use_sudo": False},

            # --- Watchdog / Network Monitoring parameters ---
            {"watchdog_enabled": True},
            {"check_interval": 5.0},
            {"wifi_ssid": wifi_ssid},
            {"wifi_pass": wifi_password},

            # --- Ethernet parameters ---
            {"robot_interface": robot_interface},
            {"robot_conn_name": "go2"},
        ],
    )

    return LaunchDescription([
        jtop_exec_arg,
        wifi_services_exec_arg,
        jtop_node,
        wifi_services_node
    ])