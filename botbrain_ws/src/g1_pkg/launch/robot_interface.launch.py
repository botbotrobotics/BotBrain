#!/usr/bin/python3
# -*- coding: utf-8 -*-
import os
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
from launch.actions import IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    description_file_path = os.path.join(get_package_share_directory("g1_pkg"), "xacro", "robot.xacro")
    robot_description = xacro.process_file(description_file_path).toxml()
    params = {'robot_description': robot_description, 'use_sim_time': False}

    # Runs the robot state publisher node
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[params],
        remappings=[("/tf", "/tf"), ("/tf_static", "/tf_static")]
    )

    pkg_share = get_package_share_directory('g1_pkg')
    params_file = os.path.join(pkg_share, 'config', 'g1_params.yaml')

    robot_node = LifecycleNode(
        package = 'g1_pkg',
        executable = 'robot_node',
        parameters=[params_file],
        name='robot_node',
        namespace='',
        output='screen',
        additional_env={
            "LD_LIBRARY_PATH": "/usr/local/lib:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/lib:"
                              + os.environ.get("LD_LIBRARY_PATH", ""),
            "LD_PRELOAD": "/usr/local/lib/libddsc.so.0:/usr/local/lib/libddscxx.so.0",
        },
    )

    livox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'livox_MID360.launch.py')),
    )

    pointcloud_to_scan = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("g1_pkg"), "launch"),
                "/pc2ls.launch.py",
            ]
        ),
    )

    return LaunchDescription(
        [

            robot_state_publisher,
            robot_node,
            livox_launch,
            pointcloud_to_scan
        ]
    )