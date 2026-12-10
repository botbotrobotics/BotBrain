#!/usr/bin/python3
# -*- coding: utf-8 -*-
import os
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import yaml
from launch.actions import IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    description_file_path = os.path.join(get_package_share_directory("go2w_pkg"), "urdf", "robot.urdf")
    with open(description_file_path, 'r') as f:
        robot_description = f.read()
    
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

    # --- Lifecycle nodes ---
    robot_node = LifecycleNode(
        package='go2w_pkg',
        executable='robot_node',
        name='robot_node',
        namespace='',
        output='screen',
        additional_env={
            "LD_LIBRARY_PATH": "/usr/local/lib:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/lib:"
                              + os.environ.get("LD_LIBRARY_PATH", ""),
            "LD_PRELOAD": "/usr/local/lib/libddsc.so.0:/usr/local/lib/libddscxx.so.0",
        },
    )

    pointcloud_to_scan = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("go2w_pkg"), "launch"),
                "/pc2ls.launch.py",
            ]
        ),
    )

    return LaunchDescription(
        [
            robot_state_publisher,
            robot_node,
            pointcloud_to_scan,
        ]
    )