#!/usr/bin/python3
# -*- coding: utf-8 -*-
import os
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import yaml

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    launch_dir = os.path.dirname(os.path.abspath(__file__))
    workspace_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(launch_dir)))))
    config_file = os.path.join(workspace_dir, 'robot_config.yaml')
    with open(config_file, 'r') as f:
        config = yaml.safe_load(f)['robot_configuration']
    tita_namespace = config.get('tita_namespace', '')

    description_file_path = os.path.join(get_package_share_directory("tita_pkg"), "xacro", "robot.xacro")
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


    # --- Lifecycle node ---
    robot_node = LifecycleNode(
        package='tita_pkg',
        executable='robot_node.py',
        name='robot_node',
        namespace="",
        parameters=[{'tita_namespace': tita_namespace}],
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher,
        robot_node,
    ])