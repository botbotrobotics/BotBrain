#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import LifecycleNode

# --- Required imports ---
from launch.actions import RegisterEventHandler, EmitEvent
from launch_ros.event_handlers import OnStateTransition
from launch.event_handlers import OnProcessStart
from launch_ros.events.lifecycle import ChangeState
from launch.events import matches_action
from lifecycle_msgs.msg import Transition

def generate_launch_description():
    
    map_odom_node = LifecycleNode(
        package='bot_localization',
        executable='map_odom.py',
        name='map_odom_node',
        namespace='',
        output='screen'
    )
    return LaunchDescription([
        map_odom_node,
    ]) 