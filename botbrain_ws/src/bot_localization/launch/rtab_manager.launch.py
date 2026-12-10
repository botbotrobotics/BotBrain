#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import os
import yaml

# --- Required imports ---
from launch.actions import RegisterEventHandler, EmitEvent
from launch_ros.event_handlers import OnStateTransition
from launch.event_handlers import OnProcessStart
from launch_ros.events.lifecycle import ChangeState
from launch.events import matches_action
from lifecycle_msgs.msg import Transition


def autostart_handlers(node):
    """Configure -> activate a lifecycle node automatically once its process starts."""
    return [
        RegisterEventHandler(
            OnProcessStart(
                target_action=node,
                on_start=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_CONFIGURE
                ))]
            )
        ),
        RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=node,
                goal_state='inactive',
                entities=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_ACTIVATE
                ))]
            )
        ),
    ]


def generate_launch_description():

    launch_dir = os.path.dirname(os.path.abspath(__file__))
    workspace_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(launch_dir)))))
    config_file = os.path.join(workspace_dir, 'robot_config.yaml')
    with open(config_file, 'r') as f:
        config = yaml.safe_load(f)['robot_configuration']
    robot_model = config['robot_model']
    serial_number = config['serial_number']

    # Default map yaml (fallback). rtab_manager overrides yaml_filename per loaded DB
    # before configuring map_server, so this just gives a sane default for the default map.
    # Maps are kept flat (maps/<stem>.db next to maps/<stem>.yaml).
    # 'or' rather than a .get() default: robot_config.yaml carries default_map as an
    # empty string until a map is chosen, and an empty stem would point map_server at
    # maps/.yaml — which is where map_saver would then write '.pgm'/'.yaml'.
    # Same idiom as rtabmap.launch.py, which resolves the .db path from this key.
    default_map = config.get('default_map') or 'dummy.db'
    map_stem = os.path.splitext(default_map)[0]
    map_yaml_file = os.path.join(
        workspace_dir, 'src', f'{robot_model}_pkg', 'maps', f'{map_stem}.yaml')

    # Create the node
    rtab_manager_node = LifecycleNode(
        package='bot_localization',
        executable='rtab_manager.py',
        namespace='',
        name='rtab_manager',
        output='screen',
        parameters=[{
            'robot_model': robot_model,
            'serial_number': serial_number,
        }]
    )

    # nav2 map_saver: exposes the 'save_map' service (nav2_msgs/srv/SaveMap) so an
    # OccupancyGrid can be dumped as .pgm + .yaml on demand — either rtabmap's grid
    # (generate_local_map) or the grid the map editor publishes on /edited_map.
    # map_subscribe_transient_local=True is required: every grid it reads is latched.
    # save_map_timeout is 10.0 because the editor's grid reaches
    # /edited_map through rosbridge, serialized as JSON.
    map_saver_node = LifecycleNode(
        package='nav2_map_server',
        executable='map_saver_server',
        name='map_saver',
        namespace='',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'save_map_timeout': 10.0,
            'free_thresh_default': 0.1,
            'occupied_thresh_default': 0.65,
            'map_subscribe_transient_local': True,
        }]
    )

    # nav2 map_server: publishes the static /map (OccupancyGrid) from a saved .pgm/.yaml.
    # NOT autostarted here and NOT listed in bot_state_machine config: rtab_manager owns its
    # lifecycle — it configures/activates this in localization mode and deactivates it while
    # mapping (so rtabmap, relayed onto /map, is the sole /map publisher during mapping).
    map_server_node = LifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        namespace='',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'yaml_filename': map_yaml_file,
            'topic_name': 'map',
            'frame_id': 'map',
        }]
    )

    return LaunchDescription([
        rtab_manager_node,
        map_saver_node,
        map_server_node,
        *autostart_handlers(map_saver_node),
    ])
