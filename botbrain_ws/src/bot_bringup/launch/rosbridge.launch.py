import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource


def generate_launch_description():

    rosbridge_launch = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rosbridge_server'),
                'launch',
                'rosbridge_websocket_launch.xml'
            )
        ),
        launch_arguments={
            'cbor_compression': 'true',
            'namespace': '',
            # Run each action goal in its own thread: send_goal blocks until the action
            # finishes, and without this it blocks the client's incoming queue (cancel arrives too late)
            'send_action_goals_in_new_thread': 'true'
        }.items()
    )

    # If any node dies (rosbridge_websocket or rosapi), shut down the whole so the container's main process exits and Docker restarts it
    shutdown_on_node_exit = RegisterEventHandler(
        OnProcessExit(
            on_exit=[EmitEvent(event=Shutdown(reason='a rosbridge node died'))]
        )
    )

    return LaunchDescription([
        rosbridge_launch,
        shutdown_on_node_exit
    ])
