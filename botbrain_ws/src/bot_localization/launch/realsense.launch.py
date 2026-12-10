#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node   # <-- importe Node também
from ament_index_python.packages import get_package_share_directory
import os
import yaml

from launch.actions import RegisterEventHandler, EmitEvent
from launch_ros.event_handlers import OnStateTransition
from launch.event_handlers import OnProcessStart
from launch_ros.events.lifecycle import ChangeState
from launch.events import matches_action
from lifecycle_msgs.msg import Transition

def make_camera_params(serial: str | None, camera_name: str, tf_prefix: str, camera_side: str):
    params = {
        "serial_no": serial,
        "pointcloud.enable": False,
        "enable_infra": False,
        "enable_infra1": False,
        "enable_infra2": False,
        "enable_gyro": False,
        "enable_accel": False,
        "enable_motion": False,
        "initial_reset": True,
        "accelerate_gpu_with_glsl": True,
        "depth_module.depth_profile": "640x480x6",
        "rgb_camera.color_profile": "640x480x6",
        "rgb_camera.color_format": "MJPEG",
        "unite_imu_method": 2,
        "camera_name": f"{camera_name}{camera_side}_camera",
        'tf_prefix': tf_prefix,
        "align_depth.enable": True,
        "spatial_filter.enable": True,
        "temporal_filter.enable": True,
        "enable_sync": True,
    }
    return params

def generate_launch_description():

    launch_dir = os.path.dirname(os.path.abspath(__file__))
    workspace_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(launch_dir)))))
    config_file = os.path.join(workspace_dir, 'robot_config.yaml')

    with open(config_file, 'r') as f:
        _raw_robot = yaml.safe_load(f)['robot_configuration']

    # Camera serials come from robot_config.yaml (single source of truth).
    # A camera is only launched if its serial is present: two serials -> both
    # cameras, one serial -> that camera only, no serial -> no camera.
    # Camera TFs are published by robot_state_publisher from the URDF.
    _cam_serials = _raw_robot.get('camera_serial_number', {}) or {}
    # str(): realsense requires serial_no as a string; a YAML serial written
    # without quotes is parsed as int and rejected by the node.
    front_serial = str(_cam_serials.get('front', '') or '')
    back_serial  = str(_cam_serials.get('back', '') or '')

    nodes = []

    if front_serial:
        front_camera_node = LifecycleNode(
            name='front_camera',
            namespace='',
            package='realsense2_camera',
            executable='realsense2_camera_node',
            parameters=[
                make_camera_params(
                    serial=front_serial,
                    camera_name='',
                    tf_prefix='',
                    camera_side="front"
                )
            ],
            output='screen'
        )
        nodes.append(front_camera_node)

        scan_node_front = Node(
            package='depthimage_to_laserscan',
            executable='depthimage_to_laserscan_node',
            name='depthimage_to_laserscan_front',
            remappings=[
                ('depth', 'front_camera/depth/image_rect_raw'),
                ('depth_camera_info', 'front_camera/depth/camera_info'),
                (('scan', 'front_camera/scan'))
            ],
            parameters=[{
                'range_max': 3.5,
                'range_min': 0.3,
                'scan_height': 3,
                'output_frame': 'front_camera_link',
            }]
        )
        nodes.append(scan_node_front)

    if back_serial:
        back_camera_node = LifecycleNode(
            name='back_camera',
            namespace='',
            package='realsense2_camera',
            executable='realsense2_camera_node',
            parameters=[
                make_camera_params(
                    serial=back_serial,
                    camera_name='',
                    tf_prefix='',
                    camera_side="back"
                )
            ],
            output='screen'
        )
        nodes.append(back_camera_node)

        scan_node_back = Node(
            package='depthimage_to_laserscan',
            executable='depthimage_to_laserscan_node',
            name='depthimage_to_laserscan_back',
            remappings=[
                ('depth', 'back_camera/depth/image_rect_raw'),
                ('depth_camera_info', 'back_camera/depth/camera_info'),
                ('scan', 'back_camera/scan')
            ],
            parameters=[{
                'range_max': 3.5,
                'range_min': 0.3,
                'scan_height': 10,
                'output_frame': 'back_camera_link',
            }]
        )
        nodes.append(scan_node_back)

    compressed_realsense_node = LifecycleNode(
        package='bot_localization',
        executable='compressed_realsense_node',
        name='realsense_compressed_node',
        namespace='',
        parameters=[{'jpeg_quality': 20}],
        output='screen'
    )
    nodes.append(compressed_realsense_node)

    return LaunchDescription(nodes)
