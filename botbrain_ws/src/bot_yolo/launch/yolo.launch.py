#!/usr/bin/env python3
import os, yaml
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
from ament_index_python.packages import get_package_share_directory

def _workspace_dir():
    # launch runs from install/bot_yolo/share/bot_yolo/launch/ — climb 5 levels to
    # reach the workspace root (same convention as bot_localization launches).
    launch_dir = os.path.dirname(os.path.abspath(__file__))
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(launch_dir)))))

def _models_dir(workspace_dir):
    # models live in the source tree so the runtime-generated .engine is writable
    return os.path.join(workspace_dir, 'src', 'bot_yolo', 'models', 'yolo')

def _model_names(config_file):
    # model file names come from the config; the launch turns them into full paths
    with open(config_file, 'r') as f:
        model = yaml.safe_load(f)['yolo_node']['ros__parameters']['model']
    return model['pt_name'], model['engine_name']

def generate_launch_description():
    workspace_dir = _workspace_dir()
    models_dir = _models_dir(workspace_dir)
    config_file = os.path.join(get_package_share_directory('bot_yolo'), 'config', 'yolo_params.yaml')

    pt_name, engine_name = _model_names(config_file)

    yolo = LifecycleNode(
        package='bot_yolo',
        executable='yolo_node.py',
        name='yolo_node',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[
            config_file,
            {
                'pt_path': os.path.join(models_dir, pt_name),
                'engine_path': os.path.join(models_dir, engine_name),
            },
        ],
    )

    return LaunchDescription([yolo])