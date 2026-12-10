from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os
import yaml

def generate_launch_description():

    launch_dir = os.path.dirname(os.path.abspath(__file__))
    workspace_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(launch_dir)))))
    config_file = os.path.join(workspace_dir, 'robot_config.yaml')

    with open(config_file, 'r') as f:
        _raw_robot = yaml.safe_load(f)['robot_configuration']

    robot_model = _raw_robot['robot_model']
    robot_package_name = f"{robot_model}_pkg"
    default_map = _raw_robot.get('default_map') or 'dummy.db'

    # Define the database path centrally
    database_path = os.path.join(workspace_dir, 'src', robot_package_name, 'maps', default_map)

    # default_map may point to a deleted map: rtabmap would recreate it empty under the
    # same name, so fall back to dummy.db (rtab_manager does the same check). dummy.db
    # itself is exempt: it is git-ignored and rtabmap creates it on the first boot.
    if default_map != 'dummy.db' and not os.path.isfile(database_path):
        print(f"[rtabmap.launch] default_map '{default_map}' not found at {database_path}, falling back to dummy.db")
        default_map = 'dummy.db'
        database_path = os.path.join(workspace_dir, 'src', robot_package_name, 'maps', default_map)


    # Count cameras by serial presence (same source as realsense.launch.py).
    _cam_serials = _raw_robot.get('camera_serial_number', {}) or {}
    num_cameras = sum(1 for side in ('front', 'back') if str(_cam_serials.get(side, '') or ''))

    nodes = []

    if robot_model == "g1":
        lidar = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_dir, "rtabmap_lidar.launch.py")
            ),
            launch_arguments={'database_path': database_path}.items(),
        )
        nodes.append(lidar)
    else:
        if num_cameras == 0:
            pass

        elif num_cameras == 1:
            single_camera = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "rtabmap_single_camera.launch.py")
                ),
                launch_arguments={'database_path': database_path}.items(),
            )
            nodes.append(single_camera)

        else:
            double_camera = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "rtabmap_double_camera.launch.py")
                ),
                launch_arguments={'database_path': database_path}.items(),
            )
            nodes.append(double_camera)

    return LaunchDescription(nodes)
