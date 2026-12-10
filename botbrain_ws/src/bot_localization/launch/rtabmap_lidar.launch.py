from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

  fixed_frame_id = f'odom'
  frame_id = f'base_link'

  odom_topic = f'/odom'
  lidar_topic = f'/pointcloud'
  lidar_topic_deskewed = lidar_topic + '/deskewed'

  use_sim_time = False
  rgbd_image_used = False
  deskewing = True
  deskewing_slerp = True

  voxel_size_value = 0.1

  database_path_arg = DeclareLaunchArgument(
      'database_path',
      description='Path to the RTAB-Map database file'
  )
  database_path = LaunchConfiguration('database_path')

  if not fixed_frame_id or not deskewing:
    lidar_topic_deskewed = lidar_topic     

  max_correspondence_distance = voxel_size_value * 10.0  

  shared_parameters = {
    'use_sim_time': use_sim_time,
    'frame_id': frame_id,
    'qos': 1,
    'approx_sync': True,
    'wait_for_transform': 0.5,

    'Icp/PointToPlane': 'true',
    'Icp/Iterations': '10',
    'Icp/VoxelSize': str(voxel_size_value),         
    'Icp/Epsilon': '0.001',                         
    'Icp/PointToPlaneK': '20',
    'Icp/PointToPlaneRadius': '0',
    'Icp/MaxTranslation': '3',
    'Icp/MaxCorrespondenceDistance': str(max_correspondence_distance),  
    'Icp/Strategy': '1',
    'Icp/OutlierRatio': '0.7',                    
  }

  rtabmap_parameters = {
    'subscribe_depth': False,
    'subscribe_rgb': False,
    'subscribe_odom_info': False,
    'subscribe_scan_cloud': True,
    'map_frame_id': 'map',
    'database_path': database_path,

    'Rtabmap/DetectionRate': '1.0',
    'Reg/Force3DoF': 'true',
    'RGBD/NeighborLinkRefining': 'true',
    'Optimizer/GravitySigma': '0.0',
    'RGBD/ProximityOdomGuess': 'true',
    'RGBD/ProximityMaxGraphDepth': '0',
    'RGBD/ProximityPathMaxNeighbors': '1',
    'RGBD/AngularUpdate': '0.05',
    'RGBD/LinearUpdate': '0.05',
    'RGBD/CreateOccupancyGrid': 'true',
    'Mem/NotLinkedNodesKept': 'false',
    'Mem/STMSize': '30',
    'Reg/Strategy': '1',
    'Icp/CorrespondenceRatio': '0.2',
    'Mem/IncrementalMemory': 'False',
    'Mem/InitWMWithAllNodes': 'True',

    # === Grid — a grade vem do lidar, nao da profundidade da camera ===
    'Grid/FromDepth': 'false',
    'Grid/Sensor': '0',
    'Grid/RayTracing': 'true',
    'Grid/3D': 'false',
    'Grid/CellSize': '0.05',
    'Grid/RangeMin': '0.5',
    'Grid/RangeMax': '6.0',
    'Grid/MinGroundHeight': '-0.95', #'-1.0'
    'Grid/MaxGroundHeight': '-0.65', #'-0.55'
    'Grid/MaxObstacleHeight': '0.4', #'1.0'
    'Grid/NormalsSegmentation': 'true',
    'Grid/MaxGroundAngle': '45',
    'Grid/NoiseFilteringRadius': '0.1',
    'Grid/NoiseFilteringMinNeighbors': '5',
    'Grid/MinClusterSize': '15',
    'Grid/FootprintLength': '0.38',
    'Grid/FootprintWidth': '0.60'
  }
  
  nodes = [
    Node(
      package='rtabmap_slam', executable='rtabmap', output='screen',
      parameters=[shared_parameters, rtabmap_parameters, {'subscribe_rgbd': rgbd_image_used}],
      remappings=[
        ('odom', odom_topic),
        ('scan_cloud', lidar_topic_deskewed),
        ('imu', "/imu/data"),
        # rtabmap must NOT own /map: map_server serves the saved/edited map there
        # during localization, and rtab_manager relays this topic onto /map while
        # mapping. Two latched publishers on /map would make edits look ignored.
        ('map', '/rtabmap/map')
      ]
    )
  ]
  
  if fixed_frame_id and deskewing:
    nodes.append(
      Node(
        package='rtabmap_util', executable='lidar_deskewing', output='screen',
        parameters=[{
          'use_sim_time': use_sim_time,
          'fixed_frame_id': fixed_frame_id,
          'wait_for_transform': 0.5,
          'slerp': deskewing_slerp}],
        remappings=[
            ('input_cloud', lidar_topic),
            ('output_cloud', lidar_topic_deskewed)
        ])
    )

  # --- Optional: front RealSense on the G1 -----------------------------------
  # The G1 maps and localizes from the MID360 lidar alone, so no camera is
  # required and none is launched. A front D435i can still be plugged in for
  # viewing: set its serial under `camera_serial_number.front` in
  # robot_config.yaml and restart the stack — bot_localization's
  # realsense.launch.py brings the driver up and the dashboard picks the stream
  # up on its own. Note the G1's xacro defines no camera link, so the stream
  # arrives with no TF to the robot; the commented-out d435_joint in
  # g1_pkg/xacro/robot.xacro holds the torso->camera transform to build it from.
  #
  # Uncommenting the node below additionally syncs that camera's RGB-D into
  # `rgbd_image0`. Note this alone does NOT feed SLAM: rtabmap is started with
  # subscribe_rgbd=rgbd_image_used, which is False above, and the occupancy grid
  # is built from the lidar (Grid/FromDepth: false). To actually fuse the camera
  # you would also have to flip `rgbd_image_used` to True and re-tune the Grid/*
  # parameters — the lidar-only tuning here assumes no depth input.
  #
  # nodes.append(
  #   Node(
  #     package='rtabmap_sync',
  #     executable='rgbd_sync',
  #     name='rgbd_sync_front',
  #     output="screen",
  #     parameters=[{
  #       "approx_sync": True,
  #       'approx_sync_max_interval': 1.0,
  #       'queue_size': 20
  #     }],
  #     remappings=[
  #       ("rgb/image", "front_camera/color/image_raw"),
  #       ("depth/image", "front_camera/aligned_depth_to_color/image_raw"),
  #       ("rgb/camera_info", "front_camera/color/camera_info"),
  #       # Publish the synchronized image for rtabmap to consume
  #       ("rgbd_image", "rgbd_image0"),
  #       ("rgbd_image/compressed", "rgbd_image/compressed0")
  #     ]
  #   )
  # )

  return LaunchDescription([database_path_arg] + nodes)
