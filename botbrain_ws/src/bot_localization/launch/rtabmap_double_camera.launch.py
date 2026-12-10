from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    database_path_arg = DeclareLaunchArgument(
        'database_path',
        description='Path to the RTAB-Map database file'
    )
    database_path = LaunchConfiguration('database_path') 
    

    front_rgbd_sync_node = Node(
        package='rtabmap_sync',
        executable='rgbd_sync',
        name='rgbd_sync_front',
        output="screen",
        parameters=[{
            "approx_sync": True,
            'approx_sync_max_interval': 1.0,
            'queue_size': 20
        }],
        remappings=[
            # Remap to the namespaced topics from a realsense2_camera_node named 'd455'
            ("rgb/image", "front_camera/color/image_raw"),
            ("depth/image", "front_camera/aligned_depth_to_color/image_raw"),
            ("rgb/camera_info", "front_camera/color/camera_info"),
            # Publish the synchronized image for rtabmap to consume
            ("rgbd_image", "rgbd_image0"),
            ("rgbd_image/compressed", "rgbd_image/compressed0")
        ]
    )

    # Synchronizes the back camera (d435i) topics
    back_rgbd_sync_node = Node(
        package='rtabmap_sync',
        executable='rgbd_sync',
        name='rgbd_sync_back',
        output="screen",
        parameters=[{
            "approx_sync": True,
            'approx_sync_max_interval': 1.0,
            'queue_size': 20
        }],
        remappings=[
            # Remap to the namespaced topics from a realsense2_camera_node named 'd435i'
            ("rgb/image", "back_camera/color/image_raw"),
            ("depth/image", "back_camera/aligned_depth_to_color/image_raw"),
            ("rgb/camera_info", "back_camera/color/camera_info"),
            # Publish the synchronized image for rtabmap to consume
            ("rgbd_image", "rgbd_image1"),
            ("rgbd_image/compressed", "rgbd_image/compressed1")
        ]
    )

    # The main RTAB-Map SLAM node in localization mode
    rtabmap_localization_node = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            "rgbd_cameras": 2,
            "subscribe_rgbd": True,
            #"fixed_frame_id": f'odom',
            "frame_id": f'base_link',
            "map_frame_id": f'map',
            "odom_frame_id": f'odom',
            "approx_sync": True,
            'approx_sync_max_interval': 0.1,
            'sync_queue_size': 10,
            'use_sim_time': False,
            'wait_for_transform': 0.5,
            'odom_tf_linear_variance': 0.01,
            'odom_tf_angular_variance': 0.005,
            'Rtabmap/DetectionRate': '1.0',
            'Reg/Force3DoF': 'true',
            'RGBD/NeighborLinkRefining': 'true',
            'Vis/MinInliers': '30',
            'Mem/STMSize': '30',
            'Grid/RayTracing': 'true',
            'Grid/3D': 'false',
            'Grid/RangeMax': '3.0',
            'Grid/CellSize': '0.05',
            'Grid/NormalsSegmentation': 'true',
            'Grid/MaxGroundHeight': '0.05',
            'Grid/MaxObstacleHeight': '0.8',
            'Grid/NoiseFilteringRadius': '0.1',
            'Grid/NoiseFilteringMinNeighbors': '5',
            'Optimizer/GravitySigma': '0.0',
            'database_path': database_path,
            "delete_db_on_start": False,
            'Mem/IncrementalMemory': 'False',
            'Mem/InitWMWithAllNodes': 'True',
            'Mem/DepthAsMask': 'False',
            'Vis/MaxFeatures': '500',
        }],
        remappings=[
            # Subscribe to the synchronized topics from the nodes above
            ("rgbd_image0", "rgbd_image0"),
            ("rgbd_image1", "rgbd_image1"),
            # Subscribe to the odom topic from the map_odom_node
            ("odom", "odom"),
            # rtabmap must NOT own /map: map_server serves the saved/edited map
            # there during localization, and rtab_manager relays this topic onto
            # /map while mapping. See rtab_manager.launch.py.
            ("map", "/rtabmap/map")
        ]
    )
    
    return LaunchDescription([
        database_path_arg,
        front_rgbd_sync_node,                                                                                                               
        back_rgbd_sync_node,      
        rtabmap_localization_node,
    ])