#!/usr/bin/env python3
"""
ROS 2 Launch file for rgbdslam with TUM RGB-D dataset

Usage:
  ros2 launch rgbdslam rgbdslam_tum_demo.launch.py

  In another terminal:
  ros2 bag play <your_bag_file> --clock --loop
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time from bag file'
    )

    depth_topic_arg = DeclareLaunchArgument(
        'depth_topic',
        default_value='/camera/depth/image',
        description='Depth image topic (TUM dataset uses /camera/depth/image)'
    )

    rgb_topic_arg = DeclareLaunchArgument(
        'rgb_topic',
        default_value='/camera/rgb/image_color',
        description='RGB image topic'
    )

    camera_info_topic_arg = DeclareLaunchArgument(
        'camera_info_topic',
        default_value='/camera/rgb/camera_info',
        description='Camera info topic'
    )

    # rgbdslam node
    rgbdslam_node = Node(
        package='rgbdslam',
        executable='rgbdslam_node',
        name='rgbdslam',
        output='screen',
        parameters=[
            {'use_sim_time': LaunchConfiguration('use_sim_time')},

            # Input topics - CRITICAL: Use correct depth topic for TUM dataset
            {'rgbdslam/config/topic_image_mono': LaunchConfiguration('rgb_topic')},
            {'rgbdslam/config/topic_image_depth': LaunchConfiguration('depth_topic')},
            {'rgbdslam/config/camera_info_topic': LaunchConfiguration('camera_info_topic')},
            {'rgbdslam/config/topic_points': ''},  # Reconstruct from depth

            # Feature detection
            {'rgbdslam/config/feature_extractor_type': 'ORB'},
            {'rgbdslam/config/feature_detector_type': 'ORB'},
            {'rgbdslam/config/detector_grid_resolution': 3},
            {'rgbdslam/config/max_keypoints': 600},
            {'rgbdslam/config/max_matches': 300},

            # Frame matching
            {'rgbdslam/config/min_sampled_candidates': 4},
            {'rgbdslam/config/predecessor_candidates': 4},
            {'rgbdslam/config/neighbor_candidates': 4},
            {'rgbdslam/config/ransac_iterations': 100},

            # Point cloud
            {'rgbdslam/config/cloud_creation_skip_step': 2},
            {'rgbdslam/config/cloud_display_type': 'POINTS'},

            # Optimization
            {'rgbdslam/config/pose_relative_to': 'largest_loop'},
            {'rgbdslam/config/backend_solver': 'pcg'},
            {'rgbdslam/config/optimizer_skip_step': 1},

            # Start unpaused
            {'rgbdslam/config/start_paused': False},
        ]
    )

    return LaunchDescription([
        use_sim_time_arg,
        depth_topic_arg,
        rgb_topic_arg,
        camera_info_topic_arg,
        rgbdslam_node,
    ])