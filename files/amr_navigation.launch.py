"""
============================================================
Launch File: AMR Navigation Stack — Project 3
DecodeLabs Robotics & Automation Internship
============================================================

Starts all three project components in order:

  1. ekf_localization_node  — Sensor fusion (Deliverable 1)
  2. astar_pathfinder       — Global path planning (Deliverable 2)
  3. obstacle_avoidance     — Dynamic avoidance (Deliverable 3)

Usage:
  ros2 launch amr_nav amr_navigation.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_share = get_package_share_directory('amr_nav')
    ekf_config = os.path.join(pkg_share, 'config', 'ekf_localization.yaml')

    return LaunchDescription([

        # ── Deliverable 1: EKF State Estimation ─────────────
        # Fuses /odom (wheel odometry) + /imu/data into /odometry/filtered
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
            remappings=[
                ('odometry/filtered', '/odometry/filtered'),
            ]
        ),

        # ── Deliverable 2: A* Global Pathfinder ─────────────
        # Listens to /map, /odometry/filtered, /goal_pose
        # Publishes  /global_path
        Node(
            package='amr_nav',
            executable='astar_pathfinder',
            name='astar_pathfinder',
            output='screen',
        ),

        # ── Deliverable 3: Dynamic Obstacle Avoidance ────────
        # Listens to /local_costmap/costmap, /global_path
        # Publishes  /cmd_vel
        Node(
            package='amr_nav',
            executable='obstacle_avoidance',
            name='obstacle_avoidance_node',
            output='screen',
        ),

    ])
