"""Brings up the waypoint publisher, the LQR outer-loop controller, and
the Kalman Filter validation node together, alongside RViz already
configured to show all of it: the LQR-flown path, and the KF's
true/noisy/estimated path comparison.

Unlike quadrotor_demo.launch.py (RRT* alone, which needs nothing but
ROS 2), THIS demo needs the full PX4 stack running BEFORE this launch
file, since lqr_controller_node and kalman_filter_node both work
against a real, moving vehicle_local_position feed:
  1. micro-XRCE-DDS-Agent (bridges PX4's internal state to ROS 2 topics)
  2. PX4 SITL itself
  3. QGroundControl (PX4 requires a confirmed GCS heartbeat to arm,
     even for a fully autonomous flight)
See the package README for the exact commands.

Run with: ros2 launch quadrotor_autonomy kf_lqr_flight_demo.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('quadrotor_autonomy')
    rviz_config = os.path.join(pkg_share, 'launch', 'kf_lqr_view.rviz')

    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
            output='screen',
        ),
        Node(
            package='quadrotor_autonomy',
            executable='waypoint_publisher_node',
            output='screen',
        ),
        Node(
            package='quadrotor_autonomy',
            executable='lqr_controller_node',
            output='screen',
        ),
        Node(
            package='quadrotor_autonomy',
            executable='kalman_filter_node',
            output='screen',
        ),
    ])
