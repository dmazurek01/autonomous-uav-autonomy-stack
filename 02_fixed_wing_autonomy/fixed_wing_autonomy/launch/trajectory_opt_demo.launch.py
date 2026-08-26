"""Brings up RViz2 and the time-optimal trajectory optimizer node
together - the flagship result of this track. Needs only ROS 2 and
CasADi - no PX4 or Gazebo required, since this node doesn't connect to
a live vehicle.
Run with: ros2 launch fixed_wing_autonomy trajectory_opt_demo.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('fixed_wing_autonomy')
    rviz_config = os.path.join(pkg_share, 'launch', 'fixed_wing_view.rviz')

    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
            output='screen',
        ),
        Node(
            package='fixed_wing_autonomy',
            executable='trajectory_opt_node',
            output='screen',
        ),
    ])
