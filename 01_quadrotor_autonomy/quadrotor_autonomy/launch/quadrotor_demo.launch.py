"""Brings up RViz2 (with the matching config) and the RRT* planner node
together - the single most complete visual demo in this track.
Run with: ros2 launch quadrotor_autonomy quadrotor_demo.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('quadrotor_autonomy')
    rviz_config = os.path.join(pkg_share, 'launch', 'quadrotor_view.rviz')

    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
            output='screen',
        ),
        Node(
            package='quadrotor_autonomy',
            executable='rrt_star_planner_node',
            output='screen',
        ),
    ])
