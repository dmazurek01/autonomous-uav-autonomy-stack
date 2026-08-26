"""Brings up RViz2 and the multi-agent mission node together. Needs only
ROS 2 and CasADi - no PX4 or Gazebo required.
Run with: ros2 launch multi_agent_mission mission_demo.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('multi_agent_mission')
    rviz_config = os.path.join(pkg_share, 'launch', 'mission_view.rviz')

    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
            output='screen',
        ),
        Node(
            package='multi_agent_mission',
            executable='ros2_visualization_node',
            output='screen',
        ),
    ])
