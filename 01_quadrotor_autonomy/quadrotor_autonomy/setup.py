from setuptools import find_packages, setup

package_name = 'quadrotor_autonomy'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/quadrotor_demo.launch.py',
            'launch/quadrotor_view.rviz',
            'launch/kf_lqr_flight_demo.launch.py',
            'launch/kf_lqr_view.rviz',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Dominic Mazurek',
    maintainer_email='dmazure@purdue.edu',
    description='Quadrotor autonomy: offboard control, Kalman/EKF estimation, LQR control, RRT* planning',
    license='MIT',
    entry_points={
        'console_scripts': [
            'offboard_control_node = quadrotor_autonomy.offboard_control_node:main',
            'waypoint_publisher_node = quadrotor_autonomy.waypoint_publisher_node:main',
            'kalman_filter_node = quadrotor_autonomy.kalman_filter_node:main',
            'ekf_node = quadrotor_autonomy.ekf_node:main',
            'lqr_controller_node = quadrotor_autonomy.lqr_controller_node:main',
            'rrt_star_planner_node = quadrotor_autonomy.rrt_star_planner_node:main',
        ],
    },
)
