from setuptools import find_packages, setup

package_name = 'multi_agent_mission'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/mission_demo.launch.py',
            'launch/mission_view.rviz',
        ]),
    ],
    install_requires=['setuptools', 'casadi'],
    zip_safe=True,
    maintainer='Dominic Mazurek',
    maintainer_email='dmazure@purdue.edu',
    description='Multi-agent mission: joint formation flight + diverging targets, one-shot trajectory optimization',
    license='MIT',
    entry_points={
        'console_scripts': [
            'ros2_visualization_node = multi_agent_mission.ros2_visualization_node:main',
        ],
    },
)
