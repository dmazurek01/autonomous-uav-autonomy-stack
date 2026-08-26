from setuptools import find_packages, setup

package_name = 'fixed_wing_autonomy'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/trajectory_opt_demo.launch.py',
            'launch/fixed_wing_view.rviz',
        ]),
    ],
    install_requires=['setuptools', 'casadi'],
    zip_safe=True,
    maintainer='Dominic Mazurek',
    maintainer_email='dmazure@purdue.edu',
    description='Fixed-wing autonomy: Dubins paths, kinodynamic planning, time-optimal trajectory optimization',
    license='MIT',
    entry_points={
        'console_scripts': [
            'dubins_rrt_star_node = fixed_wing_autonomy.dubins_rrt_star_node:main',
            'kinodynamic_rrt_node = fixed_wing_autonomy.kinodynamic_rrt_node:main',
            'trajectory_opt_node = fixed_wing_autonomy.trajectory_opt_node:main',
        ],
    },
)
