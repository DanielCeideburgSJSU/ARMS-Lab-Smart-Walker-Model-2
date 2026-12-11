from setuptools import find_packages, setup

package_name = 'control_system'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='f',
    maintainer_email='f@todo.todo',
    description='Control System Package: Implements control algorithms for a nonholonomic robotic system. ',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'AFO_control = control_system.AFO_control:main',
            'cadence_analyzer = control_system.cadence_analyzer:main',
            'trajectory_generation = control_system.ros_trajectory_generation_main:main',
            'walker_controller = control_system.walker_controller_frame:main',
            'local_avoidance = control_system.local_avoidance:main',
            'wheel_odometry = control_system.wheel_odometry:main',
            'sensor_trajectory = control_system.ros_trajectory_generation_frame_force_sensor:main',
            'cmd_vel_to_wheels = control_system.cmd_vel_to_wheels:main'
        ],
    },
)
