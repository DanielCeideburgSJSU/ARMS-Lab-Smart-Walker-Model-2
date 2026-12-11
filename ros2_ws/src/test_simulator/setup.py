from setuptools import find_packages, setup

package_name = 'test_simulator'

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
    description='Test Simulator Package: Simulates various test scenarios for robotic systems.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_simulator = test_simulator.robot_simulator:main',
            'obstacle_map_simulator = test_simulator.obstacle_simulator:main',
            'lidar_simulator = test_simulator.lidar_simulator:main',
        ],
    },
)
