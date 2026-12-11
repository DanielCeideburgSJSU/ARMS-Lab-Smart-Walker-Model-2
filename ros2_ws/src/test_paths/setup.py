import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'test_paths'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='fel',
    maintainer_email='felix.ohlg@gmail.com',
    description='Predefined test paths for the walker control stack',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'path_runner = test_paths.path_runner:main',
        ],
    },
)
