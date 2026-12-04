from setuptools import setup
from glob import glob
import os

package_name = 'autofleet_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Abhilash B',
    maintainer_email='maintainer@example.invalid',
    description='Simulation-only single-robot LiDAR SLAM and Nav2 bringup for AutoFleet-Edge.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'odom_tf_broadcaster = autofleet_navigation.odom_tf_broadcaster:main',
        ],
    },
)
