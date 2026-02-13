from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'voice_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Includes launch files if you decide to add them later
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'sounddevice', 'vosk'],
    zip_safe=True,
    maintainer='Armaan',
    maintainer_email='kazi.armaan9130@gmail.com',
    description='Voice control interface for UR10 using VOSK and ROS2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_executor = voice_control.robot_executor:main',
            'voice_vosk_node = voice_control.voice_vosk_node:main',
            'voice_pose_control_node = voice_control.voice_pose_control_node:main',
        ],
    },
)
