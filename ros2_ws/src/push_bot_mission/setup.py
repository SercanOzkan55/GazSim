from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'push_bot_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CSE412 Team',
    maintainer_email='team@istun.edu.tr',
    description='Autonomous cube-pushing mission state machine, Nav2 action client, and low-speed PID pushing controller.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'wasd_teleop = push_bot_mission.wasd_teleop:main',
            'auto_mapper = push_bot_mission.auto_mapper:main',
            'mission_node = push_bot_mission.mission_node:main',
        ],
    },
)
