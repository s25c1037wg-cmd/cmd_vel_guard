# SPDX-FileCopyrightText: 2026 Yusuke Kimura
# SPDX-License-Identifier: MIT

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'cmd_vel_guard'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yusuke Kimura',
    maintainer_email='reteff@gmail.com',
    description='ROS 2 velocity command safety guard node with acceleration limiting, watchdog timeout stop, and emergency stop service.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'guard_node = cmd_vel_guard.guard_node:main',
            'status_monitor = cmd_vel_guard.status_monitor:main',
        ],
    },
)
