import os
from glob import glob

from setuptools import setup

package_name = 'car_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yoon Eerum',
    maintainer_email='yooneerum@gmail.com',
    description='자동차 주행·제어 (C 담당)',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'drive_node = car_control.drive_node:main',
            'sign_bridge_test = car_control.sign_bridge_test:main',
            'drive_recorder = car_control.drive_recorder:main',
            'snap_key = car_control.snap_key:main',
        ],
    },
)
