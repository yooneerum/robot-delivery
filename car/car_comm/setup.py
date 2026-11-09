import os
from glob import glob

from setuptools import setup

package_name = 'car_comm'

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
    maintainer='sungwan0520',
    maintainer_email='sungwan0520@users.noreply.github.com',
    description='자동차 통신·LED (D 담당)',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            # "ros2 run car_comm led_node" 로 실행할 수 있게 이름을 붙임
            'led_node = car_comm.led_node:main',
        ],
    },
)
