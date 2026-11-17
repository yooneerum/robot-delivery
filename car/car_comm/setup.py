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
            # 시험용 가짜 로봇팔 (경기 때는 켜지 않음)
            'fake_arm = car_comm.fake_arm_node:main',
            # 차 위 작은 화면·부저로 상태 표시
            'status_node = car_comm.status_node:main',
            # 부저로 멜로디 들어 보기: ros2 run car_comm song_test "도4 미4 솔2"
            'song_test = car_comm.song:main',
        ],
    },
)
