import os
from glob import glob

from setuptools import setup

package_name = 'car_vision'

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
    description='자동차 인식 (D 담당)',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            # 기준값을 맞추려고 카메라 사진을 모으는 도구 (경기 때는 안 씀)
            'capture = car_vision.capture_node:main',
            # 노면 화살표 인식 → /car/arrow (규정 주행 7)
            'arrow = car_vision.arrow_node:main',
            # 기존 AI 결과 → /car/sign, /car/traffic, /car/crosswalk (규정 주행 6·8·9)
            'yolo_bridge = car_vision.yolo_bridge_node:main',
        ],
    },
)
