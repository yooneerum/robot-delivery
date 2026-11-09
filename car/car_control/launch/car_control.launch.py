"""C 주행 노드 + 기존 bringup(카메라, 모터 컨트롤러) 실행.

원본 self_driving.launch.py 에서 self_driving 노드와 yolov5 노드를 뺀 형태.
- yolov5 / 인식 / LED 노드는 D 의 launch 에서 켠다.
- 실행 전 ~/.stop_ros.sh 로 자동 실행 앱을 끈다 (cmd_vel 충돌 방지).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _share(pkg, src_fallback):
    # 원본과 같은 규칙: need_compile == 'True' 면 install 경로, 아니면 src 경로
    if os.environ.get('need_compile', 'True') == 'True':
        return get_package_share_directory(pkg)
    return src_fallback


def generate_launch_description():
    peripherals = _share('peripherals', '/home/ubuntu/ros2_ws/src/peripherals')
    controller = _share('controller', '/home/ubuntu/ros2_ws/src/driver/controller')

    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(peripherals, 'launch/depth_camera.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(controller, 'launch/controller.launch.py'))),
        Node(package='car_control', executable='drive_node', output='screen'),
    ])
