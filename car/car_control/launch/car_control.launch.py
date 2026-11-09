"""C 주행 노드 + 기존 bringup(카메라, 모터 컨트롤러) 실행.

원본 self_driving.launch.py 에서 self_driving 노드와 yolov5 노드를 뺀 형태.
- yolov5 / 인식 / LED 노드는 D 의 launch 에서 켠다.
- 실행 전 ~/.stop_ros.sh 로 자동 실행 앱을 끈다 (cmd_vel 충돌 방지).

카메라 화면을 노트북 브라우저로 보기 (시험용, 경기 때는 끈다)
  ros2 launch car_control car_control.launch.py video:=true
  → 노트북 브라우저: http://<자동차 Pi IP>:8080/stream?topic=/car_drive/image_result
  원본 launch 에 주석 처리돼 있던 web_video_server 를 그대로 쓴다. TODO: 실기 확인 필요 (설치 여부, 포트)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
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
        DeclareLaunchArgument('video', default_value='false',
                              description='true 면 web_video_server 를 켜서 브라우저로 카메라 화면을 본다'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(peripherals, 'launch/depth_camera.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(controller, 'launch/controller.launch.py'))),
        Node(package='car_control', executable='drive_node', output='screen'),
        Node(package='web_video_server', executable='web_video_server', output='screen',
             condition=IfCondition(LaunchConfiguration('video'))),
    ])
