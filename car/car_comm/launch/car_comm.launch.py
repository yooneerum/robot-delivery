"""D 자동차 LED 노드 실행.

C의 car_control.launch.py가 카메라·모터 컨트롤러·drive_node를 켜고,
LED·인식 노드는 D의 launch에서 켜기로 했다 (C launch 파일 설명).

확장보드 노드(ros_robot_controller)는 C의 launch 안 controller.launch.py가 켜는지
아직 확인하지 않았다.  # TODO: 실기 확인 필요
→ 안 켜면 LED 시험 때는 따로 켠다: ros2 launch ros_robot_controller ros_robot_controller.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 시험할 때는 cmd_vel_topic:=/test_cmd_vel 로 바꿔서 바퀴가 안 움직이게 한다
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    # LED를 어디에 켤지: gpio(빵판, 기본) / board(확장보드 내장) / both
    # gpio는 Pi 본체에서 host/led_gpio_server.py가 먼저 켜져 있어야 한다
    led_output = LaunchConfiguration('output')
    return LaunchDescription([
        DeclareLaunchArgument('cmd_vel_topic', default_value='/controller/cmd_vel'),
        DeclareLaunchArgument('output', default_value='gpio'),
        # 부저로 상태 알림 (로봇팔 통신 딩-동, 공 받음 도-미-솔-도, 주차 중 환희의 송가)
        # 기본 켜짐 → C의 car_control.launch.py led:=true 로 주행하면 저절로 같이 켜진다
        # 끄려면: ros2 launch car_comm car_comm.launch.py status:=false
        DeclareLaunchArgument('status', default_value='true'),
        Node(package='car_comm', executable='led_node', output='screen',
             parameters=[{'cmd_vel_topic': cmd_vel_topic, 'output': led_output}]),
        Node(package='car_comm', executable='status_node', output='screen',
             condition=IfCondition(LaunchConfiguration('status')),
             parameters=[{'cmd_vel_topic': cmd_vel_topic}]),   # 주차 옆이동을 알아보려고 속도 명령을 들음
    ])
