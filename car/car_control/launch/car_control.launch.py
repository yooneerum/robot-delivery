"""C 주행 노드 + 기존 bringup(카메라, 모터 컨트롤러) 실행.

2026-11-17 (사용자): 주행에 늘 붙이던 signs·onnx·led·status 를 기본 켜짐으로 (video 는 기본 꺼짐 그대로).
  → 이제 ros2 launch car_control car_control.launch.py 하나로 주행 (= 예전 signs:=true onnx:=true led:=true status:=true)
  끄려면 각각 :=false. 노트북으로 카메라 화면을 보려면 video:=true (경기 때는 끔: 결과 영상 그리기·압축 CPU)

원본 self_driving.launch.py 에서 self_driving 노드와 yolov5 노드를 뺀 형태.
- yolov5 / 인식 노드는 D 의 launch 에서 켠다.
- LED 노드는 D 의 car_comm.launch.py 를 led:=true 일 때 여기서 불러 같이 켠다 (아래 설명).
- 실행 전 ~/.stop_ros.sh 로 자동 실행 앱을 끈다 (cmd_vel 충돌 방지).

카메라 화면을 노트북 브라우저로 보기 (시험용, 경기 때는 끈다. 기본 꺼짐)
  ros2 launch car_control car_control.launch.py video:=true
  → 노트북 브라우저: http://<자동차 Pi IP>:8080/stream?topic=/car_drive/image_result
  원본 launch 에 주석 처리돼 있던 web_video_server 를 그대로 쓴다. TODO: 실기 확인 필요 (설치 여부, 포트)

[시험용] 원본 yolov5 표지판 인식으로 표지판 따라 주행해 보기 (D 인식 노드가 나오기 전까지)
  ros2 launch car_control car_control.launch.py signs:=true video:=true
  → yolov5 노드(원본과 같은 설정) + sign_bridge_test(인식 결과 → /car/sign 등) 를 같이 켠다.
  D 의 인식 노드를 켤 때는 signs:=false 로 둔다 (11-17 부터 signs 기본값 true).
  기본값 (11-13, D 성완님 추천): model traffic_signs_d_rf4_416 · img_size 416 · queue_depth 1
    → Pi yolo_detect 패치(car/car_vision/pi_patch/patch_yolo_detect.py)와 모델 파일이 있어야 함. 실기 미시험
  문제가 생기면 되돌리기: ... signs:=true model:=traffic_signs_d_rf3 img_size:=640 queue_depth:=10
    (640 은 640 으로 학습한 모델과 함께. 성완님 안내는 d_rf4 @640 인데 그 파일은 저장소에 없음
     → Pi config/ 에 traffic_signs_d_rf4.pt 가 있으면 model:=traffic_signs_d_rf4, 없으면 d_rf3. TODO: 실기 확인 필요)
  원본 모델: model:=traffic_signs_640s_7_0 img_size:=640
  ONNX (2026-11-17, 태연님 이슈 #100: Pi 노드 초당 약 7.8 → 25장, mAP50 0.980 같음):
    11-17 부터 기본 켜짐 (onnx 기본값 true, ONNX 로 12:28 등 완주). signs:=true 만 붙이면 ONNX
    .pt 로 되돌리기: ... signs:=true onnx:=false  (위의 model:=·img_size:= 를 쓰려면 onnx:=false 도 함께)
    → model 을 Pi 컨테이너 /shared/b_quant/rf4_416_dyn, model_ext 를 .onnx 로 바꿔 넘김 (model:=·model_ext:= 보다 우선)
    노드는 config/<model><model_ext> 에서 찾으므로 config 폴더에서 위로 올라가는 상대 경로로 가리킴 (태연님 방법 그대로)
    사진 크기 자유판(_dyn)이어야 함 (416 고정판은 노드가 416×320 으로 넣어 오류)
    직접 고르기: onnx:=false model:=<이름> model_ext:=.onnx (model_ext 기본은 .pt)
  yolov5 자체 결과 사진(상자 그린 것)은 기본 꺼짐 (2026-11-16, CPU 아끼기). 필요하면 yolo_img:=true
  경기·속도 시험 때는 video:=true 도 빼면 결과 영상 그리기·압축이 없어 CPU 가 덜 듦

조종 기록 (사람이 조종기로 운전하며 인식 값을 남김, 기준값 정하기용)
  ros2 launch car_control car_control.launch.py record:=true signs:=true video:=true
  → drive_node 대신 drive_recorder 를 켠다 (모터 명령 안 보냄). 화면: topic=/drive_recorder/image_result
  카메라·보드 노드가 이미 다른 곳(자동 실행 앱 등)에서 켜져 있으면 bringup:=false 로 중복 실행을 막는다.
  TODO: 실기 확인 필요 — 조종기 노드가 무엇으로 켜지고 /controller/cmd_vel 로 보내는지

LED 노드(D 성완님 car_comm)도 같이 켜기 — 명령 하나로 주행 + LED
  ros2 launch car_control car_control.launch.py signs:=true video:=true led:=true
  → car/car_comm/launch/car_comm.launch.py 를 그대로 불러온다 (led_node 코드는 D 폴더, 여기선 켜기만 함).
  확장보드 노드(ros_robot_controller)는 위 controller.launch.py 쪽에서 켜지므로 따로 켜지 않는다 (두 번 켜면 시리얼 충돌).
  car_comm 을 빌드해야 한다: colcon build --symlink-install --packages-select car_control car_comm
  11-17 부터 led 기본값 true → car_comm 을 빌드하지 않은 환경에서는 led:=false 를 붙인다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIGN_CLASSES = ['go', 'right', 'park', 'red', 'green', 'crosswalk']  # 원본 모델 클래스 (순서 그대로)


def _share(pkg, src_fallback):
    # 원본과 같은 규칙: need_compile == 'True' 면 install 경로, 아니면 src 경로
    if os.environ.get('need_compile', 'True') == 'True':
        return get_package_share_directory(pkg)
    return src_fallback


# onnx:=true 일 때 쓰는 모델 (태연님 이슈 #100). Pi 컨테이너 /shared/b_quant/rf4_416_dyn.onnx
#   노드가 config/<model><model_ext> 로 찾으므로 루트까지 넉넉히 올라가는 상대 경로 (루트에서 .. 은 루트 그대로라 넘쳐도 됨)
ONNX_MODEL = '../' * 12 + 'shared/b_quant/rf4_416_dyn'


def _sign_nodes(context):
    if LaunchConfiguration('signs').perform(context).lower() != 'true':
        return []
    yolo_share = _share('yolov5_ros2', '/home/ubuntu/ros2_ws/src/yolov5_ros2')
    model = LaunchConfiguration('model').perform(context)
    model_ext = LaunchConfiguration('model_ext').perform(context)
    if LaunchConfiguration('onnx').perform(context).lower() == 'true':
        model, model_ext = ONNX_MODEL, '.onnx'
    return [
        # 원본 self_driving.launch.py 의 yolov5 노드 설정 그대로
        Node(package='yolov5_ros2', executable='yolo_detect', output='screen',
             parameters=[{'classes': SIGN_CLASSES},
                         {'device': 'cpu',
                          # 기본 traffic_signs_d_rf4_416 (D 성완님 11-12 추천). model:= 로 바꿔 시험
                          # 파일은 yolov5_ros2 의 config/ 에 <이름>.pt 로 있어야 함 (car/car_vision/models/README.md)
                          'model': model,
                          # .pt = 지금 방식, .onnx = ONNX (Pi yolo_detect 에 model_ext 패치가 있어야 함, 태연님 이슈 #100)
                          'model_ext': model_ext,
                          # 두 값은 Pi 의 yolo_detect 에 car/car_vision/pi_patch/patch_yolo_detect.py 를 적용해야 생김
                          # (패치 전에는 노드가 이 값을 선언하지 않아 무시됨 → 원래처럼 640·10 으로 동작)
                          # 640 으로 학습한 모델을 416 으로 돌리면 주차 점수가 떨어짐 → 416 은 d_rf4_416 과 함께만
                          'img_size': int(LaunchConfiguration('img_size').perform(context)),
                          'queue_depth': int(LaunchConfiguration('queue_depth').perform(context)),
                          'image_topic': '/ascamera/camera_publisher/rgb0/image',
                          'camera_info_topic': '/camera/camera_info',
                          'camera_info_file': f'{yolo_share}/config/camera_info.yaml',
                          # 2026-11-16 (사용자): 주행 중 CPU 측정에서 yolo_detect 혼자 약 237% (코어 4개 중 2.4개).
                          #   상자를 그린 결과 사진은 주행에 안 쓰므로(drive_node 는 상자 숫자만 받고 노트북 화면은 직접 그림)
                          #   기본 꺼서 그 프로세스가 인식에만 쓰게 함. yolov5 자체 결과 화면이 필요할 때만 yolo_img:=true
                          'pub_result_img': LaunchConfiguration('yolo_img').perform(context).lower() == 'true'}]),
        Node(package='car_control', executable='sign_bridge_test', output='screen'),
    ]


def _led_nodes(context):
    if LaunchConfiguration('led').perform(context).lower() != 'true':
        return []
    # led:=true 일 때만 찾는다 → car_comm 을 빌드하지 않은 환경에서도 기본 실행은 그대로
    comm_share = get_package_share_directory('car_comm')
    # 부저(status_node, D)는 우리 status 값으로 켜고 끔. 2026-11-16: 부저를 켠 주행에서만 'DRIVE 인데 안 움직임'이 3번
    #   (cmd_vel 0.5 가 나가는데 바퀴가 안 돎) → 11-17 D 시험으로 부저가 원인이 아님을 확인 → 다시 기본 켜짐. 끄려면 status:=false
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(comm_share, 'launch/car_comm.launch.py')),
        launch_arguments={'status': LaunchConfiguration('status')}.items())]


def generate_launch_description():
    peripherals = _share('peripherals', '/home/ubuntu/ros2_ws/src/peripherals')
    controller = _share('controller', '/home/ubuntu/ros2_ws/src/driver/controller')

    return LaunchDescription([
        DeclareLaunchArgument('video', default_value='false',
                              description='true 면 web_video_server 를 켜서 브라우저로 카메라 화면을 본다 (시험용, 경기 때는 끔)'),
        DeclareLaunchArgument('signs', default_value='true',
                              description='true(기본, 11-17~) 면 yolov5 + sign_bridge_test 를 켠다 (표지판·횡단보도·신호등·바닥 화살표 인식)'),
        # 11-13 기본값을 D 추천으로 (이전: traffic_signs_640s_7_0 · 640 · 10). 되돌리기는 맨 위 설명
        DeclareLaunchArgument('model', default_value='traffic_signs_d_rf4_416',
                              description='signs:=true 일 때 yolov5 모델 이름 (되돌리기: traffic_signs_d_rf3)'),
        DeclareLaunchArgument('model_ext', default_value='.pt',
                              description='.pt = 지금 방식, .onnx = ONNX (약 3배 빠름)'),
        DeclareLaunchArgument('onnx', default_value='true',
                              description='true(기본, 11-17~) 면 ONNX 모델(/shared/b_quant/rf4_416_dyn.onnx)로 (model·model_ext 무시). .pt 는 onnx:=false'),
        DeclareLaunchArgument('img_size', default_value='416',
                              description='yolov5 에 넣는 사진 크기 (416 = d_rf4_416 전용, 640 = 640 학습 모델)'),
        DeclareLaunchArgument('queue_depth', default_value='1',
                              description='카메라 사진 대기 줄 (10 = 원래, 1 = 늘 가장 새 사진만)'),
        DeclareLaunchArgument('yolo_img', default_value='false',
                              description='signs:=true 일 때 yolov5 가 상자 그린 결과 사진도 보낼지 (기본 꺼짐 = 인식에 CPU 집중)'),
        DeclareLaunchArgument('record', default_value='false',
                              description='true 면 drive_node 대신 drive_recorder (조종 기록, 모터 명령 안 보냄)'),
        DeclareLaunchArgument('led', default_value='true',
                              description='true(기본, 11-17~) 면 D 의 car_comm.launch.py(led_node·부저) 를 같이 켠다 (car_comm 빌드 필요)'),
        DeclareLaunchArgument('status', default_value='true',
                              description='led:=true 일 때 D 의 부저 노드(status_node)도 켤지. 기본 켜짐 (11-17 부저가 멈춤 원인 아님 확인)'),
        DeclareLaunchArgument('bringup', default_value='true',
                              description='false 면 카메라·보드 노드를 켜지 않음 (이미 켜져 있을 때)'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(peripherals, 'launch/depth_camera.launch.py')),
            condition=IfCondition(LaunchConfiguration('bringup'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(controller, 'launch/controller.launch.py')),
            condition=IfCondition(LaunchConfiguration('bringup'))),
        Node(package='car_control', executable='drive_node', output='screen',
             condition=UnlessCondition(LaunchConfiguration('record'))),
        Node(package='car_control', executable='drive_recorder', output='screen',
             condition=IfCondition(LaunchConfiguration('record'))),
        Node(package='web_video_server', executable='web_video_server', output='screen',
             condition=IfCondition(LaunchConfiguration('video'))),
        OpaqueFunction(function=_sign_nodes),
        OpaqueFunction(function=_led_nodes),
    ])
