"""주행 노드 설정값 (C 담당).

여기 있는 숫자는 모두 실측해서 바꿔야 하는 값이다 (CLAUDE.md 11-3).
원본 값은 recovered 코드(example/self_driving/self_driving.py)에서 가져왔다.
"""

# ===== 보드 / 모터 토픽 (원본 코드로 확인, 실기 토픽 이름은 아직 미확인) =====
# odom_publisher_node 가 'controller/cmd_vel' 을 구독 → 모터. 속도 제한 없음.
CMD_VEL_TOPIC = '/controller/cmd_vel'
# ros_robot_controller_node 의 '~/button' (ButtonState: id, state)
BUTTON_TOPIC = '/ros_robot_controller/button'          # TODO: 실기 확인 필요 (ros2 topic list)
ENABLE_RECEPTION_TOPIC = '/ros_robot_controller/enable_reception'  # TODO: 실기 확인 필요
CAMERA_TOPIC = '/ascamera/camera_publisher/rgb0/image'
RESULT_IMAGE_TOPIC = '~/image_result'

# ===== 배터리 표시 (결과 영상 우측 상단, 시험용 화면에만 쓰고 주행 판단에는 안 씀) =====
# 2026-11-09 실기: 'ros2 topic echo' 로 'data: 6422' 확인 → mV 단위
BATTERY_TOPIC = '/ros_robot_controller/battery'   # std_msgs/UInt16. TODO: 실기 확인 필요 (ros2 topic info 로 타입)
# 2셀 리튬(완충 8.4V) 가정. TODO: 배터리 사양 확인 필요
BATTERY_OK_MV = 7400       # 이상이면 초록
BATTERY_LOW_MV = 7000      # 이상이면 노랑, 미만이면 빨강 (충전 권장)
BATTERY_STALE_SEC = 5.0    # 이 시간 넘게 값이 안 오면 'BAT --' 로 표시

# ===== 결과 영상에 yolov5 인식 상자 표시 (시험용 화면에만 씀) =====
OVERLAY_KEEP_SEC = 0.7     # 인식 결과를 이 시간 동안 화면에 남김 (인식 약 3Hz, 영상 15fps)
OVERLAY_COLORS = {         # RGB
    'crosswalk': (255, 255, 255),
    'go': (0, 160, 255),
    'right': (255, 0, 255),
    'park': (0, 255, 255),
    'red': (255, 0, 0),
    'green': (0, 255, 0),
}

# ===== 출발 스위치 (규정 3) =====
START_BUTTON_ID = 1        # KEY1. TODO: 실기 확인 필요
# 2026-11-09 실기: KEY1 을 눌렀을 때 'id: 1, state: 1' 확인. 이전 값 0 일 때 버튼 없이 혼자 출발한 적 있음 (원인 미확정)
# TODO: 실기 확인 필요 — 짧게/길게 누를 때 state 가 각각 무엇인지 (로그의 '버튼 메시지' 줄로 확인)
BUTTON_PRESSED_STATE = 1
BUTTON_IGNORE_SEC = 2.0    # 노드 실행 후 이 시간 동안 오는 버튼 메시지는 무시 (보드 초기 메시지로 출발 방지)

# ===== 속도 (m/s, rad/s) =====
MAX_LINEAR = 0.3           # /controller/cmd_vel 에는 제한이 없으므로 직접 자른다
MAX_ANGULAR = 1.0
NORMAL_SPEED = 0.1         # 원본 normal_speed
SLOW_SPEED = 0.06          # 원본은 0.1 (=normal 과 같아 감속이 없었음). 실측 필요
APPROACH_SPEED = 0.06      # 상차 구역 접근 속도. TODO: 상차 구역을 어떻게 알지 미정

# ===== 차선 추종 (원본 lane_detect + self_driving 값) =====
LANE_COLOR = 'yellow'
LAB_CONFIG_PATH = '/home/ubuntu/software/lab_tool/lab_config.yaml'
LANE_SETPOINT_X = 130      # 차가 차선 가운데 있을 때 노란 선의 x (ROI 0~320 기준)
LANE_TURN_RIGHT_X = 150    # 이보다 크면 강한 우회전
LANE_TURN_RIGHT_COUNT = 3  # 이 프레임 수만큼 연속으로 넘어야 강한 우회전 (원본 1프레임, 5는 카메라 15fps 에서 늦어 커브에서 선을 놓침) TODO: 실측
TURN_RIGHT_ANGULAR = -0.35 # 원본 -0.45 는 0.1m/s 에서 반지름 약 0.22m 라 코너 안쪽(섬)을 밟았음. TODO: 실측
# 원본 0.4/0.0/0.05 + 출력 ±0.1 은 오차 1픽셀만 넘어도 한계에 걸려 사실상 ±0.1 켜고 끄기였고,
# 그래서 왼쪽 커브를 충분히 못 돌았다. 오차에 비례하도록 게인을 낮추고 한계를 넓혔다.
# 오차 50px → 0.3 rad/s. 흔들리면 KP 를 줄이고, 커브를 못 돌면 늘린다. TODO: 실측
# 원본과 똑같이 돌리려면 0.4, 0.0, 0.05 / 0.1 로 되돌린다.
PID_KP, PID_KI, PID_KD = 0.006, 0.0, 0.0005
PID_OUTPUT_LIMIT = 0.3
LANE_MAX_JUMP_PX = 80      # 따라가던 선에서 한 프레임에 이보다 멀리 있는 덩어리는 다른 선(섬 테두리 등). 15fps 커브 기준 TODO: 실측
LANE_ROI_X_MAX = 640       # 차선 찾는 영역 x 끝. 원본 320(왼쪽 절반)은 오른쪽 커브에서 선이 영역 밖으로 나가 멈췄음
# 우회전 중 선을 놓쳤을 때: 바로 서면 화면이 안 바뀌어 영영 못 감 → 이 시간 동안 천천히 계속 돌며 선을 다시 찾음
# 그래도 못 찾으면 정지 (규정 1 과의 절충). TODO: 실측
LANE_LOST_TURN_SEC = 3.0     # 2026-11-09: 1.5 → 3.0 (LANE_LOST_GRACE_SEC 를 1.5 로 늘려서 그보다 커야 의미 있음)
LANE_LOST_TURN_LINEAR = 0.05
LANE_TRACK_RESET_FRAMES = 10  # 이 프레임 수만큼 선을 놓치면 추적을 버리고 가장 왼쪽 선을 다시 잡음
# 차선을 놓쳐도 이 시간 동안은 마지막 명령 유지, 넘으면 정지 (규정 1)
# 2026-11-09: 0.5 → 1.5. yolov5 를 같이 돌리면 프레임이 늦게 와서 0.5 로는 멈춤↔출발이 반복됨 (원본은 무한정 유지)
LANE_LOST_GRACE_SEC = 1.5
# 카메라 영상이 이 시간 넘게 안 오면 정지. 그 전까지는 직전 명령으로 계속 감
# 2026-11-09: 1.0 → 3.0 (yolov5 부하로 영상이 늦을 때 멈추지 않게)
IMAGE_TIMEOUT_SEC = 3.0

# ===== 제어 주기 =====
CONTROL_HZ = 20.0

# ===== 상차 (CLAUDE.md 4절) =====
STOP_SETTLE_SEC = 0.5      # 정지 명령 후 이 시간이 지나면 '완전히 멈춤'으로 보고 /car/stopped 전송
STOPPED_REPEAT_SEC = 1.0   # 결과가 올 때까지 /car/stopped 재전송 간격

# ===== 횡단보도 / 신호등 / 표지판 (규정 6, 8, 9) =====
CROSSWALK_STOP_SEC = 2.0       # 횡단보도 앞 정지 시간. TODO: 규정상 정지 시간 확인
# 정지 후 출발하고 이 시간 동안은 /car/crosswalk 를 무시 (같은 횡단보도에서 다시 서지 않게)
# 어느 횡단보도에서 설지(교차로 앞만)는 인식 쪽이 정해서 보낸다 (지금은 sign_bridge_test, 나중에 D)
# 2026-11-09: drive_node 의 '정지 다음 횡단보도는 통과' 순서 방식은 실기에서 거꾸로 동작해서 되돌림
#   (교차로 앞·건너편 횡단보도가 끊김 없이 이어서 보여 하나로 묶임 → 건너편에서 정지)
CROSSWALK_COOLDOWN_SEC = 5.0
STOP_SIGN_SEC = 2.0            # TODO: STOP 표지판 동작 팀 확인 필요

# ===== 방향 전환 (규정 7, 8) — 트랙 모양을 모르므로 시간 기반 임시값 =====
TURN_ANGULAR = 0.6             # TODO: 실측
TURN_LINEAR = 0.08
TURN_SEC = 1.5
STRAIGHT_THROUGH_SEC = 1.5     # 교차로 직진 시 차선 무시하고 직진하는 시간
SIGN_LEAD_SEC = 0.0            # 우회전 표지판: 점멸 켠 뒤 회전 전까지 직진하는 시간. 0 이면 점멸과 동시에 회전. TODO: 실측
# 차선 커브 깜빡이: 조향이 이 값 이상으로 CURVE_LED_ON_SEC 동안 이어지면 그 방향 점멸, 펴진 뒤 CURVE_LED_OFF_SEC 지나면 끔
# 강한 우회전 TURN_RIGHT_ANGULAR(-0.35)는 항상 켜짐, 왼쪽은 PID 출력(최대 ±0.3)이라 0.2 이상일 때. TODO: 실측 (직선에서 깜빡이면 ↑)
CURVE_LED_ANGULAR = 0.2
CURVE_LED_ON_SEC = 0.3
CURVE_LED_OFF_SEC = 0.5
ARROW_LEAD_SEC = 1.5           # /car/arrow 수신 후 노랑 점멸을 켠 채 회전 전까지 직진하는 시간 (D 인식이 화살표 몇 초 전에 옴). 0 이면 바로 회전. TODO: 실측

# ===== 주차 (규정 10) — Mecanum 옆이동 =====
PARK_FORWARD_SEC = 0.0         # TODO: 주차 구역 모양 보고 결정
PARK_STRAFE_Y = -0.2           # 원본 park_action: y=-0.2 로 0.38/0.2 초
PARK_STRAFE_SEC = 0.38 / 0.2

# ===== [시험용] 원본 yolov5 → /car/* 브리지 (sign_bridge_test.py) =====
# D의 인식 노드가 나오기 전 원본 표지판 모델 성능을 보려는 임시 값. 상자 좌표는 카메라 640x480 기준.
# 값은 로그의 '[인식] ... area= center=' 줄을 보고 정한다: 표지판을 '여기서 반응해야 한다' 싶은 거리에 두고 읽은 값.
SB_DETECT_TOPIC = '/yolov5_ros2/object_detect'   # 원본 self_driving.py 가 쓰던 토픽
SB_YOLO_START_SRV = '/yolov5/start'              # 원본이 시작할 때 부르던 서비스. TODO: 실기 확인 필요
SB_MIN_SCORE = 0.5             # 이보다 낮은 확신도는 무시. TODO: 실측
SB_SIGN_MIN_AREA = 3000        # right / go 상자 넓이가 이 이상이어야 '가까움'. TODO: 실측
SB_SIGN_FRAMES = 3             # 연속 몇 번 잡혀야 보내는지 (원본 right 는 5). yolov5 CPU 인식이 느리면 줄인다
SB_CROSSWALK_Y = 150           # 횡단보도 상자 중심 y 가 이 이상이면 '바로 앞' (원본: 70 감속 시작, 180 주차). TODO: 실측
SB_CROSSWALK_FRAMES = 2
# 교차로 앞 횡단보도 구분 (규정 6): 교차로 앞에서는 횡단보도 두 개(앞 + 건너편)가 한 화면에 같이 보임
# 2026-11-09 실기 로그: 앞 횡단보도 y=440 과 건너편 y=260 이 약 0.7초 간격으로 이어서 잡힘
SB_CROSSWALK_REQUIRE_PAIR = True  # False 면 쌍 확인 없이 가까운 횡단보도마다 (한 쌍에 한 번) 보냄
SB_PAIR_WINDOW_SEC = 0.5       # yolov5 는 물체마다 메시지를 따로 보냄 → 이 시간 안에 받은 횡단보도들을 '같은 화면'으로 봄. 인식 약 3Hz
SB_PAIR_MIN_DY = 60            # 두 횡단보도 상자 중심 y 가 이만큼 떨어져야 '두 개' (같은 횡단보도 상자 두 개와 구분). TODO: 실측
SB_PAIR_MEMORY_SEC = 4.0       # '두 개 보임' 후 이 시간 안에 가까운 횡단보도가 기준선에 오면 정지. TODO: 실측
SB_CROSSWALK_CLEAR_SEC = 3.0   # 보낸 뒤 횡단보도가 이 시간 동안 하나도 안 보이면 교차로를 다 지난 것. 인식이 0.4Hz 까지 떨어진 적 있음 (2.5→3.0). TODO: 실측
SB_CROSSWALK_PASS_MAX_SEC = 25.0  # 그래도 이 시간이 지나면 다음 횡단보도를 다시 판단. TODO: 실측
SB_PARK_MIN_AREA = 2000        # 주차 표지판 '가까움' 기준. TODO: 실측
SB_PARK_MEMORY_SEC = 5.0       # 주차 표지판을 본 뒤 이 시간 안에 가까운 횡단보도가 오면 주차 (원본은 영원히 기억)
SB_PARK_CROSSWALK_Y = 180      # 원본 주차 시작 조건과 같은 값
SB_PARK_FRAMES = 3             # 원본은 15 (원본 루프가 더 빨랐음). TODO: 실측
SB_TRAFFIC_MIN_AREA = 500      # 빨간불이 이 넓이 이상일 때만 정지 (멀리 있는 신호등 무시). TODO: 실측
SB_TRAFFIC_FRAMES = 2
