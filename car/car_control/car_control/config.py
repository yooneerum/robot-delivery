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
# 차가 차선 가운데 있을 때 노란 선의 x (화면 0~640 기준). 작을수록 선에서 멀리(오른쪽, 길 가운데 쪽으로) 달린다
# 2026-11-10: 130 → 100. 130 이면 왼쪽 선에 딱 붙어 달려서 오른쪽 신호등이 화면에 안 들어왔음. TODO: 실측
#   결과 영상의 점(선 위치)이 이 x 근처에 있으면 맞게 따라가는 것. 아직 붙으면 ↓, 오른쪽 선·섬을 밟으면 ↑
# 2026-11-10 2차: 100 → 65. 아직 선에 가까워서 약 5cm 더 떨어지게.
#   화면 아래쪽(y≈350) 노란 띠 굵기로 어림하면 약 6~7px/cm → 5cm ≈ 35px. 어림값이라 실측 필요
# 2026-11-10 3차: 65 → 140. 손으로 길 가운데에 놓고 찍은 사진 30장(기록 20261110_030027 snaps lane)의 lane_x 중간값 ≈ 142 (대부분 120~160)
#   카메라를 위로 튼 뒤라 예전 130(선에 붙음)과 값의 뜻이 달라짐. 65 는 지금 카메라로 길 가운데보다 약 12cm 오른쪽. TODO: 실주행 확인
LANE_SETPOINT_X = 140
# 노란 선이 목표보다 이만큼 넘게 오른쪽이면 강한 우회전. 원본은 목표 130 / 기준 150 (차이 20)
# 목표를 바꿔도 커브 반응이 그대로이도록 차이로 둔다
# 2026-11-10 11:06 주행: 20 → 40. 목표를 65 로 옮긴 뒤(차가 길 가운데, 즉 오른쪽 커브 안쪽에 가까워짐) +
#   카메라를 위로 틀어 커브를 더 일찍 봄 → 강한 우회전이 일찍 걸려 안쪽 선·섬을 밟음 (영상 144~153초). 우회전 시작을 늦춤
#   아직 밟으면 ↑ (또는 TURN_RIGHT_ANGULAR 절댓값 ↓), 바깥으로 밀리면 ↓. TODO: 실측
# 2026-11-10 3차: 40 → 110 (목표 140 + 110 = 250). 바깥 커브에서 꺾기 시작할 자리에 놓고 찍은 lane_x 254~384 중 가장 이른 값
#   (길 가운데 직진 사진도 lane_x 190 까지 나와서 그보다 충분히 커야 함). TODO: 실주행 확인
LANE_TURN_RIGHT_MARGIN = 110
LANE_TURN_RIGHT_X = LANE_SETPOINT_X + LANE_TURN_RIGHT_MARGIN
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
# /car/crosswalk 를 받은 뒤 바로 서지 않고 이 시간 동안 천천히 차선을 따라 더 다가간 뒤 정지
# 2026-11-10 실기: 인식(아래 끝 55% + 3번 연속 ≈ 1초)된 자리에서 서니 횡단보도에서 너무 멀었음
# 더 갈 거리(m) ÷ CROSSWALK_APPROACH_SPEED = 시간. 0 이면 예전처럼 바로 정지. TODO: 실측 (선 밟으면 ↓)
# 인식 기준(SB_CROSSWALK_NEAR_Y)을 올리는 대신 이 방법을 쓴 이유: 화면 아래 끝에서 잘린 횡단보도는 점수가 떨어져 3번 연속을 못 채울 수 있음
# 2026-11-10 2차: 2.0 → 3.7 (아직 멀어서 10cm 더 → 약 22cm)
# 2026-11-10 3차: 시간 대신 횡단보도 상자 아래 끝(b)을 보며 다가가 CROSSWALK_STOP_B 에서 정지. 이 시간은 상자를 놓쳤을 때의 상한
#   3.7 → 5.0 (약 30cm). 상자가 계속 보이면 그 전에 b 로 선다
CROSSWALK_APPROACH_SEC = 5.0
CROSSWALK_APPROACH_SPEED = 0.06   # = SLOW_SPEED
# 횡단보도 상자 아래 끝 b (사진 높이 비율, 클수록 가까움). 가장 가까운(가장 아래) 상자 기준
# 손으로 놓고 찍은 값 (기록 20261110_030027): 횡단보도 앞 정지 b 0.67~0.73 (5장 중간 0.70), 빨간불 앞 정지 b 0.61~0.66 (중간 0.64)
CROSSWALK_STOP_B = 0.70
CROSSWALK_RED_STOP_B = 0.64        # 빨간불이면 여기서 섬 (더 다가가면 신호등이 화면 밖으로 나감)
CROSSWALK_B_MIN_SCORE = 0.45       # = SB_MIN_SCORE_BY_CLASS['crosswalk']
CROSSWALK_B_MAX = 0.95             # 아래 끝이 이보다 크면 차 밑(지나는 중·지난) 횡단보도라 무시
CROSSWALK_B_KEEP_SEC = 0.7         # 이 시간 안에 받은 상자만 씀 (인식 약 3Hz)
# 신호등 (규정 9). 2026-11-10 2차 실기: 빨간불을 본 뒤에도 횡단보도까지 더 다가가서 서니 신호등이 화면 밖으로 나가
#   초록을 영영 못 봐 계속 서 있었음 → 다가가는 중에 RED 를 받으면 그 자리에서 바로 섬 (drive_node)
# 그래도 신호등이 안 보이면 (서 있는데 빨강·초록 상자가 이 시간 넘게 안 옴) 천천히 뒤로 가서 다시 화면에 넣는다
# 2026-11-10 3차: RED 를 받으면 바로 서지 않고 CROSSWALK_APPROACH 로 천천히 다가가 횡단보도 b ≥ CROSSWALK_RED_STOP_B 에서 섬
#   (이미 그보다 가까우면 바로 섬). 멀리서 RED 를 보고 너무 일찍 서지 않게
TRAFFIC_LOST_SEC = 3.0
TRAFFIC_BACKUP_SPEED = 0.04        # m/s (뒤로)
TRAFFIC_BACKUP_MAX_SEC = 3.0       # 한 번 신호 대기에서 뒤로 가는 시간 합의 상한 (약 12cm). TODO: 실측
TRAFFIC_LIGHT_MIN_SCORE = 0.5      # 이 점수 이상 red/green 상자가 오면 '신호등이 보임' (위치 상관없이)
# 마지막 RED 를 이 시간 안에 받았으면 '아직 빨간불'. 브리지가 보이는 동안 5초(SB_COOLDOWN_SEC)마다 다시 보내므로 그보다 길게.
# 출발 전·횡단보도 정지 중 등 바로 못 선 RED 도, 주행으로 돌아오는 순간 이 시간 안이면 바로 선다.
# 오래된 RED(신호등이 이미 안 보임)로 영영 서 있지 않게 시간 제한을 둔다
TRAFFIC_RED_VALID_SEC = 6.0
STOP_SIGN_SEC = 2.0            # TODO: STOP 표지판 동작 팀 확인 필요

# ===== 방향 전환 (규정 7, 8) — 트랙 모양을 모르므로 시간 기반 임시값 =====
TURN_ANGULAR = 0.6             # TODO: 실측
TURN_LINEAR = 0.08
TURN_SEC = 1.5
STRAIGHT_THROUGH_SEC = 1.5     # 교차로 직진 시 차선 무시하고 직진하는 시간
SIGN_LEAD_SEC = 0.0            # 우회전 표지판: 점멸 켠 뒤 회전 전까지 직진하는 시간. 0 이면 점멸과 동시에 회전. TODO: 실측
# 우회전 표지판으로 돈 뒤 이 시간 동안은 왼쪽으로 꺾지 않음 (오른쪽 커브는 그대로)
# 2026-11-10 실기: 우회전 뒤 왼쪽 노란 선이 왼쪽에 뚫린 길로 휘어 들어가서, 선을 따라 좌회전해 버림 (목적지는 직진 쪽 주차 표지판)
# 이 시간 동안 선을 놓쳐도 서지 않고 직진한다 (뚫린 길 앞은 왼쪽 선이 없음). 0 이면 끔
# TODO: 실측 — 뚫린 길 입구를 다 지날 때까지의 시간. 지나기 전에 좌회전하면 ↑, 그 뒤 왼쪽 커브를 못 돌면 ↓
AFTER_RIGHT_NO_LEFT_SEC = 4.0
AFTER_RIGHT_MAX_LEFT = 0.05    # 그동안 허용하는 왼쪽 조향 최대값 (rad/s). 0 이면 완전 직진
# 차선 커브 깜빡이: 조향이 이 값 이상으로 CURVE_LED_ON_SEC 동안 이어지면 그 방향 점멸, 펴진 뒤 CURVE_LED_OFF_SEC 지나면 끔
# 강한 우회전 TURN_RIGHT_ANGULAR(-0.35)는 항상 켜짐, 왼쪽은 PID 출력(최대 ±0.3)이라 0.2 이상일 때. TODO: 실측 (직선에서 깜빡이면 ↑)
CURVE_LED_ANGULAR = 0.2
CURVE_LED_ON_SEC = 0.3
CURVE_LED_OFF_SEC = 0.5
ARROW_LEAD_SEC = 1.5           # /car/arrow 수신 후 노랑 점멸을 켠 채 회전 전까지 직진하는 시간 (D 인식이 화살표 몇 초 전에 옴). 0 이면 바로 회전. TODO: 실측

# ===== 주차 (규정 10) — Mecanum 옆이동 =====
# 주차 표지판 쪽으로 다가가기 (PARK_APPROACH): /car/sign PARKING 을 받으면 차선·다른 표지판·횡단보도·신호등을 무시하고
# yolov5 의 park 상자를 화면 PARK_TARGET_X 에 두도록 조향하며 다가간 뒤 아래 주차 동작을 한다
# 2026-11-10 실기: 우회전 뒤 주차 표지판이 가까이 보여도 왼쪽 노란 선을 따라가다 놓쳤음
PARK_APPROACH_SPEED = 0.06
# 다가갈 때 표지판 상자 중심을 둘 가로 위치 (0~1). 0.5 면 표지판으로 곧장 감
# 2026-11-10 2차: 0.5 → 0.79. 표지판은 주차 칸 오른쪽 옆에 있으므로, 인식을 시작한 위치(x≈0.79)에 표지판을 둔 채 나아가게. TODO: 실측
#   영상(10:30) 161초: x≈0.83 에서 PARKING → 0.5 로 맞추려 오른쪽으로 세게 꺾다 표지판이 화면 밖으로 → 1초 만에 '도착' 처리
# 2026-11-10 3차: 0.79 → 0.84. 주차 시작 자리에 손으로 놓고 찍은 park x 0.82~0.86 (기록 20261110_030027 snaps park_start)
PARK_TARGET_X = 0.84
PARK_STEER_K = 1.2             # 가로 위치 오차 0.25 → 0.3 rad/s. 흔들리면 ↓
PARK_STEER_LIMIT = 0.4
PARK_MIN_SCORE = 0.5           # 다가가는 중에는 이보다 점수가 높은 park 상자를 따라감 (브리지 기준 0.7 보다 낮게: 놓치지 않게)
# park 상자 높이 비율이 이 이상이면 도착 → 주차 동작
# 2026-11-10 3차: 0.30 → 0.07. 이제 '주차 시작 자리'에 도착하면 아래 직진+옆이동. 찍은 값 h ≈ 0.07 (b ≈ 0.53)
#   h 1~2px 차이로 시작 자리가 몇 cm 달라질 수 있음. TODO: 실주행 확인
PARK_ARRIVE_H = 0.07
# 배경(의자 등)에도 park 상자가 잡힘 (2026-11-10 영상 164초, 점수 0.78). 다가가는 중에는 따라가던 상자에서
# 이 가로 거리(비율) 안에 있는 상자만 따라감. 처음에는 PARK_TARGET_X 에 가장 가까운 상자
PARK_TRACK_MAX_JUMP = 0.15
PARK_LOST_SEC = 1.5           # park 상자가 이 시간 넘게 안 보이면 (너무 가까워 화면 밖) 도착으로 봄. 그 전에는 직진
PARK_APPROACH_MAX_SEC = 15.0   # 다가가기가 이 시간을 넘으면 그 자리에서 주차 동작
# 2026-11-10 3차 (사용자 실측): 주차 시작 자리에서 66cm 직진 → 오른쪽 44cm 옆이동 = 주차 완료
# 시간 = 거리 ÷ 속도 (명령 속도 그대로 간다고 가정). TODO: 실측 — 실제 간 거리를 재서 SEC 를 맞춘다
PARK_FORWARD_SPEED = 0.1
PARK_FORWARD_SEC = 0.66 / PARK_FORWARD_SPEED
PARK_STRAFE_Y = -0.2           # 음수 = 오른쪽. 원본 park_action: y=-0.2 로 0.38/0.2 초
PARK_STRAFE_SEC = 0.44 / 0.2   # 2026-11-10 3차: 38cm → 44cm

# ===== 조종 기록 (drive_recorder.py, launch record:=true) =====
# 사람이 조종기로 운전하는 동안 카메라 사진 + 차선 위치 + yolov5 상자 + 조종 명령을 파일로 남긴다.
# 모터 명령은 보내지 않는다 (관찰만). 기록을 보고 기준값(차선 목표, 정지 위치, 주차 위치 등)을 정한다.
REC_DIR = '/shared/team_ws/recordings'   # 컨테이너 경로 = Pi 본체 ~/docker/shared/team_ws/recordings (저장소 밖)
REC_HZ = 3.0                   # 사진 저장 간격 (초당). 640x480 JPEG 약 50KB → 10분 약 90MB
REC_JPEG_QUALITY = 80
REC_MAX_FRAMES = 6000          # 이만큼 저장하면 사진 저장만 멈춤 (3Hz 로 약 33분). 디스크 보호
REC_CMD_MIN_DT = 0.05          # 조종 명령 기록 최소 간격 (초). 조종기가 아주 빠르게 보내도 파일이 커지지 않게
# 손으로 차를 내려놓고 찍기 (snap_key.py 스페이스바 → drive_recorder 가 그 순간을 snaps/ 에 저장)
SNAP_DET_WINDOW_SEC = 1.5      # 찍은 순간 기준 이 시간 안에 들어온 yolov5 상자를 같이 남김 (인식 약 3Hz)
SNAP_LABELS = {                # snap_key 숫자 키 → 장면 이름 (파일 이름에 들어감)
    '1': 'lane',               # 길 가운데 (차선 목표 위치)
    '2': 'curve',              # 오른쪽 커브 꺾기 시작할 자리
    '3': 'crosswalk',          # 횡단보도 앞 멈출 자리
    '4': 'red',                # 빨간불 앞 멈출 자리
    '5': 'green',              # 초록불 보이는 자리
    '6': 'park_start',         # 주차 표지판 보고 주차 시작할 자리
    '7': 'park_end',           # 주차 칸 안 최종 자리
    '8': 'other',
}

# ===== [시험용] 원본 yolov5 → /car/* 브리지 (sign_bridge_test.py) =====
# D의 인식 노드가 나오기 전 원본 표지판 모델 성능을 보려는 임시 값. 상자 좌표는 카메라 640x480 기준.
# 값은 로그의 '[인식] ... area= center=' 줄을 보고 정한다: 표지판을 '여기서 반응해야 한다' 싶은 거리에 두고 읽은 값.
SB_DETECT_TOPIC = '/yolov5_ros2/object_detect'   # 원본 self_driving.py 가 쓰던 토픽
SB_YOLO_START_SRV = '/yolov5/start'              # 원본이 시작할 때 부르던 서비스. TODO: 실기 확인 필요
# 2026-11-09: 성완님 yolo_bridge_node(feature/D-car-vision 4d623ac)의 실기 기준을 가져옴
#   이전 값: 넓이 기준(표지판 3000, 주차 2000, 신호등 500), 횡단보도 중심 y 150 → 우회전 표지판을 한 번도 못 보냄
SB_IMAGE_HEIGHT = 480          # 메시지에 사진 높이가 없을 때 쓰는 값 (카메라 640x480)
SB_IMAGE_WIDTH = 640
SB_MIN_SCORE_BY_CLASS = {      # 이보다 점수가 낮으면 무시 (성완님 11-09 실기: 표지판 모서리 빨간 표시를 red 0.25~0.41 로 봄)
    'go': 0.6, 'right': 0.6, 'park': 0.7,
    'red': 0.6, 'green': 0.6,
    'crosswalk': 0.45,         # TODO: 실기 확인 필요
}
SB_MIN_SCORE = 0.45            # 위 표에 없는 클래스 + 결과 영상에서 얇은 상자로 그리는 기준
# 상자 높이가 사진 높이의 이 비율 이상이면 '가까움'. 로그 '[인식]' 줄의 h= 값을 반응해야 할 위치에서 읽어 정한다
# 2026-11-09 저녁 실기: 교차로 앞 횡단보도 ✅, 우회전 표지판 회전·점멸 ✅,
#   주차 ❌ (인식 위치·크기 기준 조정 필요, 어떻게 틀렸는지 확인 중), 신호등 ❌ (인식되면 잘 멈추지만 가까워지면 카메라 화면 밖으로 나감)
SB_MIN_BOX_HEIGHT = {
    'go': 0.08, 'right': 0.08,
    'park': 0.08,              # TODO: 실측 — 주차를 시작해야 할 위치에서 h= 읽기
    # 신호등: 0.05 → 0.03. 가까워지면 화면 밖으로 나가서 '가까움'이 되기 전에 사라졌음 → 더 멀리서 멈추게.
    # 서 있는 자리에서도 신호등이 화면에 남아야 초록을 보고 출발할 수 있다. TODO: 실측 — 멈춰야 할 위치에서 h= 읽기
    'red': 0.03,
    'green': 0.02,             # 초록은 서 있을 때(신호 기다릴 때)만 쓰이므로 작아도 받음. 0.05 → 0.02
}
# 화면 위치 조건 (로그 '[인식]' 줄의 x= 값 = 상자 중심 가로 위치, 0 왼쪽 ~ 1 오른쪽)
# 신호등은 차 오른쪽에 있을 때만 받음. 2026-11-10 실기: 우회전 표지판에서 도는 동안 화면 가운데·왼쪽에 들어온 신호등에 반응함
# TODO: 실측 — 멈춰야 할 신호등을 볼 때의 x= 보다 조금 작게
# 빨간불에만 적용 (초록은 위치 상관없이 받아야 서 있다가 출발 가능. sign_bridge_test.in_zone)
SB_TRAFFIC_MIN_X = 0.5
# 주차 표지판은 이 위치·크기 안에 있을 때만 PARKING. 2026-11-10 실기: 멀리 있어도 PARKING 을 보낸 적 있음
# 주차를 시작하고 싶은 자리에 차를 두고 로그의 park(h= x=) 값을 읽어 범위를 정한다. TODO: 실측
# 2026-11-10 2차: 원하는 주차 시작 위치에서 x ≈ 0.78~0.8 (사용자 관찰, 자료 더 모으는 중) → (0.72, 0.86)
#   높이 0.08 → 0.05: 표지판이 오른쪽 끝으로 빠져나가기 전에 0.08 이 안 돼 PARKING 이 안 나간 것으로 보임 (화면 캡처: 멀리서 x≈0.91, h≈0.05)
#   위치 범위를 걸었으므로 높이는 낮춰도 멀리서 잡히는 일은 위치로 거른다. TODO: 실측 (로그 park x= h=)
# 2026-11-10 3차: 위쪽 0.86 → 0.90. 주차 시작 자리 사진 x 가 0.86 에 걸려서 (0.82~0.86, 처음 묶음은 0.88·0.93 도 있음)
SB_PARK_X_RANGE = (0.72, 0.90)
SB_PARK_H_RANGE = (0.05, 1.0)  # 최소는 위 SB_MIN_BOX_HEIGHT['park'] 대신 이 값을 씀. 멀리서 잡히면 최소 ↑
SB_CROSSWALK_NEAR_Y = 0.55    # 횡단보도 상자 아래 끝이 사진 높이의 이 비율보다 아래면 '가까움'. TODO: 실기 확인 필요
SB_CONFIRM = 3                 # 가까움이 연속 이만큼 잡혀야 보냄 (인식 약 3Hz → 약 1초)
# 클래스별 연속 횟수 (없으면 SB_CONFIRM). 2026-11-10 영상(10:30): 빨간불을 처음 본 뒤 3번 채우는 1~2초 동안
#   차가 앞으로 가며 왼쪽으로 틀어 신호등이 화면 밖으로 나간 뒤에 섰음 → 신호등은 2번 (위치 조건 x ≥ 0.5 가 오인식을 거름)
SB_CONFIRM_BY_CLASS = {'red': 2, 'green': 2}
# yolov5 는 물체마다 메시지를 따로 보내므로 '연속'은 메시지 순서가 아니라 시간으로 판단:
# 같은 클래스가 이 시간 넘게 안 잡히면 연속이 끊긴 것
SB_STREAK_GAP_SEC = 0.8
SB_COOLDOWN_SEC = 5.0          # 같은 표지판·횡단보도를 다시 보내기까지 기다리는 시간
# 교차로 앞 횡단보도 구분 (규정 6): 교차로 앞에서는 횡단보도 두 개(앞 + 건너편)가 한 화면에 같이 보임
# False 로 하면 성완님 노드와 같음 (가까운 횡단보도마다 보냄)
SB_CROSSWALK_REQUIRE_PAIR = True
SB_PAIR_WINDOW_SEC = 0.5       # 이 시간 안에 받은 횡단보도들을 '같은 화면'으로 봄
SB_PAIR_MIN_DY = 60            # 두 횡단보도 상자 중심 y 가 이만큼(px) 떨어져야 '두 개'. TODO: 실측
SB_PAIR_MEMORY_SEC = 4.0       # '두 개 보임' 후 이 시간 안에 가까운 횡단보도가 오면 정지. TODO: 실측
SB_CROSSWALK_CLEAR_SEC = 3.0   # 보낸 뒤 횡단보도가 이 시간 동안 안 보이면 교차로를 다 지난 것. TODO: 실측
SB_CROSSWALK_PASS_MAX_SEC = 25.0
