#!/usr/bin/env python3
"""자동차 주행 + 전체 순서 상태 관리 노드 (C 담당).

원본 self_driving.py 를 대신한다. 원본과 같이 켜면 /controller/cmd_vel 이 충돌하므로
실행 전 ~/.stop_ros.sh 로 자동 실행 앱을 끈다.

상태 흐름
  WAIT_START --(보드 버튼 KEY1 또는 /start_switch)--> START_CHECK(제자리에서 신호등 확인, START_CHECK_SEC)
        --(빨간불)--> TRAFFIC_STOP --(초록불)--> DRIVE   /  --(빨간불 없음)--> DRIVE
        (2026-11-11 10:03: 빨간불을 보고도 차선을 따라 다가가다 신호등이 화면 밖으로 나가 영영 TRAFFIC_STOP → 출발 자리에서 바로 섬)
        (차선 추종은 DRIVE 에 들어갈 때부터: 출발 직후 왼쪽 선만 잡기·천천히 직진도 그때 시작)
  DRIVE --(/arm/stop_request)--> LOADING --(/arm/load_result 또는 90초)--> DRIVE
  DRIVE --(/car/crosswalk True)--> CROSSWALK_APPROACH --(횡단보도 상자 아래 끝 b ≥ CROSSWALK_STOP_B 뒤 CROSSWALK_STOP_EXTRA_M 더, 또는 거리 상한)--> CROSSWALK_STOP --(정지 시간 후)--> DRIVE
        (어느 횡단보도에서 설지는 인식 쪽이 정해서 보냄. 정지 후 CROSSWALK_COOLDOWN_SEC 동안은 무시)
        (바로 앞·건너편 횡단보도가 함께 보인 적 없이 거리 상한에 닿으면 서지 않고 DRIVE 로)
  DRIVE --(차선이 LANE_TURN_RIGHT_X 넘게 오른쪽, LANE_RIGHT_TURN·RIGHT_CURVE_SPIN 일 때만)--> MANEUVER(직진 → 제자리 90° 우회전) --> DRIVE
        (2026-11-10 밤부터 LANE_RIGHT_TURN = False: 우회전은 아래 바닥 화살표·우회전 표지판 두 경우에만)
  DRIVE --(/car/traffic RED)--> CROSSWALK_APPROACH --(b ≥ CROSSWALK_RED_STOP_B)--> TRAFFIC_STOP --(GREEN)--> DRIVE
        (이미 그보다 가까우면 바로 TRAFFIC_STOP)
  DRIVE --(/car/arrow RIGHT)--> 오른쪽 노란 LED 점멸 + 차선 추종으로 회전, ARROW_LED_M 뒤 끔 (ARROW_MANEUVER = False, 2026-11-11)
        (ARROW_MANEUVER = True 면 예전처럼 MANEUVER(ARROW_LEAD_M 직진해 화살표 위로 → 제자리 45°) --> DRIVE)
  /car/sign RIGHT (DRIVE·횡단보도 다가가기·정지·신호 대기 중) → 기억 → 횡단보도(신호) 정지가 끝나 출발할 때
        MANEUVER(RIGHT_SIGN_AFTER_STOP_M 67cm 직진 → 제자리 SIGN_SPIN_ANGLE 87°) --> DRIVE   (2026-11-11 사용자 결정)
        (기억한 뒤 횡단보도 다가가기 없이 SIGN_LEAD_M 만큼 가면 예전처럼 그 자리에서 90°)
  신호등: yolov5 /car/traffic + 카메라 사진의 불빛 색 검출(traffic_light_color, 2026-11-11). 빨간 불빛을 사진에서 보면 RED 와 같게,
        yolov5 RED 는 사진에 빨간 불빛이 있을 때만 믿음 (벽 오인식), 빨간 불빛이 보이는 동안 GREEN 무시
  DRIVE --(/car/sign STRAIGHT)--> MANEUVER(STRAIGHT_THROUGH_M 직진) --> DRIVE
        (우회전 표지판으로 돈 뒤 AFTER_RIGHT_NO_LEFT_M 거리 동안은 왼쪽으로 꺾지 않음)
  DRIVE --(우회전 표지판 뒤 park 점수 ≥ 0.2, 또는 /car/sign PARKING)--> PARK_APPROACH(횡단보도와 수직이 되게 맞추며 직진,
        표지판이 오른쪽에 충분히 커지면(사진 1 자리) → 50cm 직진)
        --> PARK_STRAFE(오른쪽 옆이동, park 상자가 화면 왼쪽(사진 2 자리) 또는 상한 거리면 정지) --> PARKED (/led_cmd PARKED)
        (둘 다 차선·다른 표지판·횡단보도·신호등을 무시)

안전 규칙
- 제어 타이머가 매 주기 반드시 속도를 publish 한다 (원본은 차선을 놓치면 publish 를 안 해서 계속 달렸음)
- 차선을 LANE_LOST_GRACE_SEC 이상 놓치면 정지 (규정 1)
- 영상이 늦게 와도 IMAGE_TIMEOUT_SEC 까지는 마지막 명령으로 계속 간다 (yolov5 부하로 멈춤↔출발 반복 방지)
- 같은 카메라 프레임은 한 번만 처리한다 (제어 20Hz > 카메라 15fps, 늦을 때 CPU 낭비 방지)
- Ctrl+C 시 정지 명령을 보내고 끝낸다 (CLAUDE.md 11-4)
- LED 는 직접 켜지 않는다. /led_cmd 로만 요청한다 (녹/적은 D 노드가 속도를 보고 자동 처리)
"""
import os
import signal
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from ros_robot_controller_msgs.msg import ButtonState
try:
    from ros_robot_controller_msgs.msg import MotorsState   # 바퀴 명령 (보드 진단용, 형식 추정)
except ImportError:
    MotorsState = None
try:
    from ros_robot_controller_msgs.msg import MotorState    # 바퀴 하나 (종료할 때 보드에 직접 정지 명령)
except ImportError:
    MotorState = None
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Empty, String, UInt16

from car_control import config as C
from car_control.lane_detector import LaneDetector
from car_control.motion import Odometry, Step, ramp, step_command
from car_control.pid import PID
from car_control.crosswalk_angle import measure as measure_crosswalk_angle
from car_control.park_line import bottom_band
from car_control.traffic_light_color import find_lamp
from car_control.topics import SOURCE as TOPICS_SOURCE
from car_control.topics import T

try:
    # 결과 영상에 yolov5 인식 상자를 그리기 위한 Hiwonder 원본 메시지 (화면 표시에만 씀, 없으면 상자 안 그림)
    from interfaces.msg import ObjectsInfo
except ImportError:
    ObjectsInfo = None

WAIT_START = 'WAIT_START'
START_CHECK = 'START_CHECK'   # KEY1 직후: 서서 신호등부터 확인 (빨간불이면 바로 TRAFFIC_STOP, 아니면 DRIVE)
DRIVE = 'DRIVE'
LOADING = 'LOADING'
CROSSWALK_APPROACH = 'CROSSWALK_APPROACH'
CROSSWALK_STOP = 'CROSSWALK_STOP'
TRAFFIC_STOP = 'TRAFFIC_STOP'
SIGN_STOP = 'SIGN_STOP'
MANEUVER = 'MANEUVER'
PARK_APPROACH = 'PARK_APPROACH'
PARK_STRAFE = 'PARK_STRAFE'
SIGN_ALIGN = 'SIGN_ALIGN'     # 우회전 표지판 회전 직후 횡단보도 줄로 제자리 방향 맞추기 (2026-11-16)
PARK_LINE = 'PARK_LINE'       # 옆이동 뒤 노란 테두리 높이로 앞뒤만 마저 맞춤 (2026-11-16)
PARKED = 'PARKED'

SIGN_COOLDOWN_SEC = 3.0  # 같은 표지판을 연속으로 받아도 한 번만 반응. TODO: 실측
OVERLAY_PARK_LINE = (0, 255, 255)  # 결과 영상: 주차 표지판 목표 위치 세로선 (RGB)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class DriveNode(Node):
    def __init__(self):
        super().__init__('car_drive')
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # ----- publishers -----
        self.cmd_pub = self.create_publisher(Twist, C.CMD_VEL_TOPIC, 1)
        self.stopped_pub = self.create_publisher(Bool, T['TOPIC_CAR_STOPPED'], reliable)
        self.ack_pub = self.create_publisher(String, T['TOPIC_LOAD_ACK'], reliable)
        self.led_pub = self.create_publisher(String, T['TOPIC_LED_CMD'], 10)
        self.reception_pub = self.create_publisher(Bool, C.ENABLE_RECEPTION_TOPIC, 1)
        self.result_pub = self.create_publisher(Image, C.RESULT_IMAGE_TOPIC, 1)

        # ----- subscribers -----
        self.create_subscription(Image, C.CAMERA_TOPIC, self.on_image, 1)
        self.create_subscription(ButtonState, C.BUTTON_TOPIC, self.on_button, 10)
        self.create_subscription(Empty, T['TOPIC_START_SWITCH'], lambda _: self.request_start('start_switch'), 10)
        self.create_subscription(Empty, T['TOPIC_STOP_REQUEST'], self.on_stop_request, reliable)
        self.create_subscription(String, T['TOPIC_LOAD_RESULT'], self.on_load_result, reliable)
        self.create_subscription(Bool, T['TOPIC_CROSSWALK'], self.on_crosswalk, 10)
        self.create_subscription(String, T['TOPIC_TRAFFIC'], self.on_traffic, 10)
        self.create_subscription(String, T['TOPIC_SIGN'], self.on_sign, 10)
        self.create_subscription(String, T['TOPIC_ARROW'], self.on_arrow, 10)
        self.create_subscription(UInt16, C.BATTERY_TOPIC, self.on_battery, 1)
        # 보드 진단: odom_publisher → 보드로 가는 바퀴 명령을 들음 (2026-11-16 'DRIVE 인데 안 움직임')
        self.motor_last_t = -1e9          # 바퀴 명령을 마지막으로 받은 시각
        self.motor_last_max = 0.0         # 그 명령의 바퀴 회전 크기 최댓값 (rps)
        self.motor_count = 0              # 받은 개수 (1초마다 몇 개 오는지)
        self.forward_since = None         # 앞으로 가라는 명령이 이어진 시작 시각
        self.board_log_t = 0.0
        self.motor_stop_pub = None
        if MotorsState is not None:
            self.create_subscription(MotorsState, C.MOTOR_TOPIC, self.on_motor, 10)
            if MotorState is not None:
                # 2026-11-16 밤: Ctrl+C 로 끄면 odom_publisher 가 먼저 꺼져 cmd_vel 정지 명령이 바퀴까지 안 가고
                #   보드가 마지막 바퀴 명령으로 계속 굴러감 → 끌 때 보드(set_motor)에도 직접 '바퀴 0' 을 보냄
                self.motor_stop_pub = self.create_publisher(MotorsState, C.MOTOR_TOPIC, 10)
            self.get_logger().info(f'[보드 진단] 켜짐: {C.MOTOR_TOPIC} 바퀴 명령을 들음')
        else:
            self.get_logger().warn('[보드 진단] 꺼짐: MotorsState 메시지를 불러오지 못함 (형식 확인: ros2 topic info '
                                   f'{C.MOTOR_TOPIC})')
        self.battery_mv = None
        self.battery_time = 0.0
        self.detections = []              # [(받은 시각, class_name, score, box)] 결과 영상 표시용
        self.park_seek = False            # 우회전 표지판으로 돈 뒤: 화면 어디서든 주차 표지판을 찾아 그쪽으로 (PARK_SEEK_AFTER_RIGHT)
        self.park_seek_hits = 0           # 연속으로 본 인식 프레임 수
        self.park_seek_t = -1e9           # 마지막으로 센 인식 프레임 시각
        # 간 거리·돈 각도 (publish_cmd 에서 기울기 제한한 명령으로 셈, motion.Odometry). odom_m = 앞으로 간 거리 합
        self.odom = Odometry(C.ODOM_LINEAR_SCALE, C.ODOM_SIDE_SCALE, C.ODOM_ANGULAR_SCALE)
        self.cmd_prev = (0.0, 0.0, 0.0)   # 마지막으로 보낸 (앞, 옆, 회전) 명령 (가속·감속 기울기 계산)
        self.last_pub_t = None
        self.state_since_m = 0.0          # 지금 상태에 들어올 때의 odom_m (상태 안에서 간 거리)
        self.preslow_until_m = -1.0       # 교차로 앞 미리 감속을 이 거리까지 유지
        self.sign_preslow_until_m = -1.0   # 표지판 미리 감속을 이 거리까지 유지 (SIGN_PRESLOW, 2026-11-17)
        self.arrow_preslow_until_m = -1.0  # 바닥 화살표 미리 감속을 이 거리까지 유지 (ARROW_PRESLOW)
        self.last_lane_m = 0.0            # 차선을 마지막으로 찾은 때의 odom_m (놓친 채 간 거리)
        self.park_seen_m = 0.0            # park_seen 을 받은 때의 odom_m (오른쪽 끝에서 안 보인 채 간 거리)
        self.park_strafe_start = 0.0      # 옆이동 시작 때의 odom.side_m
        self.park_start_odom = 0.0        # PARK_APPROACH 시작(또는 도착) 때의 odom_m
        self.park_near = False            # PARK_APPROACH: 표지판 도착 자리를 지나 45cm 더 가는 중
        self.park_seen = None             # (시각, x, h) PARK_APPROACH 중 마지막으로 본 가장 큰 park 상자
        self.park_strafe_seen = None      # (시각, x) PARK_STRAFE 중 마지막으로 본 가까운 park 상자
        self.park_align_image = None      # 횡단보도 각도를 마지막으로 잰 카메라 프레임 (같은 프레임 두 번 안 잼)
        self.park_align = None            # (시각, 평균 낸 기운 각도 deg, 이번 프레임 측정 결과) PARK_ALIGN_CROSSWALK
        self.last_light_seen = 0.0       # red/green 상자를 마지막으로 받은 시각 (신호 대기 중 신호등이 화면에 있는지)
        self.traffic_backed = 0.0         # 이번 신호 대기에서 뒤로 간 시간 합
        self.viewed_image = None          # 서 있을 때 결과 영상으로 마지막에 보낸 프레임
        if ObjectsInfo is not None:
            self.create_subscription(ObjectsInfo, C.SB_DETECT_TOPIC, self.on_detections, 10)

        # ----- lane -----
        self.bridge = CvBridge()
        self.lane = LaneDetector(C.LANE_COLOR, C.LAB_CONFIG_PATH,
                                 max_jump=C.LANE_MAX_JUMP_PX, reset_frames=C.LANE_TRACK_RESET_FRAMES,
                                 roi_x_max=C.LANE_ROI_X_MAX,
                                 glare_hsv=C.LANE_GLARE_HSV if C.LANE_GLARE_FALLBACK else None,
                                 strict_max_x=C.LANE_START_MAX_X)
        self.drive_start_t = None         # 출발한 시각 (출발 직후 선을 아직 못 잡았을 때 천천히 직진)
        self.drive_start_odom = None      # 출발한 자리의 odom_m (출발 구간 노란 선 목표 LANE_START_SETPOINT_X)
        self.lane_found_since_start = False
        self.start_lane_pending = False   # KEY1 뒤 아직 DRIVE 에 안 들어감 (들어갈 때 차선 추종 준비)
        self.last_cmd_check = 0.0         # /controller/cmd_vel 발행자 검사 시각
        self.cmd_conflict = []            # 우리 말고 같은 토픽에 모터 명령을 보내는 노드 이름
        self.arm_seen = None              # 로봇팔(/arm/stop_request 보내는 쪽)이 보이는지 (check_arm_link)
        # 출발 자리 신호 대기 (2026-11-16 1단계 주행: 신호등 뒤 첫 횡단보도를 지나침)
        self.light_stop_at_start = False  # 지금 신호 대기가 출발 자리(START_CHECK)에서 시작됐는지 (횡단보도 앞이 아님)
        self.crosswalk_after_light = False  # 출발 확인·출발 자리 신호 대기 중 받은 횡단보도 신호 → 출발하면 다가가 섬
        self.last_green_time = -1e9       # 마지막으로 초록불에 출발한 시각
        self.departed = False             # 출발 자리를 떠났는지 (TRAFFIC_AFTER_START = False 면 그 뒤 신호등 무시)
        self.crosswalk_stops = 0          # 횡단보도 정지 횟수 (상차 구간 판단, in_load_zone)
        self.arm_listen = not C.ARM_LISTEN_AFTER_GO   # 로봇팔 정지 요청을 받기 시작했는지 (첫 직진 표지판 뒤)
        self.turn_right_count = 0         # lane_x > LANE_TURN_RIGHT_X 연속 프레임 수
        self.curve_hold_count = 0         # lane_x > 목표 + RIGHT_CURVE_HOLD_MARGIN 연속 프레임 수 (커브 앞 직진 구간)
        self.lane_lost = False            # 마지막으로 처리한 프레임에서 차선을 못 찾았는지
        self.pid = PID(C.PID_KP, C.PID_KI, C.PID_KD, setpoint=C.LANE_SETPOINT_X)
        self.latest_image = None
        self.latest_image_time = 0.0
        self.processed_image = None       # 마지막으로 처리한 프레임 (같은 프레임 두 번 처리 안 함)
        self.last_follow_twist = Twist()
        self.last_lane_twist = Twist()
        self.last_lane_time = 0.0
        # 차선 놓침 되찾기 (2026-11-17, C.LOST_RECOVER)
        self.lost_rec = None              # 되찾는 중이면 {'phase': 'back'|'spin'|'done', ...}, 아니면 None
        self.lost_rec_count = 0           # 이어서 되찾기를 한 횟수 (LOST_RECOVER_MAX)
        self.lost_rec_end_m = -1e9        # 마지막으로 되찾은 때의 odom_m
        self.last_seen_x = float(C.LANE_SETPOINT_X)   # 마지막으로 찾은 선 위치 (어느 쪽으로 돌며 찾을지)
        self.parent_pid = os.getppid()    # launch 가 죽어 고아가 되면 스스로 정지·종료 (2026-11-17)

        # ----- state -----
        self.state = WAIT_START
        self.state_since = time.monotonic()
        self.loaded_done = False          # 상차는 한 번만
        # 상차 없이 상차 구역을 지나쳤음 (로봇팔이 정지 요청을 안 보냄). 2026-11-17 15:49 주행: 로봇팔이 꺼진 채 끝까지
        #   상차 구간(왼쪽 선 가까이 목표 125, 0.45)으로 달려 3번째 바닥 우회전 교차로에서 왼쪽 선을 따라 표지판 쪽으로 꺾음
        #   → 화살표가 화면 오른쪽 밖으로 나가 /car/arrow 가 안 옴 → 벽 충돌. 상차 구간 안에서 바닥 화살표를 돌면 구간 끝으로 봄
        self.load_zone_passed = False
        self.after_straight_until_m = -1.0  # 직진 표지판 동작 뒤 왼쪽 선 없으면 이 거리(odom_m)까지 직진 (AFTER_STRAIGHT_*)
        self.arrow_led_off_odom = None   # 바닥 화살표 점멸 중이면 끌 거리(odom_m), 아니면 None
        self.arrow_pending = None         # (받은 시각, 'RIGHT'|'LEFT') 상차 중 받은 바닥 화살표 (출발할 때 적용)
        self.cw_near_only_max = None      # 다가가기 중 본 가장 가까운 횡단보도 b (CROSSWALK_NEAR_ONLY_STOP)
        self.load_arrow_bs = []           # 상차 중 본 turn_right 상자 (시각, b) — 상차 뒤 직진 거리 보정 (2026-11-17)
        self.arrow_spin_start = None      # 화살표 우회전 중 선을 놓쳐 제자리에서 오른쪽으로 찾기 시작한 때의 yaw
        self.arrow_spin_used = 0.0        # 이번 화살표 우회전에서 찾기로 돈 각도 합 (ARROW_LOST_SPIN_TOTAL)
        self.arrow_settle = 0             # 화살표 우회전 중 노란 선이 목표 근처에 연속으로 들어온 프레임 수
        self.arrow_start_m = 0.0          # 화살표 모드 시작 거리 (ARROW_LED_MAX_M)
        self.arrow_yaw0 = 0.0             # 화살표 모드 시작 때 yaw (ARROW_MAX_TURN)
        self.arrow_cap_hit = False        # 화살표 우회전이 회전 상한에 닿았는지
        self.right_raw_times = []         # yolov5 right 상자를 본 시각들 (브리지 확정이 안 올 때 예비 판단)
        self.right_sign_done = False      # 우회전 표지판 동작을 이미 했는지
        self.park_total_start_odom = 0.0  # 주차 다가가기를 시작한 자리 (PARK_TOTAL_M 계산)
        self.stopped_sent_at = 0.0
        self.crosswalk_ignore_until_m = -1.0   # 이 거리(odom_m)까지 횡단보도 신호 무시 (정지 뒤 출발, CROSSWALK_COOLDOWN_M)
        self.crosswalk_boxes = []         # (받은 시각, 아래 끝 b) 횡단보도 정지 위치 판단용
        self.crosswalk_near_seen = False  # CROSSWALK_APPROACH 중 바로 앞·건너편 횡단보도가 함께 보였는지 (crosswalk_pair_seen)
        self.crosswalk_creep_end = None   # 건너편 기준에 닿은 뒤 CROSSWALK_STOP_EXTRA_M 더 가는 중이면 끝 거리(odom_m)
        self.last_traffic = None
        self.last_red_time = -1e9
        self.sign_last_time = {}
        self.maneuver_steps = []          # [motion.Step, ...] 목표 거리·각도에 닿으면 다음 단계
        self.maneuver_after = DRIVE
        self.maneuver_kind = None         # 'STRAIGHT' = 직진 표지판 동작 (횡단보도 신호를 기억함)
        self.crosswalk_pending = False    # 직진 표지판 동작 중 받은 횡단보도 신호 → 끝나면 CROSSWALK_APPROACH
        self.maneuver_led_off = False
        self.maneuver_no_left_m = 0.0     # 이 동작이 끝난 뒤 왼쪽으로 안 꺾을 거리
        self.no_left_until_m = -1.0       # 이 거리(odom_m)까지 왼쪽 조향 제한 (우회전 표지판 뒤)
        # 차선 커브 깜빡이 (규정 7 확장: 노란 선이 굽어 꺾을 때도 그 방향 노랑 점멸)
        self.curve_led = None             # 지금 켠 방향: None / 'LEFT' / 'RIGHT'
        self.curve_want = None            # 지금 조향이 원하는 방향
        self.curve_want_since = 0.0
        self.last_reception_sent = 0.0
        self.node_start_time = time.monotonic()
        # 신호등 불빛 색 검출 (traffic_light_color, 2026-11-11: yolov5 가 실제 빨간불을 못 잡음)
        self.lamp_image = None            # 마지막으로 색 검출한 프레임
        self.lamp_hits = {'red': 0, 'green': 0}
        self.lamp_seen = {'red': -1e9, 'green': -1e9}   # 확정된 마지막 시각
        self.lamp_last = {'red': None, 'green': None}   # (x, y, 지름) 결과 영상 표시용
        # 우회전 표지판을 받고 아직 돌지 않음 (2026-11-11: 횡단보도에 다가가는·서 있는 중에 받아 무시됐음)
        self.right_sign_pending = None    # None 또는 받은 시각
        self.right_sign_pending_m = 0.0   # 받은 때의 odom_m (SIGN_LEAD_M 거리 재기)
        self.right_sign_stopped = False   # 받은 뒤 횡단보도·신호에서 섰는지 (로그용)
        self.right_sign_cw = False        # 받은 뒤 횡단보도 다가가기가 시작됐는지 (안 됐으면 SIGN_LEAD_M 거리 뒤 예전처럼 돎)
        self.last_stop_end_m = -1e9       # 마지막으로 횡단보도·신호 정지가 끝나 출발한 때의 odom_m

        self.timer = self.create_timer(1.0 / C.CONTROL_HZ, self.on_timer)

        if TOPICS_SOURCE is None:
            self.get_logger().warn('team_interfaces/topics.py 를 찾지 못해 CLAUDE.md 4절 기본값을 씁니다')
        else:
            self.get_logger().info(f'topics: {TOPICS_SOURCE}')
        self.get_logger().info('대기 중: 출발 스위치(KEY1)를 누르면 출발합니다')

    # ================= 상태 전환 =================
    def set_state(self, new_state):
        if new_state != self.state:
            if self.state == DRIVE:
                self.clear_curve_led()    # 차선 주행을 벗어나면 커브 깜빡이 끔
            self.get_logger().info(f'{self.state} -> {new_state}')
            if new_state == CROSSWALK_STOP:
                self.crosswalk_stops += 1
                if (C.ARM_LISTEN_AFTER_CROSSWALKS > 0 and not self.arm_listen
                        and self.crosswalk_stops >= C.ARM_LISTEN_AFTER_CROSSWALKS):
                    self.enable_arm_listen(f'(직진 표지판 못 봄) 횡단보도 정지 {self.crosswalk_stops}번째')
                if C.LANE_LOAD_SETPOINT_X > 0 and not self.loaded_done and self.crosswalk_stops == C.LOAD_ZONE_AFTER_CROSSWALKS:
                    self.get_logger().warn(f'횡단보도 정지 {self.crosswalk_stops}번째 → 상차 구간: 노란 선 목표 '
                                           f'{C.LANE_LOAD_SETPOINT_X} (왼쪽 선 가까이)')
            if new_state == TRAFFIC_STOP:
                self.traffic_backed = 0.0
                self.light_stop_at_start = self.state == START_CHECK
            if new_state == CROSSWALK_APPROACH:
                self.crosswalk_near_seen = False
                self.crosswalk_creep_end = None
                # 다가가기 시작 무렵(CROSSWALK_B_KEEP_SEC 안) 본 가장 가까운 횡단보도 b (CROSSWALK_NEAR_ONLY_STOP, 2026-11-17)
                self.cw_near_only_max = self.crosswalk_b(time.monotonic())
            if new_state == DRIVE and self.start_lane_pending:
                # 출발 뒤 처음 달리기 시작 (바로, 또는 출발 자리 빨간불 → 초록 뒤)
                # 출발 직후에는 화면 왼쪽 선만 새로 잡음 (길 가운데에서 출발하면 오른쪽 노란 선을 잡던 문제, 2026-11-11)
                self.start_lane_pending = False
                self.lane.reset(strict_frames=C.LANE_START_STRICT_FRAMES)
                self.drive_start_t = time.monotonic()
                self.drive_start_odom = self.odom_m
                self.lane_found_since_start = False
            if self.right_sign_pending is not None and new_state in (CROSSWALK_APPROACH, CROSSWALK_STOP, TRAFFIC_STOP):
                self.right_sign_cw = True
                self.right_sign_stopped = self.right_sign_stopped or new_state != CROSSWALK_APPROACH
            self.lost_rec = None          # 되찾기는 DRIVE 안에서만. 상태가 바뀌면 처음부터
            self.state = new_state
            self.state_since = time.monotonic()
            self.state_since_m = self.odom_m

    def elapsed(self):
        return time.monotonic() - self.state_since

    @property
    def odom_m(self):
        """지금까지 앞으로 간 거리 (m). 보낸 명령으로 센 추정값 (motion.Odometry)."""
        return self.odom.forward_m

    def moved_in_state(self):
        """지금 상태에 들어온 뒤 앞으로 간 거리 (m)."""
        return self.odom_m - self.state_since_m

    def no_left_active(self):
        return self.odom_m < self.no_left_until_m

    def crosswalk_ignored(self):
        return self.odom_m < self.crosswalk_ignore_until_m

    def start_crosswalk_cooldown(self):
        self.crosswalk_ignore_until_m = self.odom_m + C.CROSSWALK_COOLDOWN_M

    def lane_speed(self):
        """차선 따라 달리는 속도 (DRIVE). 상차 전/뒤 따로 (상차 전은 로봇팔 정지 자리 때문에 느리게)."""
        if self.arrow_led_off_odom is not None:
            return C.ARROW_TURN_SPEED     # 바닥 화살표 우회전(차선 추종) 중: 14:43 처럼 0.1 (17:24 주행: 0.2 로는 돌다 벽 앞에서 섬)
        if self.in_load_zone():
            return min(C.LANE_SPEED_BEFORE_LOAD, C.LOAD_ZONE_SPEED)   # 2026-11-16: 로봇팔이 자동차를 알아볼 수 있게
        return C.LANE_SPEED_AFTER_LOAD if self.loaded_done else C.LANE_SPEED_BEFORE_LOAD

    def steer_scale(self):
        """차선 조향(rad/s)에 곱할 값: 차선 속도 ÷ SPEED_REF. 속도가 달라도 커브 반지름이 같게 (0.1 이면 1)."""
        return self.lane_speed() / C.SPEED_REF if C.STEER_SCALE_WITH_SPEED else 1.0

    def lane_setpoint(self):
        """노란 선 목표 x: 출발 구간은 LANE_START_SETPOINT_X, 바닥 화살표 우회전 중은 LANE_ARROW_SETPOINT_X, 그 밖은 LANE_SETPOINT_X."""
        if self.drive_start_odom is not None and self.odom_m - self.drive_start_odom < C.LANE_START_SETPOINT_M:
            return C.LANE_START_SETPOINT_X
        if self.arrow_led_off_odom is not None:
            return C.LANE_ARROW_SETPOINT_X
        if self.in_load_zone():
            return C.LANE_LOAD_SETPOINT_X
        return C.LANE_SETPOINT_X

    def arrow_turned(self):
        """화살표 모드 시작 뒤 오른쪽으로 돈 각도 (rad, 센 yaw). 화살표 모드가 아니면 0."""
        if self.arrow_led_off_odom is None:
            return 0.0
        return self.arrow_yaw0 - self.odom.yaw

    def in_load_zone(self):
        """상차 전, 횡단보도 정지를 LOAD_ZONE_AFTER_CROSSWALKS 번 한 뒤 (상차 구역 앞 → 왼쪽 노란 선에 가까이)."""
        return (C.LANE_LOAD_SETPOINT_X > 0 and not self.loaded_done and not self.load_zone_passed
                and self.crosswalk_stops >= C.LOAD_ZONE_AFTER_CROSSWALKS)

    def steer_gain(self):
        """차선 PID 게인에 곱할 값: (속도 ÷ SPEED_REF) ** STEER_GAIN_EXP. 한계(steer_scale)보다 덜 키움 (15:02 주행 흔들림)."""
        return (self.lane_speed() / C.SPEED_REF) ** C.STEER_GAIN_EXP if C.STEER_SCALE_WITH_SPEED else 1.0

    def start_maneuver(self, steps, after=DRIVE, led=None, no_left_after_m=0.0, kind=None):
        self.clear_curve_led()            # 표지판·화살표 깜빡이가 커브 깜빡이보다 우선
        if led:
            self.send_led(led)
        self.maneuver_led_off = led is not None
        self.maneuver_no_left_m = no_left_after_m
        self.maneuver_steps = list(steps)
        self.get_logger().info(f'동작 시작: {self.maneuver_steps}')
        self.maneuver_after = after
        self.maneuver_kind = kind
        if led is None and self.arrow_led_off_odom is not None:
            self.send_led('TURN OFF')     # 화살표 점멸 중 다른 동작(직진 표지판 등)이 시작되면 끔
        self.arrow_led_off_odom = None
        self.crosswalk_pending = False
        self.set_state(MANEUVER)

    def send_led(self, cmd):
        self.led_pub.publish(String(data=cmd))

    def clear_curve_led(self):
        if self.curve_led is not None:
            self.send_led('TURN OFF')
        self.curve_led = None
        self.curve_want = None

    def update_curve_led(self, twist, now):
        """차선 따라 꺾는 중이면 그 방향 깜빡이. 잠깐 흔들린 조향에는 안 켜고, 펴진 뒤 조금 있다 끈다."""
        az = twist.angular.z / self.steer_scale()   # 속도에 맞춰 키운 조향을 0.1 기준으로 되돌려 비교 (같은 커브에서 같게 켜짐)
        if twist.linear.x <= 0.0:
            want = None                   # 서 있으면 깜빡이 안 켬
        elif az <= -C.CURVE_LED_ANGULAR:
            want = 'RIGHT'
        elif az >= C.CURVE_LED_ANGULAR:
            want = 'LEFT'
        else:
            want = None
        if want != self.curve_want:
            self.curve_want = want
            self.curve_want_since = now
        held = now - self.curve_want_since
        if want == self.curve_led:
            return
        if want is not None and held >= C.CURVE_LED_ON_SEC:
            self.send_led('TURN ' + want)
            self.curve_led = want
        elif want is None and held >= C.CURVE_LED_OFF_SEC:
            self.send_led('TURN OFF')
            self.curve_led = None

    # ================= 콜백 =================
    def on_image(self, msg):
        self.latest_image = msg
        self.latest_image_time = time.monotonic()

    def on_battery(self, msg):
        self.battery_mv = msg.data
        self.battery_time = time.monotonic()

    def on_detections(self, msg):
        now = time.monotonic()
        # yolov5 는 물체마다 메시지를 따로 보내므로 덮어쓰지 않고 쌓았다가 오래된 것만 지운다
        self.detections = [d for d in self.detections if now - d[0] <= C.OVERLAY_KEEP_SEC]
        for obj in msg.objects:
            self.detections.append((now, obj.class_name, obj.score, list(obj.box)))
            if obj.class_name == 'right' and obj.score >= C.RIGHT_SIGN_RAW_MIN_SCORE:
                self.right_raw_times.append(now)    # 브리지 확정과 따로, 우회전 표지판 상자를 본 시각 (after_stop 예비 판단)
                self.right_raw_times = self.right_raw_times[-50:]
            if obj.class_name in ('red', 'green') and obj.score >= C.TRAFFIC_LIGHT_MIN_SCORE:
                self.last_light_seen = now
            if (obj.class_name == 'turn_right' and self.state == LOADING
                    and obj.score >= C.ARROW_AFTER_LOAD_MIN_SCORE):
                img_h = getattr(obj, 'height', 0) or C.SB_IMAGE_HEIGHT
                self.load_arrow_bs.append((now, float(obj.box[3]) / img_h))
                self.load_arrow_bs = [x for x in self.load_arrow_bs if now - x[0] <= C.ARROW_AFTER_LOAD_BOX_SEC]
            if obj.class_name == 'park' and self.state == PARK_STRAFE:
                self.watch_strafe_park(obj, now)
            elif obj.class_name == 'park' and self.state == PARK_APPROACH:
                self.watch_approach_park(obj, now)
            elif obj.class_name == 'park' and self.park_seek and self.state in (DRIVE, CROSSWALK_APPROACH):
                self.seek_park(obj, now)
            if obj.class_name == 'go' and obj.score >= C.ARM_LISTEN_GO_MIN_SCORE and not self.arm_listen:
                self.enable_arm_listen(f'직진 표지판 go 상자 {obj.score:.2f}')
            if (C.ARROW_PRESLOW and obj.class_name == 'turn_right' and obj.score >= C.ARROW_PRESLOW_MIN_SCORE
                    and self.state == DRIVE and self.arrow_led_off_odom is None):
                img_h = getattr(obj, 'height', 0) or C.SB_IMAGE_HEIGHT
                if float(obj.box[3]) / img_h >= C.ARROW_PRESLOW_B:
                    if self.odom_m >= self.arrow_preslow_until_m:
                        self.get_logger().info(f'바닥 화살표 보임 (점수 {obj.score:.2f}) → 미리 감속')
                    self.arrow_preslow_until_m = self.odom_m + C.ARROW_PRESLOW_HOLD_M
            if (C.SIGN_PRESLOW and obj.class_name in C.SIGN_PRESLOW_CLASSES and obj.score >= C.SIGN_PRESLOW_MIN_SCORE
                    and self.state == DRIVE):
                img_h = getattr(obj, 'height', 0) or C.SB_IMAGE_HEIGHT
                if (float(obj.box[3]) - float(obj.box[1])) / img_h >= C.SIGN_PRESLOW_MIN_H:
                    if self.odom_m >= self.sign_preslow_until_m:
                        self.get_logger().info(f'표지판 {obj.class_name} 보임 (점수 {obj.score:.2f}) → 미리 감속')
                    self.sign_preslow_until_m = self.odom_m + C.SIGN_PRESLOW_HOLD_M
            if obj.class_name == 'crosswalk' and obj.score >= C.CROSSWALK_B_MIN_SCORE:
                img_h = getattr(obj, 'height', 0) or C.SB_IMAGE_HEIGHT
                b = float(obj.box[3]) / img_h
                # 차 밑(b > CROSSWALK_B_MAX) 상자도 남긴다: '두 횡단보도가 함께 보임' 판단에 씀. 거리 판단(crosswalk_b)에서는 뺀다
                self.crosswalk_boxes.append((now, b))
        self.crosswalk_boxes = [c for c in self.crosswalk_boxes if now - c[0] <= C.CROSSWALK_B_KEEP_SEC]

    def crosswalk_b(self, now, below=None):
        """최근 받은 횡단보도 상자 중 가장 가까운(아래 끝이 가장 아래) 것의 b. below 를 주면 그보다 위 상자만. 없으면 None.
        차 밑(지나는 중) 횡단보도(b > CROSSWALK_B_MAX)는 뺀다."""
        bs = [b for t, b in self.crosswalk_boxes
              if now - t <= C.CROSSWALK_B_KEEP_SEC and b <= C.CROSSWALK_B_MAX and (below is None or b < below)]
        return max(bs) if bs else None

    def crosswalk_pair_seen(self, now):
        """바로 앞 횡단보도(b ≥ NEAR_SEEN_B)와 그보다 위 건너편 횡단보도가 지금 함께 보이는지.
        2026-11-10 저녁 주행: 바로 앞 횡단보도만 보고 '봤음'으로 친 뒤 건너편 횡단보도 앞에서 섬 → 둘이 함께 보여야 건너편 기준을 씀."""
        recent = [b for t, b in self.crosswalk_boxes if now - t <= C.CROSSWALK_B_KEEP_SEC]
        nears = [b for b in recent if b >= C.CROSSWALK_NEAR_SEEN_B]
        if not nears:
            return False
        return any(b < C.CROSSWALK_NEAR_SEEN_B and max(nears) - b >= C.CROSSWALK_PAIR_MIN_GAP for b in recent)

    def crosswalk_two_ahead(self, now):
        """주행 중 앞에 횡단보도 두 개(교차로 앞·건너편)가 함께 보이고 가까운 것이 CROSSWALK_PRESLOW_B 이상인지.
        차 밑(b > CROSSWALK_B_MAX) 상자는 뺀다 (이미 지나는 중)."""
        bs = [(t, b) for t, b in self.crosswalk_boxes if now - t <= C.CROSSWALK_B_KEEP_SEC and b <= C.CROSSWALK_B_MAX]
        # 같은 프레임(yolov5 는 물체마다 몇 ms 간격으로 따로 보냄)끼리만 비교: 다가가며 같은 횡단보도의 b 가 커진 것과 구분
        return any(abs(t1 - t2) <= 0.1 and max(b1, b2) >= C.CROSSWALK_PRESLOW_B and abs(b1 - b2) >= C.CROSSWALK_PAIR_MIN_GAP
                   for i, (t1, b1) in enumerate(bs) for t2, b2 in bs[i + 1:])

    def on_red(self, now):
        """빨간불: 횡단보도가 이미 CROSSWALK_RED_STOP_B 보다 가까우면 바로 서고, 아니면 천천히 다가가 그 자리에서 선다."""
        b = self.crosswalk_b(now)
        if self.state == CROSSWALK_STOP or (b is not None and b >= C.CROSSWALK_RED_STOP_B):
            self.set_state(TRAFFIC_STOP)
        elif self.state == DRIVE:
            self.get_logger().warn(f'빨간불 → 횡단보도 b {C.CROSSWALK_RED_STOP_B} 까지 천천히 (지금 b={b})')
            self.set_state(CROSSWALK_APPROACH)
        # CROSSWALK_APPROACH 중이면 그대로: 제어 주기에서 빨간불 기준(b)으로 선다

    @staticmethod
    def box_ratio(obj):
        """yolov5 상자 → (가운데 가로 위치, 높이) 화면 비율."""
        w = getattr(obj, 'width', 0) or C.SB_IMAGE_WIDTH
        h = getattr(obj, 'height', 0) or C.SB_IMAGE_HEIGHT
        x1, y1, x2, y2 = obj.box
        return (x1 + x2) / 2.0 / w, (y2 - y1) / h

    def watch_approach_park(self, obj, now):
        """다가가는 중: 같은 프레임에서 가장 큰(가까운) park 상자를 기억."""
        if obj.score < C.PARK_TRACK_MIN_SCORE:
            return
        xr, hr = self.box_ratio(obj)
        prev = self.park_seen
        if prev is not None and now - prev[0] <= 0.05 and prev[2] >= hr:
            return                        # 같은 프레임에 더 큰 상자가 이미 있음
        self.park_seen = (now, xr, hr)
        self.park_seen_m = self.odom_m
        self.get_logger().info(f'[주차 다가가기] park x={xr:.2f} h={hr:.3f} 점수 {obj.score:.2f}',
                               throttle_duration_sec=0.3)

    def seek_park(self, obj, now):
        """우회전 표지판 뒤: 화면 어디에 있든 park 점수가 PARK_SEEK_MIN_SCORE 이상이면(PARK_SEEK_CONFIRM 번) PARK_APPROACH.
        직진 거리는 처음 본 순간의 점수로 정하고, 그 순간부터 센다 (확인을 기다리는 동안 간 거리도 포함)."""
        xr, hr = self.box_ratio(obj)
        if obj.score < C.PARK_SEEK_MIN_SCORE or hr < C.PARK_SEEK_MIN_H:
            return
        if now - self.park_seek_t <= 0.05:
            return                        # 같은 인식 프레임의 두 번째 상자 (yolov5 는 물체마다 따로 보냄)
        self.park_seek_hits = self.park_seek_hits + 1 if now - self.park_seek_t <= 1.0 else 1
        self.park_seek_t = now
        if self.park_seek_hits < C.PARK_SEEK_CONFIRM:
            return
        self.get_logger().warn(f'우회전 뒤 주차 표지판 발견 (x={xr:.2f}, h={hr:.3f}, 점수 {obj.score:.2f}) → PARK_APPROACH')
        self.start_park_approach()
        self.park_seen = (now, xr, hr)
        self.park_seen_m = self.odom_m

    def watch_strafe_park(self, obj, now):
        """옆이동 중: 가까이(크게) 보이는 park 상자의 가로 위치를 기억 (멀리 건너편 표지판·배경은 높이로 거름)."""
        xr, hr = self.box_ratio(obj)
        if obj.score < C.PARK_STRAFE_MIN_SCORE or hr < C.PARK_STRAFE_MIN_H:
            return
        prev = self.park_strafe_seen
        if prev is not None and now - prev[0] <= 0.05 and prev[1] <= xr:
            return                        # 같은 프레임에 더 왼쪽 상자가 이미 있음
        self.park_strafe_seen = (now, xr)

    def draw_overlay(self, img, now):
        """결과 영상에 yolov5 인식 상자 + 라벨, 왼쪽 위에 주행 상태 (img 는 RGB)."""
        font = cv2.FONT_HERSHEY_SIMPLEX
        for t, name, score, box in self.detections:
            if now - t > C.OVERLAY_KEEP_SEC:
                continue
            color = C.OVERLAY_COLORS.get(name, (255, 255, 255))
            x1, y1, x2, y2 = (int(v) for v in box)
            weak = score < C.SB_MIN_SCORE   # 브리지가 무시하는 낮은 확신도는 얇게
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 1 if weak else 2)
            label = f'{name} {score:.2f}'
            (tw, th), _ = cv2.getTextSize(label, font, 0.5, 1)
            ty = max(y1, th + 4)
            cv2.rectangle(img, (x1, ty - th - 4), (x1 + tw + 4, ty), color, -1)
            cv2.putText(img, label, (x1 + 2, ty - 3), font, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
        for color, rgb in (('red', (255, 0, 0)), ('green', (0, 255, 0))):
            lamp = self.lamp_last[color]
            if lamp is not None and now - self.lamp_seen[color] <= 0.5:
                # 색 검출로 확정한 신호등 불빛 (yolov5 상자와 구분되게 원 + 'LAMP')
                cx, cy = int(lamp[0] * img.shape[1]), int(lamp[1] * img.shape[0])
                r = max(6, int(lamp[2]))
                cv2.circle(img, (cx, cy), r, rgb, 2)
                cv2.putText(img, 'LAMP', (cx - r, cy - r - 4), font, 0.5, rgb, 2, cv2.LINE_AA)
        state = self.state
        if self.state == MANEUVER and self.maneuver_after == PARKED:
            state = 'MANEUVER(PARK)'
        elif self.state == DRIVE and self.no_left_active():
            state = 'DRIVE(NO LEFT)'
        if self.right_sign_pending is not None and self.state != MANEUVER:
            state += ' +RIGHT'            # 우회전 표지판 기억 중 (횡단보도 정지 뒤 47cm → 90°)
        if self.state == DRIVE and self.in_load_zone():
            state += ' LOADZONE'          # 상차 구간: 왼쪽 노란 선 가까이
        if C.ARM_LINK_CHECK and self.arm_seen is False and not self.loaded_done:
            state += ' ARM?'              # 로봇팔이 ROS 2 로 안 보임 → 상차 정지 요청을 못 받음
        if self.cmd_conflict:
            # 다른 노드도 모터 명령을 보내는 중: 화면의 상태와 차 움직임이 다를 수 있음
            warn = f'CMD_VEL x{len(self.cmd_conflict) + 1}!'
            (ww, wh), _ = cv2.getTextSize(warn, font, 0.8, 2)
            cv2.rectangle(img, (5, 45), (15 + ww, 55 + wh), (255, 0, 0), -1)
            cv2.putText(img, warn, (10, 50 + wh), font, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        if self.state in (PARK_STRAFE, PARK_LINE):
            # park 상자 가운데가 이 세로선 왼쪽으로 가면 옆이동 정지
            tx = int(C.PARK_STRAFE_STOP_X * img.shape[1])
            cv2.line(img, (tx, 0), (tx, img.shape[0]), OVERLAY_PARK_LINE, 1)
            if C.PARK_LINE_ADJUST:
                # 앞뒤 맞추기: 목표 높이(점선 대신 얇은 선)와 잰 노란 선 높이(굵은 선)
                h = img.shape[0]
                ty = int(C.PARK_LINE_TARGET_Y * h)
                cv2.line(img, (0, ty), (img.shape[1], ty), OVERLAY_PARK_LINE, 1)
                pl = getattr(self, 'park_line', None)
                if pl is not None and pl[1] is not None:
                    cv2.line(img, (0, int(pl[1] * h)), (img.shape[1], int(pl[1] * h)), (255, 128, 0), 2)
        elif (self.state == PARK_APPROACH and C.PARK_ALIGN_CROSSWALK and self.park_align is not None
              and now - self.park_align[0] <= C.PARK_ALIGN_KEEP_SEC):
            # 주차 다가가기 방향: 찾은 횡단보도 줄무늬(점)와 그 줄(선), 기운 각도 (안 보이면 아래 표지판 목표선)
            al = self.park_align
            if al[2] is not None:
                _deg, a, y_r, _n, pts = al[2]
                for x, y in pts:
                    cv2.circle(img, (int(x), int(y)), 4, OVERLAY_PARK_LINE, -1)
                w, yc = img.shape[1], y_r * img.shape[0]
                cv2.line(img, (0, int(yc - a * w / 2)), (w, int(yc + a * w / 2)), OVERLAY_PARK_LINE, 1)
                cv2.putText(img, f'ALIGN {al[1]:+.1f}deg', (10, img.shape[0] - 12), font, 0.6,
                            OVERLAY_PARK_LINE, 2, cv2.LINE_AA)
        elif self.state == PARK_APPROACH and not self.park_near and self.park_seen is not None:
            # 주차 다가가기: 표지판을 둘 목표 가로 위치 (표지판 크기로 정함)
            tx = int(self.park_target_x(self.park_seen[2]) * img.shape[1])
            cv2.line(img, (tx, 0), (tx, img.shape[0]), OVERLAY_PARK_LINE, 1)
        if self.state == CROSSWALK_APPROACH:
            # 횡단보도 상자 아래 끝이 이 가로선에 오면 정지 (빨간불이면 위쪽 선)
            stop_b = C.CROSSWALK_RED_STOP_B if self.red_recent(now) else C.CROSSWALK_STOP_B
            sy = int(stop_b * img.shape[0])
            cv2.line(img, (0, sy), (img.shape[1], sy), (255, 255, 255), 1)
        (tw, th), base = cv2.getTextSize(state, font, 0.7, 2)
        cv2.rectangle(img, (5, 5), (15 + tw, 15 + th + base), (0, 0, 0), -1)
        cv2.putText(img, state, (10, 10 + th), font, 0.7, (255, 255, 255), 2, cv2.LINE_AA)

    def draw_battery(self, img, now):
        """결과 영상 우측 상단에 배터리 전압 표시 (img 는 RGB)."""
        if self.battery_mv is None or now - self.battery_time > C.BATTERY_STALE_SEC:
            text, color = 'BAT --', (200, 200, 200)
        else:
            text = f'BAT {self.battery_mv / 1000:.2f}V'
            if self.battery_mv >= C.BATTERY_OK_MV:
                color = (0, 255, 0)
            elif self.battery_mv >= C.BATTERY_LOW_MV:
                color = (255, 255, 0)
            else:
                color = (255, 0, 0)
        font, scale, thick = cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2
        (tw, th), base = cv2.getTextSize(text, font, scale, thick)
        x, y = img.shape[1] - tw - 10, th + 10
        cv2.rectangle(img, (x - 5, y - th - 5), (x + tw + 5, y + base + 3), (0, 0, 0), -1)
        cv2.putText(img, text, (x, y), font, scale, color, thick, cv2.LINE_AA)

    def on_button(self, msg):
        # 버튼 값의 의미를 실기에서 확인할 수 있도록 받은 메시지를 모두 남긴다
        self.get_logger().info(f'버튼 메시지 id={msg.id} state={msg.state} (state={self.state})')
        if time.monotonic() - self.node_start_time < C.BUTTON_IGNORE_SEC:
            # 실행 직후 보드가 보내는 메시지로 혼자 출발하지 않게 (규정 3)
            self.get_logger().warn('실행 직후 버튼 메시지라 무시')
            return
        if msg.id == C.START_BUTTON_ID and msg.state == C.BUTTON_PRESSED_STATE:
            self.request_start(f'button id={msg.id} state={msg.state}')

    def request_start(self, source):
        if self.state == WAIT_START:
            self.get_logger().warn(f'===== 출발 ({source}) → 먼저 신호등 확인 =====')
            # 차선 추종 준비(왼쪽 선만 잡기·천천히 직진)는 실제로 DRIVE 에 들어갈 때 (set_state)
            self.start_lane_pending = True
            self.set_state(START_CHECK)

    def enable_arm_listen(self, reason):
        """로봇팔 정지 요청 받기 시작 (첫 직진 표지판을 봤거나 안전장치)."""
        if not self.arm_listen and not self.loaded_done:
            self.get_logger().warn(f'{reason} → 이제 로봇팔 정지 요청 받음')
        self.arm_listen = True

    def on_stop_request(self, _msg):
        if not self.arm_listen:
            # 2026-11-16 사용자: 상차 구역 전에 잘못 온 정지 요청으로 서지 않게, 첫 직진 표지판을 보기 전에는 무시
            self.get_logger().warn('직진 표지판을 보기 전이라 로봇팔 정지 요청 무시', throttle_duration_sec=2.0)
            return
        if self.state in (WAIT_START, PARKED) or self.loaded_done:
            self.get_logger().warn(f'stop_request 무시 (state={self.state}, loaded_done={self.loaded_done})')
            return
        if self.state != LOADING:
            self.stopped_sent_at = 0.0
            self.set_state(LOADING)

    def on_load_result(self, msg):
        result = msg.data.strip().lower()
        if result not in ('success', 'fail'):
            self.get_logger().warn(f'알 수 없는 load_result: {msg.data!r}')
            return
        # 로봇팔은 ACK 가 올 때까지 재전송하므로 상태와 상관없이 항상 ACK
        self.ack_pub.publish(String(data=msg.data))
        if self.state == LOADING:
            self.get_logger().info(f'상차 결과 {result} → 출발')
            self.finish_loading()

    def finish_loading(self):
        self.loaded_done = True
        self.stopped_pub.publish(Bool(data=False))
        self.set_state(DRIVE)
        # 2026-11-18 (사용자 결정): 상차 뒤 우회전에서 왼쪽 황색선을 놓침 → 출발 전에 먼저 오른쪽으로 LOAD_SHIFT_M 옆이동
        shift = []
        if C.LOAD_SHIFT_M > 0:
            shift = [Step(0.0, -abs(C.LOAD_SHIFT_SPEED), 0.0, 'y', C.LOAD_SHIFT_M)]
            self.get_logger().warn(f'상차 끝 → 먼저 오른쪽으로 {C.LOAD_SHIFT_M * 100:.0f}cm 옆이동')
        pending, self.arrow_pending = self.arrow_pending, None
        if pending is not None and time.monotonic() - pending[0] <= C.ARROW_PENDING_SEC:
            self.get_logger().warn(f'상차 중 받은 바닥 화살표 {pending[1]} → 출발하며 적용')
            self.sign_last_time['arrow:' + pending[1]] = time.monotonic()   # 곧 다시 오는 같은 화살표로 두 번 켜지 않게
            self.apply_arrow(pending[1], maneuver=C.ARROW_MANEUVER_AFTER_LOAD, lead_m=self.after_load_lead(),
                             pre_steps=shift)
        elif shift:
            self.start_maneuver(shift, kind='LOAD_SHIFT')

    def after_load_lead(self):
        """상차 뒤 바닥 화살표 직진 거리: 상차 중 본 화살표 상자 b 로 상차 자리 차이를 보정 (2026-11-17, ARROW_AFTER_LOAD_*)."""
        base = C.ARROW_LEAD_AFTER_LOAD_M
        now = time.monotonic()
        bs = sorted(b for t, b in self.load_arrow_bs if now - t <= C.ARROW_AFTER_LOAD_BOX_SEC)
        self.load_arrow_bs = []
        if not C.ARROW_AFTER_LOAD_BY_BOX:
            return base
        if not bs:
            self.get_logger().warn(f'[상차 뒤 화살표] 상차 중 화살표 상자 없음 → 고정 {base:.2f}m')
            return base
        b0 = bs[len(bs) // 2]
        if b0 > C.ARROW_AFTER_LOAD_MAX_B:
            self.get_logger().warn(f'[상차 뒤 화살표] b0={b0:.3f} 화면 아래 끝 (> {C.ARROW_AFTER_LOAD_MAX_B}) → 고정 {base:.2f}m')
            return base
        if C.ARROW_AFTER_LOAD_REF_B is None:
            self.get_logger().warn(f'[상차 뒤 화살표] b0={b0:.3f} (상자 {len(bs)}개) — 기준 b 없음(REF_B None) → 고정 {base:.2f}m')
            return base
        corr = clamp((b0 - C.ARROW_AFTER_LOAD_REF_B) / C.ARROW_B_PER_M,
                     -C.ARROW_AFTER_LOAD_MAX_CORR_M, C.ARROW_AFTER_LOAD_MAX_CORR_M)
        lead = max(0.0, base - corr)
        self.get_logger().warn(f'[상차 뒤 화살표] b0={b0:.3f} (기준 {C.ARROW_AFTER_LOAD_REF_B:.3f}, 상자 {len(bs)}개) '
                               f'→ {base:.2f} − {corr:+.2f} = {lead:.2f}m')
        return lead

    def on_crosswalk(self, msg):
        # 규정 6: 교차로 앞 횡단보도만 True 로 온다고 보고 멈춘다 (구분은 인식 쪽 담당)
        if (msg.data and self.state == MANEUVER and self.maneuver_kind in ('STRAIGHT', 'ARROW')
                and not self.crosswalk_ignored()):
            # 2026-11-11 12:44 영상: 직진 표지판 0.15m 동작 중에 횡단보도 신호가 와서 무시됨 → 안 서고 지나감
            # (브리지는 같은 횡단보도를 다시 보내지 않음). 기억했다가 동작이 끝나면 다가가 선다
            self.get_logger().warn(f'{self.maneuver_kind} 동작 중 횡단보도 → 끝나면 다가가 정지')
            self.crosswalk_pending = True
            return
        if msg.data and (self.state == START_CHECK or (self.state == TRAFFIC_STOP and self.light_stop_at_start)):
            # 2026-11-16 1단계 주행: 출발 자리에서 신호를 기다리는 동안 앞 횡단보도 신호가 와서 버려짐 (브리지는 다시 안 보냄)
            #   → 신호등 뒤 첫 횡단보도를 그냥 지나침. 기억했다가 출발하면 다가가 섬
            self.get_logger().warn(f'{self.state} 중 횡단보도 신호 → 출발하면 다가가 정지')
            self.crosswalk_after_light = True
            return
        if msg.data and self.state == DRIVE and not self.crosswalk_ignored():
            # 인식된 자리는 횡단보도에서 멀어서, 천천히 더 다가간 뒤 선다 (상자 b 기준, 상한 CROSSWALK_APPROACH_MAX_M)
            self.set_state(CROSSWALK_APPROACH if C.CROSSWALK_APPROACH_MAX_M > 0 else CROSSWALK_STOP)

    def on_traffic(self, msg):
        color = msg.data.strip().upper()
        if self.departed and not C.TRAFFIC_AFTER_START:
            # 2026-11-16 사용자: 출발한 뒤에는 신호등 무시 (다른 길의 먼 빨간불로 20초 섰음)
            self.get_logger().info(f'출발 뒤라 신호 {color} 무시', throttle_duration_sec=5.0)
            return
        if self.state in (MANEUVER, SIGN_ALIGN, PARK_APPROACH, PARK_STRAFE, PARK_LINE, PARKED):
            # 회전 중 화면을 스쳐 간 신호등은 이 길의 신호가 아님 (2026-11-10 우회전 중 빨간불 인식).
            # 기억도 하지 않는다: 남겨 두면 회전 뒤 횡단보도 정지 끝에 RED 로 보고 신호 대기에 들어감
            self.get_logger().info(f'{self.state} 중 신호 {color} 무시', throttle_duration_sec=2.0)
            return
        now = time.monotonic()
        lamp_red_ago = now - self.lamp_seen['red']
        verify = C.TL_VERIFY_YOLO_RED and (self.departed or C.TL_VERIFY_YOLO_RED_AT_START)
        if color == 'RED' and not verify and not self.departed:
            self.get_logger().warn(f'출발 전 yolov5 RED (state={self.state}) → 색 확인 없이 믿음', throttle_duration_sec=2.0)
        if (color == 'RED' and C.TL_COLOR_DETECT and verify
                and (lamp_red_ago > C.TL_VERIFY_WINDOW_SEC or self.lamp_seen['red'] <= self.last_green_time)):
            # 2026-11-11 영상: yolov5 가 벽 윗부분에 red 0.92 오인식 → 사진에서 빨간 불빛이 안 보이면 믿지 않음
            # 2026-11-16 1단계 주행: 초록에 출발한 1초 뒤 꺼진 빨간등에 남은 yolov5 red 상자를 RED 로 받음 (빨간 불빛은 초록 전에 본 것)
            #   → 횡단보도 한참 앞에서 다시 섬 → 초록 뒤 쿨다운으로 그 횡단보도를 지나침. 초록 뒤에 다시 본 빨간 불빛만 인정
            self.get_logger().warn('yolov5 RED 를 받았지만 (초록 뒤) 사진에 빨간 불빛이 없음 → 무시 (오인식으로 봄)',
                                   throttle_duration_sec=2.0)
            return
        if color == 'GREEN' and C.TL_COLOR_DETECT and lamp_red_ago <= C.TL_RED_HOLD_SEC:
            # 아직 빨간 불빛이 보임: 초록 오인식(영상 67초 벽에 green 상자)에 출발하지 않게
            self.get_logger().warn('yolov5 GREEN 을 받았지만 빨간 불빛이 아직 보임 → 무시', throttle_duration_sec=2.0)
            return
        self.last_traffic = color
        if color == 'RED':
            self.last_red_time = now
        # 2026-11-10 실기: 다가간 뒤 서니 신호등이 화면 밖으로 나가 초록을 영영 못 봤음 → RED 면 바로 섰음
        # 2026-11-10 3차: 바로 서면 멀리서 RED 를 본 경우 너무 일찍 섬 → 횡단보도 b ≥ CROSSWALK_RED_STOP_B 까지 다가가 섬 (on_red)
        if color == 'RED' and self.state in (DRIVE, CROSSWALK_APPROACH, CROSSWALK_STOP):
            self.on_red(now)
        elif color == 'GREEN' and self.state == TRAFFIC_STOP:
            self.go_green(now, 'yolov5 GREEN')

    def check_cmd_publishers(self, now):
        """/controller/cmd_vel 에 우리 말고 모터 명령을 보내는 노드가 있는지 (2026-11-11 10:03 주행).
        그 주행에서 화면은 TRAFFIC_STOP(정지 명령)인데 차가 계속 달렸고, launch 를 끈 뒤에도 달렸음
        → 다른 프로세스(예: 끊긴 터미널에 남은 예전 drive_node, 자동 실행 앱·조종 노드)가 같이 보낸 것으로 추정."""
        self.last_cmd_check = now
        try:
            infos = self.get_publishers_info_by_topic(C.CMD_VEL_TOPIC)
        except Exception:                 # 그래프 조회 실패는 주행에 영향 주지 않음
            return
        names = [f'{i.node_namespace.rstrip("/")}/{i.node_name}' for i in infos]
        mine = f'{self.get_namespace().rstrip("/")}/{self.get_name()}'
        if mine in names:
            names.remove(mine)            # 나 자신 한 번만 뺌 (같은 이름이 또 있으면 남은 것이 예전 drive_node)
        if names != self.cmd_conflict:
            if names:
                self.get_logger().error(f'!!! {C.CMD_VEL_TOPIC} 에 다른 발행자 {names} — 차가 정지 명령을 안 들을 수 있음. '
                                        '다른 터미널의 launch·남은 프로세스를 끄세요 (ps aux | grep drive_node)')
            else:
                self.get_logger().info(f'{C.CMD_VEL_TOPIC} 다른 발행자 없음')
        elif names:
            self.get_logger().error(f'!!! {C.CMD_VEL_TOPIC} 다른 발행자 계속 있음: {names}', throttle_duration_sec=5.0)
        self.cmd_conflict = names
        if C.ARM_LINK_CHECK:
            self.check_arm_link()

    def check_arm_link(self):
        """로봇팔 프로그램(/arm/stop_request 보내는 쪽)이 ROS 2 로 보이는지. 바뀔 때만 로그 (2026-11-16: 정지 요청을 못 받고 지나감)."""
        try:
            n = self.count_publishers(T['TOPIC_STOP_REQUEST'])
        except Exception:
            return
        seen = n > 0
        if seen != self.arm_seen:
            if seen:
                self.get_logger().info(f'로봇팔 연결됨 ({T["TOPIC_STOP_REQUEST"]} 보내는 쪽 {n}개)')
            elif not self.loaded_done:
                self.get_logger().error(f'!!! 로봇팔이 안 보임 ({T["TOPIC_STOP_REQUEST"]} 보내는 쪽 0개) — 상차 정지를 못 받음. '
                                        '두 Pi 의 ROS_DOMAIN_ID·와이파이·로봇팔 프로그램 확인')
            self.arm_seen = seen

    def go_green(self, now, source):
        """신호 대기 끝 → 주행. 이 횡단보도 앞에서 이미 섰으므로 바로 다시 서지 않게 (규정 6).
        출발 자리 신호 대기였으면 아직 횡단보도 앞이 아니므로 쿨다운 없이, 그동안 받은 횡단보도 신호가 있으면 다가가 섬."""
        self.get_logger().warn(f'초록불 ({source}) → 출발')
        self.last_traffic = 'GREEN'
        self.last_green_time = now
        if self.light_stop_at_start:
            self.light_stop_at_start = False
            self.leave_start(now)
            return
        self.start_crosswalk_cooldown()
        self.set_state(DRIVE)
        self.after_stop(now)

    def leave_start(self, now):
        """출발 자리(START_CHECK·출발 자리 신호 대기)에서 출발. 그동안 받은 횡단보도 신호가 있으면 바로 다가가기."""
        self.departed = True              # 이제부터 신호등 무시 (TRAFFIC_AFTER_START)
        self.last_traffic = 'GREEN'       # 출발 전 RED 기억이 남아 주행 중 신호 대기로 들어가지 않게
        if self.crosswalk_after_light:
            self.crosswalk_after_light = False
            self.get_logger().warn('출발 전에 받은 횡단보도 신호 → 다가가 정지')
            self.set_state(DRIVE)          # 출발 준비(왼쪽 선만 잡기 등)를 먼저 하고
            self.set_state(CROSSWALK_APPROACH if C.CROSSWALK_APPROACH_MAX_M > 0 else CROSSWALK_STOP)
            return
        self.set_state(DRIVE)

    def update_lamps(self, now):
        """새 카메라 프레임마다 신호등 불빛 색 검출 (yolov5 가 실제 빨간불을 못 잡는 문제의 보조, 2026-11-11).
        빨간 불빛 확정 → RED 를 받은 것과 같게, 신호 대기 중 초록 불빛 확정(빨강 안 보임) → 출발."""
        img_msg = self.latest_image
        if img_msg is None or img_msg is self.lamp_image or now - self.latest_image_time > C.IMAGE_TIMEOUT_SEC:
            return
        self.lamp_image = img_msg
        rgb = np.asarray(self.bridge.imgmsg_to_cv2(img_msg, 'rgb8'), dtype=np.uint8)
        confirmed = []
        for color in ('red', 'green'):
            found = find_lamp(rgb, color)
            self.lamp_last[color] = found
            self.lamp_hits[color] = self.lamp_hits[color] + 1 if found else 0
            if self.lamp_hits[color] >= C.TL_COLOR_CONFIRM:
                self.lamp_seen[color] = now
                self.last_light_seen = now          # 신호 대기 중 '신호등이 보임' (뒤로 가기 판단)
                confirmed.append(color)
                x, y, d = found
                self.get_logger().info(f'[신호등 색] {color} 불빛 x={x:.2f} y={y:.2f} 지름={d}px (state={self.state})',
                                       throttle_duration_sec=C.TL_COLOR_STATES_LOG_SEC)
        if 'red' in confirmed:
            self.last_traffic = 'RED'
            self.last_red_time = now
            if self.state == START_CHECK:
                # 출발 자리에서 빨간불: 다가가지 않고 그 자리에서 섬 (다가가면 신호등이 화면 밖으로 나감, 10:03 영상)
                self.get_logger().warn('출발 자리에서 빨간 불빛 → 그 자리에서 신호 대기')
                self.set_state(TRAFFIC_STOP)
            elif self.state in (DRIVE, CROSSWALK_APPROACH, CROSSWALK_STOP):
                if self.state == DRIVE:
                    self.get_logger().warn('사진에서 빨간 불빛 확인 → 신호 대기 준비')
                self.on_red(now)
            # WAIT_START 면 기억만: KEY1 뒤 START_CHECK 에서 red_recent 로 바로 선다
        elif 'green' in confirmed and self.state == TRAFFIC_STOP and now - self.lamp_seen['red'] > C.TL_RED_HOLD_SEC:
            self.go_green(now, '사진 초록 불빛')

    def red_recent(self, now):
        """마지막 신호가 RED 이고 TRAFFIC_RED_VALID_SEC 안에 받았는지 (오래된 RED 로 영영 서 있지 않게)."""
        return self.last_traffic == 'RED' and now - self.last_red_time <= C.TRAFFIC_RED_VALID_SEC

    def _sign_ready(self, key):
        now = time.monotonic()
        if now - self.sign_last_time.get(key, -1e9) < SIGN_COOLDOWN_SEC:
            return False
        self.sign_last_time[key] = now
        return True

    def on_sign(self, msg):
        sign = msg.data.strip().upper()
        now = time.monotonic()
        if sign == 'STRAIGHT':
            self.enable_arm_listen('직진 표지판 /car/sign STRAIGHT')   # 동작을 하든 안 하든 (횡단보도 정지 중에 와도)
        if sign == 'PARKING' and self.state in (DRIVE, CROSSWALK_APPROACH) and self._sign_ready('sign:' + sign):
            # 주차가 최종 목적지: 횡단보도에 다가가는 중이어도 주차 표지판 쪽으로 (신호 대기·상차·회전 중에는 안 끊음)
            self.start_park_approach()
            return
        if sign == 'RIGHT':
            # 2026-11-11 영상(175~187초): 표지판은 잘 인식했지만 CROSSWALK_APPROACH·STOP 중에 와서 무시 → 그냥 지나침.
            # → 다가가는·서 있는 중에도 받아서 기억해 두고, 횡단보도(신호)에서 선 뒤 출발할 때
            #   RIGHT_SIGN_AFTER_STOP_M(47cm) 직진 → 제자리 SIGN_SPIN_ANGLE(90°) (사용자 결정, 처음 30cm·90°)
            if (self.state in (DRIVE, CROSSWALK_APPROACH, CROSSWALK_STOP, TRAFFIC_STOP)
                    and self.right_sign_pending is None and self._sign_ready('sign:' + sign)):
                self.right_sign_pending = now
                self.right_sign_pending_m = self.odom_m
                self.right_sign_stopped = self.state in (CROSSWALK_STOP, TRAFFIC_STOP)
                self.right_sign_cw = self.state != DRIVE
                late_m = self.odom_m - self.last_stop_end_m
                if self.state == DRIVE and late_m <= C.RIGHT_SIGN_LATE_M:
                    # 횡단보도에서 막 출발한 뒤에 확정됨 (표지판이 화면 왼쪽 끝으로 빠질 때): 이미 간 만큼 빼고 바로 돈다
                    lead = max(0.0, C.RIGHT_SIGN_AFTER_STOP_M - late_m)   # 출발 뒤 간 거리 (2026-11-16: 시간 × 속도 → 거리)
                    self.get_logger().warn(f'우회전 표지판 (횡단보도 출발 {late_m:.2f}m 뒤 확정) → {lead:.2f}m 직진 후 90°')
                    self.start_sign_right(lead)
                else:
                    self.get_logger().warn(f'우회전 표지판 기억 (state={self.state}) → 횡단보도에서 선 뒤 '
                                           f'{C.RIGHT_SIGN_AFTER_STOP_M:.2f}m 직진 후 제자리 {C.SIGN_SPIN_ANGLE * 57.3:.0f}°')
            return
        if self.state != DRIVE or not self._sign_ready('sign:' + sign):
            return
        # TODO: 표지판을 본 즉시가 아니라 교차로에 도착했을 때 동작해야 함 (트랙 보고 결정)
        if sign == 'STRAIGHT':
            # 2026-11-16 1단계 주행: 끝에서 감속하면 횡단보도 뒤 '멈칫' → 끝난 뒤 바로 차선 주행이라 감속 없이
            self.start_maneuver([Step(C.NORMAL_SPEED, 0.0, 0.0, 'x', C.STRAIGHT_THROUGH_M, stop_at_end=False)],
                                kind='STRAIGHT')
        elif sign == 'STOP':
            self.set_state(SIGN_STOP)
        else:
            self.get_logger().warn(f'알 수 없는 sign: {msg.data!r}')

    def start_sign_right(self, lead_m):
        """우회전 표지판 동작: lead_m 직진 → 제자리 SIGN_SPIN_ANGLE(90°) 오른쪽. 오른쪽 노랑 점멸 (끝나면 TURN OFF)."""
        self.right_sign_pending = None
        self.right_sign_done = True       # 코스에 우회전 표지판은 하나 (예비 판단이 두 번 걸리지 않게)
        self.right_sign_stopped = False
        self.right_sign_cw = False
        steps = self.straight_then_spin(lead_m, -1.0, C.SIGN_SPIN_ANGLE)
        # 돈 뒤 왼쪽 선이 왼쪽 갈림길로 휘어도 따라 들어가지 않게 (2026-11-10 실기)
        # 왼쪽 금지 구간은 회전 뒤 차선 주행(DRIVE) 동안이라 차선 속도로 시간 환산
        self.start_maneuver(steps, led='TURN RIGHT', no_left_after_m=C.AFTER_RIGHT_NO_LEFT_M, kind='RIGHT_SIGN')
        # 돈 뒤(DRIVE 로 돌아온 뒤)부터 화면 어디서든 주차 표지판을 찾음 (seek_park)
        self.park_seek = C.PARK_SEEK_AFTER_RIGHT
        self.park_seek_hits = 0

    def after_stop(self, now):
        """횡단보도·신호 정지(또는 다가가기)가 끝나 DRIVE 로 돌아온 직후. 기억한 우회전 표지판이 있으면 47cm 직진 → 90°."""
        if self.state != DRIVE:
            return                        # 빨간불로 신호 대기에 들어감 → 초록 뒤 go_green 에서 다시 부름
        self.last_stop_end_m = self.odom_m
        if self.right_sign_pending is None:
            recent = [t for t in self.right_raw_times if now - t <= C.RIGHT_SIGN_RAW_WINDOW_SEC]
            self.right_raw_times = recent
            if (C.RIGHT_SIGN_RAW_FALLBACK and not self.right_sign_done
                    and len(recent) >= C.RIGHT_SIGN_RAW_MIN_COUNT):
                # 17:42 영상: d_rf3 가 right 를 0.95~0.97 로 봤지만 브리지 확정(높이 0.08·3번 연속)을 못 채워 /car/sign 이 안 옴
                # → 그대로 지나쳐 주차를 못 함. 횡단보도에서 선 직후 최근 right 상자가 충분하면 우회전 표지판으로 봄
                self.get_logger().warn(f'횡단보도 정지 끝 + 최근 {C.RIGHT_SIGN_RAW_WINDOW_SEC:.0f}초 right 상자 {len(recent)}개 '
                                       f'(브리지 확정 없음) → 우회전 표지판으로 봄')
                self.start_sign_right(C.RIGHT_SIGN_AFTER_STOP_M)
            return
        self.get_logger().warn(f'횡단보도 정지 끝 + 우회전 표지판 → {C.RIGHT_SIGN_AFTER_STOP_M:.2f}m 직진 후 제자리 '
                               f'{C.SIGN_SPIN_ANGLE * 57.3:.0f}° (섰음={self.right_sign_stopped})')
        self.start_sign_right(C.RIGHT_SIGN_AFTER_STOP_M)

    def start_right_curve_spin(self):
        """차선 오른쪽 커브: RIGHT_CURVE_LEAD_M 직진 → 제자리 RIGHT_CURVE_SPIN_ANGLE 회전 → RIGHT_CURVE_AFTER_M 직진 → 차선 주행."""
        self.get_logger().warn(f'오른쪽 커브 → {C.RIGHT_CURVE_LEAD_M:.2f}m 직진 후 제자리 '
                               f'{C.RIGHT_CURVE_SPIN_ANGLE * 57.3:.0f}° 회전')
        steps = []
        if C.RIGHT_CURVE_LEAD_M > 0:
            steps.append(Step(C.NORMAL_SPEED, 0.0, 0.0, 'x', C.RIGHT_CURVE_LEAD_M))
        steps.append(Step(0.0, 0.0, -abs(C.RIGHT_CURVE_SPIN_ANGULAR), 'yaw', C.RIGHT_CURVE_SPIN_ANGLE))
        if C.RIGHT_CURVE_AFTER_M > 0:
            steps.append(Step(C.NORMAL_SPEED, 0.0, 0.0, 'x', C.RIGHT_CURVE_AFTER_M))
        # 커브 깜빡이처럼 오른쪽 노랑 점멸 (D 의 LED 노드가 TURN RIGHT 처리, 끝나면 TURN OFF)
        self.start_maneuver(steps, led='TURN RIGHT')

    def start_park_approach(self):
        """PARK_APPROACH: 차선을 안 보고 똑바로, park 상자가 충분히 커지면(PARK_NEAR_H) 그 자리에서 PARK_FORWARD_M 더 → PARK_STRAFE."""
        self.no_left_until_m = -1.0
        self.right_sign_pending = None    # 주차가 우선
        self.park_seek = False
        self.park_near = False
        self.park_seen = None
        self.park_align = None
        self.park_start_odom = self.odom_m
        self.park_total_start_odom = self.odom_m
        self.set_state(PARK_APPROACH)

    def park_approach(self, now):
        """주차 다가가기 → 도착 자리에서 45cm 더 → 옆이동. 거리는 명령 속도로 센 odom_m."""
        moved = self.odom_m - self.park_start_odom
        if not self.park_near:
            seen = self.park_seen
            reason = None
            if seen is not None and seen[2] >= C.PARK_NEAR_H and seen[1] >= C.PARK_NEAR_MIN_X:
                reason = f'표지판 h={seen[2]:.3f} x={seen[1]:.2f}'
            elif (seen is not None and seen[1] >= C.PARK_LOST_EDGE_X and seen[2] >= C.PARK_LOST_MIN_H
                  and self.odom_m - self.park_seen_m > C.PARK_LOST_M):
                reason = f'오른쪽 끝(x={seen[1]:.2f}, h={seen[2]:.3f})에서 {self.odom_m - self.park_seen_m:.2f}m 안 보임'
            elif moved >= C.PARK_APPROACH_MAX_M:
                reason = f'상한 {C.PARK_APPROACH_MAX_M:.2f}m'
            if reason is not None:
                self.get_logger().warn(f'주차 표지판 도착 ({reason}, {moved:.2f}m 옴) → {C.PARK_FORWARD_RUN_M:.2f}m 더 직진')
                self.park_near = True
                self.park_start_odom = self.odom_m
                moved = 0.0
        total = self.odom_m - self.park_total_start_odom
        if C.PARK_TOTAL_M > 0 and total >= C.PARK_TOTAL_M:
            # 17:24 뒤 (사용자): 표지판 도착 판정과 상관없이 다가가기 시작 자리에서 PARK_TOTAL_M 간 뒤 옆이동
            self.get_logger().warn(f'주차 다가가기 {total:.2f}m (PARK_TOTAL_M) → 오른쪽 옆이동')
            self.start_park_strafe()
            return Twist()
        if C.PARK_TOTAL_M <= 0 and self.park_near and moved >= C.PARK_FORWARD_RUN_M:   # 속도에 맞춰 상자 늦음 보정한 거리
            self.get_logger().warn(f'주차 직진 끝 → 오른쪽 옆이동 (표지판 x ≤ {C.PARK_STRAFE_STOP_X:.2f} 또는 '
                                   f'{C.PARK_STRAFE_M:.2f}m)')
            self.start_park_strafe()
            return Twist()
        t = Twist()
        t.linear.x = C.PARK_APPROACH_SPEED
        seen = self.park_seen
        # 2026-11-16 09:52 주행 뒤 (사용자 결정): 횡단보도 줄(사진 1)이 보이면 수직 맞추기, 안 보이면 예전 표지판 쪽 조향.
        #   09:52: 다가가기 내내 그런 줄이 안 보여 직진만 함 → 표지판 오른쪽으로 비껴가 로봇팔 받침대까지 감
        align = self.park_align_steer(now) if C.PARK_ALIGN_CROSSWALK else None
        if align is not None:
            t.angular.z = align           # 도착 뒤 50cm 직진 중에도 보이면 계속 맞춤
            # 2026-11-16 20:23 분석: '[주차 각도] 는 찍히는데 보정 로그가 없음' → 실제로 쓰는 조향도 남김
            self.get_logger().info(f'[주차 정렬] 횡단보도 줄 평균 {self.park_align[1]:+.1f}° → 조향 {align:+.2f} '
                                   f'(도착 뒤={self.park_near})', throttle_duration_sec=0.3)
        elif not self.park_near and seen is not None and now - seen[0] <= C.PARK_STEER_SEEN_SEC:
            # 표지판 옆을 일직선으로 지나가는 길: 표지판 크기(h)로 정한 목표 x 에 표지판을 둠 (들이받지 않게)
            target = self.park_target_x(seen[2])
            x = seen[1]
            if C.PARK_STEER_LAG_COMP:
                # 2026-11-16: 상자는 PARK_BOX_LAG_SEC 늦게 옴 → 찍힌 뒤 차가 돈 만큼 표지판을 화면에서 옮겨 봄
                #   (왼쪽 +로 돌면 표지판은 화면 오른쪽으로). 이미 꺾은 만큼 또 꺾지 않아 흔들림이 줄어듦
                turned = self.odom.yaw - self.odom.yaw_at(seen[0] - C.PARK_BOX_LAG_SEC)
                x += turned / C.PARK_CAM_HFOV_RAD
            err = x - target
            if abs(err) < C.PARK_STEER_DEADBAND:
                err = 0.0
            lim = C.PARK_STEER_LIMIT * C.PARK_APPROACH_SPEED / C.PARK_STEER_REF_SPEED   # 한계만 속도에 비례 (같은 꺾임 반지름)
            t.angular.z = clamp(-C.PARK_STEER_K * err, -lim, lim)
            self.get_logger().info(f'[주차 방향] park x={seen[1]:.2f}(보정 {x:.2f}) h={seen[2]:.3f} 목표 x={target:.2f} '
                                   f'→ 조향 {t.angular.z:+.2f}', throttle_duration_sec=0.5)
        return t

    def park_align_steer(self, now):
        """새 카메라 프레임마다 횡단보도 줄이 기운 각도를 재서(crosswalk_angle) 평균 내고, 수직이 되게 할 회전 속도.
        횡단보도 줄이 최근 PARK_ALIGN_KEEP_SEC 안에 안 보였으면 None (→ 표지판 조향), 무감대 안이면 0 (직진)."""
        img_msg = self.latest_image
        if (img_msg is not None and img_msg is not self.park_align_image
                and now - self.latest_image_time <= C.IMAGE_TIMEOUT_SEC):
            self.park_align_image = img_msg
            rgb = np.asarray(self.bridge.imgmsg_to_cv2(img_msg, 'rgb8'), dtype=np.uint8)
            r = measure_crosswalk_angle(rgb)
            if r is not None:
                prev = self.park_align
                if prev is None or now - prev[0] > C.PARK_ALIGN_KEEP_SEC:
                    avg = r[0]
                else:
                    avg = prev[1] + C.PARK_ALIGN_SMOOTH * (r[0] - prev[1])
                self.park_align = (now, avg, r)
                self.get_logger().info(f'[주차 각도] 횡단보도 줄 {r[0]:+.1f}° (평균 {avg:+.1f}°, 줄무늬 {r[3]}개, '
                                       f'y={r[2]:.2f})', throttle_duration_sec=0.3)
        al = self.park_align
        if al is None or now - al[0] > C.PARK_ALIGN_KEEP_SEC:
            return None
        if abs(al[1]) < C.PARK_ALIGN_DEADBAND_DEG:
            return 0.0
        # 각도 + = 차가 왼쪽으로 기움 → 오른쪽(음수)으로 돌림
        return clamp(-C.PARK_ALIGN_SIGN * C.PARK_ALIGN_K * al[1], -C.PARK_ALIGN_LIMIT, C.PARK_ALIGN_LIMIT)

    @staticmethod
    def park_target_x(h):
        """표지판 높이 → 화면에서 둘 가로 위치 (PARK_TARGET_BY_H 두 점 사이 비례)."""
        (h0, x0), (h1, x1) = C.PARK_TARGET_BY_H
        if h <= h0:
            return x0
        if h >= h1:
            return x1
        return x0 + (x1 - x0) * (h - h0) / (h1 - h0)

    def start_park_strafe(self):
        self.park_strafe_seen = None
        self.park_strafe_start = self.odom.side_m
        self.park_line = None             # (시각, 노란 선 y) 옆이동 중 마지막으로 잰 값
        self.park_line_valid = None       # (시각, y) 마지막으로 띠가 실제로 보인 값 (PARK_LINE_HOLD_SEC)
        self.park_line_image = None
        self.park_line_moved = 0.0        # 옆이동 중 앞뒤로 움직인 거리 합
        self.set_state(PARK_STRAFE)

    def park_strafe(self, now):
        """오른쪽 옆이동: 가까운 park 상자 가운데가 PARK_STRAFE_STOP_X 이하(화면 왼쪽)가 되면 정지 → PARKED.
        표지판을 못 보면 PARK_STRAFE_M, 봐도 PARK_STRAFE_MAX_M 넘게는 안 감."""
        moved = self.odom.side_m - self.park_strafe_start   # 2026-11-16: 시간 × 속도 → 센 옆 거리
        seen = self.park_strafe_seen
        reason = None
        if seen is not None and seen[1] <= C.PARK_STRAFE_STOP_X:
            reason = f'표지판 x={seen[1]:.2f}'
        elif moved >= C.PARK_STRAFE_MAX_M:
            reason = f'상한 {C.PARK_STRAFE_MAX_M:.2f}m'
        elif seen is None and moved >= C.PARK_STRAFE_M:
            reason = f'표지판을 못 봐서 {C.PARK_STRAFE_M:.2f}m'
        if reason is not None:
            if C.PARK_LINE_ADJUST:
                self.get_logger().warn(f'옆이동 {moved:.2f}m 에서 정지 ({reason}) → 노란 테두리로 앞뒤 마무리')
                self.set_state(PARK_LINE)
                return Twist()
            self.get_logger().warn(f'옆이동 {moved:.2f}m 에서 정지 ({reason}) → PARKED')
            self.send_led('PARKED')       # 규정 11: D 가 전체 LED 점멸
            self.set_state(PARKED)
            return Twist()
        t = Twist()
        t.linear.y = C.PARK_STRAFE_Y
        if C.PARK_LINE_ADJUST:
            t.linear.x = self.park_line_vx(now, seen)
        return t

    def park_line_final(self, now):
        """옆이동 뒤: 노란 테두리 띠 위 끝이 PARK_LINE_TARGET_Y 에 오게 앞뒤만 (최대 PARK_LINE_FINAL_SEC) → PARKED."""
        vx = self.park_line_vx(now, (now, 0.0))
        pl = self.park_line_valid         # 마지막으로 실제로 본 띠 (보였다 안 보였다 해도 1초 동안은 그 값을 씀)
        recent = pl is not None and now - pl[0] <= C.PARK_LINE_HOLD_SEC
        done = recent and abs(C.PARK_LINE_TARGET_Y - pl[1]) < C.PARK_LINE_DEADBAND
        no_line = not recent              # 띠를 1초 넘게 못 봤을 때만 후진
        if no_line and self.elapsed() >= C.PARK_LINE_BACK_WAIT_SEC and C.PARK_LINE_BACK_SPEED > 0:
            # 2026-11-16 저녁 (사용자): 노란 띠가 안 보이면 앞으로 너무 가서 띠가 차 밑에 있는 것 → 천천히 뒤로 (거리 상한 안에서)
            vx = -abs(C.PARK_LINE_BACK_SPEED)
            self.park_line_moved += abs(vx) / C.CONTROL_HZ
            self.get_logger().info('주차 마무리: 노란 띠 안 보임 → 뒤로', throttle_duration_sec=0.5)
        timeout = self.elapsed() >= C.PARK_LINE_FINAL_SEC
        if done or timeout or self.park_line_moved >= C.PARK_LINE_MAX_M:
            why = '맞음' if done else ('시간' if timeout else '거리 상한')
            top = '없음' if pl is None else f'{pl[1]:.3f} ({now - pl[0]:.1f}초 전)'
            self.get_logger().warn(f'주차 앞뒤 마무리 끝 ({why}, 띠 위 끝 {top}, 앞뒤 {self.park_line_moved:.2f}m) → PARKED')
            self.send_led('PARKED')       # 규정 11: D 가 전체 LED 점멸
            self.set_state(PARKED)
            return Twist()
        t = Twist()
        t.linear.x = vx
        return t

    def park_line_vx(self, now, seen):
        """옆이동 중 앞뒤 속도: 표지판이 보이면 노란 테두리가 화면 아래 PARK_LINE_TARGET_Y 에 오게 (2026-11-16 사용자 사진)."""
        img_msg = self.latest_image
        if (img_msg is not None and img_msg is not self.park_line_image
                and now - self.latest_image_time <= C.IMAGE_TIMEOUT_SEC):
            self.park_line_image = img_msg
            rgb = np.asarray(self.bridge.imgmsg_to_cv2(img_msg, 'rgb8'), dtype=np.uint8)
            band = bottom_band(self.lane.get_binary(rgb), C.PARK_LINE_ROI_X, C.PARK_LINE_ROI_Y, C.PARK_LINE_MIN_FRAC)
            y = None if band is None else band[0]          # 가장 아래 노란 띠의 위 끝
            if band is None and self.state == PARK_LINE and C.PARK_LINE_SAVE_DIR and not getattr(self, 'park_line_saved', False):
                # 2026-11-16 20:23: 마무리 때 '띠 없음' 만 반복 → 그 사진을 남겨 기준(ROI·색)을 점검
                self.park_line_saved = True
                path = os.path.join(C.PARK_LINE_SAVE_DIR, time.strftime('park_line_%m%d_%H%M%S.jpg'))
                try:
                    cv2.imwrite(path, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                    self.get_logger().warn(f'[주차 선] 띠가 안 보여 사진 저장: {path}')
                except Exception as e:  # 저장 실패는 주행에 영향 없게
                    self.get_logger().warn(f'[주차 선] 사진 저장 실패: {e}')
            self.park_line = (now, y)
            if y is not None:
                self.park_line_valid = (now, y)
            txt = '없음' if band is None else f'위 {band[0]:.3f} 아래 {band[1]:.3f}'
            self.get_logger().info(f'[주차 선] 띠 {txt} (목표 위 끝 {C.PARK_LINE_TARGET_Y}, '
                                   f'앞뒤 {self.park_line_moved:.2f}m, {self.state})', throttle_duration_sec=0.2)
        if seen is None or now - seen[0] > C.PARK_LINE_SIGN_SEC:
            return 0.0                    # 표지판이 보일 때만 (사용자)
        v = self.park_line_valid
        if v is None or now - v[0] > C.PARK_LINE_FRESH_SEC:
            return 0.0                    # 방금 띠를 못 봄: 앞뒤 어느 쪽인지 모름 (잠깐 안 보이면 기다림)
        if self.park_line_moved >= C.PARK_LINE_MAX_M:
            return 0.0
        err = C.PARK_LINE_TARGET_Y - v[1]   # + = 선이 위(멀리) → 앞으로
        if abs(err) < C.PARK_LINE_DEADBAND:
            return 0.0
        vx = clamp(C.PARK_LINE_K * err, -C.PARK_LINE_MAX_VX, C.PARK_LINE_MAX_VX)
        self.park_line_moved += abs(vx) / C.CONTROL_HZ
        return vx

    def on_arrow(self, msg):
        arrow = msg.data.strip().upper()
        if self.state == LOADING:
            # 2026-11-16 10:40 주행: 상차 자리 바로 앞에 바닥 화살표가 있어 브리지가 상차 중 5초마다 보냈는데 모두 버림
            #   (마지막은 출발 0.18초 전) → 출발 뒤 커브를 화살표 모드(LED·목표 125) 없이 돌아 바깥 선 밟음.
            #   → 상차 중 받은 것은 기억했다가 출발할 때 적용 (finish_loading)
            self.arrow_pending = (time.monotonic(), arrow)
            self.get_logger().info(f'상차 중 바닥 화살표 {arrow} 기억 (출발할 때 적용)', throttle_duration_sec=5.0)
            return
        if self.state != DRIVE or not self._sign_ready('arrow:' + arrow):
            return
        self.apply_arrow(arrow)

    def apply_arrow(self, arrow, maneuver=None, lead_m=None, pre_steps=None):
        """pre_steps: 화살표 동작 앞에 먼저 할 단계 (상차 직후 옆이동, 2026-11-18)."""
        pre_steps = list(pre_steps or [])
        # 규정 7: 노란 LED 점멸(D) → 그 방향으로 주행
        # D 의 인식은 화살표를 지나기 몇 초 전에 보내므로, LED 는 바로 켜고
        # ARROW_LEAD_M 만큼 직진한 뒤 회전한다 (점멸 → 회전 순서도 함께 지켜짐)
        if arrow == 'LEFT':
            sign, led = 1.0, 'TURN LEFT'
        elif arrow == 'RIGHT':
            sign, led = -1.0, 'TURN RIGHT'
        else:
            self.get_logger().warn(f'알 수 없는 arrow: {arrow!r}')
            return
        if C.LOAD_ZONE_END_AT_ARROW and self.in_load_zone():
            # 상차 구역(횡단보도 2번째 → 상차 → 바닥 우회전)의 끝인 바닥 우회전까지 왔는데 상차를 안 했음 = 로봇팔이 못 세움.
            # 상차 구간 모드(목표 125·0.45)를 끝내야 다음 교차로에서 왼쪽 선을 따라 꺾지 않음 (상차는 못 한 채 완주 쪽)
            self.load_zone_passed = True
            self.get_logger().error('상차 없이 상차 구역 끝(바닥 우회전)까지 옴 → 상차 구간 모드 끝 (로봇팔 정지 요청 없었음)')
        maneuver = C.ARROW_MANEUVER if maneuver is None else maneuver
        if not maneuver:
            # 2026-11-11 16:24 뒤 (사용자 결정): 회전은 차선 추종이 노란 선 커브를 따라 부드럽게 함 (15:02·15:20 처럼).
            # 여기서는 그 방향 노란 LED 만 켜고 ARROW_LED_M 간 뒤 끔 (규정 7: 인식 → 점멸 → 그 방향 주행)
            if pre_steps:
                # 옆이동 먼저 (start_maneuver 가 화살표 점멸 거리를 지우므로 아래 점멸 설정보다 앞에서)
                self.start_maneuver(pre_steps, kind='LOAD_SHIFT')
            self.clear_curve_led()        # 커브 깜빡이가 TURN OFF 를 보내 화살표 점멸을 끄지 않게
            self.send_led(led)
            self.arrow_led_off_odom = self.odom_m + C.ARROW_LED_M
            self.arrow_spin_used = 0.0
            self.arrow_spin_start = None
            self.arrow_settle = 0
            self.arrow_start_m = self.odom_m
            self.arrow_yaw0 = self.odom.yaw
            self.arrow_cap_hit = False
            self.get_logger().warn(f'바닥 화살표 {arrow} → {led} 점멸, 차선 따라 회전 ({C.ARROW_LED_M:.1f}m 뒤 끔)')
            return
        # 2026-11-10 밤 (사용자 결정): 화살표 위로 직진 → 제자리 ARROW_SPIN_ANGLE(45°) (예전: 0.15m 뒤 반지름 0.13m 로 52° 돌기)
        # 속도 올리기 (2026-11-11): /car/arrow 가 늦게 오는 동안 차선 속도로 더 간 만큼 직진에서 뺌 (0.1 이면 그대로 0.70m)
        # 2026-11-16: 늦음 보정은 실제로 달리던 속도(미리 감속 0.3 등, 보낸 명령)로
        v_now = max(0.0, self.cmd_prev[0])
        if lead_m is None:
            # 2026-11-17 5단계: ARROW_LEAD_REF_SPEED(0.5, ONNX 로 맞춘 속도)에서의 직진은 그대로, 차이만 ONNX 늦음으로 보정
            lead_at_ref = C.ARROW_LEAD_M - (C.ARROW_LEAD_REF_SPEED - C.SPEED_REF) * C.ARROW_LATENCY_SEC
            lead = max(0.0, lead_at_ref - (v_now - C.ARROW_LEAD_REF_SPEED) * C.ARROW_LATENCY_ONNX_SEC)
        else:
            lead = lead_m                 # 상차 자리에서 출발 (서 있다 출발이라 늦음 보정 없음)
        self.get_logger().warn(f'바닥 화살표 {arrow} → {lead:.2f}m 직진(화살표 위) 후 제자리 '
                               f'{C.ARROW_SPIN_ANGLE * 57.3:.0f}° 회전 (달리던 속도 {v_now:.2f})')
        self.clear_curve_led()
        self.start_maneuver(pre_steps + self.straight_then_spin(lead, sign, C.ARROW_SPIN_ANGLE), led=led,
                            no_left_after_m=C.AFTER_RIGHT_NO_LEFT_M if sign < 0 else 0.0, kind='ARROW')

    @staticmethod
    def straight_then_spin(lead_m, sign, angle=None):
        """lead_m 만큼 차선을 보지 않고 직진 → 제자리에서 angle(기본 SPIN_ANGLE) 회전 (sign -1 오른쪽, +1 왼쪽). 단계 목록을 돌려줌."""
        angle = C.SPIN_ANGLE if angle is None else angle
        steps = []
        if lead_m > 0:
            steps.append(Step(C.NORMAL_SPEED, 0.0, 0.0, 'x', lead_m))
        steps.append(Step(0.0, 0.0, sign * abs(C.SPIN_ANGULAR), 'yaw', angle))
        return steps

    # ================= 제어 주기 =================
    def on_timer(self):
        now = time.monotonic()
        twist = Twist()  # 기본값은 정지
        self.check_parent_alive()

        if now - self.last_cmd_check >= C.CMD_CONFLICT_CHECK_SEC:
            self.check_cmd_publishers(now)

        if C.TL_COLOR_DETECT and (C.TRAFFIC_AFTER_START or not self.departed) and self.state in (
                WAIT_START, START_CHECK, DRIVE, CROSSWALK_APPROACH, CROSSWALK_STOP, TRAFFIC_STOP):
            # 신호등 불빛 색 검출 (상태가 바뀔 수 있음: RED → 다가가기/정지, 초록 → 출발)
            self.update_lamps(now)

        if (self.state == DRIVE and self.right_sign_pending is not None and not self.right_sign_cw
                and not self.crosswalk_ignored()):
            b = self.crosswalk_b(now)
            if b is not None and b >= C.RIGHT_SIGN_CW_STOP_B:
                # 2026-11-16 22:07: 우회전 표지판 앞 횡단보도 신호가 안 와서 지나침 → 가까운 횡단보도 상자로 직접 정지 (규정 6)
                self.get_logger().warn(f'우회전 표지판 기억 중 횡단보도 b={b:.2f} ≥ {C.RIGHT_SIGN_CW_STOP_B} (신호 없음) → 정지')
                self.set_state(CROSSWALK_STOP)
        if (self.state == DRIVE and self.right_sign_pending is not None and not self.right_sign_cw
                and self.odom_m - self.right_sign_pending_m >= C.SIGN_LEAD_M):   # 2026-11-16: 시간 환산 → 간 거리
            # 우회전 표지판 뒤 횡단보도 정지가 없었음: 예전처럼 SIGN_LEAD_M 만큼 간 자리에서 돎
            self.get_logger().warn(f'우회전 표지판 뒤 횡단보도 정지 없이 {C.SIGN_LEAD_M:.2f}m → 제자리 90°')
            self.start_sign_right(0.0)

        if self.state == WAIT_START:
            # 버튼 수신 켜기 (보드 SDK: 'get_button enable reception first!'). TODO: 실기 확인 필요
            if now - self.last_reception_sent > 2.0:
                self.reception_pub.publish(Bool(data=True))
                self.last_reception_sent = now

        elif self.state == START_CHECK:
            # 출발 자리에서 서서 신호등 확인: 빨간불이면 그 자리에서 신호 대기, START_CHECK_SEC 동안 없으면 출발
            # (색 검출이 빨간 불빛을 보면 update_lamps 에서 바로 TRAFFIC_STOP. 여기서는 yolov5 RED·출발 전 기억도 봄)
            if self.red_recent(now):
                self.get_logger().warn('출발 자리에서 빨간불 → 그 자리에서 신호 대기')
                self.set_state(TRAFFIC_STOP)
            elif self.elapsed() >= C.START_CHECK_SEC:
                self.get_logger().warn(f'{C.START_CHECK_SEC:.1f}초 동안 빨간불 없음 → 주행 시작')
                self.leave_start(now)

        elif self.state == DRIVE and self.red_recent(now):
            # 출발 전·상차 중 등 바로 못 선 RED 가 아직 유효하면 주행으로 돌아오자마자 선다
            # (브리지는 같은 색을 5초마다만 다시 보내므로, 기다리면 그동안 신호등을 지나칠 수 있음)
            self.get_logger().warn('최근 빨간불 → 신호 대기')
            self.on_red(now)

        elif self.state == DRIVE:
            twist = self.lane_follow(now)
            curve_now = (self.turn_right_count >= C.LANE_TURN_RIGHT_COUNT
                         # 커브 앞 직진 구간에서 선이 차선 영역 아래로 빠져 안 보이게 됨 = 커브에 왔음 (영상4 130~138초처럼 벽 앞에서 서지 않게)
                         or (self.lane_lost and self.curve_hold_count >= C.LANE_TURN_RIGHT_COUNT))
            if C.LANE_RIGHT_TURN and C.RIGHT_CURVE_SPIN and curve_now and not self.no_left_active():
                # 오른쪽 커브: 조금 더 간 뒤 제자리 90도 회전 (축 회전·큰 원으로 돌면 안쪽 섬을 밟음, 2026-11-10 저녁)
                # 표지판 우회전 직후(no_left)에는 예전처럼 약하게만 꺾음 (거의 유턴했던 일 방지)
                self.start_right_curve_spin()
                twist = Twist()
                self.publish_view(now)
                self.publish_cmd(twist)
                return
            b = self.crosswalk_b(now)
            if b is not None and b >= C.CROSSWALK_SLOW_B and not self.crosswalk_ignored():
                # 횡단보도가 가까워 보이면 브리지 확정(~1초)을 기다리지 않고 미리 감속 (속도를 올려도 정지 위치를 안 지나치게)
                # 2026-11-17: 프레임마다 0.6 ↔ 0.5 로 출렁이지 않게 아래 미리 감속(HOLD 거리 유지, 조향도 같은 비율)으로 넘김
                if twist.linear.x > C.CROSSWALK_PRESLOW_SPEED:
                    if self.odom_m >= self.preslow_until_m:
                        self.get_logger().info(f'횡단보도 가까움 (b={b:.2f}) → {C.CROSSWALK_PRESLOW_SPEED:.1f} 로 미리 감속')
                    self.preslow_until_m = self.odom_m + C.CROSSWALK_PRESLOW_HOLD_M
            if (C.CROSSWALK_PRESLOW and not self.crosswalk_ignored() and twist.linear.x > C.CROSSWALK_PRESLOW_SPEED
                    and self.crosswalk_two_ahead(now)):
                if self.odom_m >= self.preslow_until_m:
                    self.get_logger().info('교차로 앞 횡단보도 두 개 → 미리 감속')
                self.preslow_until_m = self.odom_m + C.CROSSWALK_PRESLOW_HOLD_M
            if (C.CROSSWALK_PRESLOW and self.odom_m < self.preslow_until_m
                    and twist.linear.x > C.CROSSWALK_PRESLOW_SPEED):
                # 2배 (2026-11-11): 교차로 앞(횡단보도 두 개가 함께 보임)이면 브리지 확정 전에 서행으로 줄임.
                # 조향도 같은 비율로 줄여 같은 길을 감 (조향은 차선 속도에 비례해 키워 둠)
                # 2026-11-16: 한 번 줄이면 CROSSWALK_PRESLOW_HOLD_M 동안 유지 (인식 3Hz 라 프레임마다 출렁이지 않게)
                ratio = C.CROSSWALK_PRESLOW_SPEED / twist.linear.x
                twist.linear.x *= ratio
                twist.angular.z *= ratio
            if self.odom_m < self.sign_preslow_until_m and twist.linear.x > C.SLOW_SPEED:
                # 2026-11-17: 표지판이 보이는 동안 0.5 로 (조향도 같은 비율 → 같은 길). 인식할 사진 수 확보
                ratio = C.SLOW_SPEED / twist.linear.x
                twist.linear.x *= ratio
                twist.angular.z *= ratio
            if self.odom_m < self.arrow_preslow_until_m and twist.linear.x > C.ARROW_TURN_SPEED:
                # 2026-11-16: 바닥 화살표가 보이면 /car/arrow 를 기다리지 않고 화살표 우회전 속도로 (조향도 같은 비율 → 같은 길)
                ratio = C.ARROW_TURN_SPEED / twist.linear.x
                twist.linear.x *= ratio
                twist.angular.z *= ratio
            if self.arrow_led_off_odom is None:
                self.update_curve_led(twist, now)
            elif self.odom_m >= self.arrow_led_off_odom and (
                    self.arrow_settle >= C.ARROW_SETTLE_FRAMES or self.odom_m - self.arrow_start_m >= C.ARROW_LED_MAX_M):
                # 화살표 점멸 끝 (차선 따라 커브를 다 돎). 2026-11-16: 노란 선이 목표 근처에 자리 잡을 때까지 (아직 커브 중이면 유지)
                self.get_logger().info(f'화살표 우회전 끝 ({self.odom_m - self.arrow_start_m:.2f}m, '
                                       f'선 자리 잡음={self.arrow_settle >= C.ARROW_SETTLE_FRAMES})')
                self.arrow_led_off_odom = None
                self.send_led('TURN OFF')

        elif self.state == LOADING:
            # 정지 유지 → 멈춘 뒤 /car/stopped True 반복 전송 → 결과 대기 (상한 시간)
            if self.elapsed() >= C.STOP_SETTLE_SEC and now - self.stopped_sent_at >= C.STOPPED_REPEAT_SEC:
                self.stopped_pub.publish(Bool(data=True))
                self.stopped_sent_at = now
            if self.elapsed() >= T['CAR_LOAD_TIMEOUT_SEC']:
                self.get_logger().warn('상차 결과가 오지 않아 시간 초과로 출발')
                self.finish_loading()

        elif self.state == CROSSWALK_APPROACH:
            # 차선은 계속 따라가되 속도만 낮춤. 이동 중 RED 를 받으면 on_traffic 에서 바로 TRAFFIC_STOP
            follow = self.lane_follow(now)
            twist = Twist()
            twist.angular.z = follow.angular.z
            twist.linear.x = min(follow.linear.x, C.CROSSWALK_APPROACH_SPEED)  # 차선을 놓쳐 정지면 0 그대로
            red = self.red_recent(now)
            near = self.crosswalk_b(now)
            if not self.crosswalk_near_seen and self.crosswalk_pair_seen(now):
                # 바로 앞·건너편 횡단보도가 함께 보였음 → 이제부터 건너편 상자 b 로 정지 자리를 잼
                self.get_logger().info('횡단보도 두 개 함께 보임 → 건너편 기준으로 정지 준비')
                self.crosswalk_near_seen = True
            if near is not None and (self.cw_near_only_max is None or near > self.cw_near_only_max):
                self.cw_near_only_max = near
            if red:
                # 빨간불: 바로 앞 횡단보도(가장 가까운 상자)가 CROSSWALK_RED_STOP_B 에 오면 (신호등이 화면에 남는 자리)
                stop_b, b = C.CROSSWALK_RED_STOP_B, near
            else:
                # 바로 앞 횡단보도를 본 뒤, 건너편 횡단보도(그보다 위 상자)가 CROSSWALK_STOP_B 에 오면
                stop_b = C.CROSSWALK_STOP_B
                b = self.crosswalk_b(now, below=C.CROSSWALK_NEAR_SEEN_B) if self.crosswalk_near_seen else None
            if self.crosswalk_creep_end is not None:
                # 건너편 기준에 닿은 뒤 정해진 거리만큼 더 가는 중. 그사이 빨간불이면 바로 섬 (신호등이 화면 밖으로 나가지 않게)
                if red or self.odom_m >= self.crosswalk_creep_end:
                    self.get_logger().warn('횡단보도 더 다가가기 끝 → 정지' + (' (빨간불)' if red else ''))
                    self.set_state(TRAFFIC_STOP if red else CROSSWALK_STOP)
                    twist = Twist()
            elif b is not None and b >= stop_b:
                if not red and C.CROSSWALK_STOP_EXTRA_M > 0:
                    self.get_logger().warn(f'횡단보도 b={b:.2f} ≥ {stop_b} (건너편 기준) → {C.CROSSWALK_STOP_EXTRA_M:.2f}m 더 간 뒤 정지')
                    self.crosswalk_creep_end = self.odom_m + C.CROSSWALK_STOP_EXTRA_M   # 2026-11-16: 시간 → 거리
                else:
                    self.get_logger().warn(f'횡단보도 b={b:.2f} ≥ {stop_b} → 정지' + (' (빨간불)' if red else ' (건너편 기준)'))
                    self.set_state(TRAFFIC_STOP if red else CROSSWALK_STOP)
                    twist = Twist()
            elif (C.CROSSWALK_NEAR_ONLY_STOP and not red and not self.crosswalk_near_seen
                  and self.cw_near_only_max is not None and self.cw_near_only_max >= C.CROSSWALK_NEAR_SEEN_B
                  and self.moved_in_state() >= C.CROSSWALK_NEAR_ONLY_AFTER_M):
                # 2026-11-17: 비스듬히 들어와 건너편이 안 보여도, 가까운 횡단보도가 바로 앞이면 섬 (규정 6)
                self.get_logger().warn(f'횡단보도 하나만 가까이 보임 (b={self.cw_near_only_max:.2f} ≥ {C.CROSSWALK_NEAR_SEEN_B}, '
                                       f'건너편 안 보임) → 그 자리에서 정지')
                self.set_state(CROSSWALK_STOP)
                twist = Twist()
            elif self.moved_in_state() >= C.CROSSWALK_APPROACH_MAX_M:   # 2026-11-16: 시간 → 간 거리
                if red or self.crosswalk_near_seen:
                    # 상자를 놓쳤거나 기준까지 안 옴 → 거리 상한으로 정지
                    self.get_logger().warn(f'횡단보도 다가가기 거리 상한 → 정지 (가까운 b={near}, 두 개 봄={self.crosswalk_near_seen})')
                    self.set_state(TRAFFIC_STOP if red else CROSSWALK_STOP)
                    twist = Twist()
                else:
                    # 두 횡단보도가 함께 보인 적이 없음 → 교차로 앞 횡단보도가 아니라고 보고 서지 않고 계속 주행
                    # (2026-11-10 저녁: 교차로 건너편 횡단보도 앞에서 선 일. 사용자 요청 '둘 다 보일 때만 정지')
                    self.get_logger().warn(f'횡단보도 두 개가 함께 안 보임 → 서지 않고 주행 (가까운 b={near})')
                    self.start_crosswalk_cooldown()
                    self.set_state(DRIVE)
                    self.after_stop(now)   # 우회전 표지판을 기억 중이면 여기서 47cm → 90°

        elif self.state == CROSSWALK_STOP:
            if self.elapsed() >= C.CROSSWALK_STOP_SEC:
                self.start_crosswalk_cooldown()
                self.set_state(TRAFFIC_STOP if self.red_recent(now) else DRIVE)
                self.after_stop(now)       # DRIVE 로 갔을 때만 동작 (빨간불이면 초록 뒤 go_green 에서)

        elif self.state == TRAFFIC_STOP:
            # GREEN 을 받으면 on_traffic 에서 DRIVE 로.
            # 신호등이 화면에 안 보이면(너무 다가가 화면 밖) 천천히 뒤로 가서 다시 보이게 한다 (상한 TRAFFIC_BACKUP_MAX_M)
            lost = now - self.last_light_seen
            red_ago = now - max(self.lamp_seen['red'], self.last_red_time)
            if C.TRAFFIC_GIVEUP_SEC > 0 and self.elapsed() > C.TRAFFIC_GIVEUP_SEC and red_ago > C.TRAFFIC_GIVEUP_SEC:
                # 빨간불 증거가 오래 없음 (오인식으로 섰거나 신호등이 영영 안 보임): 영원히 서 있지 않게 출발
                # (2026-11-11 10:03: 손을 빨간 불빛으로 보고 TRAFFIC_STOP)
                self.go_green(now, f'빨간불을 {C.TRAFFIC_GIVEUP_SEC:.0f}초 넘게 못 봄')
            elif (ObjectsInfo is not None and self.elapsed() > C.TRAFFIC_LOST_SEC and lost > C.TRAFFIC_LOST_SEC
                    and self.traffic_backed < C.TRAFFIC_BACKUP_MAX_M):
                self.get_logger().warn(f'신호 대기 중 신호등이 {min(lost, 99):.1f}초 안 보임 → 뒤로',
                                       throttle_duration_sec=1.0)
                twist.linear.x = -C.TRAFFIC_BACKUP_SPEED
                self.traffic_backed += C.TRAFFIC_BACKUP_SPEED / C.CONTROL_HZ   # 간 거리(m)

        elif self.state == SIGN_STOP:
            if self.elapsed() >= C.STOP_SIGN_SEC:
                self.set_state(DRIVE)

        elif self.state == MANEUVER:
            twist = self.run_maneuver(now)

        elif self.state == PARK_APPROACH:
            twist = self.park_approach(now)

        elif self.state == PARK_STRAFE:
            twist = self.park_strafe(now)

        elif self.state == PARK_LINE:
            twist = self.park_line_final(now)

        elif self.state == SIGN_ALIGN:
            twist = self.sign_align(now)

        elif self.state == PARKED:
            pass

        if self.state not in (DRIVE, CROSSWALK_APPROACH):
            # 차선 추종이 안 도는 상태에서도 결과 영상(상태 글)을 계속 보냄
            # 2026-11-10: 서 있거나 회전 중이면 영상이 마지막 DRIVE 장면에서 멈춰 상태가 항상 DRIVE 로 보였음
            self.publish_view(now)
        self.publish_cmd(twist)

    def publish_view(self, now):
        """차선 계산 없이 카메라 영상에 상태·인식 상자·배터리만 그려 보냄 (구독자 있을 때, 새 프레임만)."""
        if self.result_pub.get_subscription_count() == 0:
            return
        img_msg = self.latest_image
        if img_msg is None or img_msg is self.viewed_image:
            return
        self.viewed_image = img_msg
        img = np.array(self.bridge.imgmsg_to_cv2(img_msg, 'rgb8'), dtype=np.uint8)  # 복사본에 그림
        self.draw_battery(img, now)
        self.draw_overlay(img, now)
        self.result_pub.publish(self.bridge.cv2_to_imgmsg(img, 'rgb8'))

    def run_maneuver(self, now):
        # 2026-11-16: 시간이 지나면 끝 → 센 거리·각도가 목표에 닿으면 끝 (끝에 가까우면 감속, 시간 상한은 안전용)
        while self.maneuver_steps:
            step = self.maneuver_steps[0]
            cmd, done, why = step_command(step, self.odom, now, C.MANEUVER_BRAKE_LINEAR, C.MANEUVER_BRAKE_ANGULAR,
                                          C.MANEUVER_MIN_LINEAR, C.MANEUVER_MIN_ANGULAR,
                                          C.MANEUVER_TIMEOUT_FACTOR, C.MANEUVER_TIMEOUT_EXTRA)
            if not done:
                t = Twist()
                t.linear.x, t.linear.y, t.angular.z = cmd
                return t
            log = self.get_logger().warn if why.startswith('timeout') else self.get_logger().info
            log(f'동작 단계 끝 {step} ({why}, {now - step.t0:.2f}초)')
            self.maneuver_steps.pop(0)
        # 모든 단계 끝
        if self.maneuver_led_off:
            self.send_led('TURN OFF')
        self.pid.clear()
        # 회전 뒤에는 선 위치가 크게 바뀌므로 추적을 버리고 바깥 선(가장 왼쪽)부터 다시 잡는다
        if self.maneuver_kind == 'ARROW' and C.AFTER_ARROW_STRICT_FRAMES > 0:
            # 2026-11-16 22:19: 바닥 우회전 뒤 화면 오른쪽의 다른 노란 선을 잡아 길을 잃음 → 한동안 왼쪽 선만
            self.lane.reset(strict_frames=C.AFTER_ARROW_STRICT_FRAMES)
            self.after_arrow_until = now + C.AFTER_ARROW_STRICT_FRAMES / 15.0
            self.after_arrow_spin_start = None
            self.get_logger().info(f'바닥 우회전 끝 → {C.AFTER_ARROW_STRICT_FRAMES}프레임 동안 화면 왼쪽 노란 선만 잡음')
        elif self.maneuver_kind == 'STRAIGHT' and C.AFTER_STRAIGHT_STRICT_FRAMES > 0:
            # 2026-11-17 16:54: 직진 동작 끝 = 횡단보도 위라 왼쪽 선이 없고 오른쪽 초록 섬 테두리만 보여 그 선을 잡고 우회전함
            self.lane.reset(strict_frames=C.AFTER_STRAIGHT_STRICT_FRAMES)
            self.after_straight_until_m = self.odom_m + C.AFTER_STRAIGHT_BLIND_M
            self.get_logger().info(f'직진 표지판 끝 → {C.AFTER_STRAIGHT_STRICT_FRAMES}프레임 동안 화면 왼쪽 노란 선만 잡음, '
                                   f'{C.AFTER_STRAIGHT_BLIND_M:.2f}m 까지 선 없으면 직진')
        else:
            self.lane.reset()
        self.turn_right_count = 0
        self.curve_hold_count = 0
        self.lane_lost = False
        if self.maneuver_no_left_m > 0:
            self.no_left_until_m = self.odom_m + self.maneuver_no_left_m
            self.get_logger().info(f'우회전 끝 → {self.maneuver_no_left_m:.2f}m 동안 왼쪽으로 안 꺾음')
        if self.maneuver_after == PARKED:
            self.send_led('PARKED')  # 규정 11: D 가 전체 LED 점멸
        if self.crosswalk_pending and self.maneuver_after == DRIVE:
            self.crosswalk_pending = False
            self.set_state(CROSSWALK_APPROACH if C.CROSSWALK_APPROACH_MAX_M > 0 else CROSSWALK_STOP)
            return Twist()
        if self.maneuver_kind == 'RIGHT_SIGN' and C.SIGN_ALIGN_CROSSWALK and self.maneuver_after == DRIVE:
            # 2026-11-16 20:45: 우회전 표지판 직후 각도가 이상함 → 횡단보도 줄로 제자리에서 방향 맞춘 뒤 주행
            self.park_align = None
            self.sign_align_settled = None
            self.set_state(SIGN_ALIGN)
            return Twist()
        self.set_state(self.maneuver_after)
        return Twist()

    def sign_align(self, now):
        """우회전 표지판 회전 직후: 횡단보도 줄이 화면에서 수평이 되게 제자리에서만 돌림 (park_align_steer 와 같은 측정)."""
        a = self.park_align_steer(now)
        al = self.park_align
        if a is not None and al is not None and abs(al[1]) > C.SIGN_ALIGN_MAX_DEG:
            a = None                      # 너무 크게 기운 값은 잘못 잰 것으로 봄
        reason = None
        if a is None and self.elapsed() >= C.SIGN_ALIGN_WAIT_SEC:
            reason = '횡단보도 줄이 안 보임'
        elif self.elapsed() >= C.SIGN_ALIGN_MAX_SEC:
            reason = '시간 상한'
        elif a == 0.0:
            if self.sign_align_settled is None:
                self.sign_align_settled = now
            elif now - self.sign_align_settled >= C.SIGN_ALIGN_SETTLE_SEC:
                reason = '맞음'
        else:
            self.sign_align_settled = None
        if reason is not None:
            deg = '-' if al is None else f'{al[1]:+.1f}°'
            self.get_logger().warn(f'[우회전 표지판 정렬] 끝 ({reason}, 줄 각도 {deg}, {self.elapsed():.1f}초) → 주행')
            self.set_state(DRIVE)
            return Twist()
        t = Twist()
        if a:
            t.angular.z = a
            self.get_logger().info(f'[우회전 표지판 정렬] 줄 평균 {al[1]:+.1f}° → 제자리 {a:+.2f}', throttle_duration_sec=0.3)
        return t

    def lane_follow(self, now):
        if self.latest_image is None or now - self.latest_image_time > C.IMAGE_TIMEOUT_SEC:
            # 카메라 영상이 오래 안 오면 앞을 못 보므로 정지 (규정 1)
            self.get_logger().warn('카메라 영상 없음 → 정지', throttle_duration_sec=2.0)
            self.pid.clear()
            return Twist()
        if self.latest_image is self.processed_image:
            # 새 프레임이 아직 안 옴 (늦게 오는 중): 멈추지 않고 직전 명령 유지
            return self.last_follow_twist
        self.processed_image = self.latest_image
        self.last_follow_twist = self._lane_follow_frame(now)
        return self.last_follow_twist

    def _lane_follow_frame(self, now):
        rgb = np.asarray(self.bridge.imgmsg_to_cv2(self.latest_image, 'rgb8'), dtype=np.uint8)
        binary = self.lane.get_binary(rgb)
        result, _angle, lane_x = self.lane(binary, rgb.copy(), glare_rgb=rgb if C.LANE_GLARE_FALLBACK else None)
        if self.lane.used_glare:
            self.get_logger().info('빛반사 기준으로 노란 선 찾음', throttle_duration_sec=1.0)
        if lane_x >= 0:
            self.lane_found_since_start = True

        if self.result_pub.get_subscription_count() > 0:
            self.draw_battery(result, now)
            self.draw_overlay(result, now)
            self.result_pub.publish(self.bridge.cv2_to_imgmsg(result, 'rgb8'))

        no_left = self.no_left_active()
        self.lane_lost = lane_x < 0
        if lane_x >= 0:
            if self.arrow_spin_start is not None:
                self.arrow_spin_used += abs(self.odom.yaw - self.arrow_spin_start)   # 찾기로 돈 각도는 합쳐서 셈
            self.arrow_spin_start = None
            self.last_lane_m = self.odom_m
            self.last_seen_x = lane_x
            if self.lost_rec is not None:
                self.get_logger().warn(f'[차선 되찾기] 선 찾음 ({self.lost_rec["phase"]} 단계, x={lane_x:.0f}) → 차선 주행')
                self.lost_rec = None
                self.lost_rec_end_m = self.odom_m
                self.pid.clear()
        if lane_x < 0:
            if now < getattr(self, 'after_arrow_until', -1e9):
                # 2026-11-16 22:19: 바닥 우회전 뒤 왼쪽 선이 아직 안 보임 (벽 쪽을 봄) → 제자리에서 오른쪽으로 천천히 찾기 (최대 60°)
                if self.after_arrow_spin_start is None:
                    self.after_arrow_spin_start = self.odom.yaw
                if abs(self.odom.yaw - self.after_arrow_spin_start) < C.AFTER_ARROW_SPIN_MAX:
                    self.get_logger().warn('바닥 우회전 뒤 왼쪽 선 없음 → 제자리 오른쪽으로 찾기', throttle_duration_sec=1.0)
                    t = Twist()
                    t.angular.z = -abs(C.AFTER_ARROW_SPIN_ANGULAR)
                    return t
            if self.odom_m < self.after_straight_until_m:
                # 직진 표지판 뒤 교차로 안: 왼쪽 선이 아직 안 보임 (오른쪽 선은 일부러 안 잡음) → 서거나 뒤로 가지 않고 직진
                self.get_logger().warn('직진 표지판 뒤 왼쪽 선 아직 없음 → 직진', throttle_duration_sec=1.0)
                self.last_lane_time = now          # 교차로를 다 지난 뒤부터 차선 놓침 유예를 셈
                self.last_lane_m = self.odom_m
                t = Twist()
                t.linear.x = self.lane_speed()
                return t
            if no_left:
                # 우회전 뒤 갈림길 앞: 왼쪽 선이 끊겨 있으므로 서지 않고 직진 (AFTER_RIGHT_NO_LEFT_M 안에서만)
                self.get_logger().warn('우회전 뒤 차선 놓침 → 직진', throttle_duration_sec=1.0)
                t = Twist()
                t.linear.x = self.lane_speed()
                return t
            if (not self.lane_found_since_start and self.drive_start_t is not None
                    and self.odom_m - self.drive_start_odom < C.LANE_START_BLIND_M):   # 2026-11-16: 시간 → 간 거리
                # 출발 직후 왼쪽 선을 아직 못 잡음 (오른쪽 선은 일부러 안 잡음): 서 있으면 규정 2(10초) → 천천히 직진하며 찾음
                self.get_logger().warn('출발 직후 왼쪽 선 아직 없음 → 천천히 직진', throttle_duration_sec=1.0)
                t = Twist()
                t.linear.x = C.SLOW_SPEED
                return t
            # 차선을 놓침: 잠깐은 마지막 명령 유지, 길어지면 정지 (규정 1)
            lost_for = now - self.last_lane_time
            lost_m = self.odom_m - self.last_lane_m
            # 2026-11-16: 놓친 채 간 거리 LANE_LOST_GRACE_M 까지 (빠를수록 짧은 시간), 천천히·서 있으면 시간 상한
            if lost_for < C.LANE_LOST_GRACE_SEC and lost_m < C.LANE_LOST_GRACE_M:
                return self.last_lane_twist
            if self.arrow_led_off_odom is not None and C.ARROW_LOST_SPIN_ANGLE > 0:
                # 바닥 화살표 우회전 중 선이 차선 영역 아래로 빠짐 (벽 앞, 17:24 영상 18~22초 영영 정지)
                # → 제자리에서 오른쪽으로 천천히 돌며 선을 다시 찾음 (최대 ARROW_LOST_SPIN_ANGLE)
                if self.arrow_spin_start is None:
                    self.arrow_spin_start = self.odom.yaw
                spun = abs(self.odom.yaw - self.arrow_spin_start)
                if (spun < C.ARROW_LOST_SPIN_ANGLE and self.arrow_spin_used + spun < C.ARROW_LOST_SPIN_TOTAL   # 시간 → 돈 각도, 합 상한
                        and self.arrow_turned() < C.ARROW_MAX_TURN):
                    self.get_logger().warn('화살표 우회전 중 차선 놓침 → 제자리 오른쪽으로 찾기', throttle_duration_sec=1.0)
                    t = Twist()
                    t.angular.z = -abs(C.ARROW_LOST_SPIN_ANGULAR)
                    return t
                # 2026-11-16: 찾기·회전 상한을 다 써도 서 있지 않음 (서 있으면 화살표 모드가 안 끝나 DRIVE 인 채로 멈춤) → 천천히 직진
                self.get_logger().warn('화살표 우회전 중 차선 놓침 (회전 상한) → 천천히 직진하며 찾기', throttle_duration_sec=1.0)
                t = Twist()
                t.linear.x = C.ARROW_LOST_CREEP_SPEED
                return t
            if C.LANE_RIGHT_TURN and self.turn_right_count >= C.LANE_TURN_RIGHT_COUNT and lost_for < C.LANE_LOST_TURN_SEC:
                # 오른쪽 커브 도중에 놓침: 서면 화면이 안 바뀌어 다시 못 찾으므로 천천히 계속 돈다
                self.get_logger().warn('우회전 중 차선 놓침 → 천천히 계속 회전', throttle_duration_sec=1.0)
                if C.RIGHT_TURN_PIVOT:
                    return self.pivot_right_twist()
                t = Twist()
                t.linear.x = C.LANE_LOST_TURN_LINEAR
                t.angular.z = C.TURN_RIGHT_ANGULAR
                return t
            if C.LOST_RECOVER and self.state == DRIVE:
                t = self.lost_recover_twist()
                if t is not None:
                    return t
            self.get_logger().warn(f'차선 놓침 {lost_for:.1f}초 → 정지', throttle_duration_sec=1.0)
            self.pid.clear()
            return Twist()

        twist = Twist()
        twist.linear.x = self.lane_speed()
        k = self.steer_scale()   # 조향을 곡률로: 0.1 에서 맞춘 rad/s × (속도 ÷ 0.1) → 같은 반지름 (0.1 이면 1)
        setpoint = self.lane_setpoint()
        if setpoint != self.pid.setpoint:
            self.pid.setpoint = setpoint
            self.pid.clear()     # 목표가 바뀐 프레임에 미분 항이 튀지 않게
        self.turn_right_count = self.turn_right_count + 1 if lane_x > C.LANE_TURN_RIGHT_X else 0
        if C.LANE_RIGHT_TURN and self.turn_right_count >= C.LANE_TURN_RIGHT_COUNT:
            # 오른쪽 커브: 연속으로 확인됐을 때만 강한 우회전 (한두 프레임 잘못 잡힌 선에 끌려가지 않게)
            if C.RIGHT_TURN_PIVOT:
                twist = self.pivot_right_twist()   # 오른쪽 바퀴를 축으로 (섬 쪽 바퀴가 앞으로 안 나감)
            else:
                twist.angular.z = C.TURN_RIGHT_ANGULAR
        else:
            # 게인은 덜 키우고(steer_gain) 한계만 속도에 비례(k) → 흔들림 줄이고 가장 급한 커브 반지름은 그대로
            twist.angular.z = clamp(self.steer_gain() * self.pid.update(lane_x),
                                    -k * C.PID_OUTPUT_LIMIT, k * C.PID_OUTPUT_LIMIT)
            if self.arrow_led_off_odom is not None:
                self.arrow_settle = self.arrow_settle + 1 if abs(lane_x - setpoint) <= C.ARROW_SETTLE_PX else 0
                # 2026-11-16 21:13: 목표 60 → 105 로 바뀌며 왼쪽(벽)으로 먼저 꺾어 선을 놓치던 것 → 왼쪽은 조금만
                twist.angular.z = min(twist.angular.z, k * C.ARROW_MAX_LEFT)
                if self.arrow_turned() >= C.ARROW_MAX_TURN:
                    # 2026-11-16: 이미 110° 넘게 돎 → 더 오른쪽으로 꺾지 않음. 처음 닿을 때 잡고 있던 선을 버리고 바깥 선부터 다시
                    if not self.arrow_cap_hit:
                        self.arrow_cap_hit = True
                        self.get_logger().warn(f'화살표 우회전 {self.arrow_turned() * 57.3:.0f}° 돎 (상한) → 오른쪽 조향 멈춤, '
                                               f'선 다시 잡기 (x={lane_x:.0f})')
                        self.lane.reset()
                        self.pid.clear()
                    twist.angular.z = max(twist.angular.z, 0.0)
                # 2026-11-16 15:01: 상차 뒤 화살표 우회전에서 벽 쪽 먼 노란 선을 잡고 크게 꺾어 길을 잃음 → 다음 주행에서 원인 보려고 기록
                self.get_logger().info(f'[화살표 차선] x={lane_x:.0f} 목표={setpoint} 조향={twist.angular.z:+.2f} '
                                       f'남은 {self.arrow_led_off_odom - self.odom_m:.2f}m 자리잡음 {self.arrow_settle} '
                                       f'돈 각도 {self.arrow_turned() * 57.3:.0f}°',
                                       throttle_duration_sec=0.2)
        hold_x = C.LANE_SETPOINT_X + C.RIGHT_CURVE_HOLD_MARGIN
        self.curve_hold_count = self.curve_hold_count + 1 if lane_x > hold_x else 0
        if C.LANE_RIGHT_TURN and C.RIGHT_CURVE_SPIN and not no_left and lane_x > hold_x:
            # 오른쪽 커브 앞: 미리 꺾지 않고 직진 → 기준에 닿으면 DRIVE 에서 '더 직진 → 제자리 90°' (2026-11-10 저녁 주행)
            twist.angular.z = 0.0
            twist.linear.x = self.lane_speed()
        if no_left:
            # 우회전 뒤: 왼쪽 선이 갈림길로 휘어 들어가도 따라 꺾지 않음.
            # 오른쪽도 약하게만: 표지판 회전 뒤 강한 우회전이 이어져 거의 유턴했음 (2026-11-10 14:47 주행)
            twist.angular.z = clamp(twist.angular.z, -k * C.AFTER_RIGHT_MAX_RIGHT, k * C.AFTER_RIGHT_MAX_LEFT)

        self.last_lane_twist = twist
        self.last_lane_time = now
        return twist

    def lost_recover_twist(self):
        """차선 놓침 되찾기 (2026-11-17, config LOST_* 설명). 낼 명령, 또는 포기면 None (→ 정지)."""
        r = self.lost_rec
        if r is None:
            if self.odom_m - self.lost_rec_end_m > C.LOST_RECOVER_RESET_M:
                self.lost_rec_count = 0       # 되찾은 뒤 충분히 달렸으면 새로 셈
            if self.lost_rec_count >= C.LOST_RECOVER_MAX:
                self.get_logger().warn(f'[차선 되찾기] {C.LOST_RECOVER_MAX}번 해도 같은 곳에서 또 놓침 → 정지',
                                       throttle_duration_sec=2.0)
                return None
            self.lost_rec_count += 1
            left = self.last_seen_x < self.pid.setpoint
            r = self.lost_rec = {'phase': 'back', 'back0': self.odom.backward_m, 'yaw0': self.odom.yaw,
                                 'dir': 1.0 if left else -1.0}
            self.lane.reset()                 # 추적을 버리고 바깥 선(가장 왼쪽)부터 다시
            self.pid.clear()
            self.get_logger().warn(f'[차선 되찾기] {self.lost_rec_count}번째 (마지막 선 x={self.last_seen_x:.0f}): '
                                   f'뒤로 {C.LOST_BACK_M:.2f}m → 없으면 {"왼" if left else "오른"}쪽으로 '
                                   f'{C.LOST_SPIN_ANGLE * 57.3:.0f}° 돌며 찾기')
        if r['phase'] == 'back':
            if self.odom.backward_m - r['back0'] < C.LOST_BACK_M:
                t = Twist()
                t.linear.x = -abs(C.LOST_BACK_SPEED)
                return t
            r['phase'] = 'spin'
            r['yaw0'] = self.odom.yaw
            self.get_logger().warn('[차선 되찾기] 뒤로 가도 선 없음 → 제자리 회전')
        if r['phase'] == 'spin':
            if abs(self.odom.yaw - r['yaw0']) < C.LOST_SPIN_ANGLE:
                t = Twist()
                t.angular.z = r['dir'] * abs(C.LOST_SPIN_ANGULAR)
                return t
            r['phase'] = 'done'
            self.get_logger().warn('[차선 되찾기] 돌아도 선 없음 → 정지')
        return None

    def check_parent_alive(self):
        """launch 가 먼저 죽으면(예: Ctrl+C 때 tee 가 죽어 launch 가 멈춤) 이 노드만 남아 계속 달릴 수 있음 → 정지·종료."""
        if os.getppid() != self.parent_pid:
            self.get_logger().error('launch(부모 프로세스)가 사라짐 → 정지하고 종료')
            raise KeyboardInterrupt

    @staticmethod
    def pivot_right_twist():
        """오른쪽 바퀴를 축으로 우회전: 오른쪽 바퀴 속도가 0 이 되게 앞 속도 = |회전| × PIVOT_OFFSET_M."""
        t = Twist()
        t.angular.z = C.PIVOT_RIGHT_ANGULAR
        t.linear.x = abs(C.PIVOT_RIGHT_ANGULAR) * C.PIVOT_OFFSET_M
        return t

    def publish_cmd(self, twist):
        now = time.monotonic()
        dt = 0.0 if self.last_pub_t is None else min(0.2, now - self.last_pub_t)   # 주기가 밀려도 한 번에 크게 안 바뀌게
        self.last_pub_t = now
        vx = clamp(twist.linear.x, -C.MAX_LINEAR, C.MAX_LINEAR)  # 음수 = 뒤로 (신호등 다시 보기)
        vy = clamp(twist.linear.y, -C.MAX_LINEAR, C.MAX_LINEAR)
        wz = clamp(twist.angular.z, -C.MAX_ANGULAR, C.MAX_ANGULAR)
        # 2026-11-16: 가속·감속 기울기 제한 (메카넘 미끄러짐 방지, 센 거리가 실제와 맞게)
        px, py, pw = self.cmd_prev
        vx = ramp(px, vx, C.ACCEL_LINEAR, C.DECEL_LINEAR, dt)
        vy = ramp(py, vy, C.ACCEL_LINEAR, C.DECEL_LINEAR, dt)
        wz = ramp(pw, wz, C.ACCEL_ANGULAR, C.DECEL_ANGULAR, dt)
        self.cmd_prev = (vx, vy, wz)
        # 간 거리·돈 각도 (보낸 명령 기준 추정. 엔코더·IMU 를 읽게 되면 여기서 바꿈)
        self.odom.integrate(vx, vy, wz, dt, now)
        out = Twist()                     # 받은 twist 는 last_lane_twist 등으로 다시 쓰이므로 고치지 않음
        out.linear.x, out.linear.y, out.angular.z = float(vx), float(vy), float(wz)
        self.cmd_pub.publish(out)
        self.check_board_motion(now, vx)

    def on_motor(self, msg):
        if self.motor_last_t < 0:
            self.get_logger().info(f'[보드 진단] 바퀴 명령 첫 수신 (바퀴 {len(getattr(msg, "data", []))}개)')
        self.motor_last_t = time.monotonic()
        self.motor_count += 1
        vals = [abs(float(getattr(m, 'rps', 0.0))) for m in getattr(msg, 'data', [])]
        self.motor_last_max = max(vals) if vals else 0.0

    def check_board_motion(self, now, vx):
        """우리가 앞으로 가라고 하는데(vx > 0.05) 바퀴 명령이 안 오거나 0 이면 [보드 진단] 로그 (원인 가르기용, 동작은 안 바꿈)."""
        if MotorsState is None:
            return
        if vx <= 0.05:
            self.forward_since = None
            return
        if self.forward_since is None:
            self.forward_since = now
            self.motor_count = 0
            return
        if now - self.forward_since < C.BOARD_CHECK_SEC or now - self.board_log_t < 2.0:
            return
        no_msg = now - self.motor_last_t > 0.5
        zero = self.motor_last_max < 0.05
        if no_msg or zero:
            self.board_log_t = now
            self.get_logger().error(
                f'[보드 진단] 앞으로 {vx:.2f} 명령 {now - self.forward_since:.1f}초째인데 바퀴 명령 '
                f'{"안 옴 (마지막 " + f"{now - self.motor_last_t:.1f}초 전)" if no_msg else "0 (rps " + f"{self.motor_last_max:.2f})"} '
                f'→ odom_publisher 쪽. (바퀴 명령이 정상인데 안 움직이면 이 줄이 안 뜸 → 보드·모터 쪽)')

    def stop_robot(self):
        """끌 때 정지: cmd_vel 0 + 보드 바퀴 명령(set_motor)에도 직접 0 (odom_publisher 가 먼저 꺼져도 멈추게, 2026-11-16)."""
        zero_motor = None
        if self.motor_stop_pub is not None:
            try:
                zero_motor = MotorsState(data=[MotorState(id=i, rps=0.0) for i in C.MOTOR_IDS])
            except Exception as e:
                print(f'[car_drive] 바퀴 0 명령 만들기 실패: {e}')
        for _ in range(5):
            try:
                if zero_motor is not None:
                    self.motor_stop_pub.publish(zero_motor)   # 먼저 보드에 직접 (odom_publisher 를 거치지 않음)
                self.cmd_pub.publish(Twist())
            except Exception as e:  # 컨텍스트가 이미 닫힌 경우
                print(f'[car_drive] 정지 명령 전송 실패: {e}')
                return
            time.sleep(0.03)


def main():
    # rclpy 기본 SIGINT 처리는 컨텍스트를 먼저 닫아서 finally 의 정지 명령이 안 나갈 수 있다.
    # → rclpy 신호 처리를 끄고 파이썬 KeyboardInterrupt 로 받은 뒤 정지 명령을 보낸다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def on_signal(signum, _frame):
        # 2026-11-17: Ctrl+C 뒤에도 차가 계속 달림 (로그: launch 'user interrupted' 뒤 4초 넘게 drive_node 가 주행·상태 바꿈)
        # → 신호를 받았는지 로그로 남기고, launch 가 5초 뒤 보내는 SIGTERM 에도 정지 명령을 보낸 뒤 끝냄 (예전에는 SIGTERM 이면 정지 없이 죽음)
        print(f'[car_drive] 종료 신호 {signal.Signals(signum).name} 받음 → 정지', flush=True)
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    node = DriveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 정지 명령을 보내는 동안 두 번째 신호(launch 가 다시 보내는 SIGINT 등)에 끊기지 않게
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.stop_robot()  # Ctrl+C 시 반드시 정지
        print('[car_drive] 정지 명령 보냄', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
