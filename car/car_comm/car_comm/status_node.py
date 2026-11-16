#!/usr/bin/env python3
# 확장보드 부저로 상차·주차 상태를 소리로 알려 주기 (D 성완)
# - 로봇팔이 "멈춰" 요청을 보내 통신이 됐을 때 → "딩-동"
# - 공을 잘 받았을 때 (/arm/load_result "success") → "도-미-솔-도"
# - 주차할 때 (옆으로 미끄러지는 주차 동작이 시작되면) → 환희의 송가 첫 소절
# 노트북 없이 귀로 진행 상황을 알 수 있게 하는 편의 기능 (점수와 무관).
# 차 혼자 내는 소리라 원격 조종 금지(로봇 2)와 상관없고,
# LED·주행 명령은 건드리지 않아(듣기만) 주행 4·7·11에 영향 없다.
#
# 11-16: 작은 화면(OLED)은 차에 부품이 없어서 뺐고, 인식할 때마다 나던 소리는 시끄러워서 뺐다.
#
# 확인한 것 (2026-11-16, chocopi 컨테이너 소스에서 읽음):
#   BuzzerState{uint16 freq, float32 on_time, float32 off_time, uint16 repeat}
#   확장보드 노드(ros_robot_controller)가 켜져 있어야 소리가 난다 (C의 주행 launch가 켬)

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import Empty, String
from ros_robot_controller_msgs.msg import BuzzerState, ButtonState

from car_comm.topics import T

BUZZER_TOPIC = "/ros_robot_controller/set_buzzer"
CMD_VEL_TOPIC = "/controller/cmd_vel"       # led_node와 같은 값 (11-09 실기 확인)

# 출발 버튼 = 새 주행 시작 → 처음 상태로 초기화 (C의 drive_node가 주차 뒤 RESET을 안 보내므로)
# 아래 값은 C의 car_control/config.py와 같게 맞춘다 (바뀌면 같이 바꿀 것)
BUTTON_TOPIC = "/ros_robot_controller/button"
START_BUTTON_ID = 1             # KEY1
BUTTON_PRESSED_STATE = 1
BUTTON_IGNORE_SEC = 2.0         # 켜진 직후 보드가 보내는 버튼 메시지는 무시

# 주차 동작 알아보기: C의 drive_node는 주차할 때만 오른쪽 옆으로 이동한다 (PARK_STRAFE, linear.y 음수)
# 옆이동이 이 시간 이상 이어지면 "주차 중"으로 본다 (잠깐 흔들리는 명령은 무시)
STRAFE_MIN_Y = 0.05             # 이보다 빠른 옆이동만 셈 (m/s). C의 PARK_STRAFE_Y는 약 0.2
STRAFE_HOLD_SEC = 0.3           # TODO: 실기 확인 필요 (주차 때 실제로 울리는지)

# 11-16 실기: 0.2초는 울리고 0.08초·0.05초는 안 울림 → 모든 음을 0.2초 이상으로
# 음 높이 (Hz). 높은 옥타브라 작은 부저에서도 또렷하게 들림
DO, RE, MI, FA, SOL, HIGH_DO = 1047, 1175, 1319, 1397, 1568, 2093

# 멜로디 = [(높이, 길이 초), ...]
Q = 0.3                         # 4분음표 길이 (빠르기를 바꾸려면 이것만 고친다)
ARM_MELODY = [(SOL, 0.2), (HIGH_DO, 0.35)]                       # 로봇팔 통신: "딩-동"
LOADED_MELODY = [(DO, 0.2), (MI, 0.2), (SOL, 0.2), (HIGH_DO, 0.4)]  # 공 받음: 도-미-솔-도 (올라가는 기쁜 소리)
# 주차: 환희의 송가 (베토벤 9번 교향곡, 저작권 끝난 곡) 첫 소절
#   미미파솔 솔파미레 도도레미 미-.레 레--
PARK_MELODY = [(MI, Q), (MI, Q), (FA, Q), (SOL, Q),
               (SOL, Q), (FA, Q), (MI, Q), (RE, Q),
               (DO, Q), (DO, Q), (RE, Q), (MI, Q),
               (MI, Q * 1.5), (RE, Q * 0.7), (RE, Q * 2)]       # 약 5.6초
# 11-16 실기 확인: 환희의 송가·도-미-솔 잘 들림

# 음마다 끝에 쉬는 시간을 꼭 넣는다 (보드 회사 예제도 0.01초 사용)
# 11-16 실기: 쉬는 시간 0초면 소리가 안 멈춤, 0.05초 넣으니 멜로디 끝나고 저절로 멈춤 (확인)
GAP = 0.05
NO_BOARD_GRACE_SEC = 3.0        # 켜자마자는 보드 노드를 찾는 중이라 3초 기다린 뒤 경고


class StatusNode(Node):
    def __init__(self):
        super().__init__("status_node")
        topic = self.declare_parameter("cmd_vel_topic", CMD_VEL_TOPIC).value
        self.buzzer_pub = self.create_publisher(BuzzerState, BUZZER_TOPIC, 5)

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)  # 상차 토픽 규칙
        # 로봇팔 → 자동차: 정지 요청(통신 됨), 상차 결과(공 받음)
        self.create_subscription(Empty, T['TOPIC_STOP_REQUEST'], self.on_stop_request, reliable)
        self.create_subscription(String, T['TOPIC_LOAD_RESULT'], self.on_load_result, reliable)
        # 주차: 옆이동 시작(주차 중) / PARKED(혹시 옆이동을 놓쳤을 때 대비)
        self.create_subscription(Twist, topic, self.on_cmd_vel, 10)
        self.create_subscription(String, T['TOPIC_LED_CMD'], self.on_led_cmd, 10)
        # 출발 스위치(확장보드 버튼 또는 /start_switch) → 초기화
        self.create_subscription(ButtonState, BUTTON_TOPIC, self.on_button, 10)
        self.create_subscription(Empty, T['TOPIC_START_SWITCH'], lambda _: self.reset("출발 스위치"), 10)

        self.done = set()               # 이번 주행에서 이미 울린 소리 ("arm", "loaded", "park")
        self.strafe_since = None        # 옆이동이 시작된 시각
        self.notes = []                 # 앞으로 울릴 음 [(높이, 길이), ...]
        self.next_note_time = 0.0
        self.start_time = time.monotonic()
        self.board_ok = None            # 보드 노드 연결 상태 (바뀔 때만 알림)
        self.create_timer(0.05, self.update)
        self.create_timer(1.0, self.check_board)
        self.get_logger().info("부저 상태 알림 시작: 로봇팔 통신 / 공 받음 / 주차")

    # ----- 상차 -----
    def on_stop_request(self, _msg):
        self.once("arm", ARM_MELODY, "로봇팔 정지 요청 받음 (통신 됨)")

    def on_load_result(self, msg):
        # 로봇팔은 ACK가 올 때까지 1초마다 다시 보내므로 once()로 한 번만 울린다
        if msg.data.strip().lower() == "success":
            self.once("loaded", LOADED_MELODY, "공 받음 (success)")

    # ----- 주차 -----
    def on_cmd_vel(self, msg):
        now = time.monotonic()
        strafing = msg.linear.y < -STRAFE_MIN_Y          # 오른쪽 옆이동 (음수 = 오른쪽)
        if not strafing:
            self.strafe_since = None
            return
        if self.strafe_since is None:
            self.strafe_since = now
        elif now - self.strafe_since >= STRAFE_HOLD_SEC:
            self.once("park", PARK_MELODY, "주차 동작 시작 (옆이동)")

    def on_led_cmd(self, msg):
        cmd = msg.data.strip().upper()
        if cmd == "PARKED":
            self.once("park", PARK_MELODY, "주차 완료 (옆이동 때 못 울렸으면 지금)")
        elif cmd == "RESET":
            self.reset("RESET 요청")

    # ----- 초기화 -----
    def on_button(self, msg):
        # C의 drive_node와 같은 규칙으로 "출발 버튼 눌림"을 알아본다
        if time.monotonic() - self.start_time < BUTTON_IGNORE_SEC:
            return                       # 켜진 직후 보드 초기 메시지
        if msg.id == START_BUTTON_ID and msg.state == BUTTON_PRESSED_STATE:
            self.reset("출발 버튼")

    def reset(self, why):
        # 새 주행 시작: 이번 주행에서 울린 기록을 지운다
        if self.done:
            self.get_logger().info(f"초기화 ({why}) → 새 주행에서 다시 소리를 냅니다")
        self.done.clear()
        self.strafe_since = None

    # ----- 소리 -----
    def once(self, key, melody, why):
        # 주행 한 번에 같은 소리는 한 번만
        if key in self.done:
            return
        self.done.add(key)
        self.get_logger().info(f"소리: {why}")
        self.play(melody)

    def play(self, notes):
        self.notes = list(notes)         # 새 소리가 앞 소리를 대신함
        self.next_note_time = 0.0

    def buzz(self, freq, sec):
        # sec초 울리고 GAP초 쉬기를 1번 (쉬는 시간이 0이면 안 멈출 수 있음)
        self.buzzer_pub.publish(BuzzerState(freq=freq, on_time=sec, off_time=GAP, repeat=1))

    def update(self):
        # 0.05초마다: 울릴 음이 있으면 하나씩 차례로 보냄
        now = time.monotonic()
        if self.notes and now >= self.next_note_time:
            freq, sec = self.notes.pop(0)
            self.buzz(freq, sec)
            self.next_note_time = now + sec + GAP      # 앞 음이 끝나고 쉰 뒤 다음 음

    def check_board(self):
        # 1초마다: 부저 명령을 받아 줄 보드 노드가 있는지 확인
        if time.monotonic() - self.start_time < NO_BOARD_GRACE_SEC:
            return                       # 막 켜진 참이라 아직 판단하지 않음
        ok = self.buzzer_pub.get_subscription_count() > 0
        if ok and self.board_ok is not True:
            self.get_logger().info("보드 노드 연결됨 → 소리가 납니다")
        if not ok:                       # 끊겨 있는 동안 10초마다 다시 알림
            self.get_logger().error(
                "보드 노드(ros_robot_controller)가 꺼져 있어 소리가 안 납니다. 켜세요: "
                "ros2 launch ros_robot_controller ros_robot_controller.launch.py",
                throttle_duration_sec=10.0)
        self.board_ok = ok

    def shutdown(self):
        # 종료할 때: 남은 음만 버린다 (CLAUDE.md 11-4 안전 종료)
        # 11-16 실기: "높이 0, 길이 0" 명령은 소리를 끄지 못하고 오히려 계속 울림 → 보내지 않는다
        # 음마다 쉬는 시간(GAP)을 넣어 보내므로 음 하나가 끝나면 저절로 멈춘다
        self.notes = []


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = StatusNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
