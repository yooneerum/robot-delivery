#!/usr/bin/env python3
# 확장보드 부저로 상태를 소리로 알려 주기 (D 성완)
# - 새로 인식하면 "딩-동-댕" (표지판·신호등·화살표·횡단보도)
# - 주차 완료(/led_cmd PARKED)면 환희의 송가 첫 소절
# 시험 주행 때 노트북을 안 보고도 "방금 인식했구나"를 귀로 알 수 있게 하는 편의 기능.
# 차 혼자 내는 소리라 원격 조종 금지(로봇 2)와 상관없고,
# LED·주행 명령은 건드리지 않아(듣기만) 주행 4·7·11에 영향 없다.
#
# 11-16: 처음엔 작은 화면(OLED)도 썼지만 우리 차에 화면 부품이 없어서 뺐다.
#
# 확인한 것 (2026-11-16, chocopi 컨테이너 소스에서 읽음):
#   BuzzerState{uint16 freq, float32 on_time, float32 off_time, uint16 repeat}
#   확장보드 노드(ros_robot_controller)가 켜져 있어야 소리가 난다

import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Empty, String
from ros_robot_controller_msgs.msg import BuzzerState, ButtonState

from car_comm.topics import T

BUZZER_TOPIC = "/ros_robot_controller/set_buzzer"

# 출발 버튼 = 새 주행 시작 → 처음 상태로 초기화 (C의 drive_node가 PARKED 뒤 RESET을 안 보내므로)
# 아래 값은 C의 car_control/config.py와 같게 맞춘다 (바뀌면 같이 바꿀 것)
BUTTON_TOPIC = "/ros_robot_controller/button"
START_BUTTON_ID = 1             # KEY1
BUTTON_PRESSED_STATE = 1
BUTTON_IGNORE_SEC = 2.0         # 켜진 직후 보드가 보내는 버튼 메시지는 무시

# 11-16 실기: 0.2초는 울리고 0.08초·0.05초는 안 울림 → 모든 소리를 0.2초 이상으로
# 음 높이 (Hz). 높은 옥타브라 작은 부저에서도 또렷하게 들림
DO, RE, MI, FA, SOL = 1047, 1175, 1319, 1397, 1568
SAME_LABEL_COOLDOWN = 3.0       # 같은 인식은 3초 안에 다시 울리지 않음 (AI가 계속 같은 결과를 보내므로)

# 멜로디 = [(높이, 길이 초), ...]. 한 음은 0.2초 이상이어야 울림 (11-16 실기)
Q = 0.3                         # 4분음표 길이 (빠르기를 바꾸려면 이것만 고친다)
SEEN_MELODY = [(DO, 0.2), (MI, 0.2), (SOL, 0.35)]               # 인식: "딩-동-댕" (도-미-솔)
# 주차 완료: 환희의 송가 (베토벤 9번 교향곡, 저작권 끝난 곡) 첫 소절
#   미미파솔 솔파미레 도도레미 미-.레 레--
PARK_MELODY = [(MI, Q), (MI, Q), (FA, Q), (SOL, Q),
               (SOL, Q), (FA, Q), (MI, Q), (RE, Q),
               (DO, Q), (DO, Q), (RE, Q), (MI, Q),
               (MI, Q * 1.5), (RE, Q * 0.7), (RE, Q * 2)]       # 약 5초
# 11-16 실기 확인: 딩-동-댕·환희의 송가 잘 들림

# 음마다 끝에 쉬는 시간을 꼭 넣는다 (보드 회사 예제도 0.01초 사용)
# 11-16 실기: 쉬는 시간 0초면 소리가 안 멈춤, 0.05초 넣으니 멜로디 끝나고 저절로 멈춤 (확인)
GAP = 0.05
NO_BOARD_GRACE_SEC = 3.0        # 켜자마자는 보드 노드를 찾는 중이라 3초 기다린 뒤 경고


class StatusNode(Node):
    def __init__(self):
        super().__init__("status_node")
        self.buzzer_pub = self.create_publisher(BuzzerState, BUZZER_TOPIC, 5)

        # 인식 결과 4가지 → "딩-동-댕"
        self.create_subscription(String, T['TOPIC_SIGN'], lambda m: self.on_seen(m.data), 10)
        self.create_subscription(String, T['TOPIC_TRAFFIC'], lambda m: self.on_seen(m.data), 10)
        self.create_subscription(String, T['TOPIC_ARROW'], lambda m: self.on_seen("ARROW " + m.data), 10)
        self.create_subscription(Bool, T['TOPIC_CROSSWALK'],
                                 lambda m: m.data and self.on_seen("CROSSWALK"), 10)
        # 주차 완료 → 멜로디
        self.create_subscription(String, T['TOPIC_LED_CMD'], self.on_led_cmd, 10)
        # 출발 스위치(확장보드 버튼 또는 /start_switch) → 초기화
        self.create_subscription(ButtonState, BUTTON_TOPIC, self.on_button, 10)
        self.create_subscription(Empty, T['TOPIC_START_SWITCH'], lambda _: self.reset("출발 스위치"), 10)

        self.parked = False
        self.last_beep = {}             # 인식 이름 → 마지막으로 울린 시각
        self.notes = []                 # 앞으로 울릴 음 [(높이, 길이), ...]
        self.next_note_time = 0.0
        self.start_time = time.monotonic()
        self.board_ok = None            # 보드 노드 연결 상태 (바뀔 때만 알림)
        self.create_timer(0.05, self.update)
        self.create_timer(1.0, self.check_board)
        self.get_logger().info("부저 상태 알림 시작 (보드 노드가 켜져 있어야 소리가 납니다)")

    def on_led_cmd(self, msg):
        cmd = msg.data.strip().upper()
        if cmd == "PARKED" and not self.parked:
            self.parked = True
            self.play(PARK_MELODY)
        elif cmd == "RESET":
            self.reset("RESET 요청")

    def on_button(self, msg):
        # C의 drive_node와 같은 규칙으로 "출발 버튼 눌림"을 알아본다
        if time.monotonic() - self.start_time < BUTTON_IGNORE_SEC:
            return                       # 켜진 직후 보드 초기 메시지
        if msg.id == START_BUTTON_ID and msg.state == BUTTON_PRESSED_STATE:
            self.reset("출발 버튼")

    def reset(self, why):
        # 새 주행 시작: 주차 완료 상태와 "최근에 울린 인식" 기록을 지운다
        if self.parked or self.last_beep:
            self.get_logger().info(f"초기화 ({why}) → 새 주행에서 다시 소리를 냅니다")
        self.parked = False
        self.last_beep.clear()

    def on_seen(self, label):
        label = label.strip().upper()
        now = time.monotonic()
        if now - self.last_beep.get(label, -1e9) > SAME_LABEL_COOLDOWN:
            self.last_beep[label] = now
            self.get_logger().info(f"인식: {label}")
            if not self.parked:          # 주차 멜로디를 끊지 않게
                self.play(SEEN_MELODY)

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
