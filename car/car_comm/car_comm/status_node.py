#!/usr/bin/env python3
# 차 위 작은 화면(OLED)·부저로 상태 보여 주기 (D 성완)
# - 화면 1줄: 지금 단계  WAIT → DRIVE → LOADING → PARKED
# - 화면 2줄: 방금 인식한 것 (표지판·신호등·화살표·횡단보도)
# - 부저: 새로 인식하면 "삑", 주차 완료면 짧은 멜로디
# 차 혼자서 보여 주는 기능이라 원격 조종 금지(로봇 2)와 상관없다.
# 감점 규정에 직접 영향 없음 (LED·주행은 건드리지 않고, 듣기만 한다).
#
# 확인한 것 (2026-11-16, chocopi 컨테이너 소스에서 읽음):
#   OLEDState  {uint8 index, string text}               → 보드 set_oled_text(줄 번호, 글자)
#   BuzzerState{uint16 freq, float32 on_time, float32 off_time, uint16 repeat}
#   두 토픽 모두 확장보드 노드(ros_robot_controller)가 켜져 있어야 동작

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from ros_robot_controller_msgs.msg import OLEDState, BuzzerState

from car_comm.topics import T

OLED_TOPIC = "/ros_robot_controller/set_oled"
BUZZER_TOPIC = "/ros_robot_controller/set_buzzer"
CMD_VEL_TOPIC = "/controller/cmd_vel"       # led_node와 같은 값 (11-09 실기 확인)

LINE_STATE, LINE_SEEN = 1, 2    # TODO: 실기 확인 필요 (줄 번호가 0부터인지 1부터인지)
MAX_CHARS = 16                  # TODO: 실기 확인 필요 (한 줄에 몇 글자 들어가는지)
OLED_RESEND_SEC = 5.0           # 보드가 놓쳐도 되게 가끔 다시 보냄 (보드 통신을 바쁘게 하지 않게 느리게)

BEEP = (2000, 0.08)             # (높이 Hz, 길이 초)  # TODO: 실기 확인 필요 (소리 크기·높이)
SAME_LABEL_COOLDOWN = 3.0       # 같은 인식은 3초 안에 다시 울리지 않음 (AI가 계속 같은 결과를 보내므로)
PARK_MELODY = [(1047, 0.15), (1319, 0.15), (1568, 0.15), (2093, 0.35)]   # 도-미-솔-도
MOVE_THRESHOLD = 0.01           # led_node와 같은 기준


class StatusNode(Node):
    def __init__(self):
        super().__init__("status_node")
        topic = self.declare_parameter("cmd_vel_topic", CMD_VEL_TOPIC).value
        self.sound = self.declare_parameter("sound", True).value     # False면 화면만

        self.oled_pub = self.create_publisher(OLEDState, OLED_TOPIC, 5)
        self.buzzer_pub = self.create_publisher(BuzzerState, BUZZER_TOPIC, 5)

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)  # 상차 토픽 규칙
        self.create_subscription(Twist, topic, self.on_cmd_vel, 10)
        self.create_subscription(Bool, T['TOPIC_CAR_STOPPED'], self.on_stopped, reliable)
        self.create_subscription(String, T['TOPIC_LOAD_ACK'], self.on_load_ack, reliable)
        self.create_subscription(String, T['TOPIC_LED_CMD'], self.on_led_cmd, 10)
        # 인식 결과 4가지 → 화면 2줄 + "삑"
        self.create_subscription(String, T['TOPIC_SIGN'], lambda m: self.on_seen(m.data), 10)
        self.create_subscription(String, T['TOPIC_TRAFFIC'], lambda m: self.on_seen(m.data), 10)
        self.create_subscription(String, T['TOPIC_ARROW'], lambda m: self.on_seen("ARROW " + m.data), 10)
        self.create_subscription(Bool, T['TOPIC_CROSSWALK'],
                                 lambda m: m.data and self.on_seen("CROSSWALK"), 10)

        self.state = "WAIT"
        self.seen = "-"
        self.last_beep = {}             # 인식 이름 → 마지막으로 울린 시각
        self.notes = []                 # 앞으로 울릴 음 [(높이, 길이), ...]
        self.next_note_time = 0.0
        self.shown = None               # 마지막으로 화면에 보낸 (1줄, 2줄)
        self.last_show = 0.0
        self.create_timer(0.05, self.update)

    # ----- 단계 판단 -----
    def on_cmd_vel(self, msg):
        moving = max(abs(msg.linear.x), abs(msg.linear.y), abs(msg.angular.z)) > MOVE_THRESHOLD
        # 대기 중이거나, 상차를 마치고 다시 움직이면 "주행" (상차 결과가 안 와 시간 초과로 출발해도 맞게)
        if moving and self.state in ("WAIT", "LOADING"):
            self.state = "DRIVE"

    def on_stopped(self, msg):
        if msg.data and self.state != "PARKED":
            self.state = "LOADING"      # 로봇팔 앞에서 완전히 멈춤

    def on_load_ack(self, msg):
        if self.state == "LOADING":
            self.state = "DRIVE"

    def on_led_cmd(self, msg):
        cmd = msg.data.strip().upper()
        if cmd == "PARKED" and self.state != "PARKED":
            self.state = "PARKED"
            self.play(PARK_MELODY)
        elif cmd == "RESET":
            self.state, self.seen = "WAIT", "-"

    # ----- 인식 -----
    def on_seen(self, label):
        label = label.strip().upper()
        self.seen = label
        now = time.monotonic()
        if now - self.last_beep.get(label, -1e9) > SAME_LABEL_COOLDOWN:
            self.last_beep[label] = now
            if self.state != "PARKED":   # 주차 멜로디를 끊지 않게
                self.play([BEEP])

    # ----- 소리 -----
    def play(self, notes):
        if self.sound:
            self.notes = list(notes)     # 새 소리가 앞 소리를 대신함
            self.next_note_time = 0.0

    def buzz(self, freq, sec):
        self.buzzer_pub.publish(BuzzerState(freq=freq, on_time=sec, off_time=0.0, repeat=1))

    # ----- 0.05초마다 -----
    def update(self):
        now = time.monotonic()
        if self.notes and now >= self.next_note_time:     # 음을 하나씩 차례로 보냄
            freq, sec = self.notes.pop(0)
            self.buzz(freq, sec)
            self.next_note_time = now + sec + 0.03         # 음 사이 아주 짧게 쉼

        lines = (self.state[:MAX_CHARS], self.seen[:MAX_CHARS])
        # 바뀌었을 때만, 아니면 5초마다 한 번 (보드 통신을 바쁘게 하지 않기)
        if lines != self.shown or now - self.last_show > OLED_RESEND_SEC:
            self.show(*lines)
            self.shown, self.last_show = lines, now

    def show(self, line1, line2):
        # 글자는 영어·숫자만 (한글은 보드 글꼴에 없을 가능성이 큼)  # TODO: 실기 확인 필요
        self.oled_pub.publish(OLEDState(index=LINE_STATE, text=line1))
        self.oled_pub.publish(OLEDState(index=LINE_SEEN, text=line2))

    def shutdown(self):
        # 종료할 때: 소리 멈추고 화면 비우기 (CLAUDE.md 11-4 안전 종료)
        self.buzz(0, 0.0)                # TODO: 실기 확인 필요 (높이 0이 "조용히"인지)
        self.show("", "")


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = StatusNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        time.sleep(0.2)                  # 끄는 메시지가 나갈 시간
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
