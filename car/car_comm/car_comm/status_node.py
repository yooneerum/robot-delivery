#!/usr/bin/env python3
# 확장보드 부저로 상차·주차 상태를 소리로 알려 주기 (D 성완)
# - 출발 버튼 뒤 차가 실제로 앞으로 움직이기 시작할 때 → 출발 멜로디 (주행 한 번에 한 번)
# - 로봇팔이 "멈춰" 요청을 보내 통신이 됐을 때 → "딩-동"
# - 공을 잘 받았을 때 (/arm/load_result "success") → 레이싱 출발 신호 "삐 삐 삐 삐이잉!"
# - 주차할 때 (옆으로 미끄러지는 주차 동작이 시작되면) → 우리 팀 레이싱 멜로디
# 멜로디는 글자로 적는다 (아래 ARM_SONG 등, 적는 법은 song.py)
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
from car_comm.song import parse

BUZZER_TOPIC = "/ros_robot_controller/set_buzzer"
CMD_VEL_TOPIC = "/controller/cmd_vel"       # led_node와 같은 값 (11-09 실기 확인)

# 출발 버튼 = 새 주행 시작 → 처음 상태로 초기화 (C의 drive_node가 주차 뒤 RESET을 안 보내므로)
# 아래 값은 C의 car_control/config.py와 같게 맞춘다 (바뀌면 같이 바꿀 것)
BUTTON_TOPIC = "/ros_robot_controller/button"
START_BUTTON_ID = 1             # KEY1
BUTTON_PRESSED_STATE = 1
BUTTON_IGNORE_SEC = 2.0         # 켜진 직후 보드가 보내는 버튼 메시지는 무시
# 버튼 하나를 누르면 버튼 메시지와 /start_switch가 둘 다 올 수 있음 → 이 시간 안의 두 번째는 무시
START_COOLDOWN_SEC = 3.0        # TODO: 실기 확인 필요

# 주차 동작 알아보기: C의 drive_node는 주차할 때만 오른쪽 옆으로 이동한다 (PARK_STRAFE, linear.y 음수)
# 옆이동이 이 시간 이상 이어지면 "주차 중"으로 본다 (잠깐 흔들리는 명령은 무시)
STRAFE_MIN_Y = 0.05             # 이보다 빠른 옆이동만 셈 (m/s). C의 PARK_STRAFE_Y는 약 0.2
STRAFE_HOLD_SEC = 0.3           # TODO: 실기 확인 필요 (주차 때 실제로 울리는지)

# 출발 알아보기: 버튼 뒤 C의 drive_node는 제자리에서 신호등부터 보고(START_CHECK) 출발한다
# → 버튼 순간이 아니라 "앞으로 가는 명령(linear.x)이 이 시간 이어질 때" 출발 멜로디
MOVE_MIN_X = 0.05               # 이보다 빠른 앞으로 가기만 셈 (m/s)
MOVE_HOLD_SEC = 0.2             # TODO: 실기 확인 필요 (출발하자마자 울리는지)

# ===== 멜로디 (글자로 적기, 적는 법은 song.py 맨 위) =====
# 바꾸고 싶으면 아래 글자만 고치면 된다. 들어 보기: ros2 run car_comm song_test "도4 미4 솔2"
# 또는 실행할 때 바꾸기: ros2 run car_comm status_node --ros-args -p park_song:="도4 미4 솔2"
BPM = 150                       # 빠르기 (4분음표 = 0.4초, 8분음표 = 0.2초 = 부저가 울리는 가장 짧은 길이)

# 출발 (버튼 뒤 차가 움직이기 시작할 때): 출발 멜로디 (11-17 성완이 준 악보, 4/4박자, 빠르기 135, 약 8.3초)
# 악보보다 한 옥타브 위로 적음 (작은 부저에서 더 또렷함). 악보 그대로 낮게: 음마다 _ 붙이기
# 16분음표(0.11초)는 부저가 못 내서 0.2초로 늘어남 → 그 부분은 조금 느리게 들림
START_BPM = 135
START_SONG = ("솔4 쉼8 미8 솔4 쉼8 미8 "            # 1마디
              "라8 솔8 파8 미8 파8 솔4 미16 파16 "  # 2마디
              "솔4 쉼8 미8 솔4 쉼8 미8 "            # 3마디
              "파16 미16 파16 미16 레8 시_8 도2")   # 4마디
# 로봇팔 통신: "딩-동"
ARM_SONG = "솔8 도^4"
# 공 받음 → 다시 출발: 레이싱 출발 신호 "삐 삐 삐 삐이잉!"
LOADED_SONG = "솔8 쉼8 솔8 쉼8 솔8 쉼8 솔^4."
# 주차: 우리 팀 레이싱 멜로디 "로봇 배송 레이스" (11-16 새로 만든 곡, 약 6초)
PARK_SONG = ("도8 미8 솔8 도^8 시8 솔8 라4 "
             "파8 라8 도^8 파^8 미^8 도^8 레^4 "
             "도^8 솔8 미8 솔8 도^2")
# 지난 곡 (환희의 송가, 저작권 끝난 곡): "미4 미4 파4 솔4 솔4 파4 미4 레4 도4 도4 레4 미4 미4. 레8 레2"

# 음마다 끝에 쉬는 시간을 꼭 넣는다 (보드 회사 예제도 0.01초 사용)
# 11-16 실기: 쉬는 시간 0초면 소리가 안 멈춤, 0.05초 넣으니 멜로디 끝나고 저절로 멈춤 (확인)
GAP = 0.05
NO_BOARD_GRACE_SEC = 3.0        # 켜자마자는 보드 노드를 찾는 중이라 3초 기다린 뒤 경고


class StatusNode(Node):
    def __init__(self):
        super().__init__("status_node")
        topic = self.declare_parameter("cmd_vel_topic", CMD_VEL_TOPIC).value
        self.buzzer_pub = self.create_publisher(BuzzerState, BUZZER_TOPIC, 5)
        # 멜로디 글자 → 음 목록 (실행할 때 -p park_song:="..." 로 바꿀 수 있음)
        bpm = float(self.declare_parameter("bpm", BPM).value)
        start_bpm = float(self.declare_parameter("start_bpm", START_BPM).value)
        self.start_melody = self.load_song("start_song", START_SONG, start_bpm)  # 빈 글자("")면 소리 없음
        self.arm_melody = self.load_song("arm_song", ARM_SONG, bpm)
        self.loaded_melody = self.load_song("loaded_song", LOADED_SONG, bpm)
        self.park_melody = self.load_song("park_song", PARK_SONG, bpm)

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)  # 상차 토픽 규칙
        # 로봇팔 → 자동차: 정지 요청(통신 됨), 상차 결과(공 받음)
        self.create_subscription(Empty, T['TOPIC_STOP_REQUEST'], self.on_stop_request, reliable)
        self.create_subscription(String, T['TOPIC_LOAD_RESULT'], self.on_load_result, reliable)
        # 주차: 옆이동 시작(주차 중) / PARKED(혹시 옆이동을 놓쳤을 때 대비)
        self.create_subscription(Twist, topic, self.on_cmd_vel, 10)
        self.create_subscription(String, T['TOPIC_LED_CMD'], self.on_led_cmd, 10)
        # 출발 스위치(확장보드 버튼 또는 /start_switch) → 초기화
        self.create_subscription(ButtonState, BUTTON_TOPIC, self.on_button, 10)
        self.create_subscription(Empty, T['TOPIC_START_SWITCH'], lambda _: self.on_start("출발 스위치"), 10)

        self.done = set()               # 이번 주행에서 이미 울린 소리 ("arm", "loaded", "park")
        self.strafe_since = None        # 옆이동이 시작된 시각
        self.move_since = None          # 앞으로 가기가 시작된 시각
        self.notes = []                 # 앞으로 울릴 음 [(높이, 울리는 초, 다음 음까지 초), ...]
        self.next_note_time = 0.0
        self.start_time = time.monotonic()
        self.last_start = None          # 마지막으로 출발 버튼을 받은 시각
        self.board_ok = None            # 보드 노드 연결 상태 (바뀔 때만 알림)
        self.create_timer(0.01, self.update)    # 0.01초마다 확인 (음 시작이 덜 밀리게)
        self.create_timer(1.0, self.check_board)
        self.get_logger().info("부저 상태 알림 시작: 출발 / 로봇팔 통신 / 공 받음 / 주차")

    # ----- 상차 -----
    def on_stop_request(self, _msg):
        self.once("arm", self.arm_melody, "로봇팔 정지 요청 받음 (통신 됨)")

    def on_load_result(self, msg):
        # 로봇팔은 ACK가 올 때까지 1초마다 다시 보내므로 once()로 한 번만 울린다
        if msg.data.strip().lower() == "success":
            self.once("loaded", self.loaded_melody, "공 받음 (success)")

    # ----- 출발·주차 (속도 명령 듣기) -----
    def on_cmd_vel(self, msg):
        now = time.monotonic()
        # 출발: 앞으로 가는 명령이 MOVE_HOLD_SEC 이어지면 (주행마다 처음 한 번만)
        if msg.linear.x > MOVE_MIN_X:
            if self.move_since is None:
                self.move_since = now
            elif now - self.move_since >= MOVE_HOLD_SEC:
                self.once("start", self.start_melody, "출발 (차가 움직이기 시작)")
        else:
            self.move_since = None
        # 주차
        strafing = msg.linear.y < -STRAFE_MIN_Y          # 오른쪽 옆이동 (음수 = 오른쪽)
        if not strafing:
            self.strafe_since = None
            return
        if self.strafe_since is None:
            self.strafe_since = now
        elif now - self.strafe_since >= STRAFE_HOLD_SEC:
            self.once("park", self.park_melody, "주차 동작 시작 (옆이동)")

    def on_led_cmd(self, msg):
        cmd = msg.data.strip().upper()
        if cmd == "PARKED":
            self.once("park", self.park_melody, "주차 완료 (옆이동 때 못 울렸으면 지금)")
        elif cmd == "RESET":
            self.reset("RESET 요청")

    # ----- 초기화 -----
    def on_button(self, msg):
        # C의 drive_node와 같은 규칙으로 "출발 버튼 눌림"을 알아본다
        if time.monotonic() - self.start_time < BUTTON_IGNORE_SEC:
            return                       # 켜진 직후 보드 초기 메시지
        if msg.id == START_BUTTON_ID and msg.state == BUTTON_PRESSED_STATE:
            self.on_start("출발 버튼")

    def on_start(self, why):
        # 출발 버튼: 처음 상태로만 돌린다. 출발 멜로디는 차가 실제로 움직일 때 (on_cmd_vel)
        now = time.monotonic()
        if self.last_start is not None and now - self.last_start < START_COOLDOWN_SEC:
            return                       # 같은 버튼 누름이 두 길로 들어온 것 → 무시
        self.last_start = now
        self.reset(why)

    def reset(self, why):
        # 새 주행 시작: 이번 주행에서 울린 기록을 지운다
        if self.done:
            self.get_logger().info(f"초기화 ({why}) → 차가 움직이면 출발 멜로디")
        self.done.clear()
        self.strafe_since = None
        self.move_since = None

    # ----- 소리 -----
    def load_song(self, name, default, bpm):
        # 글자 멜로디를 읽는다. 잘못 적었으면 빨간 경고 후 기본 멜로디 (LED·주행 launch가 같이 꺼지지 않게)
        text = self.declare_parameter(name, default).value
        try:
            return parse(text, bpm, GAP)
        except ValueError as e:
            self.get_logger().error(f"{name} 멜로디 오류: {e} → 기본 멜로디를 씁니다")
            return parse(default, bpm, GAP)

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
        # 0.01초마다: 울릴 음이 있으면 하나씩 차례로 보냄
        now = time.monotonic()
        if self.notes and now >= self.next_note_time:
            freq, on, slot = self.notes.pop(0)
            if freq > 0:                 # 쉼(높이 0)은 아무것도 안 보내고 기다리기만
                self.buzz(freq, on)      # (높이 0을 보내면 소리가 안 멈춤, 11-16 실기)
            # 다음 음 시각 = 이번 음 "예정" 시각 + 음 길이 (늦게 확인한 만큼 밀리지 않게)
            start = self.next_note_time if self.next_note_time > 0 else now
            if now - start > 0.1:        # 너무 늦었으면(컴퓨터가 바빴음) 지금 기준으로 다시 맞춤
                start = now
            self.next_note_time = start + slot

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
