#!/usr/bin/env python3
# 자동차 LED 전체 담당 노드 (D 성완)
# - 주행 4 : 움직이면 초록, 멈추면 빨강 (속도 명령을 보고 자동으로)
# - 주행 7 : /led_cmd "TURN LEFT"/"TURN RIGHT" → 그쪽 LED만 노랑 점멸, "TURN OFF" → 점멸 끝
# - 주행 11: /led_cmd "PARKED" → 모든 LED 점멸, "RESET" → 처음 상태로
# - 주행 5 : 빵판 LED는 Pi 본체(Host)의 host/led_gpio_server.py에 쪽지(UDP)를 보내 켠다
#
# 어디에 켤지(output 설정값):
#   "gpio"  = 빵판 RGB LED 2개 (기본, 11-11 팀 결정. 왼쪽·오른쪽 색은 확장보드 때와 같음)
#   "board" = 확장보드 내장 RGB LED (예전 방식, 비상용)
#   "both"  = 둘 다

import json
import signal                                         # 종료 신호(Ctrl+C, kill)를 받으려고 사용
import socket
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions        # Ctrl+C를 직접 처리하려고 사용
from geometry_msgs.msg import Twist                   # 속도 명령 메시지
from std_msgs.msg import String                       # /led_cmd 글자 메시지
from ros_robot_controller_msgs.msg import RGBStates, RGBState   # 확장보드 색깔 LED 메시지

from car_comm.topics import T, SOURCE                 # 팀 공통 토픽 이름 (interfaces/topics.py)

# ===== 실측으로 확인한 값 (2026-11-09, chocopi) =====
CMD_VEL_TOPIC = "/controller/cmd_vel"                 # 실기 확인. CLAUDE.md의 /cmd_vel과 다름 → 팀 합의 필요
RGB_TOPIC = "/ros_robot_controller/set_rgb"           # 실기 확인. 확장보드 노드가 켜져 있어야 함
LED_LEFT, LED_RIGHT = 1, 2                            # 실기 확인: 1번 왼쪽, 2번 오른쪽

LED_CMD_TOPIC = T['TOPIC_LED_CMD']                    # interfaces/topics.py에서 가져옴

GREEN = (0, 255, 0)
RED = (255, 0, 0)
YELLOW = (255, 85, 0)     # 11-16 빵판 LED(마스킹테이프 덮개) 실기 확인: 100·90은 연두빛, 80은 살짝 주황
                          # (예전 확장보드 LED에서는 255,200,0이었음)
OFF = (0, 0, 0)
PARKED_COLOR = YELLOW     # 주차 완료 때 깜빡일 색. TODO: 심사 기준에 색 지정이 있는지 확인
BLINK_SEC = 0.5           # 0.5초 켜짐, 0.5초 꺼짐  # TODO: 실기 확인 필요

# ===== 실측해서 바꿀 값 =====
MOVE_THRESHOLD = 0.01     # 이 값보다 빠르면 "움직이는 중" (m/s, rad/s)  # TODO: 실기 확인 필요
CMD_TIMEOUT_SEC = 0.5     # 이 시간 동안 속도 명령이 없으면 "멈춤"으로 본다  # TODO: 실기 확인 필요
RESEND_SEC = 1.0          # 보드가 한 번 놓쳐도 괜찮도록 같은 색을 1초마다 다시 보냄
                          # (빵판 서버에는 "살아 있음" 신호도 됨. 서버 TIMEOUT_SEC 2초보다 짧아야 함)

# ===== 빵판 LED 서버 (Pi 본체) =====
GPIO_HOST = "127.0.0.1"   # 컨테이너가 network_mode host라 127.0.0.1 = Pi 본체 (11-11 확인)
GPIO_PORT = 15015         # host/led_gpio_server.py의 PORT와 같아야 함
ACK_WARN_SEC = 3.0        # 서버 "ok" 대답이 이 시간 동안 없으면 "서버 꺼짐" 경고


class LedMotionNode(Node):
    def __init__(self):
        super().__init__("led_motion_node")
        # 시험할 때 바퀴가 안 움직이는 가짜 토픽으로 바꿀 수 있게 설정값으로 둔다
        topic = self.declare_parameter("cmd_vel_topic", CMD_VEL_TOPIC).value
        self.output = self.declare_parameter("output", "gpio").value   # gpio / board / both
        self.use_gpio = self.output in ("gpio", "both")
        self.use_board = self.output in ("board", "both")
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)    # 빵판 서버로 쪽지 보내는 창구
        self.udp.setblocking(False)         # 대답을 기다리느라 멈추지 않게
        self.start_time = time.monotonic()
        self.last_ack = None                # 서버가 마지막으로 "ok"라고 대답한 시각
        self.server_ok = None               # 서버 연결 상태 (바뀔 때만 알림)

        self.rgb_pub = self.create_publisher(RGBStates, RGB_TOPIC, 10)       # LED로 보내는 창구
        self.create_subscription(Twist, topic, self.on_cmd_vel, 10)          # 속도 명령 받는 창구
        self.create_subscription(String, LED_CMD_TOPIC, self.on_led_cmd, 10) # C의 LED 요청 받는 창구

        self.moving = False                 # 지금 움직이는 중인지
        self.turn = None                    # 깜빡일 쪽: None / LED_LEFT / LED_RIGHT
        self.parked = False                 # 주차 완료 점멸 중인지
        self.last_cmd_time = 0.0            # 마지막으로 "움직여" 명령을 받은 시각
        self.last_color = None              # 마지막으로 보낸 색
        self.last_send_time = 0.0
        self.create_timer(0.1, self.update)  # 0.1초마다 상태 확인

        self.get_logger().info(f"속도 토픽 감시 시작: {topic}, LED 출력: {self.output}")
        if SOURCE is None:
            self.get_logger().warn("interfaces/topics.py를 못 찾아 임시 토픽 이름을 씁니다")

    def on_cmd_vel(self, msg: Twist):
        # 앞뒤(x)·옆(y, 메카넘 바퀴)·회전(z) 중 하나라도 움직이면 "움직이는 중"
        speed = max(abs(msg.linear.x), abs(msg.linear.y), abs(msg.angular.z))
        self.moving = speed > MOVE_THRESHOLD
        if self.moving:
            self.last_cmd_time = time.monotonic()

    def on_led_cmd(self, msg: String):
        cmd = msg.data.strip().upper()      # 앞뒤 빈칸 없애고 대문자로 맞춤
        if cmd == "TURN LEFT":
            self.turn = LED_LEFT
        elif cmd == "TURN RIGHT":
            self.turn = LED_RIGHT
        elif cmd == "TURN OFF":
            self.turn = None
        elif cmd == "PARKED":
            self.parked = True
        elif cmd == "RESET":
            self.turn, self.parked = None, False
        else:
            self.get_logger().warn(f"모르는 LED 요청: {msg.data!r}")   # 오타는 무시
            return
        self.get_logger().info(f"LED 요청: {cmd}")

    def update(self):
        now = time.monotonic()
        # 명령이 한동안 안 오면 (주행 프로그램이 꺼졌어도) 멈춘 것으로 보고 빨강
        if now - self.last_cmd_time > CMD_TIMEOUT_SEC:
            self.moving = False
        blink_on = int(now / BLINK_SEC) % 2 == 0      # 0.5초마다 켜짐/꺼짐 바뀜
        base = GREEN if self.moving else RED           # 주행 4 기본 색

        # 우선순위: 주차 완료 점멸 > 방향 노랑 점멸 > 초록/빨강
        if self.parked:
            left = right = PARKED_COLOR if blink_on else OFF
        else:
            left = right = base
            blink = YELLOW if blink_on else OFF
            if self.turn == LED_LEFT:
                left = blink                # 왼쪽만 노랑 점멸, 오른쪽은 초록/빨강 유지
            elif self.turn == LED_RIGHT:
                right = blink

        color = (left, right)
        # 색이 바뀌었거나 1초가 지났을 때만 보냄 (너무 자주 보내지 않기)
        if color != self.last_color or now - self.last_send_time > RESEND_SEC:
            if self.use_board:
                self.set_leds(left, right)      # 확장보드 내장 LED
            if self.use_gpio:
                self.send_gpio(left, right)     # 빵판 RGB LED 2개 (같은 색)
            self.last_color = color
            self.last_send_time = now
        if self.use_gpio:
            self.check_server(now)

    def check_server(self, now):
        # 빵판 서버의 "ok" 대답을 모두 읽고, 한동안 없으면 경고 (경기 전 점검용)
        try:
            while True:
                data, _ = self.udp.recvfrom(16)
                if data == b"ok":
                    self.last_ack = now
        except (BlockingIOError, ConnectionResetError, OSError):
            pass                            # 더 읽을 대답이 없음
        if self.last_ack is None and now - self.start_time < ACK_WARN_SEC:
            return                          # 막 켜진 참이라 아직 판단하지 않음
        ok = self.last_ack is not None and now - self.last_ack < ACK_WARN_SEC
        if ok and self.server_ok is not True:
            self.get_logger().info("빵판 LED 서버 연결됨")
        if not ok:                          # 끊겨 있는 동안 10초마다 다시 알림
            self.get_logger().error(
                "빵판 LED 서버 대답 없음 → LED가 안 바뀝니다. Pi 본체에서 서버를 켜세요 "
                "(sudo systemctl start led_gpio_server)", throttle_duration_sec=10.0)
        self.server_ok = ok

    def send_gpio(self, left, right, bye=False):
        # 예: {"left": [0, 255, 0], "right": [255, 200, 0]} 를 Pi 본체의 빵판 LED 서버로 보냄
        # bye=True: "정상 종료"라는 표시 → 서버가 빨강 대신 LED를 끈 채로 둔다
        msg = {"left": list(left), "right": list(right)}
        if bye:
            msg["bye"] = True
        try:
            self.udp.sendto(json.dumps(msg).encode("utf-8"), (GPIO_HOST, GPIO_PORT))
        except OSError as e:
            self.get_logger().warn(f"빵판 LED 서버로 못 보냄: {e}", throttle_duration_sec=5.0)

    def set_leds(self, left, right):
        # 확장보드 왼쪽·오른쪽 LED에 각각 색을 보냄
        msg = RGBStates()
        msg.states = [RGBState(index=i, red=c[0], green=c[1], blue=c[2])
                      for i, c in ((LED_LEFT, left), (LED_RIGHT, right))]
        self.rgb_pub.publish(msg)

    def all_off(self):
        # 종료할 때 쓰는 "모두 끄기"
        if self.use_board:
            self.set_leds(OFF, OFF)
        if self.use_gpio:
            for _ in range(3):              # UDP 쪽지는 가끔 빠질 수 있어 3번 보냄
                self.send_gpio(OFF, OFF, bye=True)


def main():
    # Ctrl+C를 ROS가 아니라 우리가 직접 받아서, 꺼지기 전에 LED를 끌 수 있게 한다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LedMotionNode()

    # 11-17 11:14 주행: Ctrl+C 뒤 LED는 꺼졌지만(서버 기록 확인) 프로그램이 5초 넘게 안 끝나 강제 종료됨.
    # 예전에는 신호가 오면 "KeyboardInterrupt"가 ROS 처리 도중 아무 곳에서나 튀어나와 뒷정리가 걸릴 수 있었다.
    # → 신호는 "그만" 표시만 남기고, 반복문이 0.1초마다 표시를 보고 스스로 빠져나와 차례대로 정리한다.
    stop = {"why": None}                            # 받은 종료 신호 이름 (없으면 None)

    def on_signal(signum, frame):
        stop["why"] = signal.Signals(signum).name   # 예: "SIGINT". 두 번 와도 표시만 다시 남김

    signal.signal(signal.SIGINT, on_signal)         # Ctrl+C, ros2 launch 종료
    signal.signal(signal.SIGTERM, on_signal)        # kill, launch가 5초 뒤 보내는 강제 종료

    try:
        while stop["why"] is None and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)  # 0.1초씩만 일하고 "그만" 표시 확인
    finally:
        node.get_logger().info(f"종료 신호 {stop['why']} → LED 끄고 끝냄")
        node.all_off()              # 종료할 때 LED 끄기 (CLAUDE.md 11-4 안전 종료)
        time.sleep(0.2)             # 끄는 메시지가 나갈 시간
        try:                        # 뒷정리에서 문제가 나도 프로그램은 끝나게
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception as e:
            print(f"[led_node] 뒷정리 중 오류 (무시하고 종료): {e}")


if __name__ == "__main__":
    main()
