#!/usr/bin/env python3
# 빵판 RGB LED 서버 (D 성완) — 컨테이너가 아니라 "Pi 본체(Host)"에서 실행한다.
#
# 하는 일
#   컨테이너 안의 led_node(ROS)가 "왼쪽·오른쪽 LED를 무슨 색으로 할지"를 보내면,
#   이 프로그램이 받아서 빵판에 꽂힌 삼색(RGB) LED 2개를 그 색으로 켠다.
#   예전 확장보드 LED(1번 왼쪽, 2번 오른쪽)와 똑같이 움직인다.
#   → 주행 5 (+15): "LED를 Raspberry Pi(Host) ↔ 컨테이너 통신으로 제어"
#
# 실행 (Pi 본체 터미널, 컨테이너 밖):
#   python3 ~/docker/shared/d_ws/src/car_comm/host/led_gpio_server.py
#   python3 led_gpio_server.py --test      # 통신 없이 색을 차례로 켜 보기 (배선 확인용)
#   python3 led_gpio_server.py --color 255 85 0    # 한 색을 켜 두기 (노랑 맞추기용)
#   자동 실행: sudo bash install_led_service.sh  (켜져 있으면 --test 전에 sudo systemctl stop led_gpio_server)
#
# 강의 D026과 같은 gpiozero의 RGBLED를 쓴다: led = RGBLED(red=17, green=21, blue=22)

import argparse
import json
import signal
import socket
import subprocess
import time

from gpiozero import RGBLED

# ===== 핀 번호 (BCM 번호 = "GPIO 몇 번". 괄호 안은 Pi 다리의 물리 번호) =====
# 11-11 chocopi에서 `pinctrl get`으로 아래 핀이 모두 비어 있는 것 확인.
# 왼쪽·오른쪽은 "차에 탔을 때(차 뒤에서 앞을 볼 때)" 기준.
# 11-11 실주행: 우회전(TURN RIGHT)인데 왼쪽이 깜빡임 → 5·6·13번 LED가 차의 왼쪽에 달려 있음 → 서로 바꿈
LEFT_PINS = dict(red=5, green=6, blue=13)      # 차 왼쪽 LED: 물리 29, 31, 33번
RIGHT_PINS = dict(red=17, green=27, blue=22)   # 차 오른쪽 LED: 물리 11, 13, 15번

# LED 종류: 가장 긴 다리를 GND(-)에 꽂으면 "공통 음극"(False), 3.3V(+)에 꽂으면 "공통 양극"(True)
# --test로 켰을 때 색이 반대로(꺼져야 할 때 켜짐) 나오면 True로 바꾼다.
COMMON_ANODE = False   # TODO: 실기 확인 필요 (사진의 LED 종류 모름)

# ===== 통신 설정 =====
HOST = "127.0.0.1"   # 이 Pi 안에서만 받는다 (와이파이의 다른 컴퓨터는 못 보냄 → 보안·원격조종 금지)
PORT = 15015         # led_node.py의 GPIO_PORT와 같아야 함
TIMEOUT_SEC = 2.0    # 이 시간 동안 소식이 없으면 led_node가 꺼진 것으로 보고 둘 다 빨강

RED = (255, 0, 0)
OFF = (0, 0, 0)


def to_gpiozero(color):
    # (0~255, 0~255, 0~255) → gpiozero가 쓰는 (0.0~1.0, 0.0~1.0, 0.0~1.0)
    return tuple(c / 255 for c in color)


def show(left_led, right_led, left, right):
    left_led.color = to_gpiozero(left)
    right_led.color = to_gpiozero(right)


def release_pins():
    # 프로그램이 끝난 뒤에도 LED가 희미하게 켜지지 않게, 핀을 "아무 전기도 안 거는" 상태로 둔다.
    # (GPIO 5·6은 Pi 기본값이 약한 3.3V(풀업)라서 그냥 두면 오른쪽 LED가 희미하게 켜질 수 있음, 11-11 확인)
    pins = ",".join(str(p) for p in (*LEFT_PINS.values(), *RIGHT_PINS.values()))
    try:
        subprocess.run(["pinctrl", "set", pins, "ip", "pn"], check=True, timeout=3)  # ip=입력, pn=끌어당김 없음
    except (OSError, subprocess.SubprocessError) as e:
        print(f"핀 정리 실패 (LED가 희미하게 남을 수 있음): {e}")


def parse(data):
    # 받은 쪽지 예: {"left": [0, 255, 0], "right": [255, 200, 0]}
    #             {"left": [0, 0, 0], "right": [0, 0, 0], "bye": true}  ← led_node가 정상 종료할 때
    # 돌려주는 값: (왼쪽 색, 오른쪽 색, 종료 여부). 형식이 틀리면 None → 무시한다.
    if len(data) > 200:                       # 너무 긴 쪽지는 무시
        return None
    try:
        msg = json.loads(data.decode("utf-8"))
        left, right = msg["left"], msg["right"]
        colors = []
        for c in (left, right):
            if len(c) != 3 or not all(isinstance(v, int) and 0 <= v <= 255 for v in c):
                return None
            colors.append(tuple(c))
        return colors[0], colors[1], msg.get("bye") is True
    except (UnicodeDecodeError, ValueError, KeyError, TypeError, AttributeError):
        return None


def self_test(left_led, right_led):
    # 배선 확인용: 빨강 → 초록 → 파랑 → 노랑 순서로 두 LED를 1초씩 켠다
    for name, color in [("빨강", RED), ("초록", (0, 255, 0)),
                        ("파랑", (0, 0, 255)), ("노랑", (255, 85, 0))]:   # 노랑은 led_node.py YELLOW와 같게
        print(f"{name} {color}")
        show(left_led, right_led, color, color)
        time.sleep(1.0)
    print("왼쪽만 초록")
    show(left_led, right_led, (0, 255, 0), OFF)
    time.sleep(1.0)
    print("오른쪽만 초록")
    show(left_led, right_led, OFF, (0, 255, 0))
    time.sleep(1.0)
    show(left_led, right_led, OFF, OFF)
    print("시험 끝")


def main():
    parser = argparse.ArgumentParser(description="빵판 RGB LED 서버 (Pi 본체에서 실행)")
    parser.add_argument("--test", action="store_true", help="색을 차례로 켜서 배선 확인")
    parser.add_argument("--color", nargs=3, type=int, metavar=("R", "G", "B"),
                        help="두 LED를 이 색으로 켜 둠 (노랑 맞추기용, 예: --color 255 200 0)")
    args = parser.parse_args()

    # Ctrl+C뿐 아니라 "종료" 신호(kill, 자동 실행 끄기)를 받아도 LED를 끄고 끝나게 한다
    def stop(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    # active_high=False 이면 공통 양극 LED (켤 때 핀을 0V로 내림)
    try:
        left_led = RGBLED(**LEFT_PINS, active_high=not COMMON_ANODE)
        right_led = RGBLED(**RIGHT_PINS, active_high=not COMMON_ANODE)
    except Exception as e:                       # 핀을 이미 다른 프로그램이 쓰는 중
        print(f"LED 핀을 쓸 수 없어요: {e}")
        print("자동 실행 서버가 켜져 있으면 먼저 끄세요: sudo systemctl stop led_gpio_server")
        return
    try:
        if args.test:
            self_test(left_led, right_led)
            return
        if args.color:
            color = tuple(max(0, min(255, v)) for v in args.color)   # 0~255 밖의 숫자는 잘라냄
            show(left_led, right_led, color, color)
            print(f"{color} 켜 둠. 끝내려면 Ctrl+C")
            while True:
                time.sleep(1)

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)  # UDP: 짧은 쪽지를 주고받는 방식
        try:
            sock.bind((HOST, PORT))
        except OSError as e:                     # 같은 번호를 다른 서버가 쓰는 중
            print(f"{PORT}번을 쓸 수 없어요 (서버가 이미 켜져 있나요?): {e}")
            return
        sock.settimeout(0.2)              # 0.2초마다 "소식 끊겼나?" 확인
        print(f"빵판 LED 서버 시작: {HOST}:{PORT}, 왼쪽 {LEFT_PINS}, 오른쪽 {RIGHT_PINS}")

        last_rx = 0.0                     # 마지막으로 쪽지를 받은 시각
        lost = None                       # 끊김 상태를 한 번만 알리려고
        ended = True                      # led_node가 아직 안 켜졌거나 정상 종료함 → LED 꺼 둠
        show(left_led, right_led, OFF, OFF)
        print("led_node를 기다리는 중 (LED 꺼짐)")
        while True:
            try:
                data, sender = sock.recvfrom(256)
                got = parse(data)
                if got is not None:
                    left, right, bye = got
                    sock.sendto(b"ok", sender)            # "받았어" 대답 → led_node가 연결 확인에 씀
                    if bye:                               # led_node가 정상 종료 → 끔
                        show(left_led, right_led, OFF, OFF)
                        ended, lost = True, None
                        print("led_node 종료 → LED 끔")
                    else:
                        show(left_led, right_led, left, right)
                        ended = False
                        last_rx = time.monotonic()
            except socket.timeout:
                pass
            if ended:
                continue                                  # 꺼진 상태 유지
            # led_node가 갑자기 죽었으면(정상 종료 아님) 초록으로 남지 않게 둘 다 빨강 (주행 4)
            is_lost = time.monotonic() - last_rx > TIMEOUT_SEC
            if is_lost:
                show(left_led, right_led, RED, RED)
            if is_lost != lost:
                print("led_node 소식 끊김 → 빨강" if is_lost else "led_node 연결됨")
                lost = is_lost
    except KeyboardInterrupt:
        pass
    finally:
        show(left_led, right_led, OFF, OFF)   # Ctrl+C로 끌 때 LED 끄기 (CLAUDE.md 11-4 안전 종료)
        left_led.close()
        right_led.close()
        release_pins()                        # 끝난 뒤에도 희미하게 켜지지 않게 핀 정리
        print("빵판 LED 서버 종료 (LED 꺼짐)")


if __name__ == "__main__":
    main()
