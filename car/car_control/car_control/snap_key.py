#!/usr/bin/env python3
"""손으로 찍기 키보드 (C 작성). 차를 원하는 자리에 손으로 내려놓고 스페이스바를 누르면 drive_recorder 가 그 순간을 저장한다.

쓰는 법 (🐳 컨테이너, drive_recorder 가 켜진 상태에서 다른 터미널):
  ros2 run car_control snap_key
  숫자 1~8  장면 고르기 (config.SNAP_LABELS)
  스페이스  지금 장면 이름으로 찍기
  q         끝내기 (Ctrl+C 도 됨)

모터 명령은 보내지 않는다. /drive_recorder/snap (std_msgs/String = 장면 이름) 만 보낸다. 연습 때 기준값 정하기용.
ssh 터미널이 아니어서 키 한 개씩 못 읽으면 줄 단위로 받는다: 숫자+Enter = 장면 고르기, Enter = 찍기.
"""
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from car_control import config as C

SNAP_TOPIC = '/drive_recorder/snap'   # drive_recorder 의 ~/snap


def help_text(label):
    keys = '  '.join(f'{k}={v}' for k, v in C.SNAP_LABELS.items())
    return f'\n[장면] {keys}\n스페이스=찍기, q=끝  |  지금 장면: {label}'


class SnapKey(Node):
    def __init__(self):
        super().__init__('snap_key')
        self.pub = self.create_publisher(String, SNAP_TOPIC, 10)
        self.label = C.SNAP_LABELS['1']
        self.count = 0

    def set_label(self, key):
        self.label = C.SNAP_LABELS[key]
        print(f'→ 장면: {self.label}', flush=True)

    def snap(self):
        if self.pub.get_subscription_count() == 0:
            print('!! drive_recorder 가 안 보입니다 (record:=true launch 가 켜져 있는지 확인). 안 찍힘', flush=True)
            return
        self.pub.publish(String(data=self.label))
        self.count += 1
        print(f'찰칵 #{self.count} {self.label}  (자세한 값은 launch 터미널의 [찍기] 로그)', flush=True)


def run_keys(node):
    import termios
    import tty
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)   # 한 글자씩 읽기, Ctrl+C 는 그대로
        while rclpy.ok():
            ch = sys.stdin.read(1)
            if ch == ' ':
                node.snap()
            elif ch in C.SNAP_LABELS:
                node.set_label(ch)
            elif ch in ('q', 'Q'):
                break
            elif ch in ('h', '?'):
                print(help_text(node.label), flush=True)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def run_lines(node):
    while rclpy.ok():
        line = sys.stdin.readline()
        if not line:
            break
        line = line.strip()
        if line in ('q', 'Q'):
            break
        if line in C.SNAP_LABELS:
            node.set_label(line)
        else:
            node.snap()


def main():
    rclpy.init()
    node = SnapKey()
    print(help_text(node.label), flush=True)
    try:
        if sys.stdin.isatty():
            run_keys(node)
        else:
            print('(키 한 개씩 읽을 수 없어 줄 단위로 받습니다: 숫자+Enter=장면, Enter=찍기)', flush=True)
            run_lines(node)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'\n[snap_key] 끝 (찍은 수 {node.count})')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
