#!/usr/bin/env python3
# 노면 화살표 인식 노드 (D 성완, 규정 주행 7)
# 카메라 사진마다 arrow_detector로 판단하고, 같은 방향이 여러 장 연속 + 충분히 가까우면
# /car/arrow 로 "LEFT" 또는 "RIGHT"를 한 번 보낸다 → C의 drive_node가 노랑 점멸 요청 + 회전.

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge

from car_comm.topics import T                         # 팀 공통 토픽 이름 (interfaces/topics.py)
from car_vision.arrow_detector import detect_arrow

CAMERA_TOPIC = '/ascamera/camera_publisher/rgb0/image'   # C의 config.py와 같은 값

# ===== 기준값 (11-09 녹화 영상: 화살표 4번 모두 맞힘, 오인식 0번) =====
CONFIRM_FRAMES = 8        # 같은 방향이 8장 연속이어야 보냄 (카메라 15장/초 → 약 0.5초)
TRIGGER_BOTTOM = 0.65     # 화살표 아래 끝이 사진 위에서 65%보다 아래(가까움)일 때만 셈
                          # TODO: 실기 확인 필요 — C의 회전 시작 시점과 맞춰야 함 (C와 상의)
COOLDOWN_SEC = 5.0        # 한 번 보낸 뒤 이 시간 동안은 같은 화살표를 다시 보내지 않음
SEND_DIRECTIONS = ('RIGHT',)   # 11-09 팀 확인: 트랙에 왼쪽 화살표 없음 → RIGHT만 보냄 (LEFT 오인식 방지)
                               # 왼쪽 화살표가 생기면 ('LEFT', 'RIGHT')로 바꾸면 됨 (판단 코드는 이미 있음)


class ArrowNode(Node):
    def __init__(self):
        super().__init__('arrow_node')
        self.bridge = CvBridge()
        self.pub = self.create_publisher(String, T['TOPIC_ARROW'], 10)
        self.create_subscription(Image, CAMERA_TOPIC, self.on_image, 1)
        self.last_dir = None      # 직전 사진의 판단
        self.streak = 0           # 같은 판단이 몇 장 연속인지
        self.sent_at = -1e9       # 마지막으로 보낸 시각
        self.get_logger().info(f'화살표 인식 시작 → {T["TOPIC_ARROW"]}')

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        direction, info = detect_arrow(frame)
        if info['bottom'] < TRIGGER_BOTTOM or direction not in SEND_DIRECTIONS:
            direction = None                             # 아직 멀거나, 트랙에 없는 방향이면 세지 않음
        # 연속 몇 장인지 세기 (한 장이라도 다르면 처음부터)
        self.streak = self.streak + 1 if (direction and direction == self.last_dir) else (1 if direction else 0)
        self.last_dir = direction
        now = time.monotonic()
        if direction and self.streak >= CONFIRM_FRAMES and now - self.sent_at > COOLDOWN_SEC:
            self.pub.publish(String(data=direction))
            self.sent_at = now
            self.get_logger().info(f'화살표 {direction} 보냄 ({self.streak}장 연속, 아래 끝 {info["bottom"]:.2f})')


def main():
    rclpy.init()
    node = ArrowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
