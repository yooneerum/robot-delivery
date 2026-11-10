#!/usr/bin/env python3
# 카메라 사진 모으기 도구 (D 성완)
# 화살표·횡단보도 인식 기준값(색, 크기, 위치)을 정하려면 "자동차 카메라로 본" 실제 사진이 필요하다.
# 차를 손으로 천천히 밀면서 일정 간격으로 사진을 저장한다. 모터는 쓰지 않는다.

import os
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from car_vision.brightness import normalize_light    # 조명이 달라도 밝기를 표준으로 맞추기

CAMERA_TOPIC = '/ascamera/camera_publisher/rgb0/image'   # C의 config.py와 같은 값 (실기에서 사용 중)
SAVE_DIR = '/shared/d_ws/captures'                       # Pi 본체에서는 ~/docker/shared/d_ws/captures
                                                          # 저장소 밖이라 GitHub에 올라가지 않는다


class CaptureNode(Node):
    def __init__(self):
        super().__init__('capture_node')
        # 몇 초마다, 몇 장 찍을지 (실행할 때 바꿀 수 있음)
        self.interval = float(self.declare_parameter('interval', 1.0).value)
        self.count = int(self.declare_parameter('count', 60).value)
        self.name = str(self.declare_parameter('name', 'track').value)   # 파일 이름 앞부분

        os.makedirs(SAVE_DIR, exist_ok=True)
        self.bridge = CvBridge()                     # ROS 사진 → OpenCV 사진으로 바꿔 주는 도구
        self.saved = 0
        self.last_save = 0.0
        self.create_subscription(Image, CAMERA_TOPIC, self.on_image, 1)
        self.get_logger().info(f'{self.interval}초마다 {self.count}장 저장 → {SAVE_DIR}')

    def on_image(self, msg):
        now = time.monotonic()
        if now - self.last_save < self.interval:
            return
        self.last_save = now
        # TODO: 실기 확인 필요 — 카메라 색 순서(rgb8/bgr8). 저장된 사진 색이 이상하면 'rgb8'로 바꾼다
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        path = os.path.join(SAVE_DIR, f'{self.name}_{self.saved:03d}.jpg')
        cv2.imwrite(path, frame)                                   # 원본 (기준값 비교용)
        bright, gain = normalize_light(frame)
        cv2.imwrite(path.replace('.jpg', '_bright.jpg'), bright)   # 밝기 맞춘 사진 (인식에 쓸 모양)
        self.saved += 1
        self.get_logger().info(f'저장 {self.saved}/{self.count}: {path}  '
                               f'(크기 {frame.shape[1]}x{frame.shape[0]}, 밝기 {gain:.1f}배)')
        if self.saved >= self.count:
            self.get_logger().info('다 찍었어요. 끝냅니다.')
            raise SystemExit


def main():
    rclpy.init()
    node = CaptureNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
