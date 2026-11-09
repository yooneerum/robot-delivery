#!/usr/bin/env python3
# 기존 AI(YOLOv5) 결과 → 팀 토픽으로 전달 (D 성완)
#   표지판 go / right / park  → /car/sign      "STRAIGHT" / "RIGHT" / "PARKING"   (규정 주행 8, 10)
#   신호등 red / green        → /car/traffic   "RED" / "GREEN"                     (규정 주행 9)
#   횡단보도 crosswalk (가까움) → /car/crosswalk True                               (규정 주행 6)
#
# AI는 가끔 틀리게 본다 (11-09 실기: 표지판 모서리의 빨간 표시를 신호등 red로 낮은 점수로 봄).
# 그래서 ① 점수가 기준 이상이고 ② 충분히 가깝고 ③ 여러 번 연속일 때만 보낸다.

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from interfaces.msg import ObjectsInfo                # 컨테이너에 있는 AI 결과 메시지 (원본 패키지)

from car_comm.topics import T                         # 팀 공통 토픽 이름 (interfaces/topics.py)

YOLO_TOPIC = '/yolov5_ros2/object_detect'            # 11-09 실기 확인

# ===== 기준값 (11-09 실기 기록 기반 첫 값, 더 시험하면서 맞춤) =====
SIGN_MAP = {'go': 'STRAIGHT', 'right': 'RIGHT', 'park': 'PARKING'}   # AI 이름표 → 팀 약속 값
TRAFFIC_MAP = {'red': 'RED', 'green': 'GREEN'}
MIN_SCORE = {'go': 0.6, 'right': 0.6, 'park': 0.7,      # 이보다 점수가 낮으면 무시
             'red': 0.6, 'green': 0.6,                  # 11-09: 가짜 red는 0.25~0.41 → 0.6이면 걸러짐
             'crosswalk': 0.45}                         # TODO: 실기 확인 필요
MIN_BOX_HEIGHT = {'go': 0.08, 'right': 0.08, 'park': 0.08,   # 상자 높이가 사진 높이의 몇 % 이상 (가까움)
                  'red': 0.05, 'green': 0.05}                # TODO: 실기 확인 필요 (C와 멈출 위치 상의)
CROSSWALK_NEAR_Y = 0.55   # 횡단보도 상자 아래 끝이 사진 55%보다 아래면 "가까움"  # TODO: 실기 확인 필요
CONFIRM = 3               # AI는 1초에 3~4번 결과를 냄 → 3번 연속이면 약 1초
COOLDOWN_SEC = 5.0        # 같은 표지판·횡단보도를 다시 보내기까지 기다리는 시간


class YoloBridgeNode(Node):
    def __init__(self):
        super().__init__('yolo_bridge_node')
        self.sign_pub = self.create_publisher(String, T['TOPIC_SIGN'], 10)
        self.traffic_pub = self.create_publisher(String, T['TOPIC_TRAFFIC'], 10)
        self.cross_pub = self.create_publisher(Bool, T['TOPIC_CROSSWALK'], 10)
        self.create_subscription(ObjectsInfo, YOLO_TOPIC, self.on_objects, 10)
        self.streak = {}          # 이름표별 연속 횟수
        self.sent_at = {}         # 이름표별 마지막 보낸 시각
        self.traffic_state = None # 마지막으로 보낸 신호등 색
        self.get_logger().info('AI 결과 전달 시작: 표지판·신호등·횡단보도')

    def good(self, obj):
        """점수·거리 기준을 넘는지."""
        name = obj.class_name
        if obj.score < MIN_SCORE.get(name, 1.1):
            return False
        x1, y1, x2, y2 = obj.box
        h = max(obj.height, 1)
        if name == 'crosswalk':
            return y2 / h > CROSSWALK_NEAR_Y
        return (y2 - y1) / h >= MIN_BOX_HEIGHT.get(name, 0.0)

    def on_objects(self, msg):
        seen = {o.class_name for o in msg.objects if self.good(o)}   # 이번 결과에서 기준을 넘은 이름표
        for name in list(self.streak) + list(seen):
            self.streak[name] = self.streak.get(name, 0) + 1 if name in seen else 0
        now = time.monotonic()
        for name in seen:
            if self.streak[name] < CONFIRM:
                continue
            if name in TRAFFIC_MAP:
                # 신호등은 색이 바뀔 때만 보냄
                if TRAFFIC_MAP[name] != self.traffic_state:
                    self.traffic_state = TRAFFIC_MAP[name]
                    self.traffic_pub.publish(String(data=self.traffic_state))
                    self.get_logger().info(f'신호등 {self.traffic_state} 보냄')
                continue
            if now - self.sent_at.get(name, -1e9) < COOLDOWN_SEC:
                continue
            self.sent_at[name] = now
            if name in SIGN_MAP:
                self.sign_pub.publish(String(data=SIGN_MAP[name]))
                self.get_logger().info(f'표지판 {SIGN_MAP[name]} 보냄 (AI: {name})')
            elif name == 'crosswalk':
                self.cross_pub.publish(Bool(data=True))
                self.get_logger().info('횡단보도 True 보냄')


def main():
    rclpy.init()
    node = YoloBridgeNode()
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
