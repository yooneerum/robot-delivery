#!/usr/bin/env python3
"""[시험용·임시] 원본 yolov5 인식 결과 → 팀 토픽 변환 노드 (C 작성).

목적
  D의 인식 노드(car/car_vision)가 나오기 전에, 원본 이미지에 들어 있는 yolov5 표지판 모델이
  얼마나 잘 맞는지 보고 drive_node 의 표지판 반응(회전·직진·주차·정지)을 실기로 시험한다.
  D의 인식 노드가 생기면 이 노드는 쓰지 않는다 (같이 켜면 /car/* 토픽이 두 군데서 나온다).

입력  /yolov5_ros2/object_detect (interfaces/ObjectsInfo, 원본 self_driving.py 와 같은 토픽)
      클래스: go, right, park, red, green, crosswalk  (바닥 화살표 클래스는 모델에 없음)
출력  /car/sign      "STRAIGHT"(go) | "RIGHT"(right) | "PARKING"(park + 가까운 횡단보도)
      /car/crosswalk True (교차로 앞 횡단보도가 충분히 가까움, 한 쌍에 한 번)
      /car/traffic   "RED" | "GREEN"

원본과 다른 점
  - 표지판은 상자 넓이가 기준 이상(= 가까움)일 때만, 연속 N번 잡혔을 때만 보낸다
    (원본처럼 멀리서 보자마자 반응하면 교차로 전에 회전해 버림)
  - 주차 표지판은 PARK_MEMORY_SEC 동안만 기억한다 (원본은 영원히 기억 → 엉뚱한 횡단보도에서 주차)
  - 횡단보도는 교차로 앞 것만 보낸다 (규정 6). 교차로 앞에서는 횡단보도 두 개(앞 + 교차로 건너편)가
    한 화면에 같이 보이고, 교차로를 지나면 하나만 보인다. 그래서
      · 최근 SB_PAIR_MEMORY_SEC 안에 '두 개가 같이 보임'이 있었을 때만 가까운 횡단보도에서 True 를 보내고
      · 보낸 뒤에는 횡단보도가 하나도 안 보이는 시간이 SB_CROSSWALK_CLEAR_SEC 이어질 때까지
        (= 앞 횡단보도 + 건너편 횡단보도를 다 지날 때까지) 다시 보내지 않는다
    2026-11-09 실기: yolov5 노드는 물체 하나마다 메시지를 따로 보낸다 (같은 프레임의 횡단보도 둘이 3ms 간격 두 메시지).
    그래서 '같이 보임'은 메시지 하나가 아니라 최근 SB_PAIR_WINDOW_SEC 동안 받은 횡단보도들로 판단한다.

숫자 기준값은 모두 config.py 의 'SB_' 로 시작하는 값이다. 로그의 '[인식]' 줄을 보고 실측해서 바꾼다.
"""
import time
from collections import deque

import rclpy
from interfaces.msg import ObjectsInfo  # Hiwonder 원본 메시지 패키지 (팀 team_interfaces 와 다름)
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from car_control import config as C
from car_control.topics import T


def box_area(box):
    return abs(box[2] - box[0]) * abs(box[3] - box[1])


def box_center(box):
    return (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0


class SignBridgeTest(Node):
    def __init__(self):
        super().__init__('sign_bridge_test')
        self.sign_pub = self.create_publisher(String, T['TOPIC_SIGN'], 10)
        self.crosswalk_pub = self.create_publisher(Bool, T['TOPIC_CROSSWALK'], 10)
        self.traffic_pub = self.create_publisher(String, T['TOPIC_TRAFFIC'], 10)
        self.create_subscription(ObjectsInfo, C.SB_DETECT_TOPIC, self.on_objects, 1)

        # 원본 self_driving 은 시작할 때 /yolov5/start 를 불러야 인식이 돈다
        self.yolo_start = self.create_client(Trigger, C.SB_YOLO_START_SRV)
        self.yolo_started = False
        self.yolo_future = None
        self.create_timer(2.0, self.try_start_yolo)

        self.counts = {}             # 클래스별 연속 프레임 수
        self.park_seen_at = -1e9     # 마지막으로 가까운 주차 표지판을 본 시각
        self.cw_pair_seen_at = -1e9  # 횡단보도 두 개가 한 화면에 같이 보인 마지막 시각
        self.cw_last_any = -1e9      # 횡단보도가 하나라도 보인 마지막 시각
        self.cw_passing_since = None  # 정지 요청을 보낸 뒤 교차로를 지나는 중이면 그 시각
        self.cw_recent = deque()     # 최근 SB_PAIR_WINDOW_SEC 동안 받은 횡단보도 (시각, 중심 y)
        self.create_timer(0.5, self.update_crosswalk_passing)
        self.last_msg_time = None
        self.get_logger().warn('[시험용] 원본 yolov5 → /car/sign 브리지. D 인식 노드와 같이 켜지 마세요')

    def try_start_yolo(self):
        if self.yolo_started:
            return
        if self.yolo_future is not None:
            if self.yolo_future.done():
                res = self.yolo_future.result()
                self.yolo_started = bool(res and res.success)
                self.get_logger().info(f'/yolov5/start 응답: {res}')
                self.yolo_future = None
            return
        if self.yolo_start.service_is_ready():
            self.yolo_future = self.yolo_start.call_async(Trigger.Request())
        else:
            self.get_logger().info(f'{C.SB_YOLO_START_SRV} 기다리는 중 (yolov5 모델 로딩에 시간이 걸림)',
                                   throttle_duration_sec=5.0)

    def _streak(self, key, hit):
        self.counts[key] = self.counts.get(key, 0) + 1 if hit else 0
        return self.counts[key]

    def on_objects(self, msg):
        now = time.monotonic()
        if self.last_msg_time is not None:
            # 인식 속도 확인용 (CPU yolov5 는 느릴 수 있음 → 연속 프레임 수 기준에 영향)
            dt = now - self.last_msg_time
            if dt > 0:
                self.get_logger().info(f'인식 속도 {1.0 / dt:.1f} Hz', throttle_duration_sec=10.0)
        self.last_msg_time = now

        best = {}  # 클래스별 가장 큰 상자 (가장 가까운 것)
        crosswalk_ys = []
        seen = []
        for obj in msg.objects:
            if obj.score < C.SB_MIN_SCORE:
                continue
            area = box_area(obj.box)
            if obj.class_name not in best or area > best[obj.class_name][0]:
                best[obj.class_name] = (area, obj)
            cx, cy = box_center(obj.box)
            if obj.class_name == 'crosswalk':
                crosswalk_ys.append(cy)
            seen.append(f'{obj.class_name}(s={obj.score:.2f} a={area:.0f} c={cx:.0f},{cy:.0f})')
        if seen:
            # 기준값을 정할 때 보는 줄: 한 프레임에 잡힌 것을 모두 한 줄에 (횡단보도가 몇 개 같이 보이는지도 여기서 확인)
            self.get_logger().info('[인식] ' + ' '.join(seen))

        def close(name, min_area):
            return name in best and best[name][0] >= min_area

        # ----- 교차로 표지판 (규정 8) -----
        if self._streak('right', close('right', C.SB_SIGN_MIN_AREA)) == C.SB_SIGN_FRAMES:
            self.publish_sign('RIGHT')
        if self._streak('go', close('go', C.SB_SIGN_MIN_AREA)) == C.SB_SIGN_FRAMES:
            self.publish_sign('STRAIGHT')

        # ----- 횡단보도 (규정 6) / 주차 (규정 10) -----
        if close('park', C.SB_PARK_MIN_AREA):
            self.park_seen_at = now
        # 물체마다 메시지가 따로 오므로 최근 메시지들의 횡단보도를 모아서 본다
        for y in crosswalk_ys:
            self.cw_recent.append((now, y))
        while self.cw_recent and now - self.cw_recent[0][0] > C.SB_PAIR_WINDOW_SEC:
            self.cw_recent.popleft()
        recent_ys = [y for _, y in self.cw_recent]
        cw_y = max(recent_ys) if crosswalk_ys else -1   # y 가 클수록 가까움 (이번 메시지에 횡단보도가 있을 때만)
        if crosswalk_ys:
            self.cw_last_any = now
        if self.cw_passing_since is None and len(recent_ys) >= 2 and max(recent_ys) - min(recent_ys) >= C.SB_PAIR_MIN_DY:
            # 교차로를 지나는 중에 보이는 쌍(밟고 있는 앞 횡단보도 + 건너편)은 세지 않는다
            if self.cw_pair_seen_at < now - 1.0:
                self.get_logger().info(f'횡단보도 두 개 같이 보임 (y={max(recent_ys):.0f}, {min(recent_ys):.0f}) → 교차로 앞')
            self.cw_pair_seen_at = now
        park_recent = now - self.park_seen_at < C.SB_PARK_MEMORY_SEC

        park_n = self._streak('park_cw', park_recent and cw_y >= C.SB_PARK_CROSSWALK_Y)
        if park_n >= C.SB_PARK_FRAMES:
            # drive_node 가 횡단보도 정지 중이면 무시하므로 조건이 이어지는 동안 계속 보낸다 (drive_node 쪽 3초 쿨다운)
            self.publish_sign('PARKING')
        elif self._streak('crosswalk', cw_y >= C.SB_CROSSWALK_Y) >= C.SB_CROSSWALK_FRAMES and self.cw_passing_since is None:
            pair_recent = now - self.cw_pair_seen_at <= C.SB_PAIR_MEMORY_SEC
            if pair_recent or not C.SB_CROSSWALK_REQUIRE_PAIR:
                self.crosswalk_pub.publish(Bool(data=True))
                self.cw_passing_since = now
                self.cw_pair_seen_at = -1e9
                self.get_logger().warn(f'→ /car/crosswalk True (교차로 앞, y={cw_y:.0f}) — 건너편까지 지날 때까지 안 보냄')
            else:
                self.get_logger().info(f'횡단보도 하나만 보임 (교차로 건너편으로 판단, y={cw_y:.0f}) → 통과',
                                       throttle_duration_sec=2.0)

        # ----- 신호등 (규정 9) -----
        if self._streak('red', close('red', C.SB_TRAFFIC_MIN_AREA)) >= C.SB_TRAFFIC_FRAMES:
            self.publish_traffic('RED')
        elif self._streak('green', 'green' in best) >= C.SB_TRAFFIC_FRAMES:
            self.publish_traffic('GREEN')

    def update_crosswalk_passing(self):
        # 타이머로 확인: yolov5 가 아무것도 없을 때 메시지를 보내는지 확실하지 않아서 메시지에 기대지 않는다
        if self.cw_passing_since is None:
            return
        now = time.monotonic()
        gap = now - self.cw_last_any
        if gap >= C.SB_CROSSWALK_CLEAR_SEC:
            self.get_logger().info(f'횡단보도가 {gap:.1f}초 안 보임 → 교차로 다 지남, 다음 횡단보도 다시 판단')
            self.cw_passing_since = None
        elif now - self.cw_passing_since >= C.SB_CROSSWALK_PASS_MAX_SEC:
            self.get_logger().warn('교차로 지나는 시간 초과 → 다음 횡단보도 다시 판단')
            self.cw_passing_since = None

    def publish_sign(self, sign):
        self.sign_pub.publish(String(data=sign))
        self.get_logger().warn(f'→ /car/sign {sign}', throttle_duration_sec=1.0)

    def publish_traffic(self, color):
        self.traffic_pub.publish(String(data=color))
        self.get_logger().info(f'→ /car/traffic {color}', throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = SignBridgeTest()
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
