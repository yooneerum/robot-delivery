#!/usr/bin/env python3
"""[시험용] 원본 yolov5 인식 결과 → 팀 토픽 변환 노드 (C 작성).

역할 (2026-11-09 정리): 성완님(D)이 모델을 학습해 넘기고, C가 Pi에서 돌린 인식 결과를 주행에 연결한다.
지금은 원본 이미지의 yolov5 모델로 시험하고, 학습한 모델이 오면 launch 의 model 값만 바꾼다.
같은 일을 하는 노드(D의 yolo_bridge_node 등)와 같이 켜지 않는다 (/car/* 가 두 군데서 나옴).

입력  /yolov5_ros2/object_detect (interfaces/ObjectsInfo). 물체 하나마다 메시지가 따로 온다 (11-09 실기)
      클래스: go, right, park, red, green, crosswalk (+ D 모델 d_v4·d_v6 의 turn_right = 바닥 우회전 표시)
출력  /car/sign      "STRAIGHT"(go) | "RIGHT"(right) | "PARKING"(park)
      /car/arrow     "RIGHT"(turn_right, 상자 아래 끝 b ≥ SB_ARROW_NEAR_B). 2026-11-10 밤부터.
                     D 의 car_vision arrow 노드(색으로 찾음)와 같이 켜지 않는다 (같은 화살표에 두 번, 다른 시점에 옴)
      /car/crosswalk True (교차로 앞 횡단보도가 가까움, 한 쌍에 한 번)
      /car/traffic   "RED" | "GREEN" (색이 바뀔 때만)

판단 기준 (성완님 yolo_bridge_node 의 11-09 실기 기준을 가져옴)
  ① 클래스별 최소 점수 이상  ② 가까움: 표지판·신호등은 상자 높이 비율, 횡단보도는 상자 아래 끝 위치
  ③ 연속 SB_CONFIRM 번 (메시지가 물체마다 따로 오므로 순서가 아니라 시간으로 연속 판단)
  ④ 같은 것은 SB_COOLDOWN_SEC 동안 다시 안 보냄
  ⑤ 화면 위치: 빨간불은 오른쪽(x ≥ SB_TRAFFIC_MIN_X)만 (초록은 어디든), 주차 표지판은 SB_PARK_X_RANGE·SB_PARK_H_RANGE 안만 (2026-11-10)
횡단보도는 교차로 앞 것만 보낸다 (규정 6): 교차로 앞에서는 횡단보도 두 개(앞 + 건너편)가 같이 보이고,
지나면 하나만 보인다. 최근 SB_PAIR_MEMORY_SEC 안에 둘이 같이 보였을 때만 보내고, 보낸 뒤에는
횡단보도가 SB_CROSSWALK_CLEAR_SEC 동안 안 보일 때까지(건너편까지 다 지날 때까지) 다시 안 보낸다.
SB_CROSSWALK_REQUIRE_PAIR = False 면 가까운 횡단보도마다 보낸다 (성완님 노드와 같음).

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


SIGN_MAP = {'go': 'STRAIGHT', 'right': 'RIGHT', 'park': 'PARKING'}   # AI 이름표 → 팀 약속 값
TRAFFIC_MAP = {'red': 'RED', 'green': 'GREEN'}
ARROW_MAP = {'turn_right': 'RIGHT'}   # 바닥 화살표 (D 모델). 왼쪽 화살표 이름표는 아직 없음


def box_center(box):
    return (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0


class SignBridgeTest(Node):
    def __init__(self):
        super().__init__('sign_bridge_test')
        self.sign_pub = self.create_publisher(String, T['TOPIC_SIGN'], 10)
        self.crosswalk_pub = self.create_publisher(Bool, T['TOPIC_CROSSWALK'], 10)
        self.traffic_pub = self.create_publisher(String, T['TOPIC_TRAFFIC'], 10)
        self.arrow_pub = self.create_publisher(String, T['TOPIC_ARROW'], 10)
        self.create_subscription(ObjectsInfo, C.SB_DETECT_TOPIC, self.on_objects, 1)

        # 원본 self_driving 은 시작할 때 /yolov5/start 를 불러야 인식이 돈다
        self.yolo_start = self.create_client(Trigger, C.SB_YOLO_START_SRV)
        self.yolo_started = False
        self.yolo_future = None
        self.create_timer(2.0, self.try_start_yolo)

        self.hits = {}               # 클래스별 연속 '가까움' 횟수
        self.last_hit = {}           # 클래스별 마지막 '가까움' 시각
        self.sent_at = {}            # 클래스별 마지막으로 보낸 시각
        self.traffic_state = None    # 마지막으로 보낸 신호등 색
        self.cw_pair_seen_at = -1e9  # 횡단보도 두 개가 같이 보인 마지막 시각
        self.cw_last_any = -1e9      # 횡단보도가 하나라도 보인 마지막 시각
        self.cw_passing_since = None  # 정지 요청을 보낸 뒤 교차로를 지나는 중이면 그 시각
        self.cw_recent = deque()     # 최근 SB_PAIR_WINDOW_SEC 동안 받은 횡단보도 (시각, 중심 y)
        self.create_timer(0.5, self.update_crosswalk_passing)
        self.last_msg_time = None
        self.get_logger().warn('[시험용] 원본 yolov5 → /car/sign 브리지. D 인식 노드와 같이 켜지 마세요')
        # 2026-11-17: 속도에서 계산한 횡단보도 무시 시간 (config SB_CROSSWALK_*). 속도 단계를 바꾸면 이 줄의 숫자도 바뀜
        self.get_logger().info(
            f'[횡단보도 무시 시간] 기준 속도 {C.SB_SPEED_REF:.2f} m/s → '
            f'교차로 다 지남 판단 {C.SB_CROSSWALK_CLEAR_SEC:.2f}초 ({C.SB_CROSSWALK_CLEAR_M:.2f}m), '
            f'다시 보내기까지 {C.SB_CROSSWALK_COOLDOWN_SEC:.2f}초 (정지 {C.CROSSWALK_STOP_SEC:.1f}초 + {C.SB_CROSSWALK_COOLDOWN_M:.2f}m)')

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

    def is_near(self, obj):
        """가까운지: 표지판·신호등은 상자 높이 비율, 횡단보도는 상자 아래 끝 위치 (성완님 기준).
        주차 표지판은 높이 범위 SB_PARK_H_RANGE 안일 때."""
        x1, y1, x2, y2 = obj.box
        h = getattr(obj, 'height', 0) or C.SB_IMAGE_HEIGHT
        if obj.class_name == 'crosswalk':
            return y2 / h > C.SB_CROSSWALK_NEAR_Y
        if obj.class_name in ARROW_MAP:
            # 바닥 화살표: 상자 아래 끝이 차 앞 가까이 왔을 때 (뒤 ARROW_LEAD_M 직진으로 화살표 위까지 감)
            return y2 / h >= C.SB_ARROW_NEAR_B
        hr = (y2 - y1) / h
        if obj.class_name == 'park':
            return C.SB_PARK_H_RANGE[0] <= hr <= C.SB_PARK_H_RANGE[1]
        return hr >= C.SB_MIN_BOX_HEIGHT.get(obj.class_name, 1.1)

    @staticmethod
    def in_zone(name, xr):
        """화면 가로 위치 조건. 신호등은 오른쪽만, 주차 표지판은 SB_PARK_X_RANGE 안만 (2026-11-10)."""
        if name == 'red':
            return xr >= C.SB_TRAFFIC_MIN_X
        # 초록은 위치 상관없이 받음: 서 있는 동안 신호등이 화면 왼쪽으로 가 있으면 영영 출발 못 함
        # (2026-11-10 11:06 영상 81~86초: green 0.87 이 x≈0.45 에 보였지만 무시돼 계속 TRAFFIC_STOP)
        if name == 'park':
            return C.SB_PARK_X_RANGE[0] <= xr <= C.SB_PARK_X_RANGE[1]
        return True

    def hit(self, name, now):
        """연속 횟수 +1. 같은 클래스가 SB_STREAK_GAP_SEC 넘게 안 잡혔으면 처음부터."""
        if now - self.last_hit.get(name, -1e9) > C.SB_STREAK_GAP_SEC:
            self.hits[name] = 0
        self.hits[name] = self.hits.get(name, 0) + 1
        self.last_hit[name] = now
        return self.hits[name]

    def on_objects(self, msg):
        now = time.monotonic()
        if self.last_msg_time is not None:
            dt = now - self.last_msg_time
            if dt > 0.05:  # 같은 프레임의 물체별 메시지(수 ms 간격)는 속도 계산에서 뺌
                self.get_logger().info(f'인식 속도 {1.0 / dt:.1f} Hz', throttle_duration_sec=10.0)
        self.last_msg_time = now

        seen, confirmed = [], []
        for obj in msg.objects:
            name = obj.class_name
            cx, cy = box_center(obj.box)
            # 기준값 정하는 데 쓰는 숫자: h=상자 높이 비율, x=중심 가로 위치 비율, b=아래 끝 세로 위치 비율 (모두 0~1)
            img_h = getattr(obj, 'height', 0) or C.SB_IMAGE_HEIGHT
            img_w = getattr(obj, 'width', 0) or C.SB_IMAGE_WIDTH
            hr, xr, br = (obj.box[3] - obj.box[1]) / img_h, cx / img_w, obj.box[3] / img_h
            ok = obj.score >= C.SB_MIN_SCORE_BY_CLASS.get(name, C.SB_MIN_SCORE)
            zone = self.in_zone(name, xr)
            near = ok and zone and self.is_near(obj)
            mark = '가까움' if near else ('낮음' if not ok else ('' if zone else '위치밖'))
            seen.append(f'{name}(s={obj.score:.2f} h={hr:.3f} x={xr:.2f} b={br:.2f} {mark})')
            if not ok:
                continue
            if name == 'crosswalk':
                self.cw_last_any = now
                self.cw_recent.append((now, cy))
            if near and self.hit(name, now) >= C.SB_CONFIRM_BY_CLASS.get(name, C.SB_CONFIRM):
                confirmed.append(name)
        if seen:
            self.get_logger().info('[인식] ' + ' '.join(seen), throttle_duration_sec=C.SB_LOG_SEC)

        # 횡단보도 두 개가 같이 보이는지 (최근 메시지 묶음으로 판단)
        while self.cw_recent and now - self.cw_recent[0][0] > C.SB_PAIR_WINDOW_SEC:
            self.cw_recent.popleft()
        ys = [y for _, y in self.cw_recent]
        if self.cw_passing_since is None and len(ys) >= 2 and max(ys) - min(ys) >= C.SB_PAIR_MIN_DY:
            if self.cw_pair_seen_at < now - 1.0:
                self.get_logger().info(f'횡단보도 두 개 같이 보임 (y={max(ys):.0f}, {min(ys):.0f}) → 교차로 앞')
            self.cw_pair_seen_at = now

        for name in confirmed:
            if name in TRAFFIC_MAP:
                # 신호등은 색이 바뀔 때 보내고, 같은 색이 계속 보이면 쿨다운마다 다시 보냄
                # (색이 바뀔 때만 보내면, 회전·횡단보도 정지 중이라 drive_node 가 무시한 RED 를 다시 안 보내 신호를 지나칠 수 있음)
                changed = TRAFFIC_MAP[name] != self.traffic_state
                if changed or now - self.sent_at.get(name, -1e9) >= C.SB_COOLDOWN_SEC:
                    self.sent_at[name] = now
                    self.traffic_state = TRAFFIC_MAP[name]
                    self.traffic_pub.publish(String(data=self.traffic_state))
                    self.get_logger().warn(f'→ /car/traffic {self.traffic_state}')
                continue
            # 2026-11-17: 횡단보도는 속도에서 계산한 시간 (config SB_CROSSWALK_COOLDOWN_SEC), 나머지는 SB_COOLDOWN_SEC
            cooldown = C.SB_CROSSWALK_COOLDOWN_SEC if name == 'crosswalk' else C.SB_COOLDOWN_SEC
            if now - self.sent_at.get(name, -1e9) < cooldown:
                continue
            if name in ARROW_MAP:
                self.sent_at[name] = now
                self.arrow_pub.publish(String(data=ARROW_MAP[name]))
                self.get_logger().warn(f'→ /car/arrow {ARROW_MAP[name]} (AI: {name})')
            elif name in SIGN_MAP:
                self.sent_at[name] = now
                self.sign_pub.publish(String(data=SIGN_MAP[name]))
                self.get_logger().warn(f'→ /car/sign {SIGN_MAP[name]} (AI: {name})')
            elif name == 'crosswalk':
                self.on_crosswalk_near(now)

    def on_crosswalk_near(self, now):
        if self.cw_passing_since is not None:
            return  # 방금 멈춘 교차로를 지나는 중 (앞·건너편 횡단보도)
        pair_recent = now - self.cw_pair_seen_at <= C.SB_PAIR_MEMORY_SEC
        if C.SB_CROSSWALK_REQUIRE_PAIR and not pair_recent:
            self.get_logger().info('횡단보도 하나만 보임 (교차로 건너편으로 판단) → 통과', throttle_duration_sec=2.0)
            return
        self.sent_at['crosswalk'] = now
        self.crosswalk_pub.publish(Bool(data=True))
        self.cw_passing_since = now
        self.cw_pair_seen_at = -1e9
        self.get_logger().warn('→ /car/crosswalk True (교차로 앞) — 건너편까지 지날 때까지 안 보냄')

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
