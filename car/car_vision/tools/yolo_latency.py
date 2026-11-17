#!/usr/bin/env python3
"""표지판 AI(yolov5_ros2)가 카메라보다 얼마나 늦게 결과를 주는지 재는 도구 (D 성완 11-17)

왜 필요한가
  C 의 config.py 에는 "AI 상자가 0.5초 늦게 온다(PARK_BOX_LAG_SEC, CROSSWALK_BOX_LAG_SEC)",
  "화살표 신호는 0.8초 늦다(ARROW_LATENCY_SEC)", "인식은 약 3Hz" 라는 어림값이 들어 있다.
  ONNX 로 바꾸면 이 값이 크게 달라질 수 있으므로 실제로 잰 숫자를 C 에게 준다.

재는 것 (5초마다 + Ctrl+C 때 요약)
  ① 카메라   : 1초에 몇 장 오는지
  ② AI 처리  : 카메라 사진 중 몇 %를 AI 가 처리했는지, 사진이 온 뒤 결과 사진이 나올 때까지 걸린 시간
               (AI 결과 사진은 원래 카메라 사진의 시각표(stamp)를 그대로 달고 나오므로 둘을 짝지을 수 있음)
  ③ 물체 메시지: 1초에 몇 개, 메시지 하나에 물체 몇 개, 5ms 안에 몰려온 메시지 수
               (patch_yolo_detect_batch.py 적용 뒤에는 '몰려옴'이 0 이어야 함)

사용 (🐳 컨테이너, AI 노드가 pub_result_img:=True 로 켜져 있을 때. car_control.launch.py signs:=true 면 켜져 있음)
  python3 yolo_latency.py                 # Ctrl+C 로 끝
  python3 yolo_latency.py --sec 30        # 30초 재고 끝
주의: 카메라 원본 사진을 받으므로 CPU 를 조금 더 씀 → 시험할 때만 켜고 경기 때는 켜지 않는다.
모터 명령은 보내지 않는다 (듣기만 함).
"""
import argparse
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

try:
    from interfaces.msg import ObjectsInfo  # Hiwonder 원본 메시지 (컨테이너에 있음)
except ImportError:
    ObjectsInfo = None


def stamp_key(msg):
    return (msg.header.stamp.sec, msg.header.stamp.nanosec)


def pct(vals, q):  # 백분위수 (q=50 이면 가운데 값)
    if not vals:
        return float('nan')
    v = sorted(vals)
    return v[min(len(v) - 1, int(len(v) * q / 100))]


class LatencyProbe(Node):
    def __init__(self, a):
        super().__init__('yolo_latency_probe')
        self.cam_arrival = {}           # 카메라 사진 시각표 → 받은 시각
        self.cam_order = deque()        # 오래된 것부터 지우기용
        self.reset()
        self.total = {'cam': 0, 'res': 0, 'lag': [], 'age': [], 'obj_msgs': 0, 'burst': 0, 'max_obj': 0}
        # 센서용 설정(best effort)으로 받아야 카메라·AI 쪽 설정과 상관없이 연결됨
        self.create_subscription(Image, a.camera, self.on_cam, qos_profile_sensor_data)
        self.create_subscription(Image, a.result, self.on_result, qos_profile_sensor_data)
        if ObjectsInfo is not None:
            self.create_subscription(ObjectsInfo, a.objects, self.on_objects, 10)
        else:
            self.get_logger().warn('interfaces.msg 없음 → 물체 메시지(③)는 못 잼')
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'측정 시작: 카메라 {a.camera}, AI 결과 사진 {a.result}, 물체 {a.objects}')

    def reset(self):  # 5초 구간 값 초기화
        self.n_cam = self.n_res = self.n_obj_msgs = self.n_burst = 0
        self.lag, self.age, self.obj_counts = [], [], []
        self.last_obj_t = None
        self.t0 = time.monotonic()

    def on_cam(self, msg):
        now = time.monotonic()
        k = stamp_key(msg)
        self.cam_arrival[k] = now
        self.cam_order.append(k)
        while len(self.cam_order) > 200:  # 최근 200장(약 13초)만 기억
            self.cam_arrival.pop(self.cam_order.popleft(), None)
        self.n_cam += 1

    def on_result(self, msg):
        now = time.monotonic()
        self.n_res += 1
        k = stamp_key(msg)
        if k in self.cam_arrival:  # ② 같은 사진이 우리에게 도착한 시각과 비교 → AI 처리로 늦어진 시간
            self.lag.append(now - self.cam_arrival[k])
        # 사진을 찍은 시각(stamp)부터 잼 → 카메라 드라이버 늦음까지 포함 (같은 Pi 시계라 비교 가능)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp > 0:
            age = self.get_clock().now().nanoseconds * 1e-9 - stamp
            if 0 <= age < 10:  # 시각표가 이상하면 버림
                self.age.append(age)

    def on_objects(self, msg):
        now = time.monotonic()
        if self.last_obj_t is not None and now - self.last_obj_t < 0.005:
            self.n_burst += 1  # 5ms 안에 또 옴 = 물체마다 따로 보내는 예전 방식
        self.last_obj_t = now
        self.n_obj_msgs += 1
        self.obj_counts.append(len(msg.objects))

    def report(self):
        dt = max(time.monotonic() - self.t0, 1e-6)
        t = self.total
        t['cam'] += self.n_cam; t['res'] += self.n_res; t['lag'] += self.lag; t['age'] += self.age
        t['obj_msgs'] += self.n_obj_msgs; t['burst'] += self.n_burst
        t['max_obj'] = max([t['max_obj']] + self.obj_counts)
        done = 100.0 * self.n_res / self.n_cam if self.n_cam else 0.0
        self.get_logger().info(
            f'카메라 {self.n_cam / dt:.1f}장/초 | AI 처리 {self.n_res / dt:.1f}장/초 ({done:.0f}%) | '
            f'AI 늦음 가운데 {pct(self.lag, 50) * 1000:.0f}ms (나쁠 때 {pct(self.lag, 90) * 1000:.0f}ms) | '
            f'찍은 뒤 총 {pct(self.age, 50) * 1000:.0f}ms | '
            f'물체 메시지 {self.n_obj_msgs / dt:.1f}개/초, 몰려옴 {self.n_burst}, '
            f'메시지당 최대 물체 {max(self.obj_counts, default=0)}')
        self.reset()

    def summary(self):
        t = self.total
        if not t['cam']:
            print('\n카메라 사진을 하나도 못 받음 → 카메라 노드·토픽 이름 확인')
            return
        print('\n===== 요약 (C 에게 전달할 숫자) =====')
        print(f'AI 처리 비율: {100.0 * t["res"] / t["cam"]:.0f}% (100% 면 카메라 사진을 하나도 안 건너뜀)')
        if t['lag']:
            print(f'AI 늦음(사진 받은 뒤 → 결과): 가운데 {pct(t["lag"], 50):.3f}초, 나쁠 때(90%) {pct(t["lag"], 90):.3f}초')
        else:
            print('AI 늦음: 짝지은 사진 없음 → AI 노드가 pub_result_img:=True 인지 확인')
        if t['age']:
            print(f'찍은 뒤 결과까지 총: 가운데 {pct(t["age"], 50):.3f}초, 나쁠 때(90%) {pct(t["age"], 90):.3f}초'
                  '  ← config 의 *_BOX_LAG_SEC (지금 0.5) 와 비교할 값')
        print(f'물체 메시지 {t["obj_msgs"]}개, 몰려옴 {t["burst"]}번, 메시지당 최대 물체 {t["max_obj"]}개'
              ' (몰려옴 0 + 최대 2 이상이면 묶어 보내기 패치가 동작 중)')


def main():
    ap = argparse.ArgumentParser(description='표지판 AI 늦음 측정 (듣기만 함)')
    ap.add_argument('--camera', default='/ascamera/camera_publisher/rgb0/image')
    ap.add_argument('--result', default='/result_img')  # yolo_detect 의 결과 사진 (원래 코드: 상대 이름 "result_img")
    ap.add_argument('--objects', default='/yolov5_ros2/object_detect')
    ap.add_argument('--sec', type=float, default=0, help='이 시간(초) 뒤 끝냄. 0 = Ctrl+C 까지')
    a = ap.parse_args()
    rclpy.init()
    node = LatencyProbe(a)
    end = time.monotonic() + a.sec if a.sec > 0 else None
    try:
        while rclpy.ok() and (end is None or time.monotonic() < end):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.report()
    node.summary()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
