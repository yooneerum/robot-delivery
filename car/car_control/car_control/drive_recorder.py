#!/usr/bin/env python3
"""조종 기록 노드 (C 작성). 사람이 조종기로 운전하는 동안 '그 순간 차가 본 것'을 파일로 남긴다.

목적: "여기서 멈추고 싶다 / 여기서 꺾기 시작하고 싶다 / 여기에 주차하고 싶다"를 사람이 직접 운전해 보이고,
      그때의 인식 값(차선 위치, 표지판·횡단보도·신호등 상자)을 읽어 config.py 기준값을 정한다.
      운전 경로를 그대로 따라 하게 만드는 용도가 아니다 (사람과 자동 주행의 속도·반응이 다름).

모터 명령은 보내지 않는다 (관찰만). drive_node 와 같이 켜지 않는다 → launch 의 record:=true 가 drive_node 대신 이것을 켠다.
경기 중 원격 조종은 금지(로봇 2)이므로 연습 때 기준값을 정하는 데만 쓴다.

저장 위치  config.REC_DIR/<날짜_시각>/   (컨테이너 /shared/team_ws/recordings = Pi 본체 ~/docker/shared/team_ws/recordings)
  frames/000001.jpg   카메라 원본 사진 (REC_HZ 간격)
  frames.csv          사진마다: 시각, 파일, 차선 위치 lane_x, 그 순간 조종 명령(vx, vy, wz)과 명령 나이
  cmd.csv             조종 명령 (/controller/cmd_vel) 받은 것 전부 (REC_CMD_MIN_DT 간격으로 줄임)
  detections.csv      yolov5 상자 전부: 클래스, 점수, 상자, x=중심 가로 비율, h=높이 비율, b=아래 끝 비율 (브리지 로그와 같은 값)
  events.csv          버튼 누름, /car/sign·/car/crosswalk·/car/traffic·/car/arrow (브리지를 같이 켰을 때)
  meta.json           기록할 때의 config 값 (차선 목표, 찾는 영역 등)
  snaps/NNN_<장면>.jpg, NNN_<장면>_view.jpg   손으로 내려놓고 찍은 사진 (원본, 차선·상자 그린 것)
  snaps.csv           찍은 사진마다: 번호, 시각, 장면, 차선 위치 lane_x
  snap_detections.csv 찍은 순간 전 SNAP_DET_WINDOW_SEC 동안의 yolov5 상자 (x, h, b, 나이)
시각은 모두 기록 시작부터 지난 초.

장면 표시: 보드 버튼(KEY1/KEY2)을 누르면 events.csv 에 남는다 → "여기!" 표시로 쓴다.
손으로 찍기: 차를 원하는 자리에 손으로 내려놓고, 다른 터미널에서 `ros2 run car_control snap_key` → 스페이스바.
            snap_key 가 ~/snap (= /drive_recorder/snap, String=장면 이름) 으로 보내면 그 순간을 저장한다.
결과 영상: ~/image_result (= /drive_recorder/image_result) 에 차선 점 + 인식 상자 + REC 표시 (구독자 있을 때만)
"""
import csv
import json
import os
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from ros_robot_controller_msgs.msg import ButtonState
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from car_control import config as C
from car_control.lane_detector import LaneDetector
from car_control.topics import T

try:
    from interfaces.msg import ObjectsInfo  # Hiwonder 원본 yolov5 메시지
except ImportError:
    ObjectsInfo = None


class DriveRecorder(Node):
    def __init__(self):
        super().__init__('drive_recorder')
        self.t0 = time.monotonic()
        self.dir = os.path.join(C.REC_DIR, datetime.now().strftime('%Y%m%d_%H%M%S'))
        os.makedirs(os.path.join(self.dir, 'frames'), exist_ok=True)

        self.files = []
        self.frames_csv = self._csv('frames.csv', ['t', 'file', 'lane_x', 'vx', 'vy', 'wz', 'cmd_age'])
        self.cmd_csv = self._csv('cmd.csv', ['t', 'vx', 'vy', 'wz'])
        self.det_csv = self._csv('detections.csv',
                                 ['t', 'class', 'score', 'x1', 'y1', 'x2', 'y2', 'x', 'h', 'b'])
        self.ev_csv = self._csv('events.csv', ['t', 'source', 'value'])
        os.makedirs(os.path.join(self.dir, 'snaps'), exist_ok=True)
        self.snap_csv = self._csv('snaps.csv', ['snap', 't', 'label', 'file', 'lane_x'])
        self.snap_det_csv = self._csv('snap_detections.csv',
                                      ['snap', 't', 'label', 'class', 'score', 'x', 'h', 'b', 'age'])
        self._write_meta()

        self.bridge = CvBridge()
        self.lane = LaneDetector(C.LANE_COLOR, C.LAB_CONFIG_PATH,
                                 max_jump=C.LANE_MAX_JUMP_PX, reset_frames=C.LANE_TRACK_RESET_FRAMES,
                                 roi_x_max=C.LANE_ROI_X_MAX)
        self.result_pub = self.create_publisher(Image, '~/image_result', 1)

        self.last_cmd = None          # (받은 시각, vx, vy, wz)
        self.last_cmd_logged = -1e9
        self.lane_x = -1.0
        self.boxes = []               # 결과 영상용 (받은 시각, 이름, 점수, 상자)
        self.saved = 0
        self.next_save = 0.0
        self.last_rgb = None          # 손으로 찍기용 마지막 카메라 사진
        self.last_view = None         # 같은 순간의 차선 그림
        self.recent_dets = []         # (받은 시각, 이름, 점수, x, h, b) 최근 SNAP_DET_WINDOW_SEC 동안
        self.snaps = 0

        self.create_subscription(Image, C.CAMERA_TOPIC, self.on_image, 1)
        self.create_subscription(Twist, C.CMD_VEL_TOPIC, self.on_cmd, 10)
        self.create_subscription(ButtonState, C.BUTTON_TOPIC, self.on_button, 10)
        self.create_subscription(String, '~/snap', self.on_snap, 10)   # snap_key 스페이스바 (C 내부용)
        self.create_subscription(String, T['TOPIC_SIGN'], lambda m: self.event('sign', m.data), 10)
        self.create_subscription(Bool, T['TOPIC_CROSSWALK'], lambda m: self.event('crosswalk', m.data), 10)
        self.create_subscription(String, T['TOPIC_TRAFFIC'], lambda m: self.event('traffic', m.data), 10)
        self.create_subscription(String, T['TOPIC_ARROW'], lambda m: self.event('arrow', m.data), 10)
        if ObjectsInfo is not None:
            self.create_subscription(ObjectsInfo, C.SB_DETECT_TOPIC, self.on_detections, 10)
        else:
            self.get_logger().warn('yolov5 메시지 형식(interfaces.msg)이 없어 인식 상자는 기록하지 않습니다')
        self.create_timer(5.0, self.flush)
        self.get_logger().warn(f'[기록] 저장 위치: {self.dir}  (모터 명령은 보내지 않음, 조종기로 운전하세요)')

    # ----- 파일 -----
    def _csv(self, name, header):
        f = open(os.path.join(self.dir, name), 'w', newline='', encoding='utf-8')
        self.files.append(f)
        w = csv.writer(f)
        w.writerow(header)
        return w

    def _write_meta(self):
        keys = [k for k in dir(C) if k.isupper()]
        meta = {k: getattr(C, k) for k in keys if isinstance(getattr(C, k), (int, float, str, bool, list, tuple, dict))}
        meta['_started'] = datetime.now().isoformat(timespec='seconds')
        with open(os.path.join(self.dir, 'meta.json'), 'w', encoding='utf-8') as f:
            json.dump(meta, f, ensure_ascii=False, indent=1, default=str)

    def flush(self):
        for f in self.files:
            f.flush()

    def close(self):
        for f in self.files:
            try:
                f.close()
            except Exception:
                pass

    def t(self):
        return round(time.monotonic() - self.t0, 3)

    # ----- 콜백 -----
    def on_cmd(self, msg):
        now = time.monotonic()
        self.last_cmd = (now, msg.linear.x, msg.linear.y, msg.angular.z)
        if now - self.last_cmd_logged >= C.REC_CMD_MIN_DT:
            self.last_cmd_logged = now
            self.cmd_csv.writerow([self.t(), f'{msg.linear.x:.3f}', f'{msg.linear.y:.3f}', f'{msg.angular.z:.3f}'])

    def on_button(self, msg):
        self.event('button', f'id={msg.id} state={msg.state}')
        self.get_logger().warn(f'[기록] 버튼 id={msg.id} state={msg.state} → 장면 표시 (t={self.t():.1f})')

    def event(self, source, value):
        self.ev_csv.writerow([self.t(), source, value])

    def on_detections(self, msg):
        now = time.monotonic()
        self.boxes = [b for b in self.boxes if now - b[0] <= C.OVERLAY_KEEP_SEC]
        for obj in msg.objects:
            x1, y1, x2, y2 = (float(v) for v in obj.box)
            img_w = getattr(obj, 'width', 0) or C.SB_IMAGE_WIDTH
            img_h = getattr(obj, 'height', 0) or C.SB_IMAGE_HEIGHT
            self.det_csv.writerow([self.t(), obj.class_name, f'{obj.score:.3f}',
                                   int(x1), int(y1), int(x2), int(y2),
                                   f'{(x1 + x2) / 2 / img_w:.3f}', f'{(y2 - y1) / img_h:.3f}', f'{y2 / img_h:.3f}'])
            self.boxes.append((now, obj.class_name, obj.score, (x1, y1, x2, y2)))
            self.recent_dets.append((now, obj.class_name, obj.score,
                                     (x1 + x2) / 2 / img_w, (y2 - y1) / img_h, y2 / img_h))
        self.recent_dets = [d for d in self.recent_dets if now - d[0] <= C.SNAP_DET_WINDOW_SEC]

    def on_snap(self, msg):
        if self.last_rgb is None:
            self.get_logger().warn('[찍기] 아직 카메라 사진이 없어 못 찍었습니다')
            return
        now = time.monotonic()
        self.snaps += 1
        label = ''.join(ch for ch in msg.data if ch.isalnum() or ch in '_-') or 'other'
        name = f'{self.snaps:03d}_{label}'
        snap_dir = os.path.join(self.dir, 'snaps')
        cv2.imwrite(os.path.join(snap_dir, name + '.jpg'), cv2.cvtColor(self.last_rgb, cv2.COLOR_RGB2BGR),
                    [cv2.IMWRITE_JPEG_QUALITY, 95])
        view = self.last_view.copy()
        self.draw(view, now)
        cv2.imwrite(os.path.join(snap_dir, name + '_view.jpg'), cv2.cvtColor(view, cv2.COLOR_RGB2BGR),
                    [cv2.IMWRITE_JPEG_QUALITY, 90])
        t = self.t()
        self.snap_csv.writerow([self.snaps, t, label, name + '.jpg', f'{self.lane_x:.1f}'])
        dets = [d for d in self.recent_dets if now - d[0] <= C.SNAP_DET_WINDOW_SEC]
        for dt, cls, score, x, h, b in dets:
            self.snap_det_csv.writerow([self.snaps, t, label, cls, f'{score:.3f}',
                                        f'{x:.3f}', f'{h:.3f}', f'{b:.3f}', f'{now - dt:.2f}'])
        self.flush()
        summary = ', '.join(f'{cls} x={x:.2f} h={h:.2f} b={b:.2f}' for _, cls, _, x, h, b in dets) or '상자 없음'
        self.get_logger().warn(f'[찍기] #{self.snaps} {label}  lane_x={self.lane_x:.0f}  {summary}')

    def on_image(self, msg):
        now = time.monotonic()
        rgb = np.asarray(self.bridge.imgmsg_to_cv2(msg, 'rgb8'), dtype=np.uint8)
        # 차선은 매 프레임 계산 (추적이 끊기지 않게, drive_node 와 같은 방식)
        binary = self.lane.get_binary(rgb)
        view, _angle, lane_x = self.lane(binary, rgb.copy())
        self.lane_x = float(lane_x)
        self.last_rgb = rgb
        self.last_view = view.copy()   # 아래 결과 영상 그리기가 view 를 바꾸므로 복사해 둠

        if now - self.t0 >= self.next_save and self.saved < C.REC_MAX_FRAMES:
            self.next_save = (now - self.t0) + 1.0 / C.REC_HZ
            self.saved += 1
            name = f'{self.saved:06d}.jpg'
            cv2.imwrite(os.path.join(self.dir, 'frames', name), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                        [cv2.IMWRITE_JPEG_QUALITY, C.REC_JPEG_QUALITY])
            if self.last_cmd is None:
                vx = vy = wz = age = ''
            else:
                ct, vx, vy, wz = self.last_cmd
                age = f'{now - ct:.2f}'
                vx, vy, wz = f'{vx:.3f}', f'{vy:.3f}', f'{wz:.3f}'
            self.frames_csv.writerow([self.t(), name, f'{self.lane_x:.1f}', vx, vy, wz, age])
            if self.saved == C.REC_MAX_FRAMES:
                self.get_logger().warn(f'[기록] 사진 {C.REC_MAX_FRAMES}장 도달 → 사진 저장 멈춤 (CSV 는 계속)')
            if self.saved % 30 == 0:
                self.get_logger().info(f'[기록] 사진 {self.saved}장, lane_x={self.lane_x:.0f}', throttle_duration_sec=5.0)

        if self.result_pub.get_subscription_count() > 0:
            self.draw(view, now)
            self.result_pub.publish(self.bridge.cv2_to_imgmsg(view, 'rgb8'))

    def draw(self, img, now):
        font = cv2.FONT_HERSHEY_SIMPLEX
        for t, name, score, (x1, y1, x2, y2) in self.boxes:
            if now - t > C.OVERLAY_KEEP_SEC:
                continue
            color = C.OVERLAY_COLORS.get(name, (255, 255, 255))
            cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
            cv2.putText(img, f'{name} {score:.2f}', (int(x1), max(int(y1) - 4, 12)), font, 0.5, color, 1, cv2.LINE_AA)
        sx = int(C.LANE_SETPOINT_X)   # 지금 차선 목표 위치 (조종하며 노란 선이 어디 오면 좋은지 비교용)
        cv2.line(img, (sx, 240), (sx, 480), (255, 0, 255), 1)
        label = f'REC {self.saved}  lane_x={self.lane_x:.0f}'
        cv2.rectangle(img, (5, 5), (15 + 11 * len(label), 35), (0, 0, 0), -1)
        cv2.putText(img, label, (10, 28), font, 0.7, (255, 60, 60), 2, cv2.LINE_AA)


def main():
    rclpy.init()
    node = DriveRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.flush()
        node.close()
        print(f'[drive_recorder] 기록 저장 끝: {node.dir} (사진 {node.saved}장)')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
