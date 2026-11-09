"""그리퍼 카메라로 공이 화면 어디 있는지 찾는다 (A 담당).

공 찾기 자체는 B(태연)의 arm/arm_vision/ball_detect.py 를 그대로 가져다 쓴다 (고치지 않음).
색 기준값도 B의 color_config.py 를 따른다 → 조명이 바뀌면 B 쪽 한 곳만 고치면 된다.

    eye = BallEye()
    eye.find("red")     # → (x, y) 화면 픽셀 좌표, 못 찾으면 None
    eye.close()

주의: 카메라는 한 번에 한 프로그램만 열 수 있다. B의 포스트잇 색 인식과 같은 카메라를 쓰므로
1.9 에서 합칠 때는 한 프로그램 안에서 카메라를 같이 쓰도록 맞춰야 한다. (TODO: B와 협의)
"""
import os
import statistics
import sys
import time

import arm_config as cfg

# B의 폴더(arm/arm_vision)를 import 경로에 넣는다
VISION_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "arm_vision")
sys.path.insert(0, os.path.abspath(VISION_DIR))

from ball_detect import detect_balls  # noqa: E402  (B 코드)
from color_detect import open_camera, skip_warmup  # noqa: E402  (B 코드)


class BallEye:
    def __init__(self):
        self.cap = open_camera()
        if not self.cap.isOpened():
            raise RuntimeError("그리퍼 카메라를 열 수 없습니다 (다른 프로그램이 쓰고 있지 않은지 확인)")
        skip_warmup(self.cap)

    def find(self, color):
        """color("red"/"blue") 공의 화면 위치 (x, y). 여러 장을 찍어 가운데값을 쓴다. 못 찾으면 None"""
        time.sleep(cfg.CAMERA_SETTLE_SEC)
        for _ in range(3):                  # 카메라 버퍼에 남은 옛 화면을 버린다
            self.cap.read()
        xs, ys = [], []
        for _ in range(cfg.CAMERA_FRAMES):
            ok, frame = self.cap.read()
            if not ok:
                continue
            ball = detect_balls(frame).get(color.upper())   # B 코드는 "RED"/"BLUE" 로 돌려준다
            if ball is not None:
                xs.append(ball[0])
                ys.append(ball[1])
        # 절반 넘게 찾았을 때만 믿는다
        if len(xs) <= cfg.CAMERA_FRAMES // 2:
            return None
        return statistics.median(xs), statistics.median(ys)

    def close(self):
        self.cap.release()
