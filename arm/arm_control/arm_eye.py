"""그리퍼 카메라로 공·바구니가 화면 어디 있는지 찾는다 (A 담당).

    eye = BallEye()
    eye.find("basket")   # → 바구니 가운데 (x, y) 화면 픽셀 좌표, 못 찾으면 None
    eye.find("red")      # → 빨간 공 가운데 (x, y)
    eye.close()

    find_basket(frame)   # → 사진 한 장에서 바구니 네모 (x1, y1, x2, y2), 못 찾으면 None (B 색 인식용, #18)

- 공 찾기는 B(태연)의 arm/arm_vision/ball_detect.py 를 그대로 가져다 쓴다 (고치지 않음).
- 바구니 찾기는 여기서 한다: 바구니(회색 네모 상자)는 테이블과 색·밝기가 비슷해서
  색이 아니라 '경계선'으로 찾는다. 경계선 중 바구니 크기·모양인 네모를 골라 그 가운데를 쓴다.
  바구니 안의 표시 공은 굴러다니므로 기준으로 쓰지 않는다.

주의: 카메라는 한 번에 한 프로그램만 열 수 있다. B의 색 인식과 같은 카메라를 쓰므로
1.9 에서 합칠 때는 한 프로그램 안에서 카메라를 같이 쓰도록 맞춰야 한다. (TODO: B와 협의)
"""
import os
import statistics
import sys
import threading
import time

import cv2
import numpy as np

import arm_config as cfg

# B의 폴더(arm/arm_vision)를 import 경로에 넣는다
VISION_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "arm_vision")
sys.path.insert(0, os.path.abspath(VISION_DIR))

import color_config as vision_cfg  # noqa: E402  (B 설정: 투표 장수 등)
from ball_detect import detect_balls  # noqa: E402  (B 코드)
from color_detect import color_mask, decide_color, detect_color, open_camera, skip_warmup  # noqa: E402  (B 코드)

# B 코드의 색 이름 → A 코드의 공 이름
COLOR_NAME = {"RED": "red", "BLUE": "blue"}


def blur_color(frame):
    """색을 보기 전에 잔잔한 잡티를 흐리게"""
    return cv2.GaussianBlur(frame, (5, 5), 0)


def find_basket_in(frame):
    """사진 한 장에서 바구니를 찾는다. 돌려주는 값: (가운데 x, 가운데 y, 네 꼭짓점) 또는 None

    생각: 바구니는 '밝은 회색 + 매끈한' 플라스틱이다.
          테이블도 회색이지만 결(무늬)이 거칠고, 자동차는 어둡다.
          그리고 바구니 안에는 항상 빨강/파랑 반쪽 공이 있다.
      1) 반쪽 공(빨강/파랑 덩어리)을 찾는다 → 없으면 바구니도 없다
      2) '밝은 회색이면서 매끈한' 점들을 고른다 (주변 9x9 밝기 표준편차가 작으면 매끈함)
      3) 공과 이어진 매끈한 덩어리 = 바구니 안쪽. 그 덩어리를 감싸는 네모를 돌려준다
    (경계선으로 네모를 찾던 방식은 자동차·전선이 섞이면 엉뚱한 네모를 잡아서 바꿨다, 2026-11-09 실기)
    """
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(blur_color(frame), cv2.COLOR_BGR2HSV)

    # 1) 반쪽 공 (B의 색 범위)
    ball = color_mask(hsv, vision_cfg.RED_RANGES) | color_mask(hsv, vision_cfg.BLUE_RANGES)
    if cv2.countNonZero(ball) < cfg.BASKET_MIN_BALL_AREA_PX:
        return None

    # 2) 밝은 회색 + 매끈한 점
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.float32)
    mean = cv2.blur(gray, (9, 9))
    std = np.sqrt(np.maximum(cv2.blur(gray * gray, (9, 9)) - mean * mean, 0))   # 주변 밝기가 얼마나 들쭉날쭉한지
    smooth = ((hsv[:, :, 1] < cfg.BASKET_MAX_SAT) & (hsv[:, :, 2] > cfg.BASKET_MIN_VAL)
              & (std < cfg.BASKET_MAX_STD)).astype(np.uint8) * 255
    left, top, right, bottom = cfg.BASKET_IGNORE_BOX                    # 집게 날(역시 매끈한 회색)은 뺀다
    smooth[int(top * h):int(bottom * h), int(left * w):int(right * w)] = 0
    smooth = cv2.morphologyEx(smooth, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))     # 자잘한 점 지우기

    # 3) 공과 이어진 덩어리
    combo = cv2.morphologyEx(smooth | ball, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))  # 작은 틈 메우기
    count, labels, stats, _centers = cv2.connectedComponentsWithStats(combo)
    ys, xs = np.nonzero(ball)
    overlap = np.bincount(labels[ys, xs], minlength=count)
    overlap[0] = 0                                                     # 0 = 배경
    k = int(overlap.argmax())
    if overlap[k] == 0:
        return None
    x, y, bw, bh, area = stats[k]
    # 테이블과 이어져 너무 커지거나, 공 테두리뿐이면 바구니가 아님
    if not (cfg.BASKET_MIN_AREA_PX <= area <= cfg.BASKET_MAX_AREA_PX):
        return None
    corners = np.array([[x, y], [x + bw, y], [x + bw, y + bh], [x, y + bh]], dtype=int)
    return x + bw / 2.0, y + bh / 2.0, corners


def find_basket(frame):
    """B(태연)의 색 인식용: 바구니를 감싸는 화면 네모 (x1, y1, x2, y2). 못 찾으면 None.

    (x1, y1) = 왼쪽 위, (x2, y2) = 오른쪽 아래. 카메라 원본 사진 기준 픽셀 정수 (왼쪽 위가 (0, 0)).
    바구니가 화면 가장자리에서 잘리면 네모도 화면 안으로 잘라서 준다.
    주의: 팔이 above_basket 자세일 때 찍은 사진 기준으로 맞춘 기능이다.
    """
    found = find_basket_in(frame)
    if found is None:
        return None
    h, w = frame.shape[:2]
    corners = found[2]
    x1 = max(0, int(corners[:, 0].min()))
    y1 = max(0, int(corners[:, 1].min()))
    x2 = min(w - 1, int(corners[:, 0].max()))
    y2 = min(h - 1, int(corners[:, 1].max()))
    return x1, y1, x2, y2


def find_ball_in(frame):
    """사진 한 장에서 바구니 안 공(빨강/파랑)을 찾는다. 돌려주는 값: (가운데 x, 가운데 y, 넓이) 또는 None

    바구니 모양 대신 '공 색'으로 찾는다 (사용자 결정, 2026-11-09):
    바구니를 찾으려다 보니 공이 보여도 '못 찾음'으로 보고 계속 둘러봤다.
    화면 가장자리에 공이 조금만 걸려도 찾음으로 보고, 그쪽으로 팔을 옮겨 가운데로 맞춘다.
    """
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(blur_color(frame), cv2.COLOR_BGR2HSV)
    mask = color_mask(hsv, vision_cfg.RED_RANGES) | color_mask(hsv, vision_cfg.BLUE_RANGES)
    left, top, right, bottom = cfg.BASKET_IGNORE_BOX                 # 집게 날 쪽은 뺀다
    mask[int(top * h):int(bottom * h), int(left * w):int(right * w)] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))   # 자잘한 점 지우기
    blobs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not blobs:
        return None
    ball = max(blobs, key=cv2.contourArea)
    area = cv2.contourArea(ball)
    if area < cfg.BALL_MIN_AREA_PX:
        return None
    m = cv2.moments(ball)
    return m["m10"] / m["m00"], m["m01"] / m["m00"], area


def _ball_box(frame, found):
    """공 가운데를 중심으로 한 BALL_BOX_PX 크기 네모 (x1, y1, x2, y2) — 화면 밖은 잘라 낸다"""
    h, w = frame.shape[:2]
    half = cfg.BALL_BOX_PX // 2
    cx, cy = int(found[0]), int(found[1])
    return max(0, cx - half), max(0, cy - half), min(w, cx + half), min(h, cy + half)


def basket_color_in(frame):
    """사진 한 장에서 바구니 안 공의 색: "RED" / "BLUE" / None.
    공 주변 네모 안만 잘라서 B의 detect_color 에 넘긴다 (멀리 있는 다른 물건이 섞이지 않게)."""
    found = find_ball_in(frame)
    if found is None:
        return None
    x1, y1, x2, y2 = _ball_box(frame, found)
    color, _red, _blue = detect_color(frame[y1:y2, x1:x2])
    return color


def basket_fill_in(frame, color):
    """공 주변 네모 안을 color("red"/"blue")가 차지하는 비율 (0~1). 공이 안 보이면 None.
    공을 넣기 전·후를 비교해서 들어갔는지 본다 (들어가면 그 색이 늘어난다)."""
    found = find_ball_in(frame)
    if found is None:
        return None
    x1, y1, x2, y2 = _ball_box(frame, found)
    roi = frame[y1:y2, x1:x2]
    hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)
    ranges = vision_cfg.RED_RANGES if color == "red" else vision_cfg.BLUE_RANGES   # B의 색 범위
    mask = color_mask(hsv, ranges)
    return cv2.countNonZero(mask) / float(mask.size)


def draw_basket(frame, found):
    """찾은 바구니를 초록 네모로, 집게 때문에 뺀 곳을 노란 네모로 그린 복사본"""
    out = frame.copy()
    h, w = out.shape[:2]
    left, top, right, bottom = cfg.BASKET_IGNORE_BOX
    cv2.rectangle(out, (int(left * w), int(top * h)), (int(right * w) - 1, int(bottom * h) - 1), (0, 255, 255), 2)
    if found is not None:
        cx, cy, corners = found
        cv2.drawContours(out, [corners], -1, (0, 255, 0), 2)
        cv2.circle(out, (int(cx), int(cy)), 6, (0, 255, 0), -1)
    return out


def annotate_basket(frame):
    """실시간 화면용: 바구니 안 공(가운데 점·주변 네모)과 색을 그린 복사본과 찾은 결과를 돌려준다.
    (글자는 OpenCV 가 한글을 못 그려서 영어로 쓴다)"""
    found = find_ball_in(frame)
    out = draw_basket(frame, None)               # 집게 영역(노란 네모)만 그린다
    h, w = out.shape[:2]
    cv2.drawMarker(out, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)   # 화면 가운데
    if found is None:
        text, color = "BALL: NOT FOUND", (0, 0, 255)
    else:
        x1, y1, x2, y2 = _ball_box(frame, found)
        cv2.rectangle(out, (x1, y1), (x2 - 1, y2 - 1), (0, 255, 0), 2)
        cv2.circle(out, (int(found[0]), int(found[1])), 6, (0, 255, 0), -1)
        ball = basket_color_in(frame)
        text, color = f"BALL ({found[0]:.0f},{found[1]:.0f})  color: {ball}", (0, 255, 0)
    cv2.rectangle(out, (0, 0), (w, 30), (0, 0, 0), -1)
    cv2.putText(out, text, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)
    return out, found


class BallEye:
    """그리퍼 카메라. 뒤에서 계속 새 화면을 읽어 두어서, 언제 물어봐도 '지금' 화면을 준다.

    view: live_view.LiveView 를 주면 읽는 화면(바구니 표시 포함)을 브라우저로 계속 보낸다 (팔이 움직이는 중에도).
    (예전에는 필요할 때만 읽어서, 카메라에 쌓인 옛 화면을 보거나 실시간 화면이 멈춰 있었다 — 2026-11-09)
    """

    def __init__(self, view=None):
        self.cap = open_camera()
        if not self.cap.isOpened():
            raise RuntimeError("그리퍼 카메라를 열 수 없습니다 (다른 프로그램이 쓰고 있지 않은지 확인)")
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # 카메라가 옛 화면을 쌓아 두지 않게
        skip_warmup(self.cap)
        self.view = view
        self._lock = threading.Lock()
        self._frame = None
        self._count = 0                            # 지금까지 읽은 화면 수 (새 화면인지 구분)
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def _read_loop(self):
        """뒤에서 계속 화면을 읽는다. 실시간 화면은 1초에 10번까지만 보낸다 (Pi 가 힘들지 않게)"""
        last_view = 0.0
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            with self._lock:
                self._frame = frame
                self._count += 1
            if self.view is not None and time.time() - last_view > 0.1:
                out, _found = annotate_basket(frame)
                self.view.update(out)
                last_view = time.time()

    def frames(self, n):
        """지금부터 새로 들어오는 화면 n 장 (같은 화면을 두 번 주지 않는다)"""
        out = []
        with self._lock:
            seen = self._count
        deadline = time.time() + 5.0
        while len(out) < n and time.time() < deadline:
            with self._lock:
                frame, count = self._frame, self._count
            if count > seen and frame is not None:
                out.append(frame)
                seen = count
            else:
                time.sleep(0.005)
        return out

    def frame(self):
        """지금 화면 한 장. 못 읽으면 None"""
        got = self.frames(1)
        return got[0] if got else None

    def _locate(self, target, frame):
        """사진 한 장에서 target("basket" / "red" / "blue")의 화면 위치 (x, y). 없으면 None"""
        if target == cfg.BASKET_TARGET:
            found = find_ball_in(frame)          # 바구니는 그 안의 공(빨강/파랑)으로 찾는다
            return None if found is None else (found[0], found[1])
        ball = detect_balls(frame).get(target.upper())   # B 코드는 "RED"/"BLUE" 로 돌려준다
        return None if ball is None else (ball[0], ball[1])

    def find(self, target):
        """target 의 화면 위치 (x, y). 여러 장을 찍어 가운데값을 쓴다. 절반 넘게 못 찾으면 None"""
        time.sleep(cfg.CAMERA_SETTLE_SEC)   # 팔이 멈춘 뒤 흔들림이 가라앉을 때까지
        xs, ys = [], []
        for frame in self.frames(cfg.CAMERA_FRAMES):
            pos = self._locate(target, frame)
            if pos is not None:
                xs.append(pos[0])
                ys.append(pos[1])
        if len(xs) <= cfg.CAMERA_FRAMES // 2:
            return None
        return statistics.median(xs), statistics.median(ys)

    def read_basket_color(self):
        """바구니 안 반쪽 공의 색을 여러 장 보고 정한다: "red" / "blue" / None(확실하지 않음).
        B의 투표 규칙을 그대로 쓴다: VOTE_FRAMES 장 중 VOTE_REQUIRED 장 이상 같은 색이어야 확정.
        None 이면 공을 집지 않는다 (틀린 공을 넣으면 -20).
        """
        time.sleep(cfg.CAMERA_SETTLE_SEC)
        results = [basket_color_in(frame) for frame in self.frames(vision_cfg.VOTE_FRAMES)]
        final = decide_color(results)
        print(f"[eye] 바구니 공 색 투표: 빨강 {results.count('RED')}, 파랑 {results.count('BLUE')}, "
              f"모름 {results.count(None)} → {final}")
        return COLOR_NAME.get(final)

    def basket_fill(self, color):
        """바구니 안을 color 가 차지하는 비율 (여러 장의 가운데값). 절반 넘게 못 재면 None"""
        time.sleep(cfg.CAMERA_SETTLE_SEC)
        values = []
        for frame in self.frames(cfg.CAMERA_FRAMES):
            fill = basket_fill_in(frame, color)
            if fill is not None:
                values.append(fill)
        if len(values) <= cfg.CAMERA_FRAMES // 2:
            return None
        return statistics.median(values)

    def close(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.cap.release()
