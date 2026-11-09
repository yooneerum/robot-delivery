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
    """사진 한 장에서 바구니를 찾는다. 돌려주는 값: (가운데 x, 가운데 y, 바구니 네 꼭짓점) 또는 None"""
    h, w = frame.shape[:2]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (7, 7), 0)                 # 테이블 무늬 같은 잔잔한 결을 흐리게
    low, high = cfg.BASKET_CANNY
    edges = cv2.Canny(blur, low, high)                       # 밝기가 갑자기 바뀌는 곳 = 경계선
    edges = cv2.dilate(edges, np.ones((3, 3), np.uint8))     # 끊긴 선을 조금 이어 준다

    # 집게 날이 보이는 곳의 경계선은 지운다 (바구니와 붙어서 모양이 망가지지 않게)
    left, top, right, bottom = cfg.BASKET_IGNORE_BOX
    edges[int(top * h):int(bottom * h), int(left * w):int(right * w)] = 0

    # 바깥 윤곽만 보면 자동차 몸체 경계선과 바구니가 한 덩어리로 붙어 '너무 큼'으로 걸러진다
    # (2026-11-09 실기) → 안쪽 윤곽까지 모두 후보로 본다
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

    # 빨강 또는 파랑인 점 (B의 색 범위) — 바구니 안 반쪽 공을 확인하는 데 쓴다
    hsv = cv2.cvtColor(blur_color(frame), cv2.COLOR_BGR2HSV)
    colored = color_mask(hsv, vision_cfg.RED_RANGES) | color_mask(hsv, vision_cfg.BLUE_RANGES)

    best = None
    for c in contours:
        # 선이 조금 끊겨 있어도 되도록, 덩어리를 감싸는 볼록한 테두리(hull)로 본다
        hull = cv2.convexHull(c)
        area = cv2.contourArea(hull)
        if not (cfg.BASKET_MIN_AREA_PX <= area <= cfg.BASKET_MAX_AREA_PX):
            continue
        (cx, cy), (bw, bh), _angle = cv2.minAreaRect(hull)   # 감싸는 가장 작은 (기울어진) 네모
        if min(bw, bh) == 0 or max(bw, bh) / min(bw, bh) > cfg.BASKET_MAX_ASPECT:
            continue                                         # 너무 길쭉하면 바구니가 아님
        if area / (bw * bh) < 0.7:
            continue                                         # 네모를 잘 채우지 못하면 (삼각형 등) 아님
        # 네모 안에 빨강/파랑(반쪽 공)이 충분히 있어야 바구니
        inside = np.zeros(edges.shape, np.uint8)
        cv2.drawContours(inside, [hull], -1, 255, -1)
        color_ratio = cv2.countNonZero(colored & inside) / max(1.0, area)
        if color_ratio < cfg.BASKET_MIN_COLOR_RATIO:
            continue
        if best is None or area > best[0]:
            corners = cv2.boxPoints(((cx, cy), (bw, bh), _angle)).astype(int)
            best = (area, cx, cy, corners)
    if best is None:
        return None
    return best[1], best[2], best[3]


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


def basket_color_in(frame):
    """사진 한 장에서 바구니 안 반쪽 공의 색: "RED" / "BLUE" / None.
    바구니 네모(find_basket) 안만 잘라서 B의 detect_color 에 넘긴다 (바구니 밖 물건이 섞이지 않게).
    TODO: B가 #18 대로 color_detect 에 네모를 받는 기능을 만들면 그것으로 바꾼다
    """
    box = find_basket(frame)
    if box is None:
        if not cfg.COLOR_FALLBACK_FULL_FRAME:
            return None
        color, _red, _blue = detect_color(frame)     # 바구니를 못 찾으면 화면 전체로 (B 방식 그대로)
        return color
    x1, y1, x2, y2 = box
    color, _red, _blue = detect_color(frame[y1:y2, x1:x2])
    return color


def basket_fill_in(frame, color):
    """사진 한 장에서 바구니 네모 안을 color("red"/"blue")가 차지하는 비율 (0~1). 바구니를 못 찾으면 None.
    공을 넣기 전·후를 비교해서 공이 들어갔는지 본다 (들어가면 그 색이 확 늘어난다)."""
    box = find_basket(frame)
    if box is None:
        return None
    x1, y1, x2, y2 = box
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
    """실시간 화면용: 바구니 네모·가운데·색을 그린 복사본과 찾은 결과를 돌려준다.
    (글자는 OpenCV 가 한글을 못 그려서 영어로 쓴다)"""
    found = find_basket_in(frame)
    out = draw_basket(frame, found)
    h, w = out.shape[:2]
    cv2.drawMarker(out, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)   # 화면 가운데
    if found is None:
        text, color = "BASKET: NOT FOUND", (0, 0, 255)
    else:
        ball = basket_color_in(frame)
        text, color = f"BASKET ({found[0]:.0f},{found[1]:.0f})  color: {ball}", (0, 255, 0)
    cv2.rectangle(out, (0, 0), (w, 30), (0, 0, 0), -1)
    cv2.putText(out, text, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)
    return out, found


class BallEye:
    def __init__(self):
        self.cap = open_camera()
        if not self.cap.isOpened():
            raise RuntimeError("그리퍼 카메라를 열 수 없습니다 (다른 프로그램이 쓰고 있지 않은지 확인)")
        skip_warmup(self.cap)

    def frame(self):
        """지금 화면 한 장 (버퍼에 남은 옛 화면은 버린다). 못 읽으면 None"""
        for _ in range(3):
            self.cap.read()
        ok, frame = self.cap.read()
        return frame if ok else None

    def _locate(self, target, frame):
        """사진 한 장에서 target("basket" / "red" / "blue")의 화면 위치 (x, y). 없으면 None"""
        if target == cfg.BASKET_TARGET:
            found = find_basket_in(frame)
            return None if found is None else (found[0], found[1])
        ball = detect_balls(frame).get(target.upper())   # B 코드는 "RED"/"BLUE" 로 돌려준다
        return None if ball is None else (ball[0], ball[1])

    def find(self, target):
        """target 의 화면 위치 (x, y). 여러 장을 찍어 가운데값을 쓴다. 절반 넘게 못 찾으면 None"""
        time.sleep(cfg.CAMERA_SETTLE_SEC)
        for _ in range(3):                  # 카메라 버퍼에 남은 옛 화면을 버린다
            self.cap.read()
        xs, ys = [], []
        for _ in range(cfg.CAMERA_FRAMES):
            ok, frame = self.cap.read()
            if not ok:
                continue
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
        results = []
        while len(results) < vision_cfg.VOTE_FRAMES:
            ok, frame = self.cap.read()
            if not ok:
                continue
            results.append(basket_color_in(frame))
        final = decide_color(results)
        print(f"[eye] 바구니 공 색 투표: 빨강 {results.count('RED')}, 파랑 {results.count('BLUE')}, "
              f"모름 {results.count(None)} → {final}")
        return COLOR_NAME.get(final)

    def basket_fill(self, color):
        """바구니 안을 color 가 차지하는 비율 (여러 장의 가운데값). 절반 넘게 못 재면 None"""
        time.sleep(cfg.CAMERA_SETTLE_SEC)
        for _ in range(3):                  # 버퍼에 남은 옛 화면 버리기
            self.cap.read()
        values = []
        for _ in range(cfg.CAMERA_FRAMES):
            ok, frame = self.cap.read()
            if not ok:
                continue
            fill = basket_fill_in(frame, color)
            if fill is not None:
                values.append(fill)
        if len(values) <= cfg.CAMERA_FRAMES // 2:
            return None
        return statistics.median(values)

    def close(self):
        self.cap.release()
