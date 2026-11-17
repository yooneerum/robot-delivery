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
from camera_guard import reopen_camera  # noqa: E402  (B 코드: 끊긴 카메라 다시 열기, #52)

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


def basket_center_in(frame):
    """사진 한 장에서 '바구니를 맞출 기준점'. 돌려주는 값: (x, y, "box"/"ball", 화면 끝에 닿았는지) 또는 None

    1) 바구니 상자(회색 네모, find_basket_in)를 찾았고 그 안에 반쪽 공이 있으면 → 상자 가운데 ("box")
    2) 상자를 못 찾으면 → 반쪽 공 가운데 ("ball", 예전 방식)
    화면 끝에 닿았는지: 상자 네모가 화면 가장자리(BASKET_TOUCH_EDGE_PX 안)에 붙어 있으면 True.
      그러면 상자가 화면 밖으로 잘린 것이라, 잰 가운데는 '보이는 부분의 가운데'일 뿐 진짜 가운데가 아니다
      (2026-11-17 05:33 실기: 위쪽이 잘린 채 y=92 → 96, 뻗어도 4px 만 바뀐 것으로 재져 +15cm 로 튀었다)
    반쪽 공은 바구니 안에서 굴러다녀서, 공에만 맞추면 놓는 자리가 공이 치우친 만큼 흔들린다.
    (2026-11-10 한 번 빼 봤다가 다시 씀: 불안정했던 건 상자 인식이 아니라 보정 기준이 놓는 자세와 어긋나서였음)
    """
    ball = find_ball_in(frame)
    if ball is None:
        return None
    if cfg.BASKET_CENTER_BY_BOX:
        box = find_basket_in(frame)
        if box is not None:
            cx, cy, corners = box
            x1, y1 = corners[:, 0].min(), corners[:, 1].min()
            x2, y2 = corners[:, 0].max(), corners[:, 1].max()
            if x1 <= ball[0] <= x2 and y1 <= ball[1] <= y2:      # 공이 든 상자일 때만
                h, w = frame.shape[:2]
                m = cfg.BASKET_TOUCH_EDGE_PX
                touch = x1 <= m or y1 <= m or x2 >= w - 1 - m or y2 >= h - 1 - m
                return cx, cy, "box", touch
    return ball[0], ball[1], "ball", False


def find_basket_at_ready(frame):
    """대기 자세 화면에서 바구니 자리 (x, y, "box"/"ball") 또는 None (2026-11-17).
    1) 바구니 상자(find_basket_in)를 찾으면 상자 가운데
    2) 못 찾으면 공 색 덩어리 가운데 — 대기 자세에서는 공이 멀어 작게 보여서(20:52 실기 약 1200px²)
       공 찾기(find_ball_in)의 넓이 기준 BALL_MIN_AREA_PX(1500) 대신 READY_BALL_MIN_AREA_PX 를 쓴다.
       공은 바구니 안에 있으므로 위치가 거의 같다."""
    box = find_basket_in(frame)
    if box is not None:
        return box[0], box[1], "box"
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(blur_color(frame), cv2.COLOR_BGR2HSV)
    mask = color_mask(hsv, vision_cfg.RED_RANGES) | color_mask(hsv, vision_cfg.BLUE_RANGES)
    left, top, right, bottom = cfg.BASKET_IGNORE_BOX                 # 집게 날 쪽은 뺀다
    mask[int(top * h):int(bottom * h), int(left * w):int(right * w)] = 0
    # 화면 위쪽(초록 바닥·노란 경계선)은 자동차 바구니가 오지 않는 곳 → 빼서 잘못 찾지 않게
    mask[:int(cfg.READY_BALL_TOP_FRAC * h), :] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))   # 작은 공이 지워지지 않게 3x3
    blobs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not blobs:
        return None
    ball = max(blobs, key=cv2.contourArea)
    if cv2.contourArea(ball) < cfg.READY_BALL_MIN_AREA_PX:
        return None
    m = cv2.moments(ball)
    return m["m10"] / m["m00"], m["m01"] / m["m00"], "ball"


def _save_ready_photo(frame, found):
    """대기 자세에서 바구니를 잰 사진을 남긴다: 찾으면 ready_hit_<시각>.jpg (초록 십자), 못 찾으면 ready_miss_<시각>.jpg
    못 찾는 원인을 나중에 사진으로 보려고 (2026-11-17 21:04~21:14: 6번 중 5번 못 찾음). 실패해도 상차에는 영향 없음."""
    try:
        out = frame.copy()
        if found is not None:
            x, y = int(found[0]), int(found[1])
            cv2.drawMarker(out, (x, y), (0, 255, 0), cv2.MARKER_CROSS, 40, 3)
            cv2.putText(out, f"ready {found[2]} ({x},{y})", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        name = f"ready_{'hit' if found is not None else 'miss'}_{time.strftime('%H%M%S')}.jpg"
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "snapshots", name)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        cv2.imwrite(path, out)
    except Exception as e:
        print(f"[eye] 대기 자세 사진 저장 실패 ({e})", flush=True)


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


def _color_ranges(color):
    """"red"/"blue" → B의 색 범위"""
    return vision_cfg.RED_RANGES if color == "red" else vision_cfg.BLUE_RANGES


def basket_area_in(frame, color, spot):
    """spot(화면 x, y)을 가운데로 한 고정 네모(LOADED_BOX_PX) 안에서 color 가 차지하는 넓이 (픽셀 수).
    넣기 전·후에 '같은 spot' 으로 재서 비교한다 (공을 넣어도 네모가 따라 움직이지 않게)."""
    h, w = frame.shape[:2]
    half = cfg.LOADED_BOX_PX // 2
    x, y = int(spot[0]), int(spot[1])
    roi = frame[max(0, y - half):min(h, y + half), max(0, x - half):min(w, x + half)]
    hsv = cv2.cvtColor(blur_color(roi), cv2.COLOR_BGR2HSV)
    return cv2.countNonZero(color_mask(hsv, _color_ranges(color)))


def ball_area_in(frame, color):
    """사진 전체에서 color 공(가장 큰 덩어리)의 넓이 (픽셀²). 없으면 0.
    집기 확인용: 공을 쥐고 들어 올리면 카메라에 가까워져 크게 보인다."""
    hsv = cv2.cvtColor(blur_color(frame), cv2.COLOR_BGR2HSV)
    mask = cv2.morphologyEx(color_mask(hsv, _color_ranges(color)), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    blobs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not blobs:
        return 0
    return int(max(cv2.contourArea(b) for b in blobs))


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


def annotate_basket(frame, status=None, car_ball=None):
    """실시간 화면용: 바구니 안 공(가운데 점·주변 네모)과 색을 그린 복사본과 찾은 결과를 돌려준다.
    status: 화면 아래에 쓸 지금 단계 (예: "WAIT CAR"). run_mission 이 정해 준다.
    car_ball: B의 자동차 감지(car_detect)가 찾은 반쪽 공 (색, x, y, 반지름). 있으면 하늘색 동그라미 + CAR.
    (글자는 OpenCV 가 한글을 못 그려서 영어로 쓴다)"""
    found = find_ball_in(frame)
    box = find_basket_in(frame) if (found is not None and cfg.BASKET_CENTER_BY_BOX) else None
    out = draw_basket(frame, box)                # 바구니 상자(초록 네모·가운데 점), 집게 영역(노란 네모)
    h, w = out.shape[:2]
    if car_ball is not None:
        _color, x, y, r = car_ball
        cv2.circle(out, (int(x), int(y)), int(r) + 6, (255, 255, 0), 3)
        cv2.putText(out, "CAR", (int(x) - 25, max(int(y - r) - 12, 50)), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                    (255, 255, 0), 2)
    if status:
        cv2.rectangle(out, (0, h - 34), (w, h), (0, 0, 0), -1)
        cv2.putText(out, status, (8, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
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
        # 실시간 화면에 함께 그릴 것 (run_mission 이 바꿔 준다)
        self.status = None        # 지금 단계 글자 (예: "WAIT CAR")
        self.car_ball = None      # 자동차 감지로 찾은 반쪽 공 (색, x, y, 반지름)
        self.last_found_by = None  # 마지막 find("basket") 이 상자("box")로 찾았는지 공("ball")으로 찾았는지
        self.last_touch_edge = False  # 마지막 find 에서 상자가 화면 끝에 닿아(잘려) 있었는지
        self._lock = threading.Lock()
        self._frame = None
        self._count = 0                            # 지금까지 읽은 화면 수 (새 화면인지 구분)
        self.last_vote_frames = []                 # 마지막 색 투표에 쓴 사진 (넣기 전 넓이를 잴 때 다시 씀)
        self.basket_frames = []                    # 바구니를 맞추며 찍은 사진 (색 투표에 다시 씀)
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def _read_loop(self):
        """뒤에서 계속 화면을 읽는다. 실시간 화면은 1초에 10번까지만 보낸다 (Pi 가 힘들지 않게)

        카메라 USB가 잠깐 빠졌다 다시 꽂히면 Pi 입장에선 새 카메라라서 옛 연결로는 계속 못 읽는다 (#52).
        그래서 사진이 CAMERA_REOPEN_SEC(2초) 넘게 안 오면 카메라를 닫고 다시 연다 (B의 reopen_camera).
        다시 여는 동안 frame() 은 None 을 주고, run_mission 은 지금처럼 기다린다 (팔은 안 움직임).
        프로그램은 끄지 않는다: USB가 빠진 채로 끄면 Docker가 다시 켜기에 실패하고 포기한다 (11-11 B 실기).
        """
        last_view = 0.0
        lost_since = None        # 사진이 처음 안 오기 시작한 시각 (None = 잘 오는 중)
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                if lost_since is None:
                    lost_since = time.time()
                    print("[eye] 카메라 사진이 안 와요. 기다려 봅니다 (USB 연결 확인)", flush=True)
                if time.time() - lost_since >= vision_cfg.CAMERA_REOPEN_SEC:
                    print("[eye] 카메라를 닫고 다시 엽니다 (다시 꽂을 때까지 기다림)", flush=True)
                    self.cap = reopen_camera(self.cap)          # 다시 열릴 때까지 여기서 기다린다
                    self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)    # 처음 열 때와 같은 설정
                    lost_since = None
                else:
                    time.sleep(0.01)
                continue
            if lost_since is not None:                          # 잠깐 끊겼다가 다시 열지 않고 돌아온 경우
                print(f"[eye] 카메라 사진이 다시 와요 ({time.time() - lost_since:.1f}초 끊겼음)", flush=True)
                lost_since = None
            with self._lock:
                self._frame = frame
                self._count += 1
            if self.view is not None and time.time() - last_view > 0.1:
                out, _found = annotate_basket(frame, self.status, self.car_ball)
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
        """사진 한 장에서 target("basket" / "red" / "blue")의 화면 위치 (x, y, 어떻게 찾았는지). 없으면 None"""
        if target == cfg.BASKET_TARGET:
            return basket_center_in(frame)       # 바구니 상자 가운데, 못 찾으면 그 안의 공
        ball = detect_balls(frame).get(target.upper())   # B 코드는 "RED"/"BLUE" 로 돌려준다
        return None if ball is None else (ball[0], ball[1], "ball")

    def find(self, target, settle=None, only_box=False):
        """target 의 화면 위치 (x, y). 여러 장을 찍어 가운데값을 쓴다. 절반 넘게 못 찾으면 None
        바구니는 상자로 찾은 사진이 절반을 넘으면 그 사진들만 쓴다 (상자 가운데와 공 가운데를 섞지 않게)
        settle: 사진 찍기 전 기다릴 시간 (기본 CAMERA_SETTLE_SEC)
        only_box: True 면 상자로 찾은 사진만 쓴다 (절반을 못 넘으면 None). 맞추기 도중 기준이 바뀌지 않게"""
        time.sleep(cfg.CAMERA_SETTLE_SEC if settle is None else settle)   # 팔이 멈춘 뒤 흔들림이 가라앉을 때까지
        shots = self.frames(cfg.CAMERA_FRAMES)
        found = [pos for pos in (self._locate(target, f) for f in shots) if pos is not None]
        boxes = [pos for pos in found if pos[2] == "box"]
        if only_box:
            if len(boxes) <= cfg.CAMERA_FRAMES // 2:
                return None
            found = boxes
        if len(found) <= cfg.CAMERA_FRAMES // 2:
            return None
        if len(boxes) > cfg.CAMERA_FRAMES // 2:
            found = boxes
        self.last_found_by = "box" if found is boxes else "ball"   # 출력용
        # 쓴 사진 중 절반 넘게 상자가 화면 끝에 닿아 있었으면 '잘린 상자'로 본다 (맞추기에서 믿지 않게)
        touches = [pos for pos in found if len(pos) > 3 and pos[3]]
        self.last_touch_edge = len(touches) > len(found) // 2
        if target == cfg.BASKET_TARGET:
            # 바구니를 찾은 사진만 모아 둔다 → 맞춘 뒤 색 투표에 그대로 쓴다 (read_basket_color(reuse=True))
            # (둘러보다 못 찾은 사진은 넣지 않는다: 공이 안 보이는 사진이 섞이면 색을 확정할 수 없다)
            self.basket_frames = (self.basket_frames + shots)[-cfg.COLOR_REUSE_MAX_FRAMES:]
        return statistics.median(p[0] for p in found), statistics.median(p[1] for p in found)

    def basket_at_ready(self, max_sec=None, stable_px=None):
        """대기 자세 화면에서 자동차 바구니 상자 가운데 (x, y) 를 잰다. 못 찾으면 None (2026-11-17 연주 요청).

        새 대기 자세에서는 자동차가 멈추면 바구니가 화면에 보인다 (#121 사진).
        공 찾기(find_ball_in)는 공이 멀어 작게 보여서 넓이 기준(BALL_MIN_AREA_PX)에 걸리므로, 바구니 상자 찾기를 쓴다.
        '멈췄음'을 받은 뒤에도 자동차가 조금 더 미끄러질 수 있어서(20:52 실기: 0.5초 사이 x 411 → 253),
        세 장씩 잰 가운데값이 앞번과 stable_px 안으로 같아질 때까지, 최대 max_sec 초 동안 다시 잰다."""
        max_sec = cfg.READY_MEASURE_SEC if max_sec is None else max_sec
        stable_px = cfg.READY_STABLE_PX if stable_px is None else stable_px
        t_end = time.time() + max_sec
        prev = last = None
        empty = 0                                     # 바구니도 공도 하나도 못 찾은 묶음이 연달아 몇 번인지
        shot = None                                   # 저장할 사진 (원인 찾기용)
        while time.time() < t_end:
            frames = self.frames(3)
            if not frames:
                break
            shot = frames[-1]
            found = [p for p in (find_basket_at_ready(f) for f in frames) if p is not None]
            if not found:
                # 2026-11-17 21:04~21:14 실기: 6번 중 5번 못 찾고 0.6~0.8초를 다 썼다 → 연달아 못 찾으면 일찍 포기
                empty += 1
                if empty >= cfg.READY_GIVE_UP_EMPTY:
                    break
                continue
            empty = 0
            if len(found) < 2:
                continue
            last = (statistics.median(p[0] for p in found), statistics.median(p[1] for p in found), found[-1][2])
            if prev is not None and abs(last[0] - prev[0]) <= stable_px and abs(last[1] - prev[1]) <= stable_px:
                break
            prev = last
        if cfg.READY_SAVE_PHOTO and shot is not None:
            _save_ready_photo(shot, last)
        return None if last is None else (last[0], last[1])   # 끝까지 안 멈췄으면 마지막 값 (없으면 None)

    def reset_basket_frames(self):
        """바구니 찾기를 새로 시작할 때 모아 둔 맞추기 사진을 비운다 (지난 자동차 사진이 섞이지 않게)"""
        self.basket_frames = []

    def read_basket_color(self, reuse=False):
        """바구니 안 반쪽 공의 색을 여러 장 보고 정한다: "red" / "blue" / None(확실하지 않음).
        B의 투표 규칙을 그대로 쓴다: VOTE_FRAMES 장 중 VOTE_REQUIRED 장 이상 같은 색이어야 확정.
        None 이면 공을 집지 않는다 (틀린 공을 넣으면 -20).
        reuse: True 면 바구니를 맞추며 이미 찍은 사진(맞추기 1번이면 3장, 2번 이상이면 마지막 6장)으로 본다.
               색 보기용 사진을 새로 안 찍는다 (약 0.6초 절약 — 순위에 들어가는 시간).
               '모두' 같은 색이면 바로 확정한다.
               한 장이라도 '모름'이거나 색이 엇갈릴 때만 새로 찍어서 본다 (틀린 색 -20 방지. 지금까지 실기에서는 늘 모두 같은 색)
        """
        if reuse and cfg.COLOR_FROM_ALIGN_FRAMES:
            frames = list(self.basket_frames)
            results = [basket_color_in(frame) for frame in frames]
            if len(results) >= cfg.COLOR_REUSE_MIN_FRAMES and results[0] is not None \
                    and results.count(results[0]) == len(results):
                final = results[0]
                self.last_vote_frames = frames            # 마지막 사진이 맞춘 자리 사진 (넣기 전 넓이에 씀)
                print(f"[eye] 바구니 공 색 투표 (맞추기 사진 {len(frames)}장 다시 씀): "
                      f"빨강 {results.count('RED')}, 파랑 {results.count('BLUE')}, 모름 0 → {final}")
                return COLOR_NAME.get(final)
            print(f"[eye] 맞추기 사진 {len(frames)}장으로는 색이 확실하지 않아 새로 찍어 봅니다 "
                  f"(빨강 {results.count('RED')}, 파랑 {results.count('BLUE')}, 모름 {results.count(None)})")
        time.sleep(cfg.CAMERA_SETTLE_SEC)
        # 시간 줄이기 실험 (2026-11-16): 먼저 COLOR_VOTE_FRAMES 장만 본다. 모두 같은 색이면 바로 확정
        frames = self.frames(cfg.COLOR_VOTE_FRAMES)
        results = [basket_color_in(frame) for frame in frames]
        if results and results.count(results[0]) == len(results) and results[0] is not None:
            final = results[0]
        else:
            # 한 장이라도 '모름'이거나 색이 엇갈리면 B의 투표 규칙대로 여러 장 다시 본다
            frames = self.frames(vision_cfg.VOTE_FRAMES)
            results = [basket_color_in(frame) for frame in frames]
            final = decide_color(results)
        # 투표에 쓴 사진을 남겨 둔다: 바로 이어서 '넣기 전 넓이'를 잴 때 사진을 새로 찍지 않고 쓴다 (약 0.4초 절약)
        self.last_vote_frames = frames
        print(f"[eye] 바구니 공 색 투표: 빨강 {results.count('RED')}, 파랑 {results.count('BLUE')}, "
              f"모름 {results.count(None)} → {final}")
        return COLOR_NAME.get(final)

    def basket_area(self, color, spot=None, frames=None):
        """바구니 안 공 둘레 고정 네모 안의 color 넓이 (여러 장의 가운데값).
        돌려주는 값: (넓이, spot). 못 재면 (None, None)

        spot 을 안 주면 (넣기 전): 지금 보이는 바구니 안 공 자리를 찾아 spot 으로 쓴다.
        spot 을 주면 (넣은 뒤): 그 자리 그대로 잰다 → 넣기 전·후가 같은 곳을 비교한다.
        frames: 이미 찍어 둔 사진 (예: 색 투표 사진). 주면 기다리거나 새로 찍지 않는다.
                팔이 그 사진을 찍은 자리에서 움직이지 않았을 때만 준다.
        """
        if frames:
            frames = frames[-cfg.CAMERA_FRAMES:]     # 가장 최근 사진만 (새로 찍을 때와 같은 장수)
        else:
            time.sleep(cfg.CAMERA_SETTLE_SEC)
            frames = self.frames(cfg.CAMERA_FRAMES)
        if spot is None:
            found = [f for f in (find_ball_in(frame) for frame in frames) if f is not None]
            if len(found) <= cfg.CAMERA_FRAMES // 2:
                return None, None
            spot = (statistics.median(f[0] for f in found), statistics.median(f[1] for f in found))
        if not frames:
            return None, None
        area = statistics.median(basket_area_in(frame, color, spot) for frame in frames)
        return int(area), spot

    def ball_area(self, color):
        """화면에 보이는 color 공의 넓이 (여러 장의 가운데값). 화면을 못 읽으면 None"""
        time.sleep(cfg.CAMERA_SETTLE_SEC)
        frames = self.frames(cfg.CAMERA_FRAMES)
        if not frames:
            return None
        return int(statistics.median(ball_area_in(frame, color) for frame in frames))

    def close(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.cap.release()
