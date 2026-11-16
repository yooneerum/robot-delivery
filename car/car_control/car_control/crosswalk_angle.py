"""횡단보도 줄무늬로 차가 횡단보도와 수직인지 재기 (주차 다가가기 방향 잡기, 2026-11-16 사용자 결정).

왜 만들었나
- 주차 다가가기(PARK_APPROACH)에서 차가 기운 채 똑바로 가면 주차 칸에서 멀어진다 (2026-11-11 12:09 주행).
- 주차 표지판 앞에는 횡단보도가 있다. 차가 횡단보도와 수직이면 횡단보도 줄무늬들이 화면에서 **수평 한 줄**로 보인다.
  차가 왼쪽으로 기울면 줄의 오른쪽 끝이 더 가깝게(화면 아래로), 오른쪽으로 기울면 왼쪽 끝이 아래로 내려간다.

찾는 방법
1. 화면 아래쪽 띠(CW_ROI_X·CW_ROI_Y)에서 하얀(밝고 색이 옅은) 덩어리를 찾는다.
2. 줄무늬 모양만 남긴다: 크기 CW_MIN_AREA 이상, 가로가 세로보다 길되 너무 길지 않음 (차선 경계 흰 선·건너편 긴 줄무늬 거름).
3. 덩어리 가운데 점들 중 가장 많은 점이 지나는 거의 수평인 직선을 고른다 (두 점씩 골라 보는 RANSAC). 점이 CW_MIN_STRIPES 개 이상,
   가로로 CW_MIN_SPAN 이상 퍼져 있어야 횡단보도로 본다.
4. 기울기 → 차가 기운 각도: 땅 위 직선은 가까울수록(화면 아래일수록) 같은 각도에도 덜 기울어 보이므로
   각도 ≈ atan(기울기 × 초점거리 / (줄 높이 − 지평선 높이)).

숫자는 모두 config.py 의 CW_ 로 시작하는 값. 사진 한 장(2026-11-16 사용자 사진 1)으로만 맞춘 값이라 실기 로그를 보고 조정한다.
"""
import math

import cv2
import numpy as np

from car_control import config as C


def find_stripes(rgb):
    """하얀 줄무늬 덩어리 가운데 점 [(x, y) px] (원본 화면 좌표)."""
    h, w = rgb.shape[:2]
    x0, x1 = int(C.CW_ROI_X[0] * w), int(C.CW_ROI_X[1] * w)
    y0, y1 = int(C.CW_ROI_Y[0] * h), int(C.CW_ROI_Y[1] * h)
    hsv = cv2.cvtColor(rgb[y0:y1, x0:x1], cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, (0, 0, C.CW_V_MIN), (180, C.CW_S_MAX, 255))
    n, _lab, stats, cents = cv2.connectedComponentsWithStats(mask)
    scale = (w / 640.0) ** 2           # 넓이 기준은 640x480 화면 기준
    pts = []
    for i in range(1, n):
        _x, _y, bw, bh, area = stats[i]
        if area < C.CW_MIN_AREA * scale or bh < 2:
            continue
        ratio = bw / float(bh)
        if ratio < C.CW_ASPECT_RANGE[0] or ratio > C.CW_ASPECT_RANGE[1]:
            continue
        pts.append((cents[i][0] + x0, cents[i][1] + y0))
    return pts


def fit_row(pts, w):
    """가장 많은 점이 지나는 거의 수평 직선 → (기울기 dy/dx, 가운데 y, 그 직선 위 점들). 없으면 None."""
    if len(pts) < C.CW_MIN_STRIPES:
        return None
    tol = C.CW_INLIER_PX * w / 640.0
    max_gap = C.CW_MAX_GAP * w
    best = None
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            (xa, ya), (xb, yb) = pts[i], pts[j]
            if abs(xb - xa) < 1e-6:
                continue
            a = (yb - ya) / (xb - xa)
            if abs(a) > C.CW_MAX_SLOPE:
                continue
            inl = sorted(p for p in pts if abs(p[1] - (ya + a * (p[0] - xa))) <= tol)
            # 줄무늬는 고르게 붙어 있음: 크게 떨어진 점(옆 길 횡단보도 등)에서 끊고 가장 긴 묶음만
            run, longest = [], []
            for p in inl:
                if run and p[0] - run[-1][0] > max_gap:
                    run = []
                run.append(p)
                if len(run) > len(longest):
                    longest = list(run)
            if best is None or len(longest) > len(best):
                best = longest
    if best is None or len(best) < C.CW_MIN_STRIPES:
        return None
    xs = np.array([p[0] for p in best])
    if xs.max() - xs.min() < C.CW_MIN_SPAN * w:
        return None
    ys = np.array([p[1] for p in best])
    # 두 점씩 기울기의 가운데값 (줄무늬 하나가 1~2px 어긋나도 끌려가지 않게. 사진 1: 최소제곱 −5.6° → 가운데값이 덜 흔들림)
    slopes = [(ys[j] - ys[i]) / (xs[j] - xs[i]) for i in range(len(xs)) for j in range(i + 1, len(xs))
              if xs[j] - xs[i] > 1e-6]
    a = float(np.median(slopes))
    b = float(np.median(ys - a * xs))
    return a, a * w / 2.0 + b, best


def measure(rgb):
    """rgb 사진 → (차가 기운 각도 deg, 기울기, 줄 높이 비율, 줄무늬 수, 점들). 횡단보도를 못 찾으면 None.
    각도 + = 차가 왼쪽으로 기움(줄 오른쪽 끝이 아래) → 오른쪽으로 돌려야 함. TODO: 실기 확인 필요 (부호)"""
    h, w = rgb.shape[:2]
    row = fit_row(find_stripes(rgb), w)
    if row is None:
        return None
    a, y_mid, inl = row
    below = y_mid / h - C.CW_HORIZON_Y      # 지평선에서 아래로 (화면 높이 비율)
    if below < C.CW_MIN_BELOW:
        return None                         # 지평선에 너무 가까움 (멀어서 각도를 못 믿음)
    focal = C.CW_FOCAL_W * w                # 초점거리 px
    deg = math.degrees(math.atan(a * focal / (below * h)))
    return deg, a, y_mid / h, len(inl), inl
