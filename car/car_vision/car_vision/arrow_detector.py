"""노면 화살표 찾기 (D 성완, 규정 주행 7).

ROS 없이 사진 한 장만 받아서 판단한다 → 노트북에서 녹화 영상으로 바로 시험할 수 있다.

찾는 순서
  1) 크기를 640x480으로 맞추고 밝기 표준화 (장소마다 다른 조명 대응)
  2) 도로 부분(사진 아래쪽)에서 "주변보다 밝고, 색이 거의 없는(흰)" 곳만 남김
  3) 남은 덩어리 중 화살표만큼 크고, 꺾인 모양(속이 꽉 차지 않은)인 것을 고름
  4) 방향 판단: 화살표 = 아래 "기둥" + 위 "가로 막대". 가로 막대는 기둥에서 화살촉 쪽으로 뻗어 있다
     → 기둥 위치에서 가로 막대 끝까지 거리가 오른쪽이 더 멀면 RIGHT, 왼쪽이 더 멀면 LEFT
"""
import cv2
import numpy as np

from car_vision.brightness import normalize_light

# ===== 기준값 (11-09 이름(C) 녹화 영상으로 맞춤, 실기에서 다시 확인) =====
WORK_SIZE = (640, 480)        # 차 카메라와 같은 크기로 맞춰서 판단
ROAD_TOP = 0.40               # 사진 위에서 40% 아래부터만 본다 (벽·사람 제외)
WHITE_MAX_S = 70              # 색 진하기(S)가 이보다 낮아야 흰색            # TODO: 실기 확인 필요
WHITE_ABOVE_ROAD = 60         # 도로 평균 밝기보다 이만큼 더 밝아야 흰색   # TODO: 실기 확인 필요
MIN_AREA_RATIO = 0.004        # 도로 부분 넓이의 0.4% 이상이어야 화살표 후보
MAX_SOLIDITY = 0.80           # 꽉 찬 정도. 꺾인 화살표는 낮고, 줄무늬·막대는 높다
SKIP_SIDE_EDGE = True         # 사진 왼쪽·오른쪽 끝에 붙은 덩어리 제외 (트랙 가장자리 흰 띠·벽 쪽 물건)
MAX_LONG_RATIO = 5.0         # 긴 변/짧은 변이 이보다 크면 길쭉한 띠(차선 옆 흰 띠)라서 제외
TOP_BAND = 0.35               # 덩어리 위쪽 35%를 "가로 막대"로 봄
SHAFT_BAND = (0.55, 0.80)     # 덩어리 높이 55~80% 구간을 "기둥"으로 봄
MIN_SIDE_RATIO = 1.5          # 한쪽이 다른 쪽보다 1.5배 이상 멀어야 방향 확정


def white_mask(frame):
    """(흰 부분 마스크, 밝기 맞춘 사진, 도로 시작 y)를 돌려준다."""
    img = cv2.resize(frame, WORK_SIZE)
    img, _ = normalize_light(img)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    top = int(WORK_SIZE[1] * ROAD_TOP)
    road_v = hsv[top:, :, 2].mean()                         # 도로 평균 밝기 (장소마다 다름)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    road = hsv[top:]
    white = (road[:, :, 1] < WHITE_MAX_S) & (road[:, :, 2] > road_v + WHITE_ABOVE_ROAD)
    mask[top:][white] = 255
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)   # 작은 잡티 지우기
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # 작은 구멍 메우기
    return mask, img, top


def arrow_direction(blob):
    """화살표 덩어리(0/255 사진, 덩어리 크기로 잘린 것)의 방향. 'LEFT'/'RIGHT'/None."""
    h, w = blob.shape
    band_h = max(1, int(h * TOP_BAND))
    cols = np.where(blob[:band_h].any(axis=0))[0]           # 가로 막대가 있는 x 범위
    if len(cols) < 2:
        return None
    x0, x1 = cols[0], cols[-1]                              # 가로 막대 왼쪽 끝, 오른쪽 끝
    # 기둥은 원근 때문에 비스듬히 보인다 → 기둥 가운데 선을 따라 위로 연장해서 가로 막대와 만나는 곳을 찾는다
    ys, xs = [], []
    for y in range(int(h * SHAFT_BAND[0]), int(h * SHAFT_BAND[1])):
        row = np.where(blob[y])[0]
        if len(row):
            ys.append(y)
            xs.append(row.mean())                           # 그 줄에서 기둥의 가운데
    if len(ys) < 3:
        return None
    slope, intercept = np.polyfit(ys, xs, 1)                # 기둥 가운데 선: x = slope*y + intercept
    shaft_x = slope * (band_h / 2) + intercept              # 그 선이 가로 막대 높이에서 있는 x (= 꺾이는 곳)
    to_left, to_right = shaft_x - x0, x1 - shaft_x          # 기둥에서 막대 양 끝까지 거리
    # 가로 막대가 더 멀리 뻗은 쪽 = 화살촉 쪽
    if to_right > to_left * MIN_SIDE_RATIO:
        return 'RIGHT'
    if to_left > to_right * MIN_SIDE_RATIO:
        return 'LEFT'
    return None


def detect_arrow(frame):
    """사진 한 장에서 화살표 찾기.
    돌려주는 값: (방향 'LEFT'/'RIGHT'/None, 정보 dict)
      정보: box=(x, y, w, h) 640x480 기준, bottom=화살표 아래 끝 y 비율(0~1, 클수록 가까움), img, mask
    """
    mask, img, top = white_mask(frame)
    road_area = (WORK_SIZE[1] - top) * WORK_SIZE[0]
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in contours:
        area = cv2.contourArea(c)
        if area < road_area * MIN_AREA_RATIO:
            continue
        hull_area = cv2.contourArea(cv2.convexHull(c))
        solidity = area / max(hull_area, 1.0)
        if solidity > MAX_SOLIDITY:                         # 막대·줄무늬처럼 꽉 찬 모양은 제외
            continue
        bx, _, bw, _ = cv2.boundingRect(c)
        if SKIP_SIDE_EDGE and (bx <= 2 or bx + bw >= WORK_SIZE[0] - 2):  # 양옆 끝에 붙은 것 제외
            continue
        (_, _), (rw, rh), _ = cv2.minAreaRect(c)            # 덩어리를 감싸는 가장 작은 기울어진 네모
        if max(rw, rh) > MAX_LONG_RATIO * max(min(rw, rh), 1.0):   # 길쭉한 띠 제외
            continue
        if best is None or area > best[1]:
            best = (c, area)
    info = {'img': img, 'mask': mask, 'box': None, 'bottom': 0.0}
    if best is None:
        return None, info
    x, y, w, h = cv2.boundingRect(best[0])
    blob = np.zeros((h, w), np.uint8)
    cv2.drawContours(blob, [best[0] - [x, y]], -1, 255, -1)
    info['box'] = (x, y, w, h)
    info['bottom'] = (y + h) / WORK_SIZE[1]
    return arrow_direction(blob), info
