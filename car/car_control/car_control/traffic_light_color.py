"""신호등 불빛 색 검출 (yolov5 신호등 인식의 보조).

왜 만들었나 (2026-11-11 09:16 주행 영상)
- 길 가운데에서 빨간불이 화면 오른쪽(x≈0.83)에 크게 또렷이 보이는데 yolov5 는 그 신호등에 red 상자를 한 번도 안 냄.
  대신 벽 윗부분 아무것도 없는 곳에 red 0.92·0.93 상자를 냄 (오인식). 초록불은 신호등에 green 상자가 잘 나옴.
- 그래서 빨간불은 yolov5 를 믿을 수 없다 → 카메라 사진에서 '켜진 빨간 불빛 + 그 아래 검은 신호등 몸통'을 직접 찾는다.

찾는 방법
1. 화면 오른쪽 위(ROI)에서 밝고 진한 빨강(또는 초록) 덩어리를 찾는다.
   켜진 불빛은 가운데가 하얗게 날아가고 테두리만 빨갛게 찍히므로, 바깥 윤곽(RETR_EXTERNAL)으로 구멍을 메워 크기를 잰다.
2. 덩어리가 둥글어야 한다 (원형도). 사각 표지판 테두리·글자 배경 등을 거른다.
3. 신호등 몸통: 빨간불이면 불빛 바로 아래(노랑·초록 자리), 초록불이면 바로 위(빨강·노랑 자리)가 어두워야 한다.
   벽·천장의 빨간 물건, 상차 구역 빨간 공(몸통 없음)을 거른다.
4. 스스로 빛남 (2026-11-11 10:03 추가): 덩어리 안에 거의 하얀(밝기 TL_CORE_V 이상) 부분이 TL_CORE_FRAC 이상.
   검은 옷 앞의 손을 빨간 불빛으로 본 일이 있어서. 화면 위쪽(사람 손 높이)도 ROI 에서 뺐다.

숫자는 모두 config.py 의 TL_ 로 시작하는 값. 영상 캡처로만 맞춘 값이라 실기에서 로그를 보고 조정한다.
"""
import cv2
import numpy as np

from car_control import config as C


def _lamp_mask(hsv, color):
    s_min, v_min = C.TL_LAMP_S_MIN, C.TL_LAMP_V_MIN
    if color == 'red':
        # 빨강은 색상환 양 끝 (OpenCV H 0~180)
        m1 = cv2.inRange(hsv, (0, s_min, v_min), (C.TL_RED_H_LOW_MAX, 255, 255))
        m2 = cv2.inRange(hsv, (C.TL_RED_H_HIGH_MIN, s_min, v_min), (180, 255, 255))
        return cv2.bitwise_or(m1, m2)
    return cv2.inRange(hsv, (C.TL_GREEN_H_RANGE[0], s_min, v_min), (C.TL_GREEN_H_RANGE[1], 255, 255))


def find_lamp(rgb, color):
    """rgb 사진에서 켜진 신호등 불빛(color 'red'|'green')을 찾는다.
    찾으면 (x 비율, y 비율, 지름 px), 없으면 None. 여러 개면 가장 큰 것."""
    h, w = rgb.shape[:2]
    x0, x1 = int(C.TL_ROI_X[0] * w), int(C.TL_ROI_X[1] * w)
    y0, y1 = int(C.TL_ROI_Y[0] * h), int(C.TL_ROI_Y[1] * h)
    roi = rgb[y0:y1, x0:x1]
    hsv = cv2.cvtColor(roi, cv2.COLOR_RGB2HSV)
    mask = _lamp_mask(hsv, color)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    gray_v = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)[..., 2]
    best = None
    for c in contours:
        # 가운데가 하얗게 날아간 불빛은 빨간 테두리가 끊긴 고리로만 찍힘 (영상 62초) → 볼록 껍질로 메워서 잰다
        c = cv2.convexHull(c)
        area = cv2.contourArea(c)
        if not (C.TL_MIN_AREA <= area <= C.TL_MAX_AREA):
            continue
        per = cv2.arcLength(c, True)
        if per <= 0 or 4 * np.pi * area / (per * per) < C.TL_MIN_CIRCULARITY:
            continue
        bx, by, bw, bh = cv2.boundingRect(c)
        if not (1 / C.TL_MAX_ASPECT <= bw / float(bh) <= C.TL_MAX_ASPECT):
            continue
        cx, cy = x0 + bx + bw / 2.0, y0 + by + bh / 2.0
        d = max(bw, bh)
        # 신호등 몸통 확인: 빨강은 아래, 초록은 위가 어두워야 함 (불빛 지름의 TL_HOUSING_FROM~TO 배 떨어진 곳)
        sign = 1 if color == 'red' else -1
        ya = int(cy + sign * C.TL_HOUSING_FROM * d)
        yb = int(cy + sign * C.TL_HOUSING_TO * d)
        ya, yb = sorted((ya, yb))
        xa, xb = int(cx - d / 2), int(cx + d / 2)
        ya, yb = max(0, ya), min(h, yb)
        xa, xb = max(0, xa), min(w, xb)
        if yb - ya < 2 or xb - xa < 2:
            continue                       # 몸통 자리가 화면 밖이면 확인 못 함 → 버림
        if float(np.median(gray_v[ya:yb, xa:xb])) > C.TL_HOUSING_MAX_V:
            continue
        # 스스로 빛나는지: 켜진 불빛은 가운데가 거의 하얗게 날아감 (영상: 밝기 230 이상이 15~27%).
        # 2026-11-11 10:03: 검은 옷 앞의 손을 빨간 불빛으로 봄 → 손·피부는 빛을 받기만 해서 이렇게 밝은 부분이 거의 없음
        fill = np.zeros((h, w), np.uint8)
        cv2.drawContours(fill, [c + np.array([x0, y0])], -1, 255, -1)
        inside = gray_v[fill > 0]
        if inside.size == 0 or np.mean(inside >= C.TL_CORE_V) < C.TL_CORE_FRAC:
            continue
        if best is None or area > best[3]:
            best = (cx / w, cy / h, d, area)
    return None if best is None else best[:3]
