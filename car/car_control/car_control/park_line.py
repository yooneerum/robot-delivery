"""주차 옆이동 중 앞뒤 거리 맞추기용: 화면 아래쪽 노란 선(주차 구역 테두리)의 높이 재기 (2026-11-16 사용자 요청).

사용자 사진: 옆이동 끝 자리에서 표지판이 화면 왼쪽에 크게 보이고, 주차 구역 노란 테두리가 화면 아래 끝에 닿아 있음.
→ 아래 띠(ROI) 안에서 노란 픽셀이 가로로 충분히 많은 줄 중 가장 아래 줄의 높이(화면 비율)를 돌려준다.
   노란 판정은 차선과 같은 LAB 기준(lane_detector.get_binary)을 쓴다. ROS 없이 시험할 수 있게 numpy 만 쓴다.
"""
import numpy as np


def bottom_band(binary, roi_x=(0.0, 1.0), roi_y=(0.8, 1.0), min_frac=0.10):
    """가장 아래 노란 띠의 (위 끝 y, 아래 끝 y) 화면 비율, 없으면 None. 띠 = 노란 줄이 위아래로 이어진 묶음."""
    h, w = binary.shape[:2]
    x0, x1 = int(roi_x[0] * w), int(roi_x[1] * w)
    y0, y1 = int(roi_y[0] * h), int(roi_y[1] * h)
    roi = binary[y0:y1, x0:x1]
    if roi.size == 0:
        return None
    full = np.count_nonzero(roi, axis=1) >= min_frac * (x1 - x0)
    rows = np.nonzero(full)[0]
    if rows.size == 0:
        return None
    bot = int(rows[-1])
    top = bot
    while top - 1 >= 0 and full[top - 1]:
        top -= 1
    return (y0 + top) / float(h), (y0 + bot) / float(h)


def bottom_line_y(binary, roi_x=(0.0, 1.0), roi_y=(0.8, 1.0), min_frac=0.10):
    """binary: 노란 부분이 0 이 아닌 2차원 배열. 반환: 가장 아래 노란 줄의 y (0 위 ~ 1 아래), 없으면 None."""
    h, w = binary.shape[:2]
    x0, x1 = int(roi_x[0] * w), int(roi_x[1] * w)
    y0, y1 = int(roi_y[0] * h), int(roi_y[1] * h)
    roi = binary[y0:y1, x0:x1]
    if roi.size == 0:
        return None
    counts = np.count_nonzero(roi, axis=1)
    rows = np.nonzero(counts >= min_frac * (x1 - x0))[0]
    if rows.size == 0:
        return None
    return (y0 + int(rows[-1])) / float(h)
