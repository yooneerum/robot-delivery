"""카메라 사진 밝기 맞추기 (D 성완).

경기장마다 조명이 다르다. 어디서든 인식 기준값이 같게 동작하도록, 인식하기 전에 사진을 "표준 밝기"로 맞춘다.
  1) 전체 밝기 맞추기 : 어두우면 밝게, 너무 밝으면 어둡게 → 평균 밝기를 목표값으로
  2) 부분 대비 맞추기 (CLAHE) : 그림자 진 곳·빛 반사된 곳이 섞여 있어도 구역마다 따로 또렷하게
인식 프로그램(화살표, 횡단보도)은 모두 normalize_light()를 거친 사진을 쓴다.
"""
import cv2

TARGET_BRIGHTNESS = 110   # 목표 평균 밝기 (0=검정 ~ 255=흰색)        # TODO: 실기 확인 필요
MIN_GAIN = 0.5            # 너무 밝을 때 최대 절반까지 어둡게
MAX_GAIN = 3.0            # 어두울 때 최대 3배까지 밝게 (더 키우면 잡티가 많아짐)
CLAHE_CLIP = 2.0          # 부분 대비를 얼마나 세게 할지                # TODO: 실기 확인 필요
CLAHE_GRID = (8, 8)       # 사진을 가로세로 8칸씩 나눠서 칸마다 따로 맞춤

_clahe = cv2.createCLAHE(clipLimit=CLAHE_CLIP, tileGridSize=CLAHE_GRID)


def normalize_light(frame):
    """(밝기를 맞춘 사진, 곱한 배수)를 돌려준다. 색(빨강·노랑 같은 색 종류)은 바꾸지 않고 밝기만 바꾼다."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)     # H=색 종류, S=색 진하기, V=밝기 로 나눔
    v = hsv[:, :, 2]
    gain = TARGET_BRIGHTNESS / max(v.mean(), 1.0)    # 목표 밝기가 되려면 몇 배 해야 하는지
    gain = min(MAX_GAIN, max(MIN_GAIN, gain))        # 너무 크거나 작지 않게 자름
    v = cv2.convertScaleAbs(v, alpha=gain)           # 1) 전체 밝기 맞추기
    hsv[:, :, 2] = _clahe.apply(v)                   # 2) 구역마다 대비 맞추기
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR), gain
