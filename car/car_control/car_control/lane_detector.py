"""차선(노란 선) 검출.

원본: recovered/self_driving/lane_detect.py (LaneDetector)
바꾼 점
- DEPTH_CAMERA_TYPE 환경변수가 없어도 KeyError 가 나지 않게 기본값 ascamera
- LAB 기준값 yaml 경로를 인자로 받음
- 디버그용 함수(add_horizontal_line 등)는 주행에 안 쓰여서 뺌
- 선 고르기 (원본 실기 주행 영상에서 확인한 문제)
  원본은 ROI 마다 가장 큰 덩어리를 고르고, 그중 가장 오른쪽 x(max_center_x)를 썼다.
  교차로에서 차가 방향을 틀면 초록 섬의 노란 테두리가 화면 왼쪽 절반에 들어오는데,
  이 테두리가 오른쪽에 잡히면 강한 우회전이 걸려 섬 위로 올라갔다.
  → ROI 마다 '지금까지 따라가던 선'에 가장 가까운 덩어리를 고른다 (추적).
    처음이거나 오래 놓쳤으면 가장 왼쪽 덩어리(바깥 선)를 고른다.
    직전 위치에서 max_jump 픽셀보다 멀리 있는 덩어리는 다른 선으로 보고 무시한다.
  → 차선 위치는 찾은 ROI 들의 가중 평균 (가까운 ROI 가중치가 큼)
- 반환값: (그림, angle, lane_x). lane_x 가 -1 이면 차선 없음
- 2026-11-11 (09:16 주행 영상)
  - 빛반사: 하얗게 바랜 노란 선은 기본 LAB 기준에서 사라짐 → 그 ROI 에서만 느슨한 HSV 기준(glare_hsv)으로 다시 찾음 (보라 상자)
  - 출발 직후(reset(strict_frames)): 새로 잡는 선은 화면 왼쪽(strict_max_x 미만)만. 길 가운데에서 출발하면 오른쪽 노란 선을 잡아 길을 벗어났음
"""
import math
import os

import cv2
import numpy as np
import yaml

# (y시작, y끝, x시작, x끝, 가중치). 화면 왼쪽 절반(0~320)만 본다 → 왼쪽 노란 선 추종
ROIS_ASCAMERA = ((338, 360, 0, 320, 0.7), (292, 315, 0, 320, 0.2), (248, 270, 0, 320, 0.1))
ROIS_OTHER = ((450, 480, 0, 320, 0.7), (390, 480, 0, 320, 0.2), (330, 480, 0, 320, 0.1))
# TODO: 실기 확인 필요 — 카메라 이미지 크기(640x480?)

MIN_AREA = 30  # 원본과 같은 값. 이보다 작은 덩어리는 잡음으로 본다


class LaneDetector:
    def __init__(self, color, lab_config_path, max_jump=40, reset_frames=10, roi_x_max=None,
                 glare_hsv=None, strict_max_x=None):
        with open(lab_config_path, 'r') as f:
            lab_data = yaml.safe_load(f)
        rng = lab_data['lab']['Stereo'][color]
        self.lab_min = tuple(rng['min'])
        self.lab_max = tuple(rng['max'])
        camera = os.environ.get('DEPTH_CAMERA_TYPE', 'ascamera')
        self.rois = ROIS_ASCAMERA if camera == 'ascamera' else ROIS_OTHER
        if roi_x_max is not None:  # 원본은 왼쪽 절반만 봤음. 넓히면 커브에서 선이 영역 밖으로 덜 나간다
            self.rois = tuple((y0, y1, x0, roi_x_max, wgt) for y0, y1, x0, _, wgt in self.rois)
        self.max_jump = max_jump          # 한 번에 이만큼 넘게 움직인 덩어리는 다른 선
        self.reset_frames = reset_frames  # 이 프레임 수만큼 놓치면 추적을 버리고 다시 가장 왼쪽 선
        self.glare_hsv = glare_hsv        # (min, max) HSV. 빛반사로 기본 LAB 기준에서 선이 사라진 ROI 에만 쓰는 느슨한 기준
        self.strict_max_x = strict_max_x  # 출발 직후: 새로 잡는 선은 이 x 보다 왼쪽만 (오른쪽 노란 선을 잡지 않게)
        self.strict_frames = 0
        self.used_glare = False           # 마지막 프레임에서 느슨한 기준을 썼는지 (로그·화면 표시용)
        self.reset()

    def reset(self, strict_frames=0):
        """추적 초기화. 회전 동작이 끝난 뒤처럼 선 위치가 크게 바뀌었을 때 부른다.
        strict_frames > 0 이면 그 프레임 수 동안 새로 잡는 선을 화면 왼쪽(strict_max_x 미만)으로 제한 (출발할 때)."""
        self.track = [None] * len(self.rois)
        self.miss = [0] * len(self.rois)
        self.strict_frames = strict_frames if self.strict_max_x is not None else 0

    def get_binary_glare(self, rgb_image):
        """빛반사로 하얗게 바랜 노란 선(2026-11-11 영상 202초: S≈75, V≈230, LAB L≈225)도 잡는 느슨한 HSV 기준."""
        hsv = cv2.cvtColor(cv2.GaussianBlur(rgb_image, (3, 3), 3), cv2.COLOR_RGB2HSV)
        mask = cv2.inRange(hsv, tuple(self.glare_hsv[0]), tuple(self.glare_hsv[1]))
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        return cv2.dilate(cv2.erode(mask, kernel), kernel)

    def get_binary(self, rgb_image):
        img_lab = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2LAB)
        img_blur = cv2.GaussianBlur(img_lab, (3, 3), 3)
        mask = cv2.inRange(img_blur, self.lab_min, self.lab_max)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        return cv2.dilate(cv2.erode(mask, kernel), kernel)

    @staticmethod
    def _blobs(binary_roi, x0, y0):
        """ROI 안의 덩어리들 → [(중심 x, 화면 좌표 상자)]"""
        contours = cv2.findContours(binary_roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_TC89_L1)[-2]
        out = []
        for c in contours:
            if math.fabs(cv2.contourArea(c)) <= MIN_AREA:
                continue
            box = np.intp(cv2.boxPoints(cv2.minAreaRect(c)))
            box[:, 0] += x0
            box[:, 1] += y0
            out.append(((box[0, 0] + box[2, 0]) / 2.0, box))
        return out

    def _pick(self, i, blobs):
        """ROI i 에서 따라갈 덩어리 하나 고르기. 없으면 None."""
        prev = self.track[i]
        if prev is None:
            if self.strict_frames > 0:
                # 출발 직후 (2026-11-11): 길 가운데에 두면 왼쪽 선이 화면 끝에 걸려 안 잡히고 오른쪽 노란 선이 '가장 왼쪽'이 됐음
                blobs = [b for b in blobs if b[0] < self.strict_max_x]
            return min(blobs, key=lambda b: b[0]) if blobs else None  # 가장 왼쪽 = 바깥 선
        near = [b for b in blobs if abs(b[0] - prev) <= self.max_jump]
        return min(near, key=lambda b: abs(b[0] - prev)) if near else None

    def __call__(self, binary, result_image, glare_rgb=None):
        """glare_rgb(원본 RGB)를 주면, 기본 기준으로 고를 선이 없는 ROI 에서만 느슨한 빛반사 기준으로 다시 찾는다."""
        h, w = binary.shape[:2]
        found = []  # (x, 가중치)
        glare_bin = None
        self.used_glare = False
        if self.strict_frames > 0:
            self.strict_frames -= 1
        for i, (y0, y1, x0, x1, weight) in enumerate(self.rois):
            blobs = self._blobs(binary[y0:y1, x0:x1], x0, y0)
            for _, box in blobs:  # 후보는 얇게, 고른 선은 굵게
                cv2.drawContours(result_image, [box], -1, (120, 120, 0), 1)
            chosen = self._pick(i, blobs)
            if chosen is None and glare_rgb is not None and self.glare_hsv is not None:
                if glare_bin is None:
                    glare_bin = self.get_binary_glare(glare_rgb)   # 필요할 때만 한 번 계산
                gblobs = self._blobs(glare_bin[y0:y1, x0:x1], x0, y0)
                chosen = self._pick(i, gblobs)
                if chosen is not None:
                    self.used_glare = True
                    cv2.drawContours(result_image, [chosen[1]], -1, (255, 0, 255), 2)   # 빛반사 기준으로 찾은 선은 보라
            if chosen is None:
                self.miss[i] += 1
                if self.miss[i] >= self.reset_frames:
                    self.track[i] = None
                continue
            cx, box = chosen
            self.track[i] = cx
            self.miss[i] = 0
            cv2.drawContours(result_image, [box], -1, (255, 255, 0), 2)
            cv2.circle(result_image, (int(cx), int((y0 + y1) / 2)), 5, (0, 0, 255), -1)
            found.append((cx, weight))

        if not found:
            return result_image, None, -1
        lane_x = sum(x * wgt for x, wgt in found) / sum(wgt for _, wgt in found)
        angle = math.degrees(-math.atan((lane_x - w / 2.0) / (h / 2.0)))
        return result_image, angle, lane_x
