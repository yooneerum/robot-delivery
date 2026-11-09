"""차선(노란 선) 검출.

원본: recovered 의 example/self_driving/lane_detect.py (LaneDetector)
바꾼 점
- DEPTH_CAMERA_TYPE 환경변수가 없어도 KeyError 가 나지 않게 기본값 ascamera
- LAB 기준값 yaml 경로를 인자로 받음
- 디버그용 함수(add_horizontal_line 등)는 주행에 안 쓰여서 뺌
- 반환값: (그림, angle, max_center_x). max_center_x 가 -1 이면 차선 없음
"""
import math
import os

import cv2
import numpy as np
import yaml

# (y시작, y끝, x시작, x끝, 가중치). 화면 왼쪽 절반(0~320)만 본다 → 왼쪽 노란 선 추종
ROIS_ASCAMERA = ((338, 360, 0, 320, 0.7), (292, 315, 0, 320, 0.2), (248, 270, 0, 320, 0.1))
ROIS_OTHER = ((450, 480, 0, 320, 0.7), (390, 480, 0, 320, 0.2), (330, 480, 0, 320, 0.1))
# TODO: 실기 확인 필요 — 카메라 이미지 크기(640x480?)와 노란 선이 정말 차 왼쪽에 있는지


class LaneDetector:
    def __init__(self, color, lab_config_path):
        with open(lab_config_path, 'r') as f:
            lab_data = yaml.safe_load(f)
        rng = lab_data['lab']['Stereo'][color]
        self.lab_min = tuple(rng['min'])
        self.lab_max = tuple(rng['max'])
        camera = os.environ.get('DEPTH_CAMERA_TYPE', 'ascamera')
        self.rois = ROIS_ASCAMERA if camera == 'ascamera' else ROIS_OTHER

    def get_binary(self, rgb_image):
        img_lab = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2LAB)
        img_blur = cv2.GaussianBlur(img_lab, (3, 3), 3)
        mask = cv2.inRange(img_blur, self.lab_min, self.lab_max)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        return cv2.dilate(cv2.erode(mask, kernel), kernel)

    @staticmethod
    def _max_contour(contours, threshold):
        best, best_area = None, threshold
        for c in contours:
            area = math.fabs(cv2.contourArea(c))
            if area > best_area:
                best, best_area = c, area
        return best

    def __call__(self, binary, result_image):
        h, w = binary.shape[:2]
        centers = []
        for y0, y1, x0, x1, _ in self.rois:
            blob = binary[y0:y1, x0:x1]
            contours = cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_TC89_L1)[-2]
            c = self._max_contour(contours, 30)
            if c is None:
                centers.append(-1)
                continue
            box = np.intp(cv2.boxPoints(cv2.minAreaRect(c)))
            box[:, 0] += x0
            box[:, 1] += y0
            cv2.drawContours(result_image, [box], -1, (255, 255, 0), 2)
            cx = (box[0, 0] + box[2, 0]) / 2
            cy = (box[0, 1] + box[2, 1]) / 2
            cv2.circle(result_image, (int(cx), int(cy)), 5, (0, 0, 255), -1)
            centers.append(cx)

        found = [(c, roi[-1]) for c, roi in zip(centers, self.rois) if c != -1]
        if not found:
            return result_image, None, -1
        # 원본은 찾은 ROI 만 더하고 1.0 으로 나눠 치우쳤음 → 찾은 ROI 가중치 합으로 나눈다
        center_pos = sum(c * wgt for c, wgt in found) / sum(wgt for _, wgt in found)
        angle = math.degrees(-math.atan((center_pos - w / 2.0) / (h / 2.0)))
        max_center_x = max(c for c, _ in found)  # 원본 self_driving 이 쓰는 값
        return result_image, angle, max_center_x
