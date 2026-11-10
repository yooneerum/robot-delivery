# arm/arm_vision/car_detect.py  ← B 담당
# [작업 1.6] 상차 구역에 도착한 자동차를 로봇팔 카메라로 "스스로" 감지한다 (로봇 규정 3: 사람이 시작 신호를 주지 않음).
#
# 방법: "빈 도로 사진과 비교하기"
#   1) 프로그램을 켜면 처음 LEARN_FRAMES장(자동차가 없는 빈 도로)을 모아 기준 사진으로 기억한다.
#   2) 그다음 사진마다 기준 사진과 비교해서, 감지 영역(CAR_ROI) 중 많이 달라진 부분의 비율을 잰다.
#   3) 그 비율이 CAR_AREA_RATIO 이상인 상태가 CONFIRM_SEC초 동안 계속되면 "자동차 도착"으로 판단한다.
#      (장 수가 아니라 시간으로 센다: 카메라는 1초에 30장쯤 찍어서, 5장이면 0.17초라 손만 넣어도 넘어감)
#   4) "자동차 모습"으로 판단 (2026-11-10 변경): 자동차는 검은 차체·회색 바구니·은색 카메라처럼 전부 색이 없다(무채색).
#      그래서 달라진 점 중 "색이 없는 점"만 세서 그 비율로 판단한다 → 살색 손은 빼고 센다.
#      (실제 대회에서는 대기 자세와 자동차 사이가 멀어서 바구니 안 반쪽 공이 안 보일 수 있음 → 공을 꼭 보지 않음)
#      공이 보이면 그것도 자동차 증거로 같이 쓴다 (공 + 크게 바뀜).
#   5) 팔이 움직이면 화면 전체가 흔들리므로(앞 사진과의 차이가 큼) 그동안은 판단하지 않고,
#      팔이 멈추면 1초 뒤 다시 판단한다. 팔 자리가 조금 옮겨졌으면 트랙 선 가장자리만 가는 띠로 바뀌는데,
#      가는 띠는 자동차 모습으로 세지 않고, 3초 멈춰 있으면 빈 도로로 다시 기억한다.
#   - 자동차 모양·색을 몰라도 되고, 그리퍼 날처럼 늘 보이는 것은 기준 사진에 들어가서 무시된다.
#   - 자동차가 없을 때는 기준 사진을 아주 천천히 갱신해서, 조명이 조금씩 바뀌어도 따라간다.
#
# 주의:
#   - 로봇팔이 "대기 자세"로 가만히 있을 때만 맞다. 팔이 움직이면 화면 전체가 바뀌어서 감지가 틀린다.
#   - 켤 때 카메라 아래에 자동차·사람 손이 없어야 한다 (그게 기준 사진이 되므로).
#
# 사용 예 (로봇팔 Docker 컨테이너 안):
#   python3 car_detect.py --camera           ← 빈 도로를 기억한 뒤, 자동차가 오면 "자동차 도착!" 출력
#   python3 car_detect.py --camera --save    ← 도착 순간 사진 저장 (달라진 곳을 빨갛게 표시)
#   python3 car_detect.py --camera --stop    ← 도착하면 정지 요청(/arm/stop_request)도 실제로 보냄 (ROS 2 필요)
#   python3 car_detect.py --camera --debug   ← 공을 못 잡을 때: 3초마다 "왜 탈락했는지" 출력 + 사진 저장
#   (--camera로 켜면 기본으로 내 컴퓨터에 카메라 창이 뜬다: 바뀐 곳 빨강, 공 초록 동그라미, 상태 글자.
#    도착해도 안 끝나고 자동차가 떠나면 다시 기다림. Ctrl+C로 끄면 화면 창도 스스로 닫힘)
#   python3 car_detect.py --camera --no-view ← 화면 없이 (도착하면 바로 끝남)
# 끝낼 때는 Ctrl+C
#
# A(연주)의 run_mission.py에서 쓰는 법 (카메라는 A의 BallEye가 이미 열어 둔 것을 같이 쓴다):
#   detector = CarDetector()
#   detector.learn(eye.frames(LEARN_FRAMES))     ← 대기 자세 + 자동차 없을 때 빈 도로 기억
#   detector.update(eye.frame())[0]              ← 도착했는지 (1.5초 확인 포함, 한 번 True면 reset() 전까지 True)
#   detector.present(eye.frame())                ← 지금 자동차가 있는지 (떠났는지 볼 때)
#   detector.reset()                             ← 자동차가 떠난 뒤 다음 자동차를 기다리기 전에
#   x, off_cm = detector.position(eye.frames(10)) ← /car/stopped 받은 뒤, 팔 움직이기 전(대기 자세)에 자동차가 멈춘 위치
#                                                   off_cm: +면 기준보다 더 감, -면 덜 옴 → 공 넣는 위치를 그만큼 옮김
#
# 자동차 멈춘 위치 기준값 재는 법 (연주님 대기 자세·공 넣는 위치 티칭 때 같이):
#   1) 자동차를 "딱 좋은 자리"에 세움 → --camera 화면/터미널의 "가로 위치 x" → CAR_REF_X에 넣기
#   2) 자동차를 5cm 앞(왼쪽)으로 옮겨 세움 → x가 몇 픽셀 줄었는지 → CAR_CM_PER_PX = 5 / 줄어든 픽셀

import sys
import time

import cv2
import numpy as np

import color_config as color_cfg   # 공 색 범위 (색 인식과 같은 기준)
from color_detect import BLUE, RED, color_mask, open_camera, save_snapshot, skip_warmup  # 카메라 열기·사진 저장은 색 인식과 같이 쓴다

# ===== 자동차 감지 설정 (실측해서 바꿀 값) =====
LEARN_FRAMES = 20          # 빈 도로 기준 사진을 만들 때 모을 장수
DIFF_THRESHOLD = 35        # 기준 사진과 밝기 차이가 이보다 크면 "달라진 점"  # TODO: 실기 확인 필요
CAR_AREA_RATIO = 0.25      # 전체 변화(색 상관없이)가 이 비율 이상 + 반쪽 공이 보이면 "자동차 같음" (공이 보일 때의 경로)
                           # 2026-11-10 실측: 자동차 도착 때 37~41% (차체+회색 바구니), 손+빨간 볼펜 12~16% → 25%로 거름
CONFIRM_SEC = 0.5          # "자동차 같음"이 이 시간(초) 동안 계속돼야 도착 (1.5→0.5: 손·LED·볼펜은 색·크기·모양 기준이 이미 거름)
                           # 너무 길면 자동차가 그만큼 더 지나가서 멈춤 → C의 APPROACH 속도와 맞춰 조정  # TODO: 실기 확인 필요
BG_UPDATE_RATE = 0.02      # 자동차가 없을 때 기준 사진을 새 사진 쪽으로 얼마나 섞을지 (조명 변화 따라가기)
BG_UPDATE_MAX_RATIO = 0.03 # 달라진 비율이 이보다 작을 때만 섞음 (자동차가 들어오는 중 5~25%일 때 섞으면 자동차가 빈 도로에 묻힘)
CAR_ROI = (0.0, 0.0, 1.0, 1.0)  # 감지 영역 (왼쪽, 위, 오른쪽, 아래 비율). 자동차가 들어오는 도로 부분  # TODO: 실기 확인 필요

# ===== 반쪽 공 확인 설정 (자동차가 들어오면 바구니 안 반쪽 공이 카메라에 보임) =====
CAR_SAT_MAX = 70           # 진하기(S)가 이보다 작으면 "색 없는 점"(검정·회색·은색) → 자동차 모습으로 셈 (손 S 96~117은 빠짐)  # TODO: 실기 확인 필요
CAR_SOLID_PX = 25           # 이 크기(픽셀)보다 가는 변화는 지움: 팔이 살짝 옮겨지면 트랙 선 가장자리가 가는 띠로 바뀜 (자동차는 넓적한 덩어리)  # TODO: 실기 확인 필요
CAR_SHAPE_RATIO = 0.12     # 자동차 모습(색 없는 넓적한 변화)이 감지 영역의 이 비율 이상이면 "자동차 같음" — 멀리 있는 작은 자동차도 잡게 낮춤  # TODO: 실제 거리에서 --debug로 재서 조정
CHECK_BALL = False         # True면 반쪽 공이 꼭 보여야 도착 (예전 방식). False면 자동차 모습(색 없는 변화)만으로도 도착
CAR_BALL_MIN_AREA_PX = 1500  # 공 덩어리가 이 넓이(픽셀) 이상이어야 함 (A와 같은 값: 자동차 빨간 LED 거르기)  # TODO: 실기 확인 필요
CAR_RED_S_MIN = 145        # 빨간 덩어리는 가운데 진하기(S)가 이 이상이어야 공. 2026-11-09 실측: 빨간 공 178, 손 98~117 → 중간값  # TODO: 경기장 조명에서 다시 확인
CAR_BALL_MAX_AREA_PX = 30000  # 이보다 크면 공이 아님 (카메라 바로 앞의 손 등)  # TODO: 실기 확인 필요
CAR_BALL_MIN_FILL = 0.35   # 덩어리가 자기를 감싸는 원을 이만큼 채워야 함. 실측: 도착 때 공 0.51~0.94
                           # (자동차가 들어오는 중 초승달처럼 보일 땐 0.27 → 공이 더 보이면 통과). 가는 볼펜 등은 거름
CAR_BALL_MAX_ASPECT = 3.0  # 긴 변 / 짧은 변이 이보다 크면 공이 아님 (볼펜·막대처럼 길쭉한 빨간 물건)
# 화면 가장자리에 닿아 잘린 덩어리는 모양이 덜 동그랗게 계산되므로 느슨하게 본다
# (2026-11-10 실측: 오른쪽 끝에서 들어오는 빨간 공 동그란 정도 0.22~0.34, 길쭉 2.7~4.1 / 볼펜 0.07~0.13, 10~16)
CAR_EDGE_MIN_FILL = 0.2
CAR_EDGE_MAX_ASPECT = 5.0
# ===== 빈 도로 다시 기억하기 (팔이 대기 자세로 돌아올 때 자리가 조금 달라지는 문제) =====
# 2026-11-10 실측: 팔을 접었다가 대기 자세로 다시 보내면 자동차가 없어도 달라진 비율 34~35%가 계속 나옴
# → "크게 바뀌었는데 공은 없고, 화면이 가만히 있는" 상태가 RELEARN_SEC 동안 계속되면 지금 화면을 빈 도로로 다시 기억
RELEARN_SEC = 3.0          # 이만큼(초) 가만히 있으면 다시 기억  # TODO: 실기 확인 필요
STILL_MOTION = 2.0         # 앞 사진과의 평균 밝기 차이가 이보다 작으면 "가만히 있음" (움직이는 자동차·손은 큼)
CAMERA_MOVE_MOTION = 12.0  # 앞 사진과의 평균 밝기 차이가 이보다 크면 "팔(카메라)이 움직이는 중"  # TODO: --debug로 실측 (자동차 들어올 때 / 팔 움직일 때)
CAMERA_SETTLE_SEC = 1.0    # 팔이 멈추고 이만큼 가만히 있으면 다시 판단 시작
PRINT_INTERVAL_SEC = 0.5   # 카메라 시험 때 상태를 몇 초마다 보여 줄지

# ===== 자동차가 멈춘 위치 재기 (2026-11-10 추가) =====
# 바구니는 자동차 위에 고정 + 상차 구역은 직선 → 바뀌는 건 "자동차가 트랙을 따라 어디서 멈췄나" 하나뿐.
# 팔 카메라 화면에서 자동차는 오른쪽 → 왼쪽으로 지나가므로, 화면 가로 위치(x 픽셀)만 보면 된다.
#   x가 기준보다 작음(왼쪽) = 더 감 / 기준보다 큼(오른쪽) = 덜 옴
# 꼭 "대기 자세"에서 재야 한다 (카메라가 팔에 붙어 있어서 팔이 움직이면 기준이 틀어짐).
CAR_REF_X = None           # 연주님이 공 넣는 위치를 티칭할 때 자동차 가운데가 보인 x 픽셀  # TODO: 티칭 때 실측해서 넣기
CAR_CM_PER_PX = None       # 화면 1픽셀 = 도로 위 몇 cm (자동차를 5cm 앞/뒤로 옮겨 세워 x 변화로 계산)  # TODO: 실측
CAR_POS_MIN_RATIO = 0.03   # 자동차 모습이 감지 영역의 이 비율보다 적으면 위치를 재지 않음 (너무 조금 보임)


def to_gray(frame):
    """비교하기 쉽게 흑백 + 살짝 흐리게 (자잘한 잡티·카메라 떨림 줄이기)."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(gray, (21, 21), 0)


def roi_slice(shape):
    """CAR_ROI 비율을 실제 픽셀 범위로 바꾼다."""
    h, w = shape[:2]
    left, top, right, bottom = CAR_ROI
    return slice(int(top * h), int(bottom * h)), slice(int(left * w), int(right * w))


def find_ball(frame, changed_mask=None, report=None):
    """사진에서 반쪽 공(빨강/파랑)을 찾는다. 찾으면 ("RED"/"BLUE", x, y, 반지름), 없으면 None.
    changed_mask를 주면 "달라진 곳" 근처에서만 찾는다 (늘 있는 빨강·파랑 물건은 제외).
    색 범위는 B의 color_config(RED_RANGES / BLUE_RANGES)를 같이 쓴다.
    report에 빈 리스트를 주면 큰 덩어리마다 "왜 통과/탈락했는지"를 글로 채운다 (--debug)."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    near = None
    if changed_mask is not None:
        near = cv2.dilate(changed_mask, np.ones((15, 15), np.uint8))   # 달라진 곳을 조금 넓혀서 테두리까지 포함
    best, best_area = None, 0.0
    for color, ranges in ((RED, color_cfg.RED_RANGES), (BLUE, color_cfg.BLUE_RANGES)):
        mask = color_mask(hsv, ranges)                       # 그 색인 점만 흰색으로
        if near is not None:
            mask = cv2.bitwise_and(mask, near)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))   # 자잘한 점 지우기
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in sorted(contours, key=cv2.contourArea, reverse=True):
            area = cv2.contourArea(c)
            (x, y), r = cv2.minEnclosingCircle(c)
            fill = area / (np.pi * r * r) if r > 0 else 0.0
            rw, rh = cv2.minAreaRect(c)[1]                    # 덩어리를 감싸는 (기울어질 수 있는) 가장 작은 네모
            aspect = max(rw, rh) / max(min(rw, rh), 1.0)      # 길쭉한 정도 (공은 1~2, 볼펜은 5 이상)
            bx, by, bw, bh = cv2.boundingRect(c)
            fh, fw = mask.shape[:2]
            at_edge = bx <= 1 or by <= 1 or bx + bw >= fw - 1 or by + bh >= fh - 1   # 화면 끝에 닿아 잘렸는지
            min_fill = CAR_EDGE_MIN_FILL if at_edge else CAR_BALL_MIN_FILL
            max_aspect = CAR_EDGE_MAX_ASPECT if at_edge else CAR_BALL_MAX_ASPECT
            blob = np.zeros(mask.shape, np.uint8)
            cv2.drawContours(blob, [c], -1, 255, -1)
            h_med, s_med, v_med = (int(np.median(hsv[..., i][blob > 0])) for i in range(3))   # 덩어리 가운데 색
            if area < CAR_BALL_MIN_AREA_PX:
                reason = f"너무 작음 (기준 {CAR_BALL_MIN_AREA_PX} 이상)"        # 빨간 LED 등
            elif area > CAR_BALL_MAX_AREA_PX:
                reason = f"너무 큼 (기준 {CAR_BALL_MAX_AREA_PX} 이하)"          # 카메라 앞의 손 등
            elif fill < min_fill:
                reason = f"덜 동그람 (기준 {min_fill} 이상{', 가장자리' if at_edge else ''})"   # 팔·옷
            elif aspect > max_aspect:
                reason = f"너무 길쭉함 (기준 {max_aspect} 이하{', 가장자리' if at_edge else ''}, 볼펜 등)"
            elif color == RED and s_med < CAR_RED_S_MIN:
                reason = f"빨강이 옅음 (진하기 기준 {CAR_RED_S_MIN} 이상, 손·피부)"
            else:
                reason = "통과"
            if report is not None and area >= 200 and len(report) < 6:
                report.append(f"{color} 덩어리: 넓이 {int(area)}px, 동그란 정도 {fill:.2f}, 길쭉 {aspect:.1f}, "
                              f"색 H {h_med} S {s_med} V {v_med}, 위치 ({int(x)}, {int(y)}) → {reason}")
            if reason != "통과":
                continue
            if area > best_area:
                best, best_area = (color, int(x), int(y), int(r)), area   # 가장 큰 것 하나
    return best


class CarDetector:
    """빈 도로 사진과 비교해서 자동차 도착을 판단한다."""

    def __init__(self):
        self.background = None      # 빈 도로 기준 사진 (흑백, 소수점 값)
        self.streak = 0             # "자동차 같음"이 몇 장 연속인지 (화면 표시용)
        self.since = None           # "자동차 같음"이 처음 시작된 시각 (초)
        self.ball = None            # 마지막으로 찾은 반쪽 공 (색, x, y, 반지름) — 표시용
        self.arrived = False        # 도착으로 확정했는지
        self.prev_gray = None       # 바로 앞 사진 (가만히 있는지 보려고)
        self.still_since = None     # "바뀌었는데 공 없음 + 가만히"가 시작된 시각
        self.relearned = 0          # 빈 도로를 다시 기억한 횟수 (화면 표시용)
        self.camera_moving = False  # 팔(카메라)이 움직이는 중이라 판단을 멈췄는지
        self.settle_since = None    # 팔이 멈춘 뒤 가만히 있기 시작한 시각
        self.motion = 0.0           # 앞 사진과의 평균 밝기 차이 (--debug 표시용)
        self.all_ratio = 0.0        # 색 상관없이 달라진 비율 (--debug 표시용)

    def learn(self, frames):
        """빈 도로 사진 여러 장의 평균을 기준 사진으로 기억한다."""
        grays = [to_gray(f).astype(np.float32) for f in frames]
        self.background = np.mean(grays, axis=0)
        self.streak, self.since, self.arrived = 0, None, False

    def changed_ratio(self, frame):
        """감지 영역 중 기준 사진과 많이 달라진 점의 비율 (0~1)과 달라진 점 표시 그림."""
        gray = to_gray(frame).astype(np.float32)
        diff = cv2.absdiff(gray, self.background)
        mask = (diff > DIFF_THRESHOLD).astype(np.uint8) * 255
        ys, xs = roi_slice(mask.shape)
        area = mask[ys, xs]
        return cv2.countNonZero(area) / area.size, mask

    def car_mask(self, frame, mask):
        """달라진 점 중 "색 없는 넓적한 덩어리"(= 자동차 모습)만 남긴 그림."""
        sat = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)[..., 1]
        plain = cv2.bitwise_and(mask, ((sat < CAR_SAT_MAX).astype(np.uint8) * 255))
        return cv2.morphologyEx(plain, cv2.MORPH_OPEN, np.ones((CAR_SOLID_PX, CAR_SOLID_PX), np.uint8))   # 가는 띠는 지우고 넓적한 덩어리만

    def car_ratio(self, frame, mask):
        """달라진 점 중 "색 없는 점"(검정·회색·은색 = 자동차 모습)의 비율. 살색 손·빨간 물건은 빠진다."""
        ys, xs = roi_slice(mask.shape)
        area = self.car_mask(frame, mask)[ys, xs]
        return cv2.countNonZero(area) / area.size

    def car_x(self, frame):
        """자동차 모습의 가운데 가로 위치(x 픽셀). 자동차가 너무 조금 보이면 None."""
        if self.background is None:
            raise RuntimeError("먼저 learn()으로 빈 도로를 기억해야 해요")
        plain = self.car_mask(frame, self.changed_ratio(frame)[1])
        ys, xs = roi_slice(plain.shape)
        cols = np.nonzero(plain[ys, xs])[1]                 # 자동차 점들의 가로 위치 (감지 영역 기준)
        if cols.size < CAR_POS_MIN_RATIO * plain[ys, xs].size:
            return None
        return int(np.median(cols)) + xs.start              # 가운데 값 (튀는 점에 덜 흔들림), 화면 전체 기준으로

    def position(self, frames):
        """멈춘 자동차 사진 여러 장으로 (가로 위치 x, 기준에서 어긋난 cm)를 잰다.
        어긋난 cm: +면 기준보다 더 감(왼쪽에 섬), -면 덜 옴. 기준값을 아직 안 쟀으면 None.
        반드시 대기 자세에서, /car/stopped를 받은 뒤(자동차가 완전히 멈춘 뒤) 부른다."""
        xs = [x for x in (self.car_x(f) for f in frames) if x is not None]
        if not xs:
            return None, None                               # 자동차가 안 보임
        x = int(np.median(xs))                              # 여러 장의 가운데 값 → 한 장이 흔들려도 괜찮음
        if CAR_REF_X is None or CAR_CM_PER_PX is None:
            return x, None
        return x, (CAR_REF_X - x) * CAR_CM_PER_PX           # 자동차는 오른쪽→왼쪽으로 가므로 x가 작을수록 더 간 것

    def _car_like(self, frame, ratio, mask):
        """(자동차 같은지, 자동차 모습 비율, 공)"""
        car = self.car_ratio(frame, mask)
        ball = find_ball(frame, mask) if ratio >= CAR_AREA_RATIO else None
        if CHECK_BALL:
            return ratio >= CAR_AREA_RATIO and ball is not None, car, ball
        return car >= CAR_SHAPE_RATIO or (ratio >= CAR_AREA_RATIO and ball is not None), car, ball

    def held_sec(self, now=None):
        """"자동차 같음"이 지금까지 몇 초째 계속되는지."""
        if self.since is None:
            return 0.0
        return (time.time() if now is None else now) - self.since

    def update(self, frame, now=None):
        """사진 한 장을 넣고 (지금 도착 확정인지, 달라진 비율)을 돌려준다. now: 찍은 시각(초), 시험용."""
        now = time.time() if now is None else now
        if self.background is None:
            raise RuntimeError("먼저 learn()으로 빈 도로를 기억해야 해요")
        ratio, mask = self.changed_ratio(frame)
        self.all_ratio = ratio
        big_change = ratio >= CAR_AREA_RATIO
        gray = to_gray(frame).astype(np.float32)
        motion = float(np.mean(cv2.absdiff(gray, self.prev_gray))) if self.prev_gray is not None else 0.0
        self.prev_gray = gray
        self.motion = motion
        # 팔(카메라)이 움직이는 중이면 판단만 멈춘다 (화면 전체가 흔들려서 엉뚱하게 "자동차"로 볼 수 있음).
        # 멈춘 뒤 다시 기억하지는 않는다: 빨리 들어온 자동차까지 빈 도로로 기억해 버릴 수 있어서.
        # 팔 자리가 옮겨진 경우는 아래 "공도 자동차 모습도 없이 RELEARN_SEC 멈춰 있음" 규칙이 다시 기억한다.
        if not self.arrived and motion > CAMERA_MOVE_MOTION:
            self.camera_moving, self.settle_since = True, None
        if self.camera_moving and not self.arrived:
            self.streak, self.since, self.ball = 0, None, None
            if motion < STILL_MOTION:
                if self.settle_since is None:
                    self.settle_since = now
                elif now - self.settle_since >= CAMERA_SETTLE_SEC:
                    self.camera_moving, self.settle_since = False, None   # 다시 판단 시작
            else:
                self.settle_since = None
            return self.arrived, 0.0
        car_like, car, self.ball = self._car_like(frame, ratio, mask)   # 자동차 모습(색 없는 변화) 또는 공
        if car_like:
            self.streak += 1
            if self.since is None:
                self.since = now         # "자동차 같음"이 시작된 시각 기억
        else:
            self.streak, self.since = 0, None   # 한 장이라도 끊기면 처음부터 다시 셈
        if ratio < BG_UPDATE_MAX_RATIO:
            # 거의 안 바뀌었을 때만 기준 사진을 아주 조금씩 새 사진에 맞춤 (조명이 서서히 바뀌는 것 따라가기)
            cv2.accumulateWeighted(gray, self.background, BG_UPDATE_RATE)
        if big_change and not car_like and not self.arrived and motion < STILL_MOTION:
            # 바뀌었는데 공은 없고 화면이 가만히 있음 → 팔 자리가 조금 달라졌거나 밝기가 바뀐 것
            if self.still_since is None:
                self.still_since = now
            elif now - self.still_since >= RELEARN_SEC:
                self.background = gray.copy()        # 지금 화면을 빈 도로로 다시 기억
                self.still_since = None
                self.relearned += 1
        else:
            self.still_since = None
        if self.since is not None and now - self.since >= CONFIRM_SEC:
            self.arrived = True
        return self.arrived, car

    def present(self, frame):
        """지금 이 사진에 자동차가 있어 보이는지만 본다 (시간 확인 없음, 기준 사진도 안 바꿈).
        자동차가 "떠났는지" 볼 때 쓴다: update()는 한 번 도착하면 reset() 전까지 계속 True라서."""
        if self.background is None:
            raise RuntimeError("먼저 learn()으로 빈 도로를 기억해야 해요")
        ratio, mask = self.changed_ratio(frame)
        return self._car_like(frame, ratio, mask)[0]

    def reset(self):
        """자동차가 떠난 뒤 다음 자동차를 기다릴 때 쓴다 (기준 사진은 그대로)."""
        self.streak, self.since, self.arrived = 0, None, False
        self.camera_moving, self.settle_since = False, None


def draw_changes(frame, mask, ball=None):
    """달라진 곳을 빨갛게 덮고, 감지 영역을 노란 네모로, 찾은 반쪽 공을 초록 동그라미로 그린 복사본."""
    out = frame.copy()
    out[mask > 0] = (0.5 * out[mask > 0] + 0.5 * np.array([0, 0, 255])).astype(np.uint8)
    ys, xs = roi_slice(out.shape)
    cv2.rectangle(out, (xs.start, ys.start), (xs.stop - 1, ys.stop - 1), (0, 255, 255), 2)
    if ball is not None:
        _, x, y, r = ball
        cv2.circle(out, (x, y), r, (0, 255, 0), 3)           # 반쪽 공 = 초록 동그라미
    return out


def draw_status(frame, det, ratio, arrived, now):
    """--view 화면: 바뀐 곳(빨강)·공(초록 동그라미) 위에 상태 글자를 얹은 그림.
    (OpenCV 글자는 한글이 안 나와서 영어로 쓴다)"""
    out = draw_changes(frame, det.changed_ratio(frame)[1], det.ball)
    ball = det.ball[0] if det.ball is not None else "none"
    if arrived:
        line, color = "CAR ARRIVED", (0, 255, 0)
    elif det.since is not None:
        line, color = f"car? {det.held_sec(now):.1f}/{CONFIRM_SEC}s", (0, 255, 255)
    else:
        line, color = "waiting for car", (255, 255, 255)
    h = out.shape[0]
    if CAR_REF_X is not None:                                              # 기준 위치 = 하늘색 세로선
        cv2.line(out, (CAR_REF_X, 0), (CAR_REF_X, h), (255, 255, 0), 2)
    x, off = det.position([frame]) if (arrived or det.since is not None) else (None, None)
    if x is not None:                                                      # 자동차 가운데 = 보라색 세로선
        cv2.line(out, (x, 0), (x, h), (255, 0, 255), 2)
    cv2.rectangle(out, (0, 0), (out.shape[1], 86), (0, 0, 0), -1)          # 글자 뒤 검은 띠
    cv2.putText(out, line, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
    cv2.putText(out, f"car-like {ratio:.0%} (need {CAR_SHAPE_RATIO:.0%})  all {det.all_ratio:.0%}  ball: {ball}"
                + ("  ARM MOVING" if det.camera_moving else ""), (10, 52),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    pos = "car x: -" if x is None else f"car x: {x}px" + ("" if off is None else f"  offset {off:+.1f}cm")
    cv2.putText(out, pos + ("" if CAR_REF_X is not None else "  (ref not set)"), (10, 78),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 1)
    return out


def run_on_camera(save=False, send_stop=False, debug=False, view=None):
    """빈 도로를 기억한 뒤 자동차를 기다린다. Ctrl+C로 안전하게 끝난다.
    view(camera_stream.LiveView)를 주면 내 컴퓨터로 화면을 보내고, 도착해도 끝내지 않고
    자동차가 떠나면 다시 기다린다 (여러 번 시험하기 좋게)."""
    comm = None
    if send_stop:                                   # --stop: 실제로 정지 요청을 보낼 때만 ROS 2를 켬
        import rclpy
        from arm_comm import ArmComm
        rclpy.init()
        comm = ArmComm()
    cap = open_camera()
    if not cap.isOpened():
        print("카메라를 열 수 없음")
        return
    try:
        skip_warmup(cap)
        print(f"빈 도로 기억 중... 카메라 아래에 자동차·손이 없게 해 주세요 ({LEARN_FRAMES}장)")
        frames = []
        while len(frames) < LEARN_FRAMES:
            ok, f = cap.read()
            if ok:
                frames.append(f)
                if view is not None:
                    view.update(f)
        det = CarDetector()
        det.learn(frames)
        print("기억 완료. 자동차를 기다립니다 (Ctrl+C로 종료)")
        next_print = 0.0
        last_debug = -99.0   # --debug: 마지막으로 판정 이유를 출력한 시각
        change_start = None   # --debug: 화면이 크게 바뀌기 시작한 시각
        next_view = 0.0
        announced = False   # "자동차 도착!"을 이미 알렸는지 (--view에서 계속 돌 때)
        relearn_seen = 0    # 다시 기억한 횟수 (바뀌면 알림)
        gone = 0            # --view: 자동차가 안 보인 장 수 (떠났는지 판단)
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            arrived, ratio = det.update(frame)
            if det.relearned != relearn_seen:
                relearn_seen = det.relearned
                print(f"공 없이 화면이 {RELEARN_SEC}초 동안 바뀐 채 멈춰 있어서 빈 도로를 다시 기억했어요 ({relearn_seen}번째)")
            now = time.time()
            if now >= next_print:
                moving = ", 팔 움직이는 중(판단 멈춤)" if det.camera_moving else ""
                print(f"자동차 모습 {ratio:.1%} (기준 {CAR_SHAPE_RATIO:.0%}, 전체 변화 {det.all_ratio:.0%}, "
                      f"{det.held_sec(now):.1f}초째 / {CONFIRM_SEC}초 필요, 반쪽 공 {det.ball[0] if det.ball is not None else '안 보임'}, "
                      f"움직임 {det.motion:.1f}{moving})")
                if arrived:                             # 도착한 뒤에는 자동차가 멈춘 가로 위치도 보여 줌 (기준값 실측용)
                    x, off = det.position([frame])
                    if x is None:
                        print("  가로 위치: 자동차 모습이 너무 조금 보여서 못 잼")
                    elif off is None:
                        print(f"  가로 위치 x = {x}px (기준값 CAR_REF_X·CAR_CM_PER_PX를 아직 안 넣음)")
                    else:
                        print(f"  가로 위치 x = {x}px (기준 {CAR_REF_X}px) → 기준보다 {abs(off):.1f}cm "
                              + ("더 감" if off > 0 else "덜 옴"))
                next_print = now + PRINT_INTERVAL_SEC
            entering = det.all_ratio >= CAR_AREA_RATIO and det.since is None and not arrived   # 바뀌었는데 공은 아직 인정 안 함
            if entering and change_start is None:
                change_start = now                      # 화면이 크게 바뀌기 시작한 시각 (느린 원인 찾기용)
            if det.all_ratio < CAR_AREA_RATIO:
                change_start = None
            if debug and now - last_debug >= (0.3 if entering else 3.0):
                # --debug: 들어오는 중(바뀌었는데 공 미인정)에는 0.3초마다, 그 밖에는 3초마다 판정 이유
                report = []
                mask = det.changed_ratio(frame)[1]
                ball = find_ball(frame, mask, report)
                since_change = f" (변화 시작 {now - change_start:.1f}초 뒤)" if change_start is not None else ""
                print(f"  [debug]{since_change} " + ("\n  [debug] ".join(report) if report else
                      "빨강/파랑 덩어리 없음 → 색 기준(color_config의 RED/BLUE_RANGES) 밖일 수 있음"))
                if not entering:                        # 사진은 3초마다만 (너무 많이 쌓이지 않게)
                    save_snapshot(draw_changes(frame, mask, ball), "car_debug")
                last_debug = now
            if view is not None and now >= next_view:   # 1초에 15장까지만 그려서 보냄
                view.update(draw_status(frame, det, ratio, arrived, now))
                next_view = now + 1 / 15
            if arrived and not announced:
                waited = f" (화면 변화 시작부터 {now - change_start:.1f}초)" if change_start is not None else ""
                print(f"자동차 도착!{waited}")
                announced = True
                if save:
                    save_snapshot(draw_changes(frame, det.changed_ratio(frame)[1], det.ball), "car_arrived")
                if comm is not None:
                    comm.request_stop()             # 1.8 통신: 정지 요청
                if view is None:
                    break                           # 화면 보기가 아니면 여기서 끝
            if arrived and view is not None:        # --view: 자동차가 떠나면 다시 기다림
                gone = 0 if det.present(frame) else gone + 1
                if gone >= 15:
                    print("자동차가 떠났어요. 다시 기다립니다")
                    det.reset()
                    announced, gone = False, 0
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        cap.release()                               # 어떤 경우에도 카메라를 놓아준다
        if view is not None:
            view.stop()
        if comm is not None:
            import rclpy
            comm.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    args = sys.argv[1:]
    if args and args[0] == "--camera":
        live = None
        if "--no-view" not in args:                 # 기본으로 내 컴퓨터에 카메라 화면 (--no-view면 안 띄움)
            from camera_stream import LiveView
            live = LiveView(lan="--lan" in args)
        run_on_camera(save="--save" in args, send_stop="--stop" in args, debug="--debug" in args, view=live)
    else:
        print("사용법: python3 car_detect.py --camera [--save] [--stop] [--debug] [--no-view] [--lan]")
