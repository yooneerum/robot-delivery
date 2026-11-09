# arm/arm_vision/car_detect.py  ← B 담당
# [작업 1.6] 상차 구역에 도착한 자동차를 로봇팔 카메라로 "스스로" 감지한다 (로봇 규정 3: 사람이 시작 신호를 주지 않음).
#
# 방법: "빈 도로 사진과 비교하기"
#   1) 프로그램을 켜면 처음 LEARN_FRAMES장(자동차가 없는 빈 도로)을 모아 기준 사진으로 기억한다.
#   2) 그다음 사진마다 기준 사진과 비교해서, 감지 영역(CAR_ROI) 중 많이 달라진 부분의 비율을 잰다.
#   3) 그 비율이 CAR_AREA_RATIO 이상인 상태가 CONFIRM_SEC초 동안 계속되면 "자동차 도착"으로 판단한다.
#      (장 수가 아니라 시간으로 센다: 카메라는 1초에 30장쯤 찍어서, 5장이면 0.17초라 손만 넣어도 넘어감)
#   4) 추가 확인: 달라진 곳 안에 "회색 네모(자동차 위 바구니)"가 보여야 자동차로 인정한다 (CHECK_BASKET).
#      손·팔·검은 옷·그림자는 반듯한 회색 네모가 아니라서 걸러진다.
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
# 끝낼 때는 Ctrl+C
#
# A(연주)의 run_mission.py에서 쓰는 법 (카메라는 A의 BallEye가 이미 열어 둔 것을 같이 쓴다):
#   detector = CarDetector()
#   detector.learn(eye.frames(LEARN_FRAMES))     ← 대기 자세 + 자동차 없을 때 빈 도로 기억
#   detector.update(eye.frame())[0]              ← 도착했는지 (1.5초 확인 포함, 한 번 True면 reset() 전까지 True)
#   detector.present(eye.frame())                ← 지금 자동차가 있는지 (떠났는지 볼 때)
#   detector.reset()                             ← 자동차가 떠난 뒤 다음 자동차를 기다리기 전에

import sys
import time

import cv2
import numpy as np

from color_detect import open_camera, save_snapshot, skip_warmup  # 카메라 열기·사진 저장은 색 인식과 같이 쓴다

# ===== 자동차 감지 설정 (실측해서 바꿀 값) =====
LEARN_FRAMES = 20          # 빈 도로 기준 사진을 만들 때 모을 장수
DIFF_THRESHOLD = 35        # 기준 사진과 밝기 차이가 이보다 크면 "달라진 점"  # TODO: 실기 확인 필요
CAR_AREA_RATIO = 0.05      # 감지 영역의 이 비율(5%) 이상이 달라지면 "자동차 같음"  # TODO: 실기 확인 필요
                           # 트랙 바닥이 검정이라 검은 차체는 거의 안 바뀌고 바구니·은색 부분만 바뀜 → 낮게 둠 (손 등은 바구니 확인이 거름)
CONFIRM_SEC = 1.5          # "자동차 같음"이 이 시간(초) 동안 계속돼야 도착으로 확정 (잠깐 지나가는 손·그림자 무시)
                           # 너무 길면 자동차가 그만큼 더 지나가서 멈춤 → C의 APPROACH 속도와 맞춰 조정  # TODO: 실기 확인 필요
BG_UPDATE_RATE = 0.02      # 자동차가 없을 때 기준 사진을 새 사진 쪽으로 얼마나 섞을지 (조명 변화 따라가기)
CAR_ROI = (0.0, 0.0, 1.0, 1.0)  # 감지 영역 (왼쪽, 위, 오른쪽, 아래 비율). 자동차가 들어오는 도로 부분  # TODO: 실기 확인 필요

# ===== 바구니(회색 네모) 확인 설정 (자동차 사진 기준: 검은 차체 위 회색 직사각형 바구니) =====
CHECK_BASKET = True        # True면 회색 네모가 보여야 도착. 문제 생기면 False로 끄면 예전처럼 동작
GRAY_S_MAX = 60           # 이 진하기(S) 이하면 "회색 계열" (색이 거의 없음)  # TODO: 실기 확인 필요
GRAY_V_MIN = 90           # 이 밝기(V) 이상이어야 회색 (더 어두우면 검은 차체·그림자)  # TODO: 실기 확인 필요
GRAY_V_MAX = 235          # 이 밝기 이하 (더 밝으면 흰 종이·빛 반사)  # TODO: 실기 확인 필요
BASKET_MIN_AREA = 0.03    # 바구니가 화면의 이 비율(3%) 이상 크기여야 함  # TODO: 실기 확인 필요
BASKET_MAX_AREA = 0.60    # 화면의 60%보다 크면 바구니가 아님 (화면 전체가 바뀐 경우 등)
BASKET_RECT_FILL = 0.80   # 덩어리가 자기 둘레 네모를 이만큼 채워야 "반듯한 네모" (손은 낮음)
BASKET_MAX_ASPECT = 2.5   # 긴 변 / 짧은 변이 이보다 크면 바구니가 아님 (가늘고 긴 막대 등)
BASKET_MAX_CORNERS = 6    # 테두리를 단순하게 줄였을 때 꼭짓점이 이보다 많으면 둥근 모양 → 바구니 아님
PRINT_INTERVAL_SEC = 0.5   # 카메라 시험 때 상태를 몇 초마다 보여 줄지


def to_gray(frame):
    """비교하기 쉽게 흑백 + 살짝 흐리게 (자잘한 잡티·카메라 떨림 줄이기)."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(gray, (21, 21), 0)


def roi_slice(shape):
    """CAR_ROI 비율을 실제 픽셀 범위로 바꾼다."""
    h, w = shape[:2]
    left, top, right, bottom = CAR_ROI
    return slice(int(top * h), int(bottom * h)), slice(int(left * w), int(right * w))


def find_gray_box(frame, changed_mask=None):
    """사진에서 바구니 같은 회색 네모를 찾는다. 찾으면 네 꼭짓점(점 4개), 못 찾으면 None.
    changed_mask를 주면 "달라진 곳" 안에서만 찾는다 (늘 있는 회색 바닥·테이블은 제외)."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    gray = cv2.inRange(hsv, (0, 0, GRAY_V_MIN), (179, GRAY_S_MAX, GRAY_V_MAX))   # 회색 계열인 점
    if changed_mask is not None:
        near = cv2.dilate(changed_mask, np.ones((15, 15), np.uint8))   # 달라진 곳을 조금 넓혀서 테두리까지 포함
        outer, _ = cv2.findContours(near, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(near, outer, -1, 255, -1)   # 둘러싸인 안쪽도 채움: 바닥과 비슷한 회색 바구니도 검은 차체 안이면 포함
        gray = cv2.bitwise_and(gray, near)
    kernel = np.ones((7, 7), np.uint8)
    gray = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, kernel)   # 바구니 안 나사·줄무늬 같은 작은 구멍 메우기
    gray = cv2.morphologyEx(gray, cv2.MORPH_OPEN, kernel)    # 자잘한 점 지우기
    contours, _ = cv2.findContours(gray, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    total = frame.shape[0] * frame.shape[1]
    best, best_area = None, 0.0
    for c in contours:
        area = cv2.contourArea(c)
        if not (BASKET_MIN_AREA * total <= area <= BASKET_MAX_AREA * total):
            continue                                         # 너무 작거나 너무 큼
        rect = cv2.minAreaRect(c)                            # 덩어리를 감싸는 가장 작은 (기울어질 수 있는) 네모
        w, h = rect[1]
        if min(w, h) < 1:
            continue
        if area / (w * h) < BASKET_RECT_FILL:
            continue                                         # 네모를 꽉 채우지 못함 → 손처럼 울퉁불퉁한 모양
        if max(w, h) / min(w, h) > BASKET_MAX_ASPECT:
            continue                                         # 너무 길쭉함
        corners = cv2.approxPolyDP(c, 0.02 * cv2.arcLength(c, True), True)   # 테두리를 꼭짓점 몇 개로 단순화
        if not (4 <= len(corners) <= BASKET_MAX_CORNERS):
            continue                                         # 네모가 아님 (동그라미·타원은 꼭짓점이 많음)
        if area > best_area:
            best, best_area = cv2.boxPoints(rect).astype(int), area   # 가장 큰 네모 하나만 고름
    return best


class CarDetector:
    """빈 도로 사진과 비교해서 자동차 도착을 판단한다."""

    def __init__(self):
        self.background = None      # 빈 도로 기준 사진 (흑백, 소수점 값)
        self.streak = 0             # "자동차 같음"이 몇 장 연속인지 (화면 표시용)
        self.since = None           # "자동차 같음"이 처음 시작된 시각 (초)
        self.basket = None          # 마지막으로 찾은 바구니 네모 (꼭짓점 4개, 표시용)
        self.arrived = False        # 도착으로 확정했는지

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
        big_change = ratio >= CAR_AREA_RATIO
        self.basket = find_gray_box(frame, mask) if (big_change and CHECK_BASKET) else None
        car_like = big_change and (self.basket is not None or not CHECK_BASKET)   # 크게 바뀜 + 회색 네모
        if car_like:
            self.streak += 1
            if self.since is None:
                self.since = now         # "자동차 같음"이 시작된 시각 기억
        else:
            self.streak, self.since = 0, None   # 한 장이라도 끊기면 처음부터 다시 셈
        if not big_change:
            # 자동차가 없을 때만 기준 사진을 아주 조금씩 새 사진에 맞춤 (조명이 서서히 바뀌는 것 따라가기)
            cv2.accumulateWeighted(to_gray(frame).astype(np.float32), self.background, BG_UPDATE_RATE)
        if self.since is not None and now - self.since >= CONFIRM_SEC:
            self.arrived = True
        return self.arrived, ratio

    def present(self, frame):
        """지금 이 사진에 자동차가 있어 보이는지만 본다 (시간 확인 없음, 기준 사진도 안 바꿈).
        자동차가 "떠났는지" 볼 때 쓴다: update()는 한 번 도착하면 reset() 전까지 계속 True라서."""
        if self.background is None:
            raise RuntimeError("먼저 learn()으로 빈 도로를 기억해야 해요")
        ratio, mask = self.changed_ratio(frame)
        if ratio < CAR_AREA_RATIO:
            return False                                   # 거의 안 바뀜 → 자동차 없음
        return (not CHECK_BASKET) or find_gray_box(frame, mask) is not None

    def reset(self):
        """자동차가 떠난 뒤 다음 자동차를 기다릴 때 쓴다 (기준 사진은 그대로)."""
        self.streak, self.since, self.arrived = 0, None, False


def draw_changes(frame, mask, basket=None):
    """달라진 곳을 빨갛게 덮고, 감지 영역을 노란 네모로, 찾은 바구니를 초록 네모로 그린 복사본."""
    out = frame.copy()
    out[mask > 0] = (0.5 * out[mask > 0] + 0.5 * np.array([0, 0, 255])).astype(np.uint8)
    ys, xs = roi_slice(out.shape)
    cv2.rectangle(out, (xs.start, ys.start), (xs.stop - 1, ys.stop - 1), (0, 255, 255), 2)
    if basket is not None:
        cv2.drawContours(out, [basket], 0, (0, 255, 0), 3)   # 바구니 = 초록 네모
    return out


def run_on_camera(save=False, send_stop=False):
    """빈 도로를 기억한 뒤 자동차를 기다린다. Ctrl+C로 안전하게 끝난다."""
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
        det = CarDetector()
        det.learn(frames)
        print("기억 완료. 자동차를 기다립니다 (Ctrl+C로 종료)")
        next_print = 0.0
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            arrived, ratio = det.update(frame)
            now = time.time()
            if now >= next_print:
                print(f"달라진 비율 {ratio:.1%} (기준 {CAR_AREA_RATIO:.0%}, {det.held_sec(now):.1f}초째 / {CONFIRM_SEC}초 필요, "
                      f"바구니 {'보임' if det.basket is not None else '안 보임'})")
                next_print = now + PRINT_INTERVAL_SEC
            if arrived:
                print("자동차 도착!")
                if save:
                    save_snapshot(draw_changes(frame, det.changed_ratio(frame)[1], det.basket), "car_arrived")
                if comm is not None:
                    comm.request_stop()             # 1.8 통신: 정지 요청
                break
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        cap.release()                               # 어떤 경우에도 카메라를 놓아준다
        if comm is not None:
            import rclpy
            comm.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    args = sys.argv[1:]
    if args and args[0] == "--camera":
        run_on_camera(save="--save" in args, send_stop="--stop" in args)
    else:
        print("사용법: python3 car_detect.py --camera [--save] [--stop]")
