# arm/arm_vision/car_detect.py  ← B 담당
# [작업 1.6] 상차 구역에 도착한 자동차를 로봇팔 카메라로 "스스로" 감지한다 (로봇 규정 3: 사람이 시작 신호를 주지 않음).
#
# 방법: "빈 도로 사진과 비교하기"
#   1) 프로그램을 켜면 처음 LEARN_FRAMES장(자동차가 없는 빈 도로)을 모아 기준 사진으로 기억한다.
#   2) 그다음 사진마다 기준 사진과 비교해서, 감지 영역(CAR_ROI) 중 많이 달라진 부분의 비율을 잰다.
#   3) 그 비율이 CAR_AREA_RATIO 이상인 상태가 CONFIRM_SEC초 동안 계속되면 "자동차 도착"으로 판단한다.
#      (장 수가 아니라 시간으로 센다: 카메라는 1초에 30장쯤 찍어서, 5장이면 0.17초라 손만 넣어도 넘어감)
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

import sys
import time

import cv2
import numpy as np

from color_detect import open_camera, save_snapshot, skip_warmup  # 카메라 열기·사진 저장은 색 인식과 같이 쓴다

# ===== 자동차 감지 설정 (실측해서 바꿀 값) =====
LEARN_FRAMES = 20          # 빈 도로 기준 사진을 만들 때 모을 장수
DIFF_THRESHOLD = 35        # 기준 사진과 밝기 차이가 이보다 크면 "달라진 점"  # TODO: 실기 확인 필요
CAR_AREA_RATIO = 0.15      # 감지 영역의 이 비율(15%) 이상이 달라지면 "자동차 같음"  # TODO: 실기 확인 필요
CONFIRM_SEC = 1.5          # "자동차 같음"이 이 시간(초) 동안 계속돼야 도착으로 확정 (잠깐 지나가는 손·그림자 무시)
                           # 너무 길면 자동차가 그만큼 더 지나가서 멈춤 → C의 APPROACH 속도와 맞춰 조정  # TODO: 실기 확인 필요
BG_UPDATE_RATE = 0.02      # 자동차가 없을 때 기준 사진을 새 사진 쪽으로 얼마나 섞을지 (조명 변화 따라가기)
CAR_ROI = (0.0, 0.0, 1.0, 1.0)  # 감지 영역 (왼쪽, 위, 오른쪽, 아래 비율). 자동차가 들어오는 도로 부분  # TODO: 실기 확인 필요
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


class CarDetector:
    """빈 도로 사진과 비교해서 자동차 도착을 판단한다."""

    def __init__(self):
        self.background = None      # 빈 도로 기준 사진 (흑백, 소수점 값)
        self.streak = 0             # "자동차 같음"이 몇 장 연속인지 (화면 표시용)
        self.since = None           # "자동차 같음"이 처음 시작된 시각 (초)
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
        ratio, _ = self.changed_ratio(frame)
        if ratio >= CAR_AREA_RATIO:
            self.streak += 1
            if self.since is None:
                self.since = now         # "자동차 같음"이 시작된 시각 기억
        else:
            self.streak, self.since = 0, None   # 한 장이라도 끊기면 처음부터 다시 셈
            # 자동차가 없을 때만 기준 사진을 아주 조금씩 새 사진에 맞춤 (조명이 서서히 바뀌는 것 따라가기)
            cv2.accumulateWeighted(to_gray(frame).astype(np.float32), self.background, BG_UPDATE_RATE)
        if self.since is not None and now - self.since >= CONFIRM_SEC:
            self.arrived = True
        return self.arrived, ratio

    def reset(self):
        """자동차가 떠난 뒤 다음 자동차를 기다릴 때 쓴다 (기준 사진은 그대로)."""
        self.streak, self.since, self.arrived = 0, None, False


def draw_changes(frame, mask):
    """달라진 곳을 빨갛게 덮고, 감지 영역을 노란 네모로 그린 복사본."""
    out = frame.copy()
    out[mask > 0] = (0.5 * out[mask > 0] + 0.5 * np.array([0, 0, 255])).astype(np.uint8)
    ys, xs = roi_slice(out.shape)
    cv2.rectangle(out, (xs.start, ys.start), (xs.stop - 1, ys.stop - 1), (0, 255, 255), 2)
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
                print(f"달라진 비율 {ratio:.1%} (기준 {CAR_AREA_RATIO:.0%}, {det.held_sec(now):.1f}초째 / {CONFIRM_SEC}초 필요)")
                next_print = now + PRINT_INTERVAL_SEC
            if arrived:
                print("자동차 도착!")
                if save:
                    save_snapshot(draw_changes(frame, det.changed_ratio(frame)[1]), "car_arrived")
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
