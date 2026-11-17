"""1.9 로봇팔 전체 순서 (대회용, 완전 자동): 자동차 감지 → 정지 요청 → 상차 → 결과 전송 → 다음 자동차 기다리기.

    python3 arm/arm_control/scripts/run_mission.py                 대회처럼 계속 (Ctrl+C 로 끝)
    python3 arm/arm_control/scripts/run_mission.py --once          자동차 한 대만 하고 끝
    python3 arm/arm_control/scripts/run_mission.py --no-detect     자동차 감지를 건너뛰고 바로 정지 요청 (가짜 자동차 시험용)
    python3 arm/arm_control/scripts/run_mission.py --view          카메라 화면을 브라우저로 (http://192.168.0.114:8080, 시험용)

가짜 자동차로 시험 (컨테이너 터미널 2개):
    터미널 1: python3 arm/arm_vision/fake_car.py
    터미널 2: python3 arm/arm_control/scripts/run_mission.py --once --no-detect

순서 (CLAUDE.md 4절 통신 약속)
  ① 대기 자세에서 '빈 도로' 를 기억하고 카메라로 도로를 지켜본다
  ② 자동차가 오면 → /arm/stop_request
     감지는 B(태연)의 arm/arm_vision/car_detect.py (CarDetector) 를 그대로 쓴다:
     빈 도로와 비교해 '자동차 모습'(검은 차체·회색 바구니처럼 색 없는 넓적한 변화)이 커지거나,
     크게 바뀌고 + 반쪽 공이 보이는 상태가 잠깐 계속되면 도착. 팔이 움직이는 동안은 판단을 멈춘다
     → 켤 때 카메라 아래에 자동차·사람 손이 없어야 한다 (그 화면을 빈 도로로 기억함)
  ③ /car/stopped (True) 가 올 때까지 기다린다 → 받기 전에는 팔을 자동차 쪽으로 움직이지 않는다 (팀 약속)
  ④ 자동차 쪽(바구니 찾기 자세)으로 가서 바구니 안 공을 찾아 맞추기 → 바구니 안 공 색
     → 같은 색 공 집어 넣기 → 들어갔는지 확인 (최대 3번)
     색을 확신하지 못하면 공을 집지 않는다 (틀린 공이면 -20)
  ⑤ /arm/load_result ("success" / "fail") → /car/load_ack 가 올 때까지 1초마다 다시 보냄 → 자동차 출발
  ⑥ 대기 자세로 돌아가 자동차가 떠날 때까지 기다린 뒤 ①로

통신은 B(태연)의 arm/arm_vision/arm_comm.py 를 그대로 가져다 쓴다 (고치지 않음).
--view 실시간 화면: 하늘색 동그라미 CAR = 자동차 감지로 찾은 반쪽 공, 아래 글자 = 지금 단계 (WAIT CAR 등).
"""
import os
import signal
import statistics
import sys
import time
from pathlib import Path

ARM_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ARM_DIR))
sys.path.insert(0, str(ARM_DIR.parent / "arm_vision"))     # B 코드 (arm_comm)

import rclpy  # noqa: E402

import arm_config as cfg  # noqa: E402
from arm_comm import ArmComm  # noqa: E402  (B 코드)
from arm_eye import BallEye  # noqa: E402
from arm_motion import Arm  # noqa: E402
from car_detect import CAR_ROI, LEARN_FRAMES, CarDetector  # noqa: E402  (B 코드: 자동차 감지)

ONCE = "--once" in sys.argv
NO_DETECT = "--no-detect" in sys.argv
START = time.time()


def say(msg):
    """시작부터 몇 초 지났는지 붙여서 출력 (시간 재기용)"""
    print(f"[{time.time() - START:6.1f}s] {msg}", flush=True)


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def learn_empty_road(eye, detector):
    """대기 자세에서 '빈 도로' 를 기억한다 (B 의 자동차 감지 기준 사진).
    자동차·사람 손이 카메라 아래에 없을 때 부른다: 시작할 때, 자동차가 떠난 뒤."""
    eye.status, eye.car_ball = "LEARNING EMPTY ROAD", None
    time.sleep(cfg.CAMERA_SETTLE_SEC)                # 팔이 멈춘 뒤 흔들림이 가라앉을 때까지
    detector.learn(eye.frames(LEARN_FRAMES))
    say("빈 도로를 기억했습니다")


def wait_for_car(eye, comm, detector):
    """자동차가 올 때까지 기다린다 (B 의 CarDetector: 화면이 크게 바뀌고 + 반쪽 공이 잠깐 계속 보이면 도착)"""
    detector.reset()
    while True:
        frame = eye.frame()
        if frame is None:
            continue
        # ratio = '자동차 모습'(색 없는 넓적한 변화) 비율. 반쪽 공이 안 보여도 이것만으로 도착할 수 있다 (B 2026-11-10)
        arrived, ratio = detector.update(frame)
        eye.car_ball = detector.ball                 # 실시간 화면에 찾은 반쪽 공 표시 (안 보이면 None)
        eye.status = (f"WAIT CAR  car-like {ratio:.0%}  all {detector.all_ratio:.0%}"
                      + ("  ARM MOVING" if detector.camera_moving else "")
                      + ("  car?" if detector.since is not None else ""))
        rclpy.spin_once(comm, timeout_sec=0.0)       # 그동안 들어온 통신 메시지 처리
        if arrived:
            break
    ball = detector.ball[0] if detector.ball is not None else "안 보임"
    say(f"자동차 도착 (자동차 모습 {ratio:.0%}, 전체 변화 {detector.all_ratio:.0%}, 반쪽 공 {ball})")
    eye.status = "CAR ARRIVED -> STOP REQUEST"


def wait_car_leave(eye, comm, detector):
    """자동차가 떠날 때까지 기다린다 (CAR_LEAVE_FRAMES 장 연속 안 보이면 떠남).
    시간이 지나도 다음으로 넘어가지 않는다: 예전에는 30초 뒤 넘어가서, 서 있던 '같은 자동차'를
    새 자동차로 보고 이미 실은 바구니에 또 실으려 했다 (2026-11-10 가짜 자동차 시험).
    자동차는 한 대뿐이라, 떠나지 않으면 계속 기다리는 쪽이 안전하다."""
    gone = 0
    start = time.time()
    next_notice = start + cfg.CAR_LEAVE_NOTICE_SEC
    while gone < cfg.CAR_LEAVE_FRAMES:
        frame = eye.frame()
        if frame is None:
            continue
        gone = 0 if detector.present(frame) else gone + 1
        eye.status = f"WAIT CAR LEAVE {gone}/{cfg.CAR_LEAVE_FRAMES}"
        rclpy.spin_once(comm, timeout_sec=0.0)
        if time.time() >= next_notice:          # 오래 서 있으면 기록에 알려만 준다
            say(f"자동차가 아직 보입니다 ({time.time() - start:.0f}초째). 떠날 때까지 기다립니다")
            next_notice += cfg.CAR_LEAVE_NOTICE_SEC
    say("자동차가 떠났습니다")
    return True


def measure_car_front(eye, detector):
    """자동차가 멈춘 뒤, 팔이 움직이기 전 대기 자세 사진으로 자동차 앞쪽 끝 x 를 잰다 (바구니 자리 가늠용).
    정지 요청 뒤에도 자동차가 조금 밀려서 서므로, 도착 순간 값이 아니라 멈춘 뒤 값을 쓴다.
    B 의 CarDetector.present() 를 부르기만 한다 (기준 사진·도착 판단은 바꾸지 않음).
    여러 장의 가운데값. 절반 넘게 못 재면 None → 예전처럼 '지난번 자리'부터 본다."""
    if NO_DETECT or not cfg.BASKET_HINT_FROM_CAR:
        return None
    xs = []
    for frame in eye.frames(cfg.BASKET_HINT_FRAMES):
        if not (detector.present(frame) and detector.front_x is not None):
            continue
        # 자동차 덩어리가 감지 영역 왼쪽 끝에 닿아 있으면 진짜 앞쪽 끝이 아니다 (화면 밖으로 나갔거나 크게 잡힘).
        # 2026-11-16 실기: 0px 로 재서 엉뚱한 기록이 쌓였다 → 버린다
        roi_left = int(CAR_ROI[0] * frame.shape[1])
        if detector.front_x <= roi_left + cfg.BASKET_HINT_EDGE_PX:
            continue
        xs.append(detector.front_x)
    if len(xs) <= cfg.BASKET_HINT_FRAMES // 2:
        say("자동차 앞쪽 끝을 재지 못했습니다 (화면 끝에 닿았거나 안 보임 → 지난번 자리부터 봅니다)")
        return None
    car_x = statistics.median(xs)
    say(f"자동차 앞쪽 끝 x = {car_x:.0f}px")
    return car_x


def measure_basket_at_ready(eye):
    """자동차가 멈춘 뒤, 팔이 움직이기 전 대기 자세 화면에서 바구니 상자 가운데 (x, y) 를 잰다 (2026-11-17 실험).
    기록이 쌓이면 이 값으로 바구니 첫 자리를 계산한다 (arm.locate_basket 의 ready_xy). 못 재면 None."""
    if not cfg.READY_BASKET_START:
        return None
    t0 = time.time()
    xy = eye.basket_at_ready()
    if xy is None:
        say(f"대기 자세 화면에서 바구니를 못 찾았습니다 ({time.time() - t0:.1f}초)")
    else:
        say(f"대기 자세 화면의 바구니 자리 ({xy[0]:.0f}, {xy[1]:.0f})px ({time.time() - t0:.1f}초)")
    return xy


def load_once(arm, eye, car_x=None, ready_xy=None):
    """④ 상차 한 번: 바구니 찾기 → 색 → 같은 색 공 싣기 (최대 3번). 돌려주는 값: "success" / "fail"
    car_x: 자동차 앞쪽 끝 x (measure_car_front). ready_xy: 대기 자세 화면의 바구니 자리 (measure_basket_at_ready).
    둘 다 바구니 첫 자리를 가늠하는 데 쓴다."""
    basket_shift = arm.locate_basket(car_x=car_x, ready_xy=ready_xy)
    if basket_shift is None:
        say("바구니를 찾지 못해 공을 싣지 않습니다")
        return "fail"
    say(f"바구니 맞춤 (몸통 {basket_shift[0]:+.0f}, 뻗기 {basket_shift[1] * 100:+.1f}cm)")

    color = eye.read_basket_color(reuse=True)   # 맞추며 찍은 사진부터 본다 (모두 같은 색일 때만, 2026-11-17 실험)
    if color is None:
        say("바구니 공 색을 확신하지 못해 공을 싣지 않습니다 (틀린 색 -20 방지)")
        return "fail"
    # 넣기 전 넓이 + 그 자리 (넣은 뒤 같은 자리를 잰다).
    # 팔은 색 투표 때와 같은 자리에 그대로 있으므로, 투표 사진을 다시 써서 새로 찍는 시간(약 0.4초)을 아낀다
    before, spot = eye.basket_area(color, frames=eye.last_vote_frames)
    say(f"바구니 공 색: {color} → {color} 공을 싣습니다")

    def is_loaded():
        if cfg.SKIP_LOADED_CHECK:
            # 확인 없이 바로 출발 실험: 놓고 8cm 올라왔으면 들어간 것으로 본다 (대기 자세는 결과를 보낸 뒤 간다)
            print("[arm] 들어갔는지 확인 건너뜀 (SKIP_LOADED_CHECK) → 넣은 것으로 봅니다", flush=True)
            if not cfg.SEND_RESULT_BEFORE_READY:
                arm.go_ready(precise=False)
            return True
        # SEND_RESULT_BEFORE_READY 이면 '들어감'일 때 바구니 위에 머문다 → 결과를 먼저 보내고 대기 자세로 간다
        return arm.check_loaded(color, before, spot, ready_if_loaded=not cfg.SEND_RESULT_BEFORE_READY)

    ok, tries = arm.load_with_retry(color, is_loaded, basket_shift)
    say(f"상차 {'성공' if ok else '실패'} ({tries}번 시도)")
    return "success" if ok else "fail"


signal.signal(signal.SIGTERM, stop_signal)

view = None
if "--view" in sys.argv:
    from live_view import LiveView
    view = LiveView()
else:
    # 경기용 (--view 없이 켤 때, 2026-11-16): 자동차 감지 화면(8081)도 끈다.
    #   아무도 안 봐도 0.2초마다 그림을 그려 압축하느라 Pi 가 바빠지므로.
    #   B 의 car_detect.py 파일은 고치지 않고, 이 프로그램 안에서만 설정값을 바꾼다 (감지 판단에는 영향 없음)
    import car_detect  # noqa: E402
    car_detect.DETECT_VIEW_PORT = None
    print("[view] 화면 끔 (경기용): 팔 카메라 8080·자동차 감지 8081 둘 다 안 띄웁니다", flush=True)

rclpy.init()
comm = ArmComm()
eye = BallEye(view=view)
arm = Arm(eye=eye)
detector = CarDetector()                             # B 의 자동차 감지
try:
    eye.status = "GO READY"
    arm.go_ready()                                   # 1.2 대기 자세
    if not NO_DETECT:
        learn_empty_road(eye, detector)              # 켤 때 카메라 아래에 자동차·손이 없어야 한다
    arm.check_temps("시작")                          # A+4 모터 온도 기록 (경고만)
    say("준비 완료: 대기 자세에서 자동차를 기다립니다")
    while True:
        # ①② 자동차 감지 → 정지 요청
        if NO_DETECT:
            say("(--no-detect) 감지를 건너뛰고 바로 정지 요청")
        else:
            wait_for_car(eye, comm, detector)
        comm.request_stop()

        # ③ 멈췄다는 답이 올 때까지 기다림 (오기 전에는 팔을 움직이지 않음)
        eye.status = "WAIT CAR STOPPED"
        if not comm.wait_car_stopped():
            say("자동차가 멈췄다는 답이 없어 팔을 움직이지 않습니다. 다시 기다립니다")
            if ONCE:
                break
            continue
        say("자동차가 멈췄습니다 → 상차 시작")
        car_x = measure_car_front(eye, detector)     # 팔이 움직이기 전에 자동차가 선 자리를 잰다
        ready_xy = measure_basket_at_ready(eye)      # 대기 자세 화면에서 바구니 자리 (새 대기 자세, 2026-11-17)

        # ④ 상차: 자동차 쪽(바구니 찾기 자세)으로 가서 바구니 안 공을 찾아 맞추고 → 색 → 같은 색 공 싣기
        eye.status, eye.car_ball = "LOADING", None
        result = load_once(arm, eye, car_x, ready_xy)
        if not cfg.SEND_RESULT_BEFORE_READY:
            eye.status = f"LOAD {result.upper()} -> GO READY"
            arm.go_ready()

        # ⑤ 결과 전송 (ACK 올 때까지 다시 보냄)
        #    SEND_RESULT_BEFORE_READY: 들어감을 확인한 그 자리에서 바로 보내 자동차를 먼저 출발시킨다 (2026-11-10)
        eye.status = f"SEND RESULT {result}"
        acked = comm.send_result(result)
        say(f"결과 '{result}' 전송 → {'자동차가 받음 (출발)' if acked else 'ACK 없음 (자동차는 자체 대기 시간 뒤 출발)'}")
        if cfg.SEND_RESULT_BEFORE_READY:
            eye.status = "GO READY"
            arm.go_ready()                           # 자동차가 출발하는 동안 대기 자세로 돌아온다
        arm.check_temps("상차 후")                    # 결과를 보낸 뒤 잰다 (자동차 출발을 늦추지 않게)

        if ONCE:
            break
        # ⑥ 자동차가 떠날 때까지 기다린 뒤 다음 자동차
        if not NO_DETECT and wait_car_leave(eye, comm, detector):
            # 자동차가 떠났으면 빈 도로를 다시 기억한다
            # (팔이 대기 자세로 돌아오면 자리가 아주 조금 달라져, 예전 기준 사진과 비교하면 계속 '바뀜'으로 나온다)
            learn_empty_road(eye, detector)
        say("다시 자동차를 기다립니다")
except KeyboardInterrupt:
    say("종료 신호를 받았습니다")
finally:
    arm.shutdown()                                   # 1.3 안전 종료
    eye.close()
    if view is not None:
        view.stop()
    comm.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    say("끝")
