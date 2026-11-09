"""1.9 로봇팔 전체 순서 (대회용, 완전 자동): 자동차 감지 → 정지 요청 → 상차 → 결과 전송 → 다음 자동차 기다리기.

    python3 arm/arm_control/scripts/run_mission.py                 대회처럼 계속 (Ctrl+C 로 끝)
    python3 arm/arm_control/scripts/run_mission.py --once          자동차 한 대만 하고 끝
    python3 arm/arm_control/scripts/run_mission.py --no-detect     자동차 감지를 건너뛰고 바로 정지 요청 (가짜 자동차 시험용)
    python3 arm/arm_control/scripts/run_mission.py --view          카메라 화면을 브라우저로 (http://192.168.0.114:8080, 시험용)

가짜 자동차로 시험 (컨테이너 터미널 2개):
    터미널 1: python3 arm/arm_vision/fake_car.py
    터미널 2: python3 arm/arm_control/scripts/run_mission.py --once --no-detect

순서 (CLAUDE.md 4절 통신 약속)
  ① 대기 자세에서 카메라로 도로를 지켜본다
  ② 자동차가 오면 (반쪽 공이 든 바구니가 CAR_ARRIVE_FRAMES 장 연속 보이면) → /arm/stop_request
  ③ /car/stopped (True) 가 올 때까지 기다린다 → 받기 전에는 팔을 자동차 쪽으로 움직이지 않는다 (팀 약속)
  ④ 바구니 찾기·맞추기 → 바구니 안 공 색 → 같은 색 공 집어 넣기 → 들어갔는지 확인 (최대 3번)
     색을 확신하지 못하면 공을 집지 않는다 (틀린 공이면 -20)
  ⑤ /arm/load_result ("success" / "fail") → /car/load_ack 가 올 때까지 1초마다 다시 보냄 → 자동차 출발
  ⑥ 대기 자세로 돌아가 자동차가 떠날 때까지 기다린 뒤 ①로

통신은 B(태연)의 arm/arm_vision/arm_comm.py 를 그대로 가져다 쓴다 (고치지 않음).
"""
import os
import signal
import sys
import time
from pathlib import Path

ARM_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ARM_DIR))
sys.path.insert(0, str(ARM_DIR.parent / "arm_vision"))     # B 코드 (arm_comm)

import rclpy  # noqa: E402

import arm_config as cfg  # noqa: E402
from arm_comm import ArmComm  # noqa: E402  (B 코드)
from arm_eye import BallEye, find_basket_in  # noqa: E402
from arm_motion import Arm  # noqa: E402

ONCE = "--once" in sys.argv
NO_DETECT = "--no-detect" in sys.argv
START = time.time()


def say(msg):
    """시작부터 몇 초 지났는지 붙여서 출력 (시간 재기용)"""
    print(f"[{time.time() - START:6.1f}s] {msg}", flush=True)


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def car_arrived(eye):
    """대기 자세 카메라에 반쪽 공이 든 바구니가 보이는지 (자동차 감지).
    TODO: B의 자동차 감지 코드가 생기면 이 함수만 바꾼다"""
    frame = eye.frame()
    return frame is not None and find_basket_in(frame) is not None


def wait_for_car(eye, comm):
    """자동차가 올 때까지 기다린다 (바구니가 CAR_ARRIVE_FRAMES 장 연속 보이면 도착)"""
    seen = 0
    while seen < cfg.CAR_ARRIVE_FRAMES:
        seen = seen + 1 if car_arrived(eye) else 0
        rclpy.spin_once(comm, timeout_sec=0.0)     # 그동안 들어온 통신 메시지 처리
    say("자동차 도착 (바구니가 보임)")


def wait_car_leave(eye, comm):
    """자동차가 떠날 때까지 기다린다 (바구니가 CAR_LEAVE_FRAMES 장 연속 안 보이면 떠남)"""
    gone = 0
    end = time.time() + cfg.CAR_LEAVE_TIMEOUT_SEC
    while gone < cfg.CAR_LEAVE_FRAMES and time.time() < end:
        gone = 0 if car_arrived(eye) else gone + 1
        rclpy.spin_once(comm, timeout_sec=0.0)
    say("자동차가 떠났습니다" if gone >= cfg.CAR_LEAVE_FRAMES else "자동차가 아직 보이지만 다음으로 넘어갑니다")


def load_once(arm, eye):
    """④ 상차 한 번: 바구니 찾기 → 색 → 같은 색 공 싣기 (최대 3번). 돌려주는 값: "success" / "fail" """
    basket_shift = arm.locate_basket()
    if basket_shift is None:
        say("바구니를 찾지 못해 공을 싣지 않습니다")
        return "fail"
    say(f"바구니 맞춤 (몸통 {basket_shift[0]:+.0f}, 뻗기 {basket_shift[1] * 100:+.1f}cm)")

    color = eye.read_basket_color()
    if color is None:
        say("바구니 공 색을 확신하지 못해 공을 싣지 않습니다 (틀린 색 -20 방지)")
        return "fail"
    before = eye.basket_fill(color)
    say(f"바구니 공 색: {color} → {color} 공을 싣습니다")

    def is_loaded():
        return arm.check_loaded(color, basket_shift, before)

    ok, tries = arm.load_with_retry(color, is_loaded, basket_shift)
    say(f"상차 {'성공' if ok else '실패'} ({tries}번 시도)")
    return "success" if ok else "fail"


signal.signal(signal.SIGTERM, stop_signal)

view = None
if "--view" in sys.argv:
    from live_view import LiveView
    view = LiveView()

rclpy.init()
comm = ArmComm()
eye = BallEye(view=view)
arm = Arm(eye=eye)
try:
    arm.go_ready()                                   # 1.2 대기 자세
    say("준비 완료: 대기 자세에서 자동차를 기다립니다")
    while True:
        # ①② 자동차 감지 → 정지 요청
        if NO_DETECT:
            say("(--no-detect) 감지를 건너뛰고 바로 정지 요청")
        else:
            wait_for_car(eye, comm)
        comm.request_stop()

        # ③ 멈췄다는 답이 올 때까지 기다림 (오기 전에는 팔을 움직이지 않음)
        if not comm.wait_car_stopped():
            say("자동차가 멈췄다는 답이 없어 팔을 움직이지 않습니다. 다시 기다립니다")
            if ONCE:
                break
            continue
        say("자동차가 멈췄습니다 → 상차 시작")

        # ④ 상차
        result = load_once(arm, eye)
        arm.go_ready()

        # ⑤ 결과 전송 (ACK 올 때까지 다시 보냄)
        acked = comm.send_result(result)
        say(f"결과 '{result}' 전송 → {'자동차가 받음 (출발)' if acked else 'ACK 없음 (자동차는 자체 대기 시간 뒤 출발)'}")

        if ONCE:
            break
        # ⑥ 자동차가 떠날 때까지 기다린 뒤 다음 자동차
        if not NO_DETECT:
            wait_car_leave(eye, comm)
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
