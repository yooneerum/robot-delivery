"""공 집기 진단: 집는 과정을 단계마다 멈춰 그리퍼 카메라 사진과 값을 남긴다.

    python3 arm/arm_control/scripts/debug_pick.py red

남기는 것 (arm/arm_control/snapshots/debug_<색>_<단계>.jpg):
    1_above      공 위에 처음 왔을 때 (그리퍼 연 상태)
    3_pick_open  집는 높이로 내려간 뒤 (닫기 직전)
    4_closed     그리퍼를 닫은 뒤
    5_lifted     들어 올린 뒤
그리퍼 값: 닫은 뒤 열린 정도(%) — 거의 0 이면 헛잡음, 공 크기만큼 남아 있으면 쥐었음

끝나면 공을 원래 받침대에 내려놓고(다시 내려가서 열기) 안전 종료한다. 바구니로는 가지 않는다.
"""
import os
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cv2  # noqa: E402

import arm_config as cfg  # noqa: E402
from arm_eye import BallEye  # noqa: E402
from arm_motion import NO_SHIFT, Arm  # noqa: E402

OUT = Path(__file__).resolve().parent.parent / "snapshots"


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def snap(eye, color, step):
    """지금 카메라 화면을 저장한다"""
    # 카메라는 옛 화면을 몇 장 쌓아 두므로, 잠깐 기다린 뒤 넉넉히 버린다
    # (3장만 버렸더니 '집는 높이' 사진이 '공 위' 사진과 같게 찍혔다 — 2026-11-09)
    time.sleep(0.5)
    for _ in range(6):
        eye.cap.read()
    ok, frame = eye.cap.read()
    if ok:
        OUT.mkdir(exist_ok=True)
        path = OUT / f"debug_{color}_{step}.jpg"
        cv2.imwrite(str(path), frame)
        os.chmod(path, 0o666)           # Pi 사용자도 지울 수 있게
        print(f"  사진: {path.name}")


if len(sys.argv) < 2 or sys.argv[1] not in cfg.BALL_COLORS:
    sys.exit(f"공 색을 적어 주세요: {cfg.BALL_COLORS}")
color = sys.argv[1]
signal.signal(signal.SIGTERM, stop_signal)

eye = BallEye()
arm = Arm(eye=eye)
try:
    above = f"above_{color}"
    arm.go_pose(above)
    arm.grip(cfg.GRIPPER_OPEN)
    print(f"[1] 공 위, 그리퍼 {arm.bot.gripper_percent()}% 열림, 공 화면 위치 {eye.find(color)}")
    snap(eye, color, "1_above")

    # 공 자리는 고정이라 티칭 위치 그대로 집는다 (arm_config.USE_CAMERA_FOR_BALLS 이면 카메라로 맞춤)
    shift = arm.center_on(color) if cfg.USE_CAMERA_FOR_BALLS else None
    if shift is None:
        shift = NO_SHIFT

    arm.go_shifted(color, shift, color, cfg.SPEED_SLOW)
    print("[3] 집는 높이 도착 (닫기 직전)")
    snap(eye, color, "3_pick_open")

    arm.grip(cfg.GRIPPER_CLOSE)
    # 집는 높이에서는 공이 없어도 집게가 받침대 컵을 눌러 부하가 크게 나온다 (실측 56) → 참고만
    print(f"[4] 닫은 뒤 그리퍼 부하 {arm.gripper_load()}, 열림 {arm.bot.gripper_percent()}%"
          f" (참고용: 판단은 들어 올린 뒤에 한다)")
    snap(eye, color, "4_closed")

    arm.go_shifted(above, shift, color, cfg.SPEED_SLOW)
    print(f"[5] 들어 올린 뒤 그리퍼 부하 {arm.gripper_load()}, 쥐고 있다고 판단: {arm.holding_ball()}")
    snap(eye, color, "5_lifted")

    # 공을 받침대에 돌려놓기
    arm.go_shifted(color, shift, color, cfg.SPEED_SLOW)
    arm.grip(cfg.GRIPPER_OPEN)
    arm.go_shifted(above, shift, color, cfg.SPEED_SLOW)
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
    eye.close()
