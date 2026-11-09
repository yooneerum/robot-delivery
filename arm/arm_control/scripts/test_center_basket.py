"""바구니 가운데 맞추기 시험: 바구니 위로 가서 → 카메라로 바구니를 찾고 → 가운데로 옮긴 뒤 멈춰서 보여 준다.
공은 집지 않는다.

    python3 arm/arm_control/scripts/test_center_basket.py

먼저 할 것: above_basket, basket, far_basket 티칭 + scripts/teach_camera.py basket (보정)
실시간 화면: PC 브라우저에서 http://192.168.0.114:8080
  맞춘 뒤에는 바구니 가운데(초록 점)가 '목표 화면 위치'(분홍 십자)에 겹쳐 있어야 한다.
Enter 를 누르면 맞춘 자리에서 '놓는 자세(basket)'까지 내려가 보고, 한 번 더 Enter 를 누르면 끝낸다.
"""
import select
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cv2  # noqa: E402

import arm_config as cfg  # noqa: E402
from arm_eye import BallEye, annotate_basket  # noqa: E402
from arm_motion import Arm, load_camera_setting  # noqa: E402
from live_view import LiveView  # noqa: E402

TARGET = cfg.BASKET_TARGET


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def stream_until_enter(eye, view, goal):
    """Enter 를 누를 때까지 실시간 화면을 보낸다"""
    while True:
        ok, frame = eye.cap.read()
        if ok:
            out, _found = annotate_basket(frame)
            if goal is not None:
                cv2.drawMarker(out, (int(goal[0]), int(goal[1])), (255, 0, 255), cv2.MARKER_CROSS, 30, 2)
            view.update(out)
        ready, _, _ = select.select([sys.stdin], [], [], 0.05)
        if ready:
            sys.stdin.readline()
            return


signal.signal(signal.SIGTERM, stop_signal)
setting = load_camera_setting(TARGET)
if setting is None:
    sys.exit("바구니 카메라 보정값이 없습니다. 먼저: python3 arm/arm_control/scripts/teach_camera.py basket")
goal = setting["target"]

eye = BallEye()
view = LiveView()
arm = Arm(eye=eye)
try:
    arm.go_ready()
    shift = arm.locate_basket()
    print(f"\n맞춘 '옮김': {shift}  (None 이면 못 찾음, (0, 0.0) 이면 티칭 자리 그대로)")
    print(f"목표 화면 위치(분홍 십자): ({goal[0]:.0f}, {goal[1]:.0f}). 브라우저에서 확인하고 Enter → 놓는 자세까지 내려가 봅니다")
    stream_until_enter(eye, view, goal)
    if shift is not None:
        arm.go_shifted(TARGET, shift, TARGET, cfg.SPEED_SLOW)
        print("놓는 자세에 왔습니다. 집게가 바구니 가운데 위에 있는지 확인하고 Enter → 끝냅니다")
        stream_until_enter(eye, view, None)
        arm.go_shifted(f"above_{TARGET}", shift, TARGET, cfg.SPEED_SLOW)
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
    view.stop()
    eye.close()
