"""바구니 보는 자세(above_basket) 티칭: 손으로 팔을 옮기는 동안 0.5초마다 '바구니를 찾았는지' 알려 준다.

    python3 arm/arm_control/scripts/teach_basket_view.py

자동차를 평소 서는 위치에 세워 두고 한다.
  1) 팔이 지금 저장된 above_basket 으로 가고 그리퍼가 열린다 (실전과 같은 모습)
  2) 팔을 잡고 Enter → 팔(1~4번)의 힘이 빠진다. 손목 회전(5번)은 대기 자세와 같은 값으로 고정 (카메라 방향 유지)
     → 어깨·팔꿈치·손목 기울기만으로 카메라가 바구니를 위에서 보게 맞춘다
  3) 팔을 옮기며 화면 글자를 본다:  [찾음] 가운데 (x, y) / [못 찾음]
     좋은 자세: 카메라가 바구니를 '위에서' 내려다보고, 바구니가 화면 가운데쯤에 통째로, 주변 여유와 함께 보임
  4) [찾음] 이 계속 나오는 자리에서 Enter → above_basket 저장 → 팔에 힘이 들어감
실시간 화면: PC 브라우저에서 http://192.168.0.114:8080 (초록 네모 = 찾은 바구니)
최근 화면은 arm/arm_control/snapshots/live_basket.jpg 에도 계속 저장된다.

저장한 뒤 할 것: basket 티칭 (teach_pose.py → jog_pose.py) → scripts/teach_camera.py basket
"""
import os
import select
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cv2  # noqa: E402

import arm_config as cfg  # noqa: E402
from arm_eye import BallEye, annotate_basket  # noqa: E402
from arm_motion import Arm  # noqa: E402
from live_view import LiveView  # noqa: E402

# 손목 회전(5번)은 힘을 빼지 않고 '대기 자세(ready)와 같은 값'으로 고정한다.
# - 카메라 방향은 대기 자세가 기준 (사용자 결정, 2026-11-09): 대기 자세 → 바구니 보는 자세로 갈 때 손목을 돌리지 않는다
# - 손으로 옮기다 손목이 돌아가면 같은 자세에서도 전혀 다른 곳을 본다
ARM_JOINTS = [1, 2, 3, 4]
ROLL = 5
OUT = Path(__file__).resolve().parent.parent / "snapshots" / "live_basket.jpg"
POSE = f"above_{cfg.BASKET_TARGET}"


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def enter_pressed(wait_sec):
    """wait_sec 동안 Enter 가 눌렸는지 (기다리는 동안 멈추지 않음, 리눅스용)"""
    ready, _, _ = select.select([sys.stdin], [], [], wait_sec)
    if ready:
        sys.stdin.readline()
        return True
    return False


signal.signal(signal.SIGTERM, stop_signal)
view = LiveView()          # PC 브라우저에서 http://192.168.0.114:8080 으로 실시간 화면
eye = BallEye(view=view)   # 카메라가 뒤에서 읽은 화면을 브라우저로 계속 보낸다 (1초에 10번)
arm = Arm(eye=eye)
bot = arm.bot
try:
    if arm.has_pose(POSE):
        arm.go_pose(POSE)
    # 손목 회전을 대기 자세와 같게 맞춘다
    ready_roll = arm._pose_targets(cfg.READY_POSE)[ROLL]
    bot.move_raw(ROLL, ready_roll, speed=cfg.SPEED_SLOW)
    bot.wait_until_settled(timeout=8)
    arm.grip(cfg.GRIPPER_OPEN)

    input("팔을 손으로 받쳐 잡고 Enter → 팔(1~4번)의 힘이 빠집니다 (손목 회전은 대기 자세와 같게 고정) ")
    for joint in ARM_JOINTS:
        bot.torque(False, joint)
    print("팔을 옮기며 아래 글자를 보세요. [찾음] 이 계속 나오는 자리에서 Enter 를 누르면 저장합니다.\n")

    OUT.parent.mkdir(exist_ok=True)
    found_streak = 0
    while True:
        frame = eye.frame()
        if frame is None:
            print("  카메라 화면을 못 읽었습니다")
        else:
            out, found = annotate_basket(frame)
            cv2.imwrite(str(OUT), out)
            if found is None:
                found_streak = 0
                print("  [못 찾음]")
            else:
                found_streak += 1
                print(f"  [찾음] 가운데 ({found[0]:.0f}, {found[1]:.0f})  (화면 가운데는 (320, 240))")
        if enter_pressed(0.5):
            if found_streak == 0:
                if input("  지금은 바구니를 못 찾는 자리입니다. 그래도 저장할까요? (y/n) ").strip().lower() != "y":
                    continue
            bot.save_pose(POSE)
            print(f"\n'{POSE}' 저장 완료")
            break
except KeyboardInterrupt:
    print("\n취소했습니다. 저장하지 않았습니다.")
finally:
    try:
        for joint in ARM_JOINTS:
            bot.torque(True, joint)
    except Exception as e:
        print(f"토크 켜기 실패: {e}")
    if OUT.exists():
        os.chmod(OUT, 0o666)
    arm.shutdown()
    view.stop()
    eye.close()
