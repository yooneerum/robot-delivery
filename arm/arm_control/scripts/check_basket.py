"""바구니 찾기 확인: 바구니를 찾은 결과를 초록 네모로 그린 사진을 남긴다.

    python3 arm/arm_control/scripts/check_basket.py              팔을 above_basket 으로 옮겨 찍고 찾기
    python3 arm/arm_control/scripts/check_basket.py 사진.jpg ...   사진 파일로만 (팔이 움직이지 않음)

결과 사진: arm/arm_control/snapshots/check_basket_*.jpg
    초록 네모·점 = 찾은 바구니와 그 가운데, 노란 네모 = 집게 때문에 보지 않는 곳
못 찾으면 arm_config 의 BASKET_* 값(넓이, 집게 영역 등)을 사진을 보며 조정한다.
"""
import os
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cv2  # noqa: E402

import arm_config as cfg  # noqa: E402
from arm_eye import BallEye, draw_basket, find_basket, find_basket_in  # noqa: E402

OUT = Path(__file__).resolve().parent.parent / "snapshots"


def check(frame, tag):
    found = find_basket_in(frame)
    if found is None:
        print(f"[{tag}] 바구니를 못 찾았습니다")
    else:
        print(f"[{tag}] 바구니 가운데: ({found[0]:.0f}, {found[1]:.0f}), 네모 (x1, y1, x2, y2): {find_basket(frame)}")
    OUT.mkdir(exist_ok=True)
    path = OUT / f"check_basket_{tag}.jpg"
    cv2.imwrite(str(path), draw_basket(frame, found))
    os.chmod(path, 0o666)
    print(f"  결과 사진: {path}")


files = sys.argv[1:]
if files:
    # 사진 파일로만 확인 (팔·카메라 사용 안 함)
    for f in files:
        img = cv2.imread(f)
        if img is None:
            print(f"{f}: 사진을 열 수 없음")
            continue
        check(img, Path(f).stem)
    sys.exit(0)

# 팔을 바구니 위로 옮겨 실제 카메라로 확인
from arm_motion import Arm  # noqa: E402


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, stop_signal)
eye = BallEye()
arm = Arm(eye=eye)
try:
    arm.go_pose(f"above_{cfg.BASKET_TARGET}")
    arm.grip(cfg.GRIPPER_OPEN)
    time.sleep(cfg.CAMERA_SETTLE_SEC)
    frame = eye.frame()
    if frame is None:
        print("카메라 화면을 읽지 못했습니다")
    else:
        check(frame, time.strftime("%H%M%S"))
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
    eye.close()
