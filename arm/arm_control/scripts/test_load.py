"""1.4 공 집기·넣기 + 1.5 3회 재시도 시험 (자동차 없이, 사람이 성공 여부를 답한다).

    python3 arm/arm_control/scripts/test_load.py red
    python3 arm/arm_control/scripts/test_load.py blue

    python3 arm/arm_control/scripts/test_load.py red --no-camera   (바구니도 티칭 위치 그대로)

순서: 빈 손으로 바구니 위 → 카메라로 바구니 맞추기 → 공 집기(고정 위치) → 맞춘 바구니에 넣기

필요한 자세 (scripts/teach_pose.py 로 티칭):
    ready, rest, above_red, red, above_blue, blue, above_basket, basket, far_basket
그리고 scripts/teach_camera.py basket (바구니 카메라 보정)

실전에서는 '공이 들어갔나요?' 질문 대신 B의 카메라가 바구니를 확인한다.
Ctrl+C (또는 docker stop) 를 누르면 안전 종료한다.
"""
import signal
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import arm_config as cfg  # noqa: E402
from arm_eye import BallEye  # noqa: E402
from arm_motion import Arm  # noqa: E402


def stop_signal(_signum, _frame):
    # docker stop 이 보내는 SIGTERM 도 Ctrl+C 처럼 처리한다
    raise KeyboardInterrupt


def ask_user():
    """시험용 성공 판단: 사람이 바구니를 보고 답한다"""
    answer = input("바구니에 공이 들어갔나요? (y/n) ").strip().lower()
    return answer == "y"


if len(sys.argv) < 2 or sys.argv[1] not in cfg.BALL_COLORS:
    sys.exit(f"공 색을 적어 주세요: {cfg.BALL_COLORS}. 예: python3 arm/arm_control/scripts/test_load.py red")
color = sys.argv[1]

signal.signal(signal.SIGTERM, stop_signal)

# --no-camera 를 붙이면 카메라 없이 티칭한 바구니 위치에 넣는다 (비교 시험용)
eye = None if "--no-camera" in sys.argv else BallEye()
arm = Arm(eye=eye)
try:
    arm.go_ready()
    ok, tries = arm.load_with_retry(color, ask_user)
    result = "success" if ok else "fail"
    print(f"결과: {result} ({tries}번 시도) → 자동차에 보낼 값: \"{result}\"")
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
    if eye is not None:
        eye.close()
