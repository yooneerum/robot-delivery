"""상차 전체 시험: 바구니를 찾고 → 바구니 안 반쪽 공 색을 보고 → 같은 색 공을 받침대에서 집어 바구니에 넣는다.

    python3 arm/arm_control/scripts/run_load.py

자동차 통신(정지 요청·결과 전송, B 담당)은 아직 연결하지 않았다. 자동차는 미리 상차 위치에 세워 둔다.
바구니에 들어갔는지는 사람이 y/n 으로 답한다 (실전에서는 B의 카메라 확인으로 바꿀 것).

순서
  1) 대기 자세 → 빈 손으로 바구니 위에 가서 카메라로 바구니를 맞춘다
  2) 그 자리에서 바구니 안 반쪽 공 색을 본다 (15장 중 12장 이상 같은 색이어야 확정)
     → 확실하지 않으면 공을 집지 않는다 (틀린 공이면 -20)
  3) 같은 색 공을 집어 바구니에 넣는다 (최대 3번 시도)
Ctrl+C (또는 docker stop) 를 누르면 안전 종료한다.
"""
import signal
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from arm_eye import BallEye  # noqa: E402
from arm_motion import Arm  # noqa: E402


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def ask_user():
    """시험용 성공 판단: 사람이 바구니를 보고 답한다"""
    return input("바구니에 공이 들어갔나요? (y/n) ").strip().lower() == "y"


signal.signal(signal.SIGTERM, stop_signal)

eye = BallEye()
arm = Arm(eye=eye)
result = "fail"
try:
    arm.go_ready()

    # 1) 바구니 찾기
    basket_shift = arm.locate_basket()
    if basket_shift is None:
        print("결과: 바구니를 찾지 못했습니다 → 공을 집지 않습니다")
    else:
        # 2) 바구니 안 공 색 보기 (바구니를 맞춘 그 자리에서)
        color = eye.read_basket_color()
        if color is None:
            print("결과: 색을 확실히 알 수 없습니다 → 틀린 공을 넣지 않도록 집지 않습니다")
        else:
            print(f"바구니 공 색: {color} → {color} 공을 집습니다")
            # 3) 같은 색 공 싣기 (찾아 둔 바구니 위치를 그대로 씀)
            ok, tries = arm.load_with_retry(color, ask_user, basket_shift)
            result = "success" if ok else "fail"
            print(f"{tries}번 시도")
    print(f"자동차에 보낼 값: \"{result}\"")
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
    eye.close()
