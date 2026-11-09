"""1.2 대기 자세 + 1.3 안전 종료 시험.

    python3 arm/arm_control/scripts/go_ready.py

1. 연결하고 토크를 켠다
2. 대기 자세(ready)로 이동한다 → 그리퍼 카메라가 도로를 내려다본다
3. Ctrl+C (또는 docker stop) 를 누를 때까지 그 자세로 기다린다
4. 안전 종료: 대기 자세 → 접힌 자세(rest) → 토크 끄기 → 연결 해제
"""
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from arm_motion import Arm  # noqa: E402


def stop_signal(_signum, _frame):
    # docker stop 이 보내는 SIGTERM 도 Ctrl+C 처럼 처리한다 → finally 의 안전 종료가 실행된다
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, stop_signal)

arm = Arm()
try:
    arm.go_ready()
    print("대기 자세에서 기다리는 중입니다. 끝내려면 Ctrl+C")
    while True:
        time.sleep(0.5)
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
