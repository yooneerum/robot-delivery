"""자세 오차 측정: 저장한 자세로 가서, 실제로 도착한 위치가 목표와 몇 도 다른지 보여 준다.

    python3 arm/arm_control/scripts/check_pose.py red
    python3 arm/arm_control/scripts/check_pose.py above_red red above_blue blue

공을 빗나갈 때 원인을 찾는 도구다.
- 오차가 거의 0인데 빗나간다 → 티칭한 자세 자체가 어긋났다 (다시 티칭)
- 특정 관절 오차가 크다     → 그 관절이 무게 때문에 처지거나, 가동범위 끝에 걸렸다
끝나면 안전 종료한다 (대기 → 접힌 자세 → 토크 끄기). Ctrl+C 로 언제든 멈출 수 있다.
"""
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import arm_config as cfg  # noqa: E402
from arm_motion import Arm  # noqa: E402
from soarm.driver_sdk import JOINT_NAMES  # noqa: E402

TICK_TO_DEG = 360.0 / 4096      # 서보 원시값 1 = 약 0.088°


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


names = sys.argv[1:]
if not names:
    sys.exit("자세 이름을 적어 주세요. 예: python3 arm/arm_control/scripts/check_pose.py red")

signal.signal(signal.SIGTERM, stop_signal)

arm = Arm()
try:
    for name in names:
        arm.go_pose(name, cfg.SPEED_SLOW)
        time.sleep(1.0)                          # 완전히 멈출 때까지 잠깐 기다림
        target = arm._pose_targets(name)
        actual = arm.bot.positions()
        print(f"\n[{name}] 관절별 오차 (실제 - 목표)")
        for joint, goal in target.items():
            now = actual.get(joint)
            if now is None:
                print(f"  {joint} {JOINT_NAMES[joint - 1]:<12} 읽기 실패")
                continue
            diff = (now - goal) * TICK_TO_DEG
            mark = "  ← 큼" if abs(diff) >= 2.0 else ""
            print(f"  {joint} {JOINT_NAMES[joint - 1]:<12} 목표 {goal:5d}  실제 {now:5d}  오차 {diff:+6.1f}°{mark}")
        input("확인했으면 Enter (다음 자세로) ")
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
