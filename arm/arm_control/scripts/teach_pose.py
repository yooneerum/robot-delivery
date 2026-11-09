"""자세 티칭: 손으로 팔을 잡아 자세를 만들고 이름 붙여 저장한다.

    python3 arm/arm_control/scripts/teach_pose.py ready     (1.2 대기 자세)
    python3 arm/arm_control/scripts/teach_pose.py rest      (1.3 종료할 때 접힌 자세)

저장 위치: arm/arm_control/data/poses.json
주의: 토크를 끄면 팔이 중력 때문에 떨어진다. 시작하기 전에 팔을 손으로 받쳐 잡는다.
"""
import sys
from pathlib import Path

# 어느 폴더에서 실행해도 soarm, arm_config 를 찾을 수 있게
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from soarm import Robot  # noqa: E402

import arm_config as cfg  # noqa: E402

if len(sys.argv) < 2:
    sys.exit("자세 이름을 적어 주세요. 예: python3 arm/arm_control/scripts/teach_pose.py ready")
name = sys.argv[1]

bot = Robot(cfg.PORT, speed=cfg.SPEED_NORMAL)
try:
    input(f"[{name}] 팔을 손으로 받쳐 잡고 Enter 를 누르세요 → 토크를 끕니다 ")
    bot.torque(False)
    input(f"[{name}] 원하는 자세로 팔을 옮긴 뒤, 잡은 채로 Enter 를 누르세요 → 저장합니다 ")
    bot.save_pose(name)
    # 저장한 자리에서 다시 토크를 켜서 팔이 떨어지지 않게 한다
    bot.torque(True)
    angles = {k: round(v, 1) for k, v in bot.angles().items() if v is not None}
    print(f"[{name}] 저장 완료: {angles}")
    print("팔은 토크가 켜진 채로 이 자세를 유지합니다.")
except KeyboardInterrupt:
    print("\n취소했습니다. 저장하지 않았습니다.")
finally:
    bot.close()
