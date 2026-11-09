"""공 집기 자세 티칭 (공을 쥔 채로): 그리퍼가 공을 쥔 상태에서 공을 받침대에 내려놓아 자세를 저장한다.

    python3 arm/arm_control/scripts/teach_pick.py red
    python3 arm/arm_control/scripts/teach_pick.py blue

눈대중으로 집게를 공에 맞추면 몇 cm씩 어긋나기 쉽다. 이 방법은 공이 집게 사이에 '이미 들어 있는'
상태로 저장하므로 어긋날 수가 없다.

순서
  0) 손목을 90° 돌려 카메라가 위로 오게 한다 (반대쪽이면 r 로 반대로 돌림)
  1) 그리퍼가 열린다 → 공을 손으로 집게 사이에 넣고 Enter → 그리퍼가 공을 쥔다
  2) 팔(1~4번 관절)만 힘이 빠진다. 손목 회전(5번)은 카메라가 위인 채로 고정, 그리퍼는 공을 계속 쥐고 있다.
     팔을 손으로 옮겨, 쥔 공을 받침대에 원래처럼 '쏙' 앉힌 뒤 Enter → <색> 저장
  3) 몸통은 그대로 두고 팔만 '수직으로' 5cm 이상 들어 올린 뒤 Enter → above_<색> 저장
  4) 팔에 다시 힘이 들어가고, <색> 자리로 내려가 공을 놓은 뒤 위로 올라온다
공을 쥐었을 때의 그리퍼 열림(%)도 알려 준다 → arm_config.GRIP_EMPTY_PERCENT 를 정할 때 쓴다.
"""
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import arm_config as cfg  # noqa: E402
from arm_motion import Arm  # noqa: E402

ARM_JOINTS = [1, 2, 3, 4]        # 손으로 옮길 관절 (손목 회전 5번·그리퍼 6번은 고정)
ROLL = 5                         # 손목 회전 관절
QUARTER_TURN = 1024              # 90° (원시값 4096 = 한 바퀴)


def turn_roll(bot, delta):
    """손목 회전을 delta(원시값)만큼 돌리고 멈출 때까지 기다린다"""
    now = bot.positions()[ROLL]
    bot.move_raw(ROLL, (now + delta) % 4096, speed=cfg.SPEED_SLOW)
    bot.wait_until_settled(timeout=8)


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


if len(sys.argv) < 2 or sys.argv[1] not in cfg.BALL_COLORS:
    sys.exit(f"공 색을 적어 주세요: {cfg.BALL_COLORS}. 예: python3 arm/arm_control/scripts/teach_pick.py red")
color = sys.argv[1]
signal.signal(signal.SIGTERM, stop_signal)

arm = Arm()
bot = arm.bot
try:
    # 0) 카메라가 위로 오게 손목 돌리기
    print("[0] 손목을 90° 돌려 카메라를 위로 보냅니다")
    turn_roll(bot, QUARTER_TURN)
    while True:
        answer = input("    카메라가 위에 있나요? (y: 맞음 / r: 반대로 돌리기 / s: 처음 자세 그대로) ").strip().lower()
        if answer == "y":
            break
        if answer == "r":
            turn_roll(bot, -2 * QUARTER_TURN)      # 처음 자리에서 반대쪽 90°
        elif answer == "s":
            turn_roll(bot, -QUARTER_TURN)          # 처음 자리로 되돌림
            break

    # 1) 공 쥐기
    arm.grip(cfg.GRIPPER_OPEN)
    input(f"[1] 그리퍼가 열렸습니다. {color} 공을 손으로 집게 사이(가운데 높이)에 넣고 Enter → 공을 쥡니다 ")
    arm.grip(cfg.GRIPPER_CLOSE)
    held = bot.gripper_percent()
    print(f"    공을 쥔 그리퍼 열림: {held}%  (헛잡았을 때는 약 5%)")

    # 2) 팔만 힘 빼고 공을 받침대에 앉히기
    input("[2] 팔을 손으로 받쳐 잡고 Enter → 팔(1~4번)의 힘이 빠집니다 (손목 회전·그리퍼는 그대로) ")
    for joint in ARM_JOINTS:
        bot.torque(False, joint)
    input(f"    쥔 공을 받침대에 원래처럼 앉힌 뒤, 팔을 잡은 채로 Enter → '{color}' 저장 ")
    bot.save_pose(color)
    print(f"    '{color}' 저장 완료")

    # 3) 수직으로 들어 올려 위 자세 저장
    input(f"[3] 몸통은 그대로, 팔만 수직으로 5cm 이상 들어 올린 뒤 Enter → 'above_{color}' 저장 ")
    bot.save_pose(f"above_{color}")
    print(f"    'above_{color}' 저장 완료")

    # 4) 팔에 힘을 넣고 공을 제자리에 놓기
    for joint in ARM_JOINTS:
        bot.torque(True, joint)
    print("[4] 팔에 힘이 들어갔습니다. 공을 받침대에 내려놓습니다")
    time.sleep(0.5)
    arm.go_pose(color, cfg.SPEED_SLOW)
    arm.grip(cfg.GRIPPER_OPEN)
    arm.go_pose(f"above_{color}", cfg.SPEED_SLOW)

    print(f"\n끝. 공을 쥔 그리퍼 열림 {held}% → arm_config.GRIP_EMPTY_PERCENT 는 5 와 {held} 사이로 정하세요")
except KeyboardInterrupt:
    print("\n취소했습니다")
finally:
    # 팔 힘이 빠진 채로 끝나지 않게, 토크를 켠 뒤 안전 종료한다
    try:
        for joint in ARM_JOINTS:
            bot.torque(True, joint)
    except Exception as e:
        print(f"토크 켜기 실패: {e}")
    arm.shutdown()
