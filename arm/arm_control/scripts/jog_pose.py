"""화살표로 자세 다듬기: 저장된 자세로 간 뒤, 그리퍼 끝을 5mm씩 옮겨 정확한 자리를 찾아 저장한다.

    python3 arm/arm_control/scripts/jog_pose.py red       (빨간 공 집는 자세)
    python3 arm/arm_control/scripts/jog_pose.py blue
    python3 arm/arm_control/scripts/jog_pose.py basket    (다른 자세도 된다)

키 (그리퍼가 기울어진 각도는 그대로 유지한 채 옮긴다)
    ↑ / ↓   앞 / 뒤 (받침에서 멀어지기 / 가까워지기)
    ← / →   왼쪽 / 오른쪽 (로봇이 바라보는 방향 기준)
    W / S   위 / 아래
    G       그리퍼 열기 ↔ 닫기 (잡히는지 시험)
    Enter   지금 자리 저장
    Q       저장하지 않고 끝내기
공 자세(red, blue)를 저장하면 '수직으로 6cm 위'를 above_<색> 으로 같이 저장한다
→ 내려갈 때 비스듬히 들어가 공을 찌르지 않는다.
끝나면 안전 종료한다. 컨테이너 안 터미널에서 실행한다 (키를 바로 읽어야 해서).
"""
import signal
import sys
import termios
import tty
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import arm_config as cfg  # noqa: E402
import arm_kinematics as kin  # noqa: E402
from arm_motion import Arm, save_pose_raw  # noqa: E402

KEYS_HELP = "↑↓ 앞뒤  ←→ 좌우  W/S 위아래  G 그리퍼  Enter 저장  Q 끝내기"


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def read_key():
    """키 하나 읽기 (화살표는 3글자로 들어온다)"""
    ch = sys.stdin.read(1)
    if ch == "\x1b":
        ch += sys.stdin.read(2)
    return ch


if len(sys.argv) < 2:
    sys.exit("자세 이름을 적어 주세요. 예: python3 arm/arm_control/scripts/jog_pose.py red")
name = sys.argv[1]
signal.signal(signal.SIGTERM, stop_signal)

arm = Arm()
bot = arm.bot
old_tty = termios.tcgetattr(sys.stdin)
try:
    if not arm.has_pose(name):
        sys.exit(f"자세 '{name}' 이 없습니다. 먼저 teach_pose.py / teach_pick.py 로 대략 잡아 주세요")
    # 공 자세는 위에서부터 내려간다 (옆에서 들어가며 부딪히지 않게)
    if arm.has_pose(f"above_{name}"):
        arm.go_pose(f"above_{name}")
    arm.go_pose(name, cfg.SPEED_SLOW)

    target = arm._pose_targets(name)          # 지금 목표 관절값 (1~5)
    gripper_open = False
    print(KEYS_HELP)
    tty.setcbreak(sys.stdin.fileno())         # Enter 없이 키를 바로 읽는다

    while True:
        p, _R = kin.fk(target)
        print(f"\r  끝 위치 (cm) 앞뒤축 x {p[0]*100:6.1f}  y {p[1]*100:6.1f}  높이 {p[2]*100:6.1f}     ", end="", flush=True)
        key = read_key()
        forward, left, up = kin.directions(target)
        moves = {"\x1b[A": forward, "\x1b[B": -forward, "\x1b[D": left, "\x1b[C": -left,
                 "w": up, "W": up, "s": -up, "S": -up}
        if key in moves:
            new = kin.nudge(target, moves[key] * cfg.JOG_STEP_M)
            if new is None:
                print("\n  그쪽으로는 더 갈 수 없습니다 (팔이 닿지 않음)")
                continue
            target.update(new)
            arm._go_targets(target, cfg.SPEED_SLOW, name)
        elif key in ("g", "G"):
            gripper_open = not gripper_open
            arm.grip(cfg.GRIPPER_OPEN if gripper_open else cfg.GRIPPER_CLOSE)
        elif key in ("\n", "\r"):
            save_pose_raw(bot, name, target)
            print(f"\n  '{name}' 저장 완료")
            if name in cfg.BALL_COLORS:
                above = kin.nudge(target, [0.0, 0.0, cfg.ABOVE_LIFT_M])
                if above is None:
                    print(f"  수직 위 {cfg.ABOVE_LIFT_M*100:.0f}cm 를 계산하지 못해 above_{name} 은 그대로 둡니다")
                else:
                    raw = dict(target)
                    raw.update(above)
                    save_pose_raw(bot, f"above_{name}", raw)
                    print(f"  'above_{name}' = 수직으로 {cfg.ABOVE_LIFT_M*100:.0f}cm 위로 저장 완료")
            break
        elif key in ("q", "Q"):
            print("\n  저장하지 않고 끝냅니다")
            break
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다. 저장하지 않았습니다.")
finally:
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_tty)
    # 저장한 자세 위로 먼저 올라간 뒤 안전 종료 (공 옆에서 바로 접히며 부딪히지 않게)
    try:
        if arm.has_pose(f"above_{name}"):
            arm.go_pose(f"above_{name}", cfg.SPEED_SLOW)
    except Exception as e:
        print(f"위로 올라가기 실패: {e}")
    arm.shutdown()
