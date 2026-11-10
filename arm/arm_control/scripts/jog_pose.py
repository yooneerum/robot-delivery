"""화살표로 자세 다듬기: 저장된 자세로 간 뒤, 그리퍼 끝을 5mm씩 옮겨 정확한 자리를 찾아 저장한다.

    python3 arm/arm_control/scripts/jog_pose.py red       (빨간 공 집는 자세)
    python3 arm/arm_control/scripts/jog_pose.py blue
    python3 arm/arm_control/scripts/jog_pose.py basket    (다른 자세도 된다)
    python3 arm/arm_control/scripts/jog_pose.py basket --with-ball red
        → 먼저 빨간 공을 집은 뒤(실전과 같은 순서) 공을 쥔 채로 바구니 놓는 자세를 다듬는다.
          공이 그리퍼 아래로 튀어나와 있어서, 빈손일 때보다 높은 곳에서 놓아야 하기 때문 (2026-11-10 실기).
          Enter 로 저장하면 그 자리에서 그리퍼를 열어 공을 놓아 본다 (바구니에 들어가는지 바로 확인).
    python3 arm/arm_control/scripts/jog_pose.py basket_red --with-ball red
    python3 arm/arm_control/scripts/jog_pose.py basket_blue --with-ball blue
        → 색마다 놓는 자세를 따로 다듬는다 (공마다 그리퍼에 물리는 자리가 달라서). 실전은 있으면 이것을 쓴다.
          처음 할 때는 basket 자세에서 출발한다. 공이 바구니 '가운데' 에 오게 맞추고 Enter.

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
from arm_motion import NO_SHIFT, Arm, save_pose_raw  # noqa: E402

KEYS_HELP = "↑↓ 앞뒤  ←→ 좌우  W/S 위아래  G 그리퍼  Enter 저장  Q 끝내기"


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def read_key():
    """키 하나 읽기 (화살표는 3글자로 들어온다)"""
    ch = sys.stdin.read(1)
    if ch == "\x1b":
        ch += sys.stdin.read(2)
    return ch


def pick_ball(arm, color):
    """실전(load_ball)과 같은 순서로 color 공을 집는다: 공 위 → 그리퍼 열기 → 내려가기 → 닫기 → 들어 올리기"""
    print(f"[jog] 먼저 {color} 공을 집습니다")
    arm.grip(cfg.GRIPPER_OPEN)
    arm.go_pose(f"above_{color}")
    arm.go_pose(color, cfg.SPEED_SLOW)
    arm.grip(cfg.GRIPPER_CLOSE)
    arm.go_pose(f"above_{color}")
    if not arm.holding_ball():
        print("[jog] 경고: 공을 쥐지 못한 것 같습니다. 화면을 보고 공이 없으면 Q 로 끝내고 다시 하세요")


if len(sys.argv) < 2:
    sys.exit("자세 이름을 적어 주세요. 예: python3 arm/arm_control/scripts/jog_pose.py red")
name = sys.argv[1]
# --with-ball red / blue : 그 색 공을 먼저 집고 공을 쥔 채로 다듬는다
with_ball = None
if "--with-ball" in sys.argv:
    i = sys.argv.index("--with-ball")
    if i + 1 >= len(sys.argv) or sys.argv[i + 1] not in cfg.BALL_COLORS:
        sys.exit(f"--with-ball 뒤에 공 색을 적어 주세요: {cfg.BALL_COLORS}. 예: jog_pose.py basket --with-ball red")
    with_ball = sys.argv[i + 1]
signal.signal(signal.SIGTERM, stop_signal)

arm = Arm()
bot = arm.bot
old_tty = termios.tcgetattr(sys.stdin)
gripper_open = False
basket = cfg.BASKET_TARGET
# 바구니 놓는 자세들: basket, basket_red, basket_blue
is_place = name == basket or name in [f"{basket}_{c}" for c in cfg.BALL_COLORS]
try:
    if not arm.has_pose(name) and is_place and name != basket and arm.has_pose(basket):
        # 색별 놓는 자세가 처음이면 basket 자세를 복사해서 거기서부터 다듬는다
        save_pose_raw(bot, name, arm._pose_targets(basket))
        print(f"'{name}' 이 없어서 '{basket}' 자세에서 시작합니다")
    if not arm.has_pose(name):
        sys.exit(f"자세 '{name}' 이 없습니다. 먼저 teach_pose.py / teach_pick.py 로 대략 잡아 주세요")
    if with_ball is not None:
        pick_ball(arm, with_ball)                # 공을 쥔 채로 아래 자세로 간다 (그리퍼는 닫힌 채)
    # 공 자세는 위에서부터 내려간다 (옆에서 들어가며 부딪히지 않게)
    # 바구니는 실전(load_ball)과 같이 '놓는 자세의 수직 위' 를 거쳐 똑바로 내려간다 (쥔 공이 벽에 걸리지 않게)
    if is_place and arm.go_drop_above(NO_SHIFT, place=name):
        pass
    elif arm.has_pose(f"above_{name}"):
        arm.go_pose(f"above_{name}")
    arm.go_pose(name, cfg.SPEED_SLOW)

    target = arm._pose_targets(name)          # 지금 목표 관절값 (1~5)
    print(KEYS_HELP)
    if with_ball is not None:
        print("공을 쥔 채입니다. 공이 바구니 위 알맞은 높이에 오게 맞추고 Enter → 저장한 뒤 그 자리에서 공을 놓아 봅니다")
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
                # 기울기를 지킨 채로는 못 가면 기울기를 조금 풀어서 간다 (멀리 선 자동차까지 닿게 — 2026-11-10)
                new = kin.nudge(target, moves[key] * cfg.JOG_STEP_M, keep_tilt=False)
                if new is not None:
                    print("\n  (팔이 닿는 한계라 그리퍼 기울기를 조금 풀어서 옮깁니다)")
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
            if with_ball is not None and not gripper_open:
                print("  그 자리에서 공을 놓아 봅니다 (바구니에 들어가는지 보세요)")
                arm.grip(cfg.GRIPPER_OPEN)
                gripper_open = True
            break
        elif key in ("q", "Q"):
            print("\n  저장하지 않고 끝냅니다")
            break
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다. 저장하지 않았습니다.")
finally:
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_tty)
    # 공을 쥔 채로 끝내면 (Q, Ctrl+C) 그 자리에서 놓는다 (접힌 자세까지 쥐고 가다 아무 데나 떨어뜨리지 않게)
    if with_ball is not None and not gripper_open:
        try:
            print("공을 쥔 채라 그 자리에서 놓습니다")
            arm.grip(cfg.GRIPPER_OPEN)
        except Exception as e:
            print(f"그리퍼 열기 실패: {e}")
    # 저장한 자세 위로 먼저 올라간 뒤 안전 종료 (공 옆에서 바로 접히며 부딪히지 않게)
    try:
        if is_place:
            arm.go_drop_above(NO_SHIFT, cfg.SPEED_SLOW, place=name)   # 바구니에서는 먼저 똑바로 올라온다 (저장한 자세 기준)
        if arm.has_pose(f"above_{name}"):
            arm.go_pose(f"above_{name}", cfg.SPEED_SLOW)
    except Exception as e:
        print(f"위로 올라가기 실패: {e}")
    arm.shutdown()
