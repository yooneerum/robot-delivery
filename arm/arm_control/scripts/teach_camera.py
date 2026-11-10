"""카메라 보정 티칭: 정확히 놓을(집을) 수 있을 때 대상이 화면 어디 보이는지, 팔을 옮기면 대상이 화면에서
얼마나 움직이는지를 재서 data/camera_targets.json 에 저장한다.

    python3 arm/arm_control/scripts/teach_camera.py basket     (자동차 바구니 — 실전에서 쓰는 것)
    python3 arm/arm_control/scripts/teach_camera.py red        (공 — 지금은 공 자리가 고정이라 안 씀)
    python3 arm/arm_control/scripts/teach_camera.py basket --rate-only
                     (목표 화면 위치는 그대로 두고 '움직이면 화면에서 얼마나 움직이는지' 비율만 다시 잰다.
                      자동차가 티칭 위치에서 옮겨져 있어도 된다 — 바구니만 화면에 보이면 됨)
    python3 arm/arm_control/scripts/teach_camera.py basket --no-center
                     (아래 '스스로 가운데로' 를 하지 않고 지금 above_basket 그대로 잰다 — 예전 방식)

먼저 할 것, basket 기준:
    basket   공을 놓으면 바구니 가운데로 떨어지는 자세 (jog_pose.py basket --with-ball red)
주의: basket 을 다듬은 뒤 자동차(바구니)를 움직이지 않은 채로 실행한다
      (지금 바구니 자리가 '정답' 자리가 된다).

바구니는 '스스로 가운데로' 를 먼저 한다 (2026-11-10):
    above_basket 에서 바구니가 화면 구석에 보이거나 안 보여도, 팔을 옮겨 바구니가 화면 가운데에 오게 한 뒤
    그 자세를 새 above_basket 으로 저장한다 → 바구니 보는 자세를 손으로 다시 잡을 필요가 없다.
    (예전에는 바구니가 구석(58, 130)에 보이면 재는 도중 화면 밖으로 나가 보정이 실패했다)
    원래 자세 파일은 data/poses.json.bak_cam_<시각> 으로 남긴다.

팔이 그 위에서 양쪽으로 조금씩 움직인다 (몸통 ±약 9°, 그리퍼 끝을 수평으로 앞뒤 ±4cm). 끝나면 안전 종료한다.
"""
import shutil
import signal
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import arm_config as cfg  # noqa: E402
from arm_eye import BallEye  # noqa: E402
from arm_motion import NO_SHIFT, Arm, load_camera_setting, save_camera_setting, save_pose_raw  # noqa: E402
from live_view import LiveView  # noqa: E402
from soarm import robot as soarm_robot  # noqa: E402

TARGETS = (cfg.BASKET_TARGET,) + tuple(cfg.BALL_COLORS)
SCREEN_CENTER = (320.0, 240.0)    # 화면 640x480 의 가운데
CENTER_OK_PX = 40                 # 가운데에서 이만큼 안이면 충분 (보정은 그 자리 기준으로 잰다)
CENTER_TRIES = 8
# 예전 보정값이 없을 때 쓰는 대략의 비율 (2026-11-10 실측: 몸통 100 → (-107, -25)px, 뻗기 4cm → (+25, +142)px)
DEFAULT_JACOBIAN = [[-1.07, 625.0], [-0.25, 3550.0]]


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def find_anywhere(arm, eye, above, target):
    """지금 자리에서 안 보이면 바구니 둘러보기와 같은 자리들을 돌며 찾는다. 돌려주는 값: (옮김, 화면 위치) 또는 (None, None)"""
    spots = [(b, r) for r in cfg.BASKET_SEARCH_REACH for b in cfg.BASKET_SEARCH_BASE]
    for shift in spots:
        if shift != NO_SHIFT:
            arm.go_shifted(above, shift, target, precise=False, tolerance=cfg.LOOK_TOLERANCE_DEG)
        seen = eye.find(target)
        if seen is not None:
            return np.array(shift, dtype=float), np.array(seen, dtype=float)
    return None, None


def center_view(arm, eye, above, target, jacobian):
    """팔을 옮겨 target 이 화면 가운데 근처에 오게 한다. 돌려주는 값: 그때의 옮김 (몸통, 뻗기) 또는 None"""
    shift, seen = find_anywhere(arm, eye, above, target)
    if shift is None:
        return None
    J = np.array(jacobian, dtype=float)
    goal = np.array(SCREEN_CENTER)
    for step in range(1, CENTER_TRIES + 1):
        err = seen - goal
        print(f"  가운데로 {step}: 화면 위치 ({seen[0]:.0f}, {seen[1]:.0f}), 가운데에서 ({err[0]:+.0f}, {err[1]:+.0f})")
        if np.abs(err).max() <= CENTER_OK_PX:
            return shift
        move = -0.8 * np.linalg.solve(J, err)            # 이만큼 옮기면 가운데로 온다 (조금 덜 옮겨 지나치지 않게)
        shift = shift + move
        shift[0] = float(np.clip(shift[0], -cfg.MAX_BASE_CORRECTION, cfg.MAX_BASE_CORRECTION))
        shift[1] = float(np.clip(shift[1], -cfg.MAX_REACH_CORRECTION, cfg.MAX_REACH_CORRECTION))
        arm.go_shifted(above, (shift[0], shift[1]), target, cfg.CENTER_SPEED, precise=False,
                       tolerance=cfg.LOOK_TOLERANCE_DEG)
        now = eye.find(target)
        if now is None:
            print("  가운데로 옮기다 화면에서 놓쳤습니다")
            return None
        seen = np.array(now, dtype=float)
    print(f"  {CENTER_TRIES}번 옮겨도 가운데 {CENTER_OK_PX}px 안에 못 들어왔지만, 지금 자리로 잽니다")
    return shift


if len(sys.argv) < 2 or sys.argv[1] not in TARGETS:
    sys.exit(f"대상을 적어 주세요: {TARGETS}. 예: python3 arm/arm_control/scripts/teach_camera.py basket")
target = sys.argv[1]
RATE_ONLY = "--rate-only" in sys.argv
AUTO_CENTER = target == cfg.BASKET_TARGET and not RATE_ONLY and "--no-center" not in sys.argv

signal.signal(signal.SIGTERM, stop_signal)

view = LiveView()           # 보정하는 동안 브라우저(http://192.168.0.114:8080)로 화면을 볼 수 있다
eye = BallEye(view=view)
arm = Arm(eye=eye)
try:
    for name in (target, f"above_{target}"):
        if not arm.has_pose(name):
            sys.exit(f"자세 '{name}' 이 없습니다. 먼저 teach_pose.py {name}")

    above = f"above_{target}"
    arm.go_pose(above)
    arm.grip(cfg.GRIPPER_OPEN)           # 실전과 같이 그리퍼를 연 상태로 본다
    old = load_camera_setting(target)

    # 0) (바구니) 스스로 가운데로: 바구니가 화면 가운데에 오는 자리를 찾아 새 above_basket 으로 저장
    if AUTO_CENTER:
        print("바구니가 화면 가운데에 오도록 팔을 옮깁니다 (보는 자세를 손으로 다시 잡지 않아도 됨)")
        shift = center_view(arm, eye, above, target, old["jacobian"] if old else DEFAULT_JACOBIAN)
        if shift is None:
            sys.exit("바구니를 찾지 못했습니다. 바구니 안에 반쪽 공이 있는지, 자동차가 팔이 닿는 곳에 있는지 확인하세요")
        if abs(shift[0]) > 1 or abs(shift[1]) > 0.002:
            new_above = arm.shifted_targets(above, (shift[0], shift[1]), target)
            backup = Path(soarm_robot.POSES_FILE).with_name(f"poses.json.bak_cam_{time.strftime('%H%M%S')}")
            shutil.copy(soarm_robot.POSES_FILE, backup)
            save_pose_raw(arm.bot, above, new_above)
            print(f"새 {above} 저장 (몸통 {shift[0]:+.0f}, 뻗기 {shift[1] * 100:+.1f}cm 옮긴 자리). 예전 자세 백업: {backup.name}")

    def look(shift):
        """실전(바구니 찾기·맞추기)과 똑같은 방식으로 보는 자리에 간다: 처짐 보정 없이, 1° 안까지 기다림.
        (처짐 보정을 하고 재면 같은 자세에서도 바구니가 화면에서 약 60px(2cm) 다르게 보여
         실전과 기준이 어긋났다 — 2026-11-10 기록: 238 → 298)"""
        arm.go_shifted(above, shift, target, cfg.SPEED_SLOW, precise=False, tolerance=cfg.LOOK_TOLERANCE_DEG)

    look(NO_SHIFT)

    # 1) 목표 화면 위치: 지금(티칭한 위치)에서 대상이 보이는 곳
    #    --rate-only 면 목표는 예전 값을 그대로 두고 비율만 다시 잰다 (자동차가 티칭 위치에서 옮겨졌을 때)
    if RATE_ONLY and old is None:
        sys.exit("--rate-only 는 예전 보정값이 있어야 합니다. 먼저 옵션 없이 한 번 하세요")
    center = eye.find(target)
    if center is None:
        sys.exit(f"카메라에 {target} 이(가) 안 보입니다. above_{target} 를 통째로 보이게 다시 티칭하세요 "
                 f"(바구니는 scripts/check_basket.py 로 사진 확인)")
    goal = old["target"] if RATE_ONLY else [round(center[0], 1), round(center[1], 1)]
    how = {"box": " [상자 가운데]", "ball": " [공 가운데 — 상자를 못 찾음]"}.get(eye.last_found_by, "")
    print(f"목표 화면 위치: ({goal[0]:.0f}, {goal[1]:.0f})" + ("  (예전 값 그대로)" if RATE_ONLY else how))

    def measure(shift_plus, shift_minus):
        """양쪽(+, -)으로 옮겨 보고 화면 위치 차이를 잰다 (한쪽만 조금 옮기면 모터 유격 때문에 작게 재진다)"""
        look(shift_plus)
        plus = eye.find(target)
        look(shift_minus)
        minus = eye.find(target)
        if plus is None or minus is None:
            sys.exit("팔을 옮겼더니 대상이 화면 밖으로 나갔습니다. above 자세를 더 높게, "
                     "또는 arm_config 의 TEACH_BASE_STEP / TEACH_REACH_STEP 를 줄여 다시 하세요")
        return plus[0] - minus[0], plus[1] - minus[1]

    # 2) 몸통을 ±TEACH_BASE_STEP 돌려 보고, 3) 그리퍼 끝을 ±TEACH_REACH_STEP 뻗어 본다
    base_dx, base_dy = measure((cfg.TEACH_BASE_STEP, 0.0), (-cfg.TEACH_BASE_STEP, 0.0))
    reach_dx, reach_dy = measure((0, cfg.TEACH_REACH_STEP), (0, -cfg.TEACH_REACH_STEP))
    look(NO_SHIFT)                                            # 원래 자리로

    a = base_dx / (2 * cfg.TEACH_BASE_STEP)        # 몸통 1 → 화면 x 변화
    c = base_dy / (2 * cfg.TEACH_BASE_STEP)        # 몸통 1 → 화면 y 변화
    b = reach_dx / (2 * cfg.TEACH_REACH_STEP)      # 뻗기 1m → 화면 x 변화
    d = reach_dy / (2 * cfg.TEACH_REACH_STEP)      # 뻗기 1m → 화면 y 변화
    print(f"몸통을 {cfg.TEACH_BASE_STEP} 돌리면 ({a * cfg.TEACH_BASE_STEP:+.0f}, {c * cfg.TEACH_BASE_STEP:+.0f}) 픽셀 움직임")
    print(f"앞으로 {cfg.TEACH_REACH_STEP * 100:.0f}cm 뻗으면 ({b * cfg.TEACH_REACH_STEP:+.0f}, {d * cfg.TEACH_REACH_STEP:+.0f}) 픽셀 움직임")
    if old is not None:
        print(f"(예전 비율: {[[round(v, 2) for v in row] for row in old['jacobian']]})")

    # 두 움직임이 거의 같은 방향이면 (몸통, 뻗기) 를 구분할 수 없다 (몸통 1 → 픽셀, 뻗기 1m → 픽셀)
    if abs(a * d - b * c) < 1e-3:
        sys.exit("몸통과 뻗기의 화면 움직임을 구분할 수 없습니다. above 자세를 바꿔 다시 하세요")

    # jacobian_ref: 맞추기가 비율을 고쳐 저장할 때 너무 달라지지 않았는지 비교하는 기준 (teach 때 잰 값)
    save_camera_setting(target, {"target": goal, "jacobian": [[a, b], [c, d]], "jacobian_ref": [[a, b], [c, d]]})
    print(f"저장 완료: {cfg.CAMERA_TARGETS_FILE} ({target})")
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
    eye.close()
    view.stop()
