"""카메라 보정 티칭: 정확히 놓을(집을) 수 있을 때 대상이 화면 어디 보이는지, 팔을 옮기면 대상이 화면에서
얼마나 움직이는지를 재서 data/camera_targets.json 에 저장한다.

    python3 arm/arm_control/scripts/teach_camera.py basket     (자동차 바구니 — 실전에서 쓰는 것)
    python3 arm/arm_control/scripts/teach_camera.py red        (공 — 지금은 공 자리가 고정이라 안 씀)

먼저 할 것, basket 기준:
    above_basket  카메라에 바구니가 통째로 보이는 자세 (scripts/teach_basket_view.py)
    basket        바구니 정가운데 위, 공을 놓으면 바구니 안으로 떨어지는 높이 (teach_pose.py → jog_pose.py)
주의: 위 자세를 티칭한 뒤 자동차(바구니)를 움직이지 않은 채로 실행한다
      (지금 바구니 자리가 '정답' 자리가 된다).

팔이 그 위에서 조금씩 움직인다 (몸통 약 3.5°, 그리퍼 끝을 수평으로 앞 3cm). 끝나면 안전 종료한다.
"""
import signal
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import arm_config as cfg  # noqa: E402
from arm_eye import BallEye  # noqa: E402
from arm_motion import NO_SHIFT, Arm, save_camera_setting  # noqa: E402
from live_view import LiveView  # noqa: E402

TARGETS = (cfg.BASKET_TARGET,) + tuple(cfg.BALL_COLORS)


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


if len(sys.argv) < 2 or sys.argv[1] not in TARGETS:
    sys.exit(f"대상을 적어 주세요: {TARGETS}. 예: python3 arm/arm_control/scripts/teach_camera.py basket")
target = sys.argv[1]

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

    # 1) 목표 화면 위치: 지금(티칭한 위치)에서 대상이 보이는 곳
    start = eye.find(target)
    if start is None:
        sys.exit(f"카메라에 {target} 이(가) 안 보입니다. above_{target} 를 통째로 보이게 다시 티칭하세요 "
                 f"(바구니는 scripts/check_basket.py 로 사진 확인)")
    print(f"목표 화면 위치: ({start[0]:.0f}, {start[1]:.0f})")

    # 2) 몸통을 조금 돌려 보고 대상이 화면에서 얼마나 움직이는지
    arm.go_shifted(above, (cfg.TEACH_BASE_STEP, 0.0), target, cfg.SPEED_SLOW)
    after_base = eye.find(target)

    # 3) 앞으로 조금 뻗어 보고 대상이 화면에서 얼마나 움직이는지
    arm.go_shifted(above, (0, cfg.TEACH_REACH_STEP), target, cfg.SPEED_SLOW)
    after_reach = eye.find(target)

    arm.go_shifted(above, NO_SHIFT, target, cfg.SPEED_SLOW)   # 원래 자리로

    if after_base is None or after_reach is None:
        sys.exit("팔을 옮겼더니 대상이 화면 밖으로 나갔습니다. above 자세를 더 높게, "
                 "또는 arm_config 의 TEACH_BASE_STEP / TEACH_REACH_STEP 를 줄여 다시 하세요")

    a = (after_base[0] - start[0]) / cfg.TEACH_BASE_STEP     # 몸통 1 → 화면 x 변화
    c = (after_base[1] - start[1]) / cfg.TEACH_BASE_STEP     # 몸통 1 → 화면 y 변화
    b = (after_reach[0] - start[0]) / cfg.TEACH_REACH_STEP   # 뻗기 1 → 화면 x 변화
    d = (after_reach[1] - start[1]) / cfg.TEACH_REACH_STEP   # 뻗기 1 → 화면 y 변화
    print(f"몸통을 {cfg.TEACH_BASE_STEP} 돌리면 ({a * cfg.TEACH_BASE_STEP:+.0f}, {c * cfg.TEACH_BASE_STEP:+.0f}) 픽셀 움직임")
    print(f"앞으로 {cfg.TEACH_REACH_STEP * 100:.0f}cm 뻗으면 ({b * cfg.TEACH_REACH_STEP:+.0f}, {d * cfg.TEACH_REACH_STEP:+.0f}) 픽셀 움직임")

    # 두 움직임이 거의 같은 방향이면 (몸통, 뻗기) 를 구분할 수 없다 (몸통 1 → 픽셀, 뻗기 1m → 픽셀)
    if abs(a * d - b * c) < 1e-3:
        sys.exit("몸통과 뻗기의 화면 움직임을 구분할 수 없습니다. above 자세를 바꿔 다시 하세요")

    save_camera_setting(target, {"target": [round(start[0], 1), round(start[1], 1)],
                                 "jacobian": [[a, b], [c, d]]})
    print(f"저장 완료: {cfg.CAMERA_TARGETS_FILE} ({target})")
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
    eye.close()
    view.stop()
