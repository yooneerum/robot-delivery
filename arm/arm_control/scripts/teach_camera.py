"""카메라 보정 티칭: 공을 정확히 집을 수 있을 때 공이 화면 어디 보이는지, 팔을 옮기면 공이 화면에서
얼마나 움직이는지를 재서 data/camera_targets.json 에 저장한다.

    python3 arm/arm_control/scripts/teach_camera.py red
    python3 arm/arm_control/scripts/teach_camera.py blue

먼저 할 것 (scripts/teach_pose.py):
    <색>        공을 감싸는 높이 (집게를 벌려 공 양옆에)
    above_<색>  <색> 에서 팔만 수직으로 3~5cm 올린 자세. 카메라에 공이 통째로 보여야 함
    far_<색>    above_<색> 에서 팔만 앞으로 약 5cm 뻗은 자세 (높이는 그대로)
주의: 위 자세를 티칭한 뒤 공을 움직이지 않은 채로 실행한다 (지금 공 자리가 '정답' 자리가 된다).

팔이 공 위에서 조금씩 움직인다 (몸통 약 3.5°, 앞으로 약 3cm). 끝나면 안전 종료한다.
"""
import signal
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import arm_config as cfg  # noqa: E402
from arm_eye import BallEye  # noqa: E402
from arm_motion import NO_SHIFT, Arm, save_camera_setting  # noqa: E402


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


if len(sys.argv) < 2 or sys.argv[1] not in cfg.BALL_COLORS:
    sys.exit(f"공 색을 적어 주세요: {cfg.BALL_COLORS}. 예: python3 arm/arm_control/scripts/teach_camera.py red")
color = sys.argv[1]

signal.signal(signal.SIGTERM, stop_signal)

eye = BallEye()
arm = Arm(eye=eye)
try:
    for name in (color, f"above_{color}", f"far_{color}"):
        if not arm.has_pose(name):
            sys.exit(f"자세 '{name}' 이 없습니다. 먼저 teach_pose.py {name}")

    above = f"above_{color}"
    arm.go_pose(above)
    arm.grip(cfg.GRIPPER_OPEN)           # 실전과 같이 그리퍼를 연 상태로 본다

    # 1) 목표 화면 위치: 지금(티칭한 위치)에서 공이 보이는 곳
    start = eye.find(color)
    if start is None:
        sys.exit(f"카메라에 {color} 공이 안 보입니다. above_{color} 를 공이 통째로 보이게 다시 티칭하세요")
    print(f"목표 화면 위치: ({start[0]:.0f}, {start[1]:.0f})")

    # 2) 몸통을 조금 돌려 보고 공이 화면에서 얼마나 움직이는지
    arm.go_shifted(above, (cfg.TEACH_BASE_STEP, 0.0), color, cfg.SPEED_SLOW)
    after_base = eye.find(color)

    # 3) 앞으로 조금 뻗어 보고 공이 화면에서 얼마나 움직이는지
    arm.go_shifted(above, (0, cfg.TEACH_REACH_STEP), color, cfg.SPEED_SLOW)
    after_reach = eye.find(color)

    arm.go_shifted(above, NO_SHIFT, color, cfg.SPEED_SLOW)   # 원래 자리로

    if after_base is None or after_reach is None:
        sys.exit("팔을 옮겼더니 공이 화면 밖으로 나갔습니다. above 자세를 더 높게, "
                 "또는 arm_config 의 TEACH_BASE_STEP / TEACH_REACH_STEP 를 줄여 다시 하세요")

    a = (after_base[0] - start[0]) / cfg.TEACH_BASE_STEP     # 몸통 1 → 화면 x 변화
    c = (after_base[1] - start[1]) / cfg.TEACH_BASE_STEP     # 몸통 1 → 화면 y 변화
    b = (after_reach[0] - start[0]) / cfg.TEACH_REACH_STEP   # 뻗기 1 → 화면 x 변화
    d = (after_reach[1] - start[1]) / cfg.TEACH_REACH_STEP   # 뻗기 1 → 화면 y 변화
    print(f"몸통을 {cfg.TEACH_BASE_STEP} 돌리면 공이 ({a * cfg.TEACH_BASE_STEP:+.0f}, {c * cfg.TEACH_BASE_STEP:+.0f}) 픽셀 움직임")
    print(f"뻗기를 {cfg.TEACH_REACH_STEP} 하면 공이 ({b * cfg.TEACH_REACH_STEP:+.0f}, {d * cfg.TEACH_REACH_STEP:+.0f}) 픽셀 움직임")

    # 두 움직임이 거의 같은 방향이면 (몸통, 뻗기) 를 구분할 수 없다
    if abs(a * d - b * c) < 1e-6:
        sys.exit("몸통과 뻗기의 화면 움직임을 구분할 수 없습니다. far 자세를 다시 티칭하세요")

    save_camera_setting(color, {"target": [round(start[0], 1), round(start[1], 1)],
                                "jacobian": [[a, b], [c, d]]})
    print(f"저장 완료: {cfg.CAMERA_TARGETS_FILE} ({color})")
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
    eye.close()
