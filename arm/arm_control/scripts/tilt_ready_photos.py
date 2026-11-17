"""대기 자세에서 손목(4번)을 조금씩 꺾어 가며 카메라 사진을 저장한다 (2026-11-17, 연주 요청 시험).

    python3 arm/arm_control/scripts/tilt_ready_photos.py                 기본: 0 -10 -20 -30 -40 도 (- = 고개 들기)
    python3 arm/arm_control/scripts/tilt_ready_photos.py 0 5 10 15 20    각도를 직접 줄 때 (도)

알고 싶은 것: 대기 자세 고개를 조금 들면, 자동차 바구니 안 반쪽 공이 보이는가?
    보이면 팔이 움직이기 전에 바구니 자리를 계산할 수 있다 (맞추기 시간 줄이기).

준비:
    1. 자동차를 상차 자리(평소 서는 곳)에 세워 둔다. 바구니 안에 반쪽 공을 넣어 둔다
    2. arm-auto 를 끈다 (카메라·팔을 같이 쓸 수 없음): docker stop arm-auto

결과 사진: arm/arm_control/snapshots/tilt_<시각>_<각도>.jpg
    분홍 원 = 찾은 반쪽 공 (색 글자 포함). 못 찾으면 'no ball'.
    - 가 고개를 드는 쪽(차·도로 쪽)이다. + 쪽은 손목 한계 때문에 약 16° 까지만 간다 (2026-11-17 실기).

poses.json(대기 자세)은 바꾸지 않는다. 끝나면 대기 자세로 돌아갔다가 접힌 자세로 안전 종료한다.
"""
import os
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cv2  # noqa: E402

import arm_config as cfg  # noqa: E402
from arm_eye import BallEye, basket_color_in, find_ball_in  # noqa: E402
from arm_motion import Arm  # noqa: E402

OUT = Path(__file__).resolve().parent.parent / "snapshots"
WRIST = 4                                     # 손목을 위아래로 꺾는 관절
TICKS_PER_DEG = 4096 / 360                    # 모터 원시값 1° ≈ 11.4
# 2026-11-17 실기: - 가 고개를 드는 쪽 (차·도로 쪽), + 는 숙이는 쪽이고 + 는 약 16° 가 손목 한계
ANGLES = [float(a) for a in sys.argv[1:]] or [0, -10, -20, -30, -40]
SETTLE_SEC = 0.5                              # 멈춘 뒤 화면 흔들림이 가라앉을 때까지


def save(frame, tag, angle):
    """사진에 찾은 반쪽 공을 그려 저장하고, 찾았는지 출력한다"""
    out = frame.copy()
    ball = find_ball_in(frame)
    if ball is None:
        text = "no ball"
        print(f"  {angle:+5.0f}°: 반쪽 공 안 보임")
    else:
        color = basket_color_in(frame)
        x, y, area = ball
        cv2.circle(out, (int(x), int(y)), 30, (255, 0, 255), 3)
        text = f"ball {color} ({x:.0f},{y:.0f}) area {area:.0f}"
        print(f"  {angle:+5.0f}°: 반쪽 공 보임 → 색 {color}, 화면 ({x:.0f}, {y:.0f}), 넓이 {area:.0f}")
    cv2.putText(out, f"wrist {angle:+.0f} deg  {text}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    OUT.mkdir(exist_ok=True)
    path = OUT / f"tilt_{tag}_{'p' if angle >= 0 else 'm'}{abs(angle):02.0f}.jpg"
    cv2.imwrite(str(path), out)
    os.chmod(path, 0o666)
    return path


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, stop_signal)
eye = BallEye()
arm = Arm(eye=eye)
try:
    arm.go_ready()
    base_targets = arm._pose_targets(cfg.READY_POSE)       # 대기 자세 관절 목표 (원시값)
    tag = time.strftime("%H%M%S")
    print(f"손목({WRIST}번) 대기 자세 값 {base_targets[WRIST]}. 각도별 사진: {ANGLES}")
    for angle in ANGLES:
        targets = dict(base_targets)
        targets[WRIST] = round(base_targets[WRIST] + angle * TICKS_PER_DEG)
        arm._go_targets(targets, cfg.SPEED_SLOW, f"ready 손목 {angle:+.0f}°", precise=False,
                        tolerance=cfg.LOOK_TOLERANCE_DEG)
        time.sleep(SETTLE_SEC)
        frame = eye.frame()
        if frame is None:
            print(f"  {angle:+5.0f}°: 카메라 화면을 읽지 못했습니다")
            continue
        print(f"    사진: {save(frame, tag, angle)}")
    print("끝. 사진을 보고 '공도 보이고, 오른쪽에서 오는 차도 보이는' 각도를 찾아 주세요")
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()                                         # 대기 자세 → 접힌 자세 → 토크 끄기
    eye.close()
