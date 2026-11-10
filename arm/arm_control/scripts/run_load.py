"""상차 전체 시험 (자동): 바구니를 찾고 → 바구니 안 반쪽 공 색을 보고 → 같은 색 공을 집어 넣고 → 들어갔는지 확인.

    python3 arm/arm_control/scripts/run_load.py                 완전 자동 (사람이 답할 것 없음)
    python3 arm/arm_control/scripts/run_load.py --check-color   색을 인식한 뒤 맞는지 y/n 으로 물어봄 (시험용)
    python3 arm/arm_control/scripts/run_load.py --view          카메라 화면을 브라우저로 보며 (시험용)

자동차 통신(정지 요청·결과 전송, B 담당)은 아직 연결하지 않았다. 자동차는 미리 상차 위치에 세워 둔다.

순서
  1) 대기 자세 → 빈 손으로 바구니 위에 가서 카메라로 바구니를 맞춘다
  2) 그 자리에서 바구니 안 반쪽 공 색을 본다 (15장 중 12장 이상 같은 색이어야 확정)
     → 확실하지 않으면 공을 집지 않는다 (틀린 공이면 -20)
     → 넣기 전 바구니 안 공 둘레(고정 네모)의 그 색 넓이도 재 둔다
  3) 같은 색 공을 집어 바구니에 넣는다 (들어 올린 뒤 부하·카메라로 쥐었는지 확인)
  4) 다시 바구니 위 같은 네모에서 그 색 넓이를 재서, 확 늘었으면 '들어감'. 아니면 다시 (최대 3번)
Ctrl+C (또는 docker stop) 를 누르면 안전 종료한다.
"""
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from arm_eye import BallEye  # noqa: E402
from arm_motion import Arm  # noqa: E402

CHECK_COLOR = "--check-color" in sys.argv


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, stop_signal)

# --view 를 붙이면 시험하는 동안 브라우저(http://192.168.0.114:8080)로 카메라 화면을 볼 수 있다 (대회 때는 안 씀)
view = None
if "--view" in sys.argv:
    from live_view import LiveView
    view = LiveView()
eye = BallEye(view=view)
arm = Arm(eye=eye)
result = "fail"
try:
    arm.go_ready()

    # 시간 재기: 대기 자세에서 출발 → 바구니 찾기 → 색 → 싣기 → 확인 끝까지 (목표 1분 이내)
    t0 = time.time()

    def lap(what):
        print(f"⏱ {time.time() - t0:5.1f}초  {what}", flush=True)

    # 1) 바구니 찾기
    basket_shift = arm.locate_basket()
    lap("바구니 찾기·맞추기 끝")
    if basket_shift is None:
        print("결과: 바구니를 찾지 못했습니다 → 공을 집지 않습니다")
    else:
        # 2) 바구니 안 공 색 보기 (바구니를 맞춘 그 자리에서)
        color = eye.read_basket_color()
        lap(f"색 읽기 끝 ({color})")
        if color is not None and CHECK_COLOR:
            if input(f"인식한 색: {color}. 맞나요? (y/n) ").strip().lower() != "y":
                print("색이 틀렸다고 답해서 공을 집지 않습니다 (색 기준값을 다시 맞춰야 함)")
                color = None

        if color is None:
            print("결과: 색을 확실히 알 수 없습니다 → 틀린 공을 넣지 않도록 집지 않습니다")
        else:
            # 넣기 전 바구니 안 그 색 넓이 + 그 자리(spot). 넣은 뒤에도 같은 자리를 잰다
            before, spot = eye.basket_area(color)
            print(f"바구니 공 색: {color} → {color} 공을 집습니다 (넣기 전 바구니 안 {color} 넓이 {before})")

            # 3)~4) 같은 색 공 싣기 + 자동 확인 (찾아 둔 바구니 위치를 그대로 씀)
            def is_loaded():
                return arm.check_loaded(color, before, spot)

            ok, tries = arm.load_with_retry(color, is_loaded, basket_shift)
            result = "success" if ok else "fail"
            lap(f"공 싣기·확인 끝 ({tries}번 시도, {result})  ← 전체 상차 시간")
    print(f"자동차에 보낼 값: \"{result}\"")
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
    eye.close()
