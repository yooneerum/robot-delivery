"""실시간 카메라 화면 + 바구니 찾기 결과를 PC 브라우저로 본다. 팔은 움직이지 않는다 (카메라만 씀).

    python3 arm/arm_control/scripts/live_basket.py

PC 브라우저에서 http://192.168.0.114:8080 을 연다.
    초록 네모·점 = 찾은 바구니와 그 가운데, 흰 십자 = 화면 가운데, 노란 네모 = 집게 때문에 안 보는 곳
    맨 위 글자: BASKET (x,y) color: RED/BLUE/None  또는  BASKET: NOT FOUND
Ctrl+C 로 끝낸다.
주의: 카메라는 한 번에 한 프로그램만 쓸 수 있다. 다른 스크립트(run_load 등)와 같이 돌리지 않는다.
팔을 손으로 옮기며 보고 싶으면 scripts/teach_basket_view.py 를 쓴다 (같은 화면이 나온다).
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from arm_eye import BallEye, annotate_basket  # noqa: E402
from live_view import LiveView  # noqa: E402

eye = BallEye()
view = LiveView()
last_print = 0.0
try:
    while True:
        ok, frame = eye.cap.read()
        if not ok:
            continue
        out, found = annotate_basket(frame)
        view.update(out)
        if time.time() - last_print > 1.0:          # 터미널에는 1초에 한 번만
            print("  [찾음] 가운데 (%.0f, %.0f)" % (found[0], found[1]) if found else "  [못 찾음]")
            last_print = time.time()
except KeyboardInterrupt:
    print("\n끝")
finally:
    view.stop()
    eye.close()
