"""반복 시험: 상차를 여러 번 하고 결과·잰 값을 표(CSV)로 남긴다 (자동차는 사람이 매번 다른 자리에 둔다).

    python3 arm/arm_control/scripts/repeat_test.py            기본 20번 (빨강 10 + 파랑 10 을 섞어서)
    python3 arm/arm_control/scripts/repeat_test.py 6          6번만
    python3 arm/arm_control/scripts/repeat_test.py --view     카메라 화면을 브라우저로 보며

한 번마다
  1) 사람이: 공 받침대에 공을 다시 놓고, 바구니 안 넣은 공을 빼고, 자동차를 조금 다른 자리에 둔다
  2) 사람이: 이번 바구니 안 반쪽 공 색을 r / b 로 적는다 (색을 맞게 읽었는지 비교용)
  3) 팔이: run_load 와 똑같이 자동으로 상차한다 (자동 확인, 최대 3번)
  4) 사람이: 공이 정말 바구니에 들어갔는지 y / n 으로 답한다
→ 끝나면 성공률·평균 시간, 그리고 '자동 확인'이 사람 답과 틀린 횟수를 보여 준다.
  기록 파일: arm/arm_control/logs/repeat_<날짜시간>.csv (git 에 올리지 않는다)
Ctrl+C 를 누르면 그때까지 기록을 저장하고 안전 종료한다.
"""
import csv
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import arm_config as cfg  # noqa: E402
from arm_eye import BallEye  # noqa: E402
from arm_motion import Arm  # noqa: E402

COLOR_KEYS = {"r": "red", "b": "blue"}
LOG_DIR = Path(__file__).resolve().parent.parent / "logs"
COLUMNS = ["번호", "실제색", "읽은색", "색맞음", "시도횟수", "자동판단", "사람답", "자동맞음", "시간초",
           "몸통옮김", "뻗기cm", "그리퍼부하", "집기전넓이", "들어올린뒤넓이",
           "넣기전넓이", "넣은뒤넓이", "넓이증가", "최고온도"]


def stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def ask(question, allowed):
    """allowed 중 하나를 칠 때까지 묻는다"""
    while True:
        answer = input(question).strip().lower()
        if answer in allowed:
            return answer
        print(f"  {' / '.join(allowed)} 중에서 적어 주세요")


def one_trial(arm, eye):
    """run_load.py 와 같은 순서로 한 번 상차한다. 돌려주는 값: (읽은 색, 결과, 시도 횟수, 바구니 옮김)"""
    arm.last = {}           # 지난번 값이 섞이지 않게 비운다
    arm.go_ready()
    shift = arm.locate_basket()
    if shift is None:
        print("결과: 바구니를 찾지 못했습니다 → 공을 집지 않습니다")
        return None, "fail", 0, None
    color = eye.read_basket_color()
    if color is None:
        print("결과: 색을 확실히 알 수 없습니다 → 공을 집지 않습니다")
        arm.go_ready(precise=False)
        return None, "fail", 0, shift
    before, spot = eye.basket_area(color)

    def is_loaded():
        return arm.check_loaded(color, before, spot)

    ok, tries = arm.load_with_retry(color, is_loaded, shift)
    return color, ("success" if ok else "fail"), tries, shift


def print_summary(rows):
    if not rows:
        print("기록이 없습니다")
        return
    print("\n===== 반복 시험 결과 =====")
    for color in cfg.BALL_COLORS:
        mine = [r for r in rows if r["실제색"] == color]
        if not mine:
            continue
        real_ok = sum(r["사람답"] == "y" for r in mine)
        first_ok = sum(r["사람답"] == "y" and r["시도횟수"] == 1 for r in mine)
        times = [r["시간초"] for r in mine]
        print(f"{color}: {len(mine)}번 중 들어감 {real_ok}번 (1차에 {first_ok}번), "
              f"평균 {sum(times) / len(times):.1f}초, 가장 오래 {max(times):.1f}초")
    wrong_color = [r["번호"] for r in rows if r["색맞음"] == "아니오"]
    wrong_auto = [r["번호"] for r in rows if r["자동맞음"] == "아니오"]
    print(f"색을 틀리게 읽음: {len(wrong_color)}번 {wrong_color}  ← 1번이라도 있으면 -20 위험")
    print(f"자동 판단이 사람 답과 다름: {len(wrong_auto)}번 {wrong_auto}")

    # 들어감 기준(LOADED_MIN_GAIN_PX) 맞추기 참고: 사람이 '들어감'이라 한 때와 아닐 때의 넓이 증가
    yes = [r["넓이증가"] for r in rows if r["사람답"] == "y" and r["넓이증가"] != ""]
    no = [r["넓이증가"] for r in rows if r["사람답"] == "n" and r["넓이증가"] != ""]
    print(f"넓이 증가 (지금 기준 +{cfg.LOADED_MIN_GAIN_PX}): "
          f"들어갔을 때 가장 작은 값 {min(yes) if yes else '-'}, "
          f"안 들어갔을 때 가장 큰 값 {max(no) if no else '-'}")
    print("  → 기준은 이 두 값 사이(가운데쯤)면 좋습니다")


signal.signal(signal.SIGTERM, stop_signal)
numbers = [a for a in sys.argv[1:] if a.isdigit()]
total = int(numbers[0]) if numbers else 20

view = None
if "--view" in sys.argv:
    from live_view import LiveView
    view = LiveView()
eye = BallEye(view=view)
arm = Arm(eye=eye)

LOG_DIR.mkdir(exist_ok=True)
log_path = LOG_DIR / time.strftime("repeat_%m%d_%H%M%S.csv")
rows = []
try:
    with open(log_path, "w", newline="", encoding="utf-8-sig") as f:   # utf-8-sig: 엑셀에서 한글이 안 깨짐
        writer = csv.DictWriter(f, fieldnames=COLUMNS)
        writer.writeheader()
        for n in range(1, total + 1):
            print(f"\n===== {n} / {total} 번째 =====")
            # 빨강·파랑을 번갈아 권한다 (반반 섞이도록). 실제 색은 사람이 적는다
            suggest = cfg.BALL_COLORS[(n - 1) % len(cfg.BALL_COLORS)]
            print(f"준비: 공 받침대에 공 다시 놓기, 바구니에 넣은 공 빼기, 자동차를 조금 다른 자리에 두기 "
                  f"(이번에는 바구니에 {suggest} 반쪽 공 추천)")
            real = COLOR_KEYS[ask("바구니 안 반쪽 공 색은? (r=빨강 / b=파랑): ", ["r", "b"])]

            t0 = time.time()
            read, result, tries, shift = one_trial(arm, eye)
            seconds = round(time.time() - t0, 1)
            arm.check_temps(f"{n}번째 뒤")    # A+4 모터 온도 (시간 잰 뒤에 읽는다)
            if tries == 0:
                human = "n"     # 공을 집지도 않았으면 물을 필요가 없다
            else:
                human = ask("공이 정말 바구니에 들어갔나요? (y/n): ", ["y", "n"])

            last = arm.last
            row = {
                "번호": n, "실제색": real, "읽은색": read or "모름",
                # 모름(안 집음)은 틀린 공을 넣지 않았으니 '틀림'은 아니다
                "색맞음": "모름" if read is None else ("예" if read == real else "아니오"),
                "시도횟수": tries, "자동판단": result, "사람답": human,
                "자동맞음": "예" if (result == "success") == (human == "y") else "아니오",
                "시간초": seconds,
                "몸통옮김": "" if shift is None else round(shift[0]),
                "뻗기cm": "" if shift is None else round(shift[1] * 100, 1),
                "그리퍼부하": last.get("grip_load", ""),
                "집기전넓이": last.get("grip_seen_before", ""),
                "들어올린뒤넓이": last.get("grip_seen_after", ""),
                "넣기전넓이": last.get("loaded_before", ""),
                "넣은뒤넓이": last.get("loaded_after", ""),
                "넓이증가": last.get("loaded_gain", ""),
                "최고온도": last.get("temp_max", ""),
            }
            rows.append(row)
            writer.writerow(row)
            f.flush()   # 중간에 꺼져도 그때까지 기록이 남게
            print(f"기록: {seconds}초, {tries}번 시도, 자동 {result} / 사람 {human}")
except KeyboardInterrupt:
    print("\n종료 신호를 받았습니다")
finally:
    arm.shutdown()
    eye.close()
    print_summary(rows)
    print(f"기록 파일: {log_path}")
