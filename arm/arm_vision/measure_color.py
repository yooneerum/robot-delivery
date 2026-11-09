# arm/arm_vision/measure_color.py  ← B 담당
# [B+2 조명 대비] 카메라에 보이는 빨강·파랑의 "실제 색 값"을 재서 기록하는 도구.
# 밝은 곳 / 어두운 곳 / 그림자에서 각각 재고, 마지막에 모아서 기준값을 추천받는다.
#
# 사용 예 (바구니 안 반쪽 공을 카메라에 보이게 두고):
#   python measure_color.py --camera bright red    ← 빨간 반쪽 공만 재고 "bright"라는 이름으로 기록
#   python measure_color.py --camera bright blue   ← 파란 반쪽 공만 재기
#   python measure_color.py --camera dark red      ← 어두운 곳 (shadow = 그림자 등 이름은 자유)
#   python measure_color.py --summary              ← 지금까지 기록을 모아 기준값 추천
#   python measure_color.py --clear                ← 기록을 새로 시작 (예전 기록은 백업 파일로 보관)
#   python measure_color.py 사진.jpg               ← 사진 파일로 재기 (기록은 안 함)
#
# 색(red/blue)을 꼭 적는 이유: 안 적으면 화면의 다른 물건(책상·바닥 등)까지 빨강/파랑으로 재서
# 기록에 섞이고, --summary 추천값이 엉뚱하게 넓어진다.
#
# 주의: 측정할 때는 손·피부가 화면에 들어오지 않게 한다 (피부도 빨강 계열로 재질 수 있음).
# 이 도구는 기준값을 "추천"만 한다. color_config.py는 사람이 보고 직접 고친다.

import csv
import os
import sys
import time

import cv2
import numpy as np

import color_config as cfg
from color_detect import BLUE, RED, color_mask, open_camera, save_snapshot, skip_warmup

# 측정할 때는 일부러 넓은 범위로 골라낸다 (지금 기준 밖의 색도 재야 하므로)
WIDE_RANGES = {
    RED: [((0, 60, 40), (25, 255, 255)), ((155, 60, 40), (179, 255, 255))],
    BLUE: [((85, 60, 40), (140, 255, 255))],
}
CURRENT_RANGES = {RED: cfg.RED_RANGES, BLUE: cfg.BLUE_RANGES}
MEASURE_FRAMES = 10     # 몇 장을 모아서 잴지
MIN_BLOB_PX = 300       # 이보다 작은 덩어리는 측정하지 않음 (잡티)
LOG_FILE = os.path.join(os.path.expanduser(cfg.SNAPSHOT_DIR), "measure_log.csv")
LOG_FIELDS = ["time", "label", "color", "pixels", "h5", "h50", "h95",
              "s5", "s50", "s95", "v5", "v50", "v95", "coverage"]


def biggest_blob_pixels(hsv, color):
    """넓은 범위로 그 색의 덩어리들을 찾고, 그중 "가장 진한" 덩어리의 점들 HSV 값을 돌려준다.
    가장 큰 덩어리를 고르면 푸르스름한 바닥처럼 넓고 옅은 배경을 재 버릴 수 있어서,
    색이 가장 진한(S 가운데 값이 가장 큰) 덩어리 = 반쪽 공을 고른다."""
    mask = color_mask(hsv, WIDE_RANGES[color])
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best, best_s = None, -1
    for c in contours:
        if cv2.contourArea(c) < MIN_BLOB_PX:
            continue                                        # 잡티는 건너뜀
        blob = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(blob, [c], -1, 255, -1)            # 덩어리 안쪽을 흰색으로 채움
        blob &= mask                                        # 그중 실제로 그 색인 점만
        px = hsv[blob > 0]                                  # (점 개수 x 3) 배열: H, S, V
        s_mid = np.median(px[:, 1])                         # 이 덩어리의 진하기 가운데 값
        if s_mid > best_s:
            best, best_s = px, s_mid
    return best


def summarize(pixels, color):
    """점들의 HSV 분포(아래 5% / 가운데 / 위 5%)와 지금 기준에 들어가는 비율을 계산한다."""
    h = pixels[:, 0].astype(int)
    if color == RED:
        h = np.where(h >= 155, h - 180, h)                  # 빨강은 179와 0이 이웃이라 음수로 이어 붙임
    p = lambda a: [int(x) for x in np.percentile(a, [5, 50, 95])]
    inside = color_mask(pixels.reshape(-1, 1, 3), CURRENT_RANGES[color])
    return {"pixels": len(pixels), **dict(zip(["h5", "h50", "h95"], p(h))),
            **dict(zip(["s5", "s50", "s95"], p(pixels[:, 1]))),
            **dict(zip(["v5", "v50", "v95"], p(pixels[:, 2]))),
            "coverage": round(cv2.countNonZero(inside) / len(pixels), 3)}


def measure_frames(frames):
    """여러 장에서 색별로 점을 모아 한 번에 잰다."""
    collected = {RED: [], BLUE: []}
    for f in frames:
        hsv = cv2.cvtColor(cv2.GaussianBlur(f, (5, 5), 0), cv2.COLOR_BGR2HSV)
        for color in collected:
            px = biggest_blob_pixels(hsv, color)
            if px is not None:
                collected[color].append(px)
    return {c: (summarize(np.vstack(v), c) if v else None) for c, v in collected.items()}


def print_result(result):
    names = {RED: "빨강", BLUE: "파랑"}
    for color, s in result.items():
        if s is None:
            print(f"{names[color]}: 화면에서 못 찾음")
            continue
        print(f"{names[color]}: 점 {s['pixels']}개 | 색상 H {s['h5']}~{s['h95']} (가운데 {s['h50']})"
              f" | 진하기 S {s['s5']}~{s['s95']} | 밝기 V {s['v5']}~{s['v95']}"
              f" | 지금 기준에 들어가는 비율 {s['coverage']:.0%}")
        if s["coverage"] < 0.9:
            print(f"   [주의] 90%보다 낮아요. 이 조명에서는 지금 기준이 좁을 수 있어요 (--summary로 추천값 확인)")


def append_log(label, result):
    """측정 결과를 snapshots/measure_log.csv 에 한 줄씩 쌓는다."""
    os.makedirs(os.path.dirname(LOG_FILE), exist_ok=True)
    new = not os.path.exists(LOG_FILE)
    with open(LOG_FILE, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=LOG_FIELDS)
        if new:
            w.writeheader()
        for color, s in result.items():
            if s is not None:
                w.writerow({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "label": label,
                            "color": color, **s})
    print(f"기록 저장: {LOG_FILE}")


def run_on_camera(label, only=None):
    """카메라로 MEASURE_FRAMES장을 모아 재고, 결과와 사진을 남긴다.
    only="RED"/"BLUE"면 그 색만 재고 기록한다 (보여 준 반쪽 공 색)."""
    cap = open_camera()
    if not cap.isOpened():
        print("카메라를 열 수 없음")
        return
    try:
        skip_warmup(cap)
        frames = []
        while len(frames) < MEASURE_FRAMES:
            ok, frame = cap.read()
            if ok:
                frames.append(frame)
        save_snapshot(frames[-1], f"measure_{label}")      # 어떤 조명이었는지 사진으로 남김
        result = measure_frames(frames)
        if only is not None:
            result = {only: result[only]}                   # 보여 준 색만 남김 (다른 물건은 무시)
        print(f"[{label}] {MEASURE_FRAMES}장 측정 결과")
        print_result(result)
        append_log(label, result)
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        cap.release()                                       # 어떤 경우에도 카메라를 놓아준다


def run_summary():
    """기록을 모아 조명이 달라도 통하는 기준값을 추천한다."""
    if not os.path.exists(LOG_FILE):
        print("아직 기록이 없어요. 먼저 --camera <이름> 으로 재 주세요.")
        return
    with open(LOG_FILE, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    print(f"기록 {len(rows)}줄 ({LOG_FILE})")
    for color in (RED, BLUE):
        rs = [r for r in rows if r["color"] == color]
        if not rs:
            print(f"{color}: 기록 없음")
            continue
        labels = sorted({r["label"] for r in rs})
        h_lo = min(int(r["h5"]) for r in rs) - 2            # 여유 2
        h_hi = max(int(r["h95"]) for r in rs) + 2
        s_lo = max(min(int(r["s5"]) for r in rs) - 10, 0)   # 여유 10
        v_lo = max(min(int(r["v5"]) for r in rs) - 10, 0)
        worst = min(float(r["coverage"]) for r in rs)
        print(f"\n{color} (조명: {', '.join(labels)})")
        print(f"  지금 기준에 들어가는 비율: 가장 나쁠 때 {worst:.0%}")
        if color == RED:
            low = max(h_lo, -9)                             # 음수는 179 쪽으로 넘어간 부분
            print(f"  추천: RED_RANGES = [((0, {s_lo}, {v_lo}), ({max(h_hi, 0)}, 255, 255)),"
                  f" (({180 + low if low < 0 else 170}, {s_lo}, {v_lo}), (179, 255, 255))]")
        else:
            print(f"  추천: BLUE_RANGES = [(({h_lo}, {s_lo}, {v_lo}), ({h_hi}, 255, 255))]")
        if s_lo < 80:
            print("  [주의] 진하기(S) 최소값이 80보다 낮아요. 피부·나무색이 잡힐 수 있으니 조명을 밝게 하는 게 더 안전해요.")
    print("\n추천값은 참고용이에요. color_config.py에 넣기 전에 다시 시험해 보세요.")


def run_clear():
    """기록을 새로 시작한다. 지우지 않고 measure_log_old_<날짜시간>.csv 로 이름을 바꿔 보관한다."""
    if not os.path.exists(LOG_FILE):
        print("지울 기록이 없어요.")
        return
    backup = LOG_FILE.replace(".csv", f"_old_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    os.rename(LOG_FILE, backup)
    print(f"기록을 새로 시작합니다. 예전 기록은 여기 보관: {backup}")


def run_on_images(paths):
    frames = [f for f in (cv2.imread(p) for p in paths) if f is not None]
    if not frames:
        print("사진을 열 수 없음")
        return
    print_result(measure_frames(frames))


if __name__ == "__main__":
    args = sys.argv[1:]
    colors = {"red": RED, "blue": BLUE}
    if args and args[0] == "--camera":
        label = args[1] if len(args) > 1 else "test"
        only = args[2].lower() if len(args) > 2 else None
        if only is not None and only not in colors:
            print("색은 red 또는 blue 로 적어 주세요. 예) python measure_color.py --camera bright red")
        else:
            if only is None:
                print("[주의] 색(red/blue)을 안 적어서 빨강·파랑을 다 재요. 화면의 다른 물건이 섞일 수 있어요.")
            run_on_camera(label, colors.get(only))
    elif args and args[0] == "--summary":
        run_summary()
    elif args and args[0] == "--clear":
        run_clear()
    elif args:
        run_on_images(args)
    else:
        print("사용법: python measure_color.py --camera <조명이름> <red|blue>  |  --summary  |  --clear  |  사진.jpg")
