# arm/arm_vision/color_accuracy.py  ← B 담당 (시험 전용, 대회에서는 쓰지 않음)
# [목표 시험] 색 인식 정확도 100% 확인 — 조명 3가지(밝음·어두움·대회장) × 각 20번.
# 대회 때와 똑같이 read_color()(15장 투표 + 애매하면 1초 더 보기)로 판단하고, 정답과 비교해서 센다.
#   - 맞음  : 정답 색으로 판단
#   - 틀림  : 다른 색으로 판단 → 대회에서는 -20점! (사진 저장)
#   - 모름  : 끝내 판단 못 함(None) → 대회에서는 공을 안 집음 (사진 저장)
#
# 사용 예 (로봇팔 Docker 컨테이너 안, arm-auto 등 카메라 쓰는 프로그램은 꺼야 함):
#   python3 color_accuracy.py --expect RED --light bright        ← 빨간 반쪽 공, 밝은 조명, 20번
#   python3 color_accuracy.py --expect BLUE --light dark --n 10  ← 파란 반쪽 공, 어두운 조명, 10번
#   매번 Enter를 누르면 1번 판단한다. 그 사이에 자동차(바구니)를 조금씩 옮겨 놓으면 실제와 더 비슷하다.
#   q + Enter 또는 Ctrl+C로 중간에 끝낼 수 있다 (그때까지 결과는 저장됨).
# 결과 기록: snapshots/color_accuracy.csv 에 한 줄씩 쌓인다 (snapshots/는 git에 안 올라감).

import contextlib
import csv
import io
import os
import sys
import time

import color_config as cfg
from color_detect import BLUE, RED, draw_roi, open_camera, read_color, save_snapshot, skip_warmup

DEFAULT_N = 20          # 기본 반복 횟수 (목표: 조명마다 20번)
FLUSH_FRAMES = 10       # Enter를 기다리는 동안 쌓인 옛날 사진을 버릴 장수 (지금 모습으로 판단하려고)
LOG_NAME = "color_accuracy.csv"


def get_arg(args, name, default=None):
    """명령줄에서 '--name 값'을 꺼낸다."""
    return args[args.index(name) + 1] if name in args else default


def judge_once(cap):
    """대회와 같은 방법으로 1번 판단한다. (최종 색, 걸린 초, 마지막 사진)"""
    for _ in range(FLUSH_FRAMES):
        cap.read()                                    # 기다리는 동안 밀린 사진은 버림
    start = time.time()
    with contextlib.redirect_stdout(io.StringIO()):   # read_color가 장마다 찍는 글자는 숨김 (결과만 보기)
        color = read_color(cap)
    took = time.time() - start
    ok, frame = cap.read()                            # 틀렸을 때 저장할 사진
    return color, took, (frame if ok else None)


def main():
    args = sys.argv[1:]
    expect = (get_arg(args, "--expect") or "").upper()
    if expect not in (RED, BLUE):
        print("사용법: python3 color_accuracy.py --expect RED|BLUE [--light 조명이름] [--n 횟수]")
        return
    light = get_arg(args, "--light", "unknown")       # 기록용 조명 이름 (bright / dark / venue 등)
    n = int(get_arg(args, "--n", DEFAULT_N))

    cap = open_camera()
    if not cap.isOpened():
        print("카메라를 열 수 없음 (arm-auto 등 다른 프로그램이 카메라를 쓰고 있는지 확인)")
        return
    os.makedirs(cfg.SNAPSHOT_DIR, exist_ok=True)
    log_path = os.path.join(cfg.SNAPSHOT_DIR, LOG_NAME)
    new_file = not os.path.exists(log_path)
    counts = {"맞음": 0, "틀림": 0, "모름": 0}
    try:
        skip_warmup(cap)
        print(f"정답 {expect}, 조명 {light}, {n}번 시험. 반쪽 공이 든 바구니를 카메라 앞에 두세요.")
        with open(log_path, "a", newline="", encoding="utf-8") as f:
            log = csv.writer(f)
            if new_file:
                log.writerow(["시각", "조명", "정답", "판단", "결과", "걸린초"])
            for i in range(1, n + 1):
                if input(f"\n[{i}/{n}] 준비되면 Enter (끝내려면 q): ").strip().lower() == "q":
                    break
                color, took, frame = judge_once(cap)
                result = "맞음" if color == expect else ("모름" if color is None else "틀림")
                counts[result] += 1
                mark = {"맞음": "[O]", "틀림": "[X] (대회였으면 -20점!)", "모름": "[?] (공을 안 집음)"}[result]
                print(f"  판단: {color}  → {result} {mark}  ({took:.1f}초)")
                if result != "맞음" and frame is not None:
                    save_snapshot(draw_roi(frame), f"accuracy_{result}_{light}")   # 왜 틀렸는지 나중에 보기
                log.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), light, expect, color, result, f"{took:.2f}"])
                f.flush()                              # 중간에 끊겨도 여기까지는 남게
    except (KeyboardInterrupt, EOFError):
        print("\n중간에 끝냅니다")
    finally:
        cap.release()                                  # 어떤 경우에도 카메라를 놓아준다
    done = sum(counts.values())
    if done:
        print(f"\n===== 결과: 조명 {light}, 정답 {expect} =====")
        print(f"맞음 {counts['맞음']} / 틀림 {counts['틀림']} / 모름 {counts['모름']}  (총 {done}번, 정확도 {counts['맞음'] / done:.0%})")
        print("목표 달성 (100%)" if counts["맞음"] == done else "목표 미달 → 저장된 사진을 보고 color_config 기준을 확인하세요")
        print(f"기록: {log_path}")


if __name__ == "__main__":
    main()
