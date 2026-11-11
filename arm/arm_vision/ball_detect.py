# arm/arm_vision/ball_detect.py  ← B 담당
# 받침대 위의 빨간 공·파란 공이 화면 어디에 있는지 찾는 코드.
# ※ 대회에서 쓴다: A(연주님)의 arm_control/arm_eye.py 가 detect_balls() 를 가져다
#   집을 공(빨강/파랑)의 화면 위치를 찾는다 (_locate). 고치면 A의 공 집기에 영향이 있으니 알리고 고친다.
#   (2026-11-09 처음 결정은 "공 위치 고정, 이 파일은 시험용"이었으나, 이후 A가 카메라로 공을 찾게 바뀜)
#
# 사용 예:
#   python ball_detect.py 사진.jpg        ← 사진 파일로 시험
#   python ball_detect.py --camera        ← 설정 파일의 카메라 주소로 시험 (Ctrl+C로 종료)
#   python ball_detect.py --camera 0      ← 카메라 번호를 직접 정해서 시험
#   python ball_detect.py --camera --save ← 찾은 공을 표시한 사진 저장: 첫 장 + Ctrl+C 누른 순간 (arm/arm_vision/snapshots/)

import sys
import time

import cv2

import color_config as cfg
from color_detect import (BLUE, RED, color_mask, open_camera,  # 색 인식 쪽 함수를 같이 쓴다
                          save_snapshot, skip_warmup)


def find_ball(hsv, ranges):
    """한 가지 색의 공을 찾아 (x, y, 반지름)을 돌려준다. 못 찾으면 None."""
    mask = color_mask(hsv, ranges)                          # 그 색인 점만 흰색으로
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,            # 작은 잡티를 지움
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,  # 흰 덩어리들의 테두리를 찾음
                                   cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in contours:
        (x, y), r = cv2.minEnclosingCircle(c)                # 덩어리를 감싸는 가장 작은 원
        if not (cfg.BALL_MIN_RADIUS_PX <= r <= cfg.BALL_MAX_RADIUS_PX):
            continue                                         # 너무 작거나 크면 공이 아님
        fill = cv2.contourArea(c) / (3.14159 * r * r)        # 원 안을 얼마나 채우는지
        if fill < cfg.BALL_MIN_FILL:
            continue                                         # 동그랗지 않으면(예: 포스트잇) 제외
        if best is None or r > best[2]:
            best = (int(x), int(y), int(r))                  # 여러 개면 가장 큰 것
    return best


def detect_balls(frame):
    """사진 한 장에서 빨간 공과 파란 공 위치를 찾는다.
    결과 예: {"RED": (120, 200, 15), "BLUE": None}  ← 좌표는 원래 사진 기준"""
    h, w = frame.shape[:2]
    left, top, right, bottom = cfg.BALL_ROI
    x0, y0 = int(left * w), int(top * h)                     # 잘라낸 영역의 왼쪽 위 좌표
    roi = frame[y0:int(bottom * h), x0:int(right * w)]
    hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)

    result = {}
    for color, ranges in ((RED, cfg.RED_RANGES), (BLUE, cfg.BLUE_RANGES)):
        ball = find_ball(hsv, ranges)
        # 잘라낸 영역 기준 좌표를 원래 사진 기준으로 되돌림
        result[color] = None if ball is None else (ball[0] + x0, ball[1] + y0, ball[2])
    return result


def draw_balls(frame, result):
    """찾은 공에 동그라미와 이름을 그리고, 공을 찾는 영역(BALL_ROI)을 노란 네모로 그린 복사본."""
    out = frame.copy()                                       # 원본은 건드리지 않음
    h, w = out.shape[:2]
    left, top, right, bottom = cfg.BALL_ROI
    cv2.rectangle(out, (int(left * w), int(top * h)),
                  (int(right * w) - 1, int(bottom * h) - 1), (0, 255, 255), 2)
    for color, ball in result.items():
        if ball is None:
            continue                                         # 못 찾은 공은 안 그림
        x, y, r = ball
        cv2.circle(out, (x, y), r, (0, 255, 0), 2)           # 초록 동그라미
        cv2.putText(out, color, (max(x - r, 0), max(y - r - 5, 15)),  # 공 위에 RED / BLUE 글자 (화면 밖으로 안 나가게)
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return out


def run_on_images(paths):
    """사진 파일들로 시험한다."""
    for path in paths:
        frame = cv2.imread(path)
        if frame is None:
            print(f"{path}: 사진을 열 수 없음")
            continue
        print(f"{path}: {detect_balls(frame)}")


def run_on_camera(source=None, save=False):
    """카메라로 계속 공 위치를 출력한다. Ctrl+C로 안전하게 끝난다.
    save=True면 첫 장과 마지막 장(Ctrl+C 누른 순간)을 찾은 공 표시와 함께 저장한다."""
    cap = open_camera(source)                                # 이름 주소 → 없으면 번호로 연다
    if not cap.isOpened():
        print("카메라를 열 수 없음")
        return
    first_saved = False
    last = None                                              # 가장 최근 (사진, 결과)
    next_print = 0.0                                         # 다음에 글자로 보여 줄 시각
    try:
        skip_warmup(cap)                                     # 처음 몇 장은 버림
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            result = detect_balls(frame)
            last = (frame, result)
            if save and not first_saved:                     # 첫 장 저장
                save_snapshot(draw_balls(frame, result), "ball_first")
                first_saved = True
            now = time.time()
            if now >= next_print:                            # 너무 빨리 올라가지 않게 일정 간격으로만 출력
                print(result)
                next_print = now + cfg.PRINT_INTERVAL_SEC
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
        if save and last is not None:                        # 멈춘 순간의 화면도 저장
            save_snapshot(draw_balls(*last), "ball_last")
    finally:
        cap.release()                                        # 어떤 경우에도 카메라를 놓아준다


if __name__ == "__main__":
    args = sys.argv[1:]
    save = "--save" in args                                  # --save가 있으면 사진 저장
    args = [a for a in args if a != "--save"]
    if args and args[0] == "--camera":
        # "--camera"만 쓰면 설정 파일의 주소, "--camera 0"처럼 쓰면 그 번호
        run_on_camera(int(args[1]) if len(args) > 1 else None, save)
    elif args:
        run_on_images(args)
    else:
        print("사용법: python ball_detect.py 사진.jpg ...  또는  python ball_detect.py --camera [번호] [--save]")
