# arm/arm_vision/traffic_light_check.py  ← B 담당 (D 돕기용 보조 도구)
# 신호등의 "켜진 불빛"이 빨강·노랑·초록 중 무엇인지 AI 없이 색깔·밝기로만 확인하는 도구.
# 관련 규정: 주행 9 (신호등 인식 → 멈춘 뒤 신호에 맞게 주행, -10)
#
# 왜 만드나: D의 yolo_bridge_node(AI)가 표지판 모서리의 빨간 표시를 신호등 red로 잘못 본 적이 있다 (11-09).
#   인쇄된 빨간 표시는 "스스로 빛나지 않아서" 밝기가 낮다. 켜진 신호등 불빛은 아주 밝고 동그랗다.
#   → "밝고 + 진하고 + 동그란" 덩어리만 불빛으로 인정한다.
#
# 이 파일은 D의 코드(car/car_vision/)를 고치지 않는다. 혼자 돌려 보는 시험 도구이고,
# 쓸 만하면 D가 check_light() 함수를 가져다 AI 결과를 한 번 더 확인하는 데 쓸 수 있다.
# ROS 없이 OpenCV만 쓴다 (다른 파일을 import 하지 않아서 그대로 복사해 가도 된다).
#
# 사용 예:
#   python traffic_light_check.py 사진1.jpg 사진2.jpg         ← 사진 파일로 시험
#   python traffic_light_check.py captures/                    ← 폴더 안 사진 전부
#   python traffic_light_check.py 영상.mp4                      ← 영상으로 시험 (여러 장 투표)
#   python traffic_light_check.py --camera 0                   ← 카메라 번호로 시험 (Ctrl+C로 종료)
#   python traffic_light_check.py 사진.jpg --save               ← 찾은 불빛에 동그라미를 그린 사진 저장
#   python traffic_light_check.py 사진.jpg --box 100 50 160 180 ← 이 네모 안만 확인 (AI가 찾은 네모 좌표)
#
# 숫자는 전부 실측해서 바꿔야 하는 값이다. # TODO: 실기 확인 필요

import os
import sys
import time

import cv2           # OpenCV: 사진·카메라를 다루는 라이브러리
import numpy as np   # 숫자 배열 계산용

# ===== 설정값 (실측 후 조정) =====
# HSV: H = 색상(0~179), S = 진하기(0~255), V = 밝기(0~255)
RED_RANGES   = [((0, 50, 0), (10, 255, 255)), ((160, 50, 0), (179, 255, 255))]  # 빨강은 0과 179 양쪽 끝   # TODO: 실기 확인 필요
               # 진하기 50: 켜진 빨간불은 가운데가 하얗고 둘레도 연분홍이라 90이면 20장쯤 놓쳤음 (11-10 영상7)
YELLOW_RANGES = [((18, 90, 0), (35, 255, 255))]  # 노랑. 11~17(주황빛)은 빨강·노랑 어느 쪽인지 애매해서 뺌 # TODO: 실기 확인 필요
GREEN_RANGES = [((40, 90, 0), (95, 255, 255))]   # 초록 LED는 청록빛이 많아서 넓게      # TODO: 실기 확인 필요
V_MIN        = 200     # 켜진 불빛으로 볼 최소 밝기. 인쇄된 빨간 표시는 보통 이보다 어둡다 # TODO: 실기 확인 필요
CORE_V_MIN   = 230     # 불빛 한가운데는 하얗게 날아갈 수 있음 → 이 밝기 이상이면 색이 옅어도 덩어리에 포함
MIN_AREA_PX  = 30      # 이보다 작은 덩어리는 잡티 (멀리 있으면 불빛이 작으니 실측 필요)  # TODO: 실기 확인 필요
MIN_ROUND    = 0.55    # 동그란 정도 = 덩어리를 감싼 볼록 모양 넓이 ÷ 둘러싼 원 넓이 (1 = 완전한 원)
                       # 11-10 영상7: 불빛 0.56~0.93 / 차선 테이프 대부분 0.19~0.45      # TODO: 실기 확인 필요
MAX_ASPECT   = 1.6     # 가로÷세로가 이보다 크거나 1/이것보다 작으면 길쭉 → 불빛 아님
LAMP_V95_MIN = 230     # 덩어리 안 가장 밝은 부분(상위 5%) 밝기. 켜진 불빛은 하얗게 날아가서 높다
                       # 11-10 영상7: 불빛 234~254 / 노란 차선 테이프 201~234            # TODO: 실기 확인 필요
WIN_RATIO    = 2.0     # 한 색 점수가 다른 색의 몇 배 이상이어야 그 색으로 확정
VOTE_FRAMES  = 5       # 영상·카메라: 최근 몇 장으로 투표할지
VOTE_REQUIRED = 4      # 그중 몇 장 이상 같은 색이어야 확정
SAVE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "snapshots")

RED, YELLOW, GREEN = "RED", "YELLOW", "GREEN"   # RED·GREEN은 /car/traffic 과 같은 글자 (YELLOW는 아직 토픽 약속에 없음)
RANGES = {RED: RED_RANGES, YELLOW: YELLOW_RANGES, GREEN: GREEN_RANGES}
NAMES = {RED: "빨강", YELLOW: "노랑", GREEN: "초록"}
DRAW_BGR = {RED: (0, 0, 255), YELLOW: (0, 255, 255), GREEN: (0, 255, 0)}  # 결과 사진에 그릴 원 색
IMAGE_EXT = (".jpg", ".jpeg", ".png", ".bmp")
VIDEO_EXT = (".mp4", ".avi", ".mov", ".mkv")


def color_mask(hsv, ranges):
    """HSV 사진에서 주어진 색 범위 + 충분히 밝은 점만 흰색(255)으로 표시한다."""
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for low, high in ranges:
        mask |= cv2.inRange(hsv, np.array(low), np.array(high))   # 색이 맞는 점
    mask &= cv2.inRange(hsv[:, :, 2], V_MIN, 255)                  # 그중 밝은 점만
    return mask


def find_lamps(hsv, ranges):
    """한 색의 "불빛 후보" 덩어리들을 찾는다. [(점수, 가운데x, 가운데y, 반지름), ...]"""
    colored = color_mask(hsv, ranges)
    # 불빛 가운데가 하얗게 날아간 경우: 색 있는 점 바로 옆의 아주 밝은 점도 같은 덩어리로 붙인다
    near = cv2.dilate(colored, np.ones((7, 7), np.uint8))
    core = cv2.inRange(hsv[:, :, 2], CORE_V_MIN, 255) & near
    mask = cv2.morphologyEx(colored | core, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))  # 작은 구멍 메우기

    lamps = []
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contours:
        area = cv2.contourArea(c)
        if area < MIN_AREA_PX:
            continue                                         # 잡티
        # 켜진 불빛은 가운데가 하얗게 날아간 "고리"라 테두리가 울퉁불퉁하다.
        # 그래서 둘레 길이 대신, 울퉁불퉁함을 메운 볼록 모양(hull)이 원을 얼마나 채우는지로 잰다.
        hull = cv2.convexHull(c)
        (x, y), r = cv2.minEnclosingCircle(c)
        roundness = cv2.contourArea(hull) / (np.pi * r * r + 1e-6)   # 원이면 1, 길쭉하거나 각지면 작아짐
        _, _, w, h = cv2.boundingRect(c)
        if roundness < MIN_ROUND or not (1 / MAX_ASPECT <= w / h <= MAX_ASPECT):
            continue                                         # 동그랗지 않으면 불빛 아님 (표지판 테두리, 차선 등)
        blob = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(blob, [hull], -1, 255, -1)          # 고리 안쪽까지 채운 모양
        if cv2.countNonZero(blob & colored) < area * 0.3:
            continue                                         # 거의 하얀색뿐이면 이 색의 불빛이 아님 (형광등 반사 등)
        v = hsv[:, :, 2][blob > 0]
        if np.percentile(v, 95) < LAMP_V95_MIN:
            continue                                         # 가장 밝은 곳도 덜 밝음 → 스스로 빛나는 불빛 아님 (차선 테이프 등)
        mean_v = v.mean()                                    # 덩어리의 평균 밝기
        lamps.append((area * mean_v / 255, int(x), int(y), int(r)))   # 점수 = 크기 × 밝기
    return sorted(lamps, reverse=True)                       # 점수 큰 것부터


def check_light(frame, box=None):
    """사진 한 장을 보고 "RED" / "YELLOW" / "GREEN" / None(모름)과 자세한 결과를 돌려준다.
    box = (x1, y1, x2, y2): AI가 찾은 신호등 네모. 주면 그 안만 본다 (D가 가져다 쓸 때)."""
    ox, oy = 0, 0
    if box is not None:
        x1, y1, x2, y2 = [int(v) for v in box]
        frame = frame[max(y1, 0):y2, max(x1, 0):x2]          # 네모 안만 잘라냄
        ox, oy = max(x1, 0), max(y1, 0)                      # 나중에 원래 사진 좌표로 되돌리기 위해
        if frame.size == 0:
            return None, {k: [] for k in RANGES}
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    found = {k: find_lamps(hsv, rng) for k, rng in RANGES.items()}          # 세 색 각각 후보 찾기
    found = {k: [(s, x + ox, y + oy, r) for s, x, y, r in v] for k, v in found.items()}

    best = {k: (v[0][0] if v else 0) for k, v in found.items()}             # 색마다 가장 좋은 후보 점수
    ranked = sorted(best, key=best.get, reverse=True)                        # 점수 큰 색부터
    first, second = ranked[0], ranked[1]
    if best[first] > 0 and best[first] >= best[second] * WIN_RATIO:
        return first, found                                  # 1등 색이 2등보다 확실히 크면 확정
    return None, found                                       # 하나도 없거나 비슷하면 모름 (안전하게)


def decide(results):
    """여러 장의 결과를 모아 최종 색을 정한다. 기준 장수를 못 넘으면 None."""
    for color in RANGES:
        if results.count(color) >= VOTE_REQUIRED:
            return color
    return None


def draw_result(frame, found, box=None):
    """찾은 불빛에 동그라미를 그린 복사본 (후보 색과 같은 색 원. AI 네모는 흰색)."""
    out = frame.copy()
    if box is not None:
        cv2.rectangle(out, tuple(int(v) for v in box[:2]), tuple(int(v) for v in box[2:]), (255, 255, 255), 2)
    for color, bgr in DRAW_BGR.items():
        for i, (score, x, y, r) in enumerate(found[color]):
            cv2.circle(out, (x, y), r + 4, bgr, 3 if i == 0 else 1)   # 1등 후보는 굵게
            cv2.putText(out, f"{score:.0f}", (x + r + 6, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, bgr, 1)
    return out


def save_image(frame, tag):
    os.makedirs(SAVE_DIR, exist_ok=True)
    path = os.path.join(SAVE_DIR, f"traffic_{tag}_{time.strftime('%Y%m%d_%H%M%S')}.jpg")
    cv2.imwrite(path, frame)
    print(f"   사진 저장: {path}")


def describe(found):
    """후보들을 사람이 읽기 쉬운 한 줄로."""
    part = lambda k, name: f"{name} {len(found[k])}개" + (f"(최고 {found[k][0][0]:.0f})" if found[k] else "")
    return ", ".join(part(k, NAMES[k]) for k in RANGES)


def run_on_images(paths, box, save):
    files = []
    for p in paths:                                          # 폴더를 주면 안의 사진을 전부
        if os.path.isdir(p):
            files += sorted(os.path.join(p, f) for f in os.listdir(p) if f.lower().endswith(IMAGE_EXT))
        else:
            files.append(p)
    for path in files:
        frame = cv2.imread(path)
        if frame is None:
            print(f"{path}: 사진을 열 수 없음")
            continue
        color, found = check_light(frame, box)
        print(f"{path}: {color}  ({describe(found)})")
        if save:
            save_image(draw_result(frame, found, box), os.path.splitext(os.path.basename(path))[0])


def run_on_stream(source, box, save):
    """영상 파일이나 카메라로 계속 보면서, 최근 VOTE_FRAMES장 투표 결과가 바뀔 때만 출력한다."""
    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        print("영상/카메라를 열 수 없음")
        return
    results, last, n = [], "시작", 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                if isinstance(source, str):
                    break                                    # 영상 파일 끝
                continue                                     # 카메라는 한 장 못 읽어도 계속
            n += 1
            color, found = check_light(frame, box)
            results = (results + [color])[-VOTE_FRAMES:]     # 최근 VOTE_FRAMES장만 기억
            final = decide(results)
            if final != last:                                # 바뀔 때만 출력 (화면이 덜 시끄럽게)
                print(f"{n:5d}장째: {final}  ({describe(found)})")
                if save:
                    save_image(draw_result(frame, found, box), f"{n}_{final}")
                last = final
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        cap.release()                                        # 어떤 경우에도 카메라를 놓아준다


if __name__ == "__main__":
    args = sys.argv[1:]
    save = "--save" in args
    args = [a for a in args if a != "--save"]
    box = None
    if "--box" in args:                                      # --box x1 y1 x2 y2
        i = args.index("--box")
        box = tuple(int(v) for v in args[i + 1:i + 5])
        args = args[:i] + args[i + 5:]
    if args and args[0] == "--camera":
        run_on_stream(int(args[1]) if len(args) > 1 else 0, box, save)
    elif len(args) == 1 and args[0].lower().endswith(VIDEO_EXT):
        run_on_stream(args[0], box, save)
    elif args:
        run_on_images(args, box, save)
    else:
        print("사용법: python traffic_light_check.py 사진.jpg|폴더|영상.mp4 [--box x1 y1 x2 y2] [--save]"
              "  또는  --camera [번호]")
