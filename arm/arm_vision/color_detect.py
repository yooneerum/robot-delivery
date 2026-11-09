# arm/arm_vision/color_detect.py  ← B 담당
# [작업 1.7] 자동차의 회색 바구니 안에 넣어 둔 "반쪽 공"의 색(빨강/파랑)을 알아내는 코드.
#   (2026-11-09 결정: 원래 포스트잇이었으나 빛 반사 때문에 반으로 자른 공으로 바뀜)
# 관련 감점: 색 오인식 -20 (규정 문서에는 "포스트잇 색 오인식"으로 적혀 있음)
#   → 애매하면 "모름(None)"을 돌려주고, 여러 장을 보고 확실할 때만 색을 확정한다.
#
# 아직 ROS는 쓰지 않는다. 나중에 ROS 노드에서 이 함수들을 가져다 쓴다.
#
# 사용 예 (이 PC나 Pi에서):
#   python color_detect.py 사진1.jpg 사진2.jpg   ← 사진 파일로 시험
#   python color_detect.py --camera              ← 설정 파일의 카메라 주소로 시험 (Ctrl+C로 종료)
#   python color_detect.py --camera 0            ← 카메라 번호를 직접 정해서 시험
#   python color_detect.py --camera --save       ← 카메라 사진도 한 장 저장 (arm/arm_vision/snapshots/)
#
# 방법 (2026-11-09 결정: 바구니 찾기가 어려워서, 바구니 안 반쪽 공을 직접 찾는다):
#   화면(ROI) 안에서 "동그란" 빨강/파랑 덩어리를 찾고, 가장 큰 것을 반쪽 공으로 본다.
#   - 작은 점(자동차 빨간 LED)·동그랗지 않은 것(피부, 옷)은 거른다.
#   - 반쪽 공의 화면 위치 (x, y, 반지름)도 같이 알려 준다 → 바구니 위치 대신 쓸 수 있음 (A가 공 넣을 자리)
#   - 빨강·파랑이 비슷하게 같이 보이면 애매하므로 None (틀린 색이면 -20)
#
# [B+3] 찾는 곳을 네모로 좁히기 (받침대 위 공이 화면에 같이 보일 때):
#   python color_detect.py --camera --box 94,252,366,469   ← 이 네모(x1,y1,x2,y2 픽셀) 안에서만 반쪽 공을 찾음

import os
import sys
import time

import cv2           # OpenCV: 사진·카메라를 다루는 라이브러리
import numpy as np   # 숫자 배열 계산용

import color_config as cfg  # 같은 폴더의 설정 파일 (색 범위 등 숫자 모음)

RED = "RED"
BLUE = "BLUE"


def area_coords(frame, box=None):
    """색을 볼 네모의 픽셀 좌표 (x1, y1, x2, y2)를 돌려준다.
    box가 있으면 그 네모(화면 밖으로 나간 부분은 잘라냄), 없으면 설정 파일의 ROI(비율).
    네모가 너무 작거나 비어 있으면 None."""
    h, w = frame.shape[:2]                     # 사진의 세로·가로 크기
    if box is None:
        left, top, right, bottom = cfg.ROI      # 비율(0~1)로 적힌 영역
        x1, y1, x2, y2 = int(left * w), int(top * h), int(right * w), int(bottom * h)
    else:
        x1, y1, x2, y2 = (int(v) for v in box)  # --box로 준 픽셀 좌표
        x1, x2 = max(0, min(x1, w)), max(0, min(x2, w))   # 화면 안으로 자르기
        y1, y2 = max(0, min(y1, h)), max(0, min(y2, h))
    if x2 - x1 < cfg.BOX_MIN_SIDE_PX or y2 - y1 < cfg.BOX_MIN_SIDE_PX:
        return None                            # 너무 작은 네모는 믿지 않음
    return x1, y1, x2, y2


def crop_area(frame, box=None):
    """색을 볼 부분만 잘라낸다. 볼 수 없으면 None."""
    c = area_coords(frame, box)
    if c is None:
        return None
    x1, y1, x2, y2 = c
    return frame[y1:y2, x1:x2]


def color_mask(hsv, ranges):
    """HSV 사진에서 주어진 색 범위에 들어가는 점만 흰색(255)으로 표시한 그림을 만든다."""
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)  # 처음엔 전부 검은색
    for low, high in ranges:
        mask |= cv2.inRange(hsv, np.array(low), np.array(high))  # 범위 안이면 흰색으로
    return mask


def detect_color(frame, box=None):
    """사진 한 장을 보고 "RED" / "BLUE" / None(모름)과 각 색의 비율을 돌려준다.
    box=(x1, y1, x2, y2)를 주면 그 네모 안에서의 비율로 판단한다 (바구니 안만 보기)."""
    roi = crop_area(frame, box)
    if roi is None:
        return None, 0.0, 0.0                    # 볼 곳이 없으면 판단하지 않음
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)   # 색 판단이 쉬운 HSV 방식으로 바꿈
    blur = cv2.GaussianBlur(hsv, (5, 5), 0)      # 자잘한 잡티를 흐리게 해서 줄임

    total = blur.shape[0] * blur.shape[1]        # 전체 점(픽셀) 개수
    red_ratio = cv2.countNonZero(color_mask(blur, cfg.RED_RANGES)) / total
    blue_ratio = cv2.countNonZero(color_mask(blur, cfg.BLUE_RANGES)) / total

    # 빨강이 충분히 보이고, 파랑보다 확실히 많을 때만 빨강
    if red_ratio >= cfg.MIN_AREA_RATIO and red_ratio >= blue_ratio * cfg.WIN_RATIO:
        return RED, red_ratio, blue_ratio
    # 파랑도 같은 방식
    if blue_ratio >= cfg.MIN_AREA_RATIO and blue_ratio >= red_ratio * cfg.WIN_RATIO:
        return BLUE, red_ratio, blue_ratio
    return None, red_ratio, blue_ratio           # 애매하면 모른다고 한다


def decide_color(results):
    """여러 장의 결과를 모아 최종 색을 정한다. 기준 장수를 못 넘으면 None."""
    for color in (RED, BLUE):
        if results.count(color) >= cfg.VOTE_REQUIRED:
            return color
    return None


def color_to_side(color):
    """바구니 안 반쪽 공의 색을 집을 공 위치로 바꾼다. "RED" → "LEFT", "BLUE" → "RIGHT", 모름 → None.
    None이면 아무 공도 집지 않는다 (틀린 공을 넣으면 -20이므로)."""
    return cfg.COLOR_TO_SIDE.get(color)


def find_round_blob(hsv, ranges):
    """한 가지 색에서 가장 큰 "동그란" 덩어리를 찾아 (x, y, 반지름, 넓이)를 돌려준다. 없으면 None."""
    mask = color_mask(hsv, ranges)                                   # 그 색인 점만 흰색으로
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,                     # 작은 잡티 지우기
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,                    # 빛 반사로 생긴 작은 구멍 메우기
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in contours:
        (x, y), r = cv2.minEnclosingCircle(c)                         # 덩어리를 감싸는 가장 작은 원
        if not (cfg.HALF_BALL_MIN_RADIUS_PX <= r <= cfg.HALF_BALL_MAX_RADIUS_PX):
            continue                                                  # 너무 작음(LED) / 너무 큼
        area = cv2.contourArea(c)
        if area / (np.pi * r * r) < cfg.HALF_BALL_MIN_FILL:
            continue                                                  # 동그랗지 않음 (피부·옷·네모난 물건)
        if best is None or area > best[3]:
            best = (int(x), int(y), int(r), area)                     # 여러 개면 가장 큰 것
    return best


def find_half_ball(frame, box=None):
    """사진 한 장에서 반쪽 공을 찾는다.
    찾으면 ("RED" 또는 "BLUE", x, y, r) ← 화면 원본 기준 중심 좌표와 반지름(픽셀)
    없거나 애매하면 None (빨강·파랑이 비슷한 크기로 같이 보일 때 등)
    box=(x1, y1, x2, y2)를 주면 그 네모 안에서만 찾고, 없으면 설정 파일의 ROI 안에서 찾는다."""
    c = area_coords(frame, box)
    if c is None:
        return None
    x1, y1, x2, y2 = c
    roi = frame[y1:y2, x1:x2]
    hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)
    red = find_round_blob(hsv, cfg.RED_RANGES)
    blue = find_round_blob(hsv, cfg.BLUE_RANGES)
    red_area = red[3] if red else 0.0
    blue_area = blue[3] if blue else 0.0
    if red and red_area >= blue_area * cfg.WIN_RATIO:
        color, blob = RED, red
    elif blue and blue_area >= red_area * cfg.WIN_RATIO:
        color, blob = BLUE, blue
    else:
        return None                                                   # 없음 또는 두 색이 비슷 → 애매
    return color, blob[0] + x1, blob[1] + y1, blob[2]                 # 잘라낸 곳 기준 → 원본 기준 좌표


def look(frame, box=None):
    """사진 한 장에서 (색, 반쪽 공 위치)를 구한다. 위치는 (x, y, r) 또는 None."""
    found = find_half_ball(frame, box)
    if found is None:
        return None, None
    return found[0], found[1:]


def describe(color, pos):
    """한 장의 결과를 사람이 읽기 좋은 글로."""
    if color is None:
        return "None  (반쪽 공 못 찾음 또는 애매함)"
    x, y, r = pos
    return f"{color}  (위치 x={x}, y={y}, 반지름 {r}px)"


def run_on_images(paths, box=None):
    """사진 파일들로 시험한다."""
    for path in paths:
        frame = cv2.imread(path)
        if frame is None:
            print(f"{path}: 사진을 열 수 없음")
            continue
        print(f"{path}: {describe(*look(frame, box))}")


def open_camera(source=None):
    """카메라를 연다. source를 안 주면 설정 파일의 이름 주소 → 없으면 대신 번호 순서로 시도."""
    if source is None:
        if os.path.exists(cfg.CAMERA_DEVICE):    # 로봇팔 Pi처럼 이름 주소가 있으면
            source = cfg.CAMERA_DEVICE
        else:                                    # 없으면(다른 PC 등) 번호로
            source = cfg.CAMERA_FALLBACK
    print(f"카메라 열기: {source}")
    # 리눅스(Pi)에서는 기본 카메라 방식(V4L2)으로 직접 연다.
    # 지정하지 않으면 OpenCV가 GStreamer 방식부터 시도해서 경고가 뜬다.
    backend = cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY
    return cv2.VideoCapture(source, backend)


def save_snapshot(frame, tag):
    """사진을 snapshots/<tag>_<날짜시간>.jpg 로 저장하고 저장한 경로를 돌려준다."""
    folder = os.path.expanduser(cfg.SNAPSHOT_DIR)        # 혹시 ~ 가 들어 있으면 실제 경로로 바꿈
    os.makedirs(folder, exist_ok=True)                   # 폴더가 없으면 만듦
    path = os.path.join(folder, f"{tag}_{time.strftime('%Y%m%d_%H%M%S')}.jpg")
    cv2.imwrite(path, frame)
    print(f"사진 저장: {path}")
    return path


def draw_roi(frame, box=None, pos=None, color=None):
    """사진 위에 찾는 영역을 노란 네모로, 찾은 반쪽 공을 초록 동그라미로 그린 복사본을 돌려준다."""
    out = frame.copy()                                   # 원본은 건드리지 않음
    c = area_coords(out, box)
    if c is not None:
        x1, y1, x2, y2 = c
        cv2.rectangle(out, (x1, y1), (x2 - 1, y2 - 1), (0, 255, 255), 2)
    if pos is not None:
        x, y, r = pos
        cv2.circle(out, (x, y), r, (0, 255, 0), 3)                   # 반쪽 공 = 초록 동그라미
        cv2.putText(out, str(color), (x - r, max(20, y - r - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    return out


def skip_warmup(cap):
    """카메라가 켜진 직후 밝기·색을 맞추는 동안의 사진은 버린다."""
    for _ in range(cfg.WARMUP_FRAMES):
        cap.read()                               # 읽기만 하고 판단에는 안 씀


def read_half_ball(cap, save=False, box=None):
    """[B+1, B+5] 열려 있는 카메라로 반쪽 공의 최종 색과 위치를 정한다.
    돌려주는 값: ("RED" 또는 "BLUE", (x, y, r)) / 끝내 모르면 (None, None)
    1) VOTE_FRAMES장을 모아 투표한다.
    2) 애매하면 바로 포기하지 않고 UNSURE_EXTRA_SEC초 동안 더 보면서,
       새로 들어온 사진을 포함한 최근 VOTE_FRAMES장으로 다시 투표한다.
    위치는 확정된 색으로 찍힌 장들의 가운데 값(중앙값)이라 한두 장 튀어도 흔들리지 않는다."""
    results = []                                 # 장마다 (색, 위치)
    extra_until = None                           # "더 보기"를 언제까지 할지 (아직 안 시작)
    while True:
        ok, frame = cap.read()
        if not ok:
            continue                             # 한 장 못 읽으면 다음 장
        color, pos = look(frame, box)
        if save and not results:                 # 첫 장만 저장 (노란 네모 = 찾는 곳, 초록 동그라미 = 반쪽 공)
            save_snapshot(draw_roi(frame, box, pos, color), "color")
        results.append((color, pos))
        print(f"{len(results):2d}장: {describe(color, pos)}")
        if len(results) < cfg.VOTE_FRAMES:
            continue                             # 아직 투표할 만큼 안 모임
        recent = results[-cfg.VOTE_FRAMES:]
        final = decide_color([c for c, _ in recent])   # 최근 VOTE_FRAMES장으로 투표
        if final is not None:
            spots = np.array([p for c, p in recent if c == final])
            x, y, r = (int(v) for v in np.median(spots, axis=0))
            return final, (x, y, r)              # 확실하면 바로 확정
        if extra_until is None:                  # 처음 애매해진 순간
            extra_until = time.time() + cfg.UNSURE_EXTRA_SEC
            print(f"애매함: {cfg.UNSURE_EXTRA_SEC}초 더 보고 판단합니다")
        elif time.time() >= extra_until:
            return None, None                    # 더 봤는데도 애매하면 모름


def read_color(cap, save=False, box=None):
    """최종 색만 필요할 때: "RED" / "BLUE" / None. 나중에 ROS 노드(1.9)에서 이 함수를 쓴다."""
    return read_half_ball(cap, save, box)[0]


def run_on_camera(source=None, save=False, box=None):
    """카메라로 최종 색을 정해 출력한다. Ctrl+C로 안전하게 끝난다.
    save=True면 첫 장을 사진으로 저장한다 (노란 네모 = 찾는 곳, 초록 동그라미 = 반쪽 공)."""
    cap = open_camera(source)
    if not cap.isOpened():
        print("카메라를 열 수 없음")
        return
    try:
        skip_warmup(cap)                         # 처음 몇 장은 버림 (색이 흔들리는 구간)
        color, pos = read_half_ball(cap, save, box)
        print("최종 결정:", color)
        print("반쪽 공 위치 (x, y, 반지름):", pos)
        print("집을 공 위치:", color_to_side(color))  # LEFT / RIGHT / None(집지 않음)
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        cap.release()                            # 어떤 경우에도 카메라를 놓아준다


if __name__ == "__main__":
    args = sys.argv[1:]
    save = "--save" in args                      # --save가 있으면 사진 저장
    args = [a for a in args if a != "--save"]

    box = None                                   # 반쪽 공을 찾을 네모 (없으면 설정 파일 ROI)
    if "--box" in args:                          # --box x1,y1,x2,y2 : 손으로 정한 네모
        i = args.index("--box")
        try:
            box = tuple(int(v) for v in args[i + 1].split(","))
            assert len(box) == 4
        except (IndexError, ValueError, AssertionError):
            sys.exit("--box 뒤에는 x1,y1,x2,y2 처럼 숫자 4개를 쉼표로 적어 주세요. 예) --box 94,252,366,469")
        del args[i:i + 2]

    if args and args[0] == "--camera":
        # "--camera"만 쓰면 설정 파일의 주소, "--camera 0"처럼 쓰면 그 번호
        run_on_camera(int(args[1]) if len(args) > 1 else None, save, box)
    elif args:
        run_on_images(args, box)
    else:
        print("사용법: python color_detect.py 사진.jpg ...  또는  "
              "python color_detect.py --camera [번호] [--save] [--box x1,y1,x2,y2]")
