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
# [B+3] 바구니 네모 안만 보기 (A(연주)의 바구니 인식과 연결, 이슈 #18):
#   python color_detect.py --camera --box 94,252,366,469   ← 네모를 손으로 정해서 시험 (x1,y1,x2,y2 픽셀)
#   python color_detect.py --camera --basket               ← A의 find_basket()으로 매 장 바구니를 찾아서 그 안만 봄
#   바구니를 못 찾은 장은 색을 판단하지 않는다(None) → 끝까지 못 찾으면 최종 None (틀린 색이면 -20)

import os
import sys
import time

import cv2           # OpenCV: 사진·카메라를 다루는 라이브러리
import numpy as np   # 숫자 배열 계산용

import color_config as cfg  # 같은 폴더의 설정 파일 (색 범위 등 숫자 모음)

RED = "RED"
BLUE = "BLUE"

# 저장소 맨 위 폴더 (이 파일 기준 3단계 위) — A의 arm/arm_control 코드를 찾을 때 쓴다
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def area_coords(frame, box=None):
    """색을 볼 네모의 픽셀 좌표 (x1, y1, x2, y2)를 돌려준다.
    box가 있으면 그 네모(화면 밖으로 나간 부분은 잘라냄), 없으면 설정 파일의 ROI(비율).
    네모가 너무 작거나 비어 있으면 None."""
    h, w = frame.shape[:2]                     # 사진의 세로·가로 크기
    if box is None:
        left, top, right, bottom = cfg.ROI      # 비율(0~1)로 적힌 영역
        x1, y1, x2, y2 = int(left * w), int(top * h), int(right * w), int(bottom * h)
    else:
        x1, y1, x2, y2 = (int(v) for v in box)  # A가 준 픽셀 좌표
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


def load_find_basket():
    """A(연주)의 arm/arm_control/arm_eye.py 에 있는 find_basket 함수를 가져온다. 없으면 None.
    find_basket(frame) → (x1, y1, x2, y2) 또는 None (이슈 #18에서 정한 모양)"""
    folder = os.path.join(_REPO_ROOT, "arm", "arm_control")
    if folder not in sys.path:
        sys.path.insert(0, folder)
    try:
        from arm_eye import find_basket
    except ImportError:
        return None
    return find_basket


def look(frame, box_fn=None):
    """사진 한 장에서 (색, 빨강 비율, 파랑 비율, 네모)를 구한다.
    box_fn이 있으면 바구니 네모를 찾고, 못 찾으면 색을 판단하지 않는다."""
    if box_fn is None:
        return (*detect_color(frame), None)      # 설정 파일의 ROI로 봄
    box = box_fn(frame)
    if box is None:
        return None, 0.0, 0.0, None              # 바구니 못 찾음 → 판단 안 함
    return (*detect_color(frame, box), box)


def describe(color, r, b, box, box_fn):
    """한 장의 결과를 사람이 읽기 좋은 글로."""
    if box_fn is not None and box is None:
        return "None  (바구니 못 찾음)"
    where = f"  바구니 {tuple(box)}" if box is not None else ""
    return f"{color}  (빨강 {r:.1%}, 파랑 {b:.1%}){where}"


def run_on_images(paths, box_fn=None):
    """사진 파일들로 시험한다."""
    for path in paths:
        frame = cv2.imread(path)
        if frame is None:
            print(f"{path}: 사진을 열 수 없음")
            continue
        print(f"{path}: {describe(*look(frame, box_fn), box_fn)}")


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


def draw_roi(frame, box=None):
    """사진 위에 색을 보는 네모를 노란색으로 그린 복사본을 돌려준다 (box가 있으면 그 네모)."""
    out = frame.copy()                                   # 원본은 건드리지 않음
    c = area_coords(out, box)
    if c is not None:
        x1, y1, x2, y2 = c
        cv2.rectangle(out, (x1, y1), (x2 - 1, y2 - 1), (0, 255, 255), 2)
    return out


def skip_warmup(cap):
    """카메라가 켜진 직후 밝기·색을 맞추는 동안의 사진은 버린다."""
    for _ in range(cfg.WARMUP_FRAMES):
        cap.read()                               # 읽기만 하고 판단에는 안 씀


def read_color(cap, save=False, box_fn=None):
    """[B+1, B+5] 열려 있는 카메라로 최종 색을 정한다. "RED" / "BLUE" / None(끝내 모름).
    1) VOTE_FRAMES장을 모아 투표한다.
    2) 애매하면 바로 포기하지 않고 UNSURE_EXTRA_SEC초 동안 더 보면서,
       새로 들어온 사진을 포함한 최근 VOTE_FRAMES장으로 다시 투표한다.
    [B+3] box_fn(frame) → (x1, y1, x2, y2)/None 을 주면 매 장 바구니 네모 안만 본다.
    나중에 ROS 노드(1.9)에서도 이 함수를 그대로 쓴다."""
    results = []
    extra_until = None                           # "더 보기"를 언제까지 할지 (아직 안 시작)
    while True:
        ok, frame = cap.read()
        if not ok:
            continue                             # 한 장 못 읽으면 다음 장
        color, r, b, box = look(frame, box_fn)
        if save and not results:                 # 첫 장만 저장 (노란 네모 = 색을 본 곳)
            save_snapshot(draw_roi(frame, box), "color")
        results.append(color)
        print(f"{len(results):2d}장: {describe(color, r, b, box, box_fn)}")
        if len(results) < cfg.VOTE_FRAMES:
            continue                             # 아직 투표할 만큼 안 모임
        final = decide_color(results[-cfg.VOTE_FRAMES:])  # 최근 VOTE_FRAMES장으로 투표
        if final is not None:
            return final                         # 확실하면 바로 확정
        if extra_until is None:                  # 처음 애매해진 순간
            extra_until = time.time() + cfg.UNSURE_EXTRA_SEC
            print(f"애매함: {cfg.UNSURE_EXTRA_SEC}초 더 보고 판단합니다")
        elif time.time() >= extra_until:
            return None                          # 더 봤는데도 애매하면 모름


def run_on_camera(source=None, save=False, box_fn=None):
    """카메라로 최종 색을 정해 출력한다. Ctrl+C로 안전하게 끝난다.
    save=True면 첫 장을 사진으로 저장한다 (노란 네모 = 색을 보는 영역)."""
    cap = open_camera(source)
    if not cap.isOpened():
        print("카메라를 열 수 없음")
        return
    try:
        skip_warmup(cap)                         # 처음 몇 장은 버림 (색이 흔들리는 구간)
        color = read_color(cap, save, box_fn)
        print("최종 결정:", color)
        print("집을 공 위치:", color_to_side(color))  # LEFT / RIGHT / None(집지 않음)
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        cap.release()                            # 어떤 경우에도 카메라를 놓아준다


if __name__ == "__main__":
    args = sys.argv[1:]
    save = "--save" in args                      # --save가 있으면 사진 저장
    args = [a for a in args if a != "--save"]

    box_fn = None                                # 바구니 네모를 정하는 방법 (없으면 설정 파일 ROI)
    if "--box" in args:                          # --box x1,y1,x2,y2 : 손으로 정한 네모
        i = args.index("--box")
        try:
            fixed = tuple(int(v) for v in args[i + 1].split(","))
            assert len(fixed) == 4
        except (IndexError, ValueError, AssertionError):
            sys.exit("--box 뒤에는 x1,y1,x2,y2 처럼 숫자 4개를 쉼표로 적어 주세요. 예) --box 94,252,366,469")
        box_fn = lambda frame, b=fixed: b        # 매 장 같은 네모
        del args[i:i + 2]
    if "--basket" in args:                       # --basket : A의 find_basket()으로 매 장 찾기
        box_fn = load_find_basket()
        if box_fn is None:
            sys.exit("A(연주)의 바구니 인식(arm/arm_control/arm_eye.py)을 찾을 수 없어요. dev에 합쳐진 뒤 git pull 해 주세요.")
        args.remove("--basket")

    if args and args[0] == "--camera":
        # "--camera"만 쓰면 설정 파일의 주소, "--camera 0"처럼 쓰면 그 번호
        run_on_camera(int(args[1]) if len(args) > 1 else None, save, box_fn)
    elif args:
        run_on_images(args, box_fn)
    else:
        print("사용법: python color_detect.py 사진.jpg ...  또는  "
              "python color_detect.py --camera [번호] [--save] [--box x1,y1,x2,y2 | --basket]")
