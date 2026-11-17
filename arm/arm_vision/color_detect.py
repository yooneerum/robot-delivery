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

import os
import sys
import time

import cv2           # OpenCV: 사진·카메라를 다루는 라이브러리
import numpy as np   # 숫자 배열 계산용

import color_config as cfg  # 같은 폴더의 설정 파일 (색 범위 등 숫자 모음)

RED = "RED"
BLUE = "BLUE"


def crop_roi(frame):
    """화면에서 바구니가 보이는 부분(ROI)만 잘라낸다."""
    h, w = frame.shape[:2]                     # 사진의 세로·가로 크기
    left, top, right, bottom = cfg.ROI          # 비율(0~1)로 적힌 영역
    return frame[int(top * h):int(bottom * h), int(left * w):int(right * w)]


def color_mask(hsv, ranges):
    """HSV 사진에서 주어진 색 범위에 들어가는 점만 흰색(255)으로 표시한 그림을 만든다."""
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)  # 처음엔 전부 검은색
    for low, high in ranges:
        mask |= cv2.inRange(hsv, np.array(low), np.array(high))  # 범위 안이면 흰색으로
    return mask


def detect_color(frame):
    """사진 한 장을 보고 "RED" / "BLUE" / None(모름)과 각 색의 비율을 돌려준다."""
    roi = crop_roi(frame)
    # 먼저 흐리게 하고(잡티 줄이기) 그다음 HSV로 바꾼다.
    # 순서가 반대면 빨강의 색상 값 0과 179가 섞여 90~130(파랑 쪽)처럼 엉뚱한 값이 생길 수 있다.
    blur = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)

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


def run_on_images(paths):
    """사진 파일들로 시험한다."""
    for path in paths:
        frame = cv2.imread(path)
        if frame is None:
            print(f"{path}: 사진을 열 수 없음")
            continue
        color, r, b = detect_color(frame)
        print(f"{path}: {color}  (빨강 {r:.1%}, 파랑 {b:.1%})")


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
    cap = cv2.VideoCapture(source, backend)
    is_camera = isinstance(source, int) or str(source).startswith("/dev/")   # 카메라 번호나 /dev/ 주소
    if cfg.CAMERA_MJPG and is_camera:
        use_mjpg(cap)                            # 실제 카메라일 때만 (동영상·사진 파일에는 안 함)
    return cap


def use_mjpg(cap):
    """카메라가 사진을 압축(MJPG)해서 보내게 해 초당 장수를 올린다. 사진 크기는 그대로 둔다."""
    if not cap.isOpened():
        return
    w = cap.get(cv2.CAP_PROP_FRAME_WIDTH)        # 바꾸기 전 크기를 기억해 두고
    h = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # 압축 방식으로 바꾼 뒤
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)         # 크기를 똑같이 다시 맞춘다 (화면 좌표 기준값 보호)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, 30)                # 초당 30장 요청 (카메라가 못 하면 무시됨)
    nw, nh = cap.get(cv2.CAP_PROP_FRAME_WIDTH), cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
    print(f"카메라 MJPG: {int(nw)}x{int(nh)}, 요청 {cap.get(cv2.CAP_PROP_FPS):.0f}장/초")
    if (nw, nh) != (w, h):                       # 크기가 달라졌으면 경고 (공 크기 기준 등이 틀어짐)
        print(f"경고: 사진 크기가 {int(w)}x{int(h)} → {int(nw)}x{int(nh)} 로 바뀌었습니다. "
              "color_config.py 의 CAMERA_MJPG = False 로 되돌리세요")


def save_snapshot(frame, tag):
    """사진을 snapshots/<tag>_<날짜시간>.jpg 로 저장하고 저장한 경로를 돌려준다."""
    folder = os.path.expanduser(cfg.SNAPSHOT_DIR)        # 혹시 ~ 가 들어 있으면 실제 경로로 바꿈
    os.makedirs(folder, exist_ok=True)                   # 폴더가 없으면 만듦
    path = os.path.join(folder, f"{tag}_{time.strftime('%Y%m%d_%H%M%S')}.jpg")
    cv2.imwrite(path, frame)
    print(f"사진 저장: {path}")
    return path


def draw_roi(frame):
    """사진 위에 색을 보는 영역(ROI)을 노란 네모로 그린 복사본을 돌려준다."""
    out = frame.copy()                                   # 원본은 건드리지 않음
    h, w = out.shape[:2]
    left, top, right, bottom = cfg.ROI
    cv2.rectangle(out, (int(left * w), int(top * h)),
                  (int(right * w) - 1, int(bottom * h) - 1), (0, 255, 255), 2)
    return out


def skip_warmup(cap):
    """카메라가 켜진 직후 밝기·색을 맞추는 동안의 사진은 버린다."""
    for _ in range(cfg.WARMUP_FRAMES):
        cap.read()                               # 읽기만 하고 판단에는 안 씀


def read_frame(cap):
    """사진 한 장을 읽는다. 못 읽으면 잠깐 쉬고 다시 시도하고,
    CAMERA_LOST_SEC 동안 한 장도 못 읽으면 None을 돌려준다 (카메라 끊김)."""
    give_up = time.time() + cfg.CAMERA_LOST_SEC      # 이 시각까지 못 읽으면 포기
    while time.time() < give_up:
        ok, frame = cap.read()
        if ok:
            return frame                             # 정상: 사진 돌려줌
        time.sleep(cfg.CAMERA_RETRY_SEC)             # 잠깐 쉬고 다시 (CPU 아끼기)
    print(f"카메라에서 {cfg.CAMERA_LOST_SEC}초 동안 사진이 안 와요 (USB 연결 확인)")
    return None


def read_color(cap, save=False):
    """[B+1, B+5] 열려 있는 카메라로 최종 색을 정한다. "RED" / "BLUE" / None(끝내 모름).
    1) VOTE_FRAMES장을 모아 투표한다.
    2) 애매하면 바로 포기하지 않고 UNSURE_EXTRA_SEC초 동안 더 보면서,
       새로 들어온 사진을 포함한 최근 VOTE_FRAMES장으로 다시 투표한다.
    3) 카메라가 끊겨 사진이 안 오면 None (모르면 공을 안 집는 것과 같게 처리).
    나중에 ROS 노드에서도 이 함수를 그대로 쓴다."""
    results = []
    extra_until = None                           # "더 보기"를 언제까지 할지 (아직 안 시작)
    while True:
        frame = read_frame(cap)
        if frame is None:
            return None                          # 카메라 끊김 → 모름 (틀린 공을 넣지 않음)
        if save and not results:                 # 첫 장만 저장
            save_snapshot(draw_roi(frame), "color")
        color, r, b = detect_color(frame)
        results.append(color)
        print(f"{len(results):2d}장: {color}  (빨강 {r:.1%}, 파랑 {b:.1%})")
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


def run_on_camera(source=None, save=False):
    """카메라로 최종 색을 정해 출력한다. Ctrl+C로 안전하게 끝난다.
    save=True면 첫 장을 사진으로 저장한다 (노란 네모 = 색을 보는 영역)."""
    cap = open_camera(source)
    if not cap.isOpened():
        print("카메라를 열 수 없음")
        return
    try:
        skip_warmup(cap)                         # 처음 몇 장은 버림 (색이 흔들리는 구간)
        color = read_color(cap, save)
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
    if args and args[0] == "--camera":
        # "--camera"만 쓰면 설정 파일의 주소, "--camera 0"처럼 쓰면 그 번호
        run_on_camera(int(args[1]) if len(args) > 1 else None, save)
    elif args:
        run_on_images(args)
    else:
        print("사용법: python color_detect.py 사진.jpg ...  또는  python color_detect.py --camera [번호] [--save]")
