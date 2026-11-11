# arm/arm_vision/camera_guard.py  ← B 담당
# 카메라 끊김 대책: USB가 잠깐 빠졌다 다시 꽂혀도 카메라 사진을 다시 받게 한다.
#
# 왜 필요한가
#   - USB가 잠깐 빠지면 run_mission(A의 arm_eye)은 옛 카메라 연결로 사진을 영원히 다시 기다린다.
#   - 프로그램이 꺼지지도 않아서 Docker의 restart: unless-stopped 도 작동하지 않는다.
#
# ===== 대회에서 쓰는 것 =====
#   reopen_camera(cap)  : 프로그램은 그대로 두고, 카메라만 닫았다가 1초마다 다시 연다.
#                         2026-11-11 로봇팔 Pi 컨테이너 실기: USB 다시 꽂은 같은 초에 다시 열림 ✅
#                         연결은 A(연주님)가 arm_eye._read_loop 에 넣는다 (이슈 #52).
#
# ===== 대회에서 쓰지 않는 것 (시험·기록용으로만 남김) =====
#   CameraGuard (끄고 Docker가 다시 켜기) : 대회에서 쓰지 않는다.
#       실기 결과 USB가 빠진 채로 프로그램이 끝나면 Docker가 "error gathering device information"으로
#       다시 켜기에 실패하고 그 뒤로 포기한다 → 로봇팔이 영영 꺼진 채로 남는다.
#   startup_notice()     : 대회 흐름에는 필요 없음 (Docker가 다시 켰는지 기록에 표시하는 시험용)
#   python3 camera_guard.py [--reopen] : 시험 모드. 카메라를 직접 열기 때문에 arm-auto 와 같이 켜면 안 된다.
#
# Pi 시험 (카메라만, 로봇팔 안 움직임, arm-auto 를 먼저 끄고):
#   python3 camera_guard.py --reopen   ← 끄지 않고 카메라만 다시 열기 (USB 다시 꽂으면 이어져야 한다)
#   python3 camera_guard.py            ← (대회 미사용) 끊기면 CAMERA_GIVE_UP_SEC 뒤 프로그램을 끝낸다

import time

import color_config as cfg   # CAMERA_GIVE_UP_SEC (몇 초 동안 사진이 없으면 끝낼지)

EXIT_CODE = 3   # 끝날 때 남기는 번호. docker logs·docker inspect 에서 "카메라 때문에 끝남"을 알아보게 (1·0과 구분)

# 몇 번째 시작인지 적어 두는 파일. 컨테이너 안(/tmp)에 두면 Docker가 같은 컨테이너를 다시 켜도 남아 있고,
# 컨테이너를 새로 만들면(docker run, compose up 다시 만들기) 사라져서 1번째부터 다시 센다.
# 저장소 폴더에 두지 않는 이유: Pi 폴더에 남아 git 에 섞이지 않게
START_COUNT_FILE = "/tmp/camera_guard_starts.txt"


def startup_notice(name="프로그램"):
    """시작할 때 한 번 부른다. 몇 번째 시작인지 세고, 2번째부터는 '다시 켜졌다'고 눈에 띄게 알린다.
    돌려주는 값: 몇 번째 시작인지 (1 = 처음)"""
    try:
        with open(START_COUNT_FILE) as f:
            count = int(f.read().strip() or 0) + 1   # 지난번 숫자 + 1
    except (OSError, ValueError):
        count = 1                                    # 파일이 없거나 이상하면 처음으로 본다
    try:
        with open(START_COUNT_FILE, "w") as f:
            f.write(str(count))
    except OSError:
        pass                                         # 적지 못해도 프로그램은 계속 (알림만 못 함)
    now = time.strftime("%H:%M:%S")
    if count == 1:
        print(f"[{now}] {name} 시작", flush=True)
    else:
        print("=" * 50, flush=True)
        print(f"[{now}] {name}이 다시 켜졌어요 ({count}번째 시작, 지난번엔 카메라 끊김 등으로 꺼짐)", flush=True)
        print("=" * 50, flush=True)
    return count


class CameraLost(SystemExit):
    """카메라 끊김으로 프로그램을 끝낼 때 쓰는 신호.
    SystemExit 의 한 종류라서 except KeyboardInterrupt 로는 잡히지 않고, finally 는 실행된다."""


class CameraGuard:
    """[대회 미사용] 사진이 오래 안 오면 프로그램을 끝낸다 (시험·기록용으로만 남김).
    USB가 빠진 채로 끝나면 Docker가 다시 켜기에 실패하고 포기해서 대회에서는 쓰지 않는다 (11-11 실기).
    대회에서는 reopen_camera() 로 카메라만 다시 연다."""

    def __init__(self, give_up_sec=None, clock=time.monotonic):
        self.give_up_sec = cfg.CAMERA_GIVE_UP_SEC if give_up_sec is None else give_up_sec
        self.clock = clock          # 지금 시각을 알려 주는 함수 (시험할 때 가짜 시계로 바꿀 수 있게)
        self.lost_since = None      # 사진이 처음 안 오기 시작한 시각 (None = 지금은 잘 오는 중)

    def check(self, frame):
        """사진 한 장을 받아 그대로 돌려준다. 사진이 없으면(None) 끊긴 시간을 잰다.
        끊긴 지 give_up_sec 를 넘으면 CameraLost 를 일으켜 프로그램을 끝낸다."""
        now = self.clock()
        if frame is not None:
            if self.lost_since is not None:                    # 끊겼다가 돌아옴 → 알려 주고 다시 0부터
                print(f"카메라 사진이 다시 와요 ({now - self.lost_since:.1f}초 끊겼음)", flush=True)
            self.lost_since = None
            return frame
        if self.lost_since is None:                            # 방금 처음 끊김 → 시각만 적어 둠
            self.lost_since = now
            print("카메라 사진이 안 와요. 기다려 봅니다 (USB 연결 확인)", flush=True)
        elif now - self.lost_since >= self.give_up_sec:        # 너무 오래 끊김 → 끝냄
            print(f"카메라 사진이 {now - self.lost_since:.0f}초 넘게 안 와요 → 프로그램을 끝냅니다 "
                  f"(Docker가 다시 켜면 카메라를 새로 엽니다)", flush=True)
            raise CameraLost(EXIT_CODE)
        return None


def reopen_camera(cap):
    """카메라를 닫고, 사진 한 장을 읽을 수 있을 때까지 CAMERA_REOPEN_RETRY_SEC 마다 다시 연다.
    프로그램은 끄지 않는다 (USB가 빠진 채로 끄면 Docker가 다시 켜기에 실패하고 포기하기 때문, 11-11 실기).
    돌려주는 값: 새로 연 카메라"""
    from color_detect import open_camera
    tries = 0
    while True:
        if cap is not None:
            cap.release()                                # 끊긴 옛 연결은 놓아 준다
        tries += 1
        cap = open_camera()
        if cap.isOpened():
            ok, _ = cap.read()                           # 열리기만 하고 사진이 안 올 수도 있어서 한 장 읽어 본다
            if ok:
                print(f"[{time.strftime('%H:%M:%S')}] >>> 카메라 다시 열림 ({tries}번째 시도)", flush=True)
                return cap
        if tries == 1 or tries % 10 == 0:                # 10번마다 한 번만 알림 (기록이 넘치지 않게)
            print(f"카메라 다시 열기 실패 ({tries}번째). 계속 시도합니다 (USB 연결 확인)", flush=True)
        time.sleep(cfg.CAMERA_REOPEN_RETRY_SEC)


def _camera_test(reopen=False):
    """Pi 시험: 카메라만 열어 사진을 계속 읽는다.
    reopen=False: USB를 뽑으면 프로그램이 끝나는지 본다 (Docker 재시작 시험)
    reopen=True : 프로그램은 안 끄고, 카메라만 다시 열어서 이어지는지 본다"""
    from color_detect import open_camera, skip_warmup   # 시험 때만 필요 (위에서 가져오면 PC 시험에 cv2가 필요해짐)
    startup_notice("카메라 시험")                       # 2번째부터 "다시 켜졌어요" 크게 표시
    cap = open_camera()
    if not cap.isOpened():
        print("카메라를 열 수 없음 (USB 연결 확인)", flush=True)
        if not reopen:
            raise CameraLost(EXIT_CODE)                  # 처음부터 못 열어도 끝냄 → Docker가 다시 시도
        cap = reopen_camera(cap)
    # reopen 모드: CAMERA_REOPEN_SEC 만 기다리고 다시 열기, 끄지는 않음 (give_up 을 아주 길게)
    guard = CameraGuard(give_up_sec=float("inf")) if reopen else CameraGuard()
    mode = "다시 열기 모드" if reopen else "끄고 다시 켜기 모드"
    print(f"[{time.strftime('%H:%M:%S')}] 카메라 열림 ({mode}). 사진을 읽는 중 (USB를 뽑아 보세요, Ctrl+C로 종료)", flush=True)
    skip_warmup(cap)
    count, next_print = 0, time.monotonic() + 2.0
    try:
        while True:
            ok, frame = cap.read()                       # 사진 한 장 읽기 (못 읽으면 ok=False)
            if guard.check(frame if ok else None) is None:
                if reopen and time.monotonic() - guard.lost_since >= cfg.CAMERA_REOPEN_SEC:
                    cap = reopen_camera(cap)             # 오래 끊김 → 카메라만 다시 열기
                    guard.lost_since = None              # 다시 0부터 잰다
                    continue
                time.sleep(cfg.CAMERA_RETRY_SEC)         # 못 읽었으면 잠깐 쉬고 다시 (CPU 아끼기)
                continue
            count += 1
            if time.monotonic() >= next_print:           # 2초마다 "잘 읽는 중" 표시
                print(f"사진 {count}장 읽음", flush=True)
                next_print += 2.0
    except KeyboardInterrupt:
        print("종료", flush=True)
    finally:
        cap.release()                                    # 카메라 놓아 주기


if __name__ == "__main__":
    import sys
    _camera_test(reopen="--reopen" in sys.argv)
