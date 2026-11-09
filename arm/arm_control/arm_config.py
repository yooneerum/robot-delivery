"""로봇팔 설정값 (A 담당).

실측해서 바꿔야 하는 숫자는 모두 이 파일에 모은다 (CLAUDE.md 11-3).
자세(위치값)는 숫자로 적지 않고, 손으로 잡아 티칭한 뒤 data/poses.json 에 저장한다.
"""
import os

# 로봇팔 포트
# - 컨테이너 안: compose 가 Pi의 고정 이름(by-id)을 /dev/ttyACM0 으로 연결해 준다
# - PC에서 가상 팔로 시험할 때: ARM_PORT=fake 로 실행
PORT = os.environ.get("ARM_PORT", "/dev/ttyACM0")

# 서보 속도 (틱/초). 200 ≈ 17.6°/s
# TODO: 실기 확인 필요 — 너무 빠르면 흔들리고, 너무 느리면 상차 시간이 길어진다
SPEED_NORMAL = 200     # 빈 공간에서 움직일 때
SPEED_SLOW = 80        # 공 근처처럼 조심해야 할 때

# 저장한 자세 이름 (scripts/teach_pose.py 로 티칭)
READY_POSE = "ready"   # 1.2 대기 자세: 그리퍼 카메라가 도로를 내려다보는 자세
REST_POSE = "rest"     # 1.3 종료 자세: 토크를 꺼도 팔이 떨어지지 않게 접은 자세

# 한 자세로 이동할 때 기다리는 최대 시간 (초)
MOVE_TIMEOUT_SEC = 15.0

# 처짐 보정: 팔 무게 때문에 모터가 목표보다 조금 덜 가서 멈춘다 (2026-11-09 실측: 팔꿈치 약 +2.3°,
# 그리퍼 끝에서 약 1cm 낮음). 도착한 뒤 모자란 만큼 목표를 더 넘겨 보내서 맞춘다.
SAG_CORRECTION = True
SAG_TOLERANCE = 8          # 이만큼(원시값, 약 0.7°)보다 덜 갔을 때만 보정
SAG_MAX_FIX = 60           # 한 번에 더 넘겨 보내는 최대량 (약 5°) — 막힌 관절을 세게 밀지 않게
SAG_ROUNDS = 2             # 보정을 최대 몇 번 반복할지

# 끝값 피하기 (접힌 자세 rest 에만 쓴다): 자세가 관절 가동범위의 끝(0% 또는 100%)에
# 저장돼 있으면 모터가 끝에 대고 계속 밀어서 덜덜 떨린다. 끝에서 이만큼(비율) 안쪽으로 보낸다.
# 공 집기 자세에는 쓰지 않는다 — 손목이 끝(100%)에 저장돼 있어 약 4° 틀어지고 공을 빗나간다.
# 0.02 = 가동범위의 2% (어깨 기준 약 4°)
# TODO: 실기 확인 필요 — 아직 떨리면 0.03~0.05로 올린다
EDGE_MARGIN = 0.02

# ===== 1.4 공 집기·넣기 =====
# 공 색 → 공이 놓인 자세 이름 (빨강은 왼쪽, 파랑은 오른쪽에 고정)
#   above_<색> : 공 바로 위 (약 5cm). 그리퍼 카메라에 공이 통째로 보여야 한다
#   <색>       : 그리퍼를 벌린 채 공을 감싸는 높이
BALL_COLORS = ("red", "blue")

# 자동차 바구니 자세 이름
BASKET_ABOVE_POSE = "above_basket"   # 바구니 위 (공을 든 채 지나가도 안 부딪히는 높이)
BASKET_POSE = "basket"               # 공을 놓는 높이

# 그리퍼 열림 정도 (0 = 완전히 닫힘, 100 = 완전히 열림)
# TODO: 실기 확인 필요 — 공 크기에 맞춰 조정 (이전 실습 값: 열기 60, 닫기 5)
# 2026-11-09 실기: 60 은 좁아 보였고 100 은 쓸데없이 많이 열림 → 70 (공 지름 + 여유로 다시 맞출 것)
GRIPPER_OPEN = 70
GRIPPER_CLOSE = 5
GRIPPER_SPEED = 300
GRIP_WAIT_SEC = 0.3          # 그리퍼를 닫거나 연 뒤 공이 자리 잡을 때까지 잠깐 기다림

# 헛잡음 감지: 헛잡으면 바구니에 가지 않고 바로 다음 시도로 넘어간다.
# 스펀지 공은 눌려서 그리퍼가 거의 끝까지 닫힌다 (2026-11-09 실측: 쥐었을 때 5.8%, 헛잡음 약 5%)
# → 열림(%)으로는 구분이 안 돼서, 그리퍼 모터의 '부하'(얼마나 세게 밀고 있는지)로 본다.
#   공을 쥐고 있으면 계속 밀어서 부하가 크고, 헛잡으면 목표에 닿아 부하가 0 근처다.
# 부하 값: 0 ~ 1023 (최대 힘의 0.1% 단위)
# False 면 헛잡음 감지를 하지 않고 항상 바구니로 간다.
# 기준값을 실측하기 전에는 꺼 둔다 (잘못된 기준이면 멀쩡히 쥔 공을 헛잡음으로 보고 놓아 버림)
GRIP_CHECK = False
GRIP_LOAD_MIN = 150               # 이보다 크면 '공을 쥐고 있음'  # TODO: 실기 확인 필요 (teach_pick/debug_pick 값으로)
GRIP_LOAD_SAMPLES = 5             # 몇 번 읽어서 평균낼지

# ===== 1.4 카메라로 바구니 가운데 맞추기 =====
# 공 자리는 고정(2026-11-09 확정)이라 티칭 위치로 집는다.
# 자동차는 설 때마다 앞뒤·좌우로 달라지므로, above_basket 에서 카메라로 바구니를 보고 팔을 옮겨 맞춘다.
#   far_basket : above_basket 에서 높이는 그대로, 팔만 앞으로 약 5cm 뻗은 자세 (팔을 '뻗는 방향')
#   목표 화면 위치·보정 비율은 scripts/teach_camera.py basket 이 재서 아래 파일에 저장한다
# (같은 기능으로 공도 맞출 수 있지만 지금은 쓰지 않는다: USE_CAMERA_FOR_BALLS)
USE_CAMERA_FOR_BALLS = False
BASKET_TARGET = "basket"       # 카메라 보정값·자세 이름 (above_basket, far_basket, basket)
CAMERA_TARGETS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "camera_targets.json")
CAMERA_SETTLE_SEC = 0.5        # 팔이 멈춘 뒤 화면이 흔들리지 않을 때까지 기다림
CAMERA_FRAMES = 5              # 공 위치를 이만큼 찍어서 가운데값을 쓴다 (한 장이 튀어도 괜찮게)
CENTER_TOLERANCE_PX = 12       # 목표 위치와 이만큼(픽셀) 안이면 '맞음'  # TODO: 실기 확인 필요
CENTER_MAX_STEPS = 6           # 맞추기를 최대 몇 번 반복할지
CENTER_GAIN = 0.8              # 계산한 이동량의 이 비율만큼만 움직인다 (넘쳐서 왔다 갔다 하지 않게)
MAX_BASE_CORRECTION = 120      # 몸통을 티칭 위치에서 최대 이만큼(원시값, 약 10°)만 돌린다
MAX_REACH_CORRECTION = 2.0     # 뻗기는 far 자세 거리(약 5cm)의 최대 2배까지만 (앞뒤 약 10cm)
TEACH_BASE_STEP = 40           # teach_camera: 몸통을 이만큼(약 3.5°) 돌려 보고 화면 변화를 잰다
TEACH_REACH_STEP = 0.6         # teach_camera: far 방향으로 이만큼 뻗어 보고 화면 변화를 잰다

# 바구니 찾기 (arm_eye.find_basket): 사진의 경계선 중 바구니 크기·모양인 네모를 고른다
# 화면 크기 640x480 기준. TODO: 실기 확인 필요 (above_basket 을 다시 티칭한 뒤 사진으로 맞춘다)
BASKET_CANNY = (30, 90)              # 경계선 찾기 기준 (낮음, 높음)
BASKET_MIN_AREA_PX = 8000            # 바구니로 볼 최소 넓이 (픽셀²)
BASKET_MAX_AREA_PX = 200000          # 최대 넓이 (화면 전체 307200)
BASKET_MAX_ASPECT = 2.0              # 가로:세로 비율이 이보다 길쭉하면 바구니가 아님
BASKET_IGNORE_BOX = (0.15, 0.75, 0.50, 1.0)   # 집게 날이 보이는 곳 (왼, 위, 오른, 아래 비율) — 경계선에서 뺀다

# ===== 1.5 공이 바구니에 들어갔는지 자동 확인 =====
# 넣기 전·후에 바구니 위에서 바구니 안을 그 색이 차지하는 비율을 잰다.
# 반쪽 공만 있을 때보다 공 하나가 더 들어가면 비율이 확 늘어난다.
# TODO: 실기 확인 필요 — run_load.py 가 출력하는 '넣기 전/후 비율'을 보고 맞춘다
LOADED_MIN_RATIO = 1.4         # 넣은 뒤 비율이 넣기 전의 이 배 이상이고
LOADED_MIN_DELTA = 0.03        # 이만큼(화면 비율 3%) 이상 늘었으면 '들어감'

# ===== 1.5 재시도 =====
MAX_TRIES = 3                # 최대 3차까지 (실패 감점: 1차 -5, 2차 -10, 3차 -30)
