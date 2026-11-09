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
