# arm/arm_vision/car_detect.py  ← B 담당
# [작업 1.6] 상차 구역에 도착한 자동차를 로봇팔 카메라로 "스스로" 감지한다 (로봇 규정 3: 사람이 시작 신호를 주지 않음).
#
# 방법: "빈 도로 사진과 비교하기"
#   1) 프로그램을 켜면 처음 LEARN_FRAMES장(자동차가 없는 빈 도로)을 모아 기준 사진으로 기억한다.
#   2) 그다음 사진마다 기준 사진과 비교해서, 감지 영역(CAR_ROI) 중 많이 달라진 부분의 비율을 잰다.
#   3) 그 비율이 CAR_AREA_RATIO 이상인 상태가 CONFIRM_SEC초 동안 계속되면 "자동차 도착"으로 판단한다.
#      (장 수가 아니라 시간으로 센다: 카메라는 1초에 30장쯤 찍어서, 5장이면 0.17초라 손만 넣어도 넘어감)
#   4) "자동차 모습"으로 판단 (2026-11-10 변경): 자동차는 검은 차체·회색 바구니·은색 카메라처럼 전부 색이 없다(무채색).
#      그래서 달라진 점 중 "색이 없는 점"만 세서 그 비율로 판단한다 → 살색 손은 빼고 센다.
#      (실제 대회에서는 대기 자세와 자동차 사이가 멀어서 바구니 안 반쪽 공이 안 보일 수 있음 → 공을 꼭 보지 않음)
#      공이 보이면 그것도 자동차 증거로 같이 쓴다 (공 + 크게 바뀜).
#   5) 팔이 움직이면 화면 전체가 흔들리므로(앞 사진과의 차이가 큼) 그동안은 판단하지 않고,
#      팔이 멈추면 1초 뒤 다시 판단한다. 팔 자리가 조금 옮겨졌으면 트랙 선 가장자리만 가는 띠로 바뀌는데,
#      가는 띠는 자동차 모습으로 세지 않고, 3초 멈춰 있으면 빈 도로로 다시 기억한다.
#   6) 정지선 (2026-11-10 추가, STOP_LINE_X): 자동차는 화면 오른쪽에서 들어와 왼쪽으로 간다.
#      자동차 앞쪽 끝(왼쪽 끝)이 정지선을 넘어야 "자동차 같음"으로 센다 → 속도·모양이 달라도 늘 같은 자리에서 정지 요청.
#      그래야 자동차가 비슷한 곳에 서서, A의 바구니 맞추기(locate_basket)가 첫 자리에서 바로 바구니를 찾는다.
#   7) 오른쪽 진입 확인 (2026-11-10 추가, ENTRY_CHECK): 그림자도 "색 없는 넓적한 덩어리"라 자동차 모습으로 세진다
#      (실제 트랙 실측: 사람 그림자만으로 자동차 모습 +33%). 자동차는 늘 화면 오른쪽 끝부터 조금씩 들어오고,
#      그림자는 화면 가운데·왼쪽에 한꺼번에 생긴다 → "오른쪽 띠에 먼저 나타난 덩어리"만 자동차로 센다.
#   - 자동차 모양·색을 몰라도 되고, 그리퍼 날처럼 늘 보이는 것은 기준 사진에 들어가서 무시된다.
#   - 자동차가 없을 때는 기준 사진을 아주 천천히 갱신해서, 조명이 조금씩 바뀌어도 따라간다.
#
# 주의:
#   - 로봇팔이 "대기 자세"로 가만히 있을 때만 맞다. 팔이 움직이면 화면 전체가 바뀌어서 감지가 틀린다.
#   - 켤 때 카메라 아래에 자동차·사람 손이 없어야 한다 (그게 기준 사진이 되므로).
#
# 사용 예 (로봇팔 Docker 컨테이너 안):
#   python3 car_detect.py --camera           ← 빈 도로를 기억한 뒤, 자동차가 오면 "자동차 도착!" 출력
#   python3 car_detect.py --camera --save    ← 도착 순간 사진 저장 (달라진 곳을 빨갛게 표시)
#   python3 car_detect.py --camera --stop    ← 카메라가 자동차를 봤을 때(도착)만 정지 요청을 보내고, "멈췄음"이 올 때까지
#                                               1초마다 다시 보내며 기다림 (ROS 2 필요, 실제 자동차와 시험할 때)
#   python3 car_detect.py --camera --stop --result success
#                                            ← 위 + 자동차가 멈추면 LOAD_SIM_SEC초 뒤 결과를 보내서 자동차를 다시 출발시킴
#                                               (팔 없이 "감지 → 정지 → 출발"을 한 번에 시험. 자동차는 상차를 한 번만 받으므로
#                                                다시 하려면 자동차 프로그램을 껐다 켜야 함)
#   python3 car_detect.py --camera --debug   ← 공을 못 잡을 때: 3초마다 "왜 탈락했는지" 출력 + 사진 저장
#   (--camera로 켜면 기본으로 내 컴퓨터에 카메라 창이 뜬다: 바뀐 곳 빨강, 공 초록 동그라미, 상태 글자.
#    도착해도 안 끝나고 자동차가 떠나면 다시 기다림. Ctrl+C로 끄면 화면 창도 스스로 닫힘)
#   python3 car_detect.py --camera --no-view ← 화면 없이 (도착하면 바로 끝남)
# 끝낼 때는 Ctrl+C
#
# A(연주)의 run_mission.py에서 쓰는 법 (카메라는 A의 BallEye가 이미 열어 둔 것을 같이 쓴다):
#   detector = CarDetector()
#   detector.learn(eye.frames(LEARN_FRAMES))     ← 대기 자세 + 자동차 없을 때 빈 도로 기억
#   detector.update(eye.frame())[0]              ← 도착했는지 (CONFIRM_SEC 확인 포함, 한 번 True면 reset() 전까지 True)
#   detector.present(eye.frame())                ← 지금 자동차가 있는지 (떠났는지 볼 때)
#   detector.reset()                             ← 자동차가 떠난 뒤 다음 자동차를 기다리기 전에

import sys
import time

import cv2
import numpy as np

import color_config as color_cfg   # 공 색 범위 (색 인식과 같은 기준)
from color_detect import (BLUE, RED, color_mask, open_camera, read_frame,  # 카메라 열기·읽기·사진 저장은 색 인식과 같이 쓴다
                          save_snapshot, skip_warmup)

# ===== 자동차 감지 설정 (실측해서 바꿀 값) =====
LEARN_FRAMES = 20          # 빈 도로 기준 사진을 만들 때 모을 장수
DIFF_THRESHOLD = 35        # 기준 사진과 밝기 차이가 이보다 크면 "달라진 점"  # TODO: 실기 확인 필요
CAR_AREA_RATIO = 0.25      # 전체 변화(색 상관없이)가 이 비율 이상 + 반쪽 공이 보이면 "자동차 같음" (공이 보일 때의 경로)
                           # 2026-11-10 실측: 자동차 도착 때 37~41% (차체+회색 바구니), 손+빨간 볼펜 12~16% → 25%로 거름
CONFIRM_SEC = 0.3          # "자동차 같음"이 이 시간(초) 동안 계속돼야 도착 (1.5→0.5: 손·LED·볼펜은 색·크기·모양 기준이 이미 거름)
                           # 0.5→0.3 (2026-11-16, #95): 자동차 0.5 m/s 에서 0.5초 확인이 끝났을 때 앞쪽 끝이 이미 97px.
                           #   카메라 약 14장/초 → 0.3초 = 약 4장 (#95 제안 0.2~0.3 중 착각을 더 거르는 쪽)
                           # 너무 길면 자동차가 그만큼 더 지나가서 멈춤 → C의 APPROACH 속도와 맞춰 조정  # TODO: 실기 확인 필요
BG_UPDATE_RATE = 0.02      # 자동차가 없을 때 기준 사진을 새 사진 쪽으로 얼마나 섞을지 (조명 변화 따라가기)
BG_UPDATE_MAX_RATIO = 0.03 # 달라진 비율이 이보다 작을 때만 섞음 (자동차가 들어오는 중 5~25%일 때 섞으면 자동차가 빈 도로에 묻힘)
CAR_ROI = (0.0, 0.32, 1.0, 1.0)  # 감지 영역 (왼쪽, 위, 오른쪽, 아래 비율). 자동차가 지나가는 도로 부분만
                           # 2026-11-17 새 대기 자세(#121): 위쪽 0~0.3 은 초록 바닥·경계선(자동차 안 지나감),
                           #   자동차는 대부분 0.65 아래로 지나감 → 위를 0.32 로 내리고 아래를 1.0 까지 넓힘
                           #   그 대신 아래쪽 그리퍼는 CAR_IGNORE_BOX 로 뺀다. 예전 자세 값: (0.0, 0.0, 1.0, 0.65)
                           # TODO: 실기 확인 필요 (자동차 지나갈 때 car-like 값 보고 CAR_SHAPE_RATIO·MAX 다시 정하기)

# 그리퍼 빼기 (2026-11-17 추가, #121): 카메라가 그리퍼에 달려 있어 그리퍼가 화면 왼쪽 아래 늘 같은 자리에 보인다.
#   그리퍼는 회색이라 그림자·밝기로 '바뀜'이 잡히면 자동차 모습으로 세지고, 왼쪽 끝(약 156px)이
#   도착 구간(STOP_LINE_MIN_X~STOP_LINE_X) 안이라 자동차 없이 도착으로 볼 수 있다 → 이 네모 안의 '바뀜'은 지운다.
#   잰 값: 새 대기 자세 빈 도로 화면에서 그리퍼 약 x 94~274px, y 339~480px → 조금 넉넉히
#   (A의 BASKET_IGNORE_BOX (0.15, 0.75, 0.50, 1.0) 와 비슷한 자리지만 그리퍼 윗부분이 0.75 위로 나와 있어 위를 0.66 으로)
#   None 이면 끔 (예전과 같음)
CAR_IGNORE_BOX = (0.13, 0.66, 0.47, 1.0)   # (왼쪽, 위, 오른쪽, 아래 비율)  # TODO: 실기 확인 필요

# ===== 밝기 보정 (2026-11-16 추가): 카메라 자동 밝기 때문에 바닥 전체가 '달라짐'으로 보이는 문제 =====
# 실기: 검은 자동차가 화면에 크게 들어오면 카메라가 스스로 화면 전체를 밝게 찍는다 → 자동차 없는 바닥·집게까지
#       기준 사진과 달라져 '전체 변화 84%, 앞쪽 끝 0px'. (자동차 그림자 속 바닥만 우연히 원래 밝기와 같아져 안 바뀜)
# 방법: 자동차가 지나가지 않는 곳(BRIGHT_REF_ROI)의 밝기를 기준 사진과 비교해서
#       그 비율만큼 지금 사진 전체 밝기를 되돌린 뒤 비교한다. 색 인식(공 색)은 안 건드린다 (car_detect 안에서만).
BRIGHT_FIX = True                       # False면 예전과 똑같이 (보정 안 함)
BRIGHT_REF_ROI = (0.0, 0.05, 0.7, 0.22) # 밝기 기준 영역 (왼쪽, 위, 오른쪽, 아래 비율) = 화면 위 초록 바닥 (자동차 안 지나감)
                                        # 2026-11-17 새 대기 자세(#121): 예전 기준(화면 아래 35%)으로 자동차가 지나가서
                                        #   자동차가 들어오면 보정 배율이 x1.23 → x1.41 로 흔들림 → 초록 바닥으로 옮김
                                        #   오른쪽 0.7 까지만: 그 오른쪽은 경계선이 꺾이고 위쪽에 검은 물건이 보임
                                        #   예전 자세 값: (0.0, 0.65, 1.0, 1.0)  # TODO: 실기 확인 필요
BRIGHT_GAIN_MIN = 0.6                   # 보정 배율 한계: 이 밖이면 이상한 상황(손·그림자로 기준 영역이 가려짐 등)이라 한계까지만
BRIGHT_GAIN_MAX = 1.6

# ===== 자동차 감지 화면 (2026-11-16 추가): arm-auto(run_mission) 중에도 감지 화면 보기 =====
# 연주님 run_mission 이 CarDetector 를 쓰면, 감지할 때마다 이 화면(빨간 달라진 곳·보라색 앞쪽 끝·정지선·숫자)을
# 별도 주소로 띄운다. 연주님 코드는 안 바꿔도 된다. '자동차 안 왔는데 도착' 같은 착각을 눈으로 확인하는 용도.
# Pi 안에서만 열림(localhost) → 노트북 VS Code(Remote-SSH)가 자기 컴퓨터로 연결해서 보여 줌. 와이파이에 공개 안 됨.
# 대회 때 노트북 연결이 문제 되면 None 으로 끈다 (감지 자체는 그대로)  # TODO: 대회 전 팀 확인
DETECT_VIEW_PORT = 8081   # 화면 주소 http://localhost:8081  (None 이면 끔). arm-auto 화면(8080)과 겹치지 않게
DETECT_VIEW_SEC = 0.2     # 화면을 몇 초마다 새로 그릴지 (자주 그리면 Pi 가 바빠져 감지가 늦어질 수 있음)
STANDALONE_VIEW = False   # car_detect.py --camera 로 직접 켤 때는 자기 화면(8080)이 있으니 이 화면은 안 띄움

# ===== 도착 증거 남기기 (2026-11-16 추가): '자동차가 화면에 없는데 도착' 원인 찾기 =====
# 실기: 차가 안 보이는데 '자동차 도착 (자동차 모습 33%, 전체 변화 56%, 반쪽 공 안 보임)' → 자동차가 엉뚱한 곳에서 멈춤.
# 도착이라고 판단한 순간 판단 숫자를 한 줄로 찍고, 사진 3장을 snapshots/ 에 저장한다 (저장소에는 안 올라감, .gitignore)
#   arrive_*  : 도착 순간 (바뀐 곳 빨강·앞쪽 끝 보라 선·숫자)
#   start_*   : '자동차 같음'이 처음 시작된 사진 (무엇 때문에 시작됐는지)
#   empty_*   : 그때 쓰던 빈 도로 기준 사진 (흑백)
# 사진 저장은 한 번에 0.1초 안쪽이라 정지 요청이 거의 안 늦어진다. 문제 생기면 False 로 끈다
SAVE_ARRIVAL = True

# ===== 반쪽 공 확인 설정 (자동차가 들어오면 바구니 안 반쪽 공이 카메라에 보임) =====
CAR_SAT_MAX = 70           # 진하기(S)가 이보다 작으면 "색 없는 점"(검정·회색·은색) → 자동차 모습으로 셈 (손 S 96~117은 빠짐)  # TODO: 실기 확인 필요
CAR_DARK_V_MAX = 80        # 밝기(V)가 이보다 작은 '아주 어두운 점'도 진하기와 상관없이 자동차 모습으로 셈. None 이면 끔 (예전과 같음)
                           # 2026-11-17 새 대기 자세(#121) 녹화: 검은 차체가 보라 도로 조명에 '어두운 진한 보라'(밝기 56~78, 진하기 중간 약 150)로
                           #   찍혀 S<70 에서 빠짐 → 바뀐 곳의 16~18%만 자동차로 세져 car-like 0~4% (도착 판단 0번)
                           #   같은 녹화로 계산: 빈 도로 0%, 자동차 들어올 때 12~19% (V<100 이면 14~23%), 상한 45%보다 훨씬 아래
                           #   손(살색)·빨간 공은 밝아서 여전히 빠짐. 그림자·검은 옷은 세질 수 있음 → 오른쪽 진입·상한 45%·150px 규칙이 거름
                           # TODO: 실기 확인 필요
CAR_SOLID_PX = 25           # 이 크기(픽셀)보다 가는 변화는 지움: 팔이 살짝 옮겨지면 트랙 선 가장자리가 가는 띠로 바뀜 (자동차는 넓적한 덩어리)  # TODO: 실기 확인 필요
CAR_SHAPE_RATIO = 0.07     # 자동차 모습(색 없는 넓적한 변화)이 감지 영역의 이 비율 이상이면 "자동차 같음"
                           # 2026-11-10 실제 트랙 실측: 자동차만 있을 때 7~10% → 12%를 못 넘어 그림자가 더해질 때까지 늦게 감지(2.3초)
                           # → 7%로 낮춤 (그림자는 오른쪽 진입 확인 ENTRY_CHECK가 거름)  # TODO: 대회장에서 다시 확인
CAR_KEEP_FACTOR = 0.75     # "자동차 같음"이 한 번 시작되면 기준의 75%(7%→약 5%)까지 떨어져도 계속 자동차로 봄
                           # (2026-11-10 실측: 자동차 모습이 12.0~12.9%로 기준 근처를 오가서 확인이 계속 처음부터 → 도착까지 3.6초)
# 사람 거르기 (2026-11-16 추가): 자동차보다 큰 변화는 자동차가 아니라고 본다
#   실기 11-16: 차가 화면에 없는데 자동차 모습 33%(전체 56%)로 도착 → 차를 따라 걷는 사람·그림자로 추정
#   (검은 바지·그림자는 색이 없고, 자동차처럼 오른쪽에서 들어와서 다른 거름망을 다 통과함)
#   자동차 실측: 자동차만 7~10%(11-10), 상차 자리 도착 때 20%(11-16) → 그 사이 27%를 넘으면 사람·그림자로 봄
#   주의: 자동차 옆에 사람이 같이 서 있으면 합쳐서 넘어 자동차도 못 알아봄 → 대회 때 팔 카메라 근처에 서지 않기
#   도착 기록([car_detect] 도착 판단)의 '자동차 모습' 값을 보고 조정한다. 문제 생기면 None 으로 끄면 예전과 같음
#   2026-11-16 저녁 0.27 → 0.45: 진짜 자동차가 들어오는 동안 28~29%(그림자 포함)로 '무시'돼 정지 요청이 안 나감
#   (기록: 자동차 연결 직후 '자동차 모습 29%/28%/28% > 상한 27% → 무시'). 20%는 도착 순간 값이라 들어오는 중 최댓값보다 작았음.
#   진짜 자동차를 놓치면(정지 안 함) 상차 자체를 못 하므로, 확실히 자동차보다 큰 것(밝기 변화 56~82%)만 거름.
#   33~37% 착각은 이 값으로 못 거름 → 잔상 지우기(STUCK_SEC)·다시 기억과 자동차 쪽 '직진 표지판 전 무시'가 막음
CAR_SHAPE_MAX = 0.45       # TODO: 실기 확인 필요. 진짜 자동차 '들어오는 중 최댓값'(8081 화면 car-like)보다 크게
CHECK_BALL = False         # True면 반쪽 공이 꼭 보여야 도착 (예전 방식). False면 자동차 모습(색 없는 변화)만으로도 도착
CAR_BALL_MIN_AREA_PX = 1500  # 공 덩어리가 이 넓이(픽셀) 이상이어야 함 (A와 같은 값: 자동차 빨간 LED 거르기)  # TODO: 실기 확인 필요
CAR_RED_S_MIN = 145        # 빨간 덩어리는 가운데 진하기(S)가 이 이상이어야 공. 2026-11-09 실측: 빨간 공 178, 손 98~117 → 중간값  # TODO: 경기장 조명에서 다시 확인
CAR_BALL_MAX_AREA_PX = 30000  # 이보다 크면 공이 아님 (카메라 바로 앞의 손 등)  # TODO: 실기 확인 필요
CAR_BALL_MIN_FILL = 0.35   # 덩어리가 자기를 감싸는 원을 이만큼 채워야 함. 실측: 도착 때 공 0.51~0.94
                           # (자동차가 들어오는 중 초승달처럼 보일 땐 0.27 → 공이 더 보이면 통과). 가는 볼펜 등은 거름
CAR_BALL_MAX_ASPECT = 3.0  # 긴 변 / 짧은 변이 이보다 크면 공이 아님 (볼펜·막대처럼 길쭉한 빨간 물건)
# 화면 가장자리에 닿아 잘린 덩어리는 모양이 덜 동그랗게 계산되므로 느슨하게 본다
# (2026-11-10 실측: 오른쪽 끝에서 들어오는 빨간 공 동그란 정도 0.22~0.34, 길쭉 2.7~4.1 / 볼펜 0.07~0.13, 10~16)
CAR_EDGE_MIN_FILL = 0.2
CAR_EDGE_MAX_ASPECT = 5.0
# ===== 빈 도로 다시 기억하기 (팔이 대기 자세로 돌아올 때 자리가 조금 달라지는 문제) =====
# 2026-11-10 실측: 팔을 접었다가 대기 자세로 다시 보내면 자동차가 없어도 달라진 비율 34~35%가 계속 나옴
# → "크게 바뀌었는데 공은 없고, 화면이 가만히 있는" 상태가 RELEARN_SEC 동안 계속되면 지금 화면을 빈 도로로 다시 기억
RELEARN_SEC = 3.0          # 이만큼(초) 가만히 있으면 다시 기억  # TODO: 실기 확인 필요
STILL_MOTION = 2.0         # 앞 사진과의 평균 밝기 차이가 이보다 작으면 "가만히 있음" (움직이는 자동차·손은 큼)
# 팔(카메라)이 움직이는지는 화면 변화로 짐작하지 않고, 팔 프로그램이 set_arm_moving()으로 직접 알려 준다.
#   예전(~11-10)에는 "앞 사진과 차이 > 12면 팔이 움직이는 중"으로 짐작했는데, 자동차가 들어올 때도
#   화면이 크게 바뀌어서 팔이 가만히 있는데도 감지를 1초 넘게 쉬었다 → 정지 요청이 늦어 자동차가 지나감.
#   연주님 run_mission은 팔이 대기 자세에 멈춰 있을 때만 update()를 부르므로 따로 알려 줄 것도 없다.
# '자동차 같음'(car?)인데 앞쪽 끝이 안 움직이면 자동차가 아님 (2026-11-16 저녁 실기 화면: 차·사람 없는데
#   오른쪽 바닥이 26초째 car?, 앞쪽 끝 404px 그대로, 밝기 보정 x0.98 → 빈 도로 사진에 무언가(자동차 등)가 찍혀 있던 '잔상')
#   진짜 자동차는 정지 요청 전까지 계속 움직이므로 앞쪽 끝이 STUCK_MOVE_PX 안에서 STUCK_SEC 동안 그대로면 빈 도로를 다시 기억
STUCK_SEC = 4.0            # TODO: 실기 확인 필요
STUCK_MOVE_PX = 15         # 앞쪽 끝이 이 픽셀보다 덜 움직이면 '그대로'
# 잔상 지우기를 켜 두는 때 (2026-11-16 사용자 결정): 잔상은 빈 도로를 기억할 때(켤 때·자동차가 떠난 직후) 차가 덜 빠져서 생긴다
#   → 빈 도로를 기억한 뒤 GHOST_WINDOW_SEC 동안만 켠다. 그 뒤에 서 있는 차(횡단보도 등)를 바닥으로 기억하지 않게.
#   예외: 앞쪽 끝이 STOP_LINE_MIN_X 보다 왼쪽(0px 등)인 덩어리는 자동차일 수 없어 언제든 지운다
#         (안 지우면 그 덩어리가 계속 '가장 왼쪽'이라 진짜 자동차 앞쪽 끝을 가려서 도착을 못 함)
GHOST_WINDOW_SEC = 20.0    # TODO: 실기 확인 필요
CAMERA_SETTLE_SEC = 1.0    # 팔이 "멈췄다"고 알려 준 뒤 흔들림이 가라앉을 때까지 기다리는 시간
PRINT_INTERVAL_SEC = 0.5   # 카메라 시험 때 상태를 몇 초마다 보여 줄지
LOAD_SIM_SEC = 3.0         # --result 시험: 자동차가 멈춘 뒤 결과를 보내기까지 기다리는 시간 (상차하는 척)

# ===== 정지선 (2026-11-10 추가): 자동차가 매번 같은 자리에서 감지되게 =====
# 자동차는 화면 오른쪽 → 왼쪽으로 들어온다. 앞쪽 끝(왼쪽 끝)이 STOP_LINE_X보다 왼쪽에 와야 도착 자리로 본다.
# 재는 법: 대기 자세에서 자동차를 "여기서 멈추면 좋겠다"는 자리보다 조금 앞에 두고(멈추는 데 밀리는 거리만큼),
#          --camera 화면/터미널의 "앞쪽 끝 x" 값을 여기에 넣는다.
# 앞쪽 끝 아래 한계 (2026-11-16 저녁 실기 기록으로 추가): 정지선 검사가 '앞쪽 끝 ≤ 287px'만 봐서 0px도 통과했음
#   진짜 자동차 도착 때 앞쪽 끝: 253·271·269·269px (18:11·18:41·18:51·19:03, 정지선을 막 넘은 자리)
#   착각 도착 때 앞쪽 끝: 0·0·0·0px (18:05·18:12·18:27·20:13, 밝기 보정 x0.60~0.92 = 화면 왼쪽 끝까지 한꺼번에 바뀜)
#   자동차는 오른쪽에서 들어와 정지선을 넘는 순간 도착하므로, 그 순간 앞쪽 끝이 왼쪽 끝에 있을 수 없다
#   → 앞쪽 끝이 STOP_LINE_MIN_X ~ STOP_LINE_X 사이일 때만 도착. None 이면 끔 (예전과 같음)
#   예외 (2026-11-16 21:53, 자동차 0.5 m/s): 이번 car? 동안 앞쪽 끝이 STOP_LINE_MIN_X 이상에 있었으면(오른쪽에서 지나옴) 왼쪽이어도 도착
STOP_LINE_MIN_X = 150      # TODO: 실기 확인 필요 (진짜 253~271px 보다 넉넉히 왼쪽, 착각 0px 보다 오른쪽)
STOP_LINE_X = 330          # 정지선 x 픽셀 (None이면 끔). 이전 값: 287 → 417 → 290 → 360 → 310 → 330
                           # 2026-11-17 밤 새 대기 자세(#121) 시험값: 그리퍼 빼기 네모(x 83~300) 안은 안 보여서
                           #   자동차 앞쪽 끝이 네모 오른쪽 옆(약 313px)에 멈춘 것처럼 재짐 → 310 이면 그리퍼를 다 지나간 뒤(4px)에야 도착
                           #   → 네모 오른쪽 끝(300)보다 오른쪽인 330. 밀림·좋은 자리는 새 화면에서 다시 재야 함  # TODO: 실기 확인 필요
                           # (아래 기록은 예전 대기 자세 화면 기준)
                           # 2026-11-17 오후 (자동차 속도 4.5, 290 실기 1번): 정지 요청 237px → 155px 밀려 82px 에 섬
                           #   좋은 자리 약 124 + 밀림 약 155 + 판단 늦음 약 30 ≈ 310
                           #   360 은 오전처럼 약 210 밀릴 때 값이라, 지금 속도에선 약 175px 에 서서 목표를 지나침
                           #   1판으로 정한 값 → 몇 판 더 보고 밀림 평균으로 다시 확인  # TODO: 실기 확인 필요
                           # 2026-11-17 290 실기 4번: 정지 요청 253~267px → 174~237px(평균 약 210) 밀려 23~93px 에 섬
                           #   → 좋은 자리(117~131)보다 왼쪽, 팔의 바구니 자리 가늠이 14~53칸 빗나가 맞추기 3~5번(4~10초)
                           #   좋은 자리 약 124 + 밀림 약 210 + 판단 늦음 약 30 ≈ 360
                           #   어제 밀림 136 → 오늘 210: 자동차 진입 속도가 바뀐 듯 (C 확인 필요)  # TODO: 실기 확인 필요
                           # 2026-11-17 (#95 연주님 실기): 417 은 계산 실수 — 267px 은 '좋은 자리'가 아니라 예전에 정지 요청을 보낸 자리였고,
                           #   거기서 밀려 선 117~131px 이 진짜 좋은 자리 → 밀리는 거리를 두 번 더했음
                           #   417 실기(22:29): 도착 판단 376px → 136px 밀려 240px 에 섬 → 바구니가 팔 끝 근처, 맞추기 6번
                           #   좋은 자리 약 124 + 밀림 136 + 정지선 넘은 뒤 판단까지 약 30 ≈ 290 (연주님 제안 260~300)
                           #   밀리는 거리는 자동차 속도에 따라 바뀜 → 속도 단계가 바뀌면 다시 맞춤  # TODO: 실기 확인 필요
# ===== 오른쪽 진입 확인 (2026-11-10 추가): 그림자 거르기 =====
ENTRY_CHECK = True         # True면 화면 오른쪽에서 들어온 덩어리만 자동차로 봄. 문제 생기면 False로 끄면 예전과 같음
ENTRY_RIGHT_FRAC = 0.8     # 감지 영역의 오른쪽 20% 띠 = 자동차가 들어오는 입구  # TODO: 팔 실제 자리에서 확인
ENTRY_MIN_RIGHT = 0.03     # 비어 있던 띠의 이 비율 이상에 자동차 모습이 보이면 "들어오기 시작"
ENTRY_MAX_RIGHT = 0.5      # 비어 있던 띠가 한 장 만에 이보다 많이 차면 자동차가 아님 (화면 전체가 한꺼번에 어두워짐 등)
ENTRY_CLEAR_RATIO = 0.005  # 자동차 모습이 화면에서 거의 다 사라지면(0.5% 미만) "들어옴" 기록을 지움
FRONT_BLOB_KEEP = 0.3      # 앞쪽 끝은 "자동차 덩어리"에서만 잰다: 가장 큰 덩어리의 30% 이상 되는 덩어리만 자동차로 봄
                           # (2026-11-10 실측: 화면 왼쪽 끝의 작은 변화 때문에 앞쪽 끝이 6~16px로 튀었음 — 실제 자동차는 336px)


def to_gray(frame):
    """비교하기 쉽게 흑백 + 살짝 흐리게 (자잘한 잡티·카메라 떨림 줄이기)."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(gray, (21, 21), 0)


def roi_slice(shape):
    """CAR_ROI 비율을 실제 픽셀 범위로 바꾼다."""
    h, w = shape[:2]
    left, top, right, bottom = CAR_ROI
    return slice(int(top * h), int(bottom * h)), slice(int(left * w), int(right * w))


def ignore_rect(shape):
    """CAR_IGNORE_BOX(그리퍼 빼기) 비율을 픽셀 (x1, y1, x2, y2)로. 끄면 None."""
    if CAR_IGNORE_BOX is None:
        return None
    h, w = shape[:2]
    left, top, right, bottom = CAR_IGNORE_BOX
    return int(left * w), int(top * h), int(right * w), int(bottom * h)


def find_ball(frame, changed_mask=None, report=None):
    """사진에서 반쪽 공(빨강/파랑)을 찾는다. 찾으면 ("RED"/"BLUE", x, y, 반지름), 없으면 None.
    changed_mask를 주면 "달라진 곳" 근처에서만 찾는다 (늘 있는 빨강·파랑 물건은 제외).
    색 범위는 B의 color_config(RED_RANGES / BLUE_RANGES)를 같이 쓴다.
    report에 빈 리스트를 주면 큰 덩어리마다 "왜 통과/탈락했는지"를 글로 채운다 (--debug)."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    near = None
    if changed_mask is not None:
        near = cv2.dilate(changed_mask, np.ones((15, 15), np.uint8))   # 달라진 곳을 조금 넓혀서 테두리까지 포함
    best, best_area = None, 0.0
    for color, ranges in ((RED, color_cfg.RED_RANGES), (BLUE, color_cfg.BLUE_RANGES)):
        mask = color_mask(hsv, ranges)                       # 그 색인 점만 흰색으로
        if near is not None:
            mask = cv2.bitwise_and(mask, near)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))   # 자잘한 점 지우기
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in sorted(contours, key=cv2.contourArea, reverse=True):
            area = cv2.contourArea(c)
            (x, y), r = cv2.minEnclosingCircle(c)
            fill = area / (np.pi * r * r) if r > 0 else 0.0
            rw, rh = cv2.minAreaRect(c)[1]                    # 덩어리를 감싸는 (기울어질 수 있는) 가장 작은 네모
            aspect = max(rw, rh) / max(min(rw, rh), 1.0)      # 길쭉한 정도 (공은 1~2, 볼펜은 5 이상)
            bx, by, bw, bh = cv2.boundingRect(c)
            fh, fw = mask.shape[:2]
            at_edge = bx <= 1 or by <= 1 or bx + bw >= fw - 1 or by + bh >= fh - 1   # 화면 끝에 닿아 잘렸는지
            min_fill = CAR_EDGE_MIN_FILL if at_edge else CAR_BALL_MIN_FILL
            max_aspect = CAR_EDGE_MAX_ASPECT if at_edge else CAR_BALL_MAX_ASPECT
            blob = np.zeros(mask.shape, np.uint8)
            cv2.drawContours(blob, [c], -1, 255, -1)
            h_med, s_med, v_med = (int(np.median(hsv[..., i][blob > 0])) for i in range(3))   # 덩어리 가운데 색
            if area < CAR_BALL_MIN_AREA_PX:
                reason = f"너무 작음 (기준 {CAR_BALL_MIN_AREA_PX} 이상)"        # 빨간 LED 등
            elif area > CAR_BALL_MAX_AREA_PX:
                reason = f"너무 큼 (기준 {CAR_BALL_MAX_AREA_PX} 이하)"          # 카메라 앞의 손 등
            elif fill < min_fill:
                reason = f"덜 동그람 (기준 {min_fill} 이상{', 가장자리' if at_edge else ''})"   # 팔·옷
            elif aspect > max_aspect:
                reason = f"너무 길쭉함 (기준 {max_aspect} 이하{', 가장자리' if at_edge else ''}, 볼펜 등)"
            elif color == RED and s_med < CAR_RED_S_MIN:
                reason = f"빨강이 옅음 (진하기 기준 {CAR_RED_S_MIN} 이상, 손·피부)"
            else:
                reason = "통과"
            if report is not None and area >= 200 and len(report) < 6:
                report.append(f"{color} 덩어리: 넓이 {int(area)}px, 동그란 정도 {fill:.2f}, 길쭉 {aspect:.1f}, "
                              f"색 H {h_med} S {s_med} V {v_med}, 위치 ({int(x)}, {int(y)}) → {reason}")
            if reason != "통과":
                continue
            if area > best_area:
                best, best_area = (color, int(x), int(y), int(r)), area   # 가장 큰 것 하나
    return best


def front_edge(area, x0=0):
    """자동차 모습 그림에서 앞쪽(왼쪽) 끝 x. 떨어져 있는 작은 덩어리(그림자·잡티)는 빼고 큰 덩어리들만 본다."""
    n, _, stats, _ = cv2.connectedComponentsWithStats(area)     # 이어진 덩어리마다 넓이·위치
    if n <= 1:
        return None                                             # 덩어리 없음 (0번은 배경)
    sizes = stats[1:, cv2.CC_STAT_AREA]
    big = sizes >= sizes.max() * FRONT_BLOB_KEEP                # 가장 큰 덩어리와 비슷하게 큰 것만 = 자동차
    return int(stats[1:, cv2.CC_STAT_LEFT][big].min()) + x0     # 그중 가장 왼쪽


class CarDetector:
    """빈 도로 사진과 비교해서 자동차 도착을 판단한다."""

    def __init__(self):
        self.background = None      # 빈 도로 기준 사진 (흑백, 소수점 값)
        self.streak = 0             # "자동차 같음"이 몇 장 연속인지 (화면 표시용)
        self.since = None           # "자동차 같음"이 처음 시작된 시각 (초)
        self.ball = None            # 마지막으로 찾은 반쪽 공 (색, x, y, 반지름) — 표시용
        self.arrived = False        # 도착으로 확정했는지
        self.prev_gray = None       # 바로 앞 사진 (가만히 있는지 보려고)
        self.still_since = None     # "바뀌었는데 공 없음 + 가만히"가 시작된 시각
        self.relearned = 0          # 빈 도로를 다시 기억한 횟수 (화면 표시용)
        self.camera_moving = False  # 팔(카메라)이 움직이는 중이라 판단을 멈췄는지 (set_arm_moving으로만 바뀜)
        self.settle_since = None    # 팔이 "멈췄다"고 알려 준 시각 (CAMERA_SETTLE_SEC 뒤 판단 다시 시작)
        self.motion = 0.0           # 앞 사진과의 평균 밝기 차이 (--debug 표시용)
        self.all_ratio = 0.0        # 색 상관없이 달라진 비율 (--debug 표시용)
        self.front_x = None         # 자동차 앞쪽 끝(왼쪽 끝) x 픽셀 (정지선 판단·화면 표시용)
        self.right_ratio = 0.0      # 오른쪽 입구 띠에서 자동차 모습 비율
        self.entered = False        # 오른쪽에서 들어온 덩어리가 있는지 (그림자 거르기)
        self.comm_note = ""         # --stop 시험: 통신 상태 글자 (화면 표시용)
        self.stop_sent_x = None     # --stop 시험: 정지 요청을 보낸 순간의 앞쪽 끝 x
        self.right_empty = True     # 바로 앞 사진에서 오른쪽 입구 띠가 비어 있었는지
        self.gain = 1.0             # 마지막 밝기 보정 배율 (1.0 = 보정 없음, 표시용)
        self._view = None           # 감지 화면 (DETECT_VIEW_PORT, 처음 필요할 때 켬)
        self._view_failed = False   # 감지 화면을 못 켰으면 다시 시도하지 않음 (감지는 계속)
        self._next_view = 0.0       # 다음에 화면을 그릴 시각
        self.learned_at = None      # 빈 도로를 마지막으로 기억한 시각 (도착 기록용)
        self._start_frame = None    # '자동차 같음'이 처음 시작된 사진 (도착 기록용)
        self._next_big_note = 0.0
        self._next_left_note = 0.0  # '앞쪽 끝 너무 왼쪽' 글을 다음에 찍을 수 있는 시각
        self._next_entry_note = 0.0 # '오른쪽 입구로 들어온 걸 못 봄' 글을 다음에 찍을 수 있는 시각
        self._ghost_until = None    # 이 시각까지만 잔상 지우기 (learn() 에서 정함)
        self._stuck_x = None        # car? 동안 앞쪽 끝 기준 위치 (안 움직이면 잔상)
        self._seen_right = False    # 이번 car? 동안 앞쪽 끝이 STOP_LINE_MIN_X 이상(오른쪽)에 한 번이라도 있었는지
        self._stuck_since = None   # '사람·그림자로 보고 무시' 글을 다음에 찍을 수 있는 시각

    def _push_view(self, frame, car, now):
        """감지 화면에 지금 판단을 그려 보낸다 (DETECT_VIEW_SEC 마다). 실패해도 감지에는 영향 없음."""
        if DETECT_VIEW_PORT is None or STANDALONE_VIEW or self._view_failed or now < self._next_view:
            return
        self._next_view = now + DETECT_VIEW_SEC
        try:
            if self._view is None:
                from camera_stream import LiveView      # 필요할 때만 가져옴 (시험 코드가 웹 서버 없이도 돌게)
                self._view = LiveView(port=DETECT_VIEW_PORT)
                print(f"[car_detect] 자동차 감지 화면: http://localhost:{DETECT_VIEW_PORT}/ (VS Code가 노트북으로 연결)", flush=True)
            self._view.update(draw_status(frame, self, car, self.arrived, now))
        except Exception as e:                          # 포트가 이미 쓰이는 중 등
            self._view_failed = True
            print(f"[car_detect] 감지 화면을 못 켰어요 ({e}). 감지는 그대로 계속합니다", flush=True)

    def learn(self, frames, now=None):
        """빈 도로 사진 여러 장의 평균을 기준 사진으로 기억한다. now: 시험용 시각 (보통은 안 줌)."""
        grays = [to_gray(f).astype(np.float32) for f in frames]
        self.background = np.mean(grays, axis=0)
        self.streak, self.since, self.arrived = 0, None, False
        self.learned_at = time.time()
        self._ghost_until = (time.time() if now is None else now) + GHOST_WINDOW_SEC   # 이때까지만 잔상 지우기

    def _gray(self, frame):
        """비교용 흑백 사진. BRIGHT_FIX면 카메라 자동 밝기로 바뀐 만큼 되돌린다 (기준 영역 밝기를 빈 도로와 맞춤)."""
        gray = to_gray(frame).astype(np.float32)
        self.gain = 1.0
        if not BRIGHT_FIX or self.background is None:
            return gray
        h, w = gray.shape[:2]
        left, top, right, bottom = BRIGHT_REF_ROI
        ys, xs = slice(int(top * h), int(bottom * h)), slice(int(left * w), int(right * w))
        now_level = float(np.median(gray[ys, xs]))                # 지금 기준 영역 밝기 (가운데값: 일부가 가려져도 덜 흔들림)
        base_level = float(np.median(self.background[ys, xs]))    # 빈 도로 때 같은 영역 밝기
        if now_level < 5.0:                                       # 거의 깜깜하면 (카메라 가림 등) 보정하지 않음
            return gray
        self.gain = float(np.clip(base_level / now_level, BRIGHT_GAIN_MIN, BRIGHT_GAIN_MAX))
        return gray * self.gain                                   # 밝아진 만큼 어둡게 (어두워졌으면 밝게)

    def changed_ratio(self, frame):
        """감지 영역 중 기준 사진과 많이 달라진 점의 비율 (0~1)과 달라진 점 표시 그림."""
        gray = self._gray(frame)
        diff = cv2.absdiff(gray, self.background)
        mask = (diff > DIFF_THRESHOLD).astype(np.uint8) * 255
        box = ignore_rect(mask.shape)
        if box is not None:                       # 그리퍼 자리의 '바뀜'은 지움 (자동차로도, 전체 변화로도 안 셈)
            x1, y1, x2, y2 = box
            mask[y1:y2, x1:x2] = 0
        ys, xs = roi_slice(mask.shape)
        area = mask[ys, xs]
        return cv2.countNonZero(area) / area.size, mask

    def car_mask(self, frame, mask):
        """달라진 점 중 "색 없는(또는 아주 어두운) 넓적한 덩어리"(= 자동차 모습)만 남긴 그림 (감지 영역만)."""
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
        sat, val = hsv[..., 1], hsv[..., 2]
        plain_px = sat < CAR_SAT_MAX                       # 색 없는 점 (검정·회색·은색)
        if CAR_DARK_V_MAX is not None:
            plain_px |= val < CAR_DARK_V_MAX               # 아주 어두운 점도 (검은 차체가 진한 보라로 찍혀도)
        plain = cv2.bitwise_and(mask, plain_px.astype(np.uint8) * 255)
        plain = cv2.morphologyEx(plain, cv2.MORPH_OPEN, np.ones((CAR_SOLID_PX, CAR_SOLID_PX), np.uint8))   # 가는 띠는 지우고 넓적한 덩어리만
        ys, xs = roi_slice(mask.shape)
        return plain[ys, xs], xs.start

    def car_ratio(self, frame, mask):
        """달라진 점 중 "색 없는 점"(검정·회색·은색 = 자동차 모습)의 비율. 살색 손·빨간 물건은 빠진다."""
        area, _ = self.car_mask(frame, mask)
        return cv2.countNonZero(area) / area.size

    def _car_like(self, frame, ratio, mask, use_line=True, keep=False):
        """(자동차 같은지, 자동차 모습 비율, 공). use_line=False면 정지선은 안 봄 (떠났는지 볼 때).
        keep=True면 이미 자동차로 보고 있는 중이라 기준을 CAR_KEEP_FACTOR만큼 낮춰 봐준다 (기준 근처에서 끊기지 않게)."""
        area, x0 = self.car_mask(frame, mask)
        car = cv2.countNonZero(area) / area.size
        self.front_x = front_edge(area, x0)          # 자동차 덩어리의 앞쪽(왼쪽) 끝
        strip = area[:, int(area.shape[1] * ENTRY_RIGHT_FRAC):]   # 오른쪽 입구 띠
        self.right_ratio = cv2.countNonZero(strip) / strip.size
        ball = find_ball(frame, mask) if ratio >= CAR_AREA_RATIO else None
        if CHECK_BALL:
            like = ratio >= CAR_AREA_RATIO and ball is not None
        else:
            need = CAR_SHAPE_RATIO * (CAR_KEEP_FACTOR if keep else 1.0)
            like = car >= need or (ratio >= CAR_AREA_RATIO and ball is not None)
        if use_line and STOP_LINE_X is not None:
            like = like and self.front_x is not None and self.front_x <= STOP_LINE_X   # 앞쪽 끝이 정지선을 넘었을 때만
        return like, car, ball

    def held_sec(self, now=None):
        """"자동차 같음"이 지금까지 몇 초째 계속되는지."""
        if self.since is None:
            return 0.0
        return (time.time() if now is None else now) - self.since

    def update(self, frame, now=None):
        """사진 한 장을 넣고 (지금 도착 확정인지, 달라진 비율)을 돌려준다. now: 찍은 시각(초), 시험용."""
        now = time.time() if now is None else now
        if self.background is None:
            raise RuntimeError("먼저 learn()으로 빈 도로를 기억해야 해요")
        ratio, mask = self.changed_ratio(frame)
        self.all_ratio = ratio
        big_change = ratio >= CAR_AREA_RATIO
        gray = self._gray(frame)                     # 밝기 보정한 사진 (기준 사진 갱신·다시 기억도 보정한 것으로)
        motion = float(np.mean(cv2.absdiff(gray, self.prev_gray))) if self.prev_gray is not None else 0.0
        self.prev_gray = gray
        self.motion = motion
        # 팔 프로그램이 "움직이는 중"이라고 알려 줬으면 판단만 멈춘다 (화면 전체가 흔들려서 엉뚱하게 "자동차"로 볼 수 있음).
        # "멈췄다"고 알려 준 뒤에는 CAMERA_SETTLE_SEC만 기다렸다가 다시 판단한다.
        # 멈춘 뒤 다시 기억하지는 않는다: 빨리 들어온 자동차까지 빈 도로로 기억해 버릴 수 있어서.
        # 팔 자리가 옮겨진 경우는 아래 "공도 자동차 모습도 없이 RELEARN_SEC 멈춰 있음" 규칙이 다시 기억한다.
        if self.camera_moving and not self.arrived:
            self.streak, self.since, self.ball = 0, None, None
            if self.settle_since is not None and now - self.settle_since >= CAMERA_SETTLE_SEC:
                self.camera_moving, self.settle_since = False, None   # 다시 판단 시작 (이번 사진부터)
            else:
                return self.arrived, 0.0
        # 정지선은 여기서 보지 않는다: "자동차 같음" 확인(CONFIRM_SEC)은 정지선 전에 미리 끝내 두고,
        # 앞쪽 끝이 정지선을 넘는 "그 순간" 바로 도착 → 확인하는 동안 자동차가 더 가 버리지 않음 (빠른 차일수록 더 감)
        car_like, car, self.ball = self._car_like(frame, ratio, mask, use_line=False,
                                                    keep=self.since is not None or self.arrived)   # 자동차 모습(색 없는 변화) 또는 공
        # 오른쪽 진입 확인: 비어 있던 오른쪽 입구 띠에 덩어리가 "조금" 나타나면 "들어옴" (자동차는 끝부터 조금씩 들어옴).
        # 그림자처럼 가운데·왼쪽에 생기거나, 띠가 한 장 만에 확 차는 것(화면 전체가 어두워짐)은 "들어옴"이 아니다.
        if car < ENTRY_CLEAR_RATIO:
            self.entered = False
        elif not self.entered and self.right_empty and ENTRY_MIN_RIGHT <= self.right_ratio <= ENTRY_MAX_RIGHT:
            self.entered = True
        self.right_empty = self.right_ratio < ENTRY_MIN_RIGHT
        if ENTRY_CHECK and not self.entered and self.since is None and not self.arrived:
            # 2026-11-18 추가: 여기서 막힐 때 기록이 없어서, 자동차가 왔는데 입구를 놓친 건지 알 수 없었다 → 글만 남긴다 (동작은 그대로)
            #   사람·그림자 크기(상한 초과)는 바로 아래 '사람·그림자로 보고 무시' 글이 따로 찍히므로 여기서는 뺀다
            not_too_big = CAR_SHAPE_MAX is None or car <= CAR_SHAPE_MAX
            if car_like and not_too_big and now >= self._next_entry_note:
                print(f"[car_detect] 자동차 모습 {car:.0%} 인데 오른쪽 입구로 들어온 걸 못 봄 → 도착으로 안 봄 "
                      f"(오른쪽 입구 {self.right_ratio:.0%}, 전체 변화 {ratio:.0%}, 밝기 보정 x{self.gain:.2f}, 앞쪽 끝 {self.front_x}px)", flush=True)
                self._next_entry_note = now + 2.0    # 같은 글을 2초에 한 번만
            car_like = False
        # 사람 거르기: 자동차보다 큰 변화(사람·그림자)는 자동차로 세지 않는다 (도착 판단에만. 떠났는지 볼 때는 안 씀)
        too_big = CAR_SHAPE_MAX is not None and car > CAR_SHAPE_MAX and not self.arrived
        if too_big:
            if car_like and now >= self._next_big_note:
                print(f"[car_detect] 자동차 모습 {car:.0%} > 상한 {CAR_SHAPE_MAX:.0%} → 사람·그림자로 보고 무시 "
                      f"(전체 변화 {ratio:.0%}, 밝기 보정 x{self.gain:.2f}, 움직임 {motion:.1f})", flush=True)
                self._next_big_note = now + 2.0      # 같은 글을 2초에 한 번만
            car_like = False
        if car_like:
            self.streak += 1
            if self.since is None:
                self.since = now         # "자동차 같음"이 시작된 시각 기억
                self._seen_right = False # 새로 셀 때마다 '오른쪽에 있었음'도 처음부터
                if SAVE_ARRIVAL:
                    self._start_frame = frame.copy()   # 무엇 때문에 시작됐는지 도착 때 같이 저장
        else:
            self.streak, self.since = 0, None   # 한 장이라도 끊기면 처음부터 다시 셈
        if ratio < BG_UPDATE_MAX_RATIO:
            # 거의 안 바뀌었을 때만 기준 사진을 아주 조금씩 새 사진에 맞춤 (조명이 서서히 바뀌는 것 따라가기)
            cv2.accumulateWeighted(gray, self.background, BG_UPDATE_RATE)
        # 2026-11-16: big_change(25% 이상)일 때만 다시 기억하던 것을 '조금씩 따라가기(3%)로 못 고치는 변화'면 모두로 넓힘.
        #   16:41 실기: 바닥 20%가 달라진 채 가만히 있었는데 25% 미만이라 다시 기억도, 조금씩 따라가기도 안 돼서 착각이 계속 남음.
        #   오른쪽에서 '들어온' 덩어리(entered)·도착한 자동차(arrived)는 빼므로 진짜 자동차는 다시 기억하지 않는다.
        # 2026-11-16 저녁 실기: 밝기가 바뀌어 자동차 모습 63%가 1분 가까이 계속 '무시'만 됨 → 다시 기억을 안 함.
        #   오른쪽부터 바뀌어 '들어옴'(entered)이 켜진 채라 아래 조건에서 빠졌기 때문. 그동안은 진짜 자동차가 와도
        #   합쳐서 27%를 넘어 못 알아봄 → 자동차보다 큰 변화(too_big)는 '들어옴'이어도 가만히 있으면 다시 기억한다.
        if (ratio >= BG_UPDATE_MAX_RATIO and not car_like and not self.arrived
                and (not self.entered or too_big) and motion < STILL_MOTION):
            # 바뀌었는데 자동차는 아니고 화면이 가만히 있음 → 팔 자리가 조금 달라졌거나 밝기가 바뀐 것
            if self.still_since is None:
                self.still_since = now
            elif now - self.still_since >= RELEARN_SEC:
                self.background = gray.copy()        # 지금 화면을 빈 도로로 다시 기억
                self.still_since = None
                self.relearned += 1
                print(f"[car_detect] 바뀐 채 {RELEARN_SEC:.0f}초 가만히 있음 (전체 변화 {ratio:.0%}) "
                      f"→ 지금 화면을 빈 도로로 다시 기억 ({self.relearned}번째)", flush=True)
        else:
            self.still_since = None
        # 잔상 지우기: car? 인데 앞쪽 끝이 STUCK_SEC 동안 그대로 → 자동차가 아님 → 지금 화면을 빈 도로로
        # 빈 도로를 기억한 직후(GHOST_WINDOW_SEC)이거나, 앞쪽 끝이 STOP_LINE_MIN_X 보다 왼쪽일 때만 (서 있는 차 보호)
        ghost_time = self._ghost_until is not None and now <= self._ghost_until
        far_left = STOP_LINE_MIN_X is not None and self.front_x is not None and self.front_x < STOP_LINE_MIN_X
        if self.since is not None and not self.arrived and self.front_x is not None and (ghost_time or far_left):
            if self._stuck_x is None or abs(self.front_x - self._stuck_x) > STUCK_MOVE_PX:
                self._stuck_x, self._stuck_since = self.front_x, now
            elif now - self._stuck_since >= STUCK_SEC:
                print(f"[car_detect] car? 인데 앞쪽 끝이 {STUCK_SEC:.0f}초째 {self.front_x}px 그대로 "
                      f"(자동차 모습 {car:.0%}, 밝기 보정 x{self.gain:.2f}) → 자동차 아님, 빈 도로 다시 기억", flush=True)
                self.background = gray.copy()
                self.relearned += 1
                self.streak, self.since, self.entered = 0, None, False
                self._stuck_x = self._stuck_since = None
        else:
            self._stuck_x = self._stuck_since = None
        # 2026-11-16 21:53 실기: 0.5 m/s 진짜 자동차가 0.5초 확인 동안 앞쪽 끝 97px 까지 가서 아래 규칙에 막혀 정지 요청 안 나감.
        #   밝기 착각은 처음부터 왼쪽 끝(0px 등)이지만, 진짜 자동차는 오른쪽(150px 이상)에서 지나온다.
        #   → 이번 car? 동안 앞쪽 끝이 STOP_LINE_MIN_X 이상에 한 번이라도 있었으면 왼쪽이어도 도착으로 본다.
        if (self.since is not None and STOP_LINE_MIN_X is not None and self.front_x is not None
                and self.front_x >= STOP_LINE_MIN_X):
            self._seen_right = True          # 오른쪽에 있었던 것 기억 (since 가 끊기면 새로 셀 때 지워짐)
        past_line = STOP_LINE_X is None or (self.front_x is not None and self.front_x <= STOP_LINE_X)
        if (past_line and STOP_LINE_MIN_X is not None and self.front_x is not None
                and self.front_x < STOP_LINE_MIN_X and self.since is not None and not self.arrived
                and not self._seen_right):   # 오른쪽에서 지나온 자동차는 막지 않음
            # 정지선 넘었는데 앞쪽 끝이 너무 왼쪽(0px 등) = 화면 왼쪽 끝까지 바뀜 → 자동차가 아님 (밝기 변화 등)
            past_line = False
            if now >= self._next_left_note:
                print(f"[car_detect] 앞쪽 끝 {self.front_x}px < {STOP_LINE_MIN_X}px (화면 왼쪽까지 바뀜, 자동차 모습 {car:.0%}, "
                      f"밝기 보정 x{self.gain:.2f}) → 자동차 아님, 도착으로 안 봄", flush=True)
                self._next_left_note = now + 2.0
        if self.since is not None and now - self.since >= CONFIRM_SEC and past_line and not self.arrived:
            self.arrived = True
            if SAVE_ARRIVAL:
                self._record_arrival(frame, car, now)   # 도착 순간 판단 숫자·사진 (착각 원인 찾기)
        self._push_view(frame, car, now)             # 감지 화면 (arm-auto 중에도 보이게)
        return self.arrived, car

    def _record_arrival(self, frame, car, now):
        """도착이라고 판단한 순간의 숫자를 한 줄로 찍고 사진 3장을 저장한다. 실패해도 감지에는 영향 없음."""
        try:
            ok = self.learned_at is not None and now >= self.learned_at   # 시험에서 가짜 시각을 쓰면 '?'
            since_learn = f"{now - self.learned_at:.1f}초" if ok else "?"
            print(f"[car_detect] 도착 판단: 자동차 모습 {car:.0%} (기준 {CAR_SHAPE_RATIO:.0%}), 전체 변화 {self.all_ratio:.0%}, "
                  f"밝기 보정 x{self.gain:.2f}, 앞쪽 끝 {self.front_x}px (정지선 {STOP_LINE_X}), "
                  f"오른쪽 입구 {self.right_ratio:.0%}, 확인 {self.held_sec(now):.1f}초, "
                  f"빈 도로 기억 뒤 {since_learn}, 다시 기억 {self.relearned}번", flush=True)
            save_snapshot(draw_status(frame, self, car, True, now), "arrive")
            if self._start_frame is not None:
                save_snapshot(self._start_frame, "start")
            save_snapshot(np.clip(self.background, 0, 255).astype(np.uint8), "empty")
        except Exception as e:
            print(f"[car_detect] 도착 기록 저장 실패 ({e}). 감지는 그대로 계속합니다", flush=True)

    def present(self, frame):
        """지금 이 사진에 자동차가 있어 보이는지만 본다 (시간 확인 없음, 기준 사진도 안 바꿈).
        자동차가 "떠났는지" 볼 때 쓴다: update()는 한 번 도착하면 reset() 전까지 계속 True라서."""
        if self.background is None:
            raise RuntimeError("먼저 learn()으로 빈 도로를 기억해야 해요")
        ratio, mask = self.changed_ratio(frame)
        like, car, _ball = self._car_like(frame, ratio, mask, use_line=False, keep=True)   # 이미 와 있는 자동차라 낮춘 기준
        self._push_view(frame, car, time.time())     # 자동차가 떠나는 동안에도 감지 화면 갱신
        return like

    def set_arm_moving(self, moving, now=None):
        """팔 프로그램이 팔(카메라)이 움직이기 시작/멈춘 것을 직접 알려 준다.
        moving=True  : 지금부터 판단을 쉰다 (화면이 흔들려서 엉뚱하게 "자동차"로 볼 수 있음)
        moving=False : CAMERA_SETTLE_SEC 뒤부터 다시 판단한다 (멈춘 직후 흔들림이 가라앉을 때까지)
        팔이 대기 자세에 멈춰 있을 때만 update()를 부른다면 이 함수는 안 불러도 된다 (기본은 "멈춰 있음")."""
        now = time.time() if now is None else now
        if moving:
            self.camera_moving, self.settle_since = True, None
        elif self.camera_moving and self.settle_since is None:
            self.settle_since = now

    def reset(self):
        """자동차가 떠난 뒤 다음 자동차를 기다릴 때 쓴다 (기준 사진은 그대로)."""
        self.streak, self.since, self.arrived = 0, None, False
        self.camera_moving, self.settle_since = False, None
        self.entered = False
        # right_empty 는 그대로 둔다 (2026-11-16 고침, 연주님 분석): 예전에는 True("오른쪽 입구는 비어 있었다")로
        # 가정해서, 착각으로 정지 요청 → 10초 답 없음 → reset() 뒤 오른쪽에 가만히 있던 착각 덩어리를
        # '방금 들어온 자동차'로 보고 0.5초 만에 또 도착 → 껐다 켜기 전까지 무한 반복 (16:41 실기).
        # 마지막으로 본 화면 그대로 두면, 입구가 한 번 비었다가 새로 들어와야만 '들어옴'이 된다.


def draw_changes(frame, mask, ball=None):
    """달라진 곳을 빨갛게 덮고, 감지 영역을 노란 네모로, 찾은 반쪽 공을 초록 동그라미로 그린 복사본."""
    out = frame.copy()
    out[mask > 0] = (0.5 * out[mask > 0] + 0.5 * np.array([0, 0, 255])).astype(np.uint8)
    ys, xs = roi_slice(out.shape)
    cv2.rectangle(out, (xs.start, ys.start), (xs.stop - 1, ys.stop - 1), (0, 255, 255), 2)
    box = ignore_rect(out.shape)
    if box is not None:                                      # 그리퍼 빼기 = 주황 네모 (이 안은 안 봄)
        cv2.rectangle(out, (box[0], box[1]), (box[2] - 1, box[3] - 1), (0, 128, 255), 2)
    if ball is not None:
        _, x, y, r = ball
        cv2.circle(out, (x, y), r, (0, 255, 0), 3)           # 반쪽 공 = 초록 동그라미
    return out


def draw_status(frame, det, ratio, arrived, now):
    """--view 화면: 바뀐 곳(빨강)·공(초록 동그라미) 위에 상태 글자를 얹은 그림.
    (OpenCV 글자는 한글이 안 나와서 영어로 쓴다)"""
    out = draw_changes(frame, det.changed_ratio(frame)[1], det.ball)
    ball = det.ball[0] if det.ball is not None else "none"
    if arrived:
        line, color = "CAR ARRIVED" + (f" - {det.comm_note}" if det.comm_note else ""), (0, 255, 0)
    elif det.since is not None:
        line, color = f"car? {det.held_sec(now):.1f}/{CONFIRM_SEC}s", (0, 255, 255)
    else:
        line, color = "waiting for car", (255, 255, 255)
    h = out.shape[0]
    if STOP_LINE_X is not None:                                            # 정지선 = 하늘색 세로선
        cv2.line(out, (STOP_LINE_X, 0), (STOP_LINE_X, h), (255, 255, 0), 2)
    # 보라색 선은 '자동차 같음'(car?)이거나 도착했을 때만 그린다 (2026-11-16 사용자: 자동차가 아닌데도 떠서 헷갈림).
    # front_x 는 색 없는 변화 덩어리만 있어도 계산되므로, 평소 값은 아래 글자에만 '(not car)'로 남긴다.
    tracking = arrived or det.since is not None
    if det.front_x is not None and tracking:                               # 자동차 앞쪽 끝 = 보라색 세로선
        cv2.line(out, (det.front_x, 0), (det.front_x, h), (255, 0, 255), 2)
    cv2.rectangle(out, (0, 0), (out.shape[1], 86), (0, 0, 0), -1)          # 글자 뒤 검은 띠
    cv2.putText(out, line, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
    cv2.putText(out, f"car-like {ratio:.0%} (need {CAR_SHAPE_RATIO:.0%})  all {det.all_ratio:.0%}  ball: {ball}  gain x{det.gain:.2f}"
                + ("  ARM MOVING" if det.camera_moving else ""), (10, 52),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    front = "-" if det.front_x is None else f"{det.front_x}px" + ("" if tracking else " (not car)")
    if det.stop_sent_x is not None and det.front_x is not None:   # 밀리는 거리 = 정지 요청 때 x - 지금 x
        front += f" (sent {det.stop_sent_x}, slid {det.stop_sent_x - det.front_x}px)"
    line_txt = "off (STOP_LINE_X = None)" if STOP_LINE_X is None else f"{STOP_LINE_X}px"
    entry = "" if not ENTRY_CHECK else ("   from right: yes" if det.entered else "   from right: no")
    cv2.putText(out, f"car front x: {front}   stop line: {line_txt}{entry}", (10, 78),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 1)
    return out


def wait_spin(comm, sec):
    """sec초 동안 통신 메시지를 처리하면서 기다린다 (그냥 sleep하면 메시지를 못 받음)."""
    import rclpy
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(comm, timeout_sec=0.05)


def stop_car(comm, det, result=None):
    """[--stop] 카메라가 자동차를 봤을 때만 부른다: 정지 요청 → "멈췄음" 기다림(1초마다 재전송)
    → result가 있으면 LOAD_SIM_SEC 뒤 결과 전송(ACK까지 재전송) → 자동차 출발."""
    det.comm_note = "STOP SENT"
    det.stop_sent_x = det.front_x                   # 정지 요청 순간의 앞쪽 끝 (멈춘 뒤 위치와 비교 → 밀리는 거리)
    print(f"정지 요청 순간 자동차 앞쪽 끝 x = {det.front_x if det.front_x is not None else '-'}px (멈춘 뒤 아래 '앞쪽 끝 x'와의 차이 = 밀리는 거리)")
    comm.request_stop()
    if not comm.wait_car_stopped():                 # 10초 안에 "멈췄음"이 안 오면
        det.comm_note = "NO STOP REPLY"
        print("자동차가 멈췄다는 답이 없어요 → 실제였다면 팔을 움직이면 안 돼요")
        return
    det.comm_note = "CAR STOPPED"
    print("자동차가 완전히 멈췄어요 (실제였다면 여기서 팔이 공을 실음)")
    if result is None:
        return
    print(f"(시험) {LOAD_SIM_SEC}초 뒤 '{result}'를 보내서 자동차를 출발시킵니다")
    wait_spin(comm, LOAD_SIM_SEC)
    ok = comm.send_result(result)
    det.comm_note = f"{result.upper()} ACK" if ok else "NO ACK"
    print("자동차가 결과를 받았어요 → 출발" if ok else "ACK를 못 받았어요 (자동차는 자체 대기 시간 뒤 출발)")


def run_on_camera(save=False, send_stop=False, debug=False, view=None, result=None):
    """빈 도로를 기억한 뒤 자동차를 기다린다. Ctrl+C로 안전하게 끝난다.
    view(camera_stream.LiveView)를 주면 내 컴퓨터로 화면을 보내고, 도착해도 끝내지 않고
    자동차가 떠나면 다시 기다린다 (여러 번 시험하기 좋게).
    (직접 켤 때는 이 화면(8080)이 있으니 CarDetector 의 감지 화면(DETECT_VIEW_PORT)은 안 띄운다)
    send_stop=True면 도착했을 때만 정지 요청을 보낸다. result("success"/"fail")를 주면 멈춘 뒤 결과도 보낸다."""
    global STANDALONE_VIEW
    STANDALONE_VIEW = True                          # 이 함수가 자기 화면을 띄우므로 감지 화면(8081)은 끔
    comm = None
    if send_stop:                                   # --stop: 실제로 정지 요청을 보낼 때만 ROS 2를 켬
        # 통신 노드는 카메라보다 먼저 만든다: 빈 도로를 기억하는 몇 초 동안 자동차와 서로 찾아 둬야
        # 첫 정지 요청이 사라지지 않음 (2026-11-10 실측: 켜자마자 보낸 첫 메시지는 매번 사라졌음)
        import rclpy
        from arm_comm import ArmComm
        rclpy.init()
        comm = ArmComm()
    cap = open_camera()
    if not cap.isOpened():
        print("카메라를 열 수 없음")
        return
    try:
        skip_warmup(cap)
        print(f"빈 도로 기억 중... 카메라 아래에 자동차·손이 없게 해 주세요 ({LEARN_FRAMES}장)")
        frames = []
        while len(frames) < LEARN_FRAMES:
            f = read_frame(cap)
            if f is None:
                return                              # 카메라 끊김 → 끝냄 (finally에서 정리)
            frames.append(f)
            if view is not None:
                view.update(f)
        det = CarDetector()
        det.learn(frames)
        print("기억 완료. 자동차를 기다립니다 (Ctrl+C로 종료)")
        next_print = 0.0
        last_debug = -99.0   # --debug: 마지막으로 판정 이유를 출력한 시각
        change_start = None   # --debug: 화면이 크게 바뀌기 시작한 시각
        next_view = 0.0
        announced = False   # "자동차 도착!"을 이미 알렸는지 (--view에서 계속 돌 때)
        relearn_seen = 0    # 다시 기억한 횟수 (바뀌면 알림)
        gone = 0            # --view: 자동차가 안 보인 장 수 (떠났는지 판단)
        while True:
            frame = read_frame(cap)
            if frame is None:
                break                               # 카메라 끊김 → 끝냄 (finally에서 정리)
            if comm is not None:
                import rclpy
                rclpy.spin_once(comm, timeout_sec=0.0)   # 기다리는 동안에도 통신 메시지 처리 (자동차와 계속 서로 보이게)
            arrived, ratio = det.update(frame)
            if det.relearned != relearn_seen:
                relearn_seen = det.relearned
                print(f"공 없이 화면이 {RELEARN_SEC}초 동안 바뀐 채 멈춰 있어서 빈 도로를 다시 기억했어요 ({relearn_seen}번째)")
            now = time.time()
            if now >= next_print:
                moving = ", 팔 움직이는 중(판단 멈춤)" if det.camera_moving else ""
                print(f"자동차 모습 {ratio:.1%} (기준 {CAR_SHAPE_RATIO:.0%}, 전체 변화 {det.all_ratio:.0%}, "
                      f"{det.held_sec(now):.1f}초째 / {CONFIRM_SEC}초 필요, 반쪽 공 {det.ball[0] if det.ball is not None else '안 보임'}, "
                      f"움직임 {det.motion:.1f}{moving}, 밝기 보정 x{det.gain:.2f}, 앞쪽 끝 x {det.front_x if det.front_x is not None else '-'}"
                      f"{'' if not ENTRY_CHECK else (', 오른쪽 진입 O' if det.entered else ', 오른쪽 진입 X')}"
                      f"{'' if STOP_LINE_X is None else f' / 정지선 {STOP_LINE_X}'})")
                next_print = now + PRINT_INTERVAL_SEC
            entering = det.all_ratio >= CAR_AREA_RATIO and det.since is None and not arrived   # 바뀌었는데 공은 아직 인정 안 함
            if entering and change_start is None:
                change_start = now                      # 화면이 크게 바뀌기 시작한 시각 (느린 원인 찾기용)
            if det.all_ratio < CAR_AREA_RATIO:
                change_start = None
            if debug and now - last_debug >= (0.3 if entering else 3.0):
                # --debug: 들어오는 중(바뀌었는데 공 미인정)에는 0.3초마다, 그 밖에는 3초마다 판정 이유
                report = []
                mask = det.changed_ratio(frame)[1]
                ball = find_ball(frame, mask, report)
                since_change = f" (변화 시작 {now - change_start:.1f}초 뒤)" if change_start is not None else ""
                print(f"  [debug]{since_change} " + ("\n  [debug] ".join(report) if report else
                      "빨강/파랑 덩어리 없음 → 색 기준(color_config의 RED/BLUE_RANGES) 밖일 수 있음"))
                if not entering:                        # 사진은 3초마다만 (너무 많이 쌓이지 않게)
                    save_snapshot(draw_changes(frame, mask, ball), "car_debug")
                last_debug = now
            if view is not None and now >= next_view:   # 1초에 15장까지만 그려서 보냄
                view.update(draw_status(frame, det, ratio, arrived, now))
                next_view = now + 1 / 15
            if arrived and not announced:
                waited = f" (화면 변화 시작부터 {now - change_start:.1f}초)" if change_start is not None else ""
                print(f"자동차 도착!{waited}")
                announced = True
                if save:
                    save_snapshot(draw_changes(frame, det.changed_ratio(frame)[1], det.ball), "car_arrived")
                if comm is not None:
                    if view is not None:            # 정지 요청 전에 "도착" 화면을 먼저 보여 줌
                        view.update(draw_status(frame, det, ratio, arrived, now))
                    stop_car(comm, det, result)     # 1.8 통신: 카메라가 자동차를 봤을 때만 정지 요청
                if view is None:
                    break                           # 화면 보기가 아니면 여기서 끝
            if arrived and view is not None:        # --view: 자동차가 떠나면 다시 기다림
                gone = 0 if det.present(frame) else gone + 1
                if gone >= 15:
                    print("자동차가 떠났어요. 다시 기다립니다")
                    det.reset()
                    det.comm_note, det.stop_sent_x = "", None
                    announced, gone = False, 0
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        cap.release()                               # 어떤 경우에도 카메라를 놓아준다
        if view is not None:
            view.stop()
        if comm is not None:
            import rclpy
            comm.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    args = sys.argv[1:]
    if args and args[0] == "--camera":
        live = None
        if "--no-view" not in args:                 # 기본으로 내 컴퓨터에 카메라 화면 (--no-view면 안 띄움)
            from camera_stream import LiveView
            live = LiveView(lan="--lan" in args)
        result = args[args.index("--result") + 1] if "--result" in args else None
        if result is not None and (result not in ("success", "fail") or "--stop" not in args):
            print("--result는 --stop과 같이, success 또는 fail로 써요 (예: --stop --result success)")
            sys.exit(1)
        run_on_camera(save="--save" in args, send_stop="--stop" in args, debug="--debug" in args,
                      view=live, result=result)
    else:
        print("사용법: python3 car_detect.py --camera [--save] [--stop [--result success|fail]] [--debug] [--no-view] [--lan]")
