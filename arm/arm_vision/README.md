# arm/arm_vision — 로봇팔 비전·통신 (B 담당)

| 항목 | 내용 |
|---|---|
| 담당 | B (태연) |
| 수정 권한 | **B만 수정**한다. 다른 팀원은 읽기만 하고, 고칠 일이 있으면 B에게 알린다. |
| 맡은 폴더 | `arm/arm_vision/`, `interfaces/` |
| 겸임 | 통신 약속 관리자 |
| 하는 일 | 자동차 감지, 바구니 안 반쪽 공 색(빨강/파랑) 인식, 정지 요청·상차 결과 전송 |
| 관련 감점 | 색 오인식 -20, 로봇팔이 자동차를 스스로 감지해야 함(로봇 3) |

## 맡은 일

- 카메라로 자동차를 스스로 감지 (사람이 시작 신호를 주지 않음)
- 자동차 회색 바구니 안 **반쪽 공**의 색(빨강/파랑) 인식 — 오인식 시 -20
  - 2026-11-09 결정: 원래 포스트잇이었으나 빛 반사 때문에 반으로 자른 공으로 바뀜
  - 색 → 받침대에서 집을 공 위치: 빨강 = `LEFT`, 파랑 = `RIGHT` (로봇팔 기준, 고정 위치)
- 정지 요청(`/arm/stop_request`) 전송, 정지 확인(`/car/stopped`) 수신
- 상차 결과(`/arm/load_result`) 전송, ACK 올 때까지 1초마다 재전송
- `interfaces/topics.py` 관리 (바꿀 때는 팀 합의)

## 지켜야 할 약속

- 토픽 이름은 `interfaces/topics.py`의 상수를 쓴다.
- 상차 관련 4개 토픽은 QoS를 RELIABLE로 설정한다.
- `/car/stopped`를 받기 전에는 팔을 자동차 쪽으로 움직이지 않는다.

## 파일 목록

대회용 자동 실행(`arm-auto` = A의 `run_mission.py`)이 **가져다 쓰는 파일**은 고치면 바로 대회 동작이 바뀐다. 고치기 전에 A(연주)에게 알린다.

| 파일 | 하는 일 | 대회 |
|---|---|---|
| `car_detect.py` | 빈 도로 사진과 비교해 자동차 도착을 스스로 감지, 정지선(`STOP_LINE_X`) | ✅ 사용 (`CarDetector`) |
| `color_detect.py` | 반쪽 공 색(빨강/파랑) 판단, 카메라 열기·읽기 | ✅ 사용 (A의 `arm_eye`) |
| `ball_detect.py` | 받침대 위 빨간·파란 공의 화면 위치 찾기 | ✅ 사용 (A의 `arm_eye`가 공 집을 때) |
| `color_config.py` | 색 기준값·카메라 주소·대기 시간 등 숫자 모음 | ✅ 사용 |
| `arm_comm.py` | 자동차와 ROS 2 통신 (정지 요청 → 정지 확인 → 결과 전송, ACK까지 재전송) | ✅ 사용 (`ArmComm`) |
| `camera_guard.py` | 카메라 끊김 대책 (아래 설명) | 🔸 `reopen_camera`만 사용 예정 (A 연결 대기, 이슈 #52) |
| `watch_log.sh` | 로봇팔 기록 실시간 보기 (아래 설명) | ❓ 경기 중 노트북으로 봐도 되는지 팀 확인 필요 |
| `camera_stream.py` | 카메라 영상을 내 컴퓨터로 보기 | ❌ 시험용 |
| `measure_color.py` | 조명별 실제 색 값 재기 → 기준값 추천 | ❌ 시험용 |
| `fake_car.py` | 자동차인 척하는 시험 도구 (`arm_comm` 시험) | ❌ 시험용 |

## 카메라 끊김 대책 (`camera_guard.py`, 2026-11-11)

USB가 잠깐 빠졌다 다시 꽂혀도 카메라 사진을 다시 받게 한다. 지금 `run_mission`은 카메라가 한 번 끊기면 옛 연결로 영원히 기다리고, 꺼지지도 않아서 Docker 재시작(`restart: unless-stopped`)도 작동하지 않는다.

| 기능 | 대회 | 이유 (로봇팔 Pi 컨테이너 실기) |
|---|---|---|
| `reopen_camera(cap)`: 프로그램은 그대로, 카메라만 닫고 1초마다 다시 열기 | ✅ 사용 | USB 다시 꽂은 **같은 초**에 다시 열림 |
| `CameraGuard`: 사진이 10초 안 오면 프로그램을 끝내고 Docker가 다시 켜게 | ❌ 미사용 | USB가 빠진 채로 끝나면 Docker가 다시 켜기에 실패하고 포기 → 영영 꺼짐 |
| `startup_notice()`: 다시 켜지면 기록에 "다시 켜졌어요 (n번째)" | ❌ 미사용 | 시험용 표시 |

- 대회에 쓰려면 A가 `arm_eye._read_loop`에서 `reopen_camera`를 불러야 한다 → 이슈 #52
- 숫자는 `color_config.py`의 `CAMERA_REOPEN_SEC`(2초), `CAMERA_REOPEN_RETRY_SEC`(1초)
- 시험 (로봇팔 Pi, **arm-auto를 먼저 끄고**, 카메라만 연결한 시험 컨테이너에서):
  ```bash
  python3 camera_guard.py --reopen   # 실행 중 USB를 뽑았다 꽂으면 ">>> 카메라 다시 열림"이 나와야 한다
  ```
  - ⚠️ 시험 모드는 카메라를 직접 열기 때문에 `arm-auto`와 **같이 켜면 안 된다** (카메라는 한 프로그램만 쓸 수 있음)
  - 시험 뒤에는 시험 컨테이너를 지우고 `docker start arm-auto`로 되돌린다

## 기록 실시간 보기 (`watch_log.sh`)

```bash
bash arm/arm_vision/watch_log.sh                  # arm-auto 기록 보기 (Pi에서, 컨테이너 밖)
bash arm/arm_vision/watch_log.sh cam-guard-test   # 다른 컨테이너 보기
```

- 프로그램이 꺼졌다 다시 켜져도 끊기지 않고 이어서 보여 준다 (`docker logs -f`는 꺼지면 같이 멈춤)
- 색: 🔴 문제 / 🟢 잘 됨 / 🟡 자동차 도착·다시 켜짐 같은 큰 사건
- 카메라·로봇팔 USB를 꽂거나 뽑으면 "🔌 연결됨 / 빠짐"을 바로 표시
- **보기만 한다** (로봇에 명령 안 보냄). `Ctrl+C`는 보기만 멈추고 로봇팔 프로그램은 계속 돈다
- 다른 브랜치에 있어서 파일이 없으면: `git show origin/dev:arm/arm_vision/watch_log.sh > ~/watch_log.sh` 후 `bash ~/watch_log.sh`
