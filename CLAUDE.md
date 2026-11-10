# CLAUDE.md — 로봇카·로봇팔 협동 배송 미션

이 파일은 팀원 4명이 각자 Claude Code로 작업할 때 같은 규칙을 따르도록 만든 공동 지침이다.
Claude는 작업을 시작하기 전에 이 파일 전체를 읽고, 아래 규칙을 우선한다.

---

## 1. 프로젝트 개요

- 자율주행 자동차(MentorPi_Mecanum)가 트랙을 주행하다가 로봇팔(SO-ARM101) 상차 구역에서 멈추면,
  로봇팔이 자동차 바구니의 포스트잇 색(빨강/파랑)을 인식해 같은 색 공을 실어 준다.
- 상차가 끝나면 자동차는 다시 출발해 표지판·신호등·횡단보도·화살표 규칙을 지키며 주차 구역까지 간다.
- 기간: 6일, 매일 09:00–18:00. 야근으로 메우지 않는다.

### 하드웨어 / 환경

| 구분 | 자동차 | 로봇팔 |
|---|---|---|
| 컴퓨터 | Raspberry Pi 5 | Raspberry Pi (자동차와 별도) |
| 미들웨어 | ROS 2 Humble (Docker 컨테이너) | ROS 2 Humble (Docker 컨테이너) |
| 센서 | LiDAR LD19, 카메라 ascamera | 팔 장착 카메라 |
| LED | 차량 확장보드 내장 LED (빵판 사용 안 함) | 없음 |
| 기존 이미지 | `ros:humble-export` | 새로 빌드 (`team/arm`) |

- **ROS_DOMAIN_ID = 4** (팀 고유 번호. 자동차·로봇팔 모두 동일하게 설정)
- 기존 자동차 컨테이너의 기본값이 16으로 되어 있을 수 있으므로, `exec_ros.sh`와 컨테이너 환경변수를 4로 바꿨는지 반드시 확인한다.

---

## 2. 사람별 역할과 폴더 주인

| 담당 | 이름 | 역할 | 폴더 | 겸임 |
|---|---|---|---|---|
| A | 연주 | 로봇팔 동작 (모터, 대기 자세, 공 집기·넣기, 3회 재시도) | `arm/arm_control/` | Docker 관리자 |
| B | 태연 | 로봇팔 비전·통신 (자동차 감지, 포스트잇 색 인식, 정지 요청·결과 전송) | `arm/arm_vision/`, `interfaces/` | 통신 약속 관리자 |
| C | 이름 | 자동차 주행·제어 (모터, 차선, 출발 스위치, 정지·주차, 전체 순서 상태 관리) | `car/car_control/` | Git 관리자 |
| D | 성완 | 자동차 인식·통신 (횡단보도, 화살표, 표지판, 신호등, 자동차 쪽 ROS 2 통신, **LED 전체**) | `car/car_vision/`, `car/car_comm/` | 테스트·채점 관리자 |

### LED는 D 한 사람이 전부 담당한다
- 해당 작업: 2.2(녹/적), 2.5의 노란 LED 점멸, 2.9의 전체 LED 점멸, 2.11(+15 Host 통신)
- C는 LED를 직접 켜지 않는다. 필요한 상태만 `/led_cmd`로 보낸다.
- 녹색/빨간 LED는 D의 노드가 `/cmd_vel`을 감시해 자동으로 바꾼다. 그러면 어떤 이유로 멈추든 규정 4번이 지켜진다.

### Claude가 지킬 폴더 규칙
- **사용자가 맡은 폴더만 수정한다.** 다른 사람 폴더의 파일은 읽기만 하고, 고칠 일이 생기면 무엇을 왜 바꿔야 하는지 정리해서 사용자에게 알린다.
- `interfaces/`는 B만 수정한다. 토픽 이름·메시지 형식을 바꿔야 하면 코드에 반영하지 말고 "팀 합의 필요"라고 알린다.
- `docker/`는 A만 수정한다.
- 작업을 시작할 때 사용자가 A/B/C/D 중 누구인지 모르면 먼저 물어본다.

---

## 3. 미션 규정과 감점 (작업 우선순위 판단 기준)

| 규정 | 내용 | 점수 | 담당 |
|---|---|---|---|
| 주행 1 | 도로 폭 안에서만 주행 | -10 | C |
| 주행 2 | 출발 신호 후 10초 안에 움직이기 | -10 | C |
| 주행 3 | 로봇에 붙은 스위치로 출발 | -5 | C |
| 주행 4 | 움직이면 녹색 ON·빨강 OFF, 멈추면 녹색 OFF·빨강 ON | -5 | D |
| 주행 5 | LED를 Raspberry Pi ↔ Host 통신으로 제어 | **+15** | D |
| 주행 6 | 빨간 네모 표시 횡단보도 앞 정지 후 출발 | -10 | D 인식 + C 주행 |
| 주행 7 | 노면 화살표 인식 → 해당 방향 노란 LED 점멸 → 그 방향 주행 | -10 | D 인식·LED + C 주행 |
| 주행 8 | 교차로 표지판 인식 후 해당 방향 주행 | -10 | D 인식 + C 주행 |
| 주행 9 | 신호등 인식 → 멈춘 뒤 신호에 맞게 주행 | -10 | D 인식 + C 주행 |
| 주행 10 | 정지·주차 구역 라인 안에 정확히 정차 | -10 | C |
| 주행 11 | 주차 완료 후 모든 LED 점멸 | -5 | D (C가 `PARKED` 전송) |
| 주행 12 | Start→Stop 시간 순위 | +15/+10/+5 | 전원 |
| 로봇 2 | 경기 중 사람·노트북의 원격 조종 금지 | - | 전원 |
| 로봇 3 | 로봇팔은 자동차를 스스로 감지 (사람이 시작 신호 안 줌) | - | B |
| 로봇팔 | 포스트잇 색 오인식 | -20 | B |
| 로봇팔 | 1차/2차/3차 실패 | -5/-10/-30 | A |

### 통신 규정에 대해 확인된 사항
- 로봇팔 Pi ↔ 자동차 Pi 통신은 허용된다 (로봇팔은 경기 시스템의 일부).
- 금지되는 "외부 통신"은 사람이나 노트북에 의한 원격 조종을 뜻한다.
- 주행 5번의 "Host"는 별도 PC가 아니라 **자동차 Pi 본체**다.

### 우선순위
**안정성이 먼저, 속도는 그다음.** 실수 한 번(-10)이면 순위 가산점 차이가 거의 사라진다.
먼저 감점 0으로 완주하고, 그다음 구간별로 속도를 올린다.

---

## 4. 통신 약속 (`interfaces/topics.py`, B만 수정)

### 상차 구간 흐름 (확정)

```text
로봇팔(B)                                   자동차(C, D)
카메라로 차 감지 ─── /arm/stop_request ───▶ 정지 (빨간 LED 자동)
                ◀── /car/stopped (True) ─── 완전히 멈춘 뒤 알림
포스트잇 색 인식
공 집기 (최대 3회, A)
결과 전송 ───────── /arm/load_result ─────▶ "success" 또는 "fail"(3회 모두 실패)
                ◀── /car/load_ack ───────── 받은 결과를 되돌려 보냄
(ACK 올 때까지 1초마다 결과 재전송)          출발 (녹색 LED 자동)
```

- 자동차를 멈추는 주체는 **로봇팔**이다. 자동차는 상차 구역을 스스로 알아볼 필요가 없다.
- 로봇팔은 `/car/stopped`를 받기 전에는 팔을 자동차 쪽으로 움직이지 않는다.
- 자동차는 `success`를 받거나, `fail`(3회 실패)을 받으면 출발한다.
- 통신이 끊겨 결과가 오지 않을 때를 대비해 자동차 쪽에 대기 시간 상한을 둔다 (기본 90초, 실측 후 조정).
- 정지 요청을 받는 즉시 로봇팔이 닿는 위치에 서야 하므로, 상차 구역에 다가갈 때는 감속한다 (`APPROACH` 속도).

### topics.py

```python
# interfaces/topics.py  ← B만 수정 (바꾸려면 팀 합의)

ROS_DOMAIN_ID = 4

# ===== 로봇팔 → 자동차 =====
TOPIC_STOP_REQUEST = "/arm/stop_request"   # std_msgs/Empty  : 차 감지 → 정지 요청
TOPIC_LOAD_RESULT  = "/arm/load_result"    # std_msgs/String : "success" | "fail" (3회 모두 실패)

# ===== 자동차 → 로봇팔 =====
TOPIC_CAR_STOPPED  = "/car/stopped"        # std_msgs/Bool   : 완전히 정지하면 True
TOPIC_LOAD_ACK     = "/car/load_ack"       # std_msgs/String : 받은 결과를 그대로 되돌려 보냄

# ===== 자동차 내부 (D → C) =====
TOPIC_SIGN         = "/car/sign"           # std_msgs/String : "STRAIGHT" | "RIGHT" | "PARKING" | "STOP"
TOPIC_CROSSWALK    = "/car/crosswalk"      # std_msgs/Bool   : 빨간 네모 횡단보도 감지
TOPIC_TRAFFIC      = "/car/traffic"        # std_msgs/String : "RED" | "GREEN"
TOPIC_ARROW        = "/car/arrow"          # std_msgs/String : "LEFT" | "RIGHT"
TOPIC_START_SWITCH = "/start_switch"       # std_msgs/Empty  : 출발 스위치 눌림

# ===== 자동차 내부 (C → D, LED) =====
TOPIC_LED_CMD      = "/led_cmd"            # std_msgs/String : "TURN LEFT" | "TURN RIGHT" | "TURN OFF" | "PARKED" | "RESET"

# ===== 대기 시간 =====
CAR_LOAD_TIMEOUT_SEC = 90.0                # 결과가 안 오면 이 시간 뒤 출발 (실측 후 조정)
ACK_RETRY_SEC        = 1.0                 # 로봇팔: ACK 올 때까지 결과 재전송 간격
```

### 통신 코드 작성 규칙
- 토픽 이름을 코드에 문자열로 직접 쓰지 말고 `interfaces/topics.py`의 상수를 쓴다.
- 상차 관련 4개 토픽(`stop_request`, `stopped`, `load_result`, `load_ack`)은 QoS를 **RELIABLE**로 설정한다.

```python
from rclpy.qos import QoSProfile, ReliabilityPolicy
qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
```

---

## 5. LED 구현 메모 (D)

- 빵판이 아니라 **차량 확장보드에 내장된 LED**를 제어한다.
- 내장 LED는 보통 컨테이너 안의 보드 제어 노드에 ROS 토픽을 보내 켠다. 실제 토픽 이름과 메시지 형식은 아직 확인되지 않았으므로 아래로 먼저 확인한다.

```bash
ros2 node list
ros2 topic list | grep -i -E "rgb|led|button|buzzer"
ros2 topic info <LED토픽> -v
ros2 interface show <메시지 타입>
```

- 확인할 것
  - LED가 몇 개인지: 규정 7번의 좌/우 방향 표시가 가능한지 (RGB 2개면 좌우에 노랑(R+G) 하나씩)
  - 확장보드 버튼 토픽이 있는지: 있으면 출발 스위치(규정 3번)로 쓸 수 있는지 C와 상의
  - +15점 구조: Pi 본체(Host)의 프로그램과 컨테이너 ROS 노드가 통신해 LED를 제어하는 형태로 만든다. 세부 구조가 정해지면 이 절을 갱신한다.

---

## 6. 기존 자율주행 코드 복구 (C + D, 1일차)

이전 실습의 차선 주행·표지판 인식 코드가 `ros:humble-export` 이미지 안에 있을 가능성이 높다.
**기존 이미지와 컨테이너는 삭제하거나 덮어쓰지 않는다.**

```bash
# 이미지·컨테이너 확인
docker images
docker ps -a

# 기존 컨테이너 접속
./exec_ros.sh

# 컨테이너 안에서 패키지·코드 찾기
ros2 pkg list
find / -type f \( -name "*.py" -o -name "*.launch.py" \) \
  -not -path "/proc/*" -not -path "/usr/lib/*" -not -path "/opt/ros/*" 2>/dev/null \
  | grep -i -E "lane|line|sign|traffic|light|track|self_driving|yolo"

# 찾은 코드를 Pi 본체로 꺼내기 (컨테이너 이름 예: IntelPi)
docker cp <컨테이너이름>:<찾은 경로> ./recovered/
```

- 찾은 코드는 `recovered/`에 원본 그대로 두고, 필요한 부분만 각자 폴더(`car/car_control/`, `car/car_vision/`)로 옮겨 수정한다.
- 무엇을 어디서 찾았는지 이 절 아래에 기록한다.

### 복구 기록
- `recovered/self_driving/` ← 컨테이너 `/home/ubuntu/ros2_ws/src/example/example/self_driving/` (Pi 본체 `/home/pi/ros2_ws/...`에서 scp)
  - `self_driving.py`: 차선 추종 + yolov5 표지판 반응 (클래스 `go, right, park, red, green, crosswalk`)
  - `lane_detect.py`: 노란 선 검출 (`~/software/lab_tool/lab_config.yaml` LAB 기준값 사용)
  - `self_driving.launch.py`: 카메라 + 모터 컨트롤러 + yolov5 + self_driving 실행
- 원본 그대로 실행했을 때 확인한 한계
  - 우회전·직진 표지판은 인식만 하고 사용하지 않음 → 바깥 원만 돎 (규정 8)
  - 주차 표지판을 한 번 보면 잊지 않아서, 처음 만난 가까운 횡단보도에서 주차함 (규정 10)
  - 횡단보도에서 정지하지 않음, 감속 속도도 보통 속도와 같음 (규정 6)
  - 차선을 놓치면 마지막 명령이 유지될 수 있음, 우회전 -0.45 / 좌회전 최대 0.1로 비대칭 (규정 1)
  - 출발 스위치 없이 실행하면 바로 출발 (규정 2·3)

---

## 7. GitHub 규칙

```text
team-repo/
├── interfaces/          # 통신 약속 (B)
├── arm/
│   ├── arm_control/     # 로봇팔 동작 (A)
│   └── arm_vision/      # 로봇팔 비전·통신 (B)
├── car/
│   ├── car_control/     # 자동차 주행 (C)
│   ├── car_vision/      # 자동차 인식 (D)
│   └── car_comm/        # 자동차 통신·LED (D)
├── docker/              # Dockerfile, docker-compose (A)
├── recovered/           # 기존 이미지에서 꺼낸 원본 코드 (수정 금지)
└── .github/CODEOWNERS   # 폴더별 주인 지정
```

- `main`: 대회용 최종본. 직접 push 금지
- `dev`: 팀 통합용
- `feature/<담당>-<기능>`: 개인 작업 (예: `feature/C-lane-follow`, `feature/D-led-bridge`)
- 작업 전 항상 `git pull`
- PR은 정해진 시간 없이 **수시로** `dev`에 합친다. 리뷰어(C)가 확인되는 대로 바로 합친다.
- PR은 작게 자주 올린다. 오래 묵힌 큰 PR은 충돌이 나기 쉽다.
- **리뷰어는 C(이름, `@yooneerum`)다.** 모든 PR은 C가 확인·승인한 뒤 C가 `dev`에 합친다.
  - 단, C 자신의 PR은 D(성완, `@sungwan0520`)가 확인·승인한다 (자기 PR은 자기가 승인할 수 없음).
  - `dev` → `main` 반영도 C가 한다.
- **`dev` → `main`을 합친 직후에는 `main`을 다시 `dev`에 합친다.**
  - 이유: main에만 merge 커밋이 남으면 두 브랜치의 공통 조상이 2개가 되고, 다음 `dev` → `main` PR에서 GitHub이 dev에서 바꾼 줄을 전부 충돌로 표시한다 (PR #20에서 실제로 겪음).
  - **자동:** `.github/workflows/sync-main-to-dev.yml`(GitHub Actions)이 `main`에 push가 생기면 `main`을 `dev`에 합쳐 바로 push한다. 사람이 할 일은 없다.
    - 실행 결과는 저장소 Actions 탭에서 본다. 수동 실행도 거기서 "Run workflow"로 한다.
    - 저장소가 무료 Private라 브랜치 보호를 걸 수 없어서 Action이 `dev`에 직접 push할 수 있다 (사람의 `main`·`dev` 직접 push 금지는 그대로 팀 약속).
  - **Action이 실패했을 때만 손으로:** `dev`에서 `feature/C-sync-main` 같은 브랜치를 만들고 `git merge origin/main` → PR → `dev`. 내용 변경은 없어야 한다 (`git diff origin/dev HEAD`가 비어 있는지 확인).
    - 이 동기화 PR은 반드시 **"Create a merge commit"**으로 합친다. Squash·Rebase로 합치면 공통 조상이 정리되지 않는다.
- PR 설명에 무엇을 바꿨는지, 어떤 감점 규정에 영향이 있는지, 실기에서 시험했는지를 적는다.
- `.github/CODEOWNERS`가 PR마다 리뷰어를 자동으로 지정한다.

### Claude가 지킬 Git 규칙
- `main`이나 `dev`에 직접 commit/push하지 않는다. 항상 `feature/` 브랜치에서 작업한다.
- 사용자가 요청하지 않으면 push하지 않는다.
- 다른 사람 폴더의 파일이 diff에 섞여 있으면 commit 전에 사용자에게 알린다.
- PR을 만들 때 리뷰어는 C(`@yooneerum`)로 지정한다. 사용자가 C이면 D(`@sungwan0520`)로 지정한다.
- PR을 직접 merge하지 않는다. merge는 리뷰어가 한다.

---

## 8. Docker 규칙 (A 관리)

- 이미지 2개
  - 로봇팔: `team/arm:vX.Y` — 새로 빌드
  - 자동차: `team/car:vX.Y` — **반드시 `FROM ros:humble-export` 기반.** MentorPi 드라이버(LD19, ascamera, 모터 보드)가 들어 있으므로 처음부터 새로 빌드하지 않는다.
- `latest`만 쓰지 말고 버전 번호를 붙인다 (문제 생기면 이전 버전으로 되돌림)
- Raspberry Pi는 ARM64 → `docker buildx`로 ARM64 이미지 빌드
- `network_mode: host`, `ROS_DOMAIN_ID=4`
- `--privileged` 대신 필요한 장치만 `devices`로 연결
- 매일 17:00–17:30 합친 코드로 새 버전 이미지 빌드
- 5일차 17:00 기능 동결, 6일차 12:00까지 `v-final` 고정

```yaml
# docker/docker-compose.arm.yml (일부)
services:
  arm:
    image: team/arm:v1.0
    network_mode: host
    environment:
      - ROS_DOMAIN_ID=4
    devices:
      - /dev/ttyACM0:/dev/ttyACM0   # 로봇팔 USB
      - /dev/video0:/dev/video0     # 카메라
```

---

## 9. 6일 일정 요약

| 일차 | 목표 | 핵심 작업 |
|---|---|---|
| 1 | 준비 + 기초 동작 | 0.1~0.4, **기존 코드 복구(C+D)**, 모터·카메라 연결, LED 토픽 확인(D) |
| 2 | 핵심 기능 | 공 집기, 색 인식, 차선 주행, 표지판·횡단보도 인식 |
| 3 | 기능 완성 + 연결 | 3회 재시도, 상차 통신, 전체 순서 제어, 15:00 로봇팔↔자동차 통신 테스트 |
| 4 | 전체 주행 + 안정화 | 트랙 완주, 감점 0 목표, 심화 안정 작업 |
| 5 | 측정 + 속도 | 실패 상황 테스트, 구간별 속도, **17:00 기능 동결** |
| 6 | 고정 + 리허설 | 실전 리허설 5회, `v-final` 고정, 장비 점검 |

매일: 09:00–09:15 아침 회의 / PR은 수시로 합치기(C) / 17:30–18:00 시험 기록 정리(D)

---

## 10. 보안

- GitHub·Docker Hub 토큰을 코드에 쓰지 않는다. `.env`는 `.gitignore`에 넣는다.
- 저장소와 이미지는 Private.
- `*.db3`, `logs/`, 실패 사진은 `.gitignore`에 넣는다.
- Raspberry Pi 기본 비밀번호는 바꾼다.
- 경기 전 불필요한 Wi-Fi 연결을 정리한다. 허용되는 통신은 로봇팔 Pi ↔ 자동차 Pi, 자동차 Pi 내부의 컨테이너 ↔ Host뿐이다.

---

## 11. Claude 공통 작업 원칙

1. **확인되지 않은 내용을 사실로 쓰지 않는다.** 토픽 이름, 장치 경로, 핀, 보드 기능은 `ros2 topic list`, `ls /dev`, 실제 코드로 확인한 뒤 쓴다. 확인 못 했으면 코드 주석에 `# TODO: 실기 확인 필요`라고 남긴다.
2. **기존 환경을 지우지 않는다.** `docker rmi`, `docker rm`, `rm -rf`, 이미지 덮어쓰기는 사용자가 명시적으로 요청할 때만 한다.
3. 코드 예시의 숫자(위치값, 속도, PID, 색 기준값, 대기 시간)는 실측해서 바꿔야 하는 값이다. 설정 파일이나 파일 상단 상수로 모은다.
4. 모든 노드는 Ctrl+C 시 안전하게 멈춰야 한다 (자동차는 정지, 로봇팔은 대기 자세 → 토크 끄기).
5. 감점 규정과 관련된 코드를 고칠 때는 어떤 규정에 영향이 있는지 설명한다.
6. 확정된 결정이 바뀌면 이 파일을 갱신하자고 사용자에게 제안한다. 단, `interfaces/` 내용은 B가 수정한다.
