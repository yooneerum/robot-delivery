# docker — Dockerfile, docker-compose (A 담당)

| 항목 | 내용 |
|---|---|
| 담당 | A (연주) — Docker 관리자 |
| 수정 권한 | **A만 수정**한다. 다른 팀원은 읽기만 하고, 고칠 일이 있으면 A에게 알린다. |

## 규칙 요약

- 로봇팔 이미지 `team/arm:vX.Y` (새로 빌드), 자동차 이미지 `team/car:vX.Y` (`FROM ros:humble-export`)
- `latest`만 쓰지 않고 버전 번호를 붙인다.
- `network_mode: host`, `ROS_DOMAIN_ID=4`, `--privileged` 대신 필요한 장치만 연결

## 로봇팔 이미지 버전 기록

| 버전 | 만든 날 | 들어간 코드 |
|---|---|---|
| `team/arm:v1.0` | 11-09 | 첫 이미지 (1.1~1.5 + 1.9) |
| `team/arm:v1.1` | 11-10 17:15 | `dev` fe8406a: PR #36 상차 안정화, #37 자동차 감지 7%, #38 통신 개선, #41 같은 차 두 번 안 싣기·빈 받침대 판단·오른쪽부터 찾기 |

- 이미지는 **`dev`에 합쳐진 코드로만** 만든다. Pi 폴더에서 시험 중인 코드가 섞이지 않게, 깨끗한 임시 폴더에서 빌드한다.

```bash
# 로봇팔 Pi, 저장소 폴더에서 (dev 를 받아 둔 뒤)
git worktree add --detach /tmp/arm-build origin/dev
cd /tmp/arm-build && docker build -f docker/Dockerfile.arm -t team/arm:v1.2 .
cd - && git worktree remove --force /tmp/arm-build
# 그다음 docker-compose.arm.yml 의 image 번호를 새 버전으로 바꾼다
```

- 문제가 생기면 compose 의 `image:` 를 이전 번호로 바꾸면 된다 (이미지는 지우지 않는다).

## 파일

| 파일 | 내용 |
|---|---|
| `Dockerfile.arm` | 로봇팔 이미지 `team/arm` (ROS 2 Humble + pyserial + OpenCV) |
| `Dockerfile.arm.dockerignore` | 로봇팔 이미지에 넣지 않을 폴더 (`car/`, `recovered/` 등) |
| `docker-compose.arm.yml` | 로봇팔 컨테이너 실행 설정 (도메인 4, 로봇팔·카메라 장치만 연결) |

## 로봇팔 Pi에서 쓰는 방법

로봇팔 Pi(`applepi`)의 저장소 폴더(`~/robot-delivery`)에서 실행한다.

```bash
cd ~/robot-delivery
git pull
docker compose -f docker/docker-compose.arm.yml build          # 이미지 만들기 (처음, 또는 Dockerfile이 바뀌었을 때)
docker compose -f docker/docker-compose.arm.yml run --rm arm   # 컨테이너 안 bash
```

- 개발 중에는 Pi의 저장소 폴더가 컨테이너에 그대로 연결된다. 코드를 바꾸려면 `git pull`만 하면 되고 이미지는 다시 만들지 않는다.
- 연결하는 장치 (Pi의 고정 이름 → 컨테이너 안 이름)

| 장치 | Pi의 고정 이름 | 컨테이너 안 |
|---|---|---|
| 로봇팔 | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AAF218605-if00` | `/dev/ttyACM0` |
| 카메라 | `/dev/v4l/by-id/usb-icSpring_icspring_camera-video-index0` | `/dev/video0` |

- 팔이나 카메라가 꽂혀 있지 않으면 컨테이너가 뜨지 않는다. 오류가 나면 먼저 `ls /dev/serial/by-id /dev/v4l/by-id`로 확인한다.

## 전원 켜면 자동 실행 (대회용, `arm-auto`)

대회 중에는 사람·노트북이 조종할 수 없다(로봇 2). 그래서 Pi를 켜면 로봇팔 프로그램이 **스스로** 시작해야 한다.

| 하고 싶은 것 | 명령 (Pi, 저장소 폴더에서) |
|---|---|
| 자동 실행 **켜기** (한 번만 하면 이후 재부팅마다 자동 시작) | `docker compose -f docker/docker-compose.arm.yml up -d arm-auto` |
| 자동 실행 **끄기** (시험·티칭할 때) | `docker compose -f docker/docker-compose.arm.yml stop arm-auto` |
| 지금 무엇을 하는지 보기 | `docker logs -f arm-auto` (Ctrl+C 로 보기만 끝남) |
| 카메라 화면 보기 | PC 브라우저에서 `http://192.168.0.114:8080` (하늘색 동그라미 CAR = 자동차 감지, 아래 글자 = 지금 단계) |
| 켜져 있는지 확인 | `docker ps` |

- 켜지면 `arm/arm_control/scripts/run_mission.py --view` 가 돈다: 대기 자세(1.2) → 빈 도로 기억 → 자동차 감지(B 의 `car_detect`) → 정지 요청 → 상차 → 결과 전송 → 다음 자동차.
- **켤 때 카메라 아래에 자동차·사람 손이 없어야 한다** (그 화면을 빈 도로로 기억해서 자동차가 오면 달라진 것을 본다).
- 카메라 화면(`--view`)은 보기만 하는 것이다. 경기 중 노트북 연결이 문제 될 수 있으면 대회 때는 compose 의 `--view` 를 뺀다 (TODO: 팀 확인).
- `restart: unless-stopped`: 프로그램이 오류로 꺼지면 다시 켜지고, Pi를 재부팅해도 다시 켜진다. **`stop` 으로 직접 끈 뒤에는 재부팅해도 꺼진 채로** 있다 (시험하다 깜빡 켜지지 않게).
- 끌 때(`stop`)는 안전 종료(대기 → 접힌 자세 → 토크 끄기)를 30초까지 기다린다.
- **`arm-auto` 가 켜져 있으면 로봇팔·카메라를 쓰고 있어서 다른 스크립트가 실행되지 않는다.** 시험·티칭 전에 먼저 끈다.
- Pi의 Docker 는 부팅 때 켜지게 되어 있다 (`systemctl is-enabled docker` → `enabled`, 2026-11-09 확인).
