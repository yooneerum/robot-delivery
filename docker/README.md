# docker — Dockerfile, docker-compose (A 담당)

| 항목 | 내용 |
|---|---|
| 담당 | A (연주) — Docker 관리자 |
| 수정 권한 | **A만 수정**한다. 다른 팀원은 읽기만 하고, 고칠 일이 있으면 A에게 알린다. |

## 규칙 요약

- 로봇팔 이미지 `team/arm:vX.Y` (새로 빌드), 자동차 이미지 `team/car:vX.Y` (`FROM ros:humble-export`)
- `latest`만 쓰지 않고 버전 번호를 붙인다.
- `network_mode: host`, `ROS_DOMAIN_ID=4`, `--privileged` 대신 필요한 장치만 연결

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
