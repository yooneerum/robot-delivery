# arm/arm_control — 로봇팔 동작 (A 담당)

| 항목 | 내용 |
|---|---|
| 담당 | A (연주) |
| 수정 권한 | **A만 수정**한다. 다른 팀원은 읽기만 하고, 고칠 일이 있으면 A에게 알린다. |
| 하드웨어 | SO-ARM101 로봇팔 (모터 6개), 로봇팔 전용 Raspberry Pi |
| 모터 제어 | `soarm` SDK (시리얼로 직접 제어, pyserial만 필요) |
| 실행 환경 | ROS 2 Humble Docker 컨테이너 (`team/arm`, `ROS_DOMAIN_ID=4`) |

## 맡은 일

| 번호 | 작업 | 관련 감점 |
|---|---|---|
| 1.1 | 모터 연결 테스트 (1~6번 모터 응답 확인) | |
| 1.2 | 전원을 켜면 대기 자세로 이동 (그리퍼 카메라가 도로를 내려다봄) | -5 |
| 1.3 | 종료 처리: 대기 자세 → 토크 끄기 → 연결 해제 (Ctrl+C에도 안전하게) | |
| 1.4 | 공 집기·넣기 (빨강·파랑 공 위치 기록) | |
| 1.5 | 실패하면 최대 3차까지 재시도 | -5 / -10 / -30 |
| 1.9 | 로봇팔 전체 순서 (B와 함께) | |

## 폴더 구조

```text
arm/arm_control/
├── soarm/                  로봇팔 SDK (이전 실습 so101-lab에서 가져옴)
│   ├── driver_sdk.py       STS3215 모터 시리얼 드라이버
│   ├── robot.py            Robot 클래스 (move, gripper, save_pose, go_pose ...)
│   └── fake.py             가상 팔 (로봇팔 없이 PC에서 시험할 때 port="fake")
├── data/
│   └── calibration.json    이 팔의 관절별 움직일 수 있는 범위 (팔마다 다름)
├── model/
│   └── kinematics.json     관절 각도 범위 (SDK가 읽음)
└── scripts/
    └── check_motors.py     1.1 모터 6개 점검 (읽기만 함, 팔이 움직이지 않음)
```

## 실행 방법 (로봇팔 Pi)

```bash
cd ~/robot-delivery
docker compose -f docker/docker-compose.arm.yml run --rm arm python3 arm/arm_control/scripts/check_motors.py /dev/ttyACM0
```

- 팔 전원 어댑터가 켜져 있어야 모터가 응답한다 (USB만 꽂으면 포트는 보이지만 모터는 응답하지 않음).
- 정상이면 모터 1~6번이 모두 `OK`이고, 마지막에 "팔로워 (12V)"가 나온다.

## 출처

- `soarm/`, `scripts/check_motors.py`, `model/kinematics.json`: 이전 실습 레포 [th2102da/so101-lab](https://github.com/th2102da/so101-lab)에서 그대로 가져왔다. (`soarm/driver_sdk.py`의 원래 출처는 so-arm101-controller-app)
- `data/calibration.json`: 로봇팔 Pi의 `~/so101-lab/data/calibration.json` (2026-11-04 ArmStudio 캘리브레이션). 이 팔의 값이 맞는지는 1.1 점검 결과로 확인한다. (TODO: 실기 확인 필요)
- `color.py`(색 판별)는 B 담당이라 가져오지 않았다.

## 지켜야 할 약속

- 로봇팔은 `/car/stopped`(자동차 완전 정지)를 받기 전에는 자동차 쪽으로 움직이지 않는다.
- 토픽 이름은 코드에 직접 쓰지 않고 `interfaces/topics.py`의 상수를 쓴다.
- 위치값·속도 같은 숫자는 실측해서 바꿔야 하므로 설정 파일 한곳에 모은다.
- 확인하지 못한 장치 경로나 값에는 `# TODO: 실기 확인 필요` 주석을 남긴다.

## 진행 상황

- [ ] 1.1 모터 연결 테스트
- [ ] 1.2 대기 자세
- [ ] 1.3 안전 종료
- [ ] 1.4 공 집기·넣기
- [ ] 1.5 3차 재시도
- [ ] 1.9 전체 순서 (B와 함께)
