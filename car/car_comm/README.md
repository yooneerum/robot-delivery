# car/car_comm — 자동차 통신·LED (D 담당)

| 항목 | 내용 |
|---|---|
| 담당 | D (성완) |
| 수정 권한 | **D만 수정**한다. 다른 팀원은 읽기만 하고, 고칠 일이 있으면 D에게 알린다. |
| 하는 일 | 자동차 쪽 ROS 2 통신, LED 전체 (녹/적, 방향 노란 점멸, 주차 후 전체 점멸, Host 통신) |
| 관련 감점 | 주행 4 (-5), 주행 5 (+15), 주행 7의 LED 부분, 주행 11 (-5) |

## 지켜야 할 약속

- 녹색/빨간 LED는 속도 명령을 감시해 자동으로 바꾼다. 실기 토픽 이름은 **`/controller/cmd_vel`** (11-09 확인, CLAUDE.md의 `/cmd_vel`과 다름).
- C가 보내는 `/led_cmd`("TURN LEFT" | "TURN RIGHT" | "TURN OFF" | "PARKED" | "RESET")를 처리한다.
- 확장보드 LED 토픽·메시지 형식은 실기에서 확인한 뒤 쓴다 (`# TODO: 실기 확인 필요`).
- 토픽 이름은 `car_comm/topics.py`가 `interfaces/topics.py`에서 읽어 온다 (C의 car_control과 같은 방식).

## 실기 확인 결과 (2026-11-09, chocopi)

| 항목 | 값 |
|---|---|
| 확장보드 노드 | `ros2 launch ros_robot_controller ros_robot_controller.launch.py` |
| 색깔 LED 토픽 | `/ros_robot_controller/set_rgb` (`RGBStates`: index, red, green, blue) |
| LED 개수·위치 | 2개. **index 1 = 왼쪽, index 2 = 오른쪽** |
| 노랑 | (255, 200, 0). 255,255,0은 초록빛, 255,150,0은 주황빛 |

## LED 동작 (`led_node`)

| 상황 | 왼쪽 | 오른쪽 | 규정 |
|---|---|---|---|
| 움직이는 중 / 멈춤 | 초록 / 빨강 | 초록 / 빨강 | 주행 4 |
| `TURN LEFT` | 노랑 점멸 | 초록/빨강 유지 | 주행 7 |
| `TURN RIGHT` | 초록/빨강 유지 | 노랑 점멸 | 주행 7 |
| `PARKED` | 노랑 점멸 | 노랑 점멸 | 주행 11 |
| `TURN OFF` / `RESET` | 초록/빨강으로 | 초록/빨강으로 | |

- 속도 명령이 0.5초 동안 없으면 멈춘 것으로 보고 빨강 (주행 프로그램이 꺼져도 규정 4 유지).
- Ctrl+C로 끄면 LED도 끈다.

## 실행

C의 노션 "코드 수정 → 실기 주행 순서"와 같은 방법으로 빌드한다.

```bash
# 컨테이너 · 빌드 (코드를 받을 때마다)
colcon build --symlink-install --packages-select car_comm
# 컨테이너 · 빌드 결과 불러오기 (새 터미널마다)
source install/setup.zsh
# 시험: 바퀴가 안 움직이는 가짜 속도 토픽으로
ros2 launch car_comm car_comm.launch.py cmd_vel_topic:=/test_cmd_vel
# 실제 주행 때
ros2 launch car_comm car_comm.launch.py
```

## 상차 통신

- 자동차 쪽 응답(`/car/stopped` 보내기, `/car/load_ack` 되돌려 보내기)은 **C의 `drive_node`에 이미 들어 있다** (`feature/C-drive-node`). 같은 토픽을 D가 또 보내면 서로 부딪히므로 D는 따로 만들지 않는다.
- D는 테스트 담당으로 **가짜 로봇팔 `fake_arm`**을 만들어, 진짜 로봇팔 없이 자동차 쪽 흐름을 시험한다.

```bash
# 성공 결과 시험 (C의 drive_node가 출발 상태여야 함)
ros2 run car_comm fake_arm
# 3회 실패 결과 시험
ros2 run car_comm fake_arm --ros-args -p result:=fail
```

## 진행 상황

- [x] LED 토픽 확인 (11-09)
- [ ] 버튼 토픽 확인 (출발 스위치 KEY1, C 담당 — C 코드에 이미 사용)
- [x] 2.2 속도 감시 LED (녹/적) — 11-09 가짜 토픽으로 초록→빨강→꺼짐 실기 확인
- [x] `/led_cmd` 처리 (노랑 점멸, 주차 완료 점멸) — 11-09 실기 확인 (TURN LEFT/RIGHT, PARKED, RESET)
- [ ] 상차 통신 — 자동차 쪽은 C가 구현. D는 `fake_arm`으로 시험 (실기 시험 전)
- [ ] 2.11 Host ↔ 컨테이너 LED 통신 (+15)
