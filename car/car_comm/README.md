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

## 빵판 LED (11-11 팀 결정: 확장보드 LED 대신 빵판 삼색 LED 2개)

확장보드 LED와 **똑같이** 움직인다 (위 "LED 동작" 표 그대로: 왼쪽 LED·오른쪽 LED 각각 초록/빨강/노랑).

구조 (주행 5 +15: Pi 본체 ↔ 컨테이너 통신으로 LED 제어)

```text
[컨테이너] led_node (ROS)  ──UDP 쪽지 127.0.0.1:15015──▶  [Pi 본체] host/led_gpio_server.py ──GPIO──▶ 빵판 RGB LED 2개
  /controller/cmd_vel, /led_cmd를 보고                          받은 색으로 켬
  왼쪽·오른쪽 색을 정함 {"left":[R,G,B], "right":[R,G,B]}       끝나면 LED 끔 (갑자기 죽으면 2초 뒤 빨강)
```

배선도

![빵판 RGB LED 배선도](docs/led_wiring.svg)

배선 (BCM 번호. 색 다리마다 GPIO → **저항(220Ω~330Ω)** → LED 다리. 가장 긴 다리 = 공통 다리 → GND)

| LED | 빨강 | 초록 | 파랑 | 공통(가장 긴 다리) |
|---|---|---|---|---|
| 왼쪽 | GPIO 17 (물리 11) | GPIO 27 (물리 13) | GPIO 22 (물리 15) | GND (물리 9 또는 14) |
| 오른쪽 | GPIO 5 (물리 29) | GPIO 6 (물리 31) | GPIO 13 (물리 33) | GND (물리 30 또는 34) |

- 11-11 `pinctrl get`으로 위 핀이 모두 비어 있는 것 확인. 실제 점등은 아직 확인 전 (`# TODO: 실기 확인 필요`)
- 저항 없이 꽂으면 LED나 Pi 핀이 상할 수 있다. 저항은 6개 필요.
- 공통 다리를 GND에 꽂아 `--test` 했는데 안 켜지면 "공통 양극" LED → 공통 다리를 3.3V(물리 1번)로 옮기고 `COMMON_ANODE = True`.
- 다리 순서는 LED마다 다를 수 있다. `--test`에서 빨강이 초록으로 나오면 그 LED의 핀 번호(`LEFT_PINS`/`RIGHT_PINS`)를 바꾼다.
- 노랑 (255,200,0)은 확장보드 기준. 빵판 LED에서 초록빛·주황빛이면 `led_node.py`의 `YELLOW`를 조정.

실행 순서

```bash
# 1) Pi 본체 (컨테이너 밖) · 배선 확인: 빨강→초록→파랑→노랑→왼쪽만→오른쪽만
python3 ~/docker/shared/d_ws/src/car_comm/host/led_gpio_server.py --test
# 2) Pi 본체 · 서버 켜 두기 (led_node를 켜기 전에는 꺼져 있음)
python3 ~/docker/shared/d_ws/src/car_comm/host/led_gpio_server.py
# 3) 컨테이너 · led_node 켜기 (기본 output:=gpio)
ros2 launch car_comm car_comm.launch.py cmd_vel_topic:=/test_cmd_vel
# 확장보드 LED로 되돌릴 때: output:=board, 둘 다: output:=both
```

- 꺼지는 규칙 (11-11 실기 확인): led_node가 정상 종료(Ctrl+C)하면 `"bye"` 쪽지를 보내 **LED를 끔**. 쪽지 없이 2초 동안 소식이 끊기면(갑자기 죽음) 둘 다 빨강. 서버를 끄면(Ctrl+C·kill) LED를 끄고 핀을 "전기 안 거는 상태"(`pinctrl set ... ip pn`)로 돌려 놓음 — GPIO 5·6은 Pi 기본값이 풀업이라 그냥 두면 오른쪽 LED가 희미하게 켜질 수 있음
- 보안: 서버는 `127.0.0.1`(Pi 안쪽)에서만 받는다. 같은 와이파이의 노트북은 보낼 수 없다 (원격 조종 금지 규정과도 맞음). 형식이 틀린 쪽지는 버린다.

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
