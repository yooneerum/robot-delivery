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
| 차 오른쪽 (그림의 왼쪽) | GPIO 17 (물리 11) | GPIO 27 (물리 13) | GPIO 22 (물리 15) | GND (물리 9 또는 14) |
| 차 왼쪽 (그림의 오른쪽) | GPIO 5 (물리 29) | GPIO 6 (물리 31) | GPIO 13 (물리 33) | GND (물리 30 또는 34) |

- **좌우 주의 (11-11 실주행):** 배선도는 차 **앞에서 바라본** 모습이라 좌우가 거울처럼 반대다. 코드의 왼쪽·오른쪽은 차에 탄 사람 기준 (`LEFT_PINS` = 5·6·13, `RIGHT_PINS` = 17·27·22). 우회전 때 왼쪽이 깜빡여서 고침.

- 11-11 `pinctrl get`으로 위 핀이 모두 비어 있는 것 확인. 실제 점등은 아직 확인 전 (`# TODO: 실기 확인 필요`)
- 저항 없이 꽂으면 LED나 Pi 핀이 상할 수 있다. 저항은 6개 필요.
- 공통 다리를 GND에 꽂아 `--test` 했는데 안 켜지면 "공통 양극" LED → 공통 다리를 3.3V(물리 1번)로 옮기고 `COMMON_ANODE = True`.
- 다리 순서는 LED마다 다를 수 있다. `--test`에서 빨강이 초록으로 나오면 그 LED의 핀 번호(`LEFT_PINS`/`RIGHT_PINS`)를 바꾼다.
- 노랑: 확장보드는 (255,200,0)이었지만, **빵판 LED는 (255,85,0)** (11-16 실기 확인. 100·90은 연두빛, 80은 살짝 주황).
- **덮개 필요 (11-16):** 빵판 LED는 렌즈가 투명해서 빨강·초록 빛이 섞이지 않고 따로 보인다 → LED 머리에 **마스킹테이프**를 씌워 빛을 퍼뜨림. 투명테이프는 효과 없음. 덮개를 바꾸면 노랑을 다시 맞춘다.

실행 순서 (Pi 팀 폴더 `H=~/docker/shared/team_ws/src/robot-delivery/car/car_comm/host` 기준. 성완 개인 폴더는 `~/docker/shared/d_ws/src/car_comm/host`)

```bash
# 0) Pi 본체 터미널마다 먼저 한 번: 폴더 이름을 H로 줄여 부르기
H=~/docker/shared/team_ws/src/robot-delivery/car/car_comm/host
# 1) Pi 본체 (컨테이너 밖) · 배선 확인: 빨강→초록→파랑→노랑→왼쪽만→오른쪽만
python3 $H/led_gpio_server.py --test
# 2) Pi 본체 · 서버 켜 두기 (led_node를 켜기 전에는 꺼져 있음) — 자동 실행을 설치했으면 생략
python3 $H/led_gpio_server.py
# 3) 컨테이너 · led_node 켜기 (기본 output:=gpio)
ros2 launch car_comm car_comm.launch.py cmd_vel_topic:=/test_cmd_vel
# 확장보드 LED로 되돌릴 때: output:=board, 둘 다: output:=both
```

자동 실행 (Pi 전원을 켜면 서버가 저절로 켜짐 — 경기 중 사람이 접속할 필요 없음, 규정 "로봇 2")

```bash
sudo bash $H/install_led_service.sh             # 설치 (한 번만. 비밀번호 필요)
systemctl status led_gpio_server                # 상태 보기 (active (running)이면 정상)
sudo systemctl stop led_gpio_server             # 잠깐 끄기 (--test, --color 쓰기 전에)
sudo systemctl start led_gpio_server            # 다시 켜기
sudo bash $H/install_led_service.sh --remove    # 자동 실행 지우기
```

- 설치한 폴더의 `led_gpio_server.py`가 등록된다. `git pull`로 코드가 바뀌면 `sudo systemctl restart led_gpio_server`.
- 서버가 켜진 채로 `--test`를 하면 "LED 핀을 쓸 수 없어요" 안내가 나온다 → 먼저 `stop`.

노랑 맞추기 (눈으로 보며 숫자 조정 → 맞는 값을 `led_node.py`의 `YELLOW`에 적기)

```bash
python3 $H/led_gpio_server.py --color 255 85 0    # 초록빛이면 가운데 숫자를 줄이고, 주황빛이면 늘린다
```

연결 확인: 서버는 쪽지마다 `ok`로 대답한다. led_node는 3초 동안 대답이 없으면
`빵판 LED 서버 대답 없음` 오류를 10초마다 띄운다 (경기 전 점검 때 이 오류가 없어야 함).

- 꺼지는 규칙 (11-11 실기 확인): led_node가 정상 종료(Ctrl+C)하면 `"bye"` 쪽지를 보내 **LED를 끔**. 쪽지 없이 2초 동안 소식이 끊기면(갑자기 죽음) 둘 다 빨강. 서버를 끄면(Ctrl+C·kill) LED를 끄고 핀을 "전기 안 거는 상태"(`pinctrl set ... ip pn`)로 돌려 놓음 — GPIO 5·6은 Pi 기본값이 풀업이라 그냥 두면 차 왼쪽 LED가 희미하게 켜질 수 있음
- 보안: 서버는 `127.0.0.1`(Pi 안쪽)에서만 받는다. 같은 와이파이의 노트북은 보낼 수 없다 (원격 조종 금지 규정과도 맞음). 형식이 틀린 쪽지는 버린다.

## 실주행 LED 시험 (C의 주행 코드와 함께, 테스트 담당 D)

| # | 확인할 것 | 방법 | 규정 |
|---|---|---|---|
| 1 | 서버 자동 실행 | Pi 재부팅 → `systemctl status led_gpio_server`가 running | 로봇 2 |
| 2 | 연결 | led_node 화면에 `빵판 LED 서버 연결됨`, 오류 없음 | 주행 5 |
| 3 | 출발 전 빨강 | 출발 스위치 누르기 전 두 LED 빨강 | 주행 4 |
| 4 | 달리면 초록 | 출발하면 바로 두 LED 초록 | 주행 4 |
| 5 | 멈추면 빨강 | 횡단보도·신호등·상차 구역 정지 때 빨강 | 주행 4 |
| 6 | 화살표 노랑 | 노면 화살표 → 해당 방향 LED만 노랑 점멸 | 주행 7 |
| 7 | 주차 점멸 | 주차 완료 → 두 LED 노랑 점멸 | 주행 11 |
| 8 | 끝나면 꺼짐 | 주행 프로그램 Ctrl+C → LED 꺼짐 | |

결과는 `docs/감점_체크리스트.md`에 기록한다.

## 부저 상태 알림 (`status_node`, 11-16 단독 실기 확인)

| 언제 | 듣는 신호 | 소리 |
|---|---|---|
| 출발 (차가 움직이기 시작) | 출발 버튼(KEY1·`/start_switch`) 뒤 `/controller/cmd_vel` 앞으로(linear.x > 0.05)가 0.2초 이상. 버튼 순간에는 안 울림 (C는 버튼 뒤 신호등부터 확인) | 출발 멜로디 (11-17 성완 악보, 빠르기 135, 약 8.3초. 16분음표는 0.2초로 늘어남) |
| 로봇팔과 통신됨 | `/arm/stop_request` | 딩-동 (솔-높은 도) |
| 공을 잘 받음 | `/arm/load_result` = `success` | 레이싱 출발 신호 "삐 삐 삐 삐이잉!" |
| 주차하는 중 | `/controller/cmd_vel` 오른쪽 옆이동 0.3초 이상 (C의 PARK_STRAFE). 놓치면 `/led_cmd PARKED` 때 | 우리 팀 레이싱 멜로디 "로봇 배송 레이스" (11-16 새로 만든 곡, 약 6초) |

- 주행 한 번에 각 소리는 한 번만 (로봇팔은 ACK 올 때까지 결과를 1초마다 다시 보내므로)
- 11-16: 인식할 때마다 울리던 소리는 시끄러워서 뺐다
- 노트북을 안 보고도 상차·주차 진행을 귀로 알 수 있게 하는 편의 기능 (점수와 무관)
- 듣기만 하는 노드라 LED·주행에 영향 없음. 차 혼자 내는 소리라 로봇 2 규정과 무관
- 11-16: 처음엔 작은 화면(OLED)도 썼지만 **우리 차에 화면 부품이 없어** 뺐다
- 메시지 형식 11-16 컨테이너 소스에서 확인: `BuzzerState{freq, on_time, off_time, repeat}`
- 확장보드 노드(`ros_robot_controller`)가 켜져 있어야 소리가 난다

### 멜로디 글자로 적기 (`car_comm/song.py`)

`status_node.py`의 `ARM_SONG`·`LOADED_SONG`·`PARK_SONG` 글자만 고치면 곡이 바뀐다.

| 적는 것 | 뜻 | 예 |
|---|---|---|
| 도 레 미 파 솔 라 시 / 쉼 | 음 이름 / 쉬기 | `도4` `쉼8` |
| `#` | 반음 올림 | `파#4` |
| `^` / `_` | 한 옥타브 위 / 아래 | `도^2` `솔_4` |
| 숫자 1 2 4 8 16 | 온·2분·4분·8분·16분음표 | `미8` |
| 숫자 뒤 `.` | 1.5배 길이 | `솔4.` |

- 빠르기 `BPM` 150 → 8분음표 0.2초. 부저는 0.2초보다 짧으면 안 울려서 짧은 음은 0.2초로 늘림
- 11-17: 음 끝 쉬는 시간(0.05초)을 음 길이 **안에** 넣고, 다음 음 시각을 악보대로 더해 감 → 예전보다 빨라짐 (출발 멜로디 약 9.7 → 8.3초, 악보 그대로면 7.1초)
- 잘못 적으면 노드가 꺼지지 않고 빨간 경고 + 기본 멜로디
- 저작권 있는 곡을 적어 넣으면 팀 안에서만 즐기고, 발표 영상·공개 자료에는 넣지 않기

```bash
ros2 run car_comm song_test start                         # 출발 멜로디 듣기 (빠르기 135)
ros2 run car_comm song_test park                          # 우리 팀 주차 멜로디 듣기 (start / arm / loaded / park)ros2 run car_comm song_test "도4 미4 솔4 도^2"             # 아무 멜로디나 들어 보기
ros2 run car_comm song_test "도4 미4 솔4 도^2" 90          # 빠르기 90으로
ros2 run car_comm status_node --ros-args -p park_song:="도4 미4 솔2"   # 코드 안 고치고 바꿔 실행
```

```bash
ros2 launch car_comm car_comm.launch.py                   # LED와 함께 켜짐 (기본)
ros2 launch car_comm car_comm.launch.py status:=false     # 소리 끄기
ros2 run car_comm status_node                              # 부저만 따로 켜기
```

11-16 실기 확인: 내장 부저 있음. **0.2초는 울리고 0.08·0.05초는 안 울림** → 모든 소리 0.2초 이상.
"높이 0, 길이 0" 명령은 소리를 끄지 못함 → 종료 때 보내지 않음.
쉬는 시간 0초로 보내면 소리가 멈추지 않음 → 음마다 끝에 쉬는 시간 0.05초를 넣음, 음 길이 안에서 뺌 (보드 예제도 0.01초). **11-16 확인: 멜로디 끝나고 저절로 멈춤.**
보드 노드가 꺼져 있으면 `status_node` 창에 빨간 경고가 10초마다 뜬다.

11-16 확인: 도-미-솔·환희의 송가 잘 들림 (단독 시험).

- **C가 `car_control.launch.py led:=true`로 주행하면 저절로 켜진다** (C launch가 이 `car_comm.launch.py`를 불러옴). 따로 켤 것 없음
- 출발 버튼(확장보드 KEY1, C `config.py`와 같은 값) 또는 `/start_switch`를 누르면 초기화 → 주행마다 다시 소리가 난다 (C 코드는 주차 뒤 `RESET`을 안 보냄)
- 보드 노드는 C launch(controller.launch.py)가 켠다. **따로 또 켜지 않기** (시리얼 충돌)

아직 확인할 것: 실주행에서 로봇팔 통신·공 받음·주차 중 소리가 제때 나는지, 정지 위치·반응이 달라지지 않는지. C가 주차 방식을 바꿔 옆이동을 안 쓰면 주차 소리는 `PARKED` 때로 밀린다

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
- [x] 2.11 Host ↔ 컨테이너 LED 통신 (+15) — 빵판 LED 서버 구조 (11-11, PR #58 합쳐짐). 자동 실행·실주행 시험 남음
