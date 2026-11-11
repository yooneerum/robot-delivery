# CLAUDE.md — car_control (C · 윤이름 개인 작업 지침)

이 파일은 C가 `car/car_control/` 에서 Claude Code로 작업할 때 쓰는 지침이다.
저장소 루트의 `CLAUDE.md`(팀 공동 지침)가 항상 먼저다. 여기에는 그 내용을 반복하지 않고 C 작업에만 필요한 것을 적는다.
다른 팀원의 Claude가 이 폴더의 파일을 읽을 때도 이 파일이 보일 수 있다. 개인 비밀(토큰, 비밀번호)은 적지 않는다.

---

## 1. 나와 내 역할

- 사용자는 **C(윤이름, GitHub `@yooneerum`)** 다. 자동차 주행·제어 담당이고 Git 관리자다.
- 수정할 수 있는 폴더는 `car/car_control/` 뿐이다. 다른 폴더(`car/car_vision/`, `car/car_comm/`, `arm/`, `interfaces/`, `docker/`)는 읽기만 하고, 고칠 일이 생기면 누구에게 무엇을 부탁할지 정리해서 알려 준다.
- 내 PR의 리뷰어는 **D(성완, `@sungwan0520`)** 다. 다른 사람의 PR은 내가 리뷰하고 `dev` 에 합친다. `dev` → `main` 도 내가 한다.
- 팀원에게 보낼 글(PR 설명, 리뷰 댓글, 부탁 메시지)은 존댓말로 쓰고 이름 뒤에 "님"을 붙인다.

## 2. 답변 방식

- 한국어로 답한다.
- Pi에서 실행할 명령어를 알려 줄 때는 **어디에 붙여 넣는지** 반드시 표시한다.
  - 🖥️ **노트북**: 내 PC (Windows, PowerShell)
  - 🍓 **Pi 본체**: `ssh pi@192.168.0.137` 로 접속한 터미널 (hostname `chocopi`)
  - 🐳 **컨테이너**: Pi 본체에서 `./exec_ros.sh` 로 들어간 터미널
- 명령어는 한 블록에 하나씩, 복사해서 바로 붙여 넣을 수 있게 쓴다.
- 노션에 붙일 정리를 부탁하면 마크다운 원문을 백틱 4개짜리 코드 블록으로 감싸서 준다 (안쪽 코드 블록이 깨지지 않게).

## 3. Git 습관

- 작업 브랜치는 `feature/C-<기능>`. `main`, `dev` 에는 직접 커밋하지 않는다.
- **push는 내가 요청할 때만** 한다. 한 번 허락했다고 다음 push까지 허락한 것이 아니다.
- 커밋 메시지는 `[C] 무엇을 바꿨는지 한 줄` + 본문에 이유와 관련 규정.
- PR 설명에는 바꾼 것 / 관련 감점 규정 / 실기 시험 여부(체크박스) / 다른 담당에게 부탁할 것을 적는다.
- 실기에서 시험하지 않은 코드는 PR 설명에 "실기 미시험"이라고 분명히 적는다.

## 4. 실행 환경 (실기 확인한 것만)

| 항목 | 값 |
|---|---|
| 자동차 Pi | `pi@192.168.0.137` (IP는 바뀔 수 있음) |
| 저장소 | Pi 본체 `~/docker/shared/team_ws/src/robot-delivery` = 컨테이너 `/shared/team_ws/src/robot-delivery` |
| 원본 ROS 워크스페이스 | Pi 본체 `/home/pi/ros2_ws` = 컨테이너 `/home/ubuntu/ros2_ws` (건드리지 않음) |
| ROS_DOMAIN_ID | 4 |
| 카메라 | `/ascamera/camera_publisher/rgb0/image`, 640x480 @ **15fps** |
| 모터 | `/controller/cmd_vel` (Twist, Mecanum 이라 `linear.y` 옆이동 가능) |
| 출발 버튼 | `/ros_robot_controller/button`, KEY1 = `id 1, state 1` |
| 결과 영상 | `/car_drive/image_result` (구독자가 있을 때만 발행) |

빌드·실행 순서는 `README.md` 의 "Pi 에서 실행"을 따른다. 요약:

```bash
# 🐳 컨테이너
cd /shared/team_ws && colcon build --symlink-install --packages-select car_control
source /shared/team_ws/install/setup.zsh
~/.stop_ros.sh                                   # 자동 실행 앱 끄기 (cmd_vel 충돌 방지)
ros2 launch car_control car_control.launch.py video:=true
```

노트북 브라우저: `http://192.168.0.137:8080/stream?topic=/car_drive/image_result`
(`video:=true` 는 시험용. 경기 때는 끈다)

## 5. 코드 구조와 원칙

- `drive_node.py`: 상태 관리 + 차선 추종. 제어 타이머가 **매 주기 반드시 속도를 발행**한다 (원본은 선을 놓치면 발행을 멈춰 마지막 명령으로 계속 달렸음).
- `lane_detector.py`: 노란 선 검출 + 선 추적. 원본(`recovered/self_driving/lane_detect.py`)과 다른 점은 파일 머리 주석에 적혀 있다.
- `config.py`: 실측해서 바꿀 숫자는 **모두 여기에** 둔다. 값을 바꿀 때는 이유와 이전 값을 주석으로 남긴다.
- `topics.py`: 팀 토픽 이름은 `team_interfaces/topics.py`(B 담당)에서 읽는다. 토픽 이름을 코드에 직접 쓰지 않는다.
- LED는 켜지 않는다. `/led_cmd` 로 요청만 한다 (녹/적은 D 노드가 `cmd_vel` 을 보고 자동 처리).
- 확인 못 한 값에는 `# TODO: 실측` 또는 `# TODO: 실기 확인 필요` 를 단다.
- 원본 코드(`recovered/`)는 고치지 않는다. 동작을 이해할 때 근거로 읽는다.

## 6. 튜닝할 때 참고 (`config.py`)

| 증상 | 바꿀 값 |
|---|---|
| 직선에서 좌우로 흔들림 | `PID_KP` ↓ |
| 왼쪽 커브를 못 돎 | `PID_KP` ↑, `PID_OUTPUT_LIMIT` ↑ |
| 오른쪽 커브에서 안쪽(섬)을 밟음 | `TURN_RIGHT_ANGULAR` 절댓값 ↓, `LANE_TURN_RIGHT_COUNT` ↑ |
| 오른쪽 커브에서 바깥으로 밀림 | `TURN_RIGHT_ANGULAR` 절댓값 ↑, `LANE_TURN_RIGHT_COUNT` ↓ |
| 코너에서 자주 멈춤 (`차선 놓침` 로그) | `LANE_MAX_JUMP_PX` ↑, `LANE_LOST_TURN_SEC` ↑ |
| 다른 노란 선으로 끌려감 | `LANE_MAX_JUMP_PX` ↓ |
| 차가 선에 너무 붙음 / 너무 떨어짐 | `LANE_SETPOINT_X` |

한 번에 한 값만 바꾸고, 바꾼 값과 결과를 기록한다.

## 7. 지금까지 알게 된 것

원본 Hiwonder `self_driving` 의 한계 (자세한 근거는 루트 `CLAUDE.md` 6절 복구 기록):
- 우회전·직진 표지판은 인식만 하고 쓰지 않는다.
- 주차 표지판을 한 번 보면 잊지 않아서 처음 만난 가까운 횡단보도에서 주차한다.
- 가장 오른쪽 노란 덩어리를 차선으로 써서 초록 섬 테두리로 끌려간다.
- 바닥 화살표 클래스가 yolov5 모델에 없다.

## 8. 진행 상황 (날짜와 함께 갱신)

### 2026-11-09
- PR yooneerum/robot-delivery#17 (`feature/C-drive-node` → `dev`) 리뷰 대기 (리뷰어 D)
- 실기 확인: KEY1 버튼 출발 ✅, 바깥 선 따라 트랙 주행(코너 포함) ✅, 카메라 원본 웹 스트림 ✅
- 미확인: 결과 영상 스트림, 표지판·화살표·횡단보도·신호등 반응(D 인식 필요), 상차 정지·ACK, 주차
- 다음 할 일
  - 교차로 회전 값 실측 (`TURN_ANGLE`, `TURN_ANGULAR`, `STRAIGHT_THROUGH_M`. 거리·각도로 적고 시간은 코드에서 계산)
  - 표지판을 본 순간이 아니라 교차로에 도착했을 때 회전하도록
  - 주차 동작 값 실측, 신호등 초록을 못 받을 때 대책
- D에게 부탁한 것: 표지판은 가까울 때만 보내기, 바닥 화살표 인식 새로 만들기, 신호등 판단 조건 점검
- `feature/C-sign-follow`: 원본 yolov5 인식 품질을 보려는 시험용 브리지 `sign_bridge_test` (`signs:=true`). 실기 미시험
- 배터리: `/ros_robot_controller/battery` = mV (실측 6.42V, 충전 필요). 결과 영상 우측 상단에 전압 표시 추가 (실기 미시험)

### 2026-11-10
- PR #31 dev 합침, dev → main (PR #32). main → dev 자동 동기화 Action PR #33 (리뷰어 D)
- 주행 결과: 횡단보도 너무 멀리서 정지, 왼쪽 선에 붙어 신호등 안 보임, 우회전 뒤 왼쪽 갈림길로 빠짐
- `feature/C-drive-tune`: 횡단보도 더 다가가 정지, `LANE_SETPOINT_X` 130→100, 우회전 뒤 4초 왼쪽 금지 (실기 미시험)
- 이어서: 신호등은 화면 오른쪽만, 주차 표지판 위치·크기 범위 + `PARK_APPROACH`(표지판 쪽으로 다가가 주차), 정지 중에도 결과 영상 상태 갱신 (실기 미시험)
- 2차 주행 뒤: `LANE_SETPOINT_X` 65, 횡단보도 3.7초, 빨간불은 다가가는 중에도 바로 정지 + 신호등 안 보이면 뒤로, 주차 기준 x 0.72~0.86·h≥0.05, `PARK_TARGET_X` 0.79 (실기 미시험)
- 주행 영상(10:30) 분석: 신호등 2번 연속, 회전·주차 중 신호 무시, RED 6초 유효(출발 전 RED 도 반영), 주차 상자 추적으로 배경 오인식 거름 (실기 미시험). 노트북 OpenCV = Python312 경로
- 11:06 주행(카메라 위로 틂): 초록불은 위치 무관, 강한 우회전 기준 목표+40 (안쪽 선 밟음). 앞으로는 성완님 모델 위주로 진행 예정 (실기 미시험)
- 조종 기록 노드 `drive_recorder` (`record:=true`): 조종기로 운전하며 사진·차선 위치·조종 명령·인식 상자 저장 → 기준값 정하기 (실기 미시험)
- 14:47 주행: 우회전 기준 330·조향 -0.30, 표지판 우회전 0.15m 뒤 + 회전 뒤 오른쪽 0.15 제한, 횡단보도 건너편 기준 뒤 15cm 더. 신호등은 yolov5 미인식. 카메라 각도 다시 바뀜 → 기준값 다시 찍기 (실기 미시험)
- 오후: 로봇팔 ↔ 자동차 ROS 2 통신 성공 (사용자 보고). 횡단보도 5cm 더(0.20m). 우회전은 여전히 섬 밟음 → 어젯밤 값은 카메라가 달라 못 씀, snap_key 로 다시 찍기
- 강한 우회전을 오른쪽 바퀴 축 회전으로 (`RIGHT_TURN_PIVOT`, 0.07 m/s · -0.5 rad/s, `PIVOT_OFFSET_M` 0.14 어림값) (실기 미시험)
- 저녁: 다시 찍기(`20261110_072126`) → `LANE_SETPOINT_X` 175, 직선 좋아짐 (실기 확인). 커브는 15cm 더 간 뒤 제자리 90° 회전(`RIGHT_CURVE_SPIN`), 횡단보도는 바로 앞·건너편이 함께 보일 때만 정지 + 10cm (실기 미시험)
- 밤 22:15 주행(`d_v6` + arrow 노드 + LED): 인식·횡단보도 정지 ✅, 커브 제자리 회전이 교차로마다 연속 발동 ❌ → 우회전은 바닥 화살표(AI `turn_right` → 브리지 `/car/arrow`)·우회전 표지판 두 경우만, 둘 다 직진 후 제자리 90°. 차선 휨 우회전 끔 `LANE_RIGHT_TURN = False` (실기 미시험)
- 22:33 주행: 이 방식으로 처음 주차까지 완주 ✅. 사용자 관찰로 화살표 0.70m → 45°, 표지판 0.90m → 90° (최종값 실기 미시험). `feature/C-drive-tune` → `dev` PR (리뷰어 D)

### 2026-11-11
- 09:16 주행: 바닥 우회전 표시 우회전 ✅, 횡단보도 정지 ✅ (사용자 확인)
- 빨간불 안 섬: yolov5 가 실제 빨간불을 못 잡고 벽에 red 오인식 → `traffic_light_color.py` 사진 불빛 색 검출로 보조, yolov5 RED 는 색 확인될 때만 (실기 미시험)
- 차선: 출발 3초는 화면 왼쪽 선만(오른쪽 노란 선 잡던 문제), 빛반사 ROI 에 느슨한 HSV 보조 (실기 미시험)
- 우회전 표지판: 횡단보도 정지 중 받아 무시되던 문제 → 기억했다가 정지 뒤 30cm 직진 → 제자리 90° (사용자 결정, 실기 미시험)

자세한 현재 상태(환경, 원본 분석, 구현 내용, 실기 결과, 할 일, 커밋 기록)는 **`PROGRESS.md`** 에 있다. 작업을 시작할 때 먼저 읽는다.

아래 갱신 규칙은 **사용자가 C(윤이름)일 때만** 적용한다. 다른 팀원의 Claude는 `PROGRESS.md` 를 읽기만 하고 고치지 않는다 (D가 PR 리뷰 중이어도 마찬가지).

**C의 Claude는 다음 때 `PROGRESS.md` 를 갱신한다** (C가 따로 부탁하지 않아도):
- C가 `car/car_control/` 작업으로 PR을 만들기 직전 — 갱신한 `PROGRESS.md` 를 그 PR에 함께 넣는다.
- 큰 변동이 생겼을 때 — 실기 시험 결과가 바뀜, 상태 흐름·주행 방식 변경, 다른 담당과 합의한 사항, PR merge.
- 갱신할 때는 맨 위 날짜, "한 줄 요약", 실기 결과 표, 할 일 체크박스, 커밋 기록을 함께 맞추고, 이 절에도 날짜별 한 묶음을 추가한다.
