# 🚗 car_control (C · 윤이름) 진행 상황 — 2026-11-09 기준

> 큰 변동이 생기거나 PR을 올릴 때마다 이 파일을 갱신한다. 맨 위 날짜와 "한 줄 요약"을 먼저 고친다.

## 한 줄 요약
자동차가 **KEY1 버튼으로 출발해 바깥 노란 선을 따라 트랙을 안정적으로 도는 것**까지 실기로 확인했다.
표지판·상차·주차는 주행 쪽 틀만 있고, D의 인식 노드와 합친 뒤 시험해야 한다.
PR [yooneerum/robot-delivery#17](https://github.com/yooneerum/robot-delivery/pull/17) (`feature/C-drive-node` → `dev`)이 D의 리뷰를 기다리는 중이다.
원본 yolov5 표지판 인식이 쓸 만한지 보려고 **시험용 브리지**(`sign_bridge_test`, `feature/C-sign-follow`)를 만들었다.
실기에서 yolov5를 같이 켜니 주행이 멈춤↔출발을 반복하고 화면·SSH가 끊겨서, 늦을 때 멈추지 않게 고치고 횡단보도는 교차로 앞 것만 멈추도록 바꿨다 (실기 미시험).

---

## 1. 환경
| 항목 | 값 |
|---|---|
| 자동차 Pi | `ssh pi@192.168.0.137` (hostname `chocopi`, IP는 바뀔 수 있음) |
| 저장소 위치 (Pi 본체) | `~/docker/shared/team_ws/src/robot-delivery` |
| 저장소 위치 (컨테이너) | `/shared/team_ws/src/robot-delivery` |
| 컨테이너 진입 | Pi 본체에서 `./exec_ros.sh` |
| ROS_DOMAIN_ID | 4 (확인함) |
| 카메라 | ascamera, 640x480 @ **15fps** |
| 작업 브랜치 | `feature/C-drive-node` |

## 2. 실행 방법
```bash
# 🍓 Pi 본체
cd ~/docker/shared/team_ws/src/robot-delivery && git pull
./exec_ros.sh
# 🐳 컨테이너
cd /shared/team_ws && colcon build --symlink-install --packages-select car_control
source /shared/team_ws/install/setup.zsh
~/.stop_ros.sh
ros2 launch car_control car_control.launch.py video:=true
```
- 출발: KEY1 버튼 (또는 `ros2 topic pub --once /start_switch std_msgs/msg/Empty`)
- 노트북으로 화면 보기: `http://192.168.0.137:8080/stream?topic=/car_drive/image_result`
  (카메라 원본: `topic=/ascamera/camera_publisher/rgb0/image`)
- 배터리 전압만 보기 (🐳 컨테이너, 보드 노드가 켜져 있을 때): `ros2 topic echo /ros_robot_controller/battery --once` → mV 단위
  - 2026-11-09 실측 6422 mV(6.42V) = 충전 필요. 보드 노드를 따로 두 번 켜면 시리얼 충돌(`multiple access on port`)이 나므로 주행 launch와 같이 켜지 않는다

---

## 3. 원본 자율주행 코드 분석 (`recovered/self_driving/`)
Hiwonder 원본을 그대로 돌려 보고 코드와 맞춰 본 결과:

| 문제 | 원인 | 관련 규정 |
|---|---|---|
| 교차로에서 초록 섬 위로 올라가 같은 자리를 맴돎 | 섬 테두리도 노란색, 가장 오른쪽 노란 덩어리를 차선으로 씀 | 주행 1 |
| 우회전 표지판을 무시함 | `right`/`go`를 인식만 하고 쓰는 코드가 없음 | 주행 8 |
| 엉뚱한 곳에서 주차 | 주차 표지판을 한 번 보면 잊지 않고, 처음 만난 가까운 횡단보도에서 주차 | 주행 10 |
| 주차 후 다시 출발 | 초록 신호를 보면 정지 플래그가 풀림 | 주행 10·11 |
| 횡단보도에서 안 멈춤 | 감속만 하고, 감속 속도도 보통 속도와 같음 | 주행 6 |
| 실행하면 바로 출발 | 출발 스위치 기능 없음 | 주행 2·3 |
| 바닥 화살표 | yolov5 모델에 화살표 클래스 자체가 없음 | 주행 7 |

---

## 4. 우리 코드 (`car/car_control/`)에서 한 것
- **상태 관리**: 대기 → 출발 → 주행 / 상차 정지(`/car/stopped`, ACK, 90초 상한) / 횡단보도 정지 / 신호등 정지 / 표지판·화살표 회전 / 주차 후 계속 정지
- **차선 추종**
  - 따라가던 선을 추적함 (처음에는 가장 왼쪽 = 바깥 선). 80px 넘게 튄 덩어리는 다른 선으로 보고 무시
  - 찾는 영역을 화면 전체 폭으로 넓힘 (원본은 왼쪽 절반)
  - 강한 우회전(-0.35)은 연속 3프레임일 때만
  - 우회전 중 선을 놓치면 1.5초 동안 천천히 계속 회전하고, 그래도 없으면 정지
  - 조향 PID를 비례 동작으로 바꿈 (KP 0.006, KD 0.0005, ±0.3)
- **안전**: 차선을 놓치면 정지, 카메라가 끊기면 정지, Ctrl+C 시 정지
- **버튼**: KEY1 = `id 1, state 1` (실기 확인), 실행 후 2초 동안 버튼 메시지 무시
- **LED**: 직접 켜지 않음. `/led_cmd`로만 요청 (`TURN LEFT/RIGHT`, `TURN OFF`, `PARKED`)
- **바닥 화살표 (규정 7)**: `/car/arrow` 받으면 `TURN LEFT/RIGHT`를 바로 보내고 `ARROW_LEAD_SEC`(1.5초) 직진 → 회전 → `TURN OFF`. D(성완님) 인식이 화살표 몇 초 전에 오므로 너무 일찍 돌지 않게 (D 요청, 실기 미시험)
- 실측이 필요한 숫자는 모두 `config.py`에 모음
- **횡단보도 쌍 (규정 6)**: 교차로 앞에서는 횡단보도 두 개(앞 + 건너편)가 한 화면에 같이 보이고, 지나면 하나만 보인다는 점을 이용 (`sign_bridge_test`).
  - 최근 4초 안에 두 개가 같이 보였을 때만 가까운 횡단보도에서 `/car/crosswalk True`, 보낸 뒤에는 횡단보도가 안 보이는 프레임이 2.5초 이어질 때까지(건너편까지 다 지날 때까지) 다시 안 보냄
  - 처음에 만든 drive_node 의 '정지 다음 횡단보도는 통과' 순서 방식은 실기에서 **거꾸로** 동작해서 되돌림: 앞·건너편 횡단보도가 끊김 없이 이어서 보여 하나로 묶였고, 시간 초과 뒤 건너편에서 정지했음
  - drive_node 는 True 받으면 정지, 출발 후 5초 무시만 함 (어느 횡단보도인지는 인식 쪽 담당 → D 인식 노드도 같은 방식 필요). 로그 재생 시뮬레이션만 함, 실기 미시험
- **늦을 때 계속 가기**: yolov5와 같이 돌리면 프레임이 늦게 와서 멈춤↔출발이 반복됨 → 같은 프레임은 한 번만 처리하고(CPU 절약) 새 프레임이 올 때까지 직전 명령 유지. 정지 기준 완화: 영상 없음 1.0→3.0초, 차선 놓침 0.5→1.5초 (규정 1과의 절충). 실기 미시험
- **우회전 표지판 점멸 (규정 8)**: `/car/sign RIGHT` 받으면 `TURN RIGHT` 점멸 켜고 회전 → `TURN OFF`. `SIGN_LEAD_SEC`(0초) 직진 후 회전. 실기 미시험
- **결과 영상 배터리 표시**: `/car_drive/image_result` 우측 상단에 `BAT 7.85V` (초록 ≥7.4V, 노랑 ≥7.0V, 빨강 미만, 5초간 값 없으면 `BAT --`). 주행 판단에는 안 씀. 실기 미시험
- **[시험용] 표지판 브리지** `sign_bridge_test.py` (`signs:=true` 로 실행)
  - 원본 yolov5(`/yolov5_ros2/object_detect`) → `/car/sign`(RIGHT·STRAIGHT·PARKING), `/car/crosswalk`, `/car/traffic`
  - 표지판은 상자가 충분히 클 때(가까울 때)·연속 N번일 때만 보냄, 주차 표지판은 5초만 기억
  - 기준값은 `config.py` 의 `SB_*`. D 인식 노드가 나오면 쓰지 않음 (같이 켜지 않기)

---

## 5. 실기 시험 결과
| 항목 | 결과 |
|---|---|
| KEY1 버튼 출발, 혼자 출발 안 함 | ✅ |
| 바깥 선 따라 직선·횡단보도·코너 주행 | ✅ 섬으로 안 올라감, 우회전 중 안 멈춤 |
| 카메라 원본 웹 스트림 | ✅ |
| 결과 영상(선 추적 상자) 웹 스트림 | ⬜ 미확인 |
| 원본 yolov5 인식 품질 (`[인식]` 로그) | ⬜ 시험용 브리지로 확인 예정 |
| 표지판 따라 회전·직진·주차 (시험용 브리지) | ⬜ 실기 미시험 |
| 원본 yolov5 + 주행 동시 실행 | ❌ 멈춤↔출발 반복, 화면·SSH 끊김, LED 녹/적 불안정 → 늦을 때 계속 가도록 수정 (재시험 필요) |
| 횡단보도 쌍: drive_node 순서 방식 | ❌ 거꾸로 동작 (건너편에서 정지) → 화면에 두 개 보이는지로 판단하도록 바꿈 |
| 횡단보도 쌍: 화면에 두 개 보임 방식 | ⬜ 실기 미시험 |
| yolov5 인식 속도 | 보통 약 3Hz, 떨어질 때 0.4Hz 이하 |
| 카메라 끊김 | ❌ 주행 중 카메라 USB 가 끊겼다 붙음 (`onDetached`) → 영상 없음 정지. 전원(배터리) 의심 |
| 표지판·화살표·횡단보도·신호등 반응 | ⬜ D 인식과 합친 뒤 |
| 화살표 직진 선행 시간 `ARROW_LEAD_SEC` | ⬜ 실측 필요 (D 인식은 녹화 영상 4/4 성공) |
| 상차 정지·ACK | ⬜ 로봇팔과 통신 시험 때 |
| 주차 | ⬜ |

---

## 6. 다음 할 일
**C**
- [ ] PR #17 리뷰 반영 → D가 승인·merge
- [ ] 시험용 브리지로 원본 인식 품질 확인 → `SB_*` 기준값 실측, 결과를 D에게 공유
- [ ] 교차로 회전 동작 값 실측 (`TURN_SEC`, `TURN_ANGULAR`, `STRAIGHT_THROUGH_SEC`). 지금은 시간 기반 임시값
- [ ] 표지판을 본 순간이 아니라 **교차로에 도착했을 때** 회전하도록 하기 (트랙 보고 결정)
- [ ] 주차 동작 (`PARK_*`) 실측
- [ ] 신호등 초록을 끝내 못 받을 때의 대책
- [ ] 속도 올리기는 감점 0으로 완주한 뒤에

**D에게 요청한 것**
- [ ] `/car/sign`은 표지판이 **충분히 가까울 때만** 보내고, 지나간 표지판은 잊기
- [x] 바닥 화살표 인식 새로 만들기 (원본 모델에 없음) — D 완료, 녹화 영상 4/4
- [ ] 신호등 판단 조건 다시 보기 (원본은 빨간불 박스가 작을 때만 정지)

**dev → main**
- 표지판·상차·LED까지 합친 뒤 전체 트랙 주행이 확인되면 C가 반영

---

## 7. 커밋 기록 (`feature/C-drive-node`)
| 커밋 | 내용 |
|---|---|
| `410ceb5` | car_control 주행 노드 뼈대 |
| `5ec0f76` | 원본 self_driving 코드 복구 + CLAUDE.md 복구 기록 |
| `40365cc` | 차선 추적 + 조향 값 조정 (섬 테두리 문제) |
| `f8511ee` | 버튼 출발 값, 우회전 중 멈춤 수정, 카메라 웹 스트림 옵션 |
| `87c33b0` | car_control 개인 작업 지침(CLAUDE.md) 추가 |
| `dfe0bf4` | 진행 상황 문서(PROGRESS.md) + C 전용 갱신 규칙 |
| (`feature/C-sign-follow`) | 시험용 표지판 브리지 `sign_bridge_test` + launch `signs:=true` |
| (`feature/C-sign-follow`) | 화살표: 노랑 점멸 먼저, `ARROW_LEAD_SEC` 직진 후 회전 |
| (`feature/C-sign-follow`) | 횡단보도 쌍, 늦을 때 계속 가기, 우회전 표지판 점멸 |
| (`feature/C-sign-follow`) | 횡단보도: 화면에 두 개 보일 때만 정지 (브리지), drive_node 는 단순 정지로 되돌림 |
