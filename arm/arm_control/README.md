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
├── arm_config.py           설정값 (포트, 속도, 자세 이름, 대기 시간) — 실측 후 바꾸는 숫자는 여기에
├── arm_motion.py           Arm 클래스: 1.2 go_ready, 1.3 shutdown, 1.4 load_ball(+center_on_ball), 1.5 load_with_retry
├── arm_eye.py              그리퍼 카메라로 공 화면 위치 찾기 (B의 arm_vision/ball_detect.py 를 가져다 씀)
├── soarm/                  로봇팔 SDK (이전 실습 so101-lab에서 가져옴)
│   ├── driver_sdk.py       STS3215 모터 시리얼 드라이버
│   ├── robot.py            Robot 클래스 (move, gripper, save_pose, go_pose ...)
│   └── fake.py             가상 팔 (로봇팔 없이 PC에서 시험할 때 port="fake")
├── data/
│   ├── calibration.json    이 팔의 관절별 움직일 수 있는 범위 (팔마다 다름)
│   ├── poses.json          티칭한 자세 (teach_pose.py 가 만든다)
│   └── camera_targets.json 카메라 보정값 (teach_camera.py 가 만든다)
├── model/
│   └── kinematics.json     관절 각도 범위 (SDK가 읽음)
└── scripts/
    ├── check_motors.py     1.1 모터 6개 점검 (읽기만 함, 팔이 움직이지 않음)
    ├── teach_pose.py       자세 티칭 (손으로 팔을 옮겨 이름 붙여 저장)
    ├── go_ready.py         1.2 대기 자세 + 1.3 안전 종료 시험
    ├── check_pose.py       자세 오차 측정 (목표와 실제 관절 위치 비교)
    ├── teach_camera.py     카메라 보정 티칭 (목표 화면 위치, 팔을 옮기면 공이 움직이는 양)
    └── test_load.py        1.4 공 싣기 + 1.5 3회 재시도 시험 (성공 여부는 사람이 y/n)
```

## 자세 (티칭으로 저장)

| 이름 | 쓰는 곳 | 자세 |
|---|---|---|
| `ready` | 1.2 대기 자세 | 그리퍼 카메라가 도로를 내려다보는 자세 |
| `rest` | 1.3 종료 자세 | 팔을 접어서, 토크를 꺼도 떨어지지 않는 자세 |
| `red` / `above_red` | 1.4 빨강 공 (왼쪽, 고정) | 벌린 집게 **정가운데**에 공이 오는 높이 / 거기서 팔만 수직으로 3~5cm 올린 자세 |
| `blue` / `above_blue` | 1.4 파랑 공 (오른쪽, 고정) | 위와 같음 |
| `basket` | 1.4 자동차 바구니 | 바구니 정가운데 위, 공을 놓으면 바구니 안으로 떨어지는 높이 |
| `above_basket` | 1.4 바구니 찾기 | `basket` 에서 팔만 수직으로 10~15cm. **카메라에 바구니가 통째로, 여유 있게** 보이게 |

- 자세로 갈 때 그리퍼는 그대로 둔다. 열고 닫기는 `grip()` 으로 따로 한다.
- **처짐 보정**: 팔 무게 때문에 팔꿈치가 목표보다 약 2.3° 덜 가서(그리퍼 끝 약 1cm 낮음) 멈춘다. 도착한 뒤 모자란 만큼 목표를 더 넘겨 보내 맞춘다 (`SAG_*`). 2026-11-09 실측: 팔꿈치 오차 +2.3° → 0° 근처.
- **헛잡음 감지**: 공을 들어 올린 뒤 그리퍼 모터 **부하**가 `GRIP_LOAD_MIN` 이하면 공이 없는 것 → 바구니에 가지 않고 바로 다음 시도. 한 번 찾은 바구니 위치는 다음 시도에도 쓴다.
  스펀지 공은 눌려서 그리퍼가 거의 끝까지 닫히므로(쥠 5.8% / 헛잡음 약 5%) 열림(%)으로는 구분하지 않는다.
- 관절이 가동범위 끝(0%·100%)에 저장돼 있으면 끝에서 `EDGE_MARGIN`(2%)만큼 안쪽으로 보낸다. 끝에 대고 밀어서 덜덜 떨리는 것을 막는다.

## 공 싣기 순서 (1.4, 1.5)

1. **빈 손으로** `above_basket` → 그리퍼 열기 → **카메라로 바구니 찾아 맞추기** → 맞춘 '옮김'을 기억
   (바구니를 못 찾으면 공을 집지 않고 이번 시도는 실패)
2. `above_<색>` → 그리퍼 열기 → `<색>` (천천히) → 그리퍼 닫기 → `above_<색>` (공 자리는 고정, 티칭 위치 그대로)
   들어 올린 뒤 **부하 + 카메라 공 크기**로 쥐었는지 본다. 헛잡았으면 바구니에 가지 않는다.
3. 기억한 만큼 옮긴 놓는 자세의 **바로 위 8cm**(`DROP_LIFT_M`)로 운반 → **똑바로 내려가** `PLACE_LOWER_M`(1.5cm) 더 낮게 놓기
   → 그리퍼 열기 → 똑바로 올라와 `above_basket`. 자동차가 멀면 그리퍼 기울기를 풀어 손목(4번)까지 써서 **닿는 데까지 최대한** 뻗는다
   (`REACH_PARTS`. 놓는 자세는 약 +14cm 가 물리적 한계, 안정적인 범위는 +10cm 쯤 — 2026-11-10 계산).
   색마다 놓는 자세(`basket_red` / `basket_blue`)가 있으면 그것을 쓴다.
4. 그 자리에서 들어갔는지 확인: 넣기 전에 찾은 공 자리에 **고정한 네모** 안의 그 색 넓이가 `LOADED_MIN_GAIN_PX` 이상 늘었으면 들어감
5. 들어갔으면 **그 자리에서 바로** `"success"` 를 보내고 대기 자세로 간다 (`SEND_RESULT_BEFORE_READY`, 자동차가 2~3초 일찍 출발).
   안 들어갔으면 대기 자세로 갔다가 다시, 최대 3번. 3번 모두 실패면 `"fail"` (`run_mission.py`)

- 속도 (2026-11-10 밤): 빈손 `SPEED_NORMAL` 3000(모터 최대) / 공 들고 `SPEED_CARRY` 2400 / 정밀 `SPEED_SLOW` 800 /
  맞추기 `CENTER_SPEED` 700 / 가속도 `ACCEL` 64 / 그리퍼 2000, 공 놓기만 1500.
  되돌릴 값은 `arm_config.py` 주석에 있다 (1300/900/400/700, 가속도 32 — 반복 시험 10번 모두 성공).
  모든 관절이 같이 출발해 같이 도착한다 (`SYNC_JOINTS`).
- 정밀 동작(공 집기·놓기)은 처짐 때문에 0.5° 안에 못 들어오면 `SETTLE_STILL_SEC`(0.2초) 가만히 있을 때 도착으로 보고 처짐 보정을 한다.
  기록의 `⏱ '…' 도착 ○초 + 처짐 보정 ○번 ○초` 로 시간을 본다.
- 실패한 공이 원래 자리에 남아 있다고 가정하고 같은 자리를 다시 집는다. (TODO: 실기 확인 필요)

### 카메라로 바구니 가운데 맞추기

공 자리는 고정(2026-11-09 확정)이지만, 자동차는 설 때마다 앞뒤·좌우로 달라진다.
그래서 `above_basket` 에서 그리퍼 카메라로 바구니를 보고 팔을 옮겨 맞춘 뒤 넣는다.

- 바구니 찾기 (`arm_eye.basket_center_in`): 바구니 안 반쪽 공(빨강/파랑)으로 바구니를 찾고, 그 공과 이어진
  '밝은 회색 + 매끈한' 상자(`find_basket_in`)의 **가운데**를 기준으로 쓴다 (`BASKET_CENTER_BY_BOX`).
  상자를 못 찾으면 반쪽 공 가운데로 대신한다. 반쪽 공은 굴러다녀서 공만 기준으로 하면 놓는 자리가 흔들린다.
  집게 날이 보이는 화면 아래쪽(`BASKET_IGNORE_BOX`)은 뺀다.
- 팔을 옮기는 방법은 두 가지뿐이다: **몸통 돌리기**(1번 관절, 좌우)와 **앞뒤로 뻗기**(그리퍼 끝을 수평으로 몇 cm,
  `arm_kinematics.py` 가 관절 값을 계산 — 높이·기울기 유지). 예전의 `far_basket` 자세는 필요 없다.
- `teach_camera.py basket` 이 미리 잰다: 정확히 넣을 수 있을 때 바구니가 보이는 **목표 화면 위치**, 그리고 몸통·뻗기를 조금 움직이면 바구니가 화면에서 **얼마나 움직이는지**.
  먼저 바구니를 스스로 화면 가운데로 옮겨 그 자세를 새 `above_basket` 으로 저장한다 (보는 자세를 손으로 다시 잡지 않아도 됨).
  **순서가 중요하다**: 자동차를 한 자리에 두고 `jog_pose.py basket --with-ball red` → `teach_camera.py basket` 을 연달아 한다
  (둘을 다른 자동차 위치에서 하면 기준이 어긋나 바구니를 지나치거나 못 미친다 — 2026-11-10).
- 실전: 화면 위치와 목표의 차이 → 몸통·뻗기를 얼마나 옮길지 계산 → 옮기고 다시 보기 (기본 6번, 줄어드는 중이면 10번). 맞춘 만큼 놓는 자세도 똑같이 옮긴다.
  - 첫 화면에서 이미 45px(`CENTER_ACCEPT_PX`) 안이면 바로 쓴다. 화면 끝에 걸치면 절반만 옮긴다.
  - 한 번 **상자**로 찾으면 그 맞추기 동안은 상자 기준만 쓴다 (공 가운데와 섞이면 50~100px 달라져 왔다 갔다 했다).
  - 맞추며 고친 보정 비율은 기준(`jacobian_ref`, teach_camera 값)과 50% 넘게 다르면 저장하지 않는다
    (2026-11-10 밤 흔들린 화면으로 비율이 망가져 맞추기가 6번 → 12번으로 늘었던 문제).
- 바구니를 못 찾으면: 지난번 찾은 자리부터, 몸통을 **오른쪽 끝 → 왼쪽 끝**(+300 → -300, 자동차가 오른쪽에서 들어옴)·앞뒤 ±10cm 로 옮겨 가며 보고 →
  그래도 없으면 **티칭한 바구니 위치에 넣어 본다** (`BASKET_FALLBACK_TAUGHT`, 안 실으면 어차피 실패라서).
  이때 색은 화면 전체로 보고(`COLOR_FALLBACK_FULL_FRAME`), 들어갔는지 확인할 수 없으면 넣은 것으로 본다 (공을 두 번 넣지 않게).
- 몸통은 최대 약 52°(`MAX_BASE_CORRECTION` 600), 뻗기는 앞뒤 15cm(`MAX_REACH_CORRECTION`)까지만 옮긴다.
- 확인 도구: `scripts/check_basket.py` (찾은 바구니를 초록 네모로 그린 사진). 대기 자세 사진에서 자동차 몸체를 바구니로 잘못 잡은 적이 있어, `above_basket` 을 다시 티칭한 뒤 크기 범위를 맞춰야 한다. (TODO: 실기 확인 필요)
- 같은 기능으로 공도 맞출 수 있다 (`USE_CAMERA_FOR_BALLS`, 지금은 꺼 둠). 공 찾기는 B의 `arm_vision/ball_detect.py` 를 그대로 쓴다.
- 카메라는 한 번에 한 프로그램만 열 수 있어서, 1.9 에서 B의 색 인식과 합칠 때 카메라를 같이 쓰도록 맞춰야 한다. (TODO: B와 협의)

- 안전 종료 순서: 하던 동작 멈춤 → `ready` → `rest` → 토크 끄기 → 연결 해제
- 팔을 든 자세에서 토크를 끄면 중력 때문에 떨어지므로 `rest`에서 끈다. `rest`가 없으면 경고를 띄우고 2초 뒤 그 자리에서 끈다.
- 한 단계가 실패해도 다음 단계는 반드시 실행한다 (연결 해제까지 꼭 간다).

## 실행 방법 (로봇팔 Pi)

```bash
cd ~/robot-delivery
docker compose -f docker/docker-compose.arm.yml run --rm arm python3 arm/arm_control/scripts/check_motors.py /dev/ttyACM0
```

- 팔 전원 어댑터가 켜져 있어야 모터가 응답한다 (USB만 꽂으면 포트는 보이지만 모터는 응답하지 않음).
- 정상이면 모터 1~6번이 모두 `OK`이고, 마지막에 "팔로워 (12V)"가 나온다.

자세 티칭과 대기 자세 시험 (컨테이너 안 bash에서):

```bash
docker compose -f docker/docker-compose.arm.yml run --rm arm      # 컨테이너 안으로
python3 arm/arm_control/scripts/teach_pose.py rest                 # 접힌 자세 저장
python3 arm/arm_control/scripts/teach_pose.py ready                # 대기 자세 저장
python3 arm/arm_control/scripts/go_ready.py                        # 대기 자세로 → Ctrl+C 로 안전 종료
python3 arm/arm_control/scripts/teach_pick.py red                  # 공 집기 자세: 공을 쥔 채로 받침대에 앉혀 red·above_red 저장 (대략)
python3 arm/arm_control/scripts/jog_pose.py red                    # 화살표로 5mm씩 다듬어 저장 + above_red = 수직 6cm 위 자동 저장
python3 arm/arm_control/scripts/debug_pick.py red                  # 공 집기 진단 (단계별 사진·그리퍼 값)
python3 arm/arm_control/scripts/teach_pose.py basket               # 바구니 놓는 자세 (그다음 jog_pose.py basket 으로 다듬기)
python3 arm/arm_control/scripts/jog_pose.py basket --with-ball red # 빨간 공을 먼저 집고, 쥔 채로 놓는 자세를 다듬기 (저장하면 그 자리에서 놓아 봄)
python3 arm/arm_control/scripts/jog_pose.py basket_red --with-ball red    # 색마다 놓는 자세 따로 (있으면 실전에서 우선 사용)
python3 arm/arm_control/scripts/jog_pose.py basket_blue --with-ball blue
python3 arm/arm_control/scripts/test_center_basket.py              # 바구니 가운데 맞추기 확인 (보정 후)
python3 arm/arm_control/scripts/teach_basket_view.py               # above_basket: 손으로 옮기며 0.5초마다 '바구니 찾음/못 찾음' 확인 후 저장 (추천)
python3 arm/arm_control/scripts/check_basket.py                    # 바구니가 화면에서 잘 찾아지는지 사진 확인
python3 arm/arm_control/scripts/teach_camera.py basket             # 바구니 카메라 보정 (놓는 자세를 다듬은 직후, 자동차를 움직이지 않은 채로)
python3 arm/arm_control/scripts/run_load.py --view                 # 상차 전체 자동 시험 (바구니 찾기 → 색 → 싣기 → 확인, 구간별 시간)
python3 arm/arm_control/scripts/run_mission.py --view              # 대회 순서 (자동차 감지 → 정지 요청 → 상차 → 결과 전송)
```

PC에서 팔 없이 시험할 때는 가상 팔을 쓴다 (`ARM_PORT=fake`). Windows에서는 `python -X utf8` 로 실행한다 (캘리브레이션 파일의 한글).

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

- [x] 1.1 모터 연결 테스트 — 2026-11-09 실기 확인: 모터 6개 모두 OK, 11.9V(팔로워), 위치가 모두 캘리브레이션 범위 안
- [x] 1.2 대기 자세 — 2026-11-09 `ready` 티칭, 실기 동작 확인
- [x] 1.3 안전 종료 — 2026-11-09 실기 확인. 끝값 때문에 종료 시 덜덜거림 → `EDGE_MARGIN` 추가 (실기 재확인 전)
- [x] 1.4 공 집기·넣기 — 2026-11-09 실기 확인. 공은 고정 자리(teach_pick·jog_pose 로 티칭), 바구니는 카메라로 찾아 맞춤.
      `run_load.py` 완전 자동: 바구니 찾기 8.9초 → 색 1.3초 → 싣기·확인 26.5초 = **36.7초** (파랑, 1차 성공)
      2026-11-10: 바구니 상자 가운데 기준, 수직으로 넣기, 거리 따라 끝까지 뻗기 → 자동차 위치를 바꿔 가며 모두 성공
- [x] 1.5 3차 재시도 — 헛잡음(부하 + 카메라 공 크기)·들어갔는지(고정 네모 안 색 넓이) 자동 판단, 실기 확인
- [x] A+1·A+2 속도 — 2026-11-10 오후 1300/900/400 실기 확인 → 밤에 3000/2400/800·가속도 64 로 올림 (실차 3번 모두 1차 성공)
- [x] A+3 잡았는지 확인 — 그리퍼 부하 + 카메라 공 크기 (받침대가 비었으면 부하만 믿음)
- [x] 1.9 전체 순서 — `run_mission.py` + 실제 자동차: 감지 → 정지 요청 → 상차 → 결과 전송 → ACK → 출발 → 떠난 것 확인.
      2026-11-10 밤 실차 3번: 자동차 정지 → 출발 신호 **16.6 / 15.6 / 19.3초** (평균 17.2초, 모두 1차 성공. 같은 날 저녁엔 20~34초)
      같은 차에 두 번 싣지 않음 (떠날 때까지 기다림)
- [x] 반복 시험 — 오후 10번 모두 1차 성공 (색 모두 맞음). `GRIP_SEEN_RATIO` 1.3, `LOADED_MIN_GAIN_PX` 3000 유지
- [x] A+4 모터 온도 감시 — 기록·경고만 (55℃). 실측 최고 38℃
- [ ] 자동차가 팔에서 멀리(티칭 자리 +10cm 넘게) 서지 않도록 C 와 조정
- [ ] 대회 설정: arm-auto 의 `--view` 를 대회 때 끌지 팀 확인, `v-final` 이미지 고정
