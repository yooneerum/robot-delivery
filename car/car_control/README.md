# car/car_control — 자동차 주행·제어 (C 담당)

| 항목 | 내용 |
|---|---|
| 담당 | C (이름) |
| 수정 권한 | **C만 수정**한다. 다른 팀원은 읽기만 하고, 고칠 일이 있으면 C에게 알린다. |
| 하는 일 | 모터, 차선 주행, 출발 스위치, 정지·주차, 전체 순서 상태 관리 |
| 관련 감점 | 주행 1·2·3·10 (각 -10/-10/-5/-10), 주행 6~9의 주행 부분 |

## 지켜야 할 약속

- LED는 직접 켜지 않는다. 필요한 상태만 `/led_cmd`로 D에게 보낸다.
- 토픽 이름은 `team_interfaces/topics.py`의 상수를 쓴다. (컨테이너의 ROS 패키지 `interfaces`와 이름이 겹쳐 B와 합의해 이름을 바꿈)
- Ctrl+C 시 자동차는 반드시 정지한다.
- 속도·PID 같은 숫자는 실측 후 바꿀 수 있도록 설정 파일 한곳에 모은다.

## 패키지 구조 (ament_python)

```text
car_control/
├── package.xml, setup.py, setup.cfg, resource/
├── launch/car_control.launch.py   # 카메라 + 모터 컨트롤러 + drive_node
└── car_control/
    ├── drive_node.py     # 상태 관리 + 차선 추종 → /controller/cmd_vel
    ├── sign_bridge_test.py  # [시험용] 원본 yolov5 → /car/sign 등 (launch signs:=true)
    ├── lane_detector.py  # 원본 lane_detect.py 의 LaneDetector 정리본
    ├── pid.py
    ├── config.py         # 실측해서 바꿀 숫자 전부 (속도, PID, 시간, 버튼 ID)
    └── topics.py         # team_interfaces/topics.py 를 파일 경로로 읽음 (없으면 CLAUDE.md 4절 기본값)
```

## Pi 에서 실행

컨테이너 `IntelPi` 의 폴더 연결 (docker inspect 로 확인)

| Pi 본체 | 컨테이너 | 용도 |
|---|---|---|
| `/home/pi/ros2_ws` | `/home/ubuntu/ros2_ws` | 기존 원본 코드 (건드리지 않음) |
| `/home/pi/docker/shared` | `/shared` | 팀 저장소 워크스페이스 `team_ws` |

기존 `ros2_ws` 는 그대로 두고, 팀 저장소는 `shared/team_ws` 에 따로 빌드해서 위에 얹어 쓴다 (overlay).

```bash
# Pi 본체 (처음 한 번)
mkdir -p ~/docker/shared/team_ws/src && cd ~/docker/shared/team_ws/src
git clone https://github.com/yooneerum/robot-delivery.git
# Pi 본체 (코드 받을 때마다)
cd ~/docker/shared/team_ws/src/robot-delivery && git pull

# 컨테이너 안
cd /shared/team_ws && colcon build --symlink-install --packages-select car_control car_comm
source install/setup.zsh
~/.stop_ros.sh
ros2 launch car_control car_control.launch.py            # 카메라 화면도 보려면 끝에 video:=true
```

- 2026-11-17 부터 `signs`·`onnx`·`led`·`status` 기본 켜짐 → 인자 없이 실행하면 예전 `signs:=true onnx:=true led:=true status:=true` 와 같다. 끄려면 각각 `:=false`.
- `video` 는 기본 꺼짐 (경기 때는 끔, 결과 영상 그리기·압축 CPU). 노트북으로 화면을 보려면 `video:=true`.
- `led` → D 의 `car_comm.launch.py`(`led_node`·부저)를 같이 켠다. 코드는 D 폴더 그대로이고 여기서는 켜기만 한다. `car_comm` 을 빌드하지 않은 환경에서는 `led:=false`.

## 조종 기록 (기준값 정하기용)

사람이 조종기로 "이렇게 달리고 싶다"를 직접 운전해 보이고, 그때 차가 본 값(차선 위치, 인식 상자)을 파일로 남긴다.
`drive_node` 대신 `drive_recorder` 가 켜지며 **모터 명령은 보내지 않는다** (관찰만). 경기 중 원격 조종은 금지이므로 연습 때만 쓴다.

```bash
# 🐳 컨테이너
ros2 launch car_control car_control.launch.py record:=true signs:=true video:=true
```

- 화면: `http://<자동차 Pi IP>:8080/stream?topic=/drive_recorder/image_result` (차선 점, 인식 상자, 분홍 세로선 = 지금 차선 목표 `LANE_SETPOINT_X`)
- 카메라·보드 노드가 이미 켜져 있으면(조종기 앱 등) `bringup:=false` 를 붙여 중복 실행을 막는다
- "여기!" 표시: 보드 버튼을 누르면 `events.csv` 에 시각이 남는다
- **손으로 내려놓고 찍기** (조종기 없이, 멈출 자리 정하기에 더 정확): 위 launch 를 켠 채 다른 🐳 컨테이너 터미널에서
  `ros2 run car_control snap_key` → 숫자 1~8 로 장면 고르고 스페이스바. `snaps/`, `snaps.csv`, `snap_detections.csv` 에 저장되고 launch 터미널에 `[찍기]` 로그(lane_x, 상자 x·h·b)가 뜬다
- 장면별로 나눠서: 원하는 자리에서 멈추고 2초 정지, 꺾기 시작할 자리에서 버튼 누르기 등
- 저장: 컨테이너 `/shared/team_ws/recordings/<날짜_시각>/` = Pi 본체 `~/docker/shared/team_ws/recordings/` (저장소 밖)
  - `frames/*.jpg` (초당 3장), `frames.csv`(사진마다 차선 위치·조종 명령), `cmd.csv`, `detections.csv`(x·h·b 비율), `events.csv`, `meta.json`
- 노트북으로 가져오기 (🖥️ 노트북 PowerShell): `scp -r pi@<자동차 Pi IP>:~/docker/shared/team_ws/recordings/<날짜_시각> .`

- `recovered/` 에는 `COLCON_IGNORE` 가 있어서 원본 패키지가 같이 빌드되지 않는다.

- 바퀴를 띄운 상태에서 먼저 시험한다.
- TODO: 실기 확인 필요 — controller.launch.py 가 ros_robot_controller(보드 노드)도 켜는지, 버튼 토픽 이름과 눌림 값.
