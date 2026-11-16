# 주행 시험 패널 (C)

명령어를 복사해 붙여 넣는 대신, 노트북 브라우저의 버튼으로 Pi에서 주행 시험을 한다.

- **▶ 주행 시작**: LED 서버 확인 → `git pull` (+ 고른 브랜치 임시 합치기) → 빌드 → `~/.stop_ros.sh` (따로) → `ros2 launch car_control car_control.launch.py signs:=true video:=true led:=true`
- 주행 카메라 화면을 페이지 안에서 바로 본다. 출발은 그대로 차의 **KEY1** 버튼.
- 주행 중 화면을 0.5초마다 Pi에 저장한다 (`~/docker/shared/drive_runs/<시각>/`). 따로 녹화할 필요가 없다.
- **■ 멈추기** 뒤 **분석 묶음 받기** → `drive_<시각>.json` 하나를 [Claude 분석 페이지](https://claude.ai/artifact/4kVgdsy236hvW9recvwrqX)에 끌어다 놓고 분석한다.
- 로그는 평소처럼 `/shared/drive_<시각>.log` 에도 남는다.

연습용이다. **경기 중에는 쓰지 않는다** (규정 "로봇 2": 노트북 원격 조종 금지).

## 처음 한 번 설치 (🍓 Pi 본체)

```bash
cd ~/docker/shared/team_ws/src/robot-delivery && git pull && bash car/car_control/tools/drive_panel/install.sh
```

끝나면 주소(`http://<Pi IP>:8090`)와 6자리 접속 번호가 나온다. 번호는 `cat ~/.drive_panel_pin` 으로 다시 볼 수 있다.
같은 Wi-Fi에 다른 팀도 있어서 번호를 걸어 두었다. 번호는 팀 안에서만 나눈다.

패널 코드를 고친 뒤에는 같은 명령을 다시 실행하면 새 코드로 다시 켜진다.

## 배포 키 만들기 (처음 한 번, 패널이 GitHub 에서 받으려면)

Pi 터미널의 `git pull` 은 VS Code 원격 접속이 GitHub 로그인을 대신 넘겨줘서 된다 (`GIT_ASKPASS`).
서비스로 도는 패널에는 그게 없어서 `could not read Username` 으로 실패한다.
그래서 **이 저장소만 읽을 수 있는 Pi 전용 열쇠(배포 키)** 를 만들어 패널만 쓰게 한다. 푸시는 못 하는 열쇠다.

1. 🍓 Pi 본체: 열쇠 만들고 공개 키 보기

   ```bash
   ssh-keygen -t ed25519 -N "" -f ~/.ssh/drive_panel_deploy -C "chocopi drive_panel read-only" && cat ~/.ssh/drive_panel_deploy.pub
   ```

2. GitHub 저장소 → Settings → Deploy keys → Add deploy key
   - Title: `chocopi drive_panel`
   - Key: 위에서 나온 `ssh-ed25519 …` 한 줄 (공개 키만. `.pub` 아닌 파일은 절대 붙이지 않는다)
   - **Allow write access 는 체크하지 않는다**
3. 🍓 Pi 본체: 패널 다시 켜기 (`bash install.sh`). 패널은 켜질 때 열쇠가 있는지 본다.

패널의 git 만 SSH 로 받고, Pi 터미널의 git 설정은 바뀌지 않는다.
열쇠를 없애려면 GitHub 의 Deploy keys 에서 지우고 Pi 의 `~/.ssh/drive_panel_deploy*` 를 지운다.

## 처음 켰을 때 확인

패널의 **점검** 버튼을 누르면 아래를 보여 준다.

- 컨테이너 이름: `~/exec_ros.sh` 안의 `docker exec … <이름>` 줄에서 찾는다. 못 찾으면 켜진 컨테이너가 하나뿐일 때 그것을 쓴다.
  그래도 안 되면 `drive_panel.service` 에 `Environment=DRIVE_PANEL_CONTAINER=<이름>` 을 넣는다.
- 컨테이너 안 `ROS_DOMAIN_ID` 가 4인지, `ros2` 와 `~/.stop_ros.sh` 가 있는지.

## 실기 확인 필요 (TODO)

- 컨테이너 `/shared` = Pi 본체 `~/docker/shared` (team_ws 경로로 추정)
- `docker exec … zsh -ic` 로 `.zshrc` 의 ROS 환경이 잡히는지
- `~/.stop_ros.sh` 가 패널의 셸도 끝내서 종료 코드 137 이 나오는지 (137 은 정상으로 본다)
- 멈추기: `pkill -INT` (Ctrl+C 와 같음) 뒤 8초 안에 안 꺼지면 `~/.stop_ros.sh`
