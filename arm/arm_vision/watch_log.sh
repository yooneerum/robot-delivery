#!/usr/bin/env bash
# arm/arm_vision/watch_log.sh  ← B 담당
# 로봇팔 자동 실행(arm-auto)의 기록을 실시간으로 계속 보여 준다.
#   - 프로그램이 꺼졌다가 Docker가 다시 켜도 끊기지 않고 이어서 보여 준다
#     (docker logs -f 는 프로그램이 꺼지면 같이 멈춰서, 다시 켜져도 안 따라감)
#   - 중요한 줄은 색칠: 빨강 = 문제, 초록 = 잘 됨, 노랑 = 다시 켜짐·자동차 도착 같은 큰 사건
#   - 카메라·로봇팔 USB를 뽑거나 꽂으면 "🔌 연결됨 / 빠짐"을 바로 보여 준다 (Pi 쪽 주소를 직접 확인)
#   - 보기만 한다. 로봇팔·자동차에 아무 명령도 보내지 않는다 (로봇 2 규정: 원격 조종 금지)
#
# 사용 (로봇팔 Pi 에서, 컨테이너 밖):
#   bash ~/robot-delivery/arm/arm_vision/watch_log.sh                 ← arm-auto 보기
#   bash ~/robot-delivery/arm/arm_vision/watch_log.sh cam-guard-test  ← 다른 컨테이너 보기
#   끄기: Ctrl+C (보기만 멈춤. 로봇팔 프로그램은 계속 돌아간다)

NAME="${1:-arm-auto}"   # 볼 컨테이너 이름 (안 적으면 arm-auto)
TAIL=30                 # 처음 켰을 때 보여 줄 지난 기록 줄 수

# 색 입히기: 한 줄 들어올 때마다 바로 내용을 보고 색을 붙여 내보낸다
# (awk 를 쓰면 Pi 의 mawk 가 글을 모았다가 한꺼번에 내보내서 실시간이 안 됨 → bash 로 한 줄씩, 11-11 실기)
colorize() {
  local line
  while IFS= read -r line; do                     # 한 줄 읽기 (앞뒤 공백·역슬래시 그대로)
    case "$line" in
      *"다시 열림"*|*"다시 와요"*|*"성공"*|*"자동차가 받음"*|*"준비 완료"*)
        printf '\033[1;32m%s\033[0m\n' "$line" ;;   # 초록: 잘 됨
      *"다시 켜졌어요"*|*"자동차 도착"*|*"자동차가 멈췄습니다"*|*"====="*)
        printf '\033[1;33m%s\033[0m\n' "$line" ;;   # 노랑: 큰 사건
      *"끝냅니다"*|*"실패"*|*"못 "*|*"없어"*|*"안 와요"*|*"안 와서"*|*Traceback*|*Error*|*ERROR*)
        printf '\033[1;31m%s\033[0m\n' "$line" ;;   # 빨강: 문제
      *)
        printf '%s\n' "$line" ;;                    # 나머지: 그대로
    esac
  done
}

# Pi 쪽 USB 고정 이름 (docker/docker-compose.arm.yml 과 같은 주소, 2026-11-09 로봇팔 Pi 에서 확인)
CAMERA_USB="/dev/v4l/by-id/usb-icSpring_icspring_camera-video-index0"
ARM_USB="/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AAF218605-if00"

# USB 감시: 0.5초마다 카메라·로봇팔 USB가 꽂혀 있는지 보고, 바뀌면 바로 알린다 (뒤에서 따로 돈다)
watch_usb() {
  local cam_was="" arm_was=""
  while true; do
    local cam="빠짐" arm="빠짐"
    [ -e "$CAMERA_USB" ] && cam="연결됨"      # 주소가 있으면 꽂혀 있는 것
    [ -e "$ARM_USB" ] && arm="연결됨"
    if [ "$cam" != "$cam_was" ]; then
      if [ "$cam" = "연결됨" ]; then c="1;32"; else c="1;31"; fi   # 연결 = 초록, 빠짐 = 빨강
      echo -e "\033[${c}m🔌 [$(date +%H:%M:%S)] 카메라 USB $cam\033[0m"
      cam_was="$cam"
    fi
    if [ "$arm" != "$arm_was" ]; then
      if [ "$arm" = "연결됨" ]; then c="1;32"; else c="1;31"; fi
      echo -e "\033[${c}m🔌 [$(date +%H:%M:%S)] 로봇팔 USB $arm\033[0m"
      arm_was="$arm"
    fi
    sleep 0.5
  done
}

watch_usb &           # 뒤에서 USB 감시 시작
USB_PID=$!            # 끌 때 같이 끄려고 번호를 적어 둔다
trap 'kill $USB_PID 2>/dev/null; echo; echo "기록 보기를 멈춥니다 (로봇팔 프로그램은 계속 돌아가요)"; exit 0' INT   # Ctrl+C 때 안내
trap 'kill $USB_PID 2>/dev/null' EXIT

echo "[$NAME] 기록을 실시간으로 봅니다 (Ctrl+C = 보기만 멈춤)"
since=""        # 처음엔 지난 기록 TAIL 줄, 그다음부터는 끊긴 시각 이후 기록만
waiting=0       # "기다리는 중" 안내를 이미 했는지 (계속 찍지 않게)
while true; do
  state=$(docker inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null)   # 켜져 있으면 true
  if [ "$state" != "true" ]; then
    if [ "$waiting" = 0 ]; then
      echo -e "\033[1;31m---- [$(date +%H:%M:%S)] $NAME 꺼져 있음. 다시 켜지길 기다리는 중 ----\033[0m"
      waiting=1
    fi
    sleep 1
    continue
  fi
  waiting=0
  if [ -z "$since" ]; then
    docker logs -f --tail "$TAIL" "$NAME" 2>&1 | colorize          # 처음: 최근 기록부터 이어서 실시간
  else
    docker logs -f --since "$since" "$NAME" 2>&1 | colorize        # 다시 켜진 뒤: 끊긴 뒤 기록만 (같은 줄 두 번 안 보이게)
  fi
  since=$(date +%s)     # 여기까지 왔다 = 프로그램이 꺼짐. 이 시각 이후 기록부터 다시 본다
done
