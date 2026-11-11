#!/usr/bin/env bash
# arm/arm_vision/watch_log.sh  ← B 담당
# 로봇팔 자동 실행(arm-auto)의 기록을 실시간으로 계속 보여 준다.
#   - 프로그램이 꺼졌다가 Docker가 다시 켜도 끊기지 않고 이어서 보여 준다
#     (docker logs -f 는 프로그램이 꺼지면 같이 멈춰서, 다시 켜져도 안 따라감)
#   - 중요한 줄은 색칠: 빨강 = 문제, 초록 = 잘 됨, 노랑 = 다시 켜짐·자동차 도착 같은 큰 사건
#   - 보기만 한다. 로봇팔·자동차에 아무 명령도 보내지 않는다 (로봇 2 규정: 원격 조종 금지)
#
# 사용 (로봇팔 Pi 에서, 컨테이너 밖):
#   bash ~/robot-delivery/arm/arm_vision/watch_log.sh                 ← arm-auto 보기
#   bash ~/robot-delivery/arm/arm_vision/watch_log.sh cam-guard-test  ← 다른 컨테이너 보기
#   끄기: Ctrl+C (보기만 멈춤. 로봇팔 프로그램은 계속 돌아간다)

NAME="${1:-arm-auto}"   # 볼 컨테이너 이름 (안 적으면 arm-auto)
TAIL=30                 # 처음 켰을 때 보여 줄 지난 기록 줄 수

# 색 입히기: 줄 내용에 따라 앞뒤에 색 코드를 붙인다 (fflush = 바로바로 화면에 내보내기)
colorize() {
  awk '
    /다시 켜졌어요|자동차 도착|자동차가 멈췄습니다|=====/        { print "\033[1;33m" $0 "\033[0m"; fflush(); next }  # 노랑: 큰 사건
    /끝냅니다|실패|못 |없어|안 와요|안 와서|Traceback|Error|ERROR/ { print "\033[1;31m" $0 "\033[0m"; fflush(); next }  # 빨강: 문제
    /성공|자동차가 받음|다시 와요|준비 완료/                     { print "\033[1;32m" $0 "\033[0m"; fflush(); next }  # 초록: 잘 됨
                                                                 { print; fflush() }                                   # 나머지: 그대로
  '
}

trap 'echo; echo "기록 보기를 멈춥니다 (로봇팔 프로그램은 계속 돌아가요)"; exit 0' INT   # Ctrl+C 때 안내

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
