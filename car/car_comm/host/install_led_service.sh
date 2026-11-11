#!/bin/bash
# 빵판 LED 서버를 "Pi가 켜지면 자동 실행"으로 등록한다 (D 성완)
#
# 설치:   sudo bash install_led_service.sh
# 지우기: sudo bash install_led_service.sh --remove
#
# 이 파일이 있는 폴더의 led_gpio_server.py를 등록한다.
# 폴더를 옮기면(예: d_ws → team_ws) 새 폴더에서 다시 실행하면 된다.

set -e                                          # 중간에 실패하면 바로 멈춤
NAME=led_gpio_server
UNIT=/etc/systemd/system/$NAME.service
DIR="$(cd "$(dirname "$0")" && pwd)"            # 이 스크립트가 있는 폴더

if [ "$(id -u)" -ne 0 ]; then
    echo "관리자 권한이 필요해요: sudo bash $0"
    exit 1
fi

if [ "$1" = "--remove" ]; then
    systemctl disable --now $NAME.service || true   # 끄고 자동 실행 해제
    rm -f "$UNIT"
    systemctl daemon-reload
    echo "자동 실행을 지웠어요"
    exit 0
fi

# 설정 파일의 @SERVER@ 자리에 실제 서버 경로를 넣어서 시스템 폴더에 저장
sed "s#@SERVER@#$DIR/led_gpio_server.py#" "$DIR/$NAME.service" > "$UNIT"
systemctl daemon-reload                         # 새 설정 읽기
systemctl enable --now $NAME.service            # 부팅 때 자동 실행 + 지금 바로 켜기
sleep 1
systemctl status --no-pager $NAME.service | head -5
echo "설치 끝: Pi를 껐다 켜도 서버가 자동으로 켜져요"
