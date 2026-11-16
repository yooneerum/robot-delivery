#!/bin/bash
# 주행 시험 패널 설치 (C) — 🍓 Pi 본체에서 실행 (컨테이너 아님)
#
# 설치·갱신:   bash install.sh          (sudo 비밀번호를 물을 수 있음)
# 지우기:      bash install.sh --remove
#
# 저장소에서 바로 돌리지 않고 ~/drive_panel 로 복사해서 돌린다.
# → 패널이 git pull·브랜치 임시 합치기를 해도 돌고 있는 패널 파일은 안 바뀐다.
# 패널 코드를 고친 뒤에는 이 스크립트를 다시 실행하면 새 코드로 다시 켜진다.

set -e
NAME=drive_panel
DEST="$HOME/drive_panel"
UNIT=/etc/systemd/system/$NAME.service
SRC="$(cd "$(dirname "$0")" && pwd)"

if [ "$1" = "--remove" ]; then
    sudo systemctl disable --now $NAME.service || true
    sudo rm -f "$UNIT"
    sudo systemctl daemon-reload
    echo "자동 실행을 지웠어요 (파일은 $DEST 에 남아 있음)"
    exit 0
fi

if ! groups | grep -qw docker; then
    echo "주의: $USER 가 docker 그룹이 아니에요. 패널이 컨테이너에 명령을 못 넣을 수 있어요."
fi

mkdir -p "$DEST"
cp "$SRC/drive_panel.py" "$SRC/panel.html" "$DEST/"

sed -e "s#@USER@#$USER#" -e "s#@DEST@#$DEST#" "$SRC/drive_panel.service" | sudo tee "$UNIT" > /dev/null
sudo systemctl daemon-reload
sudo systemctl enable $NAME.service
sudo systemctl restart $NAME.service
sleep 2
sudo systemctl status --no-pager $NAME.service | head -6
journalctl -u $NAME.service -n 5 --no-pager 2>/dev/null || true

IP=$(hostname -I | awk '{print $1}')
echo
echo "설치 끝. 노트북 브라우저에서:  http://$IP:8090"
echo "접속 번호:                      $(cat "$HOME/.drive_panel_pin" 2>/dev/null || echo '(잠시 뒤 cat ~/.drive_panel_pin)')"
