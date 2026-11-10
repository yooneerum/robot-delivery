#!/usr/bin/env bash
# 새 영상 → labelImg로 고칠 준비까지 한 번에 (노트북 CPU, D 성완)
#   1) 영상에서 사진 뽑기 (640x480)
#   2) 지금 AI로 초벌 상자 (표지판·신호등·횡단보도)
#   3) 이름이 저장되는 XML로 바꾸기 (labelImg PascalVOC)
#   4) OpenCV로 바닥 우회전 표시(turn_right) 초벌 상자
# 사용 (Git Bash):
#   bash new_video.sh "<영상 경로>" <폴더이름> [몇 장마다 1장, 기본 15] [--crop | 위,아래,왼쪽,오른쪽]
#   예) bash new_video.sh "C:/Users/lenovo/Downloads/새영상.mp4" frames3 15 19,7,22,16
# 주의: 화면에 AI 결과 상자·글씨가 덧그려진 영상은 쓰지 않는다 (AI가 덧그림을 보고 배움)
set -e
cd "$(dirname "$0")"
export PYTHONIOENCODING=utf-8

VIDEO="$1"; NAME="$2"; EVERY="${3:-15}"; CROP="$4"
[ -n "$VIDEO" ] && [ -n "$NAME" ] || { echo "사용: bash new_video.sh \"<영상>\" <폴더이름> [간격] [--crop]"; exit 1; }

D=~/Desktop/yolo_train_data
PY=$D/lecture/.venv/Scripts/python
YOLO=$D/lecture/assignment_ros-02_yolov5_finetune_cuda/src/yolov5
OUT=$D/$NAME
[ -e "$OUT" ] && { echo "$OUT 폴더가 이미 있어요. 다른 이름을 쓰세요 (덮어쓰기 방지)"; exit 1; }

CROPOPT="--no-crop"                                           # 테두리 없음 (기본)
[ "$CROP" = "--crop" ] && CROPOPT=""                          # 11-09 오후 3시 영상과 같은 테두리
[[ "$CROP" =~ ^[0-9]+,[0-9]+,[0-9]+,[0-9]+$ ]] && CROPOPT="--crop-px $CROP"   # 위,아래,왼쪽,오른쪽 픽셀 직접 지정
$PY extract_frames.py "$VIDEO" "$OUT" --every "$EVERY" --prefix "$NAME" $CROPOPT
$PY prelabel.py "$YOLO" "$D/traffic_signs_640s_7_0.pt" "$OUT" 2>&1 | grep -E "이름표|초벌"
mkdir -p "$D/prelabel_backup_$NAME" && cp "$OUT"/*.txt "$D/prelabel_backup_$NAME/"     # 초벌 원본 보관
$PY yolo_to_voc.py "$OUT" --classes go right park red green crosswalk --move-txt "$D/old_txt/$NAME"
$PY prelabel_arrow.py "$OUT"
echo "준비 끝 → labelImg: Open Dir / Change Save Dir 둘 다 $OUT, 형식 PascalVOC"
