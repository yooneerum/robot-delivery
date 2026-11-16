#!/usr/bin/env bash
# 학습 서버 GPU로 학습 — 강의(D30 p41) 방식 (D 성완)
# 지금 자동차 모델(traffic_signs_640s_7_0.pt)에서 출발해 트랙 사진을 더 가르침 (전이학습)
# 준비: server_setup_lecture.sh 실행 끝, ~/training/dataset/ 에 데이터셋 있음
# 사용: bash train.sh d_v2 dataset_v2 [고정층수]   ← 결과 이름, 데이터셋 폴더, 앞부분 고정 (기본 0 = 고정 안 함)
#   예) bash train.sh d_v5 dataset_v4 10   ← 앞 10층(색·모양을 보는 '눈') 고정 → 원래 모델이 배운 것을 덜 잊음
#   예) bash train.sh d_rf4_416 dataset_rf4 0 416   ← 작은 사진(416)으로 학습 → Pi에서 2배 빠름 (11-11 실측 640: 4.4장/초, 416: 8.7장/초)
set -e
T=~/training
source $T/lecture/.venv_cuda/bin/activate
cd $T/lecture/assignment_ros-02_yolov5_finetune_cuda/src/yolov5

export CUDA_VISIBLE_DEVICES=1          # 서버 GPU 2개 중 우리 팀 몫은 1번 (0번은 짝꿍)

NAME=${1:-d_v1}
FREEZE=${3:-0}                          # 고정할 앞부분 층 수 (YOLOv5s 기준 10 = 앞부분 전체)
DATA=${2:-dataset}                      # ~/training/ 아래 데이터셋 폴더 (판마다 따로 → 이전 판 보존)
BASE=$T/data/traffic_signs_640s_7_0.pt  # 출발점 모델 (Pi에서 읽어 온 원본 사본)
EPOCHS=100                              # 전체 사진을 몇 바퀴 볼지     # 학습 결과 보고 조정
PATIENCE=30                             # 30바퀴 동안 나아지지 않으면 일찍 멈춤
BATCH=32                                # 한 번에 보는 사진 수 (RTX A6000 48GB면 넉넉함)

IMG=${4:-640}                           # 학습 사진 크기. Pi에서도 같은 크기로 돌려야 제 점수가 나옴

python train.py --img $IMG --batch $BATCH --epochs $EPOCHS --patience $PATIENCE \
  --data $T/$DATA/data.yaml --weights $BASE --hyp $T/hyp_track.yaml \
  --freeze $FREEZE --project $T/runs --name $NAME --exist-ok

OUT=$T/traffic_signs_${NAME}.pt         # 새 이름 (Pi의 기존 모델을 덮어쓰지 않도록)
cp $T/runs/$NAME/weights/best.pt $OUT
echo "새 모델: $OUT"
echo "검사 점수: $T/runs/$NAME/results.csv (마지막 줄 mAP_0.5), 그래프: $T/runs/$NAME/*.png"
