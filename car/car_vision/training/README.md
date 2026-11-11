# 트랙 표지판 AI 다시 학습하기 (D 성완)

목표: 지금 자동차 AI(`traffic_signs_640s_7_0.pt`)의 약점 줄이기
— park·red 가짜 인식 줄이기, crosswalk 점수 올리기 (11-09 실기 기록 기준)

방식: 강의 D30 "Object Detection 2"와 같다.
**데이터셋 만들기는 노트북(CPU)**, **학습은 학습 서버(GPU 1번)**, 코드는 강의 코드
(`intclecture/assignment_ros` 브랜치 `02_yolov5_finetune_cuda`, `src/yolov5/train.py`)

- 지금 모델에서 출발하는 전이학습. 이름표 6개 그대로: `0 go, 1 right, 2 park, 3 red, 4 green, 5 crosswalk`
- 모델 크기 그대로 (약 177만 개 숫자, Pi CPU용 작은 모델)
- 화살표(`arrow_right`)는 넣지 않음: OpenCV(`arrow_detector.py`)로 이미 실기 확인됨

## 파일

| 파일 | 어디서 | 하는 일 |
|---|---|---|
| `extract_frames.py` | 노트북 | 영상 → 640x480 사진 (테두리 자름) |
| `prelabel.py` | 노트북 | 지금 모델로 초벌 상자 그리기 |
| (labelImg.exe) | 노트북 | 사람이 상자 고치기 |
| `prepare_dataset.py` | 노트북 | 학습/검사 나누기 + 어두운 사본 + data.yaml |
| `server_setup_lecture.sh` | 서버 | 강의 코드 + venv 설치 (처음 한 번) |
| `hyp_track.yaml` | 서버 | 학습 설정 (좌우 뒤집기 끔, 밝기 변형 크게) |
| `train.sh` | 서버 | GPU 1번으로 학습 → `traffic_signs_<이름>.pt` |
| `roboflow_to_dataset.py` | 노트북 | Roboflow에서 받은 데이터 → 우리 이름표 번호·학습용 dataset (11-10~, 안내: `ROBOFLOW.md`) |

## 데이터 보관 규칙 (보안)

- 사진·영상·모델(`.pt`)은 **GitHub에 올리지 않는다** (`training/.gitignore`). 사람이 찍혀 있음
- 노트북: `Desktop\yolo_train_data\` (강의 코드·venv·사진), 서버: `~/training/` (팀 전용 계정 team04)
- 서버에 GitHub 토큰을 넣지 않는다. 서버 접속은 SSH 키 (비밀번호 대신)
- 대회 후 서버의 `~/training/data/`, `dataset/` 삭제

## 노트북 (CPU): 데이터셋 만들기

```bash
# 강의 코드 CPU 설치 (처음 한 번): Desktop\yolo_train_data\lecture\.venv
#   requirements.txt (torch CPU)
PY=~/Desktop/yolo_train_data/lecture/.venv/Scripts/python
YOLO=~/Desktop/yolo_train_data/lecture/assignment_ros-02_yolov5_finetune_cuda/src/yolov5
D=~/Desktop/yolo_train_data

$PY extract_frames.py "<영상.mp4>" $D/frames --every 10
$PY prelabel.py $YOLO $D/traffic_signs_640s_7_0.pt $D/frames
# → labelImg로 고치기 (아래)
$PY prepare_dataset.py $D/frames --out $D/dataset
```

labelImg (`Downloads\windows_v1.8.1\windows_v1.8.1\labelImg.exe`)에서 고칠 때:
- `Open Dir`와 `Change Save Dir` 둘 다 `frames` 폴더, 왼쪽 형식 버튼이 **YOLO**인지 확인
- 표지판 모서리 빨간 표시에 `red`가 그려져 있으면 **지운다** (가장 중요)
- 표지판·신호등·횡단보도가 있는데 상자가 없으면 **그린다**, 이름표가 틀리면 바꾼다
- 아무것도 없는 사진은 상자 없이 둔다 (빈 `.txt` = "여기엔 없음"을 배움)
- 단축키: `W` 상자 그리기, `Ctrl+S` 저장, `D` 다음 사진, `A` 이전, `Del` 상자 지우기

## 노트북 → 서버 보내기

이 서버는 한 번에 10MB 넘게 보내면 연결이 끊긴다 (11-09 확인) → 2MB 조각으로 나눠 보내고 서버에서 합친다

```bash
cd ~/Desktop/yolo_train_data && tar czf dataset.tar.gz dataset
split -b 2M -d -a 3 dataset.tar.gz part_
# part_* 를 하나씩 scp (실패하면 그 조각만 다시) → 서버에서:
#   cat part_* > dataset.tar.gz && sha256sum dataset.tar.gz && tar xzf dataset.tar.gz -C ~/training
```

## 서버 (GPU): 학습

```bash
ssh team04@<학습서버IP>
bash ~/training/server_setup_lecture.sh      # 처음 한 번 (11-09 완료)
bash ~/training/train.sh d_v1                # 학습 → ~/training/traffic_signs_d_v1.pt
```

- 검사 점수: `~/training/runs/d_v1/results.csv` 마지막 줄 `mAP_0.5` (1에 가까울수록 좋음)
- 이름표별 결과: `~/training/runs/d_v1/confusion_matrix.png`
- 모델(약 4MB)은 한 번에 받아도 됨: `scp team04@<학습서버IP>:~/training/traffic_signs_d_v1.pt .`

## Pi에 올려서 시험 (Pi를 바꾸는 일 → 할 때마다 확인)

- 새 이름으로 컨테이너 `~/ros2_ws/src/yolov5_ros2/config/traffic_signs_d_v1.pt`에 복사 (기존 파일 덮어쓰지 않음, 강의 p42)
- launch의 `"model"` 값만 `traffic_signs_d_v1`로 바꿔 시험
- 서버는 torch 2.8, Pi는 torch 2.3.1 → Pi에서 불러와지는지 먼저 확인 (`# TODO: 실기 확인 필요`)
- 시험 후 C의 `sign_bridge_test` 기준값(`config.py`의 `SB_MIN_SCORE_BY_CLASS`)을 C와 함께 다시 맞춘다

## 겪은 문제

- 서버 `pkg_resources` 없음 오류: setuptools 81부터 빠짐 → `setuptools<81` 설치 (스크립트에 반영)
- 큰 파일 전송 끊김: 위의 조각 전송
