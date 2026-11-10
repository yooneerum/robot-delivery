# Roboflow 팀 라벨링 안내 (D 성완, 11-10)

표지판·신호등 사진에 상자 그리기(라벨링)를 **labelImg(한 사람·한 컴퓨터)** 에서 **Roboflow(웹사이트에서 여럿이 같이)** 로 옮긴다.
**학습은 지금처럼 우리 학습 서버(`train.sh`)에서 한다.** Pi의 `yolov5_ros2`가 YOLOv5 v7.0 `.pt` 모델만 읽기 때문이다.
비교 기준은 labelImg로 만든 **d_v6** (`../models/README.md`). Roboflow로 만든 모델이 더 좋을 때만 바꾼다.

## 한눈에 보기

| 순서 | 누가 | 할 일 | 걸리는 시간(예상) |
|---|---|---|---|
| 0 | 성완 | 보안 확인 (비공개 프로젝트가 되는지) | 5분 |
| 1 | 성완 | 가입 → 작업 공간·프로젝트 만들기 → 팀원 초대 | 10분 |
| 2 | 팀원 | 초대 메일 받고 가입 → 프로젝트 들어오기 | 5분 |
| 3 | 성완 | 사진 zip 8개 올리기 | 15분 |
| 4 | **모두** | 맡은 사진의 상자 고치기 | 사진 100장에 30분쯤 |
| 5 | 성완 | 버전 만들고 내려받기 | 10분 |
| 6 | 성완 + Claude | 우리 형식으로 바꾸기 → 서버 학습 → d_v6와 비교 | 1시간 |

```text
노트북 zip ──올리기──▶ Roboflow (팀원이 같이 상자 고치기)
                          │ "YOLOv5 PyTorch"로 내려받기
                          ▼
노트북 roboflow_to_dataset.py (이름표 번호 맞추기·나누기·어두운 사본)
                          │ 2MB 조각으로 서버에 보내기 (README.md)
                          ▼
학습 서버 train.sh → traffic_signs_<이름>.pt → Pi에서 시험
```

---

## 0단계 (성완): 시작 전 보안 확인

- 사진에 **사람(얼굴·손·다리)이 찍혀 있다.** Roboflow 무료 요금제는 프로젝트가 **공개(인터넷의 누구나 볼 수 있음)** 로 만들어질 수 있다.
  - 프로젝트를 만들 때 **Private(비공개)** 를 고를 수 있는지 먼저 본다.  # TODO: 요금제 확인 필요
  - 고를 수 없으면: 사람이 크게 찍힌 사진은 빼고 올리거나, 학교·교육용 요금제가 있는지 알아본다.
- 계정은 **각자 자기 이메일로** 만든다. 한 계정을 같이 쓰지 않는다 (비밀번호를 나눠 갖게 됨).
- 비밀번호와 **Roboflow API 키**(프로그램이 Roboflow에 접속할 때 쓰는 비밀 열쇠)는 코드·문서·GitHub·카톡에 쓰지 않는다.
- 대회가 끝나면 Roboflow 프로젝트를 지운다.

## 1단계 (성완): 프로젝트 만들고 팀원 초대

1. [roboflow.com](https://roboflow.com) → **Sign Up** (가입)
2. Workspace(팀 작업 공간) 이름 정하기. 예: `robot-delivery-team4`
3. **Create New Project**
   - Project Type: **Object Detection** (사진 속 물건에 상자 그리기)
   - Project Name: `track-signs`
   - What are you detecting?: `signs`
   - 공개/비공개를 고르는 칸이 있으면 **Private**
4. 왼쪽 아래 **Settings → Members(팀원) → Invite**
   - 연주(A), 태연(B), 이름(C)의 이메일을 적고 역할은 **Labeler**(상자만 그리는 사람) 또는 **Admin**(관리자)

## 2단계 (팀원): 초대 받고 들어오기

1. 메일함에서 Roboflow 초대 메일을 연다 (안 보이면 스팸함 확인)
2. 메일의 링크로 들어가서 **자기 이메일로** 가입
3. 왼쪽 목록에 `track-signs` 프로젝트가 보이면 끝

## 3단계 (성완): 사진 올리기

노트북 `바탕화면\yolo_train_data\roboflow_upload\`의 zip을 **하나씩** 올린다.
zip 안에는 사진(.jpg)과 상자 파일(.xml, PascalVOC 형식)이 같이 있어서 **상자까지 같이 올라간다**.

1. 프로젝트 왼쪽 **Upload Data** → zip 파일을 끌어다 놓기
2. **Batch Name**(묶음 이름)에 zip 이름을 그대로 적는다 (어느 영상 사진인지 나중에 찾기 쉬움)
3. 올라간 사진에 상자가 그려져 보이는지 확인 → **Save and Continue**

| zip | 사진 수 | 상태 |
|---|---|---|
| `1_검수완료_frames.zip` | 318 | labelImg로 검수 끝 |
| `1_검수완료_frames2.zip` | 231 | 〃 |
| `1_검수완료_frames3.zip` | 423 | 〃 (`light_yellow` 8개 있음 → 지워도 됨) |
| `1_검수완료_frames4.zip` | 7 | 〃 (Pi 카메라 원본) |
| `1_검수완료_frames5.zip` | 432 | 〃 |
| `1_검수완료_frames6.zip` | 551 | 〃 |
| `1_검수완료_frames7.zip` | 343 | 〃 (실내 신호등, 11-10) |
| `2_검수전_frames8.zip` | 674 | **AI 초벌 상자만 있음 → 4단계에서 꼭 검수** (트랙 신호등, 11-10) |

## 4단계 (모두): 상자 고치기

### 일 나누기 (성완)
- **Annotate**(라벨링) 화면 → 묶음 선택 → **Assign**(맡기기)으로 사람마다 나눈다
- 먼저 `2_검수전_frames8`(674장)을 4명이 나눈다 → 1인당 약 170장
- 시간이 남으면 `1_검수완료` 묶음을 다시 한 번 훑는다 (다른 사람 눈으로 보면 실수가 보인다)

### 이름표는 이 7개만 (소문자 그대로)

철자가 다르면 학습할 때 빠진다. Roboflow가 이름을 고르라고 할 때 **새로 타자 치지 말고 목록에서 고른다**.

| 이름표 | 무엇 | 그릴 때 |
|---|---|---|
| `go` | 직진 표지판 | 표지판 동그라미에 딱 맞게 |
| `right` | 우회전 표지판 | 〃 |
| `park` | 주차 표지판 | 〃 |
| `red` | 신호등 빨간불 | **켜진 불**만, 불 동그라미에 딱 맞게 |
| `green` | 신호등 초록불 | 〃 |
| `crosswalk` | 횡단보도 | 보이는 횡단보도 **전부** (멀리 있는 것도) |
| `turn_right` | 바닥 우회전 화살표 | 화살표 전체를 감싸게 |

### 꼭 지킬 규칙
- 표지판 **모서리의 빨간 표시**를 `red`로 그린 상자는 **지운다** (예전 AI가 가장 많이 틀린 것)
- **노란불은 상자 없이** 둔다 (`YELLOW`를 쓸지는 아직 B 태연과 합의 전)
- 신호등을 **손으로 들고 있거나**, **화면 끝에 반쯤 잘린** 사진은 사진째 **지운다** (헷갈리는 답을 가르치게 됨)
- 아무것도 없는 사진은 상자 없이 두고 **Null**(없음) 표시 ("여기엔 없음"도 배운다)
- 상자는 물건에 **딱 맞게**. 너무 크면 배경까지 배운다

### 화면 쓰는 법 (단축키)
Roboflow 화면의 버튼 이름·단축키는 바뀔 수 있다. 처음 들어가면 오른쪽 위 `?`(도움말)에서 단축키 목록을 한 번 본다.  # TODO: 실제 화면에서 확인 필요

| 키 | 하는 일 |
|---|---|
| `B` 또는 상자 도구 | 상자 그리기 (끌어서 그린 뒤 이름 고르기) |
| 상자 클릭 → `Delete` | 상자 지우기 |
| `→` / `←` | 다음 / 이전 사진 |
| 저장 | **자동 저장** (따로 누를 필요 없음) |

다 했으면 **Mark as Done**(끝냄) → 성완이 **Approve**(승인)하면 데이터셋에 들어간다.

## 5단계 (성완): 버전 만들고 내려받기

**Generate**(버전 만들기)에서:

| 항목 | 설정 | 이유 |
|---|---|---|
| Train/Valid/Test Split | 그대로 | 우리 도구가 연속 장면 기준으로 다시 나눔 |
| Preprocessing → Resize | **끄기** (또는 640x480) | 차 카메라가 640x480. 640x640으로 늘리면 모양이 달라짐 |
| Preprocessing → Auto-Orient | 켜도 됨 | |
| Augmentation(사진 변형) | **넣지 않기** | 서버 `hyp_track.yaml`에서 함. 특히 **좌우 뒤집기(Flip) 절대 금지** (우회전이 좌회전이 됨) |

→ **Export Dataset → Format: "YOLOv5 PyTorch" → "Download zip to computer"**
(코드로 받는 방식은 API 키가 화면에 나오므로 쓰지 않는다)
→ 노트북 `바탕화면\yolo_train_data\roboflow\v1\`에 푼다 (버전마다 v1, v2 … 새 폴더)

## 6단계 (성완 + Claude): 우리 형식으로 바꾸고 학습

```bash
cd ~/Desktop/robot-delivery/car/car_vision/training
PY=~/Desktop/yolo_train_data/lecture/.venv/Scripts/python
D=C:/Users/lenovo/Desktop/yolo_train_data

# Roboflow 번호(가나다순) → 우리 번호(go,right,park,red,green,crosswalk,turn_right)
# 연속 장면 10장씩 묶어 학습/검사 나누기 + 어두운 사본 + 빨간불 4배
MSYS_NO_PATHCONV=1 $PY roboflow_to_dataset.py $D/roboflow/v1 --out $D/dataset_rf1 \
  --server-path /home/team04/training/dataset_rf1 --repeat red=4
```

- 왜 바꾸나: Roboflow는 이름표 번호를 가나다(알파벳)순으로 다시 매긴다 (`0 crosswalk, 1 go, 2 green …`). 그대로 학습하면 빨간불·초록불 이름이 뒤섞인다
- `MSYS_NO_PATHCONV=1`: Git Bash가 `/home/...`을 `C:/Program Files/Git/home/...`으로 바꿔 버리는 것을 막음 (11-10 겪음)
- 그다음은 `README.md`의 "노트북 → 서버 보내기", "서버 (GPU): 학습"과 같다: `bash ~/training/train.sh d_rf1 dataset_rf1`
- 결과를 d_v6와 비교해 `docs/감점_체크리스트.md` "AI 인식 현황" 표에 적는다

## 막히면

| 문제 | 해결 |
|---|---|
| 초대 메일이 안 옴 | 스팸함 확인 → 성완이 Members에서 다시 Invite |
| zip을 올렸는데 상자가 안 보임 | zip 안에 .jpg와 .xml 이름이 같은지 확인 (예: `frames8_000000.jpg` + `frames8_000000.xml`) |
| 이름표 목록에 이상한 이름이 생김 (`Red`, `green ` 등) | 프로젝트 **Classes** 화면에서 바른 이름으로 합치기(Rename/Merge) |
| 사진 수 한도에 걸림 | 무료 요금제 한도일 수 있음  # TODO: 한도 확인 필요 → 비슷한 사진(차가 멈춰 있던 구간)부터 지우기 |
| Roboflow 안에서 바로 학습(Train) 버튼 | 결과 모델을 Pi의 `yolov5_ros2`에 그대로 넣을 수 있는지 확인 안 함  # TODO: 확인 필요 → 지금은 우리 서버에서 학습 |
