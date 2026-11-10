# car_vision 표지판·신호등 AI 모델 (D 성완)

| 파일 | 만든 날 | 학습 데이터 | 서버 검사 점수 (mAP_0.5) | Pi 사용 |
|---|---|---|---|---|
| `traffic_signs_d_v4.pt` | 11-10 | `dataset_v4` (주차 영상 추가, 빨간불 사진 4배) | 0.914 (precision 0.873, recall 0.910) | 시험 예정 |

- 출발점: 원래 자동차 모델 `traffic_signs_640s_7_0.pt` (YOLOv5 v7.0)에서 전이학습. 학습 방법은 `../training/README.md`
- 이름표: go / right / park / red / green / crosswalk (원래 모델과 같음)
- SHA256 `c0cb93f9c9d0be0339c74e266e22f4ac9cb256bc59a86edf19a1e5c1f06a7ca0` (Pi에 옮긴 뒤 같은 파일인지 확인용)

## Pi에서 쓰는 법
1. 컨테이너 `~/ros2_ws/src/yolov5_ros2/config/`에 **새 이름 그대로** 복사 (기존 `traffic_signs_640s_7_0.pt` 덮어쓰지 않음)
2. 실행할 때 모델 이름만 바꿔 시험: `-p model:=traffic_signs_d_v4`
3. 실기 결과는 `docs/감점_체크리스트.md`의 "AI 인식 현황" 표에 적는다

# TODO: 실기 확인 필요 — 빨간불·주차 표지판 인식이 d_v3보다 나아졌는지 Pi 카메라로 시험
