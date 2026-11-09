# taeyeon — 태연 (B 담당)

| 항목 | 내용 |
|---|---|
| 이름 | 태연 |
| 담당 | B — 로봇팔 비전·통신 |
| 맡은 폴더 | `arm/arm_vision/`, `interfaces/` |
| 겸임 | 통신 약속 관리자 |
| 작업 브랜치 | `feature/B-arm-vision` |

## 맡은 일

- 카메라로 자동차를 스스로 감지 (사람이 시작 신호를 주지 않음)
- 자동차 바구니의 포스트잇 색(빨강/파랑) 인식 — 오인식 시 -20
- 정지 요청(`/arm/stop_request`) 전송, 정지 확인(`/car/stopped`) 수신
- 상차 결과(`/arm/load_result`) 전송, ACK 올 때까지 1초마다 재전송
- `interfaces/topics.py` 관리 (바꿀 때는 팀 합의)
