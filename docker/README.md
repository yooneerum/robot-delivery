# docker — Dockerfile, docker-compose (A 담당)

| 항목 | 내용 |
|---|---|
| 담당 | A (연주) — Docker 관리자 |
| 수정 권한 | **A만 수정**한다. 다른 팀원은 읽기만 하고, 고칠 일이 있으면 A에게 알린다. |

## 규칙 요약

- 로봇팔 이미지 `team/arm:vX.Y` (새로 빌드), 자동차 이미지 `team/car:vX.Y` (`FROM ros:humble-export`)
- `latest`만 쓰지 않고 버전 번호를 붙인다.
- `network_mode: host`, `ROS_DOMAIN_ID=4`, `--privileged` 대신 필요한 장치만 연결
