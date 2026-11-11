"""노트북에서 녹화 영상으로 화살표 인식 시험하기 (ROS 없이).

사용법 (저장소 맨 위 폴더에서):
  python car/car_vision/tools/test_arrow_video.py <영상 파일> [결과 영상 파일] [--flip]
  --flip : 영상을 좌우로 뒤집어서 시험 (오른쪽 화살표 → 왼쪽 화살표처럼 보임)

결과: 장면마다 판단을 화면에 적은 영상 + 인식된 시간 목록을 출력한다.
"""
import os
import sys

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))   # car_vision 폴더를 찾게 함
from car_vision.arrow_detector import detect_arrow                   # noqa: E402


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    flip = '--flip' in sys.argv
    src = args[0]
    out = args[1] if len(args) > 1 else 'arrow_result.mp4'
    cap = cv2.VideoCapture(src)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), fps, (640, 480))
    n, last, hits = 0, None, []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if flip:
            frame = cv2.flip(frame, 1)
        direction, info = detect_arrow(frame)
        img = info['img']
        if info['box']:
            x, y, w, h = info['box']
            color = (0, 255, 0) if direction else (0, 200, 255)
            cv2.rectangle(img, (x, y), (x + w, y + h), color, 2)
        cv2.putText(img, f'{n / fps:5.1f}s  {direction or "-"}', (10, 30), 0, 0.9, (0, 0, 255), 2)
        writer.write(img)
        if direction != last:                    # 판단이 바뀐 순간만 기록
            hits.append((n / fps, direction, round(info['bottom'], 2)))
            last = direction
        n += 1
    writer.release()
    print(f'{n}장 처리 → {out}')
    for t, d, b in hits:
        print(f'{t:6.1f}s  {d or "-":5s}  (아래 끝 위치 {b})')


if __name__ == '__main__':
    main()
