#!/usr/bin/env python3
"""지금 모델로 '초벌 라벨' 만들기 (D 성완).

사진마다 상자를 사람이 처음부터 그리면 오래 걸린다. 지금 모델이 먼저 상자를 그리고, 사람은 틀린 것만 고친다.
결과: <사진폴더>/*.txt (YOLO 형식) + classes.txt  → labelImg로 바로 열 수 있음
노트북 CPU에서 실행. 강의(D30 p14) 방식대로 강의 코드의 yolov5 폴더에서 모델을 불러온다 (인터넷 안 씀)
사용: python prelabel.py <강의코드>/src/yolov5 traffic_signs_640s_7_0.pt data/frames
"""
import argparse
from collections import Counter
from pathlib import Path

import torch

# 이름표별 최소 점수. 11-09 실기에서 가짜가 많았던 red·park는 높게 → 사람이 직접 추가하는 편이 안전
MIN_SCORE = {'red': 0.5, 'park': 0.5}
DEFAULT_SCORE = 0.3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('yolo_dir', help='강의 코드의 src/yolov5 폴더')
    ap.add_argument('weights')
    ap.add_argument('img_dir')
    ap.add_argument('--overwrite', action='store_true', help='이미 고친 라벨(.txt)도 덮어씀')
    a = ap.parse_args()

    # source='local' : GitHub에서 받지 않고 내 컴퓨터의 강의 코드 폴더를 씀
    model = torch.hub.load(a.yolo_dir, 'custom', path=str(Path(a.weights).resolve()), source='local', device='cpu')
    model.conf = 0.25
    names = model.names if isinstance(model.names, list) else [model.names[k] for k in sorted(model.names)]
    img_dir = Path(a.img_dir)
    (img_dir / 'classes.txt').write_text('\n'.join(names) + '\n')   # 이름표 순서 = 모델 순서 (바꾸면 안 됨)
    print('이름표 순서:', names)

    count = Counter()
    for img in sorted(img_dir.glob('*.jpg')):
        txt = img.with_suffix('.txt')
        if txt.exists() and not a.overwrite:
            continue                                   # 사람이 고친 라벨 보호
        pred = model(str(img), size=640).xywhn[0]      # [가운데x, 가운데y, 너비, 높이, 점수, 이름표번호] (0~1 비율)
        lines = []
        for x, y, w, h, score, c in pred.tolist():
            name = names[int(c)]
            if score < MIN_SCORE.get(name, DEFAULT_SCORE):
                continue
            lines.append(f'{int(c)} {x:.6f} {y:.6f} {w:.6f} {h:.6f}')
            count[name] += 1
        txt.write_text('\n'.join(lines) + ('\n' if lines else ''))   # 빈 파일 = "아무것도 없는 사진" (이것도 학습에 도움)
    print('초벌 상자 수:', dict(count))


if __name__ == '__main__':
    main()
