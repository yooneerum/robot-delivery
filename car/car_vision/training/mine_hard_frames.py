#!/usr/bin/env python3
"""실전 오답 노트: 주행 영상에서 AI가 '헷갈려하는 장면'만 골라 사진으로 저장 (D 성완, 11-11).

모든 장면을 검수하면 오래 걸린다. AI가 이미 잘 맞히는 장면은 다시 가르쳐도 효과가 적다.
그래서 아래 장면만 고른다 → 사람이 이것만 검수 → 학습하면 적은 사진으로 효과가 크다.
  1) 놓침 의심: 앞뒤 장면에서는 찾았는데 이 장면에서만 못 찾음
  2) 가짜 의심: 앞뒤 장면에는 없는데 이 장면에서만 혼자 찾음
  3) 확신 낮음: 점수가 애매함 (LOW ~ HIGH 사이)
이미 학습에 쓴 사진과 거의 같은 장면은 뺀다 (--known 폴더와 작은 사진으로 비교).

노트북 CPU에서 실행. 결과: <out>/*.jpg + 초벌 *.txt(YOLO) + classes.txt + 고른_이유.txt
사용: python mine_hard_frames.py <yolov5폴더> <모델.pt> <영상.mp4> <out> --crop-px 18,7,0,16 --known <학습 사진 폴더들>
"""
import argparse
import os
import pathlib
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import torch

LOW, HIGH = 0.25, 0.6      # 이 사이 점수 = 확신 낮음        # TODO: 결과 보고 조정
WINDOW = 2                 # 앞뒤 몇 장면을 보고 놓침·가짜를 판단할지
SAME_DIFF = 4.0            # 작은 사진(32x24) 밝기 차이 평균이 이보다 작으면 '같은 장면'


def thumb(img):
    """같은 장면 비교용 작은 흑백 사진"""
    return cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (32, 24), interpolation=cv2.INTER_AREA).astype(np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('yolo_dir')
    ap.add_argument('weights')
    ap.add_argument('video')
    ap.add_argument('out')
    ap.add_argument('--crop-px', default='0,0,0,0', help='녹화 영상 테두리 "위,아래,왼쪽,오른쪽"')
    ap.add_argument('--every', type=int, default=5, help='몇 장마다 한 장 검사 (30fps에서 5 = 1초에 6장)')
    ap.add_argument('--prefix', default='mine')
    ap.add_argument('--known', nargs='*', default=[], help='이미 학습에 쓴 사진 폴더들 (같은 장면 빼기)')
    ap.add_argument('--max', type=int, default=300, help='최대 몇 장 고를지')
    a = ap.parse_args()

    if os.name == 'nt':
        pathlib.PosixPath = pathlib.WindowsPath     # 서버(리눅스)에서 만든 모델을 윈도우에서 열기 위한 우회
    model = torch.hub.load(a.yolo_dir, 'custom', path=str(Path(a.weights).resolve()), source='local', device='cpu')
    model.conf = LOW
    names = model.names if isinstance(model.names, list) else [model.names[k] for k in sorted(model.names)]

    # 1) 영상을 훑으며 장면마다 AI 결과 저장
    t, b, l, r = (int(v) for v in a.crop_px.split(','))
    cap = cv2.VideoCapture(a.video)
    frames, dets = [], []          # (번호, 사진), [(이름표, 점수, x,y,w,h 비율)]
    i = 0
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        if i % a.every == 0:
            h, w = fr.shape[:2]
            fr = cv2.resize(fr[t:h - b, l:w - r], (640, 480))     # 테두리 자르고 차 카메라 크기로
            if fr.mean() > 15:                                     # 검은 화면 건너뜀
                res = model(fr[:, :, ::-1], size=640).xywhn[0].tolist()   # AI는 RGB 순서
                frames.append((i, fr))
                dets.append([(names[int(c)], s, x, y, ww, hh) for x, y, ww, hh, s, c in res])
        i += 1
    print(f'검사한 장면 {len(frames)}개')

    # 2) 헷갈리는 장면 고르기
    strong = [{n for n, s, *_ in d if s >= HIGH} for d in dets]           # 확실히 찾은 이름표
    picked = {}
    for k, d in enumerate(dets):
        near = [strong[j] for j in range(max(0, k - WINDOW), min(len(dets), k + WINDOW + 1)) if j != k]
        here = {n for n, *_ in d}
        for n in set.union(set(), *near) - here:
            if sum(n in s for s in near) >= WINDOW:                       # 앞뒤 대부분 찾았는데 여기만 없음
                picked.setdefault(k, set()).add(f'놓침?{n}')
        for n in strong[k]:
            if not any(n in s for s in near):                             # 여기서만 혼자 찾음
                picked.setdefault(k, set()).add(f'가짜?{n}')
        for n, s, *_ in d:
            if LOW <= s < HIGH:
                picked.setdefault(k, set()).add(f'애매:{n}{s:.2f}')

    # 3) 이미 학습한 사진과 같은 장면 빼기 + 서로 너무 비슷한 장면 빼기
    known = [thumb(cv2.imread(str(p))) for d in a.known for p in Path(d).glob('*.jpg') if '_dark' not in p.stem and '_rep' not in p.stem]
    known = np.stack(known) if known else np.zeros((0, 24, 32), np.float32)
    print(f'비교할 학습 사진 {len(known)}장')
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    kept, why, reasons = [], Counter(), []
    for k in sorted(picked):
        th = thumb(frames[k][1])
        if len(known) and np.abs(known - th).mean(axis=(1, 2)).min() < SAME_DIFF:
            why['이미 학습한 장면'] += 1
            continue
        if kept and min(np.abs(kt - th).mean() for kt in kept[-10:]) < SAME_DIFF:
            why['바로 앞에 고른 장면과 같음'] += 1
            continue
        if len(kept) >= a.max:
            why['최대 장수 넘음'] += 1
            continue
        kept.append(th)
        idx, fr = frames[k]
        stem = f'{a.prefix}_{idx:06d}'
        cv2.imwrite(str(out / f'{stem}.jpg'), fr)
        lines = [f'{names.index(n)} {x:.6f} {y:.6f} {w:.6f} {h:.6f}' for n, s, x, y, w, h in dets[k] if s >= LOW]
        (out / f'{stem}.txt').write_text(''.join(ln + '\n' for ln in lines))   # 초벌 상자 (사람이 고침)
        reasons.append(f'{stem}: {" ".join(sorted(picked[k]))}')
        for rsn in picked[k]:
            why[rsn.split('?')[0].split(':')[0]] += 1
    (out / 'classes.txt').write_text('\n'.join(names) + '\n')
    (out / '고른_이유.txt').write_text('\n'.join(reasons) + '\n', encoding='utf-8')
    print(f'고른 사진 {len(kept)}장 → {out}')
    print('이유별:', dict(why))


if __name__ == '__main__':
    main()
