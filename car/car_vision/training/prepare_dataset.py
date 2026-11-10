#!/usr/bin/env python3
"""라벨 고친 사진 → 학습용 묶음(dataset) 만들기 (D 성완).

1) labelImg PascalVOC 라벨(.xml, 이름 저장)을 YOLO 형식(.txt, 번호)으로 바꾼다 — 번호는 아래 CLASSES 순서로 고정
   (강의 D30 p39 xml2yolo와 같은 일. 11-10: labelImg YOLO 형식은 번호가 어긋나는 문제가 있어 XML로 바꿈)
2) 학습용(train) / 검사용(val) 나누기 : 연속 장면 10장을 한 묶음으로 같은 쪽에 넣음
   (바로 옆 장면이 양쪽에 섞이면 "답을 보고 시험 보는" 꼴이라 점수가 부풀려짐)
3) 학습용 사진마다 '어두운 사본'을 하나 더 만든다 : 실제 차 카메라는 평균 밝기 21/255로 매우 어둡고 초록빛 (11-09)
4) (선택) 드문 이름표가 든 학습 사진을 여러 번 넣기 --repeat red=3 (11-10 d_v3: red만 점수가 낮음)
5) dataset/data.yaml 작성
사용: python prepare_dataset.py frames frames2 [captures ...] --out dataset
"""
import argparse
import random
import shutil
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

# 이름표 순서 = 학습 번호. 앞 6개는 지금 자동차 모델과 같은 순서 (바꾸면 안 됨), 7번째 turn_right = 바닥 우회전 표시 (11-10 추가)
CLASSES = ['go', 'right', 'park', 'red', 'green', 'crosswalk', 'turn_right']

VAL_RATIO = 0.2        # 20%는 검사용
GROUP = 10             # 연속 10장 = 한 묶음
DARK_GAIN = (0.12, 0.35)        # 밝기를 원래의 12~35%로   # TODO: 실기 확인 필요 (Pi 사진과 눈으로 비교)
GREEN_TINT = (0.80, 1.10, 0.85) # (파랑, 초록, 빨강) 배수 → 초록빛  # TODO: 실기 확인 필요
SEED = 0


def make_dark(img, rng):
    """차 카메라처럼 어둡고 초록빛 나고 잡티 있는 사진으로 바꿈."""
    f = img.astype(np.float32) * rng.uniform(*DARK_GAIN)
    f *= np.array(GREEN_TINT, dtype=np.float32)
    f += rng.normal(0, 2.0, f.shape)            # 어두운 카메라의 잡티
    return np.clip(f, 0, 255).astype(np.uint8)


def xml_to_yolo(xml_path, unknown):
    """labelImg XML → YOLO 줄 목록 ['번호 가운데x 가운데y 너비 높이' (0~1 비율)]"""
    root = ET.parse(xml_path).getroot()
    w = float(root.findtext('size/width'))
    h = float(root.findtext('size/height'))
    lines = []
    for obj in root.iter('object'):
        name = obj.findtext('name').strip()
        if name not in CLASSES:
            unknown[name] += 1                  # 목록에 없는 이름(오타 등)은 빼고 알려 줌
            continue
        b = obj.find('bndbox')
        x1, y1, x2, y2 = (float(b.findtext(k)) for k in ('xmin', 'ymin', 'xmax', 'ymax'))
        lines.append(f'{CLASSES.index(name)} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} '
                     f'{(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}')
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src_dirs', nargs='+', help='사진(.jpg)+라벨(.xml)이 같이 있는 폴더들')
    ap.add_argument('--out', default='dataset')
    ap.add_argument('--no-dark', nargs='*', default=[], help='이미 어두운 Pi 원본 사진 폴더 (사본 안 만듦)')
    ap.add_argument('--repeat', nargs='*', default=[], help='이름표=배수, 예) red=3 → red가 든 학습 사진을 3번 넣음')
    ap.add_argument('--server-path', default='/home/team04/training/dataset',
                    help='학습 서버에서 dataset 폴더가 놓일 절대 경로 (강의 p13: data.yaml은 절대 경로여야 함)')
    a = ap.parse_args()

    repeat = {k: int(v) for k, v in (r.split('=') for r in a.repeat)}
    rng = np.random.default_rng(SEED)
    random.seed(SEED)
    out = Path(a.out)
    if out.exists():
        shutil.rmtree(out)                       # 매번 새로 만듦 (원본 폴더는 건드리지 않음)
    for s in ('train', 'val'):
        (out / 'images' / s).mkdir(parents=True)
        (out / 'labels' / s).mkdir(parents=True)

    n = Counter()
    boxes, unknown = Counter(), Counter()
    no_dark = {Path(p).resolve() for p in a.no_dark}
    for d in map(Path, a.src_dirs):
        imgs = sorted(p for p in d.glob('*.jpg') if p.with_suffix('.xml').exists())   # 라벨 있는 사진만
        groups = [imgs[i:i + GROUP] for i in range(0, len(imgs), GROUP)]
        random.shuffle(groups)
        n_val = max(1, round(len(groups) * VAL_RATIO))
        dark_ok = d.resolve() not in no_dark
        for gi, g in enumerate(groups):
            split = 'val' if gi < n_val else 'train'
            for img in g:
                lines = xml_to_yolo(img.with_suffix('.xml'), unknown)
                for line in lines:
                    boxes[CLASSES[int(line.split()[0])]] += 1
                text = ''.join(l + '\n' for l in lines)
                stem = f'{d.name}_{img.stem}'
                shutil.copy(img, out / 'images' / split / f'{stem}.jpg')
                (out / 'labels' / split / f'{stem}.txt').write_text(text)
                n[split] += 1
                names = {CLASSES[int(l.split()[0])] for l in lines}
                times = max([repeat.get(c, 1) for c in names] + [1]) if split == 'train' else 1
                for k in range(1, times):            # 드문 이름표 사진은 복사본을 더 넣음 (학습용만)
                    shutil.copy(img, out / 'images' / 'train' / f'{stem}_rep{k}.jpg')
                    (out / 'labels' / 'train' / f'{stem}_rep{k}.txt').write_text(text)
                    n['rep'] += 1
                if split == 'train' and dark_ok:
                    cv2.imwrite(str(out / 'images' / 'train' / f'{stem}_dark.jpg'), make_dark(cv2.imread(str(img)), rng))
                    (out / 'labels' / 'train' / f'{stem}_dark.txt').write_text(text)
                    n['dark'] += 1

    (out / 'data.yaml').write_text(
        f'path: {a.server_path}\ntrain: images/train\nval: images/val\n'
        f'nc: {len(CLASSES)}\nnames: {CLASSES}\n')
    print(f"학습 {n['train']}장 + 어두운 사본 {n['dark']}장 + 반복 사본 {n['rep']}장, 검사 {n['val']}장")
    print('이름표별 상자 수:', {c: boxes[c] for c in CLASSES})
    if unknown:
        print('목록에 없어서 뺀 이름 (오타 확인):', dict(unknown))


if __name__ == '__main__':
    main()
