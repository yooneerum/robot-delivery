#!/usr/bin/env python3
"""Roboflow에서 내려받은 데이터 → 우리 서버 학습용 dataset 만들기 (D 성완).

Roboflow 내보내기 형식: "YOLOv5 PyTorch" (zip을 풀면 data.yaml, train/ valid/ test/ 폴더)

왜 그대로 쓰지 않나
1) 이름표 번호: Roboflow는 이름을 가나다(알파벳) 순으로 번호를 매김 (예: 0 crosswalk, 1 go ...)
   → 우리 모델은 0 go, 1 right, 2 park, 3 red, 4 green, 5 crosswalk 순서라 그대로 쓰면 이름이 뒤섞임
   → 이름으로 찾아서 우리 번호(CLASSES)로 바꿔 쓴다
2) 학습/검사 나누기: Roboflow는 사진을 한 장씩 무작위로 나눔 → 바로 옆 장면이 양쪽에 섞여 점수가 부풀려짐
   → 원래 파일 이름(frames7_000105 등)으로 연속 10장 묶음을 만들어 다시 나눈다 (prepare_dataset.py와 같은 방식)
3) 어두운 사본: 실제 차 카메라처럼 어둡게 만든 사본을 학습용에 더함 (prepare_dataset.py와 같은 함수)

사용: python roboflow_to_dataset.py <풀어 둔 Roboflow 폴더> --out dataset_rf1 --server-path /home/team04/training/dataset_rf1
"""
import argparse
import random
import re
import shutil
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np
import yaml

from prepare_dataset import CLASSES, GROUP, SEED, VAL_RATIO, make_dark   # 같은 기준을 쓰려고 그대로 가져옴

# Roboflow가 바꾼 파일 이름에서 원래 이름 찾기: frames7_000105_jpg.rf.<무작위글자>.jpg → frames7_000105
RF_NAME = re.compile(r'^(.+?)_(?:jpg|jpeg|png)\.rf\.[0-9a-f]+$', re.I)
# 원래 이름 = <폴더 묶음 이름>_<순서 번호>
ORIG = re.compile(r'^(.+)_(\d+)$')


def original_stem(stem):
    m = RF_NAME.match(stem)
    return m.group(1) if m else stem


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('rf_dir', help='Roboflow "YOLOv5 PyTorch" zip을 풀어 둔 폴더')
    ap.add_argument('--out', default='dataset_rf')
    ap.add_argument('--server-path', required=True, help='학습 서버에서 dataset이 놓일 절대 경로 (data.yaml에 씀)')
    ap.add_argument('--keep-split', action='store_true', help='Roboflow가 나눈 train/valid를 그대로 씀 (권장 안 함)')
    ap.add_argument('--no-dark', action='store_true', help='어두운 사본을 만들지 않음')
    ap.add_argument('--repeat', nargs='*', default=[], help='이름표=배수, 예) red=4')
    a = ap.parse_args()

    src = Path(a.rf_dir)
    rf_names = yaml.safe_load((src / 'data.yaml').read_text(encoding='utf-8'))['names']
    if isinstance(rf_names, dict):                      # names가 {0: 'crosswalk', ...} 모양일 때
        rf_names = [rf_names[k] for k in sorted(rf_names)]
    print('Roboflow 이름표 순서:', rf_names)
    print('우리 이름표 순서    :', CLASSES)

    # 1) 사진 모으기 (train / valid / test 전부)
    items = []                                          # (사진 경로, 라벨 경로, Roboflow가 정한 쪽)
    for part in ('train', 'valid', 'test'):
        for img in sorted((src / part / 'images').glob('*')):
            if img.suffix.lower() not in ('.jpg', '.jpeg', '.png'):
                continue
            items.append((img, src / part / 'labels' / f'{img.stem}.txt', 'train' if part == 'train' else 'val'))
    if not items:
        raise SystemExit(f'{src} 안에 train/images 등이 없어요. "YOLOv5 PyTorch" 형식으로 내려받았는지 확인하세요.')

    # 2) 학습/검사 나누기
    random.seed(SEED)
    split_of = {}
    if a.keep_split:
        split_of = {img: s for img, _, s in items}
    else:
        groups = defaultdict(list)                      # (묶음 이름, 순서 번호 // 묶음 크기) → 사진들
        for img, _, _ in items:
            m = ORIG.match(original_stem(img.stem))
            key = (m.group(1), int(m.group(2)) // (GROUP * 15)) if m else ('기타', len(groups))
            groups[key].append(img)
        keys = sorted(groups, key=str)
        random.shuffle(keys)
        n_val = max(1, round(len(keys) * VAL_RATIO))
        for i, k in enumerate(keys):
            for img in groups[k]:
                split_of[img] = 'val' if i < n_val else 'train'

    # 3) 번호 바꿔서 복사 + 어두운 사본
    out = Path(a.out)
    if out.exists():
        shutil.rmtree(out)                              # 매번 새로 만듦 (Roboflow 폴더는 건드리지 않음)
    for s in ('train', 'val'):
        (out / 'images' / s).mkdir(parents=True)
        (out / 'labels' / s).mkdir(parents=True)

    repeat = {k: int(v) for k, v in (r.split('=') for r in a.repeat)}
    rng = np.random.default_rng(SEED)
    n, boxes, unknown = Counter(), Counter(), Counter()
    for img, lab, _ in items:
        split = split_of[img]
        lines = []
        if lab.exists():
            for row in lab.read_text().split('\n'):
                p = row.split()
                if len(p) < 5:                          # 빈 줄은 건너뜀
                    continue
                if len(p) > 5:                          # 다각형(Polygon 도구로 그린 것): 번호 x1 y1 x2 y2 ...
                    xs = [float(v) for v in p[1::2]]    # x 좌표들
                    ys = [float(v) for v in p[2::2]]    # y 좌표들
                    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
                    # 다각형을 딱 감싸는 상자로 바꿈 (YOLO 형식: 가운데 x, 가운데 y, 너비, 높이)
                    p = [p[0], f'{(x0 + x1) / 2:.6f}', f'{(y0 + y1) / 2:.6f}', f'{x1 - x0:.6f}', f'{y1 - y0:.6f}']
                    n['poly'] += 1
                name = rf_names[int(p[0])]
                if name not in CLASSES:
                    unknown[name] += 1                  # 우리 목록에 없는 이름 (예: light_yellow) → 빼고 알려 줌
                    continue
                lines.append(' '.join([str(CLASSES.index(name))] + p[1:]))
                boxes[name] += 1
        text = ''.join(l + '\n' for l in lines)
        stem = original_stem(img.stem)
        shutil.copy(img, out / 'images' / split / f'{stem}{img.suffix}')
        (out / 'labels' / split / f'{stem}.txt').write_text(text)
        n[split] += 1
        if split != 'train':
            continue
        names = {CLASSES[int(l.split()[0])] for l in lines}
        for k in range(1, max([repeat.get(c, 1) for c in names] + [1])):   # 드문 이름표 사진 복사본
            shutil.copy(img, out / 'images' / 'train' / f'{stem}_rep{k}{img.suffix}')
            (out / 'labels' / 'train' / f'{stem}_rep{k}.txt').write_text(text)
            n['rep'] += 1
        if not a.no_dark:
            cv2.imwrite(str(out / 'images' / 'train' / f'{stem}_dark.jpg'), make_dark(cv2.imread(str(img)), rng))
            (out / 'labels' / 'train' / f'{stem}_dark.txt').write_text(text)
            n['dark'] += 1

    (out / 'data.yaml').write_text(
        f'path: {a.server_path}\ntrain: images/train\nval: images/val\n'
        f'nc: {len(CLASSES)}\nnames: {CLASSES}\n')
    print(f"학습 {n['train']}장 + 어두운 사본 {n['dark']}장 + 반복 사본 {n['rep']}장, 검사 {n['val']}장")
    print('이름표별 상자 수:', {c: boxes[c] for c in CLASSES})
    if n['poly']:
        print(f"다각형을 상자로 바꾼 것: {n['poly']}개")
    if unknown:
        print('우리 목록에 없어서 뺀 이름:', dict(unknown))


if __name__ == '__main__':
    main()
