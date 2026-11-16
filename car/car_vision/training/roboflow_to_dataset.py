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
    # 11-11 추가: 이미 만든 dataset에 새 사진만 더하기
    ap.add_argument('--only', nargs='*', default=None,
                    help='원래 이름이 이 글자로 시작하는 사진만 씀 (예: frames9_ frames10_). 밑줄까지 써야 frames1과 frames10이 안 섞임')
    ap.add_argument('--orig-dir', nargs='*', default=[],
                    help='원본 사진 폴더들. Roboflow가 크기를 바꿔(예: 512x512) 내보냈을 때 같은 이름의 원본(640x480)을 대신 씀. '
                         '상자는 0~1 비율이라 크기가 달라도 그대로 맞음')
    ap.add_argument('--base', default=None,
                    help='이미 만든 dataset 폴더 (예: dataset_rf1). 그 학습/검사 나누기는 그대로 두고 새 사진만 더함 → 이전 모델과 공정 비교 가능')
    # 11-11 추가: 사진 전체를 다시 검수해 새로 만들 때, 이전 dataset의 학습/검사 나누기를 그대로 따름
    ap.add_argument('--split-from', default=None,
                    help='이전 dataset 폴더 (예: dataset_rf2). 거기 있던 사진은 같은 쪽(학습/검사)에 두고, 새 사진만 새로 나눔 '
                         '→ 이전 모델의 검사 사진이 새 모델 학습에 섞이지 않아 공정 비교 가능')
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
            if a.only is not None and not original_stem(img.stem).startswith(tuple(a.only)):
                continue                                # --only에 없는 묶음은 건너뜀
            items.append((img, src / part / 'labels' / f'{img.stem}.txt', 'train' if part == 'train' else 'val'))
    if not items:
        raise SystemExit(f'{src} 안에 train/images 등이 없어요. "YOLOv5 PyTorch" 형식으로 내려받았는지 확인하세요.')

    # 2) 학습/검사 나누기
    random.seed(SEED)
    split_of = {}
    if a.keep_split:
        split_of = {img: s for img, _, s in items}
    else:
        fixed = {}                                      # 원래 이름 → 이전 dataset에서 놓였던 쪽
        if a.split_from:
            for s in ('train', 'val'):
                for f in (Path(a.split_from) / 'images' / s).glob('*'):
                    if not re.search(r'_(dark|rep\d*)$', f.stem):   # 어두운 사본·반복 사본은 원본과 같은 사진
                        fixed[f.stem] = s
        groups = defaultdict(list)                      # (묶음 이름, 순서 번호 // 묶음 크기) → 사진들
        for img, _, _ in items:
            if original_stem(img.stem) in fixed:        # 이전 dataset에 있던 사진 → 같은 쪽 그대로
                split_of[img] = fixed[original_stem(img.stem)]
                continue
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
    if a.base and Path(a.base).resolve() == out.resolve():
        raise SystemExit('--base와 --out이 같으면 이전 dataset을 지우게 돼요. --out을 새 이름으로 주세요.')
    if out.exists():
        shutil.rmtree(out)                              # 매번 새로 만듦 (Roboflow 폴더는 건드리지 않음)
    if a.base:
        shutil.copytree(a.base, out)                    # 이전 dataset 그대로 복사 (원본 폴더는 안 바뀜)
        print(f'{a.base} 복사: 학습 {len(list((out / "images" / "train").glob("*")))}장, '
              f'검사 {len(list((out / "images" / "val").glob("*")))}장')
    for s in ('train', 'val'):
        (out / 'images' / s).mkdir(parents=True, exist_ok=True)
        (out / 'labels' / s).mkdir(parents=True, exist_ok=True)

    # 원본 사진 찾기표: 원래 이름 → 원본 경로 (--orig-dir)
    originals = {p.stem: p for d in a.orig_dir for p in Path(d).glob('*.jpg')}
    n_missing = 0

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
        if a.orig_dir:
            if stem in originals:
                img = originals[stem]                   # Roboflow가 늘린 사진 대신 원본(640x480) 사용
            else:
                n_missing += 1                          # 원본이 없으면 Roboflow 사진 그대로 (끝에 알려 줌)
        if (out / 'labels' / split / f'{stem}.txt').exists():
            raise SystemExit(f'{stem}이 이미 dataset에 있어요. --only로 새 묶음만 고르세요 (같은 사진 두 번 방지)')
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
    if a.orig_dir:
        print(f'원본 사진으로 바꾼 것: {len(items) - n_missing}장, 원본을 못 찾아 Roboflow 사진 그대로: {n_missing}장')


if __name__ == '__main__':
    main()
