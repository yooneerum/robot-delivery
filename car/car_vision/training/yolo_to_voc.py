#!/usr/bin/env python3
"""YOLO 라벨(.txt, 번호) → PascalVOC 라벨(.xml, 이름) 바꾸기 (D 성완).

labelImg YOLO 형식은 '번호'만 저장해서, 이름표 목록(classes.txt)이 바뀌면 다른 이름으로 보이는 문제가 있었다 (11-10).
PascalVOC(.xml)는 이름을 글자 그대로 저장 → 껐다 켜도 안 바뀜. 강의(D30 p38~39)도 이 방식.
사용: python yolo_to_voc.py <사진폴더> --classes go right park red green crosswalk
      (특정 파일만 다른 번호표로 저장됐으면 --override 파일목록.txt 이름1 이름2 ... 로 따로 바꿈)
"""
import argparse
import shutil
from pathlib import Path
from xml.sax.saxutils import escape

import cv2


def to_xml(img_path, w, h, objs):
    """objs: [(이름, x1, y1, x2, y2)] 픽셀 좌표 → labelImg가 읽는 VOC XML 글자"""
    parts = [f'<annotation>\n  <folder>{escape(img_path.parent.name)}</folder>\n'
             f'  <filename>{escape(img_path.name)}</filename>\n  <path>{escape(str(img_path))}</path>\n'
             f'  <source><database>Unknown</database></source>\n'
             f'  <size><width>{w}</width><height>{h}</height><depth>3</depth></size>\n  <segmented>0</segmented>\n']
    for name, x1, y1, x2, y2 in objs:
        parts.append(f'  <object>\n    <name>{escape(name)}</name>\n    <pose>Unspecified</pose>\n'
                     f'    <truncated>0</truncated>\n    <difficult>0</difficult>\n'
                     f'    <bndbox><xmin>{x1}</xmin><ymin>{y1}</ymin><xmax>{x2}</xmax><ymax>{y2}</ymax></bndbox>\n'
                     f'  </object>\n')
    parts.append('</annotation>\n')
    return ''.join(parts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('img_dir')
    ap.add_argument('--classes', nargs='+', required=True, help='보통 파일의 번호 → 이름 순서')
    ap.add_argument('--override', nargs='+', default=None,
                    help='첫 값: 파일 이름 목록(.txt), 나머지: 그 파일들의 번호 → 이름 순서')
    ap.add_argument('--move-txt', default=None, help='바꾼 뒤 .txt와 classes.txt를 옮겨 둘 폴더')
    a = ap.parse_args()

    d = Path(a.img_dir)
    special, special_names = set(), None
    if a.override:
        special = set(Path(a.override[0]).read_text().split())
        special_names = a.override[1:]

    n_files = n_objs = 0
    for txt in sorted(d.glob('*.txt')):
        if txt.name == 'classes.txt':
            continue
        img = txt.with_suffix('.jpg')
        if not img.exists():
            continue
        names = special_names if txt.name in special else a.classes
        h, w = cv2.imread(str(img)).shape[:2]
        objs = []
        for line in txt.read_text().split('\n'):
            if not line.strip():
                continue
            c, x, y, bw, bh = line.split()
            x, y, bw, bh = float(x) * w, float(y) * h, float(bw) * w, float(bh) * h
            objs.append((names[int(c)], max(0, round(x - bw / 2)), max(0, round(y - bh / 2)),
                         min(w, round(x + bw / 2)), min(h, round(y + bh / 2))))
        txt.with_suffix('.xml').write_text(to_xml(img, w, h, objs), encoding='utf-8')
        n_files += 1
        n_objs += len(objs)

    if a.move_txt:                      # labelImg가 옛 .txt를 다시 읽지 않도록 치워 둠 (지우지 않음)
        out = Path(a.move_txt)
        out.mkdir(parents=True, exist_ok=True)
        for t in d.glob('*.txt'):
            shutil.move(str(t), out / t.name)
    print(f'{n_files}개 파일, 상자 {n_objs}개 → .xml')


if __name__ == '__main__':
    main()
