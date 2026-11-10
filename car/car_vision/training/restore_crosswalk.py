#!/usr/bin/env python3
"""사람이 지운 crosswalk 초벌 상자를 되살린다 (D 성완, 11-10).

이유: 보이는 횡단보도를 라벨에서 빼면 AI는 "이건 횡단보도가 아니다"로 배워서
     진짜 횡단보도 점수까지 낮아진다. "어느 횡단보도에서 멈출지"는 주행 쪽 코드(C의 sign_bridge_test)에서 고른다.
하는 일:
  1) 초벌 백업(YOLO .txt 또는 VOC .xml)에서 crosswalk 상자를 읽는다
  2) clean_crosswalk.py와 같은 기준으로 확실히 틀린 것(사진 위쪽, 두 겹)은 뺀다
  3) 지금 라벨(.xml)에 없는 상자만 추가한다. 바닥 화살표(turn_right)와 겹치는 것은 추가하지 않는다
  다른 이름표(park, green 등)는 건드리지 않는다.
사용: python restore_crosswalk.py <사진폴더> <초벌백업폴더> [--dry]
"""
import argparse
import xml.etree.ElementTree as ET
from pathlib import Path

from clean_crosswalk import TOP_LIMIT, SAME_ROW, X_OVERLAP

PRE_CLASSES = ['go', 'right', 'park', 'red', 'green', 'crosswalk']   # 초벌(지금 AI) 번호 순서


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u else 0


def xml_boxes(root, name):
    out = []
    for o in root.iter('object'):
        if o.findtext('name') == name:
            b = o.find('bndbox')
            out.append(tuple(float(b.findtext(k)) for k in ('xmin', 'ymin', 'xmax', 'ymax')))
    return out


def pre_boxes(backup, stem, w, h, name='crosswalk'):
    """초벌 백업에서 name 상자 (픽셀 좌표)."""
    x = backup / f'{stem}.xml'
    if x.exists():
        return xml_boxes(ET.parse(x).getroot(), name)
    t = backup / f'{stem}.txt'
    out = []
    if t.exists():
        for line in t.read_text().split('\n'):
            p = line.split()
            if len(p) == 5 and PRE_CLASSES[int(p[0])] == name:
                cx, cy, bw, bh = (float(v) for v in p[1:])
                out.append(((cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h))
    return out


def clean(boxes, h):
    """clean_crosswalk.py와 같은 기준: 위쪽 가짜 빼고, 같은 줄 두 겹은 큰 것만."""
    boxes = [b for b in boxes if (b[1] + b[3]) / 2 / h >= TOP_LIMIT]
    kept = []
    for b in sorted(boxes, key=lambda b: -(b[2] - b[0]) * (b[3] - b[1])):
        dup = any(max(0, min(b[2], k[2]) - max(b[0], k[0])) / max(min(b[2] - b[0], k[2] - k[0]), 1) > X_OVERLAP
                  and abs((b[1] + b[3]) / 2 - (k[1] + k[3]) / 2) / h < SAME_ROW for k in kept)
        if not dup:
            kept.append(b)
    return kept


def add_object(root, box, name='crosswalk'):
    o = ET.SubElement(root, 'object')
    for tag, val in (('name', name), ('pose', 'Unspecified'), ('truncated', '0'), ('difficult', '0')):
        ET.SubElement(o, tag).text = val
    b = ET.SubElement(o, 'bndbox')
    for k, v in zip(('xmin', 'ymin', 'xmax', 'ymax'), box):
        ET.SubElement(b, k).text = str(int(round(v)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('img_dir')
    ap.add_argument('backup_dir')
    ap.add_argument('--name', default='crosswalk', help='되살릴 이름표 (11-10: green도 사용)')
    ap.add_argument('--dry', action='store_true', help='세기만 하고 파일은 안 바꿈')
    a = ap.parse_args()
    img, backup = Path(a.img_dir), Path(a.backup_dir)
    added = skipped_arrow = files = 0
    for x in sorted(img.glob('*.xml')):
        tree = ET.parse(x)
        root = tree.getroot()
        w, h = float(root.findtext('size/width')), float(root.findtext('size/height'))
        now = xml_boxes(root, a.name)
        arrows = xml_boxes(root, 'turn_right')
        new = []
        pre = pre_boxes(backup, x.stem, w, h, a.name)
        for p in (clean(pre, h) if a.name == 'crosswalk' else pre):   # 위쪽·두 겹 기준은 횡단보도에만
            if any(iou(p, c) > 0.3 for c in now):
                continue                                   # 이미 있음
            if any(iou(p, t) > 0.1 for t in arrows):
                skipped_arrow += 1                         # 바닥 화살표를 잘못 잡은 것
                continue
            new.append(p)
        if new:
            files += 1
            added += len(new)
            if not a.dry:
                for p in new:
                    add_object(root, p, a.name)
                tree.write(x, encoding='utf-8')
    print(f'{img.name}: {a.name} {added}개 되살림 (사진 {files}장), 화살표와 겹쳐서 뺀 것 {skipped_arrow}개'
          + (' [dry]' if a.dry else ''))


if __name__ == '__main__':
    main()
