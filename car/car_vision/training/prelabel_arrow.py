#!/usr/bin/env python3
"""바닥 우회전 표시(turn_right) 초벌 상자 그리기 (D 성완).

지금 AI는 바닥 화살표를 모른다 → 실기에서 확인된 OpenCV 화살표 프로그램(arrow_detector.py)으로 상자를 찾는다.
이미 turn_right 상자가 있는 사진(사람이 그린 것)은 건드리지 않는다.
사용: python prelabel_arrow.py <사진폴더> [--dry]   (--dry: 파일은 안 바꾸고 몇 장 찾는지만)
"""
import argparse
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # car/car_vision → car_vision 패키지 불러오기
from car_vision.arrow_detector import detect_arrow, WORK_SIZE   # noqa: E402

NAME = 'turn_right'


def add_box(xml_path, box, img_w, img_h):
    """XML에 turn_right 상자 하나 추가. box는 640x480 기준 (x, y, w, h)."""
    tree = ET.parse(xml_path)
    root = tree.getroot()
    sx, sy = img_w / WORK_SIZE[0], img_h / WORK_SIZE[1]
    x, y, w, h = box
    obj = ET.SubElement(root, 'object')
    ET.SubElement(obj, 'name').text = NAME
    ET.SubElement(obj, 'pose').text = 'Unspecified'
    ET.SubElement(obj, 'truncated').text = '0'
    ET.SubElement(obj, 'difficult').text = '0'
    bb = ET.SubElement(obj, 'bndbox')
    for k, v in (('xmin', x * sx), ('ymin', y * sy), ('xmax', (x + w) * sx), ('ymax', (y + h) * sy)):
        ET.SubElement(bb, k).text = str(round(v))
    tree.write(xml_path, encoding='utf-8')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('img_dir')
    ap.add_argument('--dry', action='store_true')
    a = ap.parse_args()

    found = skipped = 0
    for img_path in sorted(Path(a.img_dir).glob('*.jpg')):
        xml_path = img_path.with_suffix('.xml')
        if not xml_path.exists():
            continue
        if any(o.findtext('name') == NAME for o in ET.parse(xml_path).getroot().iter('object')):
            skipped += 1                                  # 사람이 이미 그림 → 그대로
            continue
        frame = cv2.imread(str(img_path))
        direction, info = detect_arrow(frame)
        if direction != 'RIGHT' or info['box'] is None:
            continue
        found += 1
        if not a.dry:
            add_box(xml_path, info['box'], frame.shape[1], frame.shape[0])
    print(f'바닥 우회전 표시 찾음: {found}장 (사람이 이미 그린 {skipped}장은 건너뜀)' + (' [시험만, 파일 안 바꿈]' if a.dry else ''))


if __name__ == '__main__':
    main()
