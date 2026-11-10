#!/usr/bin/env python3
"""확실히 틀린 crosswalk 초벌 상자 정리 (D 성완).

지금 AI는 횡단보도를 너무 많이 그린다 (11-09, 11-10 영상에서 확인).
  1) 사진 위쪽(상자 가운데가 위에서 35% 안)  → 벽·사람 위의 가짜
  2) 거의 같은 높이에 가로로 겹친 상자 여러 개 → 같은 횡단보도를 두 번 그린 것, 큰 것만 남김
사람이 labelImg로 확인하기 전 단계. 지운 상자는 초벌 백업(prelabel_backup_*)에 남아 있다.
사용: python clean_crosswalk.py <사진폴더> [<사진폴더> ...]
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

TOP_LIMIT = 0.35      # 상자 가운데가 이보다 위면 가짜
SAME_ROW = 0.06       # 상자 가운데 높이 차이가 사진 높이의 6% 안이면 같은 줄
X_OVERLAP = 0.5       # 가로로 50% 이상 겹치면 같은 횡단보도


def main():
    top = dup = 0
    for d in sys.argv[1:]:
        for xml_path in sorted(Path(d).glob('*.xml')):
            tree = ET.parse(xml_path)
            root = tree.getroot()
            h = float(root.findtext('size/height'))
            cws = []
            for obj in list(root.iter('object')):
                if obj.findtext('name') != 'crosswalk':
                    continue
                b = obj.find('bndbox')
                x1, y1, x2, y2 = (float(b.findtext(k)) for k in ('xmin', 'ymin', 'xmax', 'ymax'))
                if (y1 + y2) / 2 / h < TOP_LIMIT:
                    root.remove(obj)
                    top += 1
                    continue
                cws.append((obj, x1, y1, x2, y2))
            kept = []
            for obj, x1, y1, x2, y2 in sorted(cws, key=lambda c: -(c[3] - c[1]) * (c[4] - c[2])):   # 큰 것부터
                same = False
                for _, kx1, ky1, kx2, ky2 in kept:
                    overlap = max(0, min(x2, kx2) - max(x1, kx1)) / max(min(x2 - x1, kx2 - kx1), 1)
                    if overlap > X_OVERLAP and abs((y1 + y2) / 2 - (ky1 + ky2) / 2) / h < SAME_ROW:
                        same = True
                        break
                if same:
                    root.remove(obj)
                    dup += 1
                else:
                    kept.append((obj, x1, y1, x2, y2))
            tree.write(xml_path, encoding='utf-8')
    print(f'위쪽 가짜 crosswalk {top}개, 겹친 crosswalk {dup}개 지움')


if __name__ == '__main__':
    main()
