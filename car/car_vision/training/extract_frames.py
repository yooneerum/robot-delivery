#!/usr/bin/env python3
"""영상에서 학습용 사진 뽑기 (D 성완).

화면 녹화 영상(968x734)의 검은 테두리를 잘라내고, 실제 차 카메라와 같은 640x480으로 맞춘다.
사용: python extract_frames.py <영상.mp4> data/frames --every 10
"""
import argparse
from pathlib import Path

import cv2

# 녹화 영상의 검은 테두리 (위, 아래, 왼쪽, 오른쪽 픽셀)   # TODO: 다른 영상이면 다시 확인
CROP = (6, 8, 0, 8)
OUT_SIZE = (640, 480)          # 차 카메라 크기 (가로, 세로)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('video')
    ap.add_argument('out_dir')
    ap.add_argument('--every', type=int, default=10, help='몇 장마다 한 장 저장 (30fps에서 10 = 1초에 3장)')
    ap.add_argument('--prefix', default='v1109')
    ap.add_argument('--no-crop', action='store_true', help='Pi에서 찍은 사진처럼 테두리 없는 영상')
    ap.add_argument('--crop-px', default=None, help='테두리 직접 지정 "위,아래,왼쪽,오른쪽" (예: 19,7,22,16)')
    ap.add_argument('--min-bright', type=float, default=15, help='평균 밝기가 이보다 낮은 검은 화면은 건너뜀')
    a = ap.parse_args()
    crop = tuple(int(v) for v in a.crop_px.split(',')) if a.crop_px else CROP

    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(a.video)
    i = saved = dark = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if i % a.every == 0:
            if frame.mean() < a.min_bright:              # 녹화 시작 전 검은 화면 등은 건너뜀
                dark += 1
                i += 1
                continue
            if not a.no_crop:
                t, b, l, r = crop
                h, w = frame.shape[:2]
                frame = frame[t:h - b, l:w - r]          # 테두리 잘라내기
            frame = cv2.resize(frame, OUT_SIZE)
            # 이름에 순서 번호를 넣음 → 나중에 연속 장면끼리 같은 묶음으로 나눌 때 씀
            cv2.imwrite(str(out / f'{a.prefix}_{i:06d}.jpg'), frame)
            saved += 1
        i += 1
    print(f'{saved}장 저장 → {out} (검은 화면 {dark}장 건너뜀)')


if __name__ == '__main__':
    main()
