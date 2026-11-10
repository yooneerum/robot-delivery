# arm/arm_vision/make_light_dataset.py  ← B 담당
# 신호등 영상 → Roboflow에 올릴 사진 + 초벌 상자(.xml) zip 을 만드는 도구.
# 관련 규정: 주행 9 (신호등). 상자는 traffic_light_check.py 가 찾은 "켜진 불빛"에 그린다.
#
# 만드는 것 (out 폴더 안):
#   <이름>_자동상자.zip   : 불빛을 찾은 사진 + 같은 이름의 .xml (PascalVOC 형식, D의 Roboflow 안내와 같음)
#                           켜진 불이 여러 개면(예: 노랑+초록) 상자도 여러 개
#   <이름>_사람확인.zip   : 불빛을 하나도 못 찾은 사진 (상자 없음 → Roboflow에서 사람이 그리거나 Null 표시)
#   report.csv            : 사진마다 판정(result)과 그린 상자(boxes). 2개 이상인 사진은 검수 때 먼저 보기
#
# 사용 예 (영상7: 화면 녹화라 가운데 카메라 화면만 잘라야 함):
#   python make_light_dataset.py 영상7.mp4 --out C:/Users/lenovo/Desktop/traffic_light_data \
#       --name video7 --every 15 --crop 613 72 1386 651
#   --every 15     : 15장마다 1장 (30fps 영상이면 0.5초마다)
#   --crop x1 y1 x2 y2 : 영상에서 잘라 낼 카메라 화면 (없으면 화면 전체)
#   --no-yellow    : 노란불에는 상자를 그리지 않음 (팀이 노랑을 안 쓰기로 하면)
#
# 이름표: red / green / yellow (소문자. D의 이름표 목록과 같은 철자)
#   yellow 는 아직 D의 이름표 목록(prepare_dataset.py CLASSES)에 없음 → 학습 전에 D와 맞춰야 함
# 상자는 "초벌"이다. Roboflow에서 사람이 꼭 한 번 검수한다.

import argparse
import csv
import os
import zipfile

import cv2

from traffic_light_check import GREEN, RED, YELLOW, check_light

OUT_SIZE = (640, 480)                       # Pi 카메라와 같은 크기로 맞춤
LABEL = {RED: "red", GREEN: "green", YELLOW: "yellow"}
BOX_MARGIN = 1.15                           # 불빛 원보다 상자를 조금 크게 (테두리까지 포함)  # TODO: 검수하며 조정


def voc_xml(filename, w, h, boxes):
    """PascalVOC 형식 상자 파일 내용을 만든다. boxes = [(이름표, x1, y1, x2, y2), ...]"""
    objs = "".join(
        f"<object><name>{n}</name><pose>Unspecified</pose><truncated>0</truncated><difficult>0</difficult>"
        f"<bndbox><xmin>{x1}</xmin><ymin>{y1}</ymin><xmax>{x2}</xmax><ymax>{y2}</ymax></bndbox></object>"
        for n, x1, y1, x2, y2 in boxes)
    return (f"<annotation><folder></folder><filename>{filename}</filename>"
            f"<size><width>{w}</width><height>{h}</height><depth>3</depth></size>"
            f"<segmented>0</segmented>{objs}</annotation>\n")


def lamp_box(lamp, w, h):
    """불빛 원(점수, 가운데x, 가운데y, 반지름) → 사진 밖으로 나가지 않는 네모 상자."""
    _, x, y, r = lamp
    r = r * BOX_MARGIN
    return (max(int(x - r), 0), max(int(y - r), 0), min(int(x + r), w - 1), min(int(y + r), h - 1))


def main():
    ap = argparse.ArgumentParser(description="신호등 영상 → Roboflow 업로드용 zip")
    ap.add_argument("video")
    ap.add_argument("--out", required=True, help="결과 폴더 (저장소 밖에 두기: 사진은 GitHub에 올리지 않음)")
    ap.add_argument("--name", default="video", help="파일 이름 앞부분")
    ap.add_argument("--every", type=int, default=15, help="몇 장마다 1장 뽑을지")
    ap.add_argument("--crop", type=int, nargs=4, metavar=("X1", "Y1", "X2", "Y2"))
    ap.add_argument("--no-yellow", action="store_true")
    a = ap.parse_args()

    img_dir = os.path.join(a.out, "images")
    os.makedirs(img_dir, exist_ok=True)
    cap = cv2.VideoCapture(a.video)
    if not cap.isOpened():
        print("영상을 열 수 없음")
        return

    auto, manual, rows, i = [], [], [], 0
    count = {"red": 0, "green": 0, "yellow": 0, "none": 0, "multi": 0}
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break                                            # 영상 끝
            if i % a.every == 0:
                if a.crop:
                    x1, y1, x2, y2 = a.crop
                    frame = frame[y1:y2, x1:x2]                  # 카메라 화면만
                frame = cv2.resize(frame, OUT_SIZE, interpolation=cv2.INTER_AREA)
                base = f"{a.name}_{i:06d}"
                cv2.imwrite(os.path.join(img_dir, base + ".jpg"), frame)

                color, found = check_light(frame)
                # 학습용 상자는 "켜진 불 모두"에 그린다 (11-10 영상7: 노랑+초록이 같이 켜지는 순간이 있음)
                # 색마다 가장 점수 높은 불빛 하나씩만 (같은 색 불빛이 둘일 일은 없음)
                boxes = [(LABEL[k], *lamp_box(v[0], *OUT_SIZE)) for k, v in found.items()
                         if v and not (k == YELLOW and a.no_yellow)]   # 노랑을 안 쓰기로 했으면 노랑 상자는 뺌
                if not boxes:
                    manual.append(base)
                    count["none"] += 1
                else:
                    with open(os.path.join(img_dir, base + ".xml"), "w", encoding="utf-8") as f:
                        f.write(voc_xml(base + ".jpg", *OUT_SIZE, boxes))
                    auto.append(base)
                    for b in boxes:
                        count[b[0]] += 1
                    if len(boxes) > 1:
                        count["multi"] += 1
                rows.append({"file": base + ".jpg", "time_sec": round(i / (cap.get(cv2.CAP_PROP_FPS) or 30), 1),
                             "result": color or "None", "boxes": "+".join(b[0] for b in boxes)})
            i += 1
    except KeyboardInterrupt:
        print("\nCtrl+C: 여기까지만 만듭니다")
    finally:
        cap.release()

    # zip 두 개로 묶기 (사진과 상자 파일은 같은 이름이어야 Roboflow가 짝을 맞춤)
    for tag, names, with_xml in (("자동상자", auto, True), ("사람확인", manual, False)):
        path = os.path.join(a.out, f"{a.name}_{tag}.zip")
        with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
            for b in names:
                z.write(os.path.join(img_dir, b + ".jpg"), b + ".jpg")
                if with_xml:
                    z.write(os.path.join(img_dir, b + ".xml"), b + ".xml")
        print(f"{path}: {len(names)}장")
    with open(os.path.join(a.out, "report.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=["file", "time_sec", "result", "boxes"])
        w.writeheader()
        w.writerows(rows)
    print(f"상자: 빨강 {count['red']}, 노랑 {count['yellow']}, 초록 {count['green']}"
          f" | 상자 2개 이상 사진 {count['multi']}장 | 상자 없는 사진 {count['none']}장")


if __name__ == "__main__":
    main()
