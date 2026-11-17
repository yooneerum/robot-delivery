# 표지판 AI 모델(.pt)을 ONNX(.onnx)로 바꾸고, 두 형식의 결과가 같은지 확인하는 도구 (D 성완 11-16)
#
# 왜: Pi는 ARM CPU라 PyTorch(.pt)보다 ONNX Runtime이 보통 더 빠르다 (같은 모델·같은 정확도).
#     Intel용 OpenVINO는 Pi에 맞지 않고, Pi의 yolov5 7.0.13에는 NCNN 읽기 기능이 없어서 ONNX를 고름.
#
# 사용 (노트북, 강의 venv):
#   PY=~/Desktop/yolo_train_data/lecture/.venv/Scripts/python
#   Y5=~/Desktop/yolo_train_data/lecture/assignment_ros-02_yolov5_finetune_cuda/src/yolov5
#   $PY car/car_vision/tools/export_onnx.py --yolov5 $Y5 --weights car/car_vision/models/traffic_signs_d_rf4_416.pt \
#       --check-dir <시험 사진 폴더> --size 416
#   → 같은 폴더에 traffic_signs_d_rf4_416.onnx 가 생기고, .pt 와 .onnx 결과를 사진마다 비교해 출력
import argparse
import glob
import os
import pathlib
import sys
import time

# 서버(리눅스)에서 학습한 .pt 안의 경로 형식을 윈도우에서도 읽게 하는 우회 (prelabel 때와 같은 방법)
if os.name == "nt":
    pathlib.PosixPath = pathlib.WindowsPath

ap = argparse.ArgumentParser()
ap.add_argument("--yolov5", required=True, help="yolov5 코드 폴더 (export.py 가 있는 곳)")
ap.add_argument("--weights", required=True, help="바꿀 .pt 모델")
ap.add_argument("--size", type=int, default=416, help="Pi에서 쓰는 img_size 와 같게")
ap.add_argument("--check-dir", default="", help="비교할 사진 폴더 (비우면 비교 안 함)")
ap.add_argument("--check-max", type=int, default=60, help="비교할 사진 최대 장수")
ap.add_argument("--conf", type=float, default=0.25, help="비교 때 쓰는 최소 점수 (Pi 기본값과 같음)")
a = ap.parse_args()

sys.path.insert(0, a.yolov5)          # yolov5 코드를 불러올 수 있게 함
import export                          # noqa: E402  yolov5 의 변환 기능
from models.common import AutoShape, DetectMultiBackend  # noqa: E402  Pi 와 같은 읽기 방식

# 1) 변환: dynamic=True → 사진 크기가 정사각형이 아니어도(예: 416x320) 그대로 넣을 수 있음
#    opset 17 → Pi 의 onnxruntime 1.19 가 읽을 수 있는 버전
export.run(weights=a.weights, include=("onnx",), imgsz=(a.size, a.size),
           dynamic=True, opset=17, device="cpu")
onnx_path = os.path.splitext(a.weights)[0] + ".onnx"
print("만든 파일:", onnx_path, round(os.path.getsize(onnx_path) / 1e6, 1), "MB")

if not a.check_dir:
    sys.exit(0)

# 2) 비교: Pi 의 yolo_detect.py 와 같은 방식(DetectMultiBackend + AutoShape)으로 두 모델을 읽음
import cv2  # noqa: E402

models = {}
for name, path in (("pt", a.weights), ("onnx", onnx_path)):
    m = AutoShape(DetectMultiBackend(path, device="cpu", fuse=True))
    m.conf = a.conf
    models[name] = m

files = sorted(glob.glob(os.path.join(a.check_dir, "*.jpg")) + glob.glob(os.path.join(a.check_dir, "*.png")))[: a.check_max]
same = 0
diff_lines = []
times = {"pt": 0.0, "onnx": 0.0}
for f in files:
    img = cv2.cvtColor(cv2.imread(f), cv2.COLOR_BGR2RGB)   # Pi 처럼 RGB 로 넣음
    out = {}
    for name, m in models.items():
        t0 = time.time()
        r = m(img, size=a.size)
        times[name] += time.time() - t0
        # (이름표, 점수 소수 둘째 자리) 목록 → 두 형식 비교용
        out[name] = sorted((r.names[int(c)], round(float(s), 2)) for *_, s, c in r.pred[0].tolist())
    names_pt = [n for n, _ in out["pt"]]
    names_onnx = [n for n, _ in out["onnx"]]
    if names_pt == names_onnx:
        same += 1                       # 찾은 물체 이름이 같으면 "같음"
    else:
        diff_lines.append(f"{os.path.basename(f)}  pt={out['pt']}  onnx={out['onnx']}")

n = max(len(files), 1)
print(f"비교 사진 {len(files)}장: 찾은 물체가 같음 {same}장")
for line in diff_lines[:20]:
    print("  다름:", line)
# 노트북 시간은 참고만 (Pi 속도는 pi_patch/yolo_speed_test.sh 로 따로 잼)
print(f"노트북 1장 평균: pt {times['pt'] / n * 1000:.0f} ms, onnx {times['onnx'] / n * 1000:.0f} ms")
