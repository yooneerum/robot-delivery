# Pi의 yolov5_ros2/yolo_detect.py 가 .onnx 모델도 읽고, CPU 몇 개를 쓸지 정하게 하는 패치 (D 성완 11-16)
# 먼저 patch_yolo_detect.py(11-11, img_size·queue_depth)가 적용되어 있어야 함
# 사용: cp yolo_detect.py yolo_detect.py.orig_1116 && python3 patch_yolo_detect_onnx.py <경로>/yolo_detect.py
# 되돌리기: cp yolo_detect.py.orig_1116 yolo_detect.py
#
# 새 설정 2개 (기본값이면 예전과 똑같이 동작)
#   model_ext : ".pt"(기본, PyTorch) 또는 ".onnx"(ONNX Runtime, Pi ARM CPU에서 더 빠름)
#   threads   : AI가 쓸 CPU 개수. 0 = 건드리지 않음(지금 torch 4개). 차선 노드와 나눠 쓰려면 3 시험
import sys
p = sys.argv[1]; s = open(p, encoding="utf-8").read()
if "img_size" not in s: sys.exit("먼저 patch_yolo_detect.py 를 적용하세요")
if "model_ext" in s: sys.exit("already patched")

# 1) 설정 2개 추가 (11-11 queue_depth 설정 바로 뒤)
a = '''            name="queue_depth", description="Image subscription queue depth (1 = newest only, 10 = original)"))
'''
add = '''        # D 성완 11-16: 모델 파일 형식. ".onnx" 면 ONNX Runtime 으로 실행 (같은 모델·같은 결과, Pi 에서 더 빠름)
        self.declare_parameter("model_ext", ".pt", ParameterDescriptor(
            name="model_ext", description="Model file extension: .pt (PyTorch) or .onnx (ONNX Runtime)"))
        # D 성완 11-16: AI 가 쓸 CPU 개수 (0 = 그대로). 시작할 때만 읽음
        self.declare_parameter("threads", 0, ParameterDescriptor(
            name="threads", description="CPU threads for inference (0 = library default)"))
'''
assert s.count(a) == 1; s = s.replace(a, a + add)

# 2) 모델 경로의 ".pt" 를 설정값으로 바꾸고, 불러온 뒤 CPU 개수 적용
b = '''        model_path = package_share_directory + "/config/" + self.get_parameter('model').value + ".pt"
        device = self.get_parameter('device').value
        self.yolov5 = YOLOv5(model_path=model_path, device=device)
'''
new_b = '''        model_ext = self.get_parameter('model_ext').value
        model_path = package_share_directory + "/config/" + self.get_parameter('model').value + model_ext
        device = self.get_parameter('device').value
        self.yolov5 = YOLOv5(model_path=model_path, device=device)
        threads = self.get_parameter('threads').value
        if threads > 0:
            import torch
            torch.set_num_threads(threads)  # .pt 일 때 PyTorch 가 쓰는 CPU 개수
            if model_ext == ".onnx":
                # ONNX Runtime 은 따로 정해야 함 → 같은 파일로 실행기(session)를 개수만 바꿔 다시 만듦
                import onnxruntime as ort
                so = ort.SessionOptions()
                so.intra_op_num_threads = threads
                self.yolov5.model.model.session = ort.InferenceSession(
                    model_path, so, providers=["CPUExecutionProvider"])
        self.get_logger().info(f"model {model_path}, threads {threads or 'default'}")
'''
assert s.count(b) == 1; s = s.replace(b, new_b)
open(p, "w", encoding="utf-8").write(s); print("patched")
