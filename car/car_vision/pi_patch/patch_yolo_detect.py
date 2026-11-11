# Pi의 yolov5_ros2/yolo_detect.py 에 img_size(사진 크기)·queue_depth(대기 줄) 설정 추가 (D 성완 11-11)
# 사용: python3 patch_yolo_detect.py ~/ros2_ws/src/yolov5_ros2/yolov5_ros2/yolo_detect.py  (먼저 .orig_1111 로 백업)
# 되돌리기: cp yolo_detect.py.orig_1111 yolo_detect.py
import sys
p = sys.argv[1]; s = open(p, encoding="utf-8").read()
if "img_size" in s: sys.exit("already patched")
a = "        self.create_service(Trigger, '/yolov5/start', self.start_srv_callback)"
add = '''        # D 성완 11-11: AI가 보는 사진 크기 (작을수록 빠름. 640=원래, 416=약 2배 빠름). 실행 중에도 ros2 param set 으로 바꿀 수 있음
        self.declare_parameter("img_size", 640, ParameterDescriptor(
            name="img_size", description="Inference image size (640 = original)"))
        # D 성완 11-11: 카메라 사진 대기 줄 길이. 1이면 늘 가장 최근 사진만 봄 (늦은 반응 줄임). 10=원래
        self.declare_parameter("queue_depth", 10, ParameterDescriptor(
            name="queue_depth", description="Image subscription queue depth (1 = newest only, 10 = original)"))

'''
assert s.count(a) == 1; s = s.replace(a, add + a)
b = "            Image, image_topic, self.image_callback, 10)"
assert s.count(b) == 1; s = s.replace(b, "            Image, image_topic, self.image_callback, self.get_parameter('queue_depth').value)")
c = "        detect_result = self.yolov5.predict(image)"
assert s.count(c) == 1; s = s.replace(c, "        detect_result = self.yolov5.predict(image, size=self.get_parameter('img_size').value)")
open(p, "w", encoding="utf-8").write(s); print("patched")
