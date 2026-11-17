# Pi의 yolov5_ros2/yolo_detect.py 가 한 화면에서 찾은 물체를 "메시지 하나"에 담아 보내게 하는 패치 (D 성완 11-17)
# 먼저 patch_yolo_detect.py(11-11)와 patch_yolo_detect_onnx.py(11-16)가 적용되어 있어야 함
# 사용: cp yolo_detect.py yolo_detect.py.orig_1117 && python3 patch_yolo_detect_batch.py <경로>/yolo_detect.py
# 되돌리기: cp yolo_detect.py.orig_1117 yolo_detect.py   (또는 실행할 때 -p one_msg_per_frame:=false)
#
# 왜 바꾸나
#   원래 코드는 물체 하나마다 /yolov5_ros2/object_detect 메시지를 따로 보냄 (횡단보도 2개 + 표지판 = 메시지 3개가 거의 동시에)
#   보내는 쪽 대기 칸이 1개이고, C 의 sign_bridge_test 도 받는 칸이 1개라서 몰려온 메시지 중 앞의 것이 지워질 수 있음
#   → 한 화면 물체를 모두 한 메시지에. 받는 쪽은 이미 `for obj in msg.objects` 로 여러 개를 처리하므로 고칠 것 없음
#   관련 규정: 주행 6(횡단보도)·8(표지판)·9(신호등)·10(주차) — 모두 이 메시지로 판단함
#
# 새 설정 1개 + 로그 1줄
#   one_msg_per_frame : True(기본) = 한 화면 한 메시지, False = 예전처럼 물체마다
#   10초마다 "[AI 속도] 처리 X장/초, 1장 Y ms" 로그 → ONNX 실제 속도 확인용
import sys
p = sys.argv[1]; s = open(p, encoding="utf-8").read()
if "model_ext" not in s: sys.exit("먼저 patch_yolo_detect_onnx.py 를 적용하세요")
if "one_msg_per_frame" in s: sys.exit("already patched")


def rep(old, new):  # 정확히 한 곳만 바꿈 (Pi 파일이 예상과 다르면 멈춤 → 파일은 그대로)
    global s
    assert s.count(old) == 1, f"찾을 수 없음:\n{old}"
    s = s.replace(old, new)


# 1) import time (속도 로그용)
rep("import os\n", "import os\nimport time  # D 성완 11-17: AI 처리 속도 로그\n")

# 2) 설정 추가 (11-16 threads 설정 바로 뒤)
a = '''            name="threads", description="CPU threads for inference (0 = library default)"))
'''
rep(a, a + '''        # D 성완 11-17: True 면 한 화면에서 찾은 물체를 메시지 하나에 모아 보냄 (False = 원래처럼 물체마다)
        self.declare_parameter("one_msg_per_frame", True, ParameterDescriptor(
            name="one_msg_per_frame", description="Publish all objects of one image in a single ObjectsInfo"))
''')

# 3) 설정값 읽기 + 속도 세는 변수 (pub_result_img 읽는 줄 뒤)
a = "        self.pub_result_img = self.get_parameter('pub_result_img').value\n"
rep(a, a + '''        self.one_msg_per_frame = self.get_parameter('one_msg_per_frame').value
        self.stat_n, self.stat_sec, self.stat_t0 = 0, 0.0, time.monotonic()  # 처리한 장 수, 걸린 시간 합, 시작 시각
''')

# 4) 콜백 시작 시각
rep('''    def image_callback(self, msg: Image):
''', '''    def image_callback(self, msg: Image):
        t_start = time.perf_counter()  # D 성완 11-17: 이 사진 처리에 걸린 시간 재기
''')

# 5) 물체 모음을 반복문 밖에서 한 번만 만듦
rep('''            objects_info = []
            h, w = image.shape[:2]
''', '''            h, w = image.shape[:2]
''')
rep('''        for index in range(len(categories)):
''', '''        objects_info = []  # D 성완 11-17: 이 사진의 물체 모음 (반복문 밖으로 옮김)
        for index in range(len(categories)):
''')

# 6) 보내기: 예전 방식이면 물체마다, 새 방식이면 반복문이 끝난 뒤 한 번
rep('''            object_msg = ObjectsInfo()
            object_msg.objects = objects_info
            self.object_pub.publish(object_msg)

        # Display results if needed.
''', '''            if not self.one_msg_per_frame:  # 원래 방식: 물체 하나마다 따로 보냄
                object_msg = ObjectsInfo()
                object_msg.objects = objects_info
                self.object_pub.publish(object_msg)
                objects_info = []

        if self.one_msg_per_frame and objects_info:  # 새 방식: 이 사진의 물체를 한 메시지로
            object_msg = ObjectsInfo()
            object_msg.objects = objects_info
            self.object_pub.publish(object_msg)

        # Display results if needed.
''')

# 7) 콜백 끝: 10초마다 처리 속도 로그
a = '''        if len(categories) > 0:
            self.yolo_result_pub.publish(self.result_msg)
'''
rep(a, a + '''
        # D 성완 11-17: 10초마다 실제 처리 속도 (카메라 15fps 보다 작으면 사진을 건너뛰는 중)
        self.stat_n += 1
        self.stat_sec += time.perf_counter() - t_start
        if time.monotonic() - self.stat_t0 >= 10.0:
            self.get_logger().info(f"[AI 속도] 처리 {self.stat_n / (time.monotonic() - self.stat_t0):.1f}장/초, "
                                   f"1장 {self.stat_sec / self.stat_n * 1000:.0f} ms")
            self.stat_n, self.stat_sec, self.stat_t0 = 0, 0.0, time.monotonic()
''')

open(p, "w", encoding="utf-8", newline="\n").write(s); print("patched")  # 줄바꿈은 리눅스 방식 그대로
