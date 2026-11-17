#!/bin/bash
# AI 노드를 트랙 사진 1장으로 잠깐 켜서 설정이 먹는지·초당 몇 장 처리하는지 확인 (D 성완)
# 사용 (컨테이너 안, 차가 서 있을 때만): bash yolo_speed_test.sh <img_size> <queue_depth> [모델이름] [.pt|.onnx] [threads]
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=77   # 시험 전용 번호 → 팀 번호(4) 쪽 노드와 섞이지 않음
SZ=$1; QD=$2; M=${3:-traffic_signs_d_rf3}; EXT=${4:-.pt}; TH=${5:-0}   # EXT·TH 는 11-16 onnx 패치 뒤에만
python3 ~/ros2_ws/install/yolov5_ros2/lib/yolov5_ros2/yolo_detect --ros-args -p device:=cpu -p model:=$M \
  -p image_topic:=/test_img -p img_size:=$SZ -p queue_depth:=$QD -p model_ext:=$EXT -p threads:=$TH > /tmp/yolo_test.log 2>&1 &
P=$!
trap "kill $P 2>/dev/null" EXIT   # 끝나면 시험 노드를 반드시 끔
sleep 12
python3 - <<'PY'
import rclpy, cv2, time
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from vision_msgs.msg import Detection2DArray
rclpy.init(); n = Node('test_pub')
pub = n.create_publisher(Image, '/test_img', 10)
got = []
# /yolov5_ros2/object_detect 는 물체마다 1개씩 와서 사진 수보다 부풀려짐 (11-17 태연 지적, 이슈 #101)
# /yolo_result 는 사진 1장마다 1개 (물체를 찾은 사진만) → 이것을 센다
n.create_subscription(Detection2DArray, '/yolo_result', lambda m: got.append(len(m.detections)), 10)
img = CvBridge().cv2_to_imgmsg(cv2.cvtColor(cv2.imread('/shared/yolo_test_img.jpg'), cv2.COLOR_BGR2RGB), 'rgb8')
t0 = time.time()
while time.time() - t0 < 15:
    pub.publish(img); rclpy.spin_once(n, timeout_sec=1/30)   # 카메라처럼 1초에 30장 보냄
print('결과 초당', round(len(got)/15, 1), '장, 찾은 물체 수', sorted(set(got)))
PY
ros2 param get /yolov5_ros2 img_size; ros2 param get /yolov5_ros2 queue_depth
grep -iE "error|traceback" /tmp/yolo_test.log | head -3
