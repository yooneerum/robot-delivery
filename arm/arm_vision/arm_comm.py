# arm/arm_vision/arm_comm.py  ← B 담당
# [작업 1.8 + B+4] 로봇팔 쪽 ROS 2 통신: 자동차에 정지 요청 → 정지 확인 → 상차 결과 전송(ACK 올 때까지 재전송)
#
# 상차 구간 흐름 (CLAUDE.md 4절, 확정):
#   로봇팔                                       자동차
#   차 감지 ──── /arm/stop_request (Empty) ────▶ 정지
#           ◀─── /car/stopped (Bool True) ────── 완전히 멈춘 뒤 알림
#   색 인식, 공 집기(A)
#   결과 ─────── /arm/load_result (String) ────▶ "success" 또는 "fail"
#           ◀─── /car/load_ack (String) ──────── 받은 결과를 되돌려 보냄
#   (ACK 올 때까지 ACK_RETRY_SEC마다 결과 재전송)   출발
#
# 사용 예 (로봇팔 Docker 컨테이너 안, ROS 2가 있는 곳에서):
#   python3 arm_comm.py demo success   ← 정지 요청 → 정지 확인 기다림 → "success" 전송 (자동차 없으면 fake_car.py로 시험)
#   python3 arm_comm.py demo fail
#
# 다른 코드(1.9 전체 순서)에서 쓰는 법:
#   comm = ArmComm()
#   comm.request_stop()
#   if comm.wait_car_stopped():      # True가 와야 팔을 자동차 쪽으로 움직인다 (팀 약속)
#       ...색 인식, 공 집기...
#       comm.send_result("success")

import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String

# interfaces/topics.py 를 가져오기 위해 저장소 맨 위 폴더를 찾는다 (이 파일 기준 3단계 위)
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)
from interfaces.topics import (ACK_RETRY_SEC, TOPIC_CAR_STOPPED,  # noqa: E402  토픽 이름은 꼭 상수로
                               TOPIC_LOAD_ACK, TOPIC_LOAD_RESULT, TOPIC_STOP_REQUEST)

# ===== 로봇팔 쪽 대기 시간 (실측 후 조정) =====
CAR_STOPPED_TIMEOUT_SEC = 10.0   # 정지 요청 후 "멈췄음"을 이만큼 기다린다  # TODO: 실기 확인 필요
RESULT_ACK_TIMEOUT_SEC = 30.0    # 결과를 보내고 ACK를 이만큼 기다린다 (그동안 계속 재전송)  # TODO: 실기 확인 필요
STOP_RETRY_SEC = 1.0             # "멈췄음"이 안 오면 정지 요청을 몇 초마다 다시 보낼지
VALID_RESULTS = ("success", "fail")

# 상차 관련 4개 토픽은 RELIABLE (팀 약속: 메시지를 잃어버리지 않게)
RELIABLE_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


class ArmComm(Node):
    """로봇팔 쪽 통신 노드. 기다리는 함수들은 스스로 메시지를 받으면서(spin) 기다린다."""

    def __init__(self):
        super().__init__("arm_comm")
        self._pub_stop = self.create_publisher(Empty, TOPIC_STOP_REQUEST, RELIABLE_QOS)
        self._pub_result = self.create_publisher(String, TOPIC_LOAD_RESULT, RELIABLE_QOS)
        self.create_subscription(Bool, TOPIC_CAR_STOPPED, self._on_stopped, RELIABLE_QOS)
        self.create_subscription(String, TOPIC_LOAD_ACK, self._on_ack, RELIABLE_QOS)
        self._car_stopped = False   # 가장 최근 정지 요청 이후 "멈췄음(True)"을 받았는지
        self._last_ack = None       # 가장 최근에 받은 ACK 내용

    # ----- 받는 쪽 (자동차 → 로봇팔) -----
    def _on_stopped(self, msg):
        if msg.data:                # True(완전히 멈춤)일 때만 인정
            self._car_stopped = True
            self.get_logger().info("자동차: 완전히 멈췄음")

    def _on_ack(self, msg):
        self._last_ack = msg.data
        self.get_logger().info(f"자동차: 결과 받았음(ACK) = {msg.data}")

    # ----- 보내는 쪽 (로봇팔 → 자동차) -----
    def request_stop(self):
        """자동차에 정지 요청을 보낸다. 이전에 받은 "멈췄음"은 지우고 새로 기다린다."""
        self._car_stopped = False
        self._pub_stop.publish(Empty())
        self.get_logger().info("정지 요청 보냄")

    def wait_car_stopped(self, timeout=CAR_STOPPED_TIMEOUT_SEC):
        """자동차가 "멈췄음(True)"을 보낼 때까지 기다린다. 오면 True, 시간 안에 안 오면 False.
        기다리는 동안 STOP_RETRY_SEC마다 정지 요청을 다시 보낸다 (첫 요청을 놓쳤을 때 대비)."""
        end = time.time() + timeout
        next_retry = time.time() + STOP_RETRY_SEC
        while time.time() < end:
            if self._car_stopped:
                return True
            if time.time() >= next_retry:
                self._pub_stop.publish(Empty())
                self.get_logger().info("멈췄다는 답이 없어 정지 요청 다시 보냄")
                next_retry = time.time() + STOP_RETRY_SEC
            rclpy.spin_once(self, timeout_sec=0.05)  # 그동안 들어온 메시지 처리
        self.get_logger().warn(f"{timeout}초 동안 '멈췄음'을 못 받음 → 팔을 움직이면 안 됨")
        return False

    def send_result(self, result, timeout=RESULT_ACK_TIMEOUT_SEC):
        """[B+4] 상차 결과("success"/"fail")를 보내고, 같은 내용의 ACK가 올 때까지
        ACK_RETRY_SEC마다 다시 보낸다. ACK가 오면 True, 시간 안에 안 오면 False."""
        if result not in VALID_RESULTS:
            raise ValueError(f"결과는 {VALID_RESULTS} 중 하나여야 해요: {result!r}")
        self._last_ack = None
        end = time.time() + timeout
        next_send = 0.0
        tries = 0
        while time.time() < end:
            if time.time() >= next_send:             # 처음 + ACK_RETRY_SEC마다 보냄
                tries += 1
                self._pub_result.publish(String(data=result))
                self.get_logger().info(f"결과 보냄: {result} ({tries}번째)")
                next_send = time.time() + ACK_RETRY_SEC
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._last_ack == result:             # 보낸 것과 같은 답이 와야 확인 완료
                self.get_logger().info("ACK 확인 완료")
                return True
        self.get_logger().warn(f"{timeout}초 동안 ACK를 못 받음 (자동차는 자체 대기 시간 후 출발)")
        return False


def run_demo(result):
    """자동차(또는 fake_car.py)와 상차 흐름을 한 번 시험한다."""
    rclpy.init()
    node = ArmComm()
    try:
        node.request_stop()
        if not node.wait_car_stopped():
            print("시험 실패: 자동차가 멈췄다는 답이 없음")
            return
        print("(여기서 색 인식·공 집기를 한다고 가정)")
        ok = node.send_result(result)
        print("시험 결과:", "ACK 받음 - 성공" if ok else "ACK 못 받음")
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        node.destroy_node()                          # 어떤 경우에도 노드를 정리
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    args = sys.argv[1:]
    if len(args) == 2 and args[0] == "demo" and args[1] in VALID_RESULTS:
        run_demo(args[1])
    else:
        print("사용법: python3 arm_comm.py demo success   또는   python3 arm_comm.py demo fail")
