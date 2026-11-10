# arm/arm_vision/fake_car.py  ← B 담당 (시험 전용, 대회에서는 쓰지 않음)
# 자동차가 없을 때 "자동차인 척" 하는 시험 도구. arm_comm.py 시험용.
#   - 정지 요청(/arm/stop_request)을 받으면 STOP_DELAY초 뒤 "멈췄음"(/car/stopped True)을 보낸다
#   - 상차 결과(/arm/load_result)를 받으면 같은 내용을 ACK(/car/load_ack)로 되돌려 보낸다
#   - --drop N : 처음 N번의 결과는 일부러 못 받은 척 → 로봇팔이 재전송하는지 시험 (B+4)
#
# 사용 예 (컨테이너 터미널 2개):
#   터미널 1: python3 fake_car.py --drop 2
#   터미널 2: python3 arm_comm.py demo success
# 끝낼 때는 Ctrl+C

import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String

from arm_comm import RELIABLE_QOS  # 로봇팔과 같은 QoS (RELIABLE)
from arm_comm import TOPIC_CAR_STOPPED, TOPIC_LOAD_ACK, TOPIC_LOAD_RESULT, TOPIC_STOP_REQUEST

STOP_DELAY = 1.0   # 정지 요청을 받고 "멈췄음"을 보내기까지 걸리는 시간 (감속·정지 흉내)


class FakeCar(Node):
    def __init__(self, drop=0, stop_delay=STOP_DELAY):
        super().__init__("fake_car")
        self._pub_stopped = self.create_publisher(Bool, TOPIC_CAR_STOPPED, RELIABLE_QOS)
        self._pub_ack = self.create_publisher(String, TOPIC_LOAD_ACK, RELIABLE_QOS)
        self.create_subscription(Empty, TOPIC_STOP_REQUEST, self._on_stop, RELIABLE_QOS)
        self.create_subscription(String, TOPIC_LOAD_RESULT, self._on_result, RELIABLE_QOS)
        self._drop_left = drop
        self._stop_delay = stop_delay
        self._stop_at = None          # "멈췄음"을 보낼 시각 (정지 요청을 받으면 정해짐)

    def _on_stop(self, msg):
        if self._stop_at is None:     # 이미 멈추는 중이면 무시
            self.get_logger().info(f"정지 요청 받음 → {self._stop_delay}초 뒤 멈춤")
            self._stop_at = time.time() + self._stop_delay
            self.tick()

    def _on_result(self, msg):
        if self._drop_left > 0:
            self._drop_left -= 1
            self.get_logger().info(f"결과 '{msg.data}' 일부러 무시 (남은 무시 {self._drop_left}번)")
            return
        self.get_logger().info(f"결과 '{msg.data}' 받음 → ACK 보냄, 출발")
        self._pub_ack.publish(String(data=msg.data))

    def tick(self):
        """정해진 시각이 되면 "멈췄음"을 보낸다."""
        if self._stop_at is not None and time.time() >= self._stop_at:
            self._pub_stopped.publish(Bool(data=True))
            self.get_logger().info("멈췄음 보냄")
            self._stop_at = None


def main():
    args = sys.argv[1:]
    drop = int(args[args.index("--drop") + 1]) if "--drop" in args else 0
    rclpy.init()
    car = FakeCar(drop=drop)
    print(f"가짜 자동차 시작 (처음 {drop}번 결과는 무시). Ctrl+C로 종료")
    try:
        while rclpy.ok():
            rclpy.spin_once(car, timeout_sec=0.05)
            car.tick()
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        car.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
