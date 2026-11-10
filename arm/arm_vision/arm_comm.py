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
#   python3 arm_comm.py check          ← 자동차와 연결됐는지만 계속 보여 줌 (3일차 통신 시험 전 확인용, Ctrl+C로 끝)
#
# 연결 확인 (2026-11-10 추가):
#   - 1초마다 "자동차 쪽 프로그램이 내 토픽을 받고 / 자동차 토픽을 보내고 있는지" 세어서
#     연결되면 "자동차와 연결됨", 끊기면 "자동차와 연결 끊김"을 한 번씩 출력한다.
#   - 로봇팔 쪽에서 정지 요청·결과를 보내는 프로그램이 2개 이상이면 "충돌" 경고 (arm-auto가 켜져 있는 등).
#     자동차 쪽에서 "멈췄음"을 보내는 프로그램이 2개 이상이어도 경고 (진짜 자동차 + fake_car 등).
#   - 기다리는 함수(wait_car_stopped 등)나 run_mission의 spin_once 중에 저절로 확인된다.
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
LINK_CHECK_SEC = 1.0             # 연결 상태를 몇 초마다 확인할지
CONNECT_TIMEOUT_SEC = 5.0        # demo에서 시작 전에 연결을 이만큼 기다려 봄 (서로 찾는 데 보통 1초쯤)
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
        self._connected = None      # 자동차와 연결됐는지 (None = 아직 한 번도 확인 안 함)
        self._warned = set()        # 이미 경고한 충돌 종류 (같은 경고를 계속 찍지 않게)
        self.create_timer(LINK_CHECK_SEC, self._check_link)   # spin 중에 1초마다 연결 확인

    # ----- 연결 확인 -----
    def link_status(self):
        """토픽마다 상대가 몇 개인지 센다.
        자동차 쪽: 내 토픽(정지 요청·결과)을 받는 수 / 자동차 토픽(멈췄음·ACK)을 보내는 수
        로봇팔 쪽: 정지 요청·결과를 보내는 수 (나 포함 → 2 이상이면 다른 로봇팔 프로그램이 같이 보냄 = 충돌)"""
        return {
            "car_hears_stop": self.count_subscribers(TOPIC_STOP_REQUEST),
            "car_hears_result": self.count_subscribers(TOPIC_LOAD_RESULT),
            "car_sends_stopped": self.count_publishers(TOPIC_CAR_STOPPED),
            "car_sends_ack": self.count_publishers(TOPIC_LOAD_ACK),
            "arm_sends_stop": self.count_publishers(TOPIC_STOP_REQUEST),
            "arm_sends_result": self.count_publishers(TOPIC_LOAD_RESULT),
        }

    def is_connected(self, st=None):
        """자동차 쪽 프로그램이 4개 토픽 모두에 붙어 있으면 연결됨.
        (ros2 topic echo처럼 한 토픽만 엿보는 것은 연결로 치지 않으려고 4개를 다 본다)"""
        st = st or self.link_status()
        return all(st[k] >= 1 for k in ("car_hears_stop", "car_hears_result", "car_sends_stopped", "car_sends_ack"))

    def _check_link(self):
        """연결 상태가 바뀌었을 때와 충돌이 생겼을 때만 한 번씩 알린다."""
        st = self.link_status()
        now = self.is_connected(st)
        if now != self._connected:
            if now:
                self.get_logger().info("자동차와 연결됨 (정지 요청·결과를 받는 쪽, 멈췄음·ACK를 보내는 쪽 모두 보임)")
            elif self._connected is None:
                self.get_logger().info("자동차를 찾는 중... (자동차 프로그램이 켜져 있고 ROS_DOMAIN_ID가 같은지 확인)")
            else:
                self.get_logger().warn("자동차와 연결 끊김! (자동차 프로그램이 꺼졌거나 와이파이가 끊김)")
            self._connected = now
        clashes = {
            "arm": (st["arm_sends_stop"] > 1 or st["arm_sends_result"] > 1,
                    "충돌: 로봇팔 쪽에서 정지 요청·결과를 보내는 프로그램이 2개 이상이에요 (arm-auto 등이 켜져 있는지 docker ps로 확인)"),
            "car": (st["car_sends_stopped"] > 1 or st["car_sends_ack"] > 1,
                    "충돌: '멈췄음'·ACK를 보내는 자동차 쪽 프로그램이 2개 이상이에요 (진짜 자동차 + fake_car 등)"),
        }
        for kind, (bad, text) in clashes.items():
            if bad and kind not in self._warned:
                self.get_logger().warn(text)
                self._warned.add(kind)
            elif not bad:
                self._warned.discard(kind)          # 해결되면 다음에 또 생길 때 다시 알림

    def wait_connected(self, timeout=CONNECT_TIMEOUT_SEC):
        """자동차와 연결될 때까지 기다린다. 연결되면 True, 시간 안에 안 되면 False."""
        end = time.time() + timeout
        while time.time() < end:
            if self.is_connected():
                self._check_link()                   # "연결됨"을 바로 한 번 알림
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        self._check_link()
        return False

    # ----- 받는 쪽 (자동차 → 로봇팔) -----
    def _on_stopped(self, msg):
        # 자동차는 상차를 기다리는 동안 1초마다 "멈췄음"을 다시 보낸다. 팔이 공을 넣는 동안(통신 확인 안 함) 쌓였다가
        # 한꺼번에 들어오면 같은 줄이 12번씩 찍혀서(2026-11-10 실기), 정지 요청 뒤 "처음 받았을 때"만 출력한다.
        if msg.data and not self._car_stopped:   # True(완전히 멈춤)일 때만 인정, 이미 받았으면 조용히
            self._car_stopped = True
            self.get_logger().info("자동차: 완전히 멈췄음")

    def _on_ack(self, msg):
        if msg.data != self._last_ack:            # 같은 ACK가 여러 번 와도 한 번만 출력
            self.get_logger().info(f"자동차: 결과 받았음(ACK) = {msg.data}")
        self._last_ack = msg.data

    # ----- 보내는 쪽 (로봇팔 → 자동차) -----
    def request_stop(self):
        """자동차에 정지 요청을 보낸다. 이전에 받은 "멈췄음"은 지우고 새로 기다린다."""
        self._car_stopped = False
        self._pub_stop.publish(Empty())
        self.get_logger().info("정지 요청 보냄" + ("" if self.is_connected() else
                               " (아직 자동차가 안 보여서 사라질 수 있음 → 1초마다 다시 보냄)"))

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
        if not node.wait_connected():
            print(f"{CONNECT_TIMEOUT_SEC}초 동안 자동차가 안 보여요. 그래도 시험을 계속합니다")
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


def run_check():
    """자동차와 연결됐는지 계속 보여 준다 (아무것도 보내지 않음). Ctrl+C로 끝."""
    rclpy.init()
    node = ArmComm()
    print("연결 확인 중 (아무 메시지도 보내지 않아요). 끝내려면 Ctrl+C")
    next_print = 0.0
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)   # 1초마다 _check_link가 바뀐 것만 알림
            if time.time() >= next_print:            # 3초마다 자세한 숫자
                st = node.link_status()
                print(f"  자동차가 받는 중: 정지 요청 {st['car_hears_stop']}, 결과 {st['car_hears_result']} | "
                      f"자동차가 보내는 중: 멈췄음 {st['car_sends_stopped']}, ACK {st['car_sends_ack']} | "
                      f"로봇팔이 보내는 중: 정지 요청 {st['arm_sends_stop']}, 결과 {st['arm_sends_result']} (나 포함)")
                next_print = time.time() + 3.0
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    args = sys.argv[1:]
    if len(args) == 2 and args[0] == "demo" and args[1] in VALID_RESULTS:
        run_demo(args[1])
    elif args == ["check"]:
        run_check()
    else:
        print("사용법: python3 arm_comm.py demo success | demo fail | check")
