#!/usr/bin/env python3
# 가짜 로봇팔: 진짜 로봇팔 없이 자동차의 상차 통신을 시험하는 도구 (D 성완, 테스트·채점 관리)
#
# 로봇팔(B)이 할 일을 똑같이 흉내 낸다 (CLAUDE.md 4절 상차 흐름):
#   1) /arm/stop_request 보내기 (차 감지했다고 가정)
#   2) /car/stopped True 기다리기
#   3) 상차하는 척 몇 초 기다리기
#   4) /arm/load_result 보내기 ("success" 또는 "fail") → /car/load_ack 올 때까지 1초마다 다시 보내기
#   5) 결과를 표로 보여 주고 끝
#
# 자동차 쪽 응답은 C의 drive_node가 한다. 이 노드는 시험할 때만 켠다 (경기 때는 켜지 않는다).

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String

from car_comm.topics import T

# ===== 시험 설정 (실측하면서 바꿔도 되는 값) =====
LOAD_SEC = 3.0             # 상차하는 척 기다리는 시간
STOPPED_WAIT_SEC = 10.0    # /car/stopped 를 이만큼 기다려도 안 오면 실패
ACK_WAIT_SEC = 10.0        # /car/load_ack 를 이만큼 기다려도 안 오면 실패
ACK_RETRY_SEC = 1.0        # CLAUDE.md: ACK 올 때까지 1초마다 재전송


class FakeArmNode(Node):
    def __init__(self):
        super().__init__('fake_arm_node')
        # 보낼 결과: ros2 run ... --ros-args -p result:=fail 로 바꿀 수 있다
        self.result = self.declare_parameter('result', 'success').value

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)   # 상차 토픽은 RELIABLE
        self.stop_pub = self.create_publisher(Empty, T['TOPIC_STOP_REQUEST'], qos)
        self.result_pub = self.create_publisher(String, T['TOPIC_LOAD_RESULT'], qos)
        self.create_subscription(Bool, T['TOPIC_CAR_STOPPED'], self.on_stopped, qos)
        self.create_subscription(String, T['TOPIC_LOAD_ACK'], self.on_ack, qos)

        self.step = 'STOP_REQUEST'     # 지금 몇 번째 단계인지
        self.t0 = time.monotonic()     # 시험 시작 시각
        self.step_start = self.t0
        self.last_send = 0.0
        self.result_sends = 0          # 결과를 몇 번 보냈는지
        self.log = []                  # (걸린 시간, 내용) 기록
        self.done = False
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'가짜 로봇팔 시험 시작 (보낼 결과: {self.result})')

    def record(self, text, ok=True):
        sec = time.monotonic() - self.t0
        self.log.append((sec, ('✅ ' if ok else '❌ ') + text))
        self.get_logger().info(f'[{sec:5.1f}s] {text}')

    def go(self, step):
        self.step = step
        self.step_start = time.monotonic()

    def on_stopped(self, msg):
        if self.step == 'WAIT_STOPPED' and msg.data:
            self.record('/car/stopped True 받음 → 이제 팔을 움직여도 됨')
            self.go('LOADING')
        elif self.step == 'WAIT_RELEASE' and not msg.data:
            self.record('/car/stopped False 받음 → 차 출발')
            self.finish()

    def on_ack(self, msg):
        if self.step != 'WAIT_ACK':
            return
        if msg.data == self.result:
            self.record(f'/car/load_ack "{msg.data}" 받음 (결과 {self.result_sends}번 보냄)')
            self.go('WAIT_RELEASE')
        else:
            self.record(f'ACK 값이 다름: 보낸 "{self.result}", 받은 "{msg.data}"', ok=False)

    def tick(self):
        now = time.monotonic()
        waited = now - self.step_start
        if self.step == 'STOP_REQUEST':
            self.stop_pub.publish(Empty())
            self.record('/arm/stop_request 보냄')
            self.go('WAIT_STOPPED')
        elif self.step == 'WAIT_STOPPED' and waited > STOPPED_WAIT_SEC:
            self.record(f'{STOPPED_WAIT_SEC:.0f}초 동안 /car/stopped 안 옴 (차가 출발 상태인지 확인)', ok=False)
            self.finish()
        elif self.step == 'LOADING' and waited > LOAD_SEC:
            self.record(f'상차하는 척 {LOAD_SEC:.0f}초 끝')
            self.go('WAIT_ACK')
        elif self.step == 'WAIT_ACK':
            if waited > ACK_WAIT_SEC:
                self.record(f'{ACK_WAIT_SEC:.0f}초 동안 /car/load_ack 안 옴', ok=False)
                self.finish()
            elif now - self.last_send >= ACK_RETRY_SEC:      # ACK 올 때까지 1초마다
                self.result_pub.publish(String(data=self.result))
                self.result_sends += 1
                self.last_send = now
        elif self.step == 'WAIT_RELEASE' and waited > 3.0:
            # C 코드는 출발할 때 /car/stopped False를 보낸다. 안 와도 상차 자체는 성공.
            self.record('/car/stopped False는 안 왔음 (참고용)', ok=False)
            self.finish()

    def finish(self):
        if self.done:
            return
        self.done = True
        print('\n===== 상차 통신 시험 결과 =====')
        for sec, text in self.log:
            print(f'{sec:5.1f}s  {text}')
        print('================================\n')
        raise SystemExit      # spin을 끝내고 main으로 돌아감


def main():
    rclpy.init()
    node = FakeArmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
