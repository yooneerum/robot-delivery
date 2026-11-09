"""로봇팔 기본 동작 (A 담당): 1.2 대기 자세, 1.3 안전 종료.

    from arm_motion import Arm

    arm = Arm()            # 연결 + 토크 켜기 (팔이 지금 자리에서 버팀)
    try:
        arm.go_ready()     # 1.2 대기 자세로
        ...                # 공 집기 등 (다음 단계에서 추가)
    finally:
        arm.shutdown()     # 1.3 어떤 이유로 끝나든 안전하게 종료

나중에 ROS 2 노드도 이 Arm 클래스를 그대로 쓴다.
"""
import time

from soarm import Robot

import arm_config as cfg


class Arm:
    def __init__(self, port=cfg.PORT):
        # 연결할 때 모터 6개가 모두 응답하는지 확인한다 (안 되면 RobotError)
        self.bot = Robot(port, speed=cfg.SPEED_NORMAL)
        # 토크 켜기: SDK가 '목표 = 지금 위치'를 먼저 써서 팔이 튀지 않는다
        self.bot.torque(True)
        print(f"[arm] 연결됨: {port}, 토크 켜짐")

    def has_pose(self, name):
        """그 이름의 자세가 저장돼 있는지"""
        return name in self.bot.poses()

    def go_pose(self, name, speed=cfg.SPEED_NORMAL):
        """저장한 자세로 이동하고, 도착할 때까지 기다린다"""
        if not self.has_pose(name):
            raise RuntimeError(f"자세 '{name}' 이 저장돼 있지 않습니다. "
                               f"먼저 티칭하세요: python3 arm/arm_control/scripts/teach_pose.py {name}")
        print(f"[arm] 이동: {name}")
        self.bot.go_pose(name, speed=speed, timeout=cfg.MOVE_TIMEOUT_SEC)

    def go_ready(self):
        """1.2 대기 자세 (그리퍼 카메라가 도로를 내려다봄). 감점 -5 관련"""
        self.go_pose(cfg.READY_POSE)

    def shutdown(self):
        """1.3 안전 종료: 대기 자세 → 접힌 자세 → 토크 끄기 → 연결 해제.

        한 단계가 실패해도 다음 단계는 반드시 실행한다 (연결 해제까지 꼭 가도록).
        """
        print("[arm] 안전 종료 시작")

        # 1) 지금 하던 동작을 그 자리에서 멈춤
        try:
            self.bot.stop()
        except Exception as e:
            print(f"[arm] 멈춤 실패: {e}")

        # 2) 대기 자세 → 접힌 자세로 이동
        #    팔을 든 채로 토크를 끄면 중력 때문에 떨어지므로, 접힌 자세에서 끈다
        try:
            if self.has_pose(cfg.READY_POSE):
                self.go_pose(cfg.READY_POSE)
            if self.has_pose(cfg.REST_POSE):
                self.go_pose(cfg.REST_POSE, speed=cfg.SPEED_SLOW)
            else:
                print(f"[arm] 경고: 접힌 자세 '{cfg.REST_POSE}' 가 없어 지금 자세에서 토크를 끕니다. "
                      f"팔이 떨어질 수 있으니 잡아 주세요")
                time.sleep(2.0)
        except Exception as e:
            print(f"[arm] 종료 자세 이동 실패: {e}")

        # 3) 토크 끄기
        try:
            self.bot.torque(False)
            print("[arm] 토크 꺼짐")
        except Exception as e:
            print(f"[arm] 토크 끄기 실패: {e}")

        # 4) 연결 해제
        try:
            self.bot.close()
            print("[arm] 연결 해제")
        except Exception as e:
            print(f"[arm] 연결 해제 실패: {e}")
