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
from soarm import robot as soarm_robot
from soarm.driver_sdk import JOINT_LIMITS, position_from_fraction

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

    def go_pose(self, name, speed=cfg.SPEED_NORMAL, edge_margin=0.0):
        """저장한 자세로 이동하고, 도착할 때까지 기다린다.

        그리퍼(6번)는 건드리지 않는다 (열고 닫기는 grip() 으로 따로).
        edge_margin: 0보다 크면 가동범위 끝에 저장된 관절을 그만큼 안쪽으로 보낸다.
                     접힌 자세(rest)의 덜덜거림을 막을 때만 쓴다.
                     공 집기 자세에 쓰면 손목이 몇 도 틀어져 공을 빗나간다 (2026-11-09 실기).
        """
        if not self.has_pose(name):
            raise RuntimeError(f"자세 '{name}' 이 저장돼 있지 않습니다. "
                               f"먼저 티칭하세요: python3 arm/arm_control/scripts/teach_pose.py {name}")
        print(f"[arm] 이동: {name}")
        targets = self._pose_targets(name, edge_margin)
        # SDK 의 go_pose 는 끝값을 그대로 쓰므로, 같은 일을 하는 SDK 내부 함수를 직접 부른다
        self.bot._move_positions(targets, speed)
        if not self.bot.wait_until_settled(timeout=cfg.MOVE_TIMEOUT_SEC):
            print(f"[arm] 경고: '{name}' 에 {cfg.MOVE_TIMEOUT_SEC}초 안에 도착하지 못했습니다")

    def _pose_targets(self, name, edge_margin=0.0):
        """저장한 자세 → 관절 1~5 의 목표 위치(원시값). 끝값은 edge_margin 만큼 안쪽으로"""
        saved = soarm_robot._load_json(soarm_robot.POSES_FILE, {})[name]["positions"]
        low, high = edge_margin, 1.0 - edge_margin
        targets = {}
        for key, fraction in saved.items():
            joint = int(key)
            if joint == 6 or fraction is None:      # 그리퍼는 제외
                continue
            fraction = min(max(fraction, low), high)
            targets[joint] = position_from_fraction(fraction, JOINT_LIMITS[joint])
        return targets

    # ── 1.4 공 집기·넣기 ─────────────────────────────────────────────
    def grip(self, percent):
        """그리퍼를 percent(0 닫힘 ~ 100 열림)로 움직이고 멈출 때까지 기다린다"""
        self.bot.gripper(percent, speed=cfg.GRIPPER_SPEED)
        self.bot.wait_until_settled(timeout=6)
        time.sleep(cfg.GRIP_WAIT_SEC)

    def load_ball(self, color):
        """1.4 공 한 번 싣기: color 자리의 공을 집어 자동차 바구니에 넣고 대기 자세로 돌아온다.

        이 함수는 '시도'만 한다. 바구니에 실제로 들어갔는지는 카메라로 확인한다 (B 담당).
        """
        if color not in cfg.BALL_COLORS:
            raise ValueError(f"공 색은 {cfg.BALL_COLORS} 중 하나여야 합니다: {color}")
        fast, slow = cfg.SPEED_NORMAL, cfg.SPEED_SLOW

        # 집기: 공 위 → 그리퍼 열기 → 내려가기 → 닫기 → 들어 올리기
        self.go_pose(f"above_{color}", fast)
        self.grip(cfg.GRIPPER_OPEN)
        self.go_pose(color, slow)
        self.grip(cfg.GRIPPER_CLOSE)
        self.go_pose(f"above_{color}", slow)

        # 넣기: 바구니 위 → 내려가기 → 열기 → 올라오기
        self.go_pose(cfg.BASKET_ABOVE_POSE, fast)
        self.go_pose(cfg.BASKET_POSE, slow)
        self.grip(cfg.GRIPPER_OPEN)
        self.go_pose(cfg.BASKET_ABOVE_POSE, slow)

        # 대기 자세로 돌아와 카메라가 바구니를 볼 수 있게 한다
        self.go_ready()

    # ── 1.5 재시도 ───────────────────────────────────────────────────
    def load_with_retry(self, color, is_loaded):
        """1.5 최대 MAX_TRIES 번까지 공 싣기를 시도한다.

        is_loaded: 바구니에 공이 들어갔으면 True 를 돌려주는 함수.
                   실전에서는 B의 카메라 확인, 시험할 때는 사람이 y/n 으로 답한다.
        돌려주는 값: (성공했는지, 몇 번 시도했는지)
            → 자동차에 보낼 결과: 성공이면 "success", 3번 모두 실패면 "fail"
        """
        for attempt in range(1, cfg.MAX_TRIES + 1):
            print(f"[arm] {color} 공 싣기 {attempt}차 시도")
            self.load_ball(color)
            if is_loaded():
                print(f"[arm] 성공 ({attempt}차)")
                return True, attempt
            print(f"[arm] {attempt}차 실패")
        print(f"[arm] {cfg.MAX_TRIES}번 모두 실패")
        return False, cfg.MAX_TRIES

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
                self.go_pose(cfg.REST_POSE, speed=cfg.SPEED_SLOW, edge_margin=cfg.EDGE_MARGIN)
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
