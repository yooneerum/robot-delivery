"""로봇팔 기본 동작 (A 담당): 1.2 대기 자세, 1.3 안전 종료, 1.4 공 싣기, 1.5 재시도.

    from arm_motion import Arm
    from arm_eye import BallEye

    arm = Arm(eye=BallEye())   # 연결 + 토크 켜기. eye 를 주면 카메라로 바구니 위치를 맞춘다
    try:
        arm.go_ready()         # 1.2 대기 자세로
        arm.load_ball("red")   # 1.4 공 싣기
    finally:
        arm.shutdown()         # 1.3 어떤 이유로 끝나든 안전하게 종료

나중에 ROS 2 노드도 이 Arm 클래스를 그대로 쓴다.

카메라 보정의 생각 (어려운 좌표 계산 없이):
    '옮김' = (몸통을 돌리는 양, 팔을 뻗는 양) 두 숫자.
    - 몸통: 1번 관절 원시값에 더한다
    - 뻗기: 그리퍼 끝을 수평으로 앞뒤 몇 m 옮긴다 (arm_kinematics 로 관절 값을 계산, 높이·기울기 유지)
    바구니 위 자세와 놓는 자세에 같은 '옮김'을 더하면, 자동차가 옮겨진 만큼 놓는 위치도 따라간다.
    (공 자리는 고정이라 공은 티칭 위치 그대로 집는다)
"""
import json
import os
import statistics
import time

import numpy as np

import arm_kinematics as kin
from soarm import Robot
from soarm import robot as soarm_robot
from soarm.driver_sdk import JOINT_LIMITS, position_from_fraction

import arm_config as cfg


NO_SHIFT = (0, 0.0)   # 옮김 없음: (몸통 원시값, 뻗는 비율)


def load_camera_setting(color):
    """teach_camera.py 가 저장한 그 색의 카메라 보정값. 없으면 None
    {"target": [x, y], "jacobian": [[a, b], [c, d]]}
      target  : 공을 정확히 집을 수 있을 때 공이 보이는 화면 위치
      jacobian: 몸통을 1(원시값) 돌리면 화면에서 공이 (a, c) 픽셀,
                뻗기를 1m 하면 (b, d) 픽셀 움직인다
    """
    if not os.path.exists(cfg.CAMERA_TARGETS_FILE):
        return None
    with open(cfg.CAMERA_TARGETS_FILE, encoding="utf-8") as f:
        return json.load(f).get(color)


def save_pose_raw(bot, name, raw):
    """계산한 관절 원시값 {관절: raw} 를 자세로 저장 (빠진 관절은 지금 위치를 쓴다)"""
    positions = bot.positions()
    positions.update(raw)
    poses = soarm_robot._load_json(soarm_robot.POSES_FILE, {})
    poses[name] = {"positions": soarm_robot._encode(positions), "format": soarm_robot.POSE_FORMAT,
                   "robot": "so101", "timestamp": time.strftime("%Y-%m-%d %H:%M:%S")}
    soarm_robot._save_json(soarm_robot.POSES_FILE, poses)


def save_camera_setting(color, setting):
    data = {}
    if os.path.exists(cfg.CAMERA_TARGETS_FILE):
        with open(cfg.CAMERA_TARGETS_FILE, encoding="utf-8") as f:
            data = json.load(f)
    data[color] = setting
    with open(cfg.CAMERA_TARGETS_FILE, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)


class Arm:
    def __init__(self, port=cfg.PORT, eye=None):
        # eye: 공을 찾는 카메라 (arm_eye.BallEye). 없으면 티칭한 위치 그대로 집는다
        self.eye = eye
        # 마지막으로 잰 확인 값 (쥠 부하·카메라 넓이, 들어감 넓이). 반복 시험(repeat_test.py)이 기록한다
        self.last = {}
        # 맞추기(center_on)에서 가장 가까웠던 자리. 못 맞췄을 때 거기서 다시 시작한다
        self.center_best = None
        # 유격 대책: 바구니를 보는 자리로 마지막에 다가간 '옮김' (None = 어디서 왔는지 모름). _go_look 이 씀
        self._look_from = None
        # 연결할 때 모터 6개가 모두 응답하는지 확인한다 (안 되면 RobotError)
        self.bot = Robot(port, speed=cfg.SPEED_NORMAL, accel=cfg.ACCEL)
        # 토크 켜기: SDK가 '목표 = 지금 위치'를 먼저 써서 팔이 튀지 않는다
        self.bot.torque(True)
        print(f"[arm] 연결됨: {port}, 토크 켜짐")

    def has_pose(self, name):
        """그 이름의 자세가 저장돼 있는지"""
        return name in self.bot.poses()

    def go_pose(self, name, speed=cfg.SPEED_NORMAL, edge_margin=0.0, precise=True):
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
        self._go_targets(self._pose_targets(name, edge_margin), speed, name, precise)

    def _go_targets(self, targets, speed, label, precise=True, tolerance=None, sag=True):
        """관절 목표 위치(원시값)로 이동하고 기다린다.

        precise=True : 목표 0.5° 안까지 기다리고 처짐 보정 (공 집는 자리, 바구니에 놓는 자리)
        precise=False: '지나가는' 이동. 목표 근처(PASS_TOLERANCE_DEG)에 오면 바로 다음 동작 (시간 절약)
        tolerance    : 기다릴 각도를 직접 정할 때 (카메라로 볼 자리는 1° 정도)
        sag=False    : precise 라도 처짐 보정은 건너뛴다 (시간 줄이기 실험, SAG_FIX_AT_PICK/PLACE)
        """
        t0 = time.time()
        self._send_together(targets, speed)
        if tolerance is None:
            tolerance = cfg.PRECISE_TOLERANCE_DEG if precise else cfg.PASS_TOLERANCE_DEG
        if not self.bot.wait_until_settled(tolerance_deg=tolerance, timeout=cfg.MOVE_TIMEOUT_SEC,
                                           still_sec=cfg.SETTLE_STILL_SEC):
            # 아직 움직이는 중이면 처짐 보정을 하지 않는다 (움직이는 관절을 더 밀면 지나침)
            print(f"[arm] 경고: '{label}' 에 {cfg.MOVE_TIMEOUT_SEC}초 안에 도착하지 못했습니다")
            return
        if precise and cfg.SAG_CORRECTION and sag:
            t1 = time.time()
            rounds = self._fix_sag(targets)
            # 정밀 동작 시간 기록 (어디서 오래 걸리는지 보려고 — 2026-11-10 공 집기·놓기가 각각 약 4초)
            print(f"[arm]   ⏱ '{label}' 도착 {t1 - t0:.1f}초 + 처짐 보정 {rounds}번 {time.time() - t1:.1f}초")
        elif precise:
            print(f"[arm]   ⏱ '{label}' 도착 {time.time() - t0:.1f}초 (처짐 보정 건너뜀)")

    def _send_together(self, targets, speed):
        """모든 관절이 '같이 출발해서 같이 도착' 하도록 관절마다 속도를 나눠 보낸다.

        SDK(_move_positions)는 모든 관절에 같은 속도를 줘서, 조금만 움직일 관절(손목)은 먼저 도착하고
        많이 움직일 관절(어깨·팔꿈치)은 나중에 도착한다. 그 사이 팔 모양이 엉뚱해져
        공을 운반할 때 '고개를 숙였다가 다시 드는' 모습으로 자동차에 걸렸다 (2026-11-10 실기).
        → 가장 많이 움직이는 관절은 speed 그대로, 나머지는 움직일 거리에 비례해 느리게 보낸다.
        """
        if speed is None:
            speed = self.bot.speed
        if not cfg.SYNC_JOINTS:
            self.bot._move_positions(targets, speed)
            return
        now = self.bot.positions()
        dist = {j: abs(p - now[j]) for j, p in targets.items() if now.get(j) is not None}
        far = max(dist.values(), default=0)
        if far <= 0 or len(dist) < len(targets):            # 위치를 못 읽은 관절이 있으면 예전 방식
            self.bot._move_positions(targets, speed)
            return
        self.bot._require_locked(list(targets))
        for j in targets:
            # 0 은 서보가 '최대 속도' 로 알아들으므로 최소값을 둔다
            self.bot._set_speed(j, max(cfg.SYNC_MIN_SPEED, round(speed * dist[j] / far)))
        goals = {j: self.bot._clamp(j, p) for j, p in targets.items()}
        self.bot._goals = goals                              # wait_until_settled 가 이 목표를 기다린다
        self.bot.driver.set_all_positions(goals)

    def _fix_sag(self, targets):
        """처짐 보정: 목표보다 덜 간 관절은 모자란 만큼 목표를 더 넘겨 보낸다.

        예) 목표 2191, 실제 2217 (26 덜 감) → 2191 - 26 = 2165 를 보내면 실제가 2191 근처에 선다.
        돌려주는 값: 실제로 보정한 횟수 (0 이면 이미 충분히 가까웠음)
        """
        goals = dict(targets)
        rounds = 0
        for _ in range(cfg.SAG_ROUNDS):
            now = self.bot.positions()
            changed = False
            for joint, target in targets.items():
                if now.get(joint) is None:
                    continue
                miss = target - now[joint]                  # 목표까지 모자란 양 (+/-)
                if abs(miss) <= cfg.SAG_TOLERANCE:
                    continue
                # 처음 목표에서 너무 멀리 넘겨 보내지 않게 제한
                new_goal = goals[joint] + miss
                new_goal = max(target - cfg.SAG_MAX_FIX, min(target + cfg.SAG_MAX_FIX, new_goal))
                if new_goal != goals[joint]:
                    goals[joint] = new_goal
                    changed = True
            if not changed:
                return rounds
            self.bot._move_positions(goals, cfg.SPEED_SLOW)
            self.bot.wait_until_settled(timeout=3, still_sec=cfg.SETTLE_STILL_SEC)
            rounds += 1
        return rounds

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

    # ── 1.4 카메라로 가운데 맞추기 (바구니, 필요하면 공) ─────────────
    #   target = "basket" 또는 공 색("red"/"blue")
    #   자세 이름: above_<target>(보는 자리), <target>(놓는·집는 자리)
    def shifted_targets(self, name, shift, target, relax_tilt=False):
        """저장한 자세에 '옮김'(몸통, 뻗기)을 더한 관절 목표 위치

        몸통: 1번 관절 원시값에 더한다 (좌우)
        뻗기: 그리퍼 끝을 수평으로 앞(+)/뒤(-)로 이만큼 (m) 옮긴다. 높이·기울기는 그대로 (arm_kinematics 계산)
              '앞' = 받침에서 above_<target> 의 그리퍼 끝 쪽 수평 방향 (보는 자세와 놓는 자세에 같은 방향을 쓴다)
        relax_tilt: 기울기를 지킨 채로 다 못 뻗으면, 기울기를 풀어서라도 끝까지 뻗는다 (공을 놓는 자세에만 쓴다).
              자동차가 멀리 서면 놓는 자세는 기울기를 지킨 채 +3cm 도 못 뻗었다. 기울기를 풀면 +15cm 까지 된다
              (2026-11-10 계산: +5cm −70°→−56°, +10cm −39°). 보는 자세에는 쓰지 않는다 (카메라 보는 각도가 바뀌면 맞추기가 틀어짐).
        """
        base_shift, reach = shift
        targets = self._pose_targets(name)
        if reach:
            forward, _left, _up = kin.directions(self._pose_targets(f"above_{target}"))
            # 끝까지부터 조금씩 줄여 가며, '닿는 데까지 가장 멀리' 뻗는다.
            #   같은 거리에서는 기울기를 지키는 쪽을 먼저, 안 되면 (relax_tilt) 기울기를 풀어 손목(4번)까지 쓴다.
            # (예전에는 끝까지 못 가면 기울기를 지킨 채 3/4 → 1/2 로 뚝 줄여서, +15cm 바구니에 +7.5cm 만 뻗어
            #  공이 바구니 앞에 떨어졌다. 손목을 쓰면 +14cm 까지 닿는다 — 2026-11-10 반복 시험·계산)
            ways = (True, False) if relax_tilt else (True,)
            for part in cfg.REACH_PARTS:
                moved = None
                for keep_tilt in ways:
                    moved = kin.nudge(targets, forward * reach * part, keep_tilt=keep_tilt)
                    if moved is not None:
                        break
                if moved is None:
                    continue
                targets.update(moved)
                if not keep_tilt:
                    print(f"[arm] '{name}' 을 {reach * part * 100:+.1f}cm 뻗으려고 그리퍼 기울기를 풉니다 (팔이 닿는 한계)")
                if part < 1.0:
                    print(f"[arm] 경고: '{name}' 을 {reach * 100:+.1f}cm 다 뻗을 수 없어 "
                          f"닿는 데까지 {reach * part * 100:+.1f}cm 만 뻗습니다 (팔이 닿는 한계)")
                break
            else:
                print(f"[arm] 경고: '{name}' 을 {reach * 100:+.1f}cm 뻗을 수 없어 뻗기 없이 갑니다")
        targets[1] += round(base_shift)
        return targets

    def place_pose(self, color=None):
        """color 공을 바구니에 놓는 자세 이름: basket_<색> 이 있으면 그것, 없으면 basket.
        빨강·파랑은 그리퍼에 물리는 자리가 달라서, 같은 자세로 놓으면 한쪽 색만 바구니 벽 위에 놓였다
        (2026-11-10 영상: 파랑은 가운데, 빨강은 앞쪽 벽 위) → 색마다 따로 다듬을 수 있게 한다."""
        basket = cfg.BASKET_TARGET
        if color is not None and self.has_pose(f"{basket}_{color}"):
            return f"{basket}_{color}"
        return basket

    def place_targets(self, place, shift):
        """공을 놓는 관절 목표: 놓는 자세(place)에 '옮김'을 더하고, PLACE_LOWER_M 만큼 수직으로 더 내린다.
        내리지 못하면(팔이 안 닿음) 저장한 높이 그대로 놓는다."""
        targets = self.shifted_targets(place, shift, cfg.BASKET_TARGET, relax_tilt=True)
        if cfg.PLACE_LOWER_M > 0:
            down = [0.0, 0.0, -cfg.PLACE_LOWER_M]
            moved = kin.nudge(targets, down) or kin.nudge(targets, down, keep_tilt=False)
            if moved is None:
                print(f"[arm] 경고: {cfg.PLACE_LOWER_M * 100:.1f}cm 더 내릴 수 없어 저장한 높이에서 놓습니다")
            else:
                targets.update(moved)
        return targets

    def drop_above_targets(self, shift, place=None):
        """바구니 놓는 자세(place, '옮김' 적용)의 수직으로 DROP_LIFT_M 위 관절 목표. 팔이 안 닿으면 None.
        여기서 똑바로 내려가 놓으면 쥔 공이 바구니 벽에 비스듬히 걸리지 않는다.
        place: 놓는 자세 이름 (basket / basket_red / basket_blue). 안 주면 basket"""
        basket = cfg.BASKET_TARGET
        targets = self.shifted_targets(place or basket, shift, basket, relax_tilt=True)
        # 1) 그리퍼 기울기를 지킨 채 올라가 본다
        # 2) 팔을 멀리 뻗으면 손목이 한계에 걸려 못 올라간다 → 기울기를 풀고 올라간다
        #    (기울기를 지키려다 실패하면 예전 낮은 길로 가서, 공을 든 채 자동차에 걸렸다 — 2026-11-10)
        # 3) 그래도 안 되면 3/4, 1/2 높이라도
        for part in (1.0, 0.75, 0.5):
            for keep_tilt in (True, False):
                up = kin.nudge(targets, [0.0, 0.0, cfg.DROP_LIFT_M * part], keep_tilt=keep_tilt)
                if up is None:
                    continue
                if part < 1.0:
                    print(f"[arm] 경고: 바구니 위 {cfg.DROP_LIFT_M * 100:.0f}cm 까지는 팔이 닿지 않아 "
                          f"{cfg.DROP_LIFT_M * part * 100:.0f}cm 위로 갑니다")
                targets.update(up)
                return targets
        return None

    def go_drop_above(self, shift, speed=cfg.SPEED_NORMAL, place=None, tolerance=None):
        """바구니 바로 위(놓는 자세 place 의 수직 위)로 간다. 팔이 안 닿아 못 가면 False
        tolerance: 목표 몇 ° 안에 오면 다음 동작으로 넘어갈지 (기본 PASS_TOLERANCE_DEG)"""
        targets = self.drop_above_targets(shift, place)
        if targets is None:
            print(f"[arm] 경고: 바구니 {cfg.DROP_LIFT_M * 100:.0f}cm 위는 팔이 닿지 않아 바로 위를 거치지 않습니다")
            return False
        print(f"[arm] 이동: 바구니 바로 위 {cfg.DROP_LIFT_M * 100:.0f}cm (몸통 {shift[0]:+.0f}, 뻗기 {shift[1] * 100:+.1f}cm)")
        self._go_targets(targets, speed, "바구니 바로 위", precise=False, tolerance=tolerance)
        return True

    def go_shifted(self, name, shift, target, speed=cfg.SPEED_NORMAL, precise=True, tolerance=None,
                   relax_tilt=False, sag=True):
        print(f"[arm] 이동: {name} (몸통 {shift[0]:+.0f}, 뻗기 {shift[1] * 100:+.1f}cm)")
        self._go_targets(self.shifted_targets(name, shift, target, relax_tilt), speed, name, precise, tolerance,
                         sag=sag)

    def _go_look(self, target, shift, speed=cfg.CENTER_SPEED, tolerance=cfg.LOOK_TOLERANCE_DEG):
        """카메라로 볼 자리(above_<target>, '옮김' shift)로 간다. 유격 대책으로 항상 '값이 작은 쪽'에서 다가간다.

        왜: 관절 톱니에 틈(유격)이 있어서, 같은 자리로 명령해도 어느 쪽에서 왔느냐에 따라 팔 끝이 달리 선다.
            (2026-11-17 15:43 실기: 같은 명령 자리에서 화면이 (291, 152) / (320, 105) 로 달랐고,
             몸통을 반대로 8칸 옮겼더니 화면이 0px 움직였다 → 맞추기가 잘못 배워 +9cm·-15cm 로 튐, 12.7초)
        어떻게: 이번에 가는 쪽이 지난번보다 작아지는(되돌아가는) 축이 있으면,
                그 축만 목표보다 조금 더(BACKLASH_*) 지나갔다가 다시 목표로 올라온다.
                어디서 왔는지 모르면(맞추기 처음) 두 축 모두 그렇게 한다.
                → 화면을 찍는 자세는 늘 같은 쪽 톱니가 맞물린 상태가 된다"""
        shift = (float(shift[0]), float(shift[1]))
        if cfg.BACKLASH_APPROACH:
            last = self._look_from
            back_base = last is None or shift[0] < last[0] - 1e-6     # 몸통이 되돌아가는지
            back_reach = last is None or shift[1] < last[1] - 1e-6    # 뻗기가 되돌아가는지
            if back_base or back_reach:
                pre_base = shift[0] - cfg.BACKLASH_BASE if back_base else shift[0]
                pre_reach = shift[1] - cfg.BACKLASH_REACH_M if back_reach else shift[1]
                # 너무 멀리 가지 않게 맞추기와 같은 한계 안으로
                pre_base = max(-cfg.MAX_BASE_CORRECTION, min(cfg.MAX_BASE_CORRECTION, pre_base))
                pre_reach = max(-cfg.MAX_REACH_CORRECTION, min(cfg.MAX_REACH_CORRECTION, pre_reach))
                print("[arm] 유격 대책: 조금 더 지나갔다가 같은 쪽에서 다가갑니다")
                self.go_shifted(f"above_{target}", (pre_base, pre_reach), target, speed,
                                precise=False, tolerance=cfg.LOOK_TOLERANCE_DEG)
        self.go_shifted(f"above_{target}", shift, target, speed, precise=False, tolerance=tolerance)
        self._look_from = shift

    def center_on(self, target, start=NO_SHIFT):
        """above_<target> 에서 카메라로 target 을 보며, 목표 화면 위치에 오도록 팔을 옮긴다.

        start: 지금 팔이 와 있는 '옮김' (둘러보다가 찾은 자리에서 시작할 때)
        돌려주는 값: 맞춘 '옮김' (몸통, 뻗기). 못 찾거나 끝내 못 맞추면 None.
        이 함수가 끝나면 팔은 맞춘 위치(또는 마지막으로 옮긴 위치)에 있다.
        """
        setting = load_camera_setting(target)
        if self.eye is None or setting is None:
            print(f"[arm] '{target}' 카메라 보정값이 없습니다 (teach_camera.py {target})")
            return None
        tx, ty = setting["target"]
        # J: 몸통 1, 뻗기 1m 를 옮기면 화면에서 움직이는 픽셀 [[a, b], [c, d]]
        J = np.array(setting["jacobian"], dtype=float)
        J_saved = J.copy()
        det_sign = np.sign(np.linalg.det(J))
        if abs(np.linalg.det(J)) < 1e-9:
            print("[arm] 경고: 카메라 보정 비율이 잘못됐습니다. teach_camera.py 를 다시 하세요")
            return None
        # 몸통(원시값)과 뻗기(m)는 크기 단위가 많이 달라서, 비율을 고칠 때는 비슷한 크기로 맞춰 계산한다
        scale = np.array([100.0, 0.04])          # 몸통 100 ≈ 뻗기 4cm 를 같은 '1' 로 본다
        # 기준 비율: teach_camera 로 잰 값 (없으면 지금 저장된 값). 맞추다 고친 비율이 이것과 너무 다르면 쓰지도 저장하지도 않는다
        # (2026-11-10 밤: 빨라진 팔이 멈출 때 흔들린 화면으로 고쳐져 몸통 비율이 2.7배, 위아래가 48배로 망가져 저장됐다
        #  → 맞추기가 엉뚱한 방향으로 가서 6번 → 12번으로 늘었다)
        J_ref = np.array(setting.get("jacobian_ref", setting["jacobian"]), dtype=float)

        def change_from_ref(M):
            """기준 비율과 얼마나 다른지 (0 = 같음, 1 = 기준만큼 다름). 단위를 맞춘 행렬로 잰다"""
            return float(np.linalg.norm((M - J_ref) * scale) / np.linalg.norm(J_ref * scale))

        shift = np.array(start, dtype=float)
        gain = cfg.CENTER_GAIN
        prev_seen = prev_err = None
        prev_move = None
        prev_edge = False
        stuck = 0                                   # 한계에 걸린 채 오차가 줄지 않은 횟수
        best = None                                 # 가장 가까웠던 (오차 크기, 옮김)
        self.center_best = None                     # 못 맞췄을 때 다시 시작할 '가장 가까웠던 자리' (locate_basket 이 씀)
        # 맞추기를 끝낸 순간 남은 화면 오차와 그때 쓴 비율 (대기 자세 기록 보정용, #126). 끝내지 못하면 None
        self.center_last_err = None
        self.center_last_J = None
        # 바구니를 한 번 '상자'로 찾으면 이 맞추기가 끝날 때까지 상자 기준만 쓴다
        # (2026-11-10 실기: 중간에 '공 가운데'로 바뀌면 목표가 50~100px 달라져 왔다 갔다 하거나 22~29px 에서 멈췄다)
        box_locked = False
        prev_how = None
        for step in range(1, cfg.CENTER_MAX_STEPS_IMPROVING + 1):
            seen = self.eye.find(target, settle=cfg.CENTER_SETTLE_SEC, only_box=box_locked)   # 흔들림이 가라앉은 화면으로 잰다
            if seen is None and box_locked:
                for _ in range(cfg.CENTER_BOX_RETRIES):           # 상자가 안 보인 사진은 버리고 다시 찍는다
                    seen = self.eye.find(target, settle=0.0, only_box=True)
                    if seen is not None:
                        break
                if seen is None:
                    print("[arm] 상자가 잠깐 안 보여 이번만 바구니 안 공 기준으로 봅니다")
                    seen = self.eye.find(target, settle=0.0)
            if seen is None:
                print(f"[arm] 카메라에 {target} 이(가) 안 보입니다")
                return None
            how_now = getattr(self.eye, "last_found_by", None)
            if target == cfg.BASKET_TARGET and how_now == "box":
                box_locked = True
            same_basis = prev_how is None or how_now == prev_how   # 지난번과 같은 기준(상자/공)으로 쟀는지
            prev_how = how_now
            seen = np.array(seen, dtype=float)
            err = seen - np.array([tx, ty])            # 목표에서 벗어난 픽셀
            # 나아지지 않으면 멈추기 (2026-11-16 실험): 가장 가까웠던 자리보다 별로 안 가까워졌는지 미리 본다
            no_gain = (best is not None and best[0] <= cfg.CENTER_ACCEPT_PX
                       and np.abs(err).max() > best[0] - cfg.CENTER_NO_GAIN_PX)
            if best is None or np.abs(err).max() < best[0]:
                best = (float(np.abs(err).max()), shift.copy())
                self.center_best = (float(shift[0]), float(shift[1]))
            # ① 화면 끝에 걸쳐 보이는지 (그러면 보이는 부분의 가운데만 재져서 위치가 틀리다)
            w, h = cfg.FRAME_SIZE
            m = cfg.CENTER_EDGE_PX
            at_edge = seen[0] < m or seen[0] > w - m or seen[1] < m or seen[1] > h - m
            # ①-2 상자 네모가 화면 가장자리에 붙어 있는지 (= 화면 밖으로 잘림, 2026-11-17 실험)
            #   가운데 점은 끝에서 멀어도(예: y=92) 상자가 잘려 있으면 잰 위치가 틀리다
            #   → 그 사진으로는 비율(J)을 고치지 않는다. 오차가 클 때는 절반만 옮긴다
            #   (목표 가까이에서는 상자가 커서 원래 끝에 닿을 수도 있으니 절반 옮기기는 하지 않는다)
            clipped = target == cfg.BASKET_TARGET and bool(getattr(self.eye, "last_touch_edge", False))
            how = {"box": " [상자 가운데]", "ball": " [공 가운데]"}.get(getattr(self.eye, "last_found_by", None), "")
            print(f"[arm] 맞추기 {step}: {target} 화면 위치 ({seen[0]:.0f}, {seen[1]:.0f}){how}, "
                  f"벗어남 ({err[0]:+.0f}, {err[1]:+.0f}){'  [화면 끝]' if at_edge else ''}"
                  f"{'  [상자 잘림]' if clipped and not at_edge else ''}")
            untrusted = at_edge or clipped              # 이번 사진으로 잰 위치를 비율 고치기에 믿을 수 없음

            improving = False
            # 기준(상자/공)이 바뀐 사진은 지난번과 비교할 수 없으므로 비율 고치기·이동량 조절을 건너뛴다
            if prev_move is not None and same_basis:
                # 방금 옮긴 만큼 화면이 실제로 얼마나 움직였는지 보고 비율(J)을 고친다 (Broyden 방법)
                # → 보정값이 틀려도 왔다 갔다 하지 않고 금방 맞는다 (2026-11-09: 몸통 비율이 2배 틀려 189초 걸림)
                # 화면 끝에서 잰 위치는 틀리므로, 그 위치가 낀 이동으로는 비율을 고치지 않는다
                moved_px = seen - prev_seen
                dq = prev_move / scale                     # 비슷한 크기로 맞춘 이동량
                if np.linalg.norm(dq) > 0.2 and not untrusted and not prev_edge:   # 너무 작게 움직였으면 잡음이 커서 쓰지 않는다
                    Js = J * scale                         # 같은 단위로 맞춘 비율
                    Js_new = Js + np.outer(moved_px - Js @ dq, dq) / (dq @ dq)
                    J_new = Js_new / scale
                    # 방향이 뒤집히거나 거의 0 이 되거나, 기준 비율과 너무 다른 이상한 값이면 버린다
                    if abs(np.linalg.det(J_new)) > 1e-9 and np.sign(np.linalg.det(J_new)) == det_sign \
                            and change_from_ref(J_new) <= cfg.CENTER_J_MAX_CHANGE_USE:
                        J = J_new
                now, before = np.linalg.norm(err), np.linalg.norm(prev_err)
                improving = now < cfg.CENTER_IMPROVING_RATIO * before
                passed = float(np.dot(err, prev_err)) < 0    # 목표를 지나쳐 반대쪽으로 넘어갔는지
                if passed or now > before:
                    # 지나쳤거나 오차가 커졌으면 다음에는 덜 옮긴다
                    gain = max(cfg.CENTER_GAIN_MIN, gain * 0.5)
                elif not at_edge and not prev_edge:
                    # ② 같은 쪽에서 다가가는 중이면 줄였던 이동량을 다시 늘린다
                    #    (예전에는 0.3 으로 줄어든 채 한 번에 8px 씩만 다가가다 6번이 끝났다 — 2026-11-10)
                    gain = min(cfg.CENTER_GAIN, gain * cfg.CENTER_GAIN_UP)

            # 첫 화면에서 이미 충분히 가까우면(CENTER_ACCEPT_PX 안) 더 맞추지 않고 바로 넘어간다
            # (B 제안 #46. 화면 끝에 걸친 경우는 위치가 틀릴 수 있어 넘어가지 않는다)
            # 이번 사진이 쓸 만큼 가까운지 (화면 끝·잘린 상자 사진은 위치가 틀려서 제외)
            close_enough = not untrusted and np.abs(err).max() <= cfg.CENTER_ACCEPT_PX
            if step == 1 and not at_edge and np.abs(err).max() <= cfg.CENTER_ACCEPT_PX:
                print(f"[arm] 첫 화면에서 이미 가깝습니다 (오차 {np.abs(err).max():.0f}px ≤ {cfg.CENTER_ACCEPT_PX}px) → 바로 씁니다")
                self.center_last_err, self.center_last_J = err.copy(), J.copy()   # 기록 보정용 (#126)
                return float(shift[0]), float(shift[1])

            # 이미 쓸 만한 자리(CENTER_ACCEPT_PX 안)를 찾았는데 이번에 더 가까워지지 않았으면 그 자리를 쓴다
            # (22:29 실기: 오차 30px 에서 4번 더 맞췄지만 화면이 그대로였다 — 약 4초 낭비)
            if cfg.CENTER_STOP_NO_GAIN and no_gain and not at_edge \
                    and not (abs(err[0]) <= cfg.CENTER_TOLERANCE_PX and abs(err[1]) <= cfg.CENTER_TOLERANCE_PX):
                print(f"[arm] 더 가까워지지 않아 맞추기를 끝냅니다 (이번 {np.abs(err).max():.0f}px, "
                      f"가장 가까웠던 {best[0]:.0f}px)")
                break

            within_tol = abs(err[0]) <= cfg.CENTER_TOLERANCE_PX and abs(err[1]) <= cfg.CENTER_TOLERANCE_PX
            # 2026-11-17 실험 (연주 요청): 첫 화면에서 CENTER_ACCEPT_PX 안이면 그대로 넣으니,
            #   2번째 사진부터도 그 안이면 똑같이 끝낸다 (16:55 실기: 33px 인데 한 번 더 맞춰 약 1.5초)
            accept_now = cfg.CENTER_ACCEPT_ANY_STEP and close_enough and not within_tol
            if accept_now:
                print(f"[arm] 오차 {np.abs(err).max():.0f}px ≤ {cfg.CENTER_ACCEPT_PX}px → 여기서 맞추기를 끝냅니다")
            if within_tol or accept_now:
                # 맞춘 비율을 저장해 두면 다음번에는 처음부터 정확하다. 단, 기준 비율과 많이 다르면 저장하지 않는다
                if not np.allclose(J, J_saved):
                    diff = change_from_ref(J)
                    if diff <= cfg.CENTER_J_MAX_CHANGE_SAVE:
                        setting["jacobian"] = J.tolist()
                        save_camera_setting(target, setting)
                        print(f"[arm] 보정 비율을 실제 움직임에 맞춰 고쳐 저장했습니다: {np.round(J, 2).tolist()} "
                              f"(기준과 차이 {diff:.0%})")
                    else:
                        print(f"[arm] 고친 보정 비율이 기준과 {diff:.0%} 달라서 저장하지 않습니다 (흔들린 화면 때문일 수 있음)")
                self.center_last_err, self.center_last_J = err.copy(), J.copy()   # 기록 보정용 (#126)
                return float(shift[0]), float(shift[1])

            # ③ 기본 횟수(CENTER_MAX_STEPS)를 다 썼으면, 오차가 줄어드는 중일 때만 더 맞춘다
            #    (예전에는 거의 다 와 가는데도 6번에서 버리고 처음부터 다시 둘러봐 13초쯤 더 걸렸다 — 2026-11-10)
            if step >= cfg.CENTER_MAX_STEPS:
                if not improving or step >= cfg.CENTER_MAX_STEPS_IMPROVING:
                    break
                print(f"[arm] 오차가 줄어드는 중이라 계속 맞춥니다 ({step + 1}/{cfg.CENTER_MAX_STEPS_IMPROVING})")

            # 화면 오차를 없애는 (몸통, 뻗기) 변화량: J · 변화량 = -오차 를 푼다
            # ① 화면 끝에 걸쳐 있으면 절반만 옮겨 일단 화면 안쪽으로 데려온다
            far = np.abs(err).max() > cfg.CENTER_ACCEPT_PX
            step_gain = min(gain, cfg.CENTER_EDGE_GAIN) if (at_edge or (clipped and far)) else gain
            move = np.linalg.solve(J, -err) * step_gain
            # 최소 이동량 (2026-11-16 실험): 몸통을 고칠 양이 너무 작으면 모터가 거의 안 움직여 화면이 그대로다
            #   → 좌우 오차가 아직 남았으면 CENTER_MIN_BASE_STEP 만큼은 움직인다
            if abs(err[0]) > cfg.CENTER_TOLERANCE_PX and 0 < abs(move[0]) < cfg.CENTER_MIN_BASE_STEP:
                move[0] = np.sign(move[0]) * cfg.CENTER_MIN_BASE_STEP
            new_shift = shift + move
            # 너무 멀리 가지 않게 제한 (잘못 인식해도 엉뚱한 곳으로 안 가게)
            wanted = new_shift.copy()
            new_shift[0] = max(-cfg.MAX_BASE_CORRECTION, min(cfg.MAX_BASE_CORRECTION, new_shift[0]))
            new_shift[1] = max(-cfg.MAX_REACH_CORRECTION, min(cfg.MAX_REACH_CORRECTION, new_shift[1]))
            # 한계에 걸려 더 못 가고, 지난번보다 오차도 별로 안 줄었으면 → 몇 번 뒤 포기 (같은 자리 반복 방지)
            at_limit = not np.allclose(wanted, new_shift)
            if at_limit and prev_err is not None and np.linalg.norm(err) > 0.8 * np.linalg.norm(prev_err):
                stuck += 1
                if stuck >= cfg.CENTER_STUCK_LIMIT:
                    print(f"[arm] 팔이 닿는 한계라 더 맞출 수 없습니다 (몸통 {new_shift[0]:+.0f}, 뻗기 {new_shift[1] * 100:+.1f}cm)")
                    return None
            else:
                stuck = 0
            prev_move, prev_seen, prev_err, prev_edge = new_shift - shift, seen, err, untrusted
            shift = new_shift
            # 카메라로 볼 자리라 0.5° 안까지 기다린다 (처짐 보정은 하지 않음 — 카메라가 직접 맞추므로)
            # 되돌아가는 축이 있으면 유격 대책으로 조금 더 지나갔다가 같은 쪽에서 다가간다 (_go_look)
            self._go_look(target, (shift[0], shift[1]), tolerance=cfg.PRECISE_TOLERANCE_DEG)

        # 정해진 횟수 안에 못 들어왔어도, 가장 가까웠던 자리가 충분히 가까우면 그 자리를 쓴다
        # (예전에는 ±25px 에서 버렸다가 처음부터 다시 둘러봐서 1분 넘게 걸렸다 — 2026-11-09)
        if best is not None and best[0] <= cfg.CENTER_ACCEPT_PX:
            print(f"[arm] 가장 가까웠던 자리(오차 {best[0]:.0f}px)를 씁니다")
            self._go_look(target, (best[1][0], best[1][1]), tolerance=cfg.PRECISE_TOLERANCE_DEG)
            return float(best[1][0]), float(best[1][1])
        print(f"[arm] 맞추기를 끝냈지만 목표에 못 들어왔습니다 (가장 가까웠던 오차 {best[0]:.0f}px)")
        return None

    def guess_basket_base(self, car_x):
        """자동차 앞쪽 끝 x(화면 픽셀) → 바구니가 있을 몸통 값 가늠.
        지난 기록 (x, 찾은 몸통) 들을 직선으로 맞춰서 계산한다. 쓸 수 없으면 None (이유를 기록에 남김)."""
        if car_x is None or not cfg.BASKET_HINT_FROM_CAR:
            return None
        points = (load_camera_setting(cfg.BASKET_TARGET) or {}).get("hint_points") or []
        points = [p for p in points if p[0] is not None]   # 앞쪽 끝을 못 잰 기록은 뺀다
        if len(points) < cfg.BASKET_HINT_MIN_POINTS:
            print(f"[arm] 자동차 위치 가늠: 기록이 아직 {len(points)}개라 쓰지 않습니다 "
                  f"({cfg.BASKET_HINT_MIN_POINTS}개부터)")
            return None
        xs = np.array([p[0] for p in points], dtype=float)
        bases = np.array([p[1] for p in points], dtype=float)
        if xs.max() - xs.min() < cfg.BASKET_HINT_MIN_SPREAD_PX:
            # 자동차가 늘 비슷한 곳에 섰다 → 기울기를 알 수 없음. 이때는 '지난번 자리'와 거의 같으니 그쪽을 쓴다
            print(f"[arm] 자동차 위치 가늠: 기록의 x 가 {xs.min():.0f}~{xs.max():.0f}px 로 비슷해서 쓰지 않습니다")
            return None
        slope, intercept = np.polyfit(xs, bases, 1)     # 몸통 = 기울기 × x + 절편 (가장 잘 맞는 직선)
        return float(slope * car_x + intercept)

    def ready_basket_start(self, ready_xy, median_start=None):
        """대기 자세 화면의 바구니 자리 (x, y) → 첫 자리 (몸통, 뻗기, 기록 수). 쓸 수 없으면 None.

        기록(ready_points: [x, y, 몸통, 뻗기])이 READY_FIT_MIN_POINTS 개 이상이면
        몸통 = a·x + b·y + c, 뻗기 = d·x + e·y + f 를 가장 잘 맞는 직선 식으로 구해 계산한다 (최소제곱).
        계산값이 가운데값에서 READY_FIT_MAX_JUMP 넘게 벗어나면(식이 이상함) 쓰지 않는다."""
        if ready_xy is None:
            return None
        setting = load_camera_setting(cfg.BASKET_TARGET) or {}
        pts = (setting.get("ready_points") or [])[-cfg.READY_POINTS_MAX:]
        if len(pts) < cfg.READY_FIT_MIN_POINTS:
            print(f"[arm] 대기 자세 바구니 기록이 아직 {len(pts)}개라 계산을 안 씁니다 ({cfg.READY_FIT_MIN_POINTS}개부터)")
            return None
        A = np.array([[p[0], p[1], 1.0] for p in pts])
        base_coef = np.linalg.lstsq(A, np.array([p[2] for p in pts]), rcond=None)[0]
        reach_coef = np.linalg.lstsq(A, np.array([p[3] for p in pts]), rcond=None)[0]
        x = np.array([ready_xy[0], ready_xy[1], 1.0])
        base = float(x @ base_coef)
        reach = float(x @ reach_coef)
        if median_start is not None and abs(base - median_start[0]) > cfg.READY_FIT_MAX_JUMP:
            print(f"[arm] 대기 자세로 계산한 몸통 {base:+.0f} 이 가운데값 {median_start[0]:+.0f} 과 너무 달라 안 씁니다")
            return None
        base = max(-cfg.MAX_BASE_CORRECTION, min(cfg.MAX_BASE_CORRECTION, base))
        reach = max(-cfg.MAX_REACH_CORRECTION, min(cfg.MAX_REACH_CORRECTION, reach))
        return base, reach, len(pts)

    def median_basket_start(self):
        """최근 바구니를 찾은 자리들의 가운데값 (몸통, 뻗기, 기록 수). 기록이 모자라면 None.

        왜 (2026-11-17 16:55 실기): 정지선 310 으로 자동차가 처음 앞쪽 끝 190px 에 섰는데,
        기록이 거의 x 23~93px 에 몰려 있어서 '자동차 위치 → 몸통' 직선이 범위 밖으로 튀었다 (+69, 실제 -19 → 88칸 빗나감).
        Pi 기록 20개로 재 보면 직선 가늠과 가운데값의 평균 오차가 거의 같다(약 29칸). 가운데값은 튀지 않는다."""
        setting = load_camera_setting(cfg.BASKET_TARGET) or {}
        points = (setting.get("hint_points") or [])[-cfg.BASKET_START_MEDIAN_POINTS:]
        if len(points) < cfg.BASKET_HINT_MIN_POINTS:
            return None
        base = statistics.median(p[1] for p in points)
        # 뻗기도 기록돼 있으면(세 번째 값) 가운데값, 없으면 지난번 뻗기
        reaches = [p[2] for p in points if len(p) > 2]
        last = setting.get("last_shift")
        if len(reaches) >= cfg.BASKET_HINT_MIN_POINTS:
            reach = statistics.median(reaches)
        else:
            reach = float(last[1]) if last is not None else 0.0
        return float(base), float(reach), len(points)

    def _hint_spots(self, hint, last):
        """가늠한 몸통 값(hint) 둘레를 가까운 순서로 둘러볼 자리 목록.
        뻗기는 지난번 뻗기 줄부터 보고, 그다음 BASKET_SEARCH_REACH 의 나머지 줄."""
        last_reach = float(last[1]) if last is not None else 0.0
        reaches = [last_reach] + [r for r in cfg.BASKET_SEARCH_REACH if abs(r - last_reach) > 1e-6]
        edge = max(abs(b) for b in cfg.BASKET_SEARCH_BASE)    # 둘러보기는 예전과 같은 범위(±300) 안에서만
        spots = []
        for reach in reaches:
            for step in cfg.BASKET_HINT_NEAR_STEPS:
                base = hint + step
                if step == 0:
                    base = max(-cfg.MAX_BASE_CORRECTION, min(cfg.MAX_BASE_CORRECTION, base))   # 첫 자리는 가늠값 그대로
                elif abs(base) > edge:
                    continue
                spots.append((round(base), reach))
        return spots

    def locate_basket(self, car_x=None, ready_xy=None):
        """빈 손으로 바구니 위에 가서 카메라로 바구니 위치를 맞춘다.

        car_x: 자동차가 멈춘 뒤 대기 자세 사진에서 잰 자동차 앞쪽 끝 x (없으면 None).
               기록이 충분하면 이 값으로 바구니 자리를 가늠해 그 자리부터, 가까운 순서로 둘러본다.
        ready_xy: 자동차가 멈춘 뒤 대기 자세 화면에서 잰 바구니 상자 가운데 (x, y) (eye.basket_at_ready, 없으면 None).
               기록(ready_points)이 충분하면 이 값으로 첫 자리를 계산한다 (READY_BASKET_START).
        못 찾으면: 주변 몇 군데를 옮겨 가며 보고 → 잠깐 기다렸다 한 번 더 →
                   그래도 없으면 티칭한 위치(NO_SHIFT)를 쓴다 (BASKET_FALLBACK_TAUGHT).
        돌려주는 값: 바구니 '옮김' (몸통, 뻗기). 마지막 수단을 끈 상태에서 못 찾으면 None.
        카메라가 없으면 티칭 위치 그대로(NO_SHIFT).
        """
        target = cfg.BASKET_TARGET
        if self.eye is None:
            self.go_pose(f"above_{target}", precise=False)
            print("[arm] 카메라 없이 티칭한 바구니 위치를 씁니다")
            return NO_SHIFT

        last = (load_camera_setting(target) or {}).get("last_shift")
        start = self.median_basket_start() if cfg.BASKET_START_MEDIAN else None
        hint = None if start is not None else self.guess_basket_base(car_x)
        # 대기 자세 화면에서 본 바구니 자리로 계산할 수 있으면 그것부터 (2026-11-17 실험, READY_BASKET_START)
        ready_start = self.ready_basket_start(ready_xy, start) if cfg.READY_BASKET_START else None
        if ready_start is not None:
            spots = self._hint_spots(ready_start[0], ready_start)
            first_note = (f"대기 자세 화면의 바구니 자리 ({ready_xy[0]:.0f}, {ready_xy[1]:.0f})px 로 계산한 자리"
                          f"(기록 {ready_start[2]}개)부터 봅니다")
        elif start is not None:
            # 둘러볼 자리: 최근 바구니 자리들의 가운데값 → 그 둘레를 가까운 순서로 (2026-11-17 실험)
            spots = self._hint_spots(start[0], start)
            first_note = f"최근 바구니 자리 가운데값(기록 {start[2]}개)부터 봅니다"
        elif hint is not None:
            # 둘러볼 자리: 자동차 위치로 가늠한 자리 → 그 둘레를 가까운 순서로
            spots = self._hint_spots(hint, last)
            first_note = f"자동차 위치(앞쪽 끝 x {car_x:.0f}px)로 가늠한 바구니 자리부터 봅니다"
        else:
            # 둘러볼 자리: ① 지난번에 바구니를 찾은 자리 (자동차는 보통 비슷한 곳에 선다 → 둘러보기 시간 절약)
            #              ② 뻗기 줄마다 몸통을 오른쪽 끝 → 왼쪽 끝으로 (자동차가 오른쪽에서 들어온다)
            spots = [(base, reach) for reach in cfg.BASKET_SEARCH_REACH for base in cfg.BASKET_SEARCH_BASE]
            if last is not None:
                spots.insert(0, (float(last[0]), float(last[1])))
            first_note = "지난번 바구니 자리부터 봅니다" if last is not None else None
        # 지난 상차 때 모아 둔 맞추기 사진을 비운다 (색 투표에 다시 쓰므로 이번 자동차 사진만 남게)
        if hasattr(self.eye, "reset_basket_frames"):
            self.eye.reset_basket_frames()
        # 그리퍼를 열면서 첫 자리로 간다 (티칭 때와 같이 집게를 연 모습으로 본다)
        self.bot.gripper(cfg.GRIPPER_OPEN, speed=cfg.GRIPPER_SPEED)
        for round_no in range(1, cfg.BASKET_SEARCH_ROUNDS + 1):
            for i, offset in enumerate(spots):
                if i == 0 and first_note is not None:
                    print(f"[arm] {first_note}: 몸통 {offset[0]:+.0f}, 뻗기 {offset[1] * 100:+.1f}cm")
                elif offset != NO_SHIFT:
                    print(f"[arm] 바구니 둘러보기: 몸통 {offset[0]:+.0f}, 뻗기 {offset[1] * 100:+.0f}cm")
                if i == 0:
                    # 첫 자리(가늠한 자리·지난번 자리)는 거의 늘 바구니가 보인다 → 처음부터 유격 대책으로 다가간다
                    self._look_from = None                 # 대기 자세에서 와서 어느 쪽에서 왔는지 모름
                    self._go_look(target, offset, tolerance=cfg.LOOK_TOLERANCE_DEG)
                else:
                    # 둘러보기 자리는 못 찾을 때가 많아 그냥 간다 (찾으면 아래에서 같은 쪽으로 다시 다가감)
                    self.go_shifted(f"above_{target}", offset, target, precise=False,
                                    tolerance=cfg.LOOK_TOLERANCE_DEG)
                    self._look_from = None
                if self.eye.find(target) is None:
                    continue
                if i != 0:
                    # 둘러보다 찾았다 → 맞추기의 첫 사진을 같은 쪽에서 다가간 자세로 찍도록 한 번 더 다가간다
                    self._go_look(target, offset, tolerance=cfg.LOOK_TOLERANCE_DEG)
                # 보이는 자리에서부터 가운데 맞추기
                shift = self.center_on(target, start=offset)
                if shift is None and self.center_best is not None:
                    # ③ 못 맞췄어도 바구니는 보였다 → 처음부터 둘러보지 말고 가장 가까웠던 자리에서 한 번 더 맞춘다
                    retry = self.center_best
                    print(f"[arm] 가장 가까웠던 자리(몸통 {retry[0]:+.0f}, 뻗기 {retry[1] * 100:+.1f}cm)에서 다시 맞춥니다")
                    self._go_look(target, retry, tolerance=cfg.LOOK_TOLERANCE_DEG)
                    shift = self.center_on(target, start=retry)
                if shift is not None:
                    self._remember_basket(shift, car_x, ready_xy)
                    return shift
            if round_no < cfg.BASKET_SEARCH_ROUNDS:
                print(f"[arm] 바구니가 안 보입니다. {cfg.BASKET_SEARCH_WAIT_SEC}초 기다렸다 다시 봅니다")
                self.go_pose(f"above_{target}")
                self._look_from = None
                time.sleep(cfg.BASKET_SEARCH_WAIT_SEC)

        if cfg.BASKET_FALLBACK_TAUGHT:
            print("[arm] 경고: 바구니를 끝내 못 찾았습니다. 티칭한 바구니 위치에 넣어 봅니다")
            self.go_pose(f"above_{target}", precise=False)
            return NO_SHIFT
        return None

    def _remember_basket(self, shift, car_x=None, ready_xy=None):
        """찾은 바구니 '옮김'을 저장해 두고 다음번에 그 자리부터 본다.
        - hint_points: (자동차 앞쪽 끝 x, 몸통, 뻗기). 앞쪽 끝을 못 쟀으면 x 는 None 으로 넣는다
          (가운데값 첫 자리는 몸통·뻗기만 쓰므로 계속 쌓여야 한다. 2026-11-17: 새 화면에서 앞쪽 끝이 그리퍼 네모에 가려
           못 재는 판이 생겨, 그동안 기록이 안 쌓였다)
        - ready_points: (대기 자세 화면의 바구니 x, y, 몸통, 뻗기). ready_xy 가 있을 때만 (READY_BASKET_START)"""
        setting = load_camera_setting(cfg.BASKET_TARGET)
        if setting is not None:
            setting["last_shift"] = [float(shift[0]), float(shift[1])]
            points = setting.get("hint_points") or []
            points.append([None if car_x is None else float(car_x), float(shift[0]), float(shift[1])])
            setting["hint_points"] = points[-cfg.BASKET_HINT_MAX_POINTS:]
            x_txt = "못 잼" if car_x is None else f"{car_x:.0f}px"
            print(f"[arm] 바구니 자리 기록: 앞쪽 끝 x {x_txt} → 몸통 {shift[0]:+.0f} (기록 {len(setting['hint_points'])}개)")
            if ready_xy is not None:
                rp = setting.get("ready_points") or []
                # 기록 보정 (#126, 태연님 제안): 맞추기는 오차가 CENTER_ACCEPT_PX(60px ≈ 뻗기 2cm) 안이면 끝내므로,
                #   그 팔 자리를 그대로 '정답'으로 쓰면 기록에 최대 2cm 오차가 섞인다 (#125 예측 오차 평균 1.7cm 와 같은 크기)
                #   → 남은 오차를 비율로 되돌려 '바구니가 정확히 가운데 오는 자리'를 기록한다 (팔이 넣는 자리는 그대로)
                fixed = np.array(shift, dtype=float)
                err = getattr(self, "center_last_err", None)
                J = getattr(self, "center_last_J", None)
                if cfg.READY_RECORD_FIX and err is not None and J is not None:
                    fix = np.linalg.solve(J, -err)                 # 남은 오차를 없애는 만큼 (맞추기와 같은 식)
                    if abs(fix[0]) <= cfg.READY_FIX_MAX_BASE and abs(fix[1]) <= cfg.READY_FIX_MAX_REACH_M:
                        fixed = fixed + fix
                        print(f"[arm] 기록 보정: 남은 오차 ({err[0]:+.0f}, {err[1]:+.0f})px → "
                              f"몸통 {fix[0]:+.0f}, 뻗기 {fix[1] * 100:+.1f}cm 더해 저장")
                    else:
                        print(f"[arm] 기록 보정 안 함: 고칠 양이 너무 큼 (몸통 {fix[0]:+.0f}, 뻗기 {fix[1] * 100:+.1f}cm)")
                rp.append([float(ready_xy[0]), float(ready_xy[1]), float(fixed[0]), float(fixed[1])])
                setting["ready_points"] = rp[-cfg.READY_POINTS_MAX:]
                print(f"[arm] 대기 자세 바구니 기록: 화면 ({ready_xy[0]:.0f}, {ready_xy[1]:.0f})px → "
                      f"몸통 {fixed[0]:+.0f}, 뻗기 {fixed[1] * 100:+.1f}cm (기록 {len(setting['ready_points'])}개)")
            save_camera_setting(cfg.BASKET_TARGET, setting)

    # ── 1.4 공 집기·넣기 ─────────────────────────────────────────────
    def grip(self, percent, speed=cfg.GRIPPER_SPEED):
        """그리퍼를 percent(0 닫힘 ~ 100 열림)로 움직이고 멈출 때까지 기다린다"""
        t0 = time.time()
        self.bot.gripper(percent, speed=speed)
        self._wait_gripper(self.bot._goals.get(6))      # 공을 쥐면 끝까지 못 가므로 멈추면 끝
        time.sleep(cfg.GRIP_WAIT_SEC)
        # 몇 %에서 멈췄는지 남긴다: 공을 쥐었을 때의 % 를 알면 집기 전에 덜 열어 닫는 시간을 더 줄일 수 있다
        print(f"[arm]   ⏱ 그리퍼 {percent}% 로: {time.time() - t0:.1f}초 (멈춘 곳 {self.bot.gripper_percent()}%)")

    def _wait_gripper(self, goal, timeout=3.0):
        """그리퍼(6번)만 읽으며 기다린다 (2026-11-16 그리퍼 시간 줄이기).
        예전에는 관절 6개를 다 읽는 wait_until_settled 로 기다려 한 번 읽는 데 오래 걸리고,
        공을 쥐어 2눈금씩 떨리면 '멈춤' 판정이 계속 처음부터 다시 시작돼 닫기가 약 1.2초 걸렸다.
        목표 GRIP_DONE_TICKS 안에 오거나, GRIP_STILL_SEC 동안 GRIP_STILL_TICKS 보다 덜 움직이면 끝."""
        start = time.time()
        last_pos, last_move = None, time.time()
        while time.time() - start < timeout:
            pos = self.bot.driver.get_position(6)
            if pos is not None:
                if goal is not None and abs(pos - goal) <= cfg.GRIP_DONE_TICKS:
                    return
                if last_pos is None or abs(pos - last_pos) > cfg.GRIP_STILL_TICKS:
                    last_pos, last_move = pos, time.time()       # 아직 움직이는 중
                elif time.time() - start > 0.15 and time.time() - last_move >= cfg.GRIP_STILL_SEC:
                    return                                       # 공에 막혀 멈춤 (출발 직후 0.15초는 판정 안 함)
            time.sleep(0.02)
        print(f"[arm] 경고: 그리퍼가 {timeout}초 안에 멈추지 않았습니다")

    def release_ball(self):
        """바구니에서 공 놓기: 그리퍼를 열기 시작하고 GRIP_RELEASE_WAIT_SEC 만 기다린다.
        다 열릴 때까지 기다리지 않는다 (올라오는 동안 그리퍼는 계속 열린다 — 팔 이동은 그리퍼를 건드리지 않음)."""
        self.bot.gripper(cfg.GRIPPER_OPEN, speed=cfg.GRIPPER_RELEASE_SPEED)
        time.sleep(cfg.GRIP_RELEASE_WAIT_SEC)
        # 몇 % 열렸을 때 올라오기 시작했는지 남긴다 (공을 들고 올라오면 기다림을 늘리는 기준)
        print(f"[arm]   ⏱ 공 놓기: {cfg.GRIP_RELEASE_WAIT_SEC}초 기다림, 그때 그리퍼 {self.bot.gripper_percent()}% "
              f"(목표 {cfg.GRIPPER_OPEN}%)")

    # ── A+4 모터 온도 감시 (기록·경고만) ─────────────────────────────
    def check_temps(self, when=""):
        """모터 6개 온도(℃)를 읽어 한 줄로 기록하고, TEMP_WARN_C 이상이면 경고한다.
        상차를 멈추지는 않는다. 돌려주는 값: 가장 높은 온도 (못 읽으면 None)"""
        if not cfg.TEMP_CHECK:
            return None
        temps = {}
        for sid in range(1, 7):
            try:
                temps[sid] = self.bot.driver.get_temperature(sid)
            except Exception:
                temps[sid] = None          # 한 모터를 못 읽어도 상차는 계속한다
        known = {sid: t for sid, t in temps.items() if t is not None}
        if not known:
            print(f"[온도] {when}: 읽지 못했습니다")
            return None
        hottest = max(known, key=known.get)
        text = " ".join(f"{sid}:{'?' if t is None else t}" for sid, t in temps.items())
        print(f"[온도] {when}: {text}℃  (가장 높음 {hottest}번 {known[hottest]}℃)")
        if known[hottest] >= cfg.TEMP_WARN_C:
            print(f"[온도] 경고: {hottest}번 모터가 {known[hottest]}℃ 입니다 (기준 {cfg.TEMP_WARN_C}℃). "
                  f"시험 중이면 잠시 쉬게 해 주세요")
        self.last["temp_max"] = known[hottest]
        return known[hottest]

    def gripper_load(self):
        """그리퍼 모터 부하 (0~1023, 여러 번 읽은 평균). 못 읽으면 None"""
        values = []
        for _ in range(cfg.GRIP_LOAD_SAMPLES):
            load = self.bot.driver.get_load(6)
            if load is not None:
                values.append(abs(load))
            time.sleep(0.05)
        return round(sum(values) / len(values)) if values else None

    def holding_ball(self, color=None, seen_before=None):
        """그리퍼에 공이 있는지 두 가지로 본다. 들어 올린 뒤에 부른다.
          1) 부하: 공을 쥐고 있으면 모터가 계속 밀어서 부하가 크다
          2) 카메라: 집기 전(seen_before)보다 그 색 공이 훨씬 크게 보이면 쥐고 올라온 것
        둘 중 하나라도 '쥠'이면 쥔 것으로 본다 (멀쩡히 쥔 공을 버리지 않게).
        둘 다 잴 수 없으면 쥔 것으로 본다 (바구니로 가 본다)."""
        if not cfg.GRIP_CHECK:
            return True
        load = self.gripper_load()
        by_load = None if load is None else load > cfg.GRIP_LOAD_MIN
        print(f"[arm] 그리퍼 부하 {load} (쥠 기준 {cfg.GRIP_LOAD_MIN} 초과) → "
              f"{'모름' if by_load is None else ('쥠' if by_load else '빈 손')}")
        self.last["grip_load"] = load
        self.last["grip_seen_before"] = seen_before
        if by_load:
            # 부하로 이미 '쥠'이면 카메라를 봐도 답이 같다 ('둘 중 하나라도 쥠') → 카메라 확인 건너뜀 (약 0.45초, #98)
            return True

        by_camera = None
        if seen_before is not None and seen_before < cfg.GRIP_SEEN_MIN_PX:
            # 집기 전에 받침대에 공이 안 보였다 → 카메라로는 비교할 수 없어 부하만 믿는다
            # (빈 받침대에서 헛잡았는데 컵·그리퍼의 색이 4110 으로 잡혀 '쥠'으로 본 적 있음 — 2026-11-10)
            print(f"[arm] 집기 전 {color} 공이 안 보였습니다 (넓이 {seen_before}) → 카메라 판단은 쓰지 않습니다")
        elif self.eye is not None and cfg.GRIP_CAMERA_CHECK and color is not None and seen_before is not None:
            seen_after = self.eye.ball_area(color)
            if seen_after is not None:
                need = max(seen_before * cfg.GRIP_SEEN_RATIO, cfg.GRIP_SEEN_MIN_PX)
                by_camera = seen_after >= need
                print(f"[arm] 카메라 {color} 공 넓이: 집기 전 {seen_before} → 들어 올린 뒤 {seen_after} "
                      f"(쥠 기준 {need:.0f} 이상) → {'쥠' if by_camera else '빈 손'}")
                self.last["grip_seen_after"] = seen_after
        self.last["grip_load"] = load
        self.last["grip_seen_before"] = seen_before

        if by_load is None and by_camera is None:
            return True
        return bool(by_load) or bool(by_camera)

    def load_ball(self, color, basket_shift=None):
        """1.4 공 한 번 싣기: 바구니 위치를 카메라로 찾고 → color 공을 집어 → 바구니에 넣는다.
        넣은 뒤에는 바구니 위에 머문다 (바로 들어갔는지 확인하도록). 대기 자세로는 check_loaded 가 보낸다.

        basket_shift: 이미 찾아 둔 바구니 '옮김'. 주면 바구니 찾기를 건너뛴다 (재시도할 때 시간 절약).
        돌려주는 값: (넣는 동작까지 했는지, 바구니 옮김)
            - 바구니를 못 찾으면 (False, None): 공을 집지 않는다
            - 공을 헛잡으면 (False, 바구니 옮김): 바구니에 가지 않고 바로 끝낸다
        바구니에 실제로 들어갔는지는 따로 확인한다 (load_with_retry 의 is_loaded).
        주의: 자동차가 완전히 멈춘 뒤(/car/stopped)에만 부른다 (1.9 에서 연결).
        """
        if color not in cfg.BALL_COLORS:
            raise ValueError(f"공 색은 {cfg.BALL_COLORS} 중 하나여야 합니다: {color}")
        # fast: 빈손 이동 / carry: 공을 든 이동 (너무 빠르면 공이 흔들려 떨어짐) / slow: 집고·놓는 정밀 동작
        fast, carry, slow = cfg.SPEED_NORMAL, cfg.SPEED_CARRY, cfg.SPEED_SLOW
        basket = cfg.BASKET_TARGET
        self.last = {}          # 이번 시도에서 잰 값만 남긴다

        # 1) 바구니 찾기: 공을 쥐기 전에 본다 (쥔 공이 카메라를 가리지 않게)
        if basket_shift is None:
            basket_shift = self.locate_basket()
            if basket_shift is None:
                print("[arm] 바구니를 찾지 못해 이번 시도는 공을 집지 않습니다")
                self.go_ready()
                return False, None

        # 2) 집기: 공 자리는 고정이라 티칭 위치 그대로
        #    공 위 → 그리퍼 열기 → (필요하면 카메라로 맞추기) → 내려가기 → 닫기 → 들어 올리기
        #    공 위로 가는 동안 그리퍼를 같이 연다 (따로 기다리지 않아 시간 절약)
        # 집기 전에는 GRIPPER_PICK_OPEN 만 연다 (2026-11-16 실험: 70% 에서 닫으면 1.1초 → 덜 열어 닫는 거리를 줄임)
        self.bot.gripper(cfg.GRIPPER_PICK_OPEN, speed=cfg.GRIPPER_SPEED)
        self.go_pose(f"above_{color}", fast, precise=False)
        # 집기 전 공 크기를 재 둔다 (들어 올린 뒤와 비교해 쥐었는지 본다)
        seen_before = None
        if self.eye is not None and cfg.GRIP_CHECK and cfg.GRIP_CAMERA_CHECK:
            seen_before = self.eye.ball_area(color)
        ball_shift = None
        if cfg.USE_CAMERA_FOR_BALLS:
            self._look_from = None                 # 공 위는 바구니와 다른 자세 → 어디서 왔는지 모름 (유격 대책)
            ball_shift = self.center_on(color)
        if ball_shift is None:
            ball_shift = NO_SHIFT
        self.go_shifted(color, ball_shift, color, slow, precise=True,       # 집는 자리: 정밀
                        sag=cfg.SAG_FIX_AT_PICK)
        self.grip(cfg.GRIPPER_CLOSE)
        # 공을 들고 들어 올리기: 거의 다 올라오면(LIFT_BLEND_TOLERANCE_DEG) 멈추지 않고 바구니 쪽으로 이어 간다 (#105)
        self.go_shifted(f"above_{color}", ball_shift, color, carry, precise=False,
                        tolerance=cfg.LIFT_BLEND_TOLERANCE_DEG)

        # 들어 올린 뒤 공이 있는지 확인: 헛잡았으면 바구니에 가지 않는다 (시간 절약)
        if not self.holding_ball(color, seen_before):
            print("[arm] 공을 헛잡았습니다. 바구니에 가지 않고 이번 시도를 끝냅니다")
            return False, basket_shift

        # 3) 넣기: 바구니 '바로 위'(놓는 자세의 수직 위) → 똑바로 내려가기 → 열기 → 똑바로 올라오기
        #    (예전에는 보는 자세(above_basket)에서 놓는 자세로 비스듬히 내려가, 쥔 공이 바구니 벽에 걸렸다 — 2026-11-10)
        #    놓는 자세는 색마다 따로 있으면 그것을 쓴다 (basket_red / basket_blue, 없으면 basket)
        place = self.place_pose(color)
        straight = self.go_drop_above(basket_shift, carry, place)            # 공을 들고 운반
        if not straight:                                                     # 팔이 안 닿으면 예전 길로
            self.go_shifted(f"above_{basket}", basket_shift, basket, carry, precise=False)
        # 놓는 자리: 정밀. 멀면 기울기를 풀어서라도 끝까지 뻗고, PLACE_LOWER_M 만큼 더 내려서 놓는다
        print(f"[arm] 이동: {place} (몸통 {basket_shift[0]:+.0f}, 뻗기 {basket_shift[1] * 100:+.1f}cm, "
              f"{cfg.PLACE_LOWER_M * 100:.1f}cm 더 낮게)")
        self._go_targets(self.place_targets(place, basket_shift), slow, place, precise=True,
                         sag=cfg.SAG_FIX_AT_PLACE)
        self.release_ball()                                                  # 공 놓기: 다 열릴 때까지 안 기다림
        if straight and cfg.SKIP_LOADED_CHECK:
            # 확인 없이 바로 출발시키는 실험 (2026-11-16): 그리퍼가 바구니 밖으로 나온 뒤에 결과를 보내야
            # 자동차가 출발할 때 그리퍼에 걸리지 않으므로, 이어 가기(5°)보다 좁게 3° 안까지 올라온 뒤 끝낸다
            self.go_drop_above(basket_shift, fast, place, tolerance=cfg.PASS_TOLERANCE_DEG)
            return True, basket_shift
        if straight:
            # 빈 그리퍼로 똑바로 올라온다. 8cm 위에서 멈추지 않고, 거의 다 올라오면 바로 다음 이동으로 이어 간다
            self.go_drop_above(basket_shift, fast, place, tolerance=cfg.RELEASE_LIFT_TOLERANCE_DEG)
        # 확인할 자리(바구니 위)로 올라온다. 들어감 확인은 넓은 네모로 보므로 LOOK 보다 덜 기다린다
        self.go_shifted(f"above_{basket}", basket_shift, basket, fast, precise=False,
                        tolerance=cfg.CHECK_LOOK_TOLERANCE_DEG)

        # 바구니 위에 머문다: 들어갔는지 바로 이 자리에서 확인한다 (check_loaded 가 확인 뒤 대기 자세로 간다)
        # (예전에는 대기 자세로 갔다가 확인하러 다시 바구니 위로 와서 5~10초가 더 걸렸다 — 2026-11-09)
        return True, basket_shift

    # ── 1.5 들어갔는지 자동 확인 ─────────────────────────────────────
    def check_loaded(self, color, before, spot, ready_if_loaded=True):
        """바구니 위에서, 넣기 전(before)보다 그 색 넓이가 충분히 늘었으면 True.
        before, spot: 넣기 전에 eye.basket_area(color) 로 잰 (넓이, 바구니 안 공 화면 자리).
                      넣은 뒤에도 같은 spot 을 재서 같은 곳을 비교한다.
        ready_if_loaded: False 면 '들어감'일 때 대기 자세로 가지 않고 그 자리에 둔다
                         (run_mission 이 결과를 먼저 보내 자동차를 빨리 출발시키고, 그다음 대기 자세로 간다).
                         '안 들어감'이면 다시 집으러 가야 하므로 언제나 대기 자세로 간다.
        확인할 수 없을 때(바구니가 안 보임 등)는 True 로 본다:
            False 로 보면 이미 들어간 공 위에 공을 또 넣게 되기 때문이다."""
        if self.eye is None or before is None or spot is None:
            print("[arm] 들어갔는지 확인할 수 없습니다 (카메라 또는 넣기 전 값 없음) → 넣은 것으로 봅니다")
            if ready_if_loaded:
                self.go_ready(precise=False)
            return True
        # load_ball 이 이미 바구니 위(확인 자리)에 두고 끝냈으므로 그대로 본다
        after, _spot = self.eye.basket_area(color, spot)
        if after is None:
            print("[arm] 넣은 뒤 화면을 읽지 못해 확인하지 못했습니다 → 넣은 것으로 봅니다")
            ok = True
        else:
            gain = after - before
            ok = gain >= cfg.LOADED_MIN_GAIN_PX
            self.last.update(loaded_before=before, loaded_after=after, loaded_gain=gain)
            print(f"[arm] 바구니 안 {color} 넓이: 넣기 전 {before} → 넣은 뒤 {after} ({gain:+d}, "
                  f"기준 +{cfg.LOADED_MIN_GAIN_PX}) → {'들어감' if ok else '안 들어감'}")
        if not ok or ready_if_loaded:
            self.go_ready(precise=False)
        return ok

    # ── 1.5 재시도 ───────────────────────────────────────────────────
    def load_with_retry(self, color, is_loaded, basket_shift=None):
        """1.5 최대 MAX_TRIES 번까지 공 싣기를 시도한다.

        is_loaded: 바구니에 공이 들어갔으면 True 를 돌려주는 함수.
                   실전에서는 B의 카메라 확인, 시험할 때는 사람이 y/n 으로 답한다.
        돌려주는 값: (성공했는지, 몇 번 시도했는지)
            → 자동차에 보낼 결과: 성공이면 "success", 3번 모두 실패면 "fail"
        """
        # 한 번 찾은 바구니 위치는 다음 시도에도 쓴다 (자동차는 멈춰 있음). 미리 찾아 뒀으면 그것을 쓴다
        for attempt in range(1, cfg.MAX_TRIES + 1):
            print(f"[arm] {color} 공 싣기 {attempt}차 시도")
            done, basket_shift = self.load_ball(color, basket_shift)
            if done and is_loaded():
                print(f"[arm] 성공 ({attempt}차)")
                return True, attempt
            print(f"[arm] {attempt}차 실패")
        print(f"[arm] {cfg.MAX_TRIES}번 모두 실패")
        return False, cfg.MAX_TRIES

    def go_ready(self, precise=True):
        """1.2 대기 자세 (그리퍼 카메라가 도로를 내려다봄). 감점 -5 관련
        precise=False: 상차 중간에 지나갈 때 (정확히 멈출 때까지 기다리지 않음)"""
        self.go_pose(cfg.READY_POSE, precise=precise)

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
