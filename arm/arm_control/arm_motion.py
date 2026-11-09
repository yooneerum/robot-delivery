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
        # 연결할 때 모터 6개가 모두 응답하는지 확인한다 (안 되면 RobotError)
        self.bot = Robot(port, speed=cfg.SPEED_NORMAL)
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

    def _go_targets(self, targets, speed, label, precise=True, tolerance=None):
        """관절 목표 위치(원시값)로 이동하고 기다린다.

        precise=True : 목표 0.5° 안까지 기다리고 처짐 보정 (공 집는 자리, 바구니에 놓는 자리)
        precise=False: '지나가는' 이동. 목표 근처(PASS_TOLERANCE_DEG)에 오면 바로 다음 동작 (시간 절약)
        tolerance    : 기다릴 각도를 직접 정할 때 (카메라로 볼 자리는 1° 정도)
        """
        # SDK 의 go_pose 는 끝값을 그대로 쓰므로, 같은 일을 하는 SDK 내부 함수를 직접 부른다
        self.bot._move_positions(targets, speed)
        if tolerance is None:
            tolerance = cfg.PRECISE_TOLERANCE_DEG if precise else cfg.PASS_TOLERANCE_DEG
        if not self.bot.wait_until_settled(tolerance_deg=tolerance, timeout=cfg.MOVE_TIMEOUT_SEC):
            # 아직 움직이는 중이면 처짐 보정을 하지 않는다 (움직이는 관절을 더 밀면 지나침)
            print(f"[arm] 경고: '{label}' 에 {cfg.MOVE_TIMEOUT_SEC}초 안에 도착하지 못했습니다")
            return
        if precise and cfg.SAG_CORRECTION:
            self._fix_sag(targets)

    def _fix_sag(self, targets):
        """처짐 보정: 목표보다 덜 간 관절은 모자란 만큼 목표를 더 넘겨 보낸다.

        예) 목표 2191, 실제 2217 (26 덜 감) → 2191 - 26 = 2165 를 보내면 실제가 2191 근처에 선다.
        """
        goals = dict(targets)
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
                return
            self.bot._move_positions(goals, cfg.SPEED_SLOW)
            self.bot.wait_until_settled(timeout=3)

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
    def shifted_targets(self, name, shift, target):
        """저장한 자세에 '옮김'(몸통, 뻗기)을 더한 관절 목표 위치

        몸통: 1번 관절 원시값에 더한다 (좌우)
        뻗기: 그리퍼 끝을 수평으로 앞(+)/뒤(-)로 이만큼 (m) 옮긴다. 높이·기울기는 그대로 (arm_kinematics 계산)
              '앞' = 받침에서 above_<target> 의 그리퍼 끝 쪽 수평 방향 (보는 자세와 놓는 자세에 같은 방향을 쓴다)
        """
        base_shift, reach = shift
        targets = self._pose_targets(name)
        if reach:
            forward, _left, _up = kin.directions(self._pose_targets(f"above_{target}"))
            moved = kin.nudge(targets, forward * reach)
            if moved is None:
                print(f"[arm] 경고: '{name}' 을 {reach * 100:+.1f}cm 뻗을 수 없어 뻗기 없이 갑니다")
            else:
                targets.update(moved)
        targets[1] += round(base_shift)
        return targets

    def go_shifted(self, name, shift, target, speed=cfg.SPEED_NORMAL, precise=True, tolerance=None):
        print(f"[arm] 이동: {name} (몸통 {shift[0]:+.0f}, 뻗기 {shift[1] * 100:+.1f}cm)")
        self._go_targets(self.shifted_targets(name, shift, target), speed, name, precise, tolerance)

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

        shift = np.array(start, dtype=float)
        gain = cfg.CENTER_GAIN
        prev_seen = prev_err = None
        prev_move = None
        stuck = 0                                   # 한계에 걸린 채 오차가 줄지 않은 횟수
        best = None                                 # 가장 가까웠던 (오차 크기, 옮김)
        for step in range(1, cfg.CENTER_MAX_STEPS + 1):
            seen = self.eye.find(target)
            if seen is None:
                print(f"[arm] 카메라에 {target} 이(가) 안 보입니다")
                return None
            seen = np.array(seen, dtype=float)
            err = seen - np.array([tx, ty])            # 목표에서 벗어난 픽셀
            if best is None or np.abs(err).max() < best[0]:
                best = (float(np.abs(err).max()), shift.copy())
            print(f"[arm] 맞추기 {step}: {target} 화면 위치 ({seen[0]:.0f}, {seen[1]:.0f}), 벗어남 ({err[0]:+.0f}, {err[1]:+.0f})")

            # 방금 옮긴 만큼 화면이 실제로 얼마나 움직였는지 보고 비율(J)을 고친다 (Broyden 방법)
            # → 보정값이 틀려도 왔다 갔다 하지 않고 금방 맞는다 (2026-11-09: 몸통 비율이 2배 틀려 189초 걸림)
            if prev_move is not None:
                moved_px = seen - prev_seen
                dq = prev_move / scale                     # 비슷한 크기로 맞춘 이동량
                if np.linalg.norm(dq) > 0.2:               # 너무 작게 움직였으면 잡음이 커서 쓰지 않는다
                    Js = J * scale                         # 같은 단위로 맞춘 비율
                    Js_new = Js + np.outer(moved_px - Js @ dq, dq) / (dq @ dq)
                    J_new = Js_new / scale
                    # 방향이 뒤집히거나 거의 0 이 되는 이상한 값이면 버린다
                    if abs(np.linalg.det(J_new)) > 1e-9 and np.sign(np.linalg.det(J_new)) == det_sign:
                        J = J_new
                # 오차가 충분히 줄지 않았으면 (넘쳐서 반대로 갔으면) 다음에는 덜 옮긴다
                if np.linalg.norm(err) > 0.7 * np.linalg.norm(prev_err):
                    gain = max(0.3, gain * 0.5)

            if abs(err[0]) <= cfg.CENTER_TOLERANCE_PX and abs(err[1]) <= cfg.CENTER_TOLERANCE_PX:
                # 맞춘 비율을 저장해 두면 다음번에는 처음부터 정확하다
                if not np.allclose(J, J_saved):
                    setting["jacobian"] = J.tolist()
                    save_camera_setting(target, setting)
                    print(f"[arm] 보정 비율을 실제 움직임에 맞춰 고쳐 저장했습니다: {np.round(J, 2).tolist()}")
                return float(shift[0]), float(shift[1])

            # 화면 오차를 없애는 (몸통, 뻗기) 변화량: J · 변화량 = -오차 를 푼다
            move = np.linalg.solve(J, -err) * gain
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
            prev_move, prev_seen, prev_err = new_shift - shift, seen, err
            shift = new_shift
            # 카메라로 볼 자리라 0.5° 안까지 기다린다 (처짐 보정은 하지 않음 — 카메라가 직접 맞추므로)
            self.go_shifted(f"above_{target}", (shift[0], shift[1]), target, cfg.CENTER_SPEED,
                            precise=False, tolerance=cfg.PRECISE_TOLERANCE_DEG)

        # 정해진 횟수 안에 못 들어왔어도, 가장 가까웠던 자리가 충분히 가까우면 그 자리를 쓴다
        # (예전에는 ±25px 에서 버렸다가 처음부터 다시 둘러봐서 1분 넘게 걸렸다 — 2026-11-09)
        if best is not None and best[0] <= cfg.CENTER_ACCEPT_PX:
            print(f"[arm] 가장 가까웠던 자리(오차 {best[0]:.0f}px)를 씁니다")
            self.go_shifted(f"above_{target}", (best[1][0], best[1][1]), target, cfg.CENTER_SPEED,
                            precise=False, tolerance=cfg.PRECISE_TOLERANCE_DEG)
            return float(best[1][0]), float(best[1][1])
        print(f"[arm] {cfg.CENTER_MAX_STEPS}번 맞춰도 목표에 못 들어왔습니다")
        return None

    def locate_basket(self):
        """빈 손으로 바구니 위에 가서 카메라로 바구니 위치를 맞춘다.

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

        # 둘러볼 자리: ① 지난번에 바구니를 찾은 자리 (자동차는 보통 비슷한 곳에 선다 → 둘러보기 시간 절약)
        #              ② 티칭 자리 → 뻗기 줄마다 몸통을 가운데 → 좌우로 점점 크게
        spots = [(base, reach) for reach in cfg.BASKET_SEARCH_REACH for base in cfg.BASKET_SEARCH_BASE]
        last = (load_camera_setting(target) or {}).get("last_shift")
        if last is not None:
            spots.insert(0, (float(last[0]), float(last[1])))
        # 그리퍼를 열면서 첫 자리로 간다 (티칭 때와 같이 집게를 연 모습으로 본다)
        self.bot.gripper(cfg.GRIPPER_OPEN, speed=cfg.GRIPPER_SPEED)
        for round_no in range(1, cfg.BASKET_SEARCH_ROUNDS + 1):
            for i, offset in enumerate(spots):
                if i == 0 and last is not None:
                    print(f"[arm] 지난번 바구니 자리부터 봅니다: 몸통 {offset[0]:+.0f}, 뻗기 {offset[1] * 100:+.1f}cm")
                elif offset != NO_SHIFT:
                    print(f"[arm] 바구니 둘러보기: 몸통 {offset[0]:+.0f}, 뻗기 {offset[1] * 100:+.0f}cm")
                self.go_shifted(f"above_{target}", offset, target, precise=False,
                                tolerance=cfg.LOOK_TOLERANCE_DEG)
                if self.eye.find(target) is None:
                    continue
                # 보이는 자리에서부터 가운데 맞추기
                shift = self.center_on(target, start=offset)
                if shift is not None:
                    self._remember_basket(shift)
                    return shift
            if round_no < cfg.BASKET_SEARCH_ROUNDS:
                print(f"[arm] 바구니가 안 보입니다. {cfg.BASKET_SEARCH_WAIT_SEC}초 기다렸다 다시 봅니다")
                self.go_pose(f"above_{target}")
                time.sleep(cfg.BASKET_SEARCH_WAIT_SEC)

        if cfg.BASKET_FALLBACK_TAUGHT:
            print("[arm] 경고: 바구니를 끝내 못 찾았습니다. 티칭한 바구니 위치에 넣어 봅니다")
            self.go_pose(f"above_{target}", precise=False)
            return NO_SHIFT
        return None

    def _remember_basket(self, shift):
        """찾은 바구니 '옮김'을 저장해 두고 다음번에 그 자리부터 본다"""
        setting = load_camera_setting(cfg.BASKET_TARGET)
        if setting is not None:
            setting["last_shift"] = [float(shift[0]), float(shift[1])]
            save_camera_setting(cfg.BASKET_TARGET, setting)

    # ── 1.4 공 집기·넣기 ─────────────────────────────────────────────
    def grip(self, percent):
        """그리퍼를 percent(0 닫힘 ~ 100 열림)로 움직이고 멈출 때까지 기다린다"""
        self.bot.gripper(percent, speed=cfg.GRIPPER_SPEED)
        self.bot.wait_until_settled(timeout=6)
        time.sleep(cfg.GRIP_WAIT_SEC)

    def gripper_load(self):
        """그리퍼 모터 부하 (0~1023, 여러 번 읽은 평균). 못 읽으면 None"""
        values = []
        for _ in range(cfg.GRIP_LOAD_SAMPLES):
            load = self.bot.driver.get_load(6)
            if load is not None:
                values.append(abs(load))
            time.sleep(0.05)
        return round(sum(values) / len(values)) if values else None

    def holding_ball(self):
        """그리퍼에 공이 있는지: 공을 쥐고 있으면 모터가 계속 밀어서 부하가 크다"""
        if not cfg.GRIP_CHECK:
            return True
        load = self.gripper_load()
        percent = self.bot.gripper_percent()
        print(f"[arm] 그리퍼 부하 {load} (쥠 기준 {cfg.GRIP_LOAD_MIN} 초과), 열림 {percent}%")
        if load is None:
            return True          # 못 읽으면 바구니로 간다 (괜히 멀쩡한 공을 버리지 않게)
        return load > cfg.GRIP_LOAD_MIN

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
        fast, slow = cfg.SPEED_NORMAL, cfg.SPEED_SLOW
        basket = cfg.BASKET_TARGET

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
        self.bot.gripper(cfg.GRIPPER_OPEN, speed=cfg.GRIPPER_SPEED)
        self.go_pose(f"above_{color}", fast, precise=False)
        ball_shift = None
        if cfg.USE_CAMERA_FOR_BALLS:
            ball_shift = self.center_on(color)
        if ball_shift is None:
            ball_shift = NO_SHIFT
        self.go_shifted(color, ball_shift, color, slow, precise=True)       # 집는 자리: 정밀
        self.grip(cfg.GRIPPER_CLOSE)
        self.go_shifted(f"above_{color}", ball_shift, color, fast, precise=False)

        # 들어 올린 뒤 공이 있는지 확인: 헛잡았으면 바구니에 가지 않는다 (시간 절약)
        if not self.holding_ball():
            print("[arm] 공을 헛잡았습니다. 바구니에 가지 않고 이번 시도를 끝냅니다")
            return False, basket_shift

        # 3) 넣기: 찾아 둔 만큼 옮긴 바구니 위 → 내려가기 → 열기 → 올라오기
        self.go_shifted(f"above_{basket}", basket_shift, basket, fast, precise=False)
        self.go_shifted(basket, basket_shift, basket, slow, precise=True)    # 놓는 자리: 정밀
        self.grip(cfg.GRIPPER_OPEN)
        # 확인할 자리(바구니 위)로 올라온다: 카메라로 볼 자리라 1° 안까지 기다림
        self.go_shifted(f"above_{basket}", basket_shift, basket, fast, precise=False,
                        tolerance=cfg.LOOK_TOLERANCE_DEG)

        # 바구니 위에 머문다: 들어갔는지 바로 이 자리에서 확인한다 (check_loaded 가 확인 뒤 대기 자세로 간다)
        # (예전에는 대기 자세로 갔다가 확인하러 다시 바구니 위로 와서 5~10초가 더 걸렸다 — 2026-11-09)
        return True, basket_shift

    # ── 1.5 들어갔는지 자동 확인 ─────────────────────────────────────
    def check_loaded(self, color, basket_shift, before):
        """바구니 위로 가서, 넣기 전(before)보다 그 색이 충분히 늘었으면 True.
        before: 넣기 전 바구니 안 색 비율 (eye.basket_fill).
        확인할 수 없을 때(바구니가 안 보임 등)는 True 로 본다:
            False 로 보면 이미 들어간 공 위에 공을 또 넣게 되기 때문이다."""
        if self.eye is None or before is None:
            print("[arm] 들어갔는지 확인할 수 없습니다 (카메라 또는 넣기 전 값 없음) → 넣은 것으로 봅니다")
            self.go_ready(precise=False)
            return True
        # load_ball 이 이미 바구니 위(확인 자리)에 두고 끝냈으므로 그대로 본다
        after = self.eye.basket_fill(color)
        self.go_ready(precise=False)
        if after is None:
            print("[arm] 넣은 뒤 바구니가 안 보여 확인하지 못했습니다 → 넣은 것으로 봅니다")
            return True
        ok = after >= before * cfg.LOADED_MIN_RATIO and after - before >= cfg.LOADED_MIN_DELTA
        print(f"[arm] 바구니 안 {color} 비율: 넣기 전 {before:.3f} → 넣은 뒤 {after:.3f} → "
              f"{'들어감' if ok else '안 들어감'}")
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
