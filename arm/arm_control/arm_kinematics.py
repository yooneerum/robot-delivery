"""팔 끝(그리퍼) 위치 계산과 '5mm 옮기기' 계산 (A 담당).

model/kinematics.json (SO-ARM101 URDF 의 관절 위치·방향)을 써서
  - fk(raw)        : 관절 원시값 → 그리퍼 끝 위치 (m) 와 그리퍼가 향하는 방향
  - nudge(raw, d)  : 그리퍼 끝을 d (m, [x, y, z]) 만큼 옮기려면 관절 1~4 를 얼마로 바꿔야 하는지
를 계산한다. 손목 회전(5번)은 건드리지 않고, 그리퍼가 기울어진 각도(위아래 기울기)는 그대로 유지한다.

좌표: 로봇 받침(base) 기준. z 가 위쪽.
주의: 관절 원시값 ↔ 각도 변환은 캘리브레이션 범위를 URDF 범위에 겹치는 SDK 방식(joint_radians)을 따른다.
      실제 팔과 몇 mm 다를 수 있다 → 화살표 조절처럼 '조금씩 옮기며 눈으로 확인'하는 데 쓴다.
"""
import json
import math
from pathlib import Path

import numpy as np

from soarm.driver_sdk import JOINT_LIMITS, position_from_fraction, window_fraction

MODEL = Path(__file__).resolve().parent / "model" / "kinematics.json"
CHAIN = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper_frame_joint"]
MOVE_JOINTS = [1, 2, 3, 4]          # 위치를 옮길 때 쓰는 관절 (손목 회전·그리퍼 제외)

_joints = {j["name"]: j for j in json.loads(MODEL.read_text(encoding="utf-8"))["joints"]}


# ── 관절 원시값 ↔ 각도(라디안): SDK joint_radians 와 같은 규칙 ──────────────
def raw_to_rad(joint, raw):
    lim = JOINT_LIMITS[joint]
    t = window_fraction(raw, lim)
    rad = lim["rad_min"] + t * (lim["rad_max"] - lim["rad_min"])
    return -rad if lim.get("invert") else rad


def rad_to_raw(joint, rad):
    lim = JOINT_LIMITS[joint]
    if lim.get("invert"):
        rad = -rad
    t = (rad - lim["rad_min"]) / (lim["rad_max"] - lim["rad_min"])
    return position_from_fraction(t, lim)


# ── 회전·이동 행렬 ───────────────────────────────────────────────────
def _rpy(r, p, y):
    """URDF rpy → 회전 행렬 (Rz(y)·Ry(p)·Rx(r))"""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _rot_z(q):
    c, s = math.cos(q), math.sin(q)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def fk_rad(rads):
    """각도 {관절번호: 라디안} → (그리퍼 끝 위치 [x,y,z] m, 그리퍼 방향 3x3)"""
    R = np.eye(3)
    p = np.zeros(3)
    for jid, name in enumerate(CHAIN, start=1):
        j = _joints[name]
        p = p + R @ np.array(j["xyz"], dtype=float)
        R = R @ _rpy(*j["rpy"])
        if j["type"] == "revolute":
            R = R @ _rot_z(rads[jid])
    return p, R


def fk(raw):
    """관절 원시값 {1..5: raw} → (그리퍼 끝 위치 m, 그리퍼 방향)"""
    return fk_rad({j: raw_to_rad(j, raw[j]) for j in (1, 2, 3, 4, 5)})


def _features(rads):
    """옮길 때 맞출 4가지: 끝 위치 x, y, z + 그리퍼 위아래 기울기"""
    p, R = fk_rad(rads)
    approach = R[:, 2]                                   # 그리퍼가 향하는 방향
    tilt = math.asin(max(-1.0, min(1.0, approach[2])))
    return np.array([p[0], p[1], p[2], tilt])


def _rad_range(joint):
    """캘리브레이션 범위 안에서 그 관절이 갈 수 있는 각도 (작은 값, 큰 값)"""
    a, b = raw_to_rad(joint, JOINT_LIMITS[joint]["min"]), raw_to_rad(joint, JOINT_LIMITS[joint]["max"])
    return min(a, b), max(a, b)


def _solve(q, goal, joints, keep_tilt, iterations=10):
    """joints 만 움직여 goal(x, y, z, 기울기)에 맞춘다. keep_tilt=False 면 기울기는 맞추지 않는다"""
    rows = 4 if keep_tilt else 3
    q = dict(q)
    for _ in range(iterations):
        now = _features(q)
        err = (goal - now)[:rows]
        if np.linalg.norm(err[:3]) < 1e-4 and (not keep_tilt or abs(err[3]) < 1e-3):
            break
        # 관절을 조금씩 움직여 보고 변화량을 재는 방식 (수치 미분)
        J = np.zeros((rows, len(joints)))
        for col, jid in enumerate(joints):
            q2 = dict(q)
            q2[jid] += 1e-4
            J[:, col] = ((_features(q2) - now) / 1e-4)[:rows]
        step = np.linalg.solve(J.T @ J + 1e-6 * np.eye(len(joints)), J.T @ err)   # 작은 감쇠로 안정적으로
        for col, jid in enumerate(joints):
            q[jid] += step[col]
    return q


def nudge(raw, delta, keep_tilt=True):
    """그리퍼 끝을 delta (m) 만큼 옮긴 새 관절 원시값 {1..4: raw}. 못 풀면 None

    1) 관절 1~4 로 위치 + 기울기를 함께 맞춘다
    2) 어떤 관절이 범위 끝을 넘으면 그 관절은 끝에 고정하고, 나머지로 위치만 맞춘다 (기울기는 조금 바뀜)
       예) 공 위로 들어 올릴 때 손목(4번)이 범위 끝(3178)에 닿는다 — 2026-11-09 계산
    keep_tilt=False: 처음부터 위치만 맞추고 기울기는 자유롭게 둔다 (관절 4개로 움직임이 가장 작은 답).
       예) 멀리 뻗은 바구니 놓는 자세에서 8cm 위로: 기울기를 지키면 3cm 까지만, 풀면 −70° → −53° 로 8cm — 2026-11-10 계산
    """
    rads = {j: raw_to_rad(j, raw[j]) for j in (1, 2, 3, 4, 5)}
    goal = _features(rads) + np.array([delta[0], delta[1], delta[2], 0.0])
    if not keep_tilt:
        q = _solve(rads, goal, MOVE_JOINTS, keep_tilt=False, iterations=40)
        for jid in MOVE_JOINTS:
            low, high = _rad_range(jid)
            if not (low - 1e-3 <= q[jid] <= high + 1e-3):
                return None
        if np.linalg.norm((_features(q) - goal)[:3]) > 1e-3:
            return None
        return {j: rad_to_raw(j, q[j]) for j in MOVE_JOINTS}
    q = _solve(rads, goal, MOVE_JOINTS, keep_tilt=True)

    over = []
    for jid in MOVE_JOINTS:
        low, high = _rad_range(jid)
        if not (low <= q[jid] <= high):
            q[jid] = min(max(q[jid], low), high)          # 범위 끝에 고정
            over.append(jid)
    if over:
        free = [j for j in MOVE_JOINTS if j not in over]
        q = _solve(q, goal, free, keep_tilt=False)
        for jid in free:                                 # 남은 관절도 범위를 넘으면 못 감
            low, high = _rad_range(jid)
            if not (low - 1e-3 <= q[jid] <= high + 1e-3):
                return None

    final = _features(q) - goal
    if np.linalg.norm(final[:3]) > 1e-3:                 # 1mm 넘게 못 맞추면 실패 (닿을 수 없는 곳 등)
        return None
    return {j: rad_to_raw(j, q[j]) for j in MOVE_JOINTS}


def directions(raw):
    """화살표 방향 (단위 벡터): 앞 = 받침에서 그리퍼 쪽 수평 방향, 왼쪽 = 앞에서 왼쪽, 위 = z"""
    p, _R = fk(raw)
    forward = np.array([p[0], p[1], 0.0])
    norm = np.linalg.norm(forward)
    forward = forward / norm if norm > 1e-6 else np.array([1.0, 0.0, 0.0])
    up = np.array([0.0, 0.0, 1.0])
    left = np.cross(up, forward)
    return forward, left, up
