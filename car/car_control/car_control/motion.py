"""움직임 계산 도우미 (ROS 없이 시험할 수 있게 drive_node 에서 떼어 냄, 2026-11-16 속도 올리기 1단계).

- ramp(): 속도 명령을 한 번에 바꾸지 않고 가속·감속 기울기 안에서만 바꿈 (메카넘 바퀴 미끄러짐 방지)
- Odometry: 실제로 보낸(기울기 제한한) 명령을 시간으로 적분해 '간 거리·돈 각도'를 셈
    지금은 바퀴 엔코더·IMU 값을 읽지 않으므로 '명령대로 움직였다'고 보는 추정값이다.
    줄자로 잰 실제 거리 ÷ 로그의 거리로 config ODOM_*_SCALE 을 맞춘다.
    TODO: 실기 확인 필요 — 보드가 엔코더·IMU 를 ROS 로 주면 그 값으로 바꾼다 (update_from_sensor 자리)
- Step / step_command(): 정해진 동작 한 단계(직진·옆이동·제자리 회전)를 '목표 거리·각도에 닿으면 끝'으로 실행.
    끝에 가까우면 남은 거리 안에 설 수 있게 속도를 줄이고, 너무 오래 걸리면 시간 상한으로 끝냄
"""
import math
from collections import deque


def ramp(prev, target, accel, decel, dt):
    """prev → target 으로 한 주기(dt) 동안 바꿀 수 있는 만큼만 바꾼 값.
    크기가 커지는 쪽(같은 방향으로 빨라짐)은 accel, 줄어드는 쪽(느려짐·정지·방향 바꿈)은 decel 기울기."""
    if dt <= 0:
        return prev
    speeding_up = prev * target >= 0 and abs(target) > abs(prev)
    lim = (accel if speeding_up else decel) * dt
    return prev + max(-lim, min(lim, target - prev))


class Odometry:
    """보낸 명령으로 센 누적 거리·각도.
    forward_m: 앞으로 간 거리 합 (뒤로는 안 셈. 예전 odom_m 과 같은 뜻)
    side_m   : 옆으로 간 거리 합 (방향 무관 크기)
    yaw      : 돈 각도 (rad, 왼쪽 +). 뺄셈으로 '그동안 돈 각도'를 구함"""

    def __init__(self, linear_scale=1.0, side_scale=1.0, angular_scale=1.0, history_sec=2.0):
        self.linear_scale = linear_scale
        self.side_scale = side_scale
        self.angular_scale = angular_scale
        self.forward_m = 0.0
        self.backward_m = 0.0             # 뒤로 간 거리 합 (크기. 2026-11-17 차선 놓침 되찾기)
        self.side_m = 0.0
        self.yaw = 0.0
        self.history_sec = history_sec
        self.yaw_hist = deque()           # (시각, yaw) — 늦게 온 인식 상자를 그 시각 방향으로 되돌려 볼 때

    def integrate(self, vx, vy, wz, dt, now):
        if dt > 0:
            self.forward_m += max(0.0, vx) * dt * self.linear_scale
            self.backward_m += max(0.0, -vx) * dt * self.linear_scale
            self.side_m += abs(vy) * dt * self.side_scale
            self.yaw += wz * dt * self.angular_scale
        self.yaw_hist.append((now, self.yaw))
        while self.yaw_hist and now - self.yaw_hist[0][0] > self.history_sec:
            self.yaw_hist.popleft()

    def yaw_at(self, t):
        """시각 t 의 yaw (기록이 없으면 가장 오래된 값, 기록이 하나도 없으면 지금 값)."""
        best = None
        for ts, y in self.yaw_hist:
            if ts <= t:
                best = y
            else:
                break
        if best is None:
            return self.yaw_hist[0][1] if self.yaw_hist else self.yaw
        return best


# 정해진 동작 한 단계. kind: 'x' 앞(뒤)으로 goal m / 'y' 옆으로 goal m / 'yaw' 제자리 goal rad (크기)
class Step:
    __slots__ = ('vx', 'vy', 'wz', 'kind', 'goal', 'start', 't0', 'stop_at_end')

    def __init__(self, vx, vy, wz, kind, goal, stop_at_end=True):
        self.vx, self.vy, self.wz = float(vx), float(vy), float(wz)
        self.kind, self.goal = kind, abs(float(goal))
        # False: 끝에서 감속하지 않음 (끝난 뒤 같은 속도로 계속 달릴 때. 2026-11-16 직진 표지판 끝 '멈칫')
        self.stop_at_end = stop_at_end
        self.start = None                 # 시작할 때의 odometry 값
        self.t0 = None

    def speed(self):
        return abs({'x': self.vx, 'y': self.vy, 'yaw': self.wz}[self.kind])

    def __repr__(self):
        unit = '°' if self.kind == 'yaw' else 'm'
        g = math.degrees(self.goal) if self.kind == 'yaw' else self.goal
        return f'Step({self.kind} {g:.2f}{unit} @ {self.speed():.2f})'


def odom_value(odom, kind):
    return {'x': odom.forward_m, 'y': odom.side_m, 'yaw': odom.yaw}[kind]


def step_progress(step, odom):
    v = odom_value(odom, step.kind)
    return abs(v - step.start)


def taper(speed, remaining, brake, min_speed):
    """남은 거리(remaining) 안에 brake 감속도로 설 수 있는 속도까지만 (최소 min_speed). speed 는 크기."""
    if remaining <= 0:
        return 0.0
    return min(speed, max(min_speed, math.sqrt(2.0 * brake * remaining)))


def step_command(step, odom, now, brake_lin, brake_ang, min_lin, min_ang, timeout_factor, timeout_extra):
    """단계의 이번 주기 명령 (vx, vy, wz) 과 끝났는지, 끝난 이유.
    처음 부를 때 시작 값을 기록한다."""
    if step.start is None:
        step.start = odom_value(odom, step.kind)
        step.t0 = now
    done_m = step_progress(step, odom)
    remaining = step.goal - done_m
    if remaining <= 0:
        return (0.0, 0.0, 0.0), True, 'goal'
    sp = step.speed()
    if sp <= 0:
        return (0.0, 0.0, 0.0), True, 'zero speed'
    if now - step.t0 > step.goal / sp * timeout_factor + timeout_extra:
        return (0.0, 0.0, 0.0), True, f'timeout ({done_m:.2f}/{step.goal:.2f})'
    if not step.stop_at_end:
        k = 1.0
    elif step.kind == 'yaw':
        k = taper(sp, remaining, brake_ang, min_ang) / sp
    else:
        k = taper(sp, remaining, brake_lin, min_lin) / sp
    return (step.vx * k, step.vy * k, step.wz * k), False, ''


def stop_overshoot_m(v, v_ref, lag_sec, decel):
    """v 로 달리다 '보고 선다'고 할 때, v_ref 에서 맞춘 정지 자리보다 더 가는 거리 (m).
    인식 늦음(lag_sec) 동안 더 가는 거리 + 제동(ramp 감속) 동안 더 가는 거리의 차이."""
    return (v - v_ref) * lag_sec + (v * v - v_ref * v_ref) / (2.0 * decel)
