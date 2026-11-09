"""간단한 PID. 원본 sdk/pid.py 와 같은 규칙: error = setpoint - 측정값."""
import time


class PID:
    def __init__(self, kp, ki, kd, setpoint=0.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.setpoint = setpoint
        self.clear()

    def clear(self):
        self._integral = 0.0
        self._last_error = None
        self._last_time = None

    def update(self, measured):
        now = time.monotonic()
        error = self.setpoint - measured
        dt = 0.0 if self._last_time is None else now - self._last_time
        if dt > 0:
            self._integral += error * dt
        derivative = 0.0
        if self._last_error is not None and dt > 0:
            derivative = (error - self._last_error) / dt
        self._last_error, self._last_time = error, now
        return self.kp * error + self.ki * self._integral + self.kd * derivative
