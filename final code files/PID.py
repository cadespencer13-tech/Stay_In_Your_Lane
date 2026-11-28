"""PID controller adapted from pid.py INCLUDED IN THE USER'S ZIP.

Keeps the provided derivative-on-measurement, output-limit, and sample-time
features. Adds reset() and a separate integral clamp to reduce windup.
"""
import time

class PID:
    def __init__(self, kp, ki, kd, setpoint=0.0, output_limits=(None, None),
                 sample_time=0.0, derivative_on_measurement=True):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.setpoint = float(setpoint)
        self.sample_time = float(sample_time)
        self.derivative_on_measurement = bool(derivative_on_measurement)
        self._min, self._max = output_limits
        self.reset()

    def reset(self):
        self._last_time = None
        self._last_input = None
        self._last_error = 0.0
        self._integral = 0.0
        self._output = 0.0

    def _clamp(self, value):
        if self._min is not None and value < self._min:
            return self._min
        if self._max is not None and value > self._max:
            return self._max
        return value

    def __call__(self, measurement, now=None):
        t = time.monotonic() if now is None else float(now)
        inp = float(measurement)
        error = self.setpoint - inp
        if self._last_time is None:
            self._last_time = t
            self._last_input = inp
            self._last_error = error
            return 0.0
        dt = t - self._last_time
        if dt <= 0.0:
            return self._output
        if self.sample_time > 0.0 and dt < self.sample_time:
            return self._output
        p_term = self.kp * error
        # Conditional integration avoids making saturation worse.
        integral_trial = self._clamp(self._integral + self.ki * error * dt)
        if self.derivative_on_measurement:
            d_term = -self.kd * (inp - self._last_input) / dt
        else:
            d_term = self.kd * (error - self._last_error) / dt
        candidate = p_term + integral_trial + d_term
        if (self._min is None or candidate >= self._min or error > 0) and \
           (self._max is None or candidate <= self._max or error < 0):
            self._integral = integral_trial
        self._output = self._clamp(p_term + self._integral + d_term)
        self._last_time = t
        self._last_input = inp
        self._last_error = error
        return self._output
