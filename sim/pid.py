"""Discrete PID controller.

Implements the standard parallel-form PID law:

    u(t) = Kp*e(t) + Ki*∫e dt + Kd*de/dt

with two practical refinements used on real hardware:

  * Anti-windup: the integral accumulator is clamped to a configurable
    limit so it cannot grow without bound while the actuator saturates.

  * Derivative on measurement: the derivative term acts on the negative
    change in the *measured* value rather than on the error. This avoids
    "derivative kick" — a large transient spike whenever the setpoint
    changes abruptly (e.g. a step command).
"""

from dataclasses import dataclass, field


@dataclass
class PID:
    Kp: float = 1.0
    Ki: float = 0.0
    Kd: float = 0.0
    dt: float = 0.001
    integ_limit: float = 10.0   # anti-windup clamp on the integral term
    output_limit: float = None  # optional actuator saturation (symmetric)

    _integral: float = field(default=0.0, init=False)
    _prev_meas: float = field(default=0.0, init=False)
    _initialized: bool = field(default=False, init=False)

    def reset(self):
        self._integral = 0.0
        self._prev_meas = 0.0
        self._initialized = False

    def step(self, setpoint, measurement):
        """Compute the control output for one tick.

        Args:
            setpoint: desired value.
            measurement: current measured value.
        Returns:
            control output u.
        """
        error = setpoint - measurement

        # Proportional
        p = self.Kp * error

        # Integral with anti-windup clamp
        self._integral += error * self.dt
        self._integral = max(-self.integ_limit, min(self.integ_limit, self._integral))
        i = self.Ki * self._integral

        # Derivative on measurement (avoids derivative kick on setpoint steps).
        # On the very first call we have no previous measurement, so d = 0.
        if not self._initialized:
            d_meas = 0.0
            self._initialized = True
        else:
            d_meas = (measurement - self._prev_meas) / self.dt
        d = -self.Kd * d_meas
        self._prev_meas = measurement

        u = p + i + d
        if self.output_limit is not None:
            u = max(-self.output_limit, min(self.output_limit, u))
        return u
