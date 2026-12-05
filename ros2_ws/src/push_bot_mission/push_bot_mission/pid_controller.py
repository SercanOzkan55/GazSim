"""
Discrete-Time PID Controller & Differential-Drive Kinematic Utilities.

Directly implements course theory from:
  - Week 7 (Control Theory): Discrete-time PID, saturation clamping,
    conditional-integration anti-windup, and heading angle wrapping.
  - Week 8 (Kinematics): Differential-drive inverse kinematics with
    proportional wheel-speed scaling to preserve turning curvature.
"""

import math


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to [-pi, +pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class DiscretePID:
    """Discrete-time PID controller with output clamping and conditional anti-windup."""

    def __init__(
        self,
        kp: float,
        ki: float = 0.0,
        kd: float = 0.0,
        u_min: float = -1.0,
        u_max: float = 1.0,
        deriv_alpha: float = 0.3,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.u_min = u_min
        self.u_max = u_max
        self.deriv_alpha = deriv_alpha

        self._integral = 0.0
        self._prev_error = 0.0
        self._filtered_deriv = 0.0
        self._initialized = False

    def reset(self):
        self._integral = 0.0
        self._prev_error = 0.0
        self._filtered_deriv = 0.0
        self._initialized = False

    def update(self, error: float, dt: float) -> float:
        if dt <= 1e-6:
            return clamp(self.kp * error, self.u_min, self.u_max)

        if not self._initialized:
            raw_deriv = 0.0
            self._initialized = True
        else:
            raw_deriv = (error - self._prev_error) / dt

        # First-order low-pass filter on derivative term to suppress measurement noise
        self._filtered_deriv = (
            self.deriv_alpha * raw_deriv + (1.0 - self.deriv_alpha) * self._filtered_deriv
        )

        p_term = self.kp * error
        d_term = self.kd * self._filtered_deriv
        candidate_integral = self._integral + error * dt
        u_unsat = p_term + self.ki * candidate_integral + d_term
        u_sat = clamp(u_unsat, self.u_min, self.u_max)

        # Conditional integration anti-windup: integrate only when unsaturated
        # or when the error drives the output back out of saturation
        if u_unsat == u_sat or (u_sat == self.u_max and error < 0.0) or (
            u_sat == self.u_min and error > 0.0
        ):
            self._integral = candidate_integral

        self._prev_error = error
        return u_sat


def scale_diff_drive_cmd(
    v: float,
    w: float,
    wheel_radius: float = 0.05,
    wheel_separation: float = 0.30,
    max_linear: float = 0.80,
    max_angular: float = 1.50,
    max_wheel_rad_s: float = 15.0,
) -> tuple[float, float]:
    """
    Enforce wheel-speed and body-speed limits using proportional scaling
    so the turning curvature (v / w) is preserved (Week 8, Slide 22 & 40).
    """
    # Compute required right and left wheel angular speeds [rad/s]
    w_r = (v + 0.5 * wheel_separation * w) / wheel_radius
    w_l = (v - 0.5 * wheel_separation * w) / wheel_radius

    scale = max(
        1.0,
        abs(w_r) / max_wheel_rad_s,
        abs(w_l) / max_wheel_rad_s,
        abs(v) / max_linear if max_linear > 0.0 else 1.0,
        abs(w) / max_angular if max_angular > 0.0 else 1.0,
    )
    return v / scale, w / scale
