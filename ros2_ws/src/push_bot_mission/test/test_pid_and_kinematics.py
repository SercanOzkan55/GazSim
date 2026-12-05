"""Unit tests for DiscretePID, angle wrapping, and proportional wheel-speed scaling."""

import math
import sys
import pathlib

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from push_bot_mission.pid_controller import DiscretePID, scale_diff_drive_cmd, wrap_angle


def test_wrap_angle_boundaries():
    assert abs(wrap_angle(0.0)) < 1e-9
    assert abs(wrap_angle(2.0 * math.pi)) < 1e-9
    assert abs(wrap_angle(math.pi + 0.1) - (-math.pi + 0.1)) < 1e-9
    assert abs(wrap_angle(-math.pi - 0.1) - (math.pi - 0.1)) < 1e-9


def test_pid_saturation_and_anti_windup():
    pid = DiscretePID(kp=2.0, ki=1.0, kd=0.0, u_min=-1.0, u_max=1.0)
    # Drive into positive saturation repeatedly
    for _ in range(50):
        u = pid.update(error=5.0, dt=0.05)
        assert u == 1.0
    # Because of conditional anti-windup, switching to negative error responds immediately
    u_rev = pid.update(error=-0.5, dt=0.05)
    assert u_rev < 0.0, f'Expected immediate negative response, got {u_rev}'


def test_proportional_scaling_preserves_curvature():
    v_req, w_req = 0.70, 1.40
    # Required right wheel: (0.70 + 0.15*1.40)/0.05 = 18.2 rad/s > 15.0 rad/s
    v_out, w_out = scale_diff_drive_cmd(v_req, w_req, max_wheel_rad_s=15.0)
    assert abs((v_out / w_out) - (v_req / w_req)) < 1e-6
    w_r = (v_out + 0.15 * w_out) / 0.05
    w_l = (v_out - 0.15 * w_out) / 0.05
    assert abs(w_r) <= 15.0 + 1e-6
    assert abs(w_l) <= 15.0 + 1e-6


if __name__ == '__main__':
    test_wrap_angle_boundaries()
    test_pid_saturation_and_anti_windup()
    test_proportional_scaling_preserves_curvature()
    print('ALL UNIT TESTS PASSED!')
