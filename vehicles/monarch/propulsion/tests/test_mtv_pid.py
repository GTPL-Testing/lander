import importlib.util
import sys

import pytest

from conftest import PROPULSION_DIR

_spec = importlib.util.spec_from_file_location("dynamic_pid", PROPULSION_DIR / "mtv-sim" / "dynamic_pid.py")
dp = importlib.util.module_from_spec(_spec)
sys.modules["dynamic_pid"] = dp
_spec.loader.exec_module(dp)


def make(**kw):
    args = dict(kp=0.0, ki=0.0, kd=0.0, setpoint=40.0, output_min=-20.0, output_max=20.0)
    args.update(kw)
    pid = dp.PIDController(**args)
    pid.reset(0.0)
    return pid


def test_no_derivative_kick_on_setpoint_step():
    pid = make(kd=1.0)
    pid.update(measurement=40.0, dt=0.05)
    out = pid.update(measurement=40.0, dt=0.05, setpoint=45.0)
    assert out["derivative"] == 0.0
    assert out["output"] == 0.0


def test_derivative_on_measurement():
    pid = make(kd=1.0)
    pid.update(measurement=40.0, dt=0.1)
    out = pid.update(measurement=41.0, dt=0.1)
    assert out["derivative"] == pytest.approx(-10.0)


def test_integral_does_not_wind_up_behind_rate_limit():
    pid = make(ki=1.0, rate_limit_pct_per_s=1.0)
    dt = 0.1
    for _ in range(50):  # constant +10 bar error, output limited to 0.1 %/step
        out = pid.update(measurement=30.0, dt=dt)
    # Output ramps at the rate limit and the integral tracks it (ki = 1).
    assert out["output"] == pytest.approx(5.0)
    assert out["integral"] == pytest.approx(5.0)
    # Old code let the integral climb to 20 (the output limit) while the output
    # was only 5, so it had to unwind first. Reversing the error now
    # reverses the output immediately instead of waiting to unwind.
    out = pid.update(measurement=50.0, dt=dt)
    assert out["output"] < 5.0


def test_integral_not_pulled_negative_by_large_proportional_term():
    pid = make(kp=10.0, ki=1.0)
    out = pid.update(measurement=30.0, dt=0.1)  # P term 100 >> limit 20
    assert out["output"] == 20.0
    assert out["integral"] >= 0.0


def test_output_respects_limits():
    pid = make(kp=100.0)
    assert pid.update(measurement=0.0, dt=0.1)["output"] == 20.0
    assert pid.update(measurement=100.0, dt=0.1)["output"] == -20.0
