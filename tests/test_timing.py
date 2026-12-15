"""rebot_sysid.timing recovers known shifts (feedback age, early / late joints)."""
import numpy as np
import pytest

from rebot_sysid import timing


def _traj(n=4000, dt=0.008):
    t = np.arange(n) * dt
    q = np.column_stack([0.5 * np.sin(0.7 * t + k) + 0.2 * np.sin(1.9 * t + 2 * k) for k in range(6)])
    v = np.gradient(q, t, axis=0)
    return t, q, v


def _delay(t, q, d):
    return np.column_stack([np.interp(t - d, t, q[:, j]) for j in range(q.shape[1])])


def test_feedback_age_recovered():
    t, q_true, v = _traj()
    age = np.array([7.25, 6.75, 6.5, 6.25, 6.0, 5.75]) / 1000
    q_log = np.column_stack([np.interp(t - age[j], t, q_true[:, j]) for j in range(6)])
    got = timing.feedback_age(t, q_log, q_true, v)
    assert np.allclose(got, age, atol=0.25e-3)


def test_true_lag_sign_and_size():
    t, q_nom, v = _traj()
    lead = 0.0055
    q_cmd = _delay(t, q_nom, -lead)                 # command = nominal sampled 5.5 ms ahead
    early = _delay(t, q_nom, -0.004)                # joints 4 ms ahead of the plan
    late = _delay(t, q_nom, 0.003)                  # joints 3 ms late
    assert np.allclose(timing.true_lag(t, q_cmd, v, early, lead), -0.004, atol=0.3e-3)
    assert np.allclose(timing.true_lag(t, q_cmd, v, late, lead), 0.003, atol=0.3e-3)


def test_shift_forward_undoes_age():
    t, q_true, v = _traj()
    q_log = _delay(t, q_true, 0.0065)
    back = timing.shift_forward(t, q_log, 0.0065)
    m = slice(10, -10)
    assert np.abs(back[m] - q_true[m]).max() == pytest.approx(0.0, abs=1e-4)
