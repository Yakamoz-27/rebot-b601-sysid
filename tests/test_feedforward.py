"""Feed-forward terms behave as documented (mid-band only, direction, angle window, temperature)."""
import numpy as np
import pytest

from rebot_sysid import load_params
from rebot_sysid.feedforward import GearRipple, Ripple, FeedForward

BAND = dict(speeds_rad_s=[0.0, 0.02, 0.04, 0.3, 0.4], weight=[0.0, 0.0, 1.0, 1.0, 0.0])


def gear_tau(entry, q, v_ref):
    g = GearRipple([entry])
    qq, vv = np.zeros(6), np.zeros(6)
    qq[entry["joint"]], vv[entry["joint"]] = q, v_ref
    return g.torque(qq, np.zeros(6), vv)[entry["joint"]]


def test_gear_zero_outside_band_and_direction_flip():
    e = dict(joint=2, cycles_per_rev=96.0, lead_s=0.0, terms=[[1, -0.08, 0.017]], dir_terms=[[1, 0.059, -0.117]], **BAND)
    for v in (0.0, 0.01, 0.02, 0.4, 0.9):
        assert gear_tau(e, 1.0, v) == 0.0
    a = 96.0 * 1.0
    c, d = -0.08 * np.cos(a) + 0.017 * np.sin(a), 0.059 * np.cos(a) - 0.117 * np.sin(a)
    assert gear_tau(e, 1.0, 0.1) == pytest.approx(c + np.tanh(10) * d)
    assert gear_tau(e, 1.0, -0.1) == pytest.approx(c - np.tanh(10) * d)
    assert gear_tau(e, 1.0, 0.35) == pytest.approx(0.5 * (c + np.tanh(35) * d))


def test_position_map_window():
    e = dict(joint=1, cycles_per_rev=1.0, lead_s=0.0, terms=[[1, 0.05, 0.0]], dir_terms=[], const=0.01,
             q_window=[0.6, 1.9], **BAND)
    assert gear_tau(e, 1.2, 0.1) == pytest.approx(0.01 + 0.05 * np.cos(1.2))
    assert gear_tau(e, 1.95, 0.1) == pytest.approx(0.5 * (0.01 + 0.05 * np.cos(1.95)))
    assert gear_tau(e, 2.1, 0.1) == 0.0 and gear_tau(e, 0.4, 0.1) == 0.0


def test_ripple_temperature_only_in_band():
    r = Ripple([dict(joint=1, cycles_per_rev=126.0, lead_s=0.0, terms=[[1, 0.5, 0.0]],
                     temp_gain=dict(harmonics=[1], alpha_per_c=0.02, t0_c=37.0, **BAND))])
    q, v = np.zeros(6), np.zeros(6)
    vr, T = np.zeros(6), np.full(6, 47.0)
    vr[1] = 0.1
    assert r.torque(q, v, vr, None, T)[1] == pytest.approx(0.5 * 1.2)
    vr[1] = 0.5
    assert r.torque(q, v, vr, None, T)[1] == pytest.approx(0.5)
    vr[1] = 0.1
    assert r.torque(q, v, vr, None, None)[1] == pytest.approx(0.5)     # no temperature -> no correction


def test_parameter_file_loads_and_commands_are_finite():
    class Dyn:
        def gravity(self, q):
            return np.zeros(6)

        def inverse(self, q, v, a):
            return np.asarray(a, float)
    ff = FeedForward(load_params("b601_rs_params"), Dyn())
    rng = np.random.default_rng(0)
    for _ in range(200):
        q, v, a = rng.uniform(-1, 2, 6), rng.normal(0, 0.3, 6), rng.normal(0, 2, 6)
        kp, kd, vd, tau, parts = ff.command(q, v, a, q, v, temps=rng.uniform(25, 65, 6))
        assert np.all(np.isfinite(tau)) and np.all(kp > 0) and np.all(kd > 0)
        assert set(parts) >= {"gravity", "friction", "ripple", "gear"}
