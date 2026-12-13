"""The mid-band identification recovers known periodic terms from synthetic data."""
import numpy as np

from rebot_sysid import periodic as P


def test_fit_dir_and_entry_recover_amplitude_phase():
    rng = np.random.default_rng(1)
    q = rng.uniform(0.5, 1.9, 40000)
    s = np.where(rng.random(40000) < 0.5, 1.0, -1.0)
    C, F = np.array([0.04, -0.02]), np.array([0.08, 0.05])
    A = np.c_[np.cos(96 * q), np.sin(96 * q)]
    y = A @ C + s * (A @ F) + rng.normal(0, 0.05, len(q))
    cf, cr = P.fit_dir(q, y, s, 96.0)
    assert np.allclose(cf, C + F, atol=0.004) and np.allclose(cr, C - F, atol=0.004)
    e = P.gear_entry(1, 96.0, {1: (cf, cr)})
    assert np.allclose(e["terms"][0][1:], -C, atol=0.004) and np.allclose(e["dir_terms"][0][1:], -F, atol=0.004)
    assert e["weight"][0] == 0.0 and e["weight"][-1] == 0.0
    _, peaks = P.scan(q, y, s, np.arange(80, 112, 1.0))
    assert peaks[0][0] == 96.0


def test_posmap_fit_and_entry():
    rng = np.random.default_rng(2)
    q = rng.uniform(0.6, 1.9, 20000)
    s = np.where(rng.random(20000) < 0.5, 1.0, -1.0)
    truth = 0.05 * np.cos(q) - 0.1 * np.cos(2 * q) + s * 0.06 * np.sin(q)
    y = P.remove_direction_means(truth + rng.normal(0, 0.005, len(q)), s)
    c = P.posmap_fit(q, y, s)
    pred = P.posmap_predict(c, q, s)
    ceiling = np.var(P.remove_direction_means(truth, s)) / np.var(y)      # what noise-free data could explain
    assert 1 - np.var(y - pred) / np.var(y) > 0.95 * ceiling
    e = P.posmap_entry(1, c, (0.6, 1.9))
    assert e["cycles_per_rev"] == 1.0 and e["q_window"] == [0.6, 1.9]
