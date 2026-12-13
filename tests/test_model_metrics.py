"""Host model (payload choices, same model as the parameters) and the encoder-based metrics."""
import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
from model import Nominal  # noqa: E402
from rebot_sysid import metrics  # noqa: E402


def test_payload_changes_gravity_only():
    q = np.array([0, 1.35, 1.45, -0.7, 0, 0])
    g_ours, g_none = Nominal("ours").gravity(q), Nominal("none").gravity(q)
    assert g_ours[1] - g_none[1] == pytest.approx(-0.372, abs=0.01) and g_ours[2] - g_none[2] == pytest.approx(0.437, abs=0.01)
    assert np.allclose(Nominal("ours").tcp(q)[0], Nominal("none").tcp(q)[0])
    assert np.allclose(Nominal("0.12703,-0.1105,-0.04,-0.03077").gravity(q), g_ours)


def test_metrics_constant_offset():
    t = np.arange(0, 6, 0.008)
    p_ref = np.c_[100 * np.sin(0.5 * t), 50 * t, np.zeros_like(t)]
    sc = metrics.score(metrics.series(t, p_ref, p_ref + [0, 0, 0.4]))
    assert sc["overall"]["path"] == pytest.approx(0.4, abs=0.02)
    assert sc["overall"]["steady"] == pytest.approx(0.4, abs=0.02) and sc["overall"]["jitter"] < 0.02
