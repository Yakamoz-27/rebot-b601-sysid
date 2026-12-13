"""MitRunner: 125 Hz loop, own parameters / trajectories, recording instead of stopping, saved log format."""
import time

import numpy as np

from rebot_sysid.runner import MitRunner, quintic


class FakeArm:
    def __init__(self):
        self.q, self.cmd, self.sent, self.enabled = np.zeros(6), np.zeros(6), 0, False

    def enable(self, kp, kd):
        self.enabled = True

    def read(self):
        self.q = self.q + 0.3 * (self.cmd - self.q)
        return self.q.copy(), None

    def send(self, q, v, kp, kd, tau):
        assert self.enabled and np.all(np.isfinite(tau))
        self.cmd, self.sent = np.array(q), self.sent + 1

    def disable(self):
        self.enabled = False


class NoDyn:
    def gravity(self, q):
        return np.zeros(6)

    def inverse(self, q, v, a):
        return np.zeros(6)


def test_runner_loop(tmp_path):
    arm = FakeArm()
    params = {"mit_kp": [100] * 6, "mit_kd": [5] * 6}                 # a user's own minimal parameter set
    run = MitRunner(arm, params, dyn=NoDyn(), verbose=False)
    t0 = time.perf_counter()
    run.enable(hold_s=0.1)
    run.goto(np.full(6, 0.2), seconds=0.4)
    arm.q[1] += 0.2                                                    # a disturbance: recorded, not a stop
    run.hold(0.1)
    run.play(quintic(np.full(6, 0.2), np.zeros(6), 0.3))
    run.disable()
    rate = arm.sent / (time.perf_counter() - t0)
    assert 100 < rate < 135 and not arm.enabled
    assert run.tracking_events and run.tracking_events[0]["joint"] == 2
    d = np.load(run.save(str(tmp_path / "r.npz")))
    assert {"t", "q_cmd", "v_ref", "q_meas", "v_meas"} <= set(d.keys())
