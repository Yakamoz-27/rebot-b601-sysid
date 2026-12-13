"""Run a parameter set on a reBot B601-RS: our tuned parameters or your own, from a script or your own project.

    from rebot_sysid.runner import MitRunner, SeeedArm
    run = MitRunner(SeeedArm(), "params/b601_rs_params.json")   # or your own JSON, or a dict
    run.enable()                                  # MIT mode, holds the current pose
    run.goto(q_target, seconds=6.0)               # smooth joint move (quintic)
    run.play(traj)                                # your joint trajectory: dict t, q (+ optional v, a), any rate
    run.goto(run.start_q, seconds=6.0)
    run.disable()
    run.save("my_run.npz")                        # same format as data/real_logs (for examples/identify_logs.py)

Every 8 ms (125 Hz, the rate the parameters were identified at) the runner samples the reference 5.5 ms ahead,
computes Kp, Kd and the feed-forward torque with rebot_sysid.FeedForward, sends one MIT command per joint and
feeds the slow bias estimator. It applies no project-specific limits: any gains and any parameter values
from the file are used as they are, and tracking errors are only recorded (see `tracking_events`), never a
reason to stop. What stays is what the hardware itself does (the motors clip torque to their own range).

Backends: SeeedArm (official Seeed SDK reBotArm_control_py + motorbridge, the 6 arm joints; the gripper is
not touched) or any object with enable(kp, kd), read() -> (q, temps or None), send(q, v, kp, kd, tau),
disable(). numpy only, apart from the dynamics model. Default: the MuJoCo model in sim/ with the end payload you
choose: payload="ours" (our TPU base + wrist camera on the stock gripper, 127 g), "none" (stock arm, gripper only)
or your own dict(mass=kg, com=[x, y, z] m in the gripper_end frame); or pass your own `dyn` with gravity(q) and
inverse(q, v, a).
"""
from __future__ import annotations

import json
import os
import time

import numpy as np

from .feedforward import COMMAND_LEAD_S, FeedForward

PERIOD_S = 0.008          # 125 Hz
MOVE_V = 0.002            # rad/s: below this on every joint (and no acceleration) the arm is holding
RECORD_ERR_RAD = 0.06     # tracking errors above this are recorded (only recorded)
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load_any(params):
    """A parameter dict, a path to a JSON file, or a name in params/ (e.g. "b601_rs_params")."""
    if isinstance(params, dict):
        return params
    path = params if str(params).endswith(".json") else os.path.join(REPO, "params", f"{params}.json")
    with open(path) as f:
        return json.load(f)


def quintic(q0, q1, seconds, dt=0.001):
    """Smooth joint move (zero velocity and acceleration at both ends)."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    n = max(2, int(round(seconds / dt)) + 1)
    t = np.linspace(0.0, seconds, n)
    x = t / seconds
    s, ds, dds = 10 * x**3 - 15 * x**4 + 6 * x**5, (30 * x**2 - 60 * x**3 + 30 * x**4) / seconds, \
        (60 * x - 180 * x**2 + 120 * x**3) / seconds**2
    d = q1 - q0
    return dict(t=t, q=q0 + np.outer(s, d), v=np.outer(ds, d), a=np.outer(dds, d))


def as_traj(traj):
    """Fill in velocity / acceleration of a user trajectory by differentiation when they are missing."""
    t = np.asarray(traj["t"], float)
    q = np.asarray(traj["q"], float)
    v = np.asarray(traj["v"], float) if traj.get("v") is not None else np.gradient(q, t, axis=0)
    a = np.asarray(traj["a"], float) if traj.get("a") is not None else np.gradient(v, t, axis=0)
    return dict(t=t - t[0], q=q, v=v, a=a)


class SeeedArm:
    """The 6 arm joints through the official Seeed SDK (github.com/Seeed-Projects/reBotArm_control_py)."""

    def __init__(self, hw_yaml=None):
        from reBotArm_control_py.actuator import RebotArm   # pip install the official SDK (and motorbridge)
        self.robot = RebotArm(hw_yaml)
        self.robot.connect()
        self.group = self.robot.arm

    def enable(self, kp, kd):
        self.group.mode_mit(kp=np.asarray(kp, float), kd=np.asarray(kd, float))
        self.group.enable()

    def read(self):
        q = np.asarray(self.group.get_positions(), float)
        temps = getattr(self.group, "get_temperatures", None)      # optional (not in every SDK version)
        try:
            temps = None if temps is None else np.asarray(temps(), float)
        except Exception:
            temps = None
        return q, temps

    def send(self, q, v, kp, kd, tau):
        self.group.send_mit(q, v, kp, kd, tau)

    def disable(self):
        self.group.disable()

    def close(self):
        try:
            self.robot.disconnect()
        except Exception:
            pass


class MitRunner:
    def __init__(self, backend, params="b601_rs_params", dyn=None, period_s=PERIOD_S, lead_s=COMMAND_LEAD_S,
                 use_temperatures=True, verbose=True, payload="ours"):
        self.backend, self.params = backend, load_any(params)
        if dyn is None:
            import sys
            sys.path.insert(0, os.path.join(REPO, "sim"))
            from model import Nominal                          # MuJoCo model of the arm + the chosen end payload
            dyn = Nominal(payload=payload)
        self.ff = FeedForward(self.params, dyn, command_lead_s=lead_s)
        self.period, self.lead, self.use_temps, self.verbose = period_s, lead_s, use_temperatures, verbose
        self.log = {k: [] for k in ("t", "q_cmd", "v_ref", "q_meas", "v_meas", "tau_ff", "kp", "kd")}
        self.tracking_events = []
        self.q_hold = None
        self.start_q = None
        self._q_prev = None
        self._v = np.zeros(6)
        self._t0 = None
        self._t_last = None
        self._open_event = None

    # ---------------------------------------------------------------- basic steps
    def _now(self):
        return time.perf_counter() - self._t0

    def _measure(self):
        q, temps = self.backend.read()
        now = self._now()
        if self._q_prev is not None and self._t_last is not None and now > self._t_last:
            raw = (q - self._q_prev) / (now - self._t_last)
            self._v = 0.7 * self._v + 0.3 * raw                # light smoothing (RobStride velocity is noisy)
        self._q_prev, self._t_last = q.copy(), now
        return q, self._v.copy(), (temps if self.use_temps else None)

    def _tick(self, q_ref, v_ref, a_ref, moving):
        q, v, temps = self._measure()
        kp, kd, v_des, tau, _ = self.ff.command(q_ref, v_ref, a_ref, q, v, moving=moving, temps=temps)
        self.backend.send(q_ref, v_des, kp, kd, tau)
        now = self._now()
        if self.ff.bias is not None:
            self.ff.bias.update(q_ref, q, v_ref, a_ref, kp, now, moving)
        L = self.log
        L["t"].append(now); L["q_cmd"].append(np.array(q_ref, float)); L["v_ref"].append(np.array(v_ref, float))
        L["q_meas"].append(q); L["v_meas"].append(v); L["tau_ff"].append(tau); L["kp"].append(kp); L["kd"].append(kd)
        err = np.abs((q_ref - np.asarray(v_ref) * self.lead) - q)
        j = int(np.argmax(err))
        if err[j] > RECORD_ERR_RAD and self._open_event is None:
            self._open_event = dict(start_s=round(now, 2), joint=j + 1, peak_rad=float(err[j]))
            self.tracking_events.append(self._open_event)
            if self.verbose:
                print(f"  note: J{j + 1} tracking error {np.degrees(err[j]):.1f} deg (recorded, motion continues)")
        elif self._open_event is not None:
            if err.max() > self._open_event["peak_rad"]:
                self._open_event.update(peak_rad=float(err.max()), joint=int(np.argmax(err)) + 1)
            if err.max() <= RECORD_ERR_RAD:
                self._open_event["end_s"] = round(now, 2)
                self._open_event = None
        return q

    def _sleep_until(self, k, t_start):
        rest = t_start + (k + 1) * self.period - self._now()
        if rest > 0:
            time.sleep(rest)

    # ---------------------------------------------------------------- public
    def enable(self, hold_s=1.0):
        """MIT mode with the hold gains, then hold the measured pose for hold_s. The full hold command
        (position, gains, gravity + ripple feed-forward) is computed before enabling and sent right after:
        a late first frame lets the motor act on a stale command and push the joint (0.4-0.7 deg seen on J1)."""
        self._t0 = time.perf_counter()
        q, _ = self.backend.read()
        q = np.asarray(q, float)
        self.start_q, self.q_hold = q.copy(), q.copy()
        kp, kd, _, tau, _ = self.ff.command(q, np.zeros(6), np.zeros(6), q, np.zeros(6), moving=False)
        self.backend.enable(kp, kd)
        self.backend.send(q, np.zeros(6), kp, kd, tau)
        self.hold(hold_s)

    def hold(self, seconds):
        t_start = self._now()
        for k in range(int(round(seconds / self.period))):
            self._tick(self.q_hold, np.zeros(6), np.zeros(6), moving=False)
            self._sleep_until(k, t_start)

    def play(self, traj, hold_after_s=0.5):
        """Follow a joint trajectory (dict t, q and optionally v, a; any sample rate). Starts at traj q[0]:
        move there first (goto) if the arm is elsewhere."""
        tr = as_traj(traj)
        t, Q, V, A = tr["t"], tr["q"], tr["v"], tr["a"]
        T = float(t[-1])
        t_start = self._now()
        k = 0
        while True:
            tau = k * self.period
            if tau > T:
                break
            ts = min(tau + self.lead, T)                         # reference sampled 5.5 ms ahead
            q_ref = np.array([np.interp(ts, t, Q[:, j]) for j in range(6)])
            v_ref = np.array([np.interp(ts, t, V[:, j]) for j in range(6)]) if ts < T else np.zeros(6)
            a_ref = np.array([np.interp(ts, t, A[:, j]) for j in range(6)]) if ts < T else np.zeros(6)
            moving = bool(np.max(np.abs(v_ref)) > MOVE_V)
            self._tick(q_ref, v_ref, a_ref, moving)
            self._sleep_until(k, t_start)
            k += 1
        self.q_hold = Q[-1].copy()
        self.hold(hold_after_s)

    def goto(self, q_target, seconds=6.0):
        q_now = self.q_hold if self.q_hold is not None else self.backend.read()[0]
        self.play(quintic(q_now, q_target, seconds))

    def disable(self):
        self.backend.disable()

    def save(self, path):
        """Save the run in the data/real_logs format (t, q_cmd, v_ref, q_meas, v_meas) + gains and feed-forward."""
        out = {k: np.asarray(v, np.float32 if k != "t" else np.float64) for k, v in self.log.items()}
        np.savez_compressed(path, **out)
        return path
