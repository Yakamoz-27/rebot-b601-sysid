"""Time base of encoder feedback: how old the logged position is, and the true joint timing.

What we found on our arm (2026-12-15, data/real_logs/dev460_* and high201_*): the position a host
controller logs next to each MIT command is often NOT the position at that instant. With MotorBridge's
RobStride active reports, the host reads a cached value at every send, and that value was a constant
5.75-7.25 ms old (J6 ... J1; +~0.5 ms more counting CAN / USB latency) in every one of 209 runs.

Consequences, if you compare logged positions with the command in time:
  * every joint looks ~6-7 ms late although it is not; a time-shift scan of logged data measures
    "delay" = true delay + feedback age;
  * Kp x (logged error) contains Kp * v * age, which a regression reads as viscous friction
    ("viscous ~ Kp x 4-6 ms") - compensating it pushes the real joints AHEAD of the plan;
  * an online estimator aligned only by the command lead learns the same artefact.
Contour metrics (path / steady deviation: distance to the planned path) are almost unaffected
(<= 1 %), because a common time shift moves the point along the path, not off it.

Fix: use true-time positions. If you log the raw CAN frames, interpolate their positions to the send
times (our logs carry them as `q_true`); otherwise measure the age once and shift the logged series.
"""
from __future__ import annotations

import numpy as np


def time_shift(t, q_ref, q, v, lo_ms=-15.0, hi_ms=25.0, step_ms=0.25, v_min=0.05):
    """Per joint, the shift d (s) that minimises RMS(q(t) - q_ref(t - d)) over moving samples.
    d > 0: q follows q_ref d seconds late; d < 0: q runs ahead. NaN for joints that barely move."""
    t = np.asarray(t, float)
    shifts = np.arange(lo_ms, hi_ms + 1e-9, step_ms) / 1000.0
    out = np.full(q.shape[1], np.nan)
    inside = (t > t[0] + abs(lo_ms) / 1000 + 0.05) & (t < t[-1] - hi_ms / 1000 - 0.05)
    for j in range(q.shape[1]):
        m = inside & (np.abs(v[:, j]) > v_min)
        if m.sum() < 200:
            continue
        rms = [np.mean((q[m, j] - np.interp(t[m] - d, t, q_ref[:, j])) ** 2) for d in shifts]
        out[j] = shifts[int(np.argmin(rms))]
    return out


def feedback_age(t, q_logged, q_true, v, max_ms=20.0, step_ms=0.25):
    """How old the logged position is: shift a such that q_logged(t) ~ q_true(t - a), per joint (s)."""
    return time_shift(t, q_true, q_logged, v, lo_ms=-5.0, hi_ms=max_ms, step_ms=step_ms)


def true_lag(t, q_cmd, v_ref, q, command_lead_s=0.0055):
    """Joint timing against the NOMINAL reference q_cmd - v_ref * lead (s); negative = ahead of the plan."""
    return time_shift(t, np.asarray(q_cmd) - np.asarray(v_ref) * command_lead_s, q, v_ref)


def shift_forward(t, q_logged, age_s):
    """True-time estimate from a logged series with a known per-joint age: q(t) ~ q_logged(t + age)."""
    t = np.asarray(t, float)
    age = np.broadcast_to(np.asarray(age_s, float), (q_logged.shape[1],))
    return np.column_stack([np.interp(t + age[j], t, q_logged[:, j]) for j in range(q_logged.shape[1])])
