"""Mid-band angle-periodic torques from run logs (2026-12-13): gear-mesh periods and a low-order J2 position map.

Works on the data/real_logs format (t, q_cmd, v_ref, q_meas, v_meas; reference = q_cmd - v_ref * 5.5 ms) and the
parameter file each run used. Method (docs/zh/method.md step 4b):

  disturbance d_j = (M(q) e_dd)_j + armature_j e_dd_j + Kp_j e_j + Kd_j e_d_j,   e = q_meas - q_ref
      the torque that acted on the joint besides the commanded one; at 1-4 Hz the inertia term is as large as
      Kp e, so it cannot be left out. Kp, Kd are the scheduled values of the run's parameter file.
  scan()        per-direction amplitude of cos/sin(N q) over N cycles per joint turn (peaks that stay at the
                same N for every speed are angle-periodic and can be fed forward)
  fit_dir()     the forward / reverse components at one N (amplitude, phase); compare them across runs
  gear_entry()  -> a `gear_ripple` entry: compensation = minus the disturbance, split into the part that does
                not depend on direction and the part that flips with it
  slow_need()   slowly varying torque the joint still needs = slow bias estimator output - low-passed d
                (the estimator is replayed from the log with rebot_sysid.SlowBias)
  posmap_fit()  low-order Fourier map of that need over the joint angle, per direction (J2 position map)
"""
from __future__ import annotations

import json
import os

import numpy as np

from .feedforward import COMMAND_LEAD_S, GainSchedule, GearRipple, SlowBias

BAND = (0.04, 0.3)                     # rad/s, the mid band the terms act in
BAND_SPEEDS = [0.0, 0.02, 0.04, 0.3, 0.4]
BAND_WEIGHT = [0.0, 0.0, 1.0, 1.0, 0.0]
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def moving_average(x, n):
    x = np.asarray(x, float)
    if n <= 1:
        return x.copy()
    k = np.ones(n) / n
    if x.ndim == 1:
        num, den = np.convolve(x, k, mode="same"), np.convolve(np.ones(len(x)), k, mode="same")
        return num / den
    return np.column_stack([moving_average(x[:, j], n) for j in range(x.shape[1])])


def load_log(path, params=None):
    """A data/real_logs run + the parameter file it used (from data/real_logs/index.json unless given)."""
    d = np.load(path)
    t = d["t"].astype(float)
    q_cmd, v_ref = d["q_cmd"].astype(float), d["v_ref"].astype(float)
    log = dict(name=os.path.splitext(os.path.basename(path))[0], t=t - t[0], q_cmd=q_cmd, v_ref=v_ref,
               q_ref=q_cmd - v_ref * COMMAND_LEAD_S, q_meas=d["q_meas"].astype(float))
    if params is None:
        idx = os.path.join(os.path.dirname(path), "index.json")
        if os.path.exists(idx):
            runs = {r["file"]: r for r in json.load(open(idx))["runs"]}
            r = runs.get(os.path.basename(path))
            if r:
                params = os.path.join(os.path.dirname(path), r["params"])
    if isinstance(params, str):
        params = json.load(open(params))
    log["params"] = params or {}
    return log


def disturbance(log, dyn, detrend_s=2.0, smooth_n=5):
    """Per-sample disturbance torque (6 joints), its high-passed version and the high-passed error in steps."""
    t, q_ref, v_ref, q = log["t"], log["q_ref"], log["v_ref"], log["q_meas"]
    p = log["params"]
    e = q - q_ref
    es = moving_average(e, smooth_n)
    ed = np.gradient(es, t, axis=0)
    edd = np.gradient(ed, t, axis=0)
    arm = np.asarray(p.get("armature_kgm2", [0.0] * 6), float)
    sched = GainSchedule(p)
    kp, kd = np.zeros_like(e), np.zeros_like(e)
    for i in range(len(t)):
        moving = bool(np.max(np.abs(v_ref[i])) > 0.002)
        kp[i], kd[i] = sched.gains(v_ref[i], moving)
    inert = np.array([dyn.inverse(q_ref[i], np.zeros(6), edd[i]) - dyn.gravity(q_ref[i]) for i in range(len(t))])
    d = inert + arm * edd + kp * es + kd * ed
    dt = float(np.median(np.diff(t)))
    w = max(3, int(round(detrend_s / dt)))
    step = 8 * np.pi / 65536
    return dict(d=d, d_hp=d - moving_average(d, w), e_hp=(e - moving_average(e, w)) / step, e=e, kp=kp, kd=kd,
                ed=ed, edd=edd, inert=inert)


def mid_mask(v_ref, joint, band=BAND):
    s = np.abs(v_ref[:, joint])
    return (s > band[0]) & (s < band[1])


def _fit(q, y, N):
    A = np.c_[np.cos(N * q), np.sin(N * q)]
    return np.linalg.lstsq(A, y, rcond=None)[0]


def fit_dir(q, y, sign, N, mask=None):
    """(forward c, s), (reverse c, s) of y ~ c cos(N q) + s sin(N q), each direction on its own."""
    mask = np.ones(len(q), bool) if mask is None else mask
    return _fit(q[mask & (sign > 0)], y[mask & (sign > 0)], N), _fit(q[mask & (sign < 0)], y[mask & (sign < 0)], N)


def polar(c):
    return float(np.hypot(*c)), float(np.degrees(np.arctan2(c[1], c[0])))


def scan(q, y, sign, Ns, mask=None, top=3, min_sep=4.0):
    """Per-direction amplitude at every N (weighted by the share of samples), and the strongest separated peaks."""
    mask = np.ones(len(q), bool) if mask is None else mask
    amp = []
    for N in Ns:
        a = 0.0
        for s in (1, -1):
            m = mask & (sign == s)
            if m.sum() > 50:
                a += np.hypot(*_fit(q[m], y[m], N)) * m.sum() / mask.sum()
        amp.append(a)
    amp = np.asarray(amp)
    peaks = []
    for i in np.argsort(amp)[::-1]:
        if all(abs(Ns[i] - p) > min_sep for p, _ in peaks):
            peaks.append((float(Ns[i]), float(amp[i])))
        if len(peaks) == top:
            break
    return amp, peaks


def gear_entry(joint, cycles, fits, lead_s=0.008, scale=1.0):
    """fits: {harmonic k: (forward (c, s), reverse (c, s)) of the disturbance at k * cycles}.
    Returns a gear_ripple entry whose torque is minus the disturbance inside the mid band."""
    terms, dterms = [], []
    for k, (cf, cr) in sorted(fits.items()):
        C, F = (np.asarray(cf) + np.asarray(cr)) / 2, (np.asarray(cf) - np.asarray(cr)) / 2
        terms.append([int(k), round(float(-scale * C[0]), 4), round(float(-scale * C[1]), 4)])
        dterms.append([int(k), round(float(-scale * F[0]), 4), round(float(-scale * F[1]), 4)])
    return dict(joint=int(joint), cycles_per_rev=float(cycles), lead_s=lead_s, terms=terms, dir_terms=dterms,
                speeds_rad_s=list(BAND_SPEEDS), weight=list(BAND_WEIGHT))


def deployed_disturbance(params, joint, cycles, k=1):
    """The disturbance (forward, reverse) that a parameter file's gear_ripple entry compensates (= minus its torque)."""
    for e in params.get("gear_ripple", []):
        if e["joint"] == joint and abs(e["cycles_per_rev"] - cycles / k) < 1e-6:
            C = next((np.array(t[1:]) for t in e.get("terms", []) if t[0] == k), np.zeros(2))
            F = next((np.array(t[1:]) for t in e.get("dir_terms", []) if t[0] == k), np.zeros(2))
            return -(C + F), -(C - F)
    return None


def slow_need(log, dyn, dist=None, window_s=0.25, add_gear=True):
    """Slowly varying torque each joint still needs: replayed slow-bias estimator output minus the low-passed
    disturbance, averaged over window_s. With add_gear, the mid-band gear / position feed-forward the run already
    had is added back, so the result is the total need (comparable between runs with and without the terms)."""
    t, q_ref, v_ref, q = log["t"], log["q_ref"], log["v_ref"], log["q_meas"]
    p = log["params"]
    dist = dist or disturbance(log, dyn)
    bias = np.zeros_like(q)
    if p.get("slow_bias"):
        sb = SlowBias(p["slow_bias"])
        a_ref = np.gradient(v_ref, t, axis=0)
        for i in range(len(t)):
            moving = bool(np.max(np.abs(v_ref[i])) > 0.002)
            sb.update(log["q_cmd"][i], q[i], v_ref[i], a_ref[i], dist["kp"][i], t[i], moving)
            bias[i] = sb.torque(v_ref[i])
    need = bias - dist["d"]
    if add_gear and p.get("gear_ripple"):
        g = GearRipple(p["gear_ripple"])
        v_meas = np.gradient(q, t, axis=0)
        need = need + np.array([g.torque(q[i], v_meas[i], v_ref[i]) for i in range(len(t))])
    dt = float(np.median(np.diff(t)))
    return moving_average(need, max(3, int(round(window_s / dt))))


def posmap_features(q, sign, order=2):
    cols = [np.ones_like(q), sign]
    for k in range(1, order + 1):
        cols += [np.cos(k * q), np.sin(k * q), sign * np.cos(k * q), sign * np.sin(k * q)]
    return np.column_stack(cols)


def remove_direction_means(y, sign):
    y = y.copy()
    for s in (1, -1):
        m = sign == s
        if m.any():
            y[m] -= y[m].mean()
    return y


def posmap_fit(q, y, sign, order=2, ridge=1e-3):
    """Coefficients [const, dir_const, (c_k, s_k, dc_k, ds_k) for k = 1..order] of the need over the angle."""
    X = posmap_features(q, sign, order)
    return np.linalg.solve(X.T @ X + ridge * len(y) * np.eye(X.shape[1]), X.T @ y)


def posmap_predict(c, q, sign, order=2):
    return posmap_features(q, sign, order) @ c


def posmap_entry(joint, c, q_window, scale=0.8, order=2):
    c = scale * np.asarray(c)
    return dict(joint=int(joint), cycles_per_rev=1.0, lead_s=0.0,
                terms=[[k, round(float(c[2 + 4 * (k - 1)]), 4), round(float(c[3 + 4 * (k - 1)]), 4)] for k in range(1, order + 1)],
                dir_terms=[[k, round(float(c[4 + 4 * (k - 1)]), 4), round(float(c[5 + 4 * (k - 1)]), 4)] for k in range(1, order + 1)],
                const=round(float(c[0]), 4), dir_const=round(float(c[1]), 4),
                q_window=[round(float(q_window[0]), 2), round(float(q_window[1]), 2)],
                speeds_rad_s=list(BAND_SPEEDS), weight=list(BAND_WEIGHT))
