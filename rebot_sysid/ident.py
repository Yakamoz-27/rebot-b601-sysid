"""System identification from ordinary run logs (numpy only).

Everything here works on arrays sampled at the command rate (8 ms on the real arm):
  t        (N,)    time, s
  q_ref    (N, 6)  planned joint position at the NOMINAL time (command minus v_ref * lead)
  v_ref    (N, 6)  planned joint velocity,  a_ref (N, 6) planned acceleration
  q_meas   (N, 6)  joint position reported by the motor (16-bit MIT feedback)
  kp, kd   (N, 6)  gains actually used for each command (after speed scheduling)

Core identity (single joint, slow part of the error):
    Kp * e_slow  =  torque the feed-forward is still missing        (e = q_ref - q_meas)
It is linear in the feed-forward parameters, so every run is a batch of regression samples.
"""
from __future__ import annotations

import numpy as np

STEP_RAD = 8 * np.pi / 65536
MAX_PERIOD_S = 6.0


def moving_average(x, n):
    """Centred moving average along axis 0; ends use the available samples (no zero padding)."""
    x = np.asarray(x, float)
    k = np.ones(int(n))
    one = x.ndim == 1
    x2 = x[:, None] if one else x
    num = np.stack([np.convolve(x2[:, i], k, mode="same") for i in range(x2.shape[1])], 1)
    den = np.convolve(np.ones(len(x2)), k, mode="same")[:, None]
    out = num / den
    return out[:, 0] if one else out


# ---------------------------------------------------------------- timing ---------------------------
def lag_scan(t, q_cmd, q_meas, v_ref, max_ms=15.0, step_ms=0.25, v_min=0.05):
    """Delay between command and encoder per joint: the shift d that minimises
    RMS(q_meas(t) - q_cmd(t - d)) over moving samples. Several joints sharing the same d
    (independent of Kp, motor type and load) means a timing effect, not dynamics."""
    shifts = np.arange(0.0, max_ms + 1e-9, step_ms) / 1000.0
    out = []
    for j in range(q_cmd.shape[1]):
        m = np.abs(v_ref[:, j]) > v_min
        if m.sum() < 50:
            out.append((np.nan, None))
            continue
        rms = [np.sqrt(np.mean((q_meas[m, j] - np.interp(t[m] - d, t, q_cmd[:, j])) ** 2)) for d in shifts]
        out.append((float(shifts[int(np.argmin(rms))]), np.asarray(rms)))
    return out


# ---------------------------------------------------------------- ripple ---------------------------
def detrend_period(x, t, w):
    """x minus its centred mean over exactly one ripple period 2 pi / |w| (w = N * v, rad/s).
    Keeps every ripple harmonic at full size and removes the slow deviation. NaN where the
    window is not usable (period > 6 s, or the joint turns around inside the window).
    Do NOT use a fixed high-pass instead: a 0.5 s window keeps only ~10 % of a 0.6 s ripple."""
    dt = float(np.median(np.diff(t)))
    n = len(x)
    h = np.full(n, -1)
    ok = np.abs(w) > 2 * np.pi / MAX_PERIOD_S
    h[ok] = np.clip(np.round(np.pi / (np.abs(w[ok]) * dt)).astype(int), 1, int(MAX_PERIOD_S / 2 / dt))
    c = np.r_[0.0, np.cumsum(x)]
    pos = np.r_[0, np.cumsum(w > 0)]
    i = np.arange(n)
    lo, hi = np.clip(i - h, 0, n - 1), np.clip(i + h, 0, n - 1)
    cnt = np.maximum(hi - lo + 1, 1)
    mean = (c[hi + 1] - c[lo]) / cnt
    npos = pos[hi + 1] - pos[lo]
    good = ok & ((npos == cnt) | (npos == 0)) & (i - h >= 0) & (i + h < n)
    out = x - mean
    out[~good] = np.nan
    return out


def ripple_residual(t, q_ref, v_ref, q_meas, kp, kd, joint, cycles, lead_s=0.008):
    """Torque the PD still supplied at the ripple frequency: -(Kp e + Kd de/dt) of the period-
    detrended error (e = q_meas - q_ref). Returns (theta_electrical, residual, v) on usable samples."""
    e = q_meas[:, joint] - q_ref[:, joint]
    ed = np.gradient(e, t)
    w = cycles * v_ref[:, joint]
    y = -(kp[:, joint] * detrend_period(e, t, w) + kd[:, joint] * detrend_period(ed, t, w))
    th = cycles * (q_meas[:, joint] + v_ref[:, joint] * lead_s)
    m = np.isfinite(y)
    return th[m], y[m], v_ref[m, joint]


def fit_harmonics(theta, y, harmonics=(1, 2), weight=None):
    """Least squares y ~ sum_k c_k cos(k theta) + s_k sin(k theta). Returns [[k, c, s], ...] and
    the explained variance. Judge credibility by repeatability across runs, not by this number."""
    cols = []
    for k in harmonics:
        cols += [np.cos(k * theta), np.sin(k * theta)]
    A = np.stack(cols, 1)
    W = np.ones(len(y)) if weight is None else np.asarray(weight, float)
    c = np.linalg.lstsq(A * W[:, None], y * W, rcond=None)[0]
    r2 = 1.0 - np.var(y - A @ c) / max(np.var(y), 1e-18)
    return [[int(k), float(c[2 * i]), float(c[2 * i + 1])] for i, k in enumerate(harmonics)], float(r2)


def update_ripple(entries, joint, fitted, step=0.8, cycles=None, lead_s=0.008):
    """Add `step` x the fitted residual to the compensation of one joint (in-phase residual
    = too little compensation, opposite phase = too much)."""
    entries = [dict(e) for e in (entries or [])]
    cur = next((e for e in entries if int(e["joint"]) == joint), None)
    if cur is None:
        cur = dict(joint=joint, cycles_per_rev=cycles or (126.0 if joint < 3 else 140.0), lead_s=lead_s, terms=[])
        entries.append(cur)
    terms = {int(k): [c, s] for k, c, s in cur["terms"]}
    for k, c, s in fitted:
        old = terms.get(int(k), [0.0, 0.0])
        terms[int(k)] = [old[0] + step * c, old[1] + step * s]
    cur["terms"] = [[k, round(v[0], 4), round(v[1], 4)] for k, v in sorted(terms.items())]
    return sorted(entries, key=lambda e: e["joint"])


# ---------------------------------------------------------------- missing torque -------------------
def missing_torque_fit(runs, gravity_fn, joints=range(6), smoothing=0.01, slow_s=0.5,
                       bands=(0.0, 0.02, 0.05, 0.15, 0.4, 9.0), min_g_range=1.0):
    """Regress the missing torque Kp * e_slow (+ Kd * de_slow/dt) of each joint on
    [gravity torque, 1, tanh(v/w), v, a]  ->  deltas for gravity scale, constant offset, Coulomb,
    viscous and armature, pooled over several runs.

    runs: list of dicts with t, q_ref, v_ref, a_ref, q_meas, kp, kd (see module doc).
    gravity_fn(q) -> (6,) nominal gravity torque.
    Samples are weighted so every joint-speed band counts equally (otherwise the band with most data
    dominates and the others end up under-compensated). Joints whose gravity torque varies by less
    than min_g_range N*m get no gravity-scale term (scale and offset are collinear there).
    Returns {joint: dict(deltas..., r2, n)}."""
    Y, F, VR = [], [], []
    for r in runs:
        t = r["t"]
        dt = float(np.median(np.diff(t)))
        n = max(3, int(round(slow_s / dt)))
        e = moving_average(r["q_ref"] - r["q_meas"], n)
        Y.append(r["kp"] * e + r["kd"] * np.gradient(e, t, axis=0))
        G = np.array([gravity_fn(q) for q in r["q_ref"]])
        F.append(moving_average(np.concatenate([G, np.tanh(r["v_ref"] / smoothing), r["v_ref"], r["a_ref"]], 1), n))
        VR.append(r["v_ref"])
    y_all, feats, v_ref = np.vstack(Y), np.vstack(F), np.vstack(VR)
    out = {}
    for j in joints:
        g, c, v, a = feats[:, j], feats[:, 6 + j], feats[:, 12 + j], feats[:, 18 + j]
        moving = np.abs(v_ref[:, j]) > 0.002
        if moving.sum() < 100:
            continue
        sp = np.abs(v_ref[:, j])
        w = np.zeros(len(sp))
        for lo, hi in zip(bands[:-1], bands[1:]):
            m = moving & (sp >= lo) & (sp < hi)
            if m.sum() > 20:
                w[m] = 1.0 / m.sum()
        m = w > 0
        names, cols = [], []
        if np.ptp(g[m]) >= min_g_range:
            names.append("gravity_scale"); cols.append(g)
        names += ["offset_nm", "coulomb_nm", "viscous_nm_s", "armature_kgm2"]
        cols += [np.ones(len(sp)), c, v, a]
        A = np.stack(cols, 1)[m]
        y = y_all[m, j]
        sw = np.sqrt(w[m])
        coef = np.linalg.lstsq(A * sw[:, None], y * sw, rcond=None)[0]
        ybar = np.average(y, weights=w[m])
        r2 = 1.0 - np.sum(w[m] * (y - A @ coef) ** 2) / max(np.sum(w[m] * (y - ybar) ** 2), 1e-18)
        res = dict(zip(names, map(float, coef)))
        res.update(r2=float(r2), n=int(m.sum()))
        out[j] = res
    return out


def apply_deltas(params, fit, step=0.7, keep_offset=True):
    """New parameter dict = old + step x fitted deltas (gravity scale, offset, Coulomb (+ static),
    viscous, armature)."""
    p = {k: (v.copy() if isinstance(v, dict) else v) for k, v in params.items()}
    f = dict(p.get("friction", {}))
    fc = list(f.get("coulomb_nm", [0.0] * 6)); fs = list(f.get("static_nm", fc)); b = list(f.get("viscous_nm_s", [0.0] * 6))
    gs = list(p.get("gravity_ff_scale", [1.0] * 6)); go = list(p.get("gravity_ff_offset_nm", [0.0] * 6))
    arm = list(p.get("armature_kgm2", [0.0] * 6))
    for j, r in fit.items():
        if "gravity_scale" in r:
            gs[j] = gs[j] + step * r["gravity_scale"]
        if keep_offset:
            go[j] = go[j] + step * r["offset_nm"]
        fc[j] = max(0.0, fc[j] + step * r["coulomb_nm"]); fs[j] = max(fc[j], fs[j] + step * r["coulomb_nm"])
        b[j] = max(0.0, b[j] + step * r["viscous_nm_s"])
        arm[j] = max(0.0, arm[j] + step * r["armature_kgm2"])
    f.update(coulomb_nm=fc, static_nm=fs, viscous_nm_s=b)
    p.update(friction=f, gravity_ff_scale=gs, gravity_ff_offset_nm=go, armature_kgm2=arm)
    return p
