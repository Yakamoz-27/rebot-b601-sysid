"""Path evaluation (encoder based), after ISO 9283 path accuracy and CNC contour error.

Inputs: t (N,), p_ref (N, 3) planned tool point at the NOMINAL time, p_act (N, 3) tool point from the
encoder joint angles (forward kinematics), both in mm.

  path deviation     distance from p_act to the planned path (polyline of p_ref within +-0.32 s):
                     how far the pen tip is off the line, regardless of timing
  steady deviation   0.5 s moving average of the path-deviation vector: the part that keeps
                     pulling to one side (gravity, friction, temperature) and can be compensated
  jitter             path deviation minus steady deviation: back-and-forth within 0.5 s
  along-path         timing error along the motion direction (lag / lead), mm
  P95                95th percentile of the path deviation
States from the planned speed: cruise (constant speed >= 0.5 s), transition (other moving samples),
static. Speed bands: <15, 15-40, 40-80, 80-150, >=150 mm/s.
Grades (worst of three): A path <= 0.5, steady <= 0.3, P95 <= 1.0 mm; B 1.0/0.7/2.0; C 2.0/1.5/4.0.
"""
from __future__ import annotations

import numpy as np

from .ident import moving_average

SEARCH_S = 0.32
SLOW_S = 0.5
STATIC_V, MOVE_V = 0.5, 3.0
CRUISE_DV = 0.06
BANDS = ((0, 15, "<15"), (15, 40, "15-40"), (40, 80, "40-80"), (80, 150, "80-150"), (150, 1e9, ">=150"))
GRADES = {"path": (0.5, 1.0, 2.0), "steady": (0.3, 0.7, 1.5), "p95": (1.0, 2.0, 4.0)}


def _runs(mask):
    d = np.diff(np.r_[0, mask.astype(int), 0])
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


def contour(p_ref, p_act, t, k):
    n = len(p_ref)
    near = np.empty_like(p_act)
    t_near = np.empty(n)
    offs = np.arange(-k, k)
    for s in range(0, n, 4000):
        i = np.arange(s, min(n, s + 4000))
        idx = np.clip(i[:, None] + offs[None, :], 0, n - 2)
        a = p_ref[idx]
        ab = p_ref[idx + 1] - a
        ap = p_act[i][:, None, :] - a
        u = np.clip(np.sum(ap * ab, -1) / np.maximum(np.sum(ab * ab, -1), 1e-18), 0.0, 1.0)
        proj = a + u[..., None] * ab
        best = np.sum((p_act[i][:, None, :] - proj) ** 2, -1).argmin(1)
        r = np.arange(len(i))
        near[i] = proj[r, best]
        t_near[i] = np.interp(idx[r, best] + u[r, best], np.arange(n), t)
    return near, t_near


def series(t, p_ref, p_act):
    dt = float(np.median(np.diff(t)))
    v = moving_average(np.gradient(p_ref, axis=0) / np.gradient(t)[:, None], 5)
    speed = np.linalg.norm(v, axis=1)
    tan = v / np.maximum(speed, 1e-9)[:, None]
    near, t_near = contour(p_ref, p_act, t, max(5, int(round(SEARCH_S / dt))))
    e_c = p_act - near
    e_s = moving_average(e_c, max(3, int(round(SLOW_S / dt))))
    lag = max(1, int(round(0.05 / dt)))
    prev = np.r_[np.full(lag, speed[0]), speed[:-lag]]
    nxt = np.r_[speed[lag:], np.full(lag, speed[-1])]
    steady = np.abs(nxt - prev) < CRUISE_DV * np.maximum(speed, MOVE_V)
    state = np.full(len(t), "transition", dtype=object)
    cut = int(round(0.1 / dt))
    for a, b in _runs(steady & (speed >= MOVE_V)):
        if (b - cut - a - cut) * dt >= 0.3:
            state[a + cut:b - cut] = "cruise"
    static = np.zeros(len(t), bool)
    for a, b in _runs(speed < STATIC_V):
        a2 = a + int(round(0.2 / dt))
        if (b - a2) * dt >= 0.1 and (b - a) * dt >= 0.3:
            static[a2:b] = True
    state[speed < STATIC_V] = "rest"
    state[static] = "static"
    return dict(t=t, dt=dt, p_ref=p_ref, p_act=p_act, speed=speed, e_c=e_c, e_s=e_s, e_v=e_c - e_s,
                e_t=p_act - p_ref, tan=tan, lag=t - t_near, state=state)


def _stats(s, m):
    if m.sum() < 30:
        return None
    d = np.linalg.norm(s["e_c"][m], axis=1)
    r = dict(seconds=float(m.sum() * s["dt"]),
             path=float(np.sqrt(np.mean(d ** 2))), p95=float(np.percentile(d, 95)), max=float(d.max()),
             steady=float(np.sqrt(np.mean(np.sum(s["e_s"][m] ** 2, 1)))),
             jitter=float(np.sqrt(np.mean(np.sum(s["e_v"][m] ** 2, 1)))),
             along=float(np.sqrt(np.mean(np.sum(s["e_t"][m] * s["tan"][m], 1) ** 2))),
             lag_ms=float(1000 * np.median(s["lag"][m])),
             speed=float(np.mean(s["speed"][m])))
    r["grade"] = max("ABCD"[sum(r[k] > lim for lim in lims)] for k, lims in GRADES.items())
    return r


def score(s):
    moving = np.isin(s["state"], ["cruise", "transition"])
    out = dict(overall=_stats(s, moving), by=[])
    for st in ("cruise", "transition"):
        for lo, hi, name in BANDS:
            r = _stats(s, (s["state"] == st) & (s["speed"] >= lo) & (s["speed"] < hi))
            if r:
                out["by"].append(dict(state=st, band=name, **r))
    stat = s["state"] == "static"
    if stat.sum() >= 30:
        bias = [float(np.linalg.norm(s["e_t"][a:b].mean(0))) for a, b in _runs(stat) if b - a >= 12]
        out["static_mm"] = float(np.mean(bias)) if bias else None
    return out


def table(scores: dict, keys=("path", "steady", "jitter", "along", "p95")) -> str:
    """Markdown table: rows = band/state, one column group per run name."""
    names = list(scores)
    head = "| band | state | " + " | ".join(f"{n} {k}" for n in names for k in keys) + " |"
    lines = [head, "|" + "---|" * (2 + len(names) * len(keys))]
    rows = {}
    for n in names:
        for r in scores[n]["by"]:
            rows.setdefault((r["band"], r["state"]), {})[n] = r
    order = [b[2] for b in BANDS]
    for (band, st) in sorted(rows, key=lambda x: (order.index(x[0]), x[1])):
        cells = []
        for n in names:
            r = rows[(band, st)].get(n)
            cells += [f"{r[k]:.2f}" if r else "-" for k in keys]
        lines.append(f"| {band} | {st} | " + " | ".join(cells) + " |")
    return "\n".join(lines)
