"""Turn many runs into one learning dataset, and measure how sure each identified parameter is.

windows()    one row per scored window (cruise or speed change, <= 2 s): the conditions it ran under
             (speed band, acceleration, pose, load, temperature, gains, parameter set) and what came out
             (path / steady / jitter / along-path deviation, per-joint steady error and jitter).
             Rows from all runs form the table that later models learn from (per-cell statistics,
             regression on conditions, Bayesian optimisation of speed tables, ...).
bootstrap()  refit any identification on runs resampled with replacement: the spread of a parameter
             over the resamples is its uncertainty, and it shrinks as runs are added (about 1/sqrt(n)).
"""
from __future__ import annotations

import csv

import numpy as np

STEP_RAD = 8 * np.pi / 65536


def windows(run, series, run_id="", gravity_fn=None, temps=None, max_s=2.0, min_s=0.4):
    """Rows for one run.

    run:    dict with t, q_ref, v_ref, q_meas (+ optional kp, kd, a_ref) at the command rate
    series: rebot_sysid.metrics.series(...) of the same run (same samples)
    temps:  optional (N, 6) motor temperatures
    """
    t, state = series["t"], series["state"]
    dt = series["dt"]
    rows = []
    n = len(t)
    i = 0
    while i < n:
        st = state[i]
        j = i
        while j < n and state[j] == st and (j - i) * dt < max_s:
            j += 1
        if st in ("cruise", "transition") and (j - i) * dt >= min_s:
            m = slice(i, j)
            e = (run["q_ref"][m] - run["q_meas"][m]) / STEP_RAD
            dc = np.linalg.norm(series["e_c"][m], axis=1)
            acc = np.gradient(series["speed"], t)[m]
            row = dict(run=run_id, t0=round(float(t[i]), 3), seconds=round((j - i) * dt, 3), state=st,
                       speed_mm_s=float(np.mean(series["speed"][m])), accel_mm_s2=float(np.mean(np.abs(acc))),
                       path_mm=float(np.sqrt(np.mean(dc ** 2))),
                       steady_mm=float(np.sqrt(np.mean(np.sum(series["e_s"][m] ** 2, 1)))),
                       jitter_mm=float(np.sqrt(np.mean(np.sum(series["e_v"][m] ** 2, 1)))),
                       along_mm=float(np.sqrt(np.mean(np.sum(series["e_t"][m] * series["tan"][m], 1) ** 2))))
            for k in range(6):
                row[f"j{k + 1}_speed"] = float(np.mean(np.abs(run["v_ref"][m, k])))
                row[f"j{k + 1}_angle"] = float(np.mean(run["q_ref"][m, k]))
                row[f"j{k + 1}_steady_steps"] = float(np.mean(e[:, k]))
                row[f"j{k + 1}_jitter_steps"] = float(np.std(e[:, k] - np.convolve(e[:, k], np.ones(5) / 5, "same")))
                if "kp" in run:
                    row[f"j{k + 1}_kp"] = float(np.mean(run["kp"][m, k]))
                    row[f"j{k + 1}_kd"] = float(np.mean(run["kd"][m, k]))
                if temps is not None:
                    row[f"j{k + 1}_temp_c"] = float(np.nanmean(temps[m, k]))
            if gravity_fn is not None:
                g = gravity_fn(run["q_ref"][(i + j) // 2])
                for k in range(6):
                    row[f"j{k + 1}_gravity_nm"] = float(g[k])
            rows.append(row)
        i = j
    return rows


def to_csv(rows, path):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def bootstrap(runs, fit, n=100, seed=0):
    """fit(list_of_runs) -> {name: value}. Returns {name: (mean, std, p5, p95)} over n resamples of
    the runs (with replacement). Resample whole runs, not samples: samples within a run are correlated."""
    rng = np.random.default_rng(seed)
    out = {}
    for _ in range(n):
        pick = [runs[i] for i in rng.integers(0, len(runs), len(runs))]
        for k, v in fit(pick).items():
            out.setdefault(k, []).append(v)
    return {k: (float(np.mean(v)), float(np.std(v)), float(np.percentile(v, 5)), float(np.percentile(v, 95)))
            for k, v in out.items()}
