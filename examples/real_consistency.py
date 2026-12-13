"""Is a ripple estimate real? Ask several real runs that used DIFFERENT compensations.

  python examples/real_consistency.py     # writes media/real_consistency.md (a few seconds)

For every log in data/real_logs the 1st-harmonic compensation each joint *needs* is estimated as
(compensation used in that run) + (residual fitted from that run). If the effect is real, runs with
different compensations agree on what is needed; a bootstrap over the runs gives the uncertainty.
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from rebot_sysid import dataset, ident  # noqa: E402
from rebot_sysid.feedforward import GainSchedule  # noqa: E402

DATA = os.path.join(ROOT, "data", "real_logs")
LEAD = 0.0055


def needed(run, params, j):
    N = 126.0 if j < 3 else 140.0
    th, y, _ = ident.ripple_residual(run["t"], run["q_ref"], run["v_ref"], run["q_meas"], run["kp"], run["kd"], j, N)
    if len(y) < 300:
        return None
    fit, _ = ident.fit_harmonics(th, y, (1, 2))
    cur = next((e for e in params.get("ripple", []) if int(e["joint"]) == j), None)
    c0, s0 = next(((c, s) for k, c, s in cur["terms"] if k == 1), (0.0, 0.0)) if cur else (0.0, 0.0)
    return complex(c0 + fit[0][1], s0 + fit[0][2]), complex(c0, s0)


def main():
    index = json.load(open(os.path.join(DATA, "index.json")))
    runs = []
    for r in index["runs"]:
        if r["file"].startswith("warmup"):
            continue                                   # 13 s of fast motion: too little slow data
        d = np.load(os.path.join(DATA, r["file"]))
        p = json.load(open(os.path.join(DATA, r["params"])))
        v = d["v_ref"].astype(float)
        g = GainSchedule(p)
        kk = [g.gains(vi, True) for vi in v]
        runs.append(dict(name=r["file"][:-4], params=p, t=d["t"].astype(float), v_ref=v,
                         q_ref=d["q_cmd"].astype(float) - v * LEAD, q_meas=d["q_meas"].astype(float),
                         kp=np.array([k[0] for k in kk]), kd=np.array([k[1] for k in kk])))
    lines = ["# Ripple compensation each joint needs, estimated from each real run (1st harmonic, N*m at phase)", "",
             "Runs used different compensations; agreement between them means the estimate is real.", "",
             "| run | " + " | ".join(f"J{j + 1} used -> needed" for j in range(6)) + " |", "|---|" + "---|" * 6]
    per = {j: [] for j in range(6)}
    for r in runs:
        cells = []
        for j in range(6):
            x = needed(r, r["params"], j)
            if x is None:
                cells.append("-")
                continue
            per[j].append(x[0])
            cells.append(f"{abs(x[1]):.3f} -> {abs(x[0]):.3f} at {np.degrees(np.angle(x[0])):+.0f}")
        lines.append(f"| {r['name']} | " + " | ".join(cells) + " |")

    def fit(sample):
        out = {}
        for j in range(6):
            vals = [needed(r, r["params"], j) for r in sample]
            vals = [v[0] for v in vals if v is not None]
            if vals:
                out[f"J{j + 1}"] = abs(np.mean(vals))
        return out
    bs = dataset.bootstrap(runs, fit, n=40)
    lines += ["", "Bootstrap over runs (resampling whole runs): needed amplitude, mean +- std [5 %-95 %]:", ""]
    lines += [f"- {k}: {m:.3f} +- {s:.3f} [{lo:.3f}-{hi:.3f}] N*m" for k, (m, s, lo, hi) in bs.items()]
    with open(os.path.join(ROOT, "media", "real_consistency.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
