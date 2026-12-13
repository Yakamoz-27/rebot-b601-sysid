"""Evaluate one run, or compare two runs of the same trajectory (encoder based, same metrics as everywhere here).

  python examples/evaluate_run.py runs/run_x.npz                       # one run
  python examples/evaluate_run.py runs/before.npz --compare runs/after.npz
  python examples/evaluate_run.py data/real_logs/test902_v34.npz --compare data/real_logs/test902_v41.npz
       --json out.json   write the numbers

Prints path / steady / jitter / P95 (mm) overall and per speed band and state, the grade (A: path <= 0.5,
steady <= 0.3, P95 <= 1.0 mm), every joint excursion over 0.5 deg (tracking anomalies: record and explain them,
e.g. a cable pulling a wrist joint), and with --compare the change per band in %. Single runs differ by about
+-19 % from run to run: compare paired runs of the same trajectory, alternate their order, note temperatures.
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "sim"))
from rebot_sysid import metrics  # noqa: E402

LEAD = 0.0055
ANOMALY_DEG = 0.5


def evaluate(path, nom):
    d = np.load(path)
    t = d["t"].astype(float)
    q_ref = d["q_cmd"].astype(float) - d["v_ref"].astype(float) * LEAD
    q = d["q_meas"].astype(float)
    sc = metrics.score(metrics.series(t, 1000 * nom.tcp_many(q_ref), 1000 * nom.tcp_many(q)))
    e = np.degrees(q - q_ref)
    anomalies = []
    for j in range(6):
        over = np.abs(e[:, j]) > ANOMALY_DEG
        i = 0
        while i < len(over):
            if over[i]:
                k = i
                while k < len(over) and over[k]:
                    k += 1
                if t[k - 1] - t[i] >= 0.1:
                    p = i + int(np.argmax(np.abs(e[i:k, j])))
                    anomalies.append(dict(joint=j + 1, start_s=round(t[i] - t[0], 2), end_s=round(t[k - 1] - t[0], 2),
                                          peak_deg=round(float(e[p, j]), 2), q_deg=round(float(np.degrees(q[p, j])), 1)))
                i = k
            else:
                i += 1
    return dict(score=sc, joint_max_deg=np.round(np.abs(e).max(0), 3).tolist(), anomalies=anomalies)


def show(name, r):
    o = r["score"]["overall"]
    print(f"{name}: path {o['path']:.2f} / steady {o['steady']:.2f} / jitter {o['jitter']:.2f} / P95 {o['p95']:.2f} mm "
          f"(grade {o['grade']}); joint max error (deg) {r['joint_max_deg']}")
    for a in r["anomalies"]:
        print(f"   tracking anomaly J{a['joint']}: {a['start_s']:.1f}-{a['end_s']:.1f} s over {ANOMALY_DEG} deg, "
              f"peak {a['peak_deg']:+.2f} deg at joint angle {a['q_deg']:+.1f} deg")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--compare")
    ap.add_argument("--json")
    a = ap.parse_args()
    from model import Nominal
    nom = Nominal()                                   # forward kinematics only (payload does not matter here)
    ra = evaluate(a.run, nom)
    show(os.path.basename(a.run), ra)
    out = dict(run=ra)
    if a.compare:
        rb = evaluate(a.compare, nom)
        show(os.path.basename(a.compare), rb)
        A = {(r["state"], r["band"]): r for r in ra["score"]["by"]}
        B = {(r["state"], r["band"]): r for r in rb["score"]["by"]}
        print("\nper band (path / steady / jitter, mm), change of the second run:")
        rows = []
        for k in A:
            if k in B:
                x, y = A[k], B[k]
                ch = {m: 100 * (y[m] / x[m] - 1) for m in ("path", "steady", "jitter")}
                rows.append(dict(state=k[0], band=k[1], before=[x["path"], x["steady"], x["jitter"]],
                                 after=[y["path"], y["steady"], y["jitter"]], change_pct=ch))
                print(f"   {k[0]:10s} {k[1]:>7s}: {x['path']:.2f}/{x['steady']:.2f}/{x['jitter']:.2f} -> "
                      f"{y['path']:.2f}/{y['steady']:.2f}/{y['jitter']:.2f}  "
                      f"({ch['path']:+.0f} % / {ch['steady']:+.0f} % / {ch['jitter']:+.0f} %)")
        out.update(compare=rb, bands=rows)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1, default=float)


if __name__ == "__main__":
    main()
