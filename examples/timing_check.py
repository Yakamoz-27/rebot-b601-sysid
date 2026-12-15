"""Time base check on the real-arm logs that carry true-time positions (v0.5, 2026-12-15).

  python examples/timing_check.py                 # the 2026-12-15 runs in data/real_logs
  python examples/timing_check.py data/real_logs/dev460_v45.npz [...] [--json out.json]

For every log with `q_true` (CAN-frame positions interpolated to each send time) it prints
  * the age of the logged position q_meas per joint (how far it lags q_true),
  * the joint timing against the nominal reference, from q_meas (what the logs suggest) and from q_true,
  * path / steady / along-path deviation and the tool-point timing, from q_meas and from q_true.
Path and steady deviation agree within ~1 %; along-path and timing do not. See rebot_sysid/timing.py and
docs/zh/update_2026-12-15_timebase.md.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "sim"))
from rebot_sysid import metrics, timing  # noqa: E402

LEAD = 0.0055
DEFAULT = ["dev460_v41", "dev460_v42", "dev460_v45", "high201_v44", "high201_v45"]


def analyse(path, nom):
    d = np.load(path)
    if "q_true" not in d.files:
        return None
    t = d["t"].astype(float)
    q_cmd, v_ref = d["q_cmd"].astype(float), d["v_ref"].astype(float)
    q_log, q_true = d["q_meas"].astype(float), d["q_true"].astype(float)
    q_ref = q_cmd - v_ref * LEAD
    p_ref = 1000 * nom.tcp_many(q_ref)
    out = dict(feedback_age_ms=np.round(1000 * timing.feedback_age(t, q_log, q_true, v_ref), 2).tolist(),
               joint_timing_logged_ms=np.round(1000 * timing.true_lag(t, q_cmd, v_ref, q_log, LEAD), 2).tolist(),
               joint_timing_true_ms=np.round(1000 * timing.true_lag(t, q_cmd, v_ref, q_true, LEAD), 2).tolist())
    for name, q in (("logged", q_log), ("true", q_true)):
        o = metrics.score(metrics.series(t, p_ref, 1000 * nom.tcp_many(q)))["overall"]
        out[name] = {k: round(o[k], 3) for k in ("path", "steady", "jitter", "along", "p95", "lag_ms")}
    if "temp_c" in d.files:
        out["temp_j2_j3_c"] = np.round(d["temp_c"][:, 1:3].mean(0), 1).tolist()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="*")
    ap.add_argument("--json")
    a = ap.parse_args()
    from model import Nominal
    nom = Nominal()
    paths = a.logs or [os.path.join(ROOT, "data", "real_logs", n + ".npz") for n in DEFAULT]
    res = {}
    for p in paths:
        for f in sorted(glob.glob(p)):
            r = analyse(f, nom)
            name = os.path.splitext(os.path.basename(f))[0]
            if r is None:
                print(f"{name}: no q_true in this log (only the 2026-12-15 logs have it)")
                continue
            res[name] = r
            print(f"\n{name}  (J2/J3 {r.get('temp_j2_j3_c', '-')} C)")
            print(f"  age of logged position (ms, J1..J6):     {r['feedback_age_ms']}")
            print(f"  joint timing from logged position (ms):  {r['joint_timing_logged_ms']}   (+ = late)")
            print(f"  joint timing, true time (ms):            {r['joint_timing_true_ms']}")
            for k in ("logged", "true"):
                o = r[k]
                print(f"  {k:6s}: path {o['path']:.2f}  steady {o['steady']:.2f}  jitter {o['jitter']:.2f}  "
                      f"along-path {o['along']:.2f} mm   tool-point timing {o['lag_ms']:+.1f} ms")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(res, f, indent=1)
    return res


if __name__ == "__main__":
    main()
