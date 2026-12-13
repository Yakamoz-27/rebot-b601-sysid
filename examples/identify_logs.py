"""Identify ripple and feed-forward corrections from run logs and write an updated parameter file.

  python examples/identify_logs.py PARAMS.json LOG.npz [LOG.npz ...] [--out NEW.json] [--joints 1,2,3,4,5,6]

LOG.npz holds the 8 ms command / feedback stream of one run with the parameters in PARAMS.json:
  t, q_cmd (reference sampled `lead` ahead), v_ref, q_meas   (+ optional a_ref, kp, kd)
Missing kp / kd are recomputed from the gain tables in PARAMS.json. Try it on our real logs:

  python examples/identify_logs.py data/real_logs/params/steady_ff_v18.json data/real_logs/random431_ripple_old.npz

reports that J6 needs only ~0.03 N*m of 1st-harmonic ripple compensation instead of 0.17.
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
from rebot_sysid import ident  # noqa: E402
from rebot_sysid.feedforward import GainSchedule  # noqa: E402


def load(path, params, lead):
    d = np.load(path)
    t = d["t"].astype(float)
    v = d["v_ref"].astype(float)
    run = dict(t=t, v_ref=v, q_ref=d["q_cmd"].astype(float) - v * lead, q_cmd=d["q_cmd"].astype(float),
               q_meas=d["q_meas"].astype(float),
               a_ref=d["a_ref"].astype(float) if "a_ref" in d else np.gradient(v, t, axis=0))
    if "kp" in d and "kd" in d:
        run["kp"], run["kd"] = d["kp"].astype(float), d["kd"].astype(float)
    else:
        g = GainSchedule(params)
        kk = [g.gains(vi, True) for vi in v]
        run["kp"], run["kd"] = np.array([k[0] for k in kk]), np.array([k[1] for k in kk])
    return run


def amp_phase(c, s):
    return float(np.hypot(c, s)), float(np.degrees(np.arctan2(s, c)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("params")
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--out")
    ap.add_argument("--joints", default="1,2,3,4,5,6")
    ap.add_argument("--lead", type=float, default=0.0055)
    ap.add_argument("--no-ff", action="store_true", help="ripple only, skip the missing-torque fit")
    ap.add_argument("--payload", default="ours",
                    help='end payload on the stock gripper for the gravity model: "ours" (TPU base + wrist camera, '
                         '127 g), "none" (stock arm) or "kg,x,y,z" (centre of mass in gripper_end, m)')
    a = ap.parse_args()
    params = json.load(open(a.params))
    joints = [int(x) - 1 for x in a.joints.split(",")]
    runs = [load(p, params, a.lead) for p in a.logs]

    lags = ident.lag_scan(runs[0]["t"], runs[0]["q_cmd"], runs[0]["q_meas"], runs[0]["v_ref"], max_ms=20.0)
    print("time shift between command and encoder, minus the command lead (ms, per joint; + = behind, - = ahead):",
          [round(1000 * (x - a.lead), 2) if np.isfinite(x) else None for x, _ in lags])
    print("  (about 0 when lead and feed-forward are right; the same value on every joint = a timing error)")

    print("\nripple, 1st harmonic (N*m, phase):  current -> needed")
    cur = {int(e["joint"]): e for e in params.get("ripple", [])}
    rip = params.get("ripple", [])
    for j in joints:
        N = float(cur.get(j, {}).get("cycles_per_rev", 126.0 if j < 3 else 140.0))
        parts = [ident.ripple_residual(r["t"], r["q_ref"], r["v_ref"], r["q_meas"], r["kp"], r["kd"], j, N)
                 for r in runs]
        th = np.concatenate([p[0] for p in parts])
        y = np.concatenate([p[1] for p in parts])
        if len(y) < 300:
            print(f"  J{j + 1}: too few slow same-direction samples")
            continue
        hs = (1, 2, 6) if j in (1, 2) else (1, 2)
        fit, r2 = ident.fit_harmonics(th, y, hs)
        old = {int(k): (c, s) for k, c, s in cur.get(j, {}).get("terms", [])}
        oc, os_ = old.get(1, (0.0, 0.0))
        fc, fs = next((c, s) for k, c, s in fit if k == 1)
        a0, p0 = amp_phase(oc, os_)
        a1, p1 = amp_phase(oc + fc, os_ + fs)
        print(f"  J{j + 1}: {a0:.3f} at {p0:+.0f} deg -> {a1:.3f} at {p1:+.0f} deg   "
              f"(residual {np.hypot(fc, fs):.3f}, explains {100 * r2:.0f} %, {len(y)} samples)")
        rip = ident.update_ripple(rip, j, fit, step=0.8, cycles=N)
    params["ripple"] = rip

    if not a.no_ff:
        sys.path.insert(0, os.path.join(ROOT, "sim"))
        from model import Nominal
        nom = Nominal(payload=a.payload)
        fit = ident.missing_torque_fit(runs, nom.gravity, joints=joints)
        print("\nmissing torque per joint (add x step to the feed-forward):")
        for j, r in fit.items():
            print(f"  J{j + 1}: " + ", ".join(f"{k} {v:+.3f}" for k, v in r.items() if k not in ("n",)))
        params = ident.apply_deltas(params, fit, step=0.7)
        print(f"  note: gravity model = measured RS URDF + end payload '{a.payload}' (--payload ours | none | kg,x,y,z).")
    if a.out:
        with open(a.out, "w") as f:
            json.dump(params, f, indent=1)
        print(f"\nwrote {a.out}")


if __name__ == "__main__":
    main()
