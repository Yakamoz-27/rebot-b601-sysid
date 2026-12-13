"""Identify the mid-band angle-periodic torques (gear-mesh periods, J2 position map) from run logs.

  python examples/identify_mid_band.py                              # our logs: find + cross-check + compare
  python examples/identify_mid_band.py --logs a.npz b.npz c.npz     # your logs (data/real_logs format)
       --params my_params.json   parameter file of your logs (default: from data/real_logs/index.json)
       --out gear.json           write the identified gear_ripple entries
       --payload ours|none|kg,x,y,z

Steps (docs/zh/method.md step 4b):
 1. scan   per-direction amplitude of the high-passed joint error over 40-260 cycles per joint turn (mid band);
           the strongest peaks of J2/J3 are 96 (and 192), of J4 108 and 240
 2. fit    disturbance torque (inertia + Kp e + Kd de) at each period, per direction and per run; the same
           amplitude / phase in every run = a real, compensable torque
 3. check  runs that already have the compensation (`--check`): the residual at those periods must be small
 4. map    J2 slow torque need over the angle (`--posmap`): fit on one run, predict another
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
from rebot_sysid import periodic as P  # noqa: E402

LOGS = os.path.join(ROOT, "data", "real_logs")
DEFAULT_ID = ["test902_v34", "test903_v34", "common450_v34"]          # runs without the gear terms
DEFAULT_CHECK = ["test902_v41", "test903_v41"]                         # runs with the gear terms
PERIODS = [(1, 96.0, 1), (2, 96.0, 1), (2, 96.0, 2), (3, 108.0, 1), (3, 240.0, 1)]   # (joint, cycles, harmonic)


def path_of(name):
    return name if name.endswith(".npz") else os.path.join(LOGS, name + ".npz")


def per_run(logs, dyn):
    out = []
    for log in logs:
        dist = P.disturbance(log, dyn)
        out.append((log, dist))
    return out


def pooled(rows, j, extra=None):
    q = np.concatenate([lg["q_meas"][:, j] for lg, _ in rows])
    y = np.concatenate([(extra or "d_hp") and ds[extra or "d_hp"][:, j] for _, ds in rows])
    s = np.concatenate([np.sign(lg["v_ref"][:, j]) for lg, _ in rows])
    m = np.concatenate([P.mid_mask(lg["v_ref"], j) for lg, _ in rows])
    return q, y, s, m


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--logs", nargs="+", default=DEFAULT_ID)
    ap.add_argument("--check", nargs="*", default=None, help="runs that already have the terms (default: our v41 runs)")
    ap.add_argument("--params", help="parameter file for all --logs (default: per run from index.json)")
    ap.add_argument("--payload", default="ours")
    ap.add_argument("--posmap", action="store_true", help="also fit the J2 position map (needs runs with slow_bias)")
    ap.add_argument("--out")
    ap.add_argument("--json", help="write all numbers to this file (used by repro/check.py)")
    a = ap.parse_args()
    from model import Nominal
    dyn = Nominal(payload=a.payload)
    result = dict(scan={}, fits={}, check={}, posmap={})

    logs = [P.load_log(path_of(n), a.params) for n in a.logs]
    rows = per_run(logs, dyn)
    print("1. period scan (mid band 0.04-0.3 rad/s, high-passed joint error, encoder steps):")
    Ns = np.arange(40, 261, 1.0)
    for j in range(4):
        q = np.concatenate([lg["q_meas"][:, j] for lg, _ in rows])
        y = np.concatenate([ds["e_hp"][:, j] for _, ds in rows])
        s = np.concatenate([np.sign(lg["v_ref"][:, j]) for lg, _ in rows])
        m = np.concatenate([P.mid_mask(lg["v_ref"], j) for lg, _ in rows])
        if m.sum() < 2000:
            continue
        _, peaks = P.scan(q, y, s, Ns, m)
        result["scan"][f"J{j + 1}"] = peaks
        print(f"   J{j + 1}: " + ", ".join(f"{N:.0f}/turn {amp:.2f}" for N, amp in peaks))

    print("\n2. disturbance torque per period, per run and pooled (N*m at deg; forward | reverse):")
    entries = {}
    deployed = json.load(open(os.path.join(ROOT, "params", "b601_rs_params.json")))
    for j, cyc, k in PERIODS:
        N = cyc * k
        line, per = [], []
        for lg, ds in rows:
            m = P.mid_mask(lg["v_ref"], j)
            cf, cr = P.fit_dir(lg["q_meas"][:, j], ds["d_hp"][:, j], np.sign(lg["v_ref"][:, j]), N, m)
            per.append((P.polar(cf), P.polar(cr)))
            line.append(f"{lg['name']} {P.polar(cf)[0]:.3f}@{P.polar(cf)[1]:+.0f} | {P.polar(cr)[0]:.3f}@{P.polar(cr)[1]:+.0f}")
        q, y, s, m = pooled(rows, j)
        cf, cr = P.fit_dir(q, y, s, N, m)
        dep = P.deployed_disturbance(deployed, j, N, k)
        key = f"J{j + 1}_{N:.0f}"
        result["fits"][key] = dict(per_run=per, pooled=(P.polar(cf), P.polar(cr)),
                                   deployed=None if dep is None else (P.polar(dep[0]), P.polar(dep[1])))
        print(f"   J{j + 1} {N:.0f}/turn  " + ";  ".join(line))
        print(f"      pooled {P.polar(cf)[0]:.3f}@{P.polar(cf)[1]:+.0f} | {P.polar(cr)[0]:.3f}@{P.polar(cr)[1]:+.0f}"
              + ("" if dep is None else f"    in params/b601_rs_params.json: {P.polar(dep[0])[0]:.3f}@{P.polar(dep[0])[1]:+.0f}"
                 f" | {P.polar(dep[1])[0]:.3f}@{P.polar(dep[1])[1]:+.0f}"))
        entries.setdefault((j, cyc), {})[k] = (cf, cr)
    gear = [P.gear_entry(j, cyc, fits) for (j, cyc), fits in entries.items()]

    # default check runs: ours when our logs are used; with your own logs only what you pass with --check
    check = (DEFAULT_CHECK if a.logs == DEFAULT_ID else []) if a.check is None else a.check
    if check:
        print("\n3. residual in runs that already have the gear terms (N*m, forward | reverse):")
        crow = per_run([P.load_log(path_of(n)) for n in check], dyn)
        for j, cyc, k in PERIODS:
            N = cyc * k
            q, y, s, m = pooled(crow, j)
            cf, cr = P.fit_dir(q, y, s, N, m)
            result["check"][f"J{j + 1}_{N:.0f}"] = (P.polar(cf)[0], P.polar(cr)[0])
            print(f"   J{j + 1} {N:.0f}/turn: {P.polar(cf)[0]:.3f} | {P.polar(cr)[0]:.3f}")
        if a.posmap:
            print("\n4. J2 position map (slow torque need over the angle, per direction; fit on one run, predict the other):")
            j = 1
            data = []
            for lg, ds in crow:
                need = P.slow_need(lg, dyn, ds)[:, j]
                m = P.mid_mask(lg["v_ref"], j) & (lg["t"] < lg["t"][-1] - 40)     # last part: wrist cable on our arm
                s = np.sign(lg["v_ref"][:, j])
                data.append((lg["q_meas"][m, j], P.remove_direction_means(need[m], s[m]), s[m], lg["name"]))
            gains = []
            for (qa, ya, sa, na), (qb, yb, sb, nb) in ((data[0], data[1]), (data[1], data[0])):
                c = P.posmap_fit(qa, ya, sa)
                pred = P.posmap_predict(c, qb, sb)
                best = max(1 - np.var(yb - f * pred) / np.var(yb) for f in (0.5, 0.75, 1.0))
                gains.append(best)
                print(f"   fit on {na}, predict {nb}: variance -{100 * best:.0f} %")
            q = np.concatenate([d[0] for d in data]); y = np.concatenate([d[1] for d in data]); s = np.concatenate([d[2] for d in data])
            c = P.posmap_fit(q, y, s)
            entry = P.posmap_entry(j, c, (q.min(), q.max()))
            gear.append(entry)
            result["posmap"] = dict(heldout_gain=gains, spread_nm=float(np.std(y)), entry=entry)
            print(f"   spread of the need {np.std(y):.3f} N*m; entry (0.8 x fit): {json.dumps(entry)}")
    if a.out:
        with open(a.out, "w") as f:
            json.dump(gear, f, indent=1)
        print(f"\nwrote {a.out} ({len(gear)} gear_ripple entries)")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(result, f, indent=1)


if __name__ == "__main__":
    main()
