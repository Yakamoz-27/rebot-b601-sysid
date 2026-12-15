"""Reproduce the repository's results from its own data in one command and compare with repro/expected.json.

  python repro/check.py            # levels 0-2 (unit tests, real-arm logs, simulation), ~5 min on one core
  python repro/check.py --quick    # skip the simulation level

Level 0  unit tests (pytest)
Level 1  real-arm logs in data/real_logs: held-out test metrics, J6 ripple finding, gear-mesh periods
         (scan, per-direction torque vs the shipped parameters, residual with the terms), J2 position map,
         time base (age of the logged position, true tool-point timing v41 vs v45, contour metrics unchanged)
Level 2  simulation: our parameters vs the start parameters on the demo rectangle (examples/run_arm.py --sim)
Level 3  real arm: not automatic. Follow AGENTS.md "Real arm" with a person at the arm.

Writes repro/out/report.md and repro/out/report.json. Exit code 0 = every check passed.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "sim"))
sys.path.insert(0, os.path.join(ROOT, "examples"))
OUT = os.path.join(ROOT, "repro", "out")
EXP = json.load(open(os.path.join(ROOT, "repro", "expected.json")))
checks = []


def check(level, name, ok, got, want):
    checks.append(dict(level=level, name=name, ok=bool(ok), got=got, want=want))
    print(f"  [{'PASS' if ok else 'FAIL'}] L{level} {name}: {got}  (expected {want})", flush=True)


def run(args, timeout=1800):
    env = dict(os.environ, OPENBLAS_NUM_THREADS=os.environ.get("OPENBLAS_NUM_THREADS", "2"))
    r = subprocess.run([sys.executable] + args, cwd=ROOT, capture_output=True, text=True, timeout=timeout, env=env)
    return r.returncode, r.stdout + r.stderr


def level0():
    print("Level 0: unit tests", flush=True)
    code, out = run(["-m", "pytest", "-q", "tests"])
    tail = [l for l in out.strip().splitlines() if l.strip()][-1:] or [""]
    check(0, "pytest", code == 0, tail[0], "all passed")


def level1():
    print("Level 1: real-arm logs", flush=True)
    import evaluate_run
    from model import Nominal
    nom = Nominal()
    tol = EXP["heldout_logs"]["tolerance_mm"]
    for name, want in EXP["heldout_logs"].items():
        if not name.startswith("test"):
            continue
        o = evaluate_run.evaluate(os.path.join(ROOT, "data", "real_logs", name + ".npz"), nom)["score"]["overall"]
        got = {k: round(o[k], 2) for k in ("path", "steady", "jitter", "p95")}
        check(1, f"held-out {name}", all(abs(got[k] - want[k]) <= tol for k in want), got, want)
    import timing_check
    tb = EXP["timebase"]
    for name, want in tb["runs"].items():
        r = timing_check.analyse(os.path.join(ROOT, "data", "real_logs", name + ".npz"), nom)
        ages = [a for a in r["feedback_age_ms"] if a == a]
        check(1, f"time base {name}: age of logged position (ms)", min(ages) >= tb["age_ms"][0] and max(ages) <= tb["age_ms"][1],
              r["feedback_age_ms"], f"{tb['age_ms'][0]}-{tb['age_ms'][1]}")
        lag = r["true"]["lag_ms"]
        check(1, f"time base {name}: true tool-point timing (ms)", abs(lag - want) <= tb["lag_tolerance_ms"], round(lag, 1), want)
        dd = max(abs(r["true"][k] - r["logged"][k]) for k in ("path", "steady"))
        check(1, f"time base {name}: path/steady logged vs true", dd <= tb["contour_tolerance_mm"], round(dd, 3),
              f"<= {tb['contour_tolerance_mm']}")
    code, out = run(["examples/identify_logs.py", "data/real_logs/params/steady_ff_v18.json",
                     "data/real_logs/random431_ripple_old.npz", "--no-ff"])
    m = re.search(r"J6: [0-9.]+ at [+-]?\d+ deg -> ([0-9.]+) at", out)
    e = EXP["j6_ripple_needed_nm"]
    check(1, "J6 ripple needed (was 0.175)", m is not None and abs(float(m.group(1)) - e["value"]) <= e["tolerance"],
          m.group(1) if m else out[-200:], e["value"])
    js = os.path.join(OUT, "mid_band.json")
    code, out = run(["examples/identify_mid_band.py", "--posmap", "--json", js])
    if code != 0:
        check(1, "identify_mid_band.py", False, out[-300:], "runs")
        return
    r = json.load(open(js))
    g = EXP["gear_periods"]
    for joint, want in g["scan_peaks"].items():
        peaks = [round(p[0]) for p in r["scan"][joint]]
        check(1, f"scan {joint} peaks", all(any(abs(p - w) <= 2 for p in peaks) for w in want), peaks, want)
    for key, f in r["fits"].items():
        (af, pf), (ar, pr) = f["pooled"]
        (df, qf), (dr, qr) = f["deployed"]
        dphase = lambda a, b: abs((a - b + 180) % 360 - 180)  # noqa: E731
        ok = (abs(af / df - 1) <= g["amplitude_tolerance_rel"] and abs(ar / dr - 1) <= g["amplitude_tolerance_rel"]
              and dphase(pf, qf) <= g["phase_tolerance_deg"] and dphase(pr, qr) <= g["phase_tolerance_deg"])
        check(1, f"gear {key} vs shipped", ok, f"{af:.3f}@{pf:+.0f} | {ar:.3f}@{pr:+.0f}", f"{df:.3f}@{qf:+.0f} | {dr:.3f}@{qr:+.0f}")
    worst = max(max(v) for v in r["check"].values())
    check(1, "gear residual with the terms", worst <= g["residual_with_terms_max_nm"], round(worst, 3),
          f"<= {g['residual_with_terms_max_nm']}")
    gains = r["posmap"]["heldout_gain"]
    check(1, "J2 position map, held-out variance reduction", min(gains) >= EXP["posmap_heldout_gain_min"],
          [round(x, 2) for x in gains], f">= {EXP['posmap_heldout_gain_min']}")


def level2():
    print("Level 2: simulation", flush=True)
    code, out = run(["examples/run_arm.py", "--sim"])
    s = EXP["sim"]
    for label, key in (("start parameters", "start"), ("our parameters", "ours")):
        m = re.search(r"\[sim\] " + label + r": path ([0-9.]+) .*grade (\w)\)", out)
        ok = m is not None and abs(float(m.group(1)) - s[key + "_path"]) <= s["tolerance_mm"] and m.group(2) == s[key + "_grade"]
        check(2, f"sim {label}", ok, m.groups() if m else out[-200:], (s[key + "_path"], s[key + "_grade"]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quick", action="store_true", help="skip the simulation level")
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    t0 = time.time()
    level0()
    level1()
    if not a.quick:
        level2()
    n_ok = sum(c["ok"] for c in checks)
    lines = ["# Reproduction report (repro/check.py)", "", f"{n_ok} / {len(checks)} checks passed, {time.time() - t0:.0f} s.",
             "", "| level | check | result | got | expected |", "|---|---|---|---|---|"]
    lines += [f"| {c['level']} | {c['name']} | {'PASS' if c['ok'] else 'FAIL'} | {c['got']} | {c['want']} |" for c in checks]
    lines += ["", "Level 3 (real arm) is not automatic: AGENTS.md, section Real arm."]
    with open(os.path.join(OUT, "report.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    with open(os.path.join(OUT, "report.json"), "w") as f:
        json.dump(checks, f, indent=1, default=str)
    print(f"\n{n_ok} / {len(checks)} checks passed -> repro/out/report.md")
    sys.exit(0 if n_ok == len(checks) else 1)


if __name__ == "__main__":
    main()
