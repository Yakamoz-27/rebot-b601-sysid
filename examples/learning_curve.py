"""More data -> more accurate parameters: a learning curve in simulation, where the truth is known.

  python examples/learning_curve.py      # ~3 min; writes media/learning_curve.png and media/learning_curve.md

A pool of random plans is run once with the start parameters. For n = 1, 2, 4, 8, 12 runs drawn from
the pool (several random draws each), the ripple and the missing torque are identified in one shot
from those logs only. Then the same with 3 rounds (identify, run the same plans again with the new
parameters, identify again). We compare the identified values with the simulated truth and run the
result on a trajectory that is never used for identification.
"""
from __future__ import annotations

import copy
import os
import sys
import time

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "sim"))
import scenarios as S  # noqa: E402
from model import Nominal  # noqa: E402
from plant import MitArmSim, make_truth  # noqa: E402
from rebot_sysid import dataset, ident, load_params, metrics  # noqa: E402

MEDIA = os.path.join(ROOT, "media")
POOL, SIZES, DRAWS = 12, (1, 2, 4, 8, 12), 4
ITER_SIZES, ROUNDS = (1, 2, 4, 8), 3
SLOTS = ["#257de0", "#f47230", "#00b894", "#f2a600"]
TXT2 = "#666666"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": TXT2, "xtick.color": TXT2,
                     "ytick.color": TXT2, "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6,
                     "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 110,
                     "savefig.bbox": "tight"})


def identify(start, runs, gravity_fn):
    p = copy.deepcopy(start)
    rip = p["ripple"]
    for j in range(6):
        N = 126.0 if j < 3 else 140.0
        parts = [ident.ripple_residual(r["t"], r["q_ref"], r["v_ref"], r["q_meas"], r["kp"], r["kd"], j, N)
                 for r in runs]
        th = np.concatenate([x[0] for x in parts])
        y = np.concatenate([x[1] for x in parts])
        if len(y) > 300:
            fit, _ = ident.fit_harmonics(th, y, (1, 2, 6) if j in (1, 2) else (1, 2))
            rip = ident.update_ripple(rip, j, fit, step=1.0)
    p["ripple"] = rip
    return ident.apply_deltas(p, ident.missing_torque_fit(runs, gravity_fn), step=1.0)


def errors(p, truth):
    """Relative error (%) per parameter group, averaged over joints."""
    tr = {e["joint"]: complex(*e["terms"][0][1:]) for e in truth["ripple"]}
    idr = {e["joint"]: complex(*next(t for t in e["terms"] if t[0] == 1)[1:]) for e in p["ripple"]}
    # the plant's ripple is minus the compensation the truth parameters describe; identified = compensation
    rip = np.mean([abs(idr.get(j, 0) - tr[j]) / abs(tr[j]) for j in tr])
    f = p["friction"]

    def rel(a, b):
        a, b = np.asarray(a, float), np.asarray(b, float)
        return float(np.mean(np.abs(a - b) / np.maximum(np.abs(b), 1e-9)))
    return {"ripple 1st harmonic": 100 * rip, "Coulomb friction": 100 * rel(f["coulomb_nm"], truth["frictionloss"]),
            "viscous friction": 100 * rel(f["viscous_nm_s"], truth["damping"]),
            "rotor inertia": 100 * rel(p["armature_kgm2"], truth["armature"])}


def main():
    t0 = time.time()
    nom = Nominal()
    sim = MitArmSim(seed=3)
    truth = make_truth()
    start = load_params("b601_rs_start")
    pool = []
    rows = []
    for seed in range(POOL):
        tr = S.random_plan(nom, 100 + seed)
        log = sim.run(tr, start, record_true=False)
        pool.append(log)
        s = metrics.series(log["t"], 1000 * nom.tcp_many(log["q_ref"]), 1000 * nom.tcp_many(log["q_meas"]))
        rows += dataset.windows(log, s, run_id=f"random{100 + seed}", gravity_fn=nom.gravity)
    dataset.to_csv(rows, os.path.join(MEDIA, "learning_windows_example.csv"))
    print(f"pool of {POOL} runs, {len(rows)} windows ({time.time() - t0:.0f} s)")

    test = S.held_out(nom)
    ref = copy.deepcopy(load_params("b601_rs_params"))
    for k in ("mit_kp", "mit_kd", "mit_kd_hold"):
        ref[k] = start[k]
    for k in ("mit_kp_speed_table", "mit_kd_speed_table", "slow_bias"):
        ref.pop(k, None)

    def held(p):
        log = sim.run(test, p, record_true=False)
        s = metrics.series(log["t"], 1000 * nom.tcp_many(log["q_ref"]), 1000 * nom.tcp_many(log["q_meas"]))
        return metrics.score(s)["overall"]["path"]

    base_start, base_ref = held(start), held(ref)
    rng = np.random.default_rng(0)
    res = {}
    for n in SIZES:
        draws = 1 if n == POOL else DRAWS
        for _ in range(draws):
            pick = [pool[i] for i in rng.choice(POOL, n, replace=False)]
            p = identify(start, pick, nom.gravity)
            e = errors(p, truth)
            e["held-out path deviation"] = held(p)
            for k, v in e.items():
                res.setdefault(k, {}).setdefault(n, []).append(v)
        print(f"n={n} done ({time.time() - t0:.0f} s)")
    plans = [S.random_plan(nom, 100 + seed) for seed in range(max(ITER_SIZES))]
    it = {}
    for n in ITER_SIZES:
        p = copy.deepcopy(start)
        for _ in range(ROUNDS):
            logs = [sim.run(tr, p, record_true=False) for tr in plans[:n]]
            p = identify(p, logs, nom.gravity)
        e = errors(p, truth)
        e["held-out path deviation"] = held(p)
        for k, v in e.items():
            it.setdefault(k, {})[n] = v
        print(f"iterative n={n} done ({time.time() - t0:.0f} s)")

    fig, ax = plt.subplots(1, 3, figsize=(16, 4.3))
    one, itc = "#f47230", "#00b894"

    def band(a, key, col, label):
        med = [np.median(res[key][n]) for n in SIZES]
        a.fill_between(SIZES, [min(res[key][n]) for n in SIZES], [max(res[key][n]) for n in SIZES],
                       color=col, alpha=0.15, lw=0)
        a.plot(SIZES, med, "--o", color=col, ms=5, label=label)

    band(ax[0], "ripple 1st harmonic", one, "one shot (median, range over draws)")
    ax[0].plot(ITER_SIZES, [it["ripple 1st harmonic"][n] for n in ITER_SIZES], "-o", color=itc, ms=6,
               label=f"{ROUNDS} rounds (identify, run again, identify)")
    ax[0].set_ylabel("error vs. truth (% of the true value)")
    ax[0].set_title("a  Ripple: more runs narrow the spread, rounds remove the bias", loc="left", fontsize=10)
    for c, k in zip(("#257de0", "#f2a600", "#ee7fac"), ("Coulomb friction", "viscous friction", "rotor inertia")):
        ax[1].plot(ITER_SIZES, [it[k][n] for n in ITER_SIZES], "-o", color=c, ms=6, label=k)
    ax[1].set_ylabel("error vs. truth (% of the true value)")
    ax[1].set_title(f"b  Friction / inertia after {ROUNDS} rounds: values partly collinear", loc="left", fontsize=10)
    band(ax[2], "held-out path deviation", one, "one shot")
    ax[2].plot(ITER_SIZES, [it["held-out path deviation"][n] for n in ITER_SIZES], "-o", color=itc, ms=6,
               label=f"{ROUNDS} rounds")
    ax[2].axhline(base_start, color="#6a4ce2", lw=1, ls="--")  # violet: start, as in the other figures
    ax[2].text(SIZES[-1], base_start, "start parameters ", ha="right", va="bottom", fontsize=8, color=TXT2)
    ax[2].axhline(base_ref, color="#257de0", lw=1, ls=":")
    ax[2].text(SIZES[-1], base_ref, "true feed-forward, same gains ", ha="right", va="top", fontsize=8, color=TXT2)
    ax[2].set_ylim(0.15, 0.95)
    ax[2].set_ylabel("path deviation on the held-out plan (mm)")
    ax[2].set_title("c  What matters: accuracy on a plan not used for identification", loc="left", fontsize=10)
    for a in ax:
        a.set_xscale("log", base=2)
        a.set_xticks(SIZES, [str(n) for n in SIZES])
        a.set_xlabel("runs used for identification (about 30 s each)")
        a.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "learning_curve.png"))
    plt.close(fig)

    lines = ["# Learning curve (generated by examples/learning_curve.py)", "",
             f"Pool of {POOL} random plans run with the start parameters; one-shot identification from n of them; "
             f"median [min-max] over {DRAWS} random draws.", "",
             "| runs | " + " | ".join(res) + " |", "|---|" + "---|" * len(res)]
    for n in SIZES:
        fmt_ = lambda k, v: f"{v:.2f}" if "path" in k else f"{v:.1f}"  # noqa: E731
        lines.append(f"| {n} | " + " | ".join(f"{fmt_(k, np.median(res[k][n]))} [{fmt_(k, min(res[k][n]))}-{fmt_(k, max(res[k][n]))}]"
                                            for k in res) + " |")
    lines += ["", f"{ROUNDS} rounds (identify, run the same plans again, identify again), first n plans:", "",
              "| runs | " + " | ".join(it) + " |", "|---|" + "---|" * len(it)]
    lines += [f"| {n} | " + " | ".join(f"{it[k][n]:.1f}" if "path" not in k else f"{it[k][n]:.2f}" for k in it) + " |"
              for n in ITER_SIZES]
    lines += ["", "Parameter errors in % of the true value, held-out path deviation in mm.",
              f"Held-out path deviation with the start parameters: {base_start:.2f} mm; with the true feed-forward "
              f"and the same gains: {base_ref:.2f} mm.",
              f"`learning_windows_example.csv`: the {len(rows)} scored windows of the pool, one row each "
              "(conditions and outcomes), the table a data-driven model learns from."]
    with open(os.path.join(MEDIA, "learning_curve.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"done in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
