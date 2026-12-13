"""MuJoCo demo: the problems, the identification method and the improvement, in simulation.

  python examples/demo_sim.py            # ~3 min on one CPU core; writes media/sim_*.png and media/sim_results.md

Configurations compared (same simulated arm, see sim/plant.py):
  naive       v_des = 0, gravity only, no command lead            (where the project started)
  start       official gains + the first feed-forward             (params/b601_rs_start.json)
  identified  start, then identified from run logs with rebot_sysid.ident (this script, step by step)
  tuned       our parameter set measured on the real arm          (params/b601_rs_params.json)

The plant uses the effects identified on the real arm, so the simulation shows the mechanisms.
It has no link elasticity, temperature drift or real stiction, so its errors are smaller than on
the real arm; the measured real-arm results are in docs/.
"""
from __future__ import annotations

import copy
import json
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
import trajectories as T  # noqa: E402
from model import Nominal  # noqa: E402
from plant import MitArmSim, make_truth  # noqa: E402
from rebot_sysid import ident, load_params, metrics  # noqa: E402

MEDIA = os.path.join(ROOT, "media")
COL = dict(naive="#6a4ce2", start="#f47230", tuned="#257de0", identified="#00b894")
SLOTS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]   # categorical order, never cycled
REF, GRID, TXT, TXT2 = "#191919", "#e6e6e6", "#191919", "#666666"
STEP = 8 * np.pi / 65536
plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": TXT2, "xtick.color": TXT2,
                     "ytick.color": TXT2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
                     "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 1.2,
                     "figure.dpi": 110, "savefig.bbox": "tight"})


def held_out(nom):
    """A trajectory not used for identification: other shape, other speeds, other direction."""
    b = T.Builder(nom, q_start=T.DEMO_Q)
    b.hold(0.5)
    sp, dur = T.levels(((0.010, 6.0), (0.060, 5.0), (0.150, 4.0)))
    b.follow(T.rounded_rect(np.zeros(3), 0.10, 0.10, 0.04), sp, dur, "loop")
    b.hold(0.5)
    for sgn in (1, -1):
        sp, dur = T.stop_to_stop(0.08, 0.2, a_max=1.5)
        b.follow(T.line([0, 0, 0], [sgn * 0.08, 0, 0]), sp, dur, "x fast")
        b.hold(0.3)
    return b.result()


def naive_params():
    p = copy.deepcopy(load_params("b601_rs_start"))
    p["friction"] = dict(coulomb_nm=[0.0] * 6, viscous_nm_s=[0.0] * 6)
    p["ripple"], p["gravity_ff_scale"] = [], [1.0] * 6
    return p


RUN_KW = dict(naive=dict(lead_s=0.0, use_vdes=False))


class Lab:
    def __init__(self):
        self.nom = Nominal()
        self.sim = MitArmSim(seed=1)

    def run(self, traj, params, name="", **kw):
        kw = {**RUN_KW.get(name, {}), **kw}
        log = self.sim.run(traj, params, **kw)
        pr = 1000 * self.nom.tcp_many(log["q_ref"])
        pa = 1000 * self.nom.tcp_many(log["q_meas"])
        s = metrics.series(log["t"], pr, pa)
        return log, s, metrics.score(s)


# ------------------------------------------------------------------------------------------ steps
def identify(lab, dev_runs, start):
    """The identification loop on run logs only. Returns [(step label, params)]."""
    p = copy.deepcopy(start)
    steps = [("start", copy.deepcopy(p))]
    ripple_example = None
    for it in range(3):
        logs = [lab.sim.run(tr, p, record_true=False) for tr in dev_runs]
        rip = p["ripple"]
        for j in range(6):
            N = 126.0 if j < 3 else 140.0
            parts = [ident.ripple_residual(L["t"], L["q_ref"], L["v_ref"], L["q_meas"], L["kp"], L["kd"], j, N)
                     for L in logs]
            th = np.concatenate([x[0] for x in parts])
            y = np.concatenate([x[1] for x in parts])
            if len(y) < 300:
                continue
            fit, r2 = ident.fit_harmonics(th, y, (1, 2, 6) if j in (1, 2) else (1, 2))
            if it == 0 and j == 1:
                ripple_example = (th, y, fit)
            rip = ident.update_ripple(rip, j, fit, step=0.8)
        p["ripple"] = rip
        fit = ident.missing_torque_fit(logs, lab.nom.gravity)
        p = ident.apply_deltas(p, fit, step=0.7)
        steps.append((f"round {it + 1}", copy.deepcopy(p)))
    tuned = load_params("b601_rs_params")
    for k in ("mit_kp", "mit_kd", "mit_kd_hold", "mit_kp_speed_table", "mit_kd_speed_table"):
        p[k] = copy.deepcopy(tuned[k])
    steps.append(("+ gains", copy.deepcopy(p)))
    p["slow_bias"] = copy.deepcopy(tuned["slow_bias"])
    steps.append(("+ slow bias", copy.deepcopy(p)))
    return steps, ripple_example


# ------------------------------------------------------------------------------------------ figures
def fig_low_speed(lab):
    line = S.low_speed_line(lab.nom)
    roll = S.j6_slow_roll(lab.nom)
    fig, ax = plt.subplots(3, 1, figsize=(10, 8.6))
    res = {}
    for name in ("start", "tuned"):
        p = load_params(f"b601_rs_{'start' if name == 'start' else 'params'}")
        log, s, sc = lab.run(line, p)
        res[name] = sc
        # (a) tool speed from the true joint angles, first 5 mm/s pass
        qt = log["q_true_1khz"]
        n0, n1 = 500, 500 + 9000
        P = lab.nom.tcp_many(qt[n0:n1:5]) * 1000
        tt = np.arange(n0, n1, 5) / 1000.0
        sp = np.linalg.norm(np.gradient(P, tt, axis=0), axis=1)
        sp = np.convolve(sp, np.ones(4) / 4, mode="same")
        ax[0].plot(tt, sp, color=COL[name], label=name)
        dev = np.linalg.norm(s["e_c"], axis=1)
        ax[1].plot(log["t"], dev, color=COL[name], label=name)
        logr, _, _ = lab.run(roll, p)
        ax[2].plot(logr["t"], (logr["q_ref"][:, 5] - logr["q_meas"][:, 5]) / STEP, color=COL[name], label=name)
    Pp = lab.nom.tcp_many(line["q"][500:9500:5]) * 1000
    tp = np.arange(500, 9500, 5) / 1000.0
    ax[0].plot(tp, np.linalg.norm(np.gradient(Pp, tp, axis=0), axis=1), "--", color=REF, lw=1, label="planned")
    ax[0].set_ylabel("tool speed (mm/s)")
    ax[0].set_title("a  Straight line at 5 mm/s: tool speed (true motion, 1 kHz)", loc="left", fontsize=10)
    ax[1].set_ylabel("path deviation (mm)")
    ax[1].set_title("b  Same line, 5 and 10 mm/s out and back: distance to the planned path (encoders)",
                    loc="left", fontsize=10)
    ax[2].set_ylabel("J6 error (encoder steps)")
    ax[2].set_xlabel("time (s)")
    ax[2].set_title("c  Only J6 turns at 0.03 rad/s: over-compensated torque ripple makes it stop and go",
                    loc="left", fontsize=10)
    for a in ax:
        a.legend(frameon=False, ncol=3, loc="upper right")
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "sim_low_speed.png"))
    plt.close(fig)
    return res


def fig_path(lab, logs, plan):
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.6), sharex=True, sharey=True)
    k = 20.0
    cmap = matplotlib.colors.LinearSegmentedColormap.from_list("speed", ["#b6d5f8", "#338ced", "#0e3d7e"])
    for a, name in zip(ax, ("start", "tuned")):
        s = logs[name][1]
        m = np.isin(s["state"], ["cruise", "transition"])
        lbl = plan["label"][np.clip(np.round(s["t"] / 0.001).astype(int), 0, len(plan["label"]) - 1)]
        rect = (lbl == "rect") & m
        p = s["p_ref"][rect]
        near = s["p_act"][rect] - s["e_c"][rect]
        shown = near + k * s["e_c"][rect]
        c0 = p.mean(0)
        a.plot(p[:, 0] - c0[0], p[:, 1] - c0[1], "--", color=REF, lw=1, label="planned")
        sc = a.scatter(shown[:, 0] - c0[0], shown[:, 1] - c0[1], c=s["speed"][rect], cmap=cmap, vmin=0,
                       vmax=130, s=3, label=f"measured, deviation x{k:.0f}")
        r = metrics._stats(s, rect)
        a.set_title(f"{name}: path dev {r['path']:.2f} mm, steady {r['steady']:.2f} mm", loc="left", fontsize=10)
        a.set_aspect("equal")
        a.set_xlabel("x (mm)")
    ax[0].set_ylabel("y (mm)")
    ax[0].legend(frameon=False, loc="upper left", fontsize=8, markerscale=4)
    cb = fig.colorbar(sc, ax=ax, shrink=0.85, pad=0.02)
    cb.set_label("planned tool speed (mm/s)")
    fig.suptitle("Rounded rectangle, speed 15 -> 40 -> 80 -> 120 mm/s (top view; deviation magnified 20x)",
                 x=0.02, ha="left", fontsize=11)
    fig.savefig(os.path.join(MEDIA, "sim_path.png"))
    plt.close(fig)


def fig_bands(scores):
    names = [n for n in ("naive", "start", "identified", "tuned") if n in scores]
    bands = [b[2] for b in metrics.BANDS]
    fig, ax = plt.subplots(1, 2, figsize=(14, 4.2))
    for a, key, title in zip(ax, ("path", "steady"), ("path deviation (mm, RMS)", "steady deviation (mm, RMS)")):
        w = 0.8 / len(names)
        for i, n in enumerate(names):
            vals = []
            for b in bands:
                rows = [r for r in scores[n]["by"] if r["band"] == b]
                secs = sum(r["seconds"] for r in rows)
                vals.append(np.sqrt(sum(r[key] ** 2 * r["seconds"] for r in rows) / secs) if secs else np.nan)
            x = np.arange(len(bands)) + (i - (len(names) - 1) / 2) * w
            a.bar(x, vals, w * 0.92, color=COL[n], label=n)
            for xi, v in zip(x, vals):
                if np.isfinite(v):
                    a.text(xi, v, f"{v:.2f}", ha="center", va="bottom", fontsize=6.5, color=TXT)
        a.set_xticks(np.arange(len(bands)), [f"{b} mm/s" for b in bands])
        a.set_title(title, loc="left", fontsize=10)
        a.grid(axis="x", visible=False)
    ax[0].legend(frameon=False, ncol=4)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "sim_bands.png"))
    plt.close(fig)


def fig_latency(lab):
    fast = S.fast_lines(lab.nom)
    tuned = load_params("b601_rs_params")
    tuned_nb = copy.deepcopy(tuned)
    tuned_nb.pop("slow_bias")
    log0, _, sc0 = lab.run(fast, tuned_nb, lead_s=0.0)
    log1, _, sc1 = lab.run(fast, tuned_nb, lead_s=0.0055)
    lags = ident.lag_scan(log0["t"], log0["q_ref"], log0["q_meas"], log0["v_ref"])
    fig, ax = plt.subplots(1, 2, figsize=(12, 4))
    shifts = np.arange(0, 15.0001, 0.25)
    for j, (best, rms) in enumerate(lags):
        if rms is None:
            continue
        ax[0].plot(shifts, rms / rms.min(), color=SLOTS[j], label=f"J{j + 1}: {best * 1000:.1f} ms")
    ax[0].set_xlabel("time shift d (ms)")
    ax[0].set_ylabel("RMS(q_meas(t) - q_cmd(t - d)), relative")
    ax[0].set_title("a  Every joint lags by the same ~5 ms (8 ms hold + CAN), whatever its gain", loc="left",
                    fontsize=10)
    ax[0].legend(frameon=False, fontsize=8)
    j = 0
    for log, name, lab_ in ((log0, "start", "no command lead"), (log1, "tuned", "reference sampled 5.5 ms ahead")):
        ax[1].plot(log["t"], (log["q_ref"][:, j] - log["q_meas"][:, j]) / STEP, color=COL[name], label=lab_)
    ax[1].set_xlabel("time (s)")
    ax[1].set_ylabel("J1 error (encoder steps)")
    ax[1].set_title("b  250 mm/s lines: the lead removes the speed-proportional lag", loc="left", fontsize=10)
    ax[1].legend(frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "sim_latency.png"))
    plt.close(fig)
    return dict(lag_ms=[round(b * 1000, 2) for b, _ in lags], no_lead=sc0["overall"], lead=sc1["overall"])


def fig_identify(steps_scores, ripple_example, truth, tuned_score):
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.2))
    th, y, fit = ripple_example
    sel = np.random.default_rng(0).choice(len(th), min(4000, len(th)), replace=False)
    ang = np.mod(th[sel], 2 * np.pi)
    ax[0].scatter(np.degrees(ang), y[sel], s=2, color="#9dc8f7", label="residual torque samples")
    a = np.linspace(0, 2 * np.pi, 400)
    ax[0].plot(np.degrees(a), sum(c * np.cos(k * a) + s_ * np.sin(k * a) for k, c, s_ in fit if k != 6),
               color=COL["identified"], lw=2, label="fitted residual (1st + 2nd harmonic)")
    ax[0].set_xlabel("J2 electrical angle (deg)")
    ax[0].set_ylabel("-(Kp e + Kd de/dt), period-detrended (N*m)")
    ax[0].set_title("a  Ripple the start compensation misses (J2, start runs)", loc="left", fontsize=10)
    ax[0].set_ylim(np.percentile(y, 1), np.percentile(y, 99))
    ax[0].legend(frameon=False, fontsize=8, markerscale=4)
    labels = [s for s, _ in steps_scores]
    path = [sc["overall"]["path"] for _, sc in steps_scores]
    steady = [sc["overall"]["steady"] for _, sc in steps_scores]
    x = np.arange(len(labels))
    ax[1].plot(x, path, "-o", color=COL["identified"], ms=6, label="path deviation")
    ax[1].plot(x, steady, "-s", color=COL["start"], ms=6, label="steady deviation")
    for xi, v in zip(x, path):
        ax[1].text(xi, v + 0.02, f"{v:.2f}", ha="center", fontsize=8, color=TXT)
    ax[1].axhline(tuned_score["overall"]["path"], color=COL["tuned"], lw=1, ls=":")
    ax[1].text(len(x) - 1, tuned_score["overall"]["path"] - 0.05, "our real-arm set", ha="right", fontsize=8,
               color=TXT2)
    ax[1].set_xticks(x, labels, rotation=15)
    ax[1].set_ylabel("mm (RMS, held-out trajectory)")
    ax[1].set_title("b  Identified from run logs only, checked on a trajectory not used for it", loc="left",
                    fontsize=10)
    ax[1].legend(frameon=False)
    ax[1].grid(axis="x", visible=False)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "sim_identify.png"))
    plt.close(fig)


def fmt(o):
    return f"{o['path']:.2f} / {o['steady']:.2f} / {o['jitter']:.2f} / {o['along']:.2f} / {o['p95']:.2f} ({o['grade']})"


def main():
    os.makedirs(MEDIA, exist_ok=True)
    t0 = time.time()
    lab = Lab()
    mixed = S.mixed(lab.nom)
    test = held_out(lab.nom)
    roll = S.j6_slow_roll(lab.nom)
    print(f"trajectories ready ({time.time() - t0:.0f} s)")

    start = load_params("b601_rs_start")
    steps, rip_ex = identify(lab, [mixed, roll], start)
    identified = steps[-1][1]
    with open(os.path.join(MEDIA, "sim_identified_params.json"), "w") as f:
        json.dump(identified, f, indent=1)
    print(f"identification done ({time.time() - t0:.0f} s)")

    sets = dict(naive=naive_params(), start=start, identified=identified, tuned=load_params("b601_rs_params"))
    logs_mixed = {n: lab.run(mixed, p, n) for n, p in sets.items()}
    logs_test = {n: lab.run(test, p, n) for n, p in sets.items()}
    step_scores = [(lbl, lab.run(test, p)[2]) for lbl, p in steps]
    print(f"evaluation done ({time.time() - t0:.0f} s)")

    low = fig_low_speed(lab)
    fig_path(lab, logs_mixed, mixed)
    fig_bands({n: v[2] for n, v in logs_mixed.items()})
    lat = fig_latency(lab)
    fig_identify(step_scores, rip_ex, make_truth(), logs_test["tuned"][2])

    lines = ["# Simulation results (generated by examples/demo_sim.py)", "",
             "Each cell: path deviation / steady deviation / jitter / along-path / P95, mm (grade).", "",
             "| set | mixed plan (used for identification) | held-out plan |", "|---|---|---|"]
    for n in sets:
        lines.append(f"| {n} | {fmt(logs_mixed[n][2]['overall'])} | {fmt(logs_test[n][2]['overall'])} |")
    lines += ["", "Identification steps on the held-out plan (path / steady mm):", ""]
    lines += [f"- {lbl}: {sc['overall']['path']:.2f} / {sc['overall']['steady']:.2f}" for lbl, sc in step_scores]
    lines += ["", f"Lag per joint without command lead (ms): {lat['lag_ms']}",
              f"Fast lines without / with the 5.5 ms lead: {fmt(lat['no_lead'])} -> {fmt(lat['lead'])}",
              "", "Per speed band, mixed plan (path / steady / jitter, mm):", "",
              metrics.table({n: v[2] for n, v in logs_mixed.items()}, keys=("path", "steady", "jitter"))]
    truth = make_truth()
    p = identified
    lines += ["", "Identified vs. simulated truth:", "",
              "| | J1 | J2 | J3 | J4 | J5 | J6 |", "|---|---|---|---|---|---|---|"]

    def row(name, vals):
        return f"| {name} | " + " | ".join(f"{v:.3f}" for v in vals) + " |"
    amp = {e["joint"]: np.hypot(*e["terms"][0][1:]) for e in p["ripple"]}
    lines += [row("ripple 1st identified (N*m)", [amp.get(j, 0) for j in range(6)]),
              row("ripple 1st truth", [np.hypot(*e["terms"][0][1:]) for e in truth["ripple"]]),
              row("Coulomb identified", p["friction"]["coulomb_nm"]), row("Coulomb truth", truth["frictionloss"]),
              row("viscous identified", p["friction"]["viscous_nm_s"]), row("viscous truth", truth["damping"]),
              row("armature identified", p["armature_kgm2"]), row("armature truth", truth["armature"]),
              row("gravity offset identified", p["gravity_ff_offset_nm"]), row("gravity offset truth", truth["g_offset"])]
    with open(os.path.join(MEDIA, "sim_results.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"done in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
