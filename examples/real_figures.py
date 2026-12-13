"""Figures and tables from the real-arm logs in data/real_logs (same trajectory, before / after).

  python examples/real_figures.py        # writes media/real_*.png and media/real_results.md

Each log is the 8 ms command / feedback stream of one run on our arm (see data/real_logs/index.json).
Tool point = forward kinematics of the encoder angles (the same TCP point as in our evaluation).
"""
from __future__ import annotations

import json
import os
import sys

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "sim"))
from model import Nominal  # noqa: E402
from rebot_sysid import metrics  # noqa: E402

DATA = os.path.join(ROOT, "data", "real_logs")
MEDIA = os.path.join(ROOT, "media")
LEAD = 0.0055
STEP = 8 * np.pi / 65536
BEFORE, AFTER, REF, TXT, TXT2 = "#f47230", "#257de0", "#191919", "#191919", "#666666"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": TXT2, "xtick.color": TXT2,
                     "ytick.color": TXT2, "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6,
                     "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 1.1,
                     "figure.dpi": 110, "savefig.bbox": "tight"})
NOM = Nominal()


def load(name):
    d = np.load(os.path.join(DATA, name + ".npz"))
    t = d["t"].astype(float)
    q_cmd, v = d["q_cmd"].astype(float), d["v_ref"].astype(float)
    q_ref = q_cmd - v * LEAD
    q_meas = d["q_meas"].astype(float)
    pr = 1000 * NOM.tcp_many(q_ref)
    pa = 1000 * NOM.tcp_many(q_meas)
    s = metrics.series(t, pr, pa)
    return dict(t=t, q_ref=q_ref, v_ref=v, q_meas=q_meas, s=s, score=metrics.score(s))


def band_values(score, key):
    out = []
    for b in [x[2] for x in metrics.BANDS]:
        rows = [r for r in score["by"] if r["band"] == b]
        secs = sum(r["seconds"] for r in rows)
        out.append(np.sqrt(sum(r[key] ** 2 * r["seconds"] for r in rows) / secs) if secs else np.nan)
    return out


def bars(ax, before, after, key, title, labels):
    bands = [x[2] for x in metrics.BANDS]
    x = np.arange(len(bands))
    for i, (sc, col, lab) in enumerate(((before, BEFORE, labels[0]), (after, AFTER, labels[1]))):
        vals = band_values(sc, key)
        xx = x + (i - 0.5) * 0.38
        ax.bar(xx, vals, 0.35, color=col, label=lab)
        for xi, v in zip(xx, vals):
            if np.isfinite(v):
                ax.text(xi, v, f"{v:.2f}", ha="center", va="bottom", fontsize=7, color=TXT)
    ax.set_xticks(x, [f"{b}" for b in bands])
    ax.set_xlabel("planned tool speed (mm/s)")
    ax.set_title(title, loc="left", fontsize=10)
    ax.grid(axis="x", visible=False)
    ax.legend(frameon=False, fontsize=8)


def slow_window(r, j, lo, hi, length):
    """Start time of the longest stretch where joint j turns at lo..hi rad/s (for zoomed panels)."""
    m = (np.abs(r["v_ref"][:, j]) > lo) & (np.abs(r["v_ref"][:, j]) < hi)
    best, start, cur = 0, 0.0, None
    for i, ok in enumerate(m):
        if ok and cur is None:
            cur = i
        if (not ok or i == len(m) - 1) and cur is not None:
            if i - cur > best:
                best, start = i - cur, r["t"][cur]
            cur = None
    return start, start + length


def main():
    runs = {n: load(n) for n in ("random429_start", "random429_ff", "random431_ripple_old", "random431_ripple_new",
                                 "xline_no_h6", "xline_h6", "common450_v25", "common450_v34",
                                 "warmup_start", "warmup_armature",
                                 "test902_v34", "test902_v41", "test903_v34", "test903_v41")}
    # ---------------------------------------------------------------- per-band bars
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.2))
    bars(ax[0], runs["random429_start"]["score"], runs["random429_ff"]["score"], "path",
         "a  Random trajectory: path deviation (mm)", ("start", "identified feed-forward"))
    bars(ax[1], runs["random429_start"]["score"], runs["random429_ff"]["score"], "steady",
         "b  Same runs: steady deviation (mm)", ("start", "identified feed-forward"))
    bars(ax[2], runs["common450_v25"]["score"], runs["common450_v34"]["score"], "path",
         "c  Common speeds: path deviation (mm)", ("before", "final set"))
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "real_bands.png"))
    plt.close(fig)

    # ---------------------------------------------------------------- low speed: J6 ripple, J3 6th harmonic
    fig, ax = plt.subplots(2, 1, figsize=(11, 6.4))
    for name, col, lab in (("random431_ripple_old", BEFORE, "old ripple compensation"),
                           ("random431_ripple_new", AFTER, "ripple re-identified")):
        r = runs[name]
        t0, t1 = slow_window(runs["random431_ripple_old"], 5, 0.015, 0.09, 10.0)
        m = (r["t"] >= t0) & (r["t"] <= t1)
        ax[0].plot(r["t"][m] - t0, (r["q_ref"][m, 5] - r["q_meas"][m, 5]) / STEP, color=col, label=lab)
    ax[0].set_ylabel("J6 error (encoder steps)")
    ax[0].set_title("a  Real arm, J6 turning slowly (0.015-0.09 rad/s): stop-and-go from a wrong ripple compensation",
                    loc="left", fontsize=10)
    ax[0].legend(frameon=False, ncol=2)
    for name, col, lab in (("xline_no_h6", BEFORE, "no 6th-harmonic compensation"),
                           ("xline_h6", AFTER, "J2/J3 6th harmonic compensated")):
        r = runs[name]
        t0, t1 = slow_window(runs["xline_no_h6"], 2, 0.01, 0.05, 10.0)
        m = (r["t"] >= t0) & (r["t"] <= t1)
        e = (r["q_ref"][m, 2] - r["q_meas"][m, 2]) / STEP
        ax[1].plot(r["t"][m] - t0, e - np.convolve(e, np.ones(63) / 63, mode="same"), color=col, label=lab)
    ax[1].set_ylabel("J3 error, 0.5 s trend removed (steps)")
    ax[1].set_xlabel("time in window (s)")
    ax[1].set_title("b  Real arm, slow X line: J3 jitter at 6 x 126 cycles per turn (load-dependent torque ripple)",
                    loc="left", fontsize=10)
    ax[1].legend(frameon=False, ncol=2)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "real_low_speed.png"))
    plt.close(fig)

    # ---------------------------------------------------------------- mid band on held-out test trajectories
    def pooled(*names):
        return dict(by=[row for n in names for row in runs[n]["score"]["by"]])
    before, after = pooled("test902_v34", "test903_v34"), pooled("test902_v41", "test903_v41")
    fig, ax = plt.subplots(2, 3, figsize=(16, 8.2), gridspec_kw=dict(height_ratios=[1, 0.9]))
    for a, key, title in ((ax[0, 0], "path", "a  Held-out test trajectories (2 runs each): path deviation (mm)"),
                          (ax[0, 1], "steady", "b  Steady deviation (mm)"),
                          (ax[0, 2], "jitter", "c  Jitter (mm)")):
        bars(a, before, after, key, title, ("before the mid-band work", "mid-band set"))
    gs = ax[1, 0].get_gridspec()
    for a in ax[1, :]:
        a.remove()
    big = fig.add_subplot(gs[1, :])
    t0, t1 = slow_window(runs["test903_v34"], 2, 0.06, 0.2, 6.0)
    for name, col, lab in (("test903_v34", BEFORE, "before the mid-band work"), ("test903_v41", AFTER, "mid-band set")):
        r = runs[name]
        m = (r["t"] >= t0) & (r["t"] <= t1)
        e = (r["q_ref"][m, 2] - r["q_meas"][m, 2]) / STEP
        big.plot(r["t"][m] - t0, e - np.convolve(e, np.ones(63) / 63, mode="same"), color=col, label=lab)
    big.set_ylabel("J3 error, 0.5 s trend removed (steps)")
    big.set_xlabel("time in window (s)")
    big.set_title("d  Held-out test:903, J3 at 0.06-0.2 rad/s: the 96-per-turn gear-mesh torque is compensated",
                  loc="left", fontsize=10)
    big.legend(frameon=False, ncol=2)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "real_midband.png"))
    plt.close(fig)

    # ---------------------------------------------------------------- tables
    def fmt(o):
        return (f"{o['path']:.2f} / {o['steady']:.2f} / {o['jitter']:.2f} / {o['along']:.2f} / "
                f"{o['p95']:.2f} ({o['grade']})")
    pairs = [("random429_start", "random429_ff", "random trajectory, start -> identified feed-forward + J1 stiffness"),
             ("random431_ripple_old", "random431_ripple_new", "random trajectory, ripple re-identified"),
             ("xline_no_h6", "xline_h6", "slow X lines 3-20 mm/s, + J2/J3 6th harmonic"),
             ("common450_v25", "common450_v34", "common speeds 5-150 mm/s, -> final set"),
             ("warmup_start", "warmup_armature", "XYZ warm-up up to 350 mm/s, start -> + armature"),
             ("test902_v34", "test902_v41", "held-out test:902, 15-150 mm/s, before -> mid-band set (v41 ran second)"),
             ("test903_v34", "test903_v41", "held-out test:903, 15-150 mm/s, before -> mid-band set (v41 ran first)")]
    lines = ["# Real-arm results (generated by examples/real_figures.py from data/real_logs)", "",
             "Each cell: path deviation / steady deviation / jitter / along-path / P95, mm (grade). Same trajectory "
             "for before and after; single runs, run-to-run noise about +-19 %.", "",
             "| comparison | before | after |", "|---|---|---|"]
    for a, b, desc in pairs:
        lines.append(f"| {desc} | {fmt(runs[a]['score']['overall'])} | {fmt(runs[b]['score']['overall'])} |")
    lines += ["", "Per speed band, common-speed trajectory (path / steady / jitter, mm):", "",
              metrics.table({"before": runs["common450_v25"]["score"], "final": runs["common450_v34"]["score"]},
                            keys=("path", "steady", "jitter"))]
    for t in ("902", "903"):
        lines += ["", f"Per speed band, held-out test:{t} (path / steady / jitter, mm):", "",
                  metrics.table({"before": runs[f"test{t}_v34"]["score"], "mid-band set": runs[f"test{t}_v41"]["score"]},
                                keys=("path", "steady", "jitter"))]
    with open(os.path.join(MEDIA, "real_results.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    with open(os.path.join(DATA, "index.json")) as f:
        json.load(f)


if __name__ == "__main__":
    main()
