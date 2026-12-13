"""Run a parameter set with one command: on the MuJoCo simulation or on a real reBot B601-RS.

  python examples/run_arm.py --sim                     # no hardware: our parameters vs the start parameters
  python examples/run_arm.py                           # real arm: demo rectangle 15 -> 120 mm/s, our parameters
  python examples/run_arm.py --params my_params.json   # your own parameter file (same keys, any values)
  python examples/run_arm.py --traj my_traj.csv        # your own joint trajectory: columns t,q1..q6 (s, rad)
                                                       #   optional v1..v6, a1..a6; or .npz with t, q[, v, a]
  python examples/run_arm.py --payload none           # stock arm: gripper only (ours has a TPU base + wrist camera)
  python examples/run_arm.py --payload 0.2,-0.1,0,0    # your own end payload: kg, centre of mass x,y,z (m, gripper_end)
  python examples/run_arm.py --hw rebotarm_rs.yaml     # hardware config of the official Seeed SDK

Real arm: needs the official Seeed SDK (github.com/Seeed-Projects/reBotArm_control_py, with motorbridge) and the
arm on CAN. The script enables the 6 arm joints in MIT mode where they are, moves smoothly to the start of the
trajectory, runs it, moves back to where it started and disables. The gripper is not touched. Ctrl+C stops the
trajectory and moves back slowly before disabling; a second Ctrl+C disables at once (the arm then falls onto its
rest). No other limits are applied: parameters and gains are used as given, tracking errors are only recorded.
Each run is saved to runs/ in the data/real_logs format, so examples/identify_logs.py can refine your parameters.
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "sim"))
from rebot_sysid import metrics  # noqa: E402
from rebot_sysid.runner import MitRunner, SeeedArm, as_traj, load_any  # noqa: E402

LEAD = 0.0055


def read_traj(path):
    if path.endswith(".npz"):
        d = np.load(path)
        return dict(t=d["t"], q=d["q"], v=d["v"] if "v" in d else None, a=d["a"] if "a" in d else None)
    import csv
    rows = list(csv.DictReader(open(path)))
    col = lambda k: np.array([[float(r[f"{k}{j}"]) for j in range(1, 7)] for r in rows])  # noqa: E731
    keys = rows[0].keys()
    return dict(t=np.array([float(r["t"]) for r in rows]), q=col("q"),
                v=col("v") if "v1" in keys else None, a=col("a") if "a1" in keys else None)


def smooth(traj, window_s=0.08, passes=3):
    """Zero-phase moving average of q (repeated -> close to Gaussian), then v and a by differentiation.
    The IK-built demo has tiny steps that differentiate into acceleration / jerk spikes; on a real arm the
    inertia feed-forward would turn them into torque kicks."""
    t, q = np.asarray(traj["t"], float), np.asarray(traj["q"], float)
    n = max(3, int(round(window_s / np.median(np.diff(t)))) | 1)
    pad = n * passes
    x = np.vstack([np.repeat(q[:1], pad, 0), q, np.repeat(q[-1:], pad, 0)])
    k = np.ones(n) / n
    for _ in range(passes):
        x = np.column_stack([np.convolve(x[:, j], k, mode="same") for j in range(x.shape[1])])
    q = x[pad:-pad]
    v = np.gradient(q, t, axis=0)
    return dict(t=t, q=q, v=v, a=np.gradient(v, t, axis=0))


def demo_traj(nom):
    import scenarios
    return smooth(scenarios.speed_rect(nom))  # rounded rectangle 140 x 90 mm, 15 -> 40 -> 80 -> 120 mm/s


def report(nom, t, q_cmd, v_ref, q_meas, title):
    p_ref = 1000 * nom.tcp_many(np.asarray(q_cmd) - np.asarray(v_ref) * LEAD)
    p_act = 1000 * nom.tcp_many(np.asarray(q_meas))
    sc = metrics.score(metrics.series(np.asarray(t), p_ref, p_act))
    o = sc["overall"]
    print(f"{title}: path {o['path']:.2f} / steady {o['steady']:.2f} / jitter {o['jitter']:.2f} / "
          f"P95 {o['p95']:.2f} mm (grade {o['grade']})")
    return sc


PAYLOAD_TEXT = {"ours": "ours = TPU base + wrist camera on the stock gripper, 127 g (the parameters were identified with it)",
                "none": "none = stock arm, gripper only"}


def sim_rate(traj, dt=0.001):
    """The simulated plant steps through the trajectory one sample per 1 ms step: resample other rates."""
    t = np.asarray(traj["t"], float)
    if abs(float(np.median(np.diff(t))) - dt) < 1e-9:
        return traj
    tg = np.arange(0.0, t[-1] + 1e-9, dt)
    out = {k: np.stack([np.interp(tg, t, np.asarray(traj[k])[:, j]) for j in range(6)], 1) for k in ("q", "v", "a")}
    out["t"] = tg
    return out


def run_sim(args, nom, traj):
    from plant import MitArmSim
    traj = sim_rate(traj)
    print("simulation = our arm (stock gripper + TPU base + wrist camera, 127 g)")
    sets = {"start parameters": load_any("b601_rs_start")} if args.params is None else {}
    sets["parameters" if args.params else "our parameters"] = load_any(args.params or "b601_rs_params")
    scores = {}
    for name, p in sets.items():
        out = MitArmSim(seed=0).run(traj, p, record_true=False)
        scores[name] = report(nom, out["t"], out["q_cmd"], out["v_ref"], out["q_meas"], f"[sim] {name}")
    print("\n" + metrics.table(scores, keys=("path", "steady", "jitter")))


def run_real(args, nom, traj):
    params = load_any(args.params or "b601_rs_params")
    print(f"parameters: {args.params or 'params/b601_rs_params.json'}")
    print(f"end payload: {PAYLOAD_TEXT.get(args.payload, args.payload)}  (--payload ours | none | kg,x,y,z)")
    print(f"trajectory: {args.traj or 'demo rectangle'} ({traj['t'][-1]:.1f} s)")
    print("The 6 arm joints will be enabled in MIT mode where they are, move to the trajectory start (6 s), "
          "run it, move back (6 s) and be disabled. Ctrl+C to stop. Starting in 5 s ...")
    time.sleep(5.0)
    run = MitRunner(SeeedArm(args.hw), params, dyn=nom)       # nom = model with the chosen payload
    try:
        run.enable()
        run.goto(traj["q"][0], seconds=args.move_s)
        run.play(traj)
        run.goto(run.start_q, seconds=args.move_s)
    except KeyboardInterrupt:
        print("\nstopped: moving back slowly (Ctrl+C again disables at once) ...")
        try:
            run.q_hold = run.backend.read()[0]
            run.goto(run.start_q, seconds=args.move_s)
        except KeyboardInterrupt:
            print("disabling now")
    finally:
        run.disable()
        run.backend.close()
    os.makedirs(os.path.join(ROOT, "runs"), exist_ok=True)
    path = run.save(os.path.join(ROOT, "runs", time.strftime("run_%Y%m%d_%H%M%S.npz")))
    print(f"saved {path}")
    if run.tracking_events:
        print("recorded tracking errors > 0.06 rad:", run.tracking_events)
    L = run.log
    report(nom, L["t"], L["q_cmd"], L["v_ref"], L["q_meas"], "[real arm] whole run")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="MuJoCo simulation instead of the real arm")
    ap.add_argument("--params", help="parameter JSON (default: params/b601_rs_params.json)")
    ap.add_argument("--traj", help="joint trajectory .csv (t,q1..q6[,v1..v6,a1..a6]) or .npz (t, q[, v, a])")
    ap.add_argument("--hw", help="hardware YAML of the official Seeed SDK (default: the SDK's default)")
    ap.add_argument("--move-s", type=float, default=6.0, help="seconds for the moves to the start and back")
    ap.add_argument("--payload", default="ours",
                    help='end payload on the stock gripper: "ours" (TPU base + wrist camera, 127 g; default), "none" '
                         '(stock arm), or "kg,x,y,z" (centre of mass in the gripper_end frame, m)')
    args = ap.parse_args()
    from model import Nominal
    nom = Nominal(payload=args.payload if not args.sim else "ours")
    traj = as_traj(read_traj(args.traj)) if args.traj else demo_traj(Nominal())   # demo path: same for any payload
    (run_sim if args.sim else run_real)(args, nom, traj)


if __name__ == "__main__":
    main()
