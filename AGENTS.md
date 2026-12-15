# AGENTS.md: reproducing this repository with an AI coding agent

**English** | [中文](AGENTS_zh.md)

This file is for AI coding agents (Claude Code, Codex, Cursor, ...) and for people who use one. It says what to
run, what the results must be, how to run the real arm safely, and how to report. Chinese guide for people:
[docs/zh/agent_reproduction.md](docs/zh/agent_reproduction.md).

## 0. Ground rules (read first)

1. **Offline first.** Levels 0-2 below never touch hardware. Do them before anything else.
2. **The real arm moves only with a person's go-ahead.** Before every real-arm command, tell the person what will
   move (joints, range, duration, speed). Wait for an explicit "yes" in the conversation. Someone must be at the
   arm with a hand near the power switch. A go-ahead for one run does not cover the next one.
3. **One controller on the CAN bus.** Before enabling, make sure no other program drives the arm: no ROS driver,
   web console, other script, or other agent / session. Two controllers on one bus fight each other.
4. **Do not move the goalposts.** Do not change parameters, thresholds or `repro/expected.json` after seeing a
   result. Record every run, failed ones included, and report deviations instead of hiding them.
5. **Payload.** `--payload` must describe the real end effector:
   - `ours`: our stock gripper plus a TPU base and a wrist camera, 127 g extra;
   - `none`: stock arm;
   - `kg,x,y,z`: your own end effector.

   A missing 127 g in the model leaves the tool about 1 mm off (simulation: path 0.19 -> 1.01 mm). Jitter is not
   affected.
6. **Temperature.** Rest when any motor is above 65 °C. On our arm, J3 sometimes sticks above about 55 °C.
7. **Paired comparisons.** Compare two parameter sets on the same trajectory and alternate their order between
   trajectories. Single runs differ by about ±19 % from run to run.
8. **Never re-zero the motors** as part of a test. Ripple and gear terms are tied to the joint zero. After a
   re-zero they must be identified again.

## 1. Setup

```bash
python -m pip install -r requirements.txt          # numpy, mujoco, matplotlib, imageio, pillow, pytest
# real arm only: the official Seeed SDK with motorbridge, and CAN at 1 Mbit/s (ask the person to run sudo)
python -m pip install git+https://github.com/Seeed-Projects/reBotArm_control_py.git
sudo ip link set can0 up type can bitrate 1000000
```

Python 3.10 or 3.11 (the Seeed SDK requires < 3.12).

## 2. Levels 0-2: one command, no hardware

```bash
python repro/check.py            # ~5 min on one core; --quick skips the simulation
```

It writes `repro/out/report.md` and exits 0 when every check passes (27 checks since v0.5, 2026-12-15; v0.4 had 18):

| Level | What it reproduces | From |
|---|---|---|
| 0 | unit tests: feed-forward terms only act in their band, direction flip, angle window, temperature scaling, runner loop at 125 Hz, payload model, metrics | `tests/` |
| 1 | held-out test trajectories before / after the mid-band work (path / steady / jitter / P95 per run) | `data/real_logs/test90*_v*.npz` |
| 1 | J6 ripple: the old compensation 0.175 N·m was about 6x too large (needed 0.030) | `random431_ripple_old.npz` |
| 1 | gear-mesh periods: scan peaks J2 96 / 126, J3 96 / 192, J4 108 / 240 per turn; torque per direction equals the shipped `gear_ripple` within 15 % / 12°; residual <= 0.03 N·m in runs that use the terms | `*_v34.npz`, `*_v41.npz` |
| 1 | J2 position map: a map fitted on one run removes >= 30 % of the slow torque need of another (we get 50 / 70 %) | `test90*_v41.npz` |
| 1 | time base (v0.5): the logged position is 5.5–8 ms old on every joint; true tool-point timing v41 -7.4 ms, v45 -1.6 ms (dev:460, high:201); path / steady deviation from logged vs true-time positions differ <= 0.02 mm | `dev460_*.npz`, `high201_*.npz` |
| 2 | simulation, demo rectangle: start parameters path 0.99 mm (C) -> our parameters 0.19 mm (A); since v0.5 (the simulated plant reads positions 5.75–7.25 ms old like the real arm, v45 set) 1.02 mm (C) -> 0.20 mm (A) | `examples/run_arm.py --sim` |

If a check fails, report it as it is: the command, the output, and the numbers next to the expected ones. Look for
the cause before changing anything. The usual causes are a different MuJoCo / numpy version (small numeric
differences) or an edited parameter file.

Individual tools:

```bash
python examples/evaluate_run.py data/real_logs/test902_v34.npz --compare data/real_logs/test902_v41.npz
python examples/identify_mid_band.py --posmap          # gear periods + J2 map from our logs
python examples/identify_logs.py data/real_logs/params/steady_ff_v18.json data/real_logs/random431_ripple_old.npz --no-ff
python examples/demo_sim.py                            # figures; overwrites media/sim_*.png
python examples/real_figures.py                        # figures; overwrites media/real_*.png
```

## 3. Level 3: the real arm (with a person, see rule 2)

### 3.1 Smoke test: our parameters, demo rectangle (~40 s)

```bash
python examples/run_arm.py --payload ours        # or none / kg,x,y,z: what is really on the arm
python examples/evaluate_run.py runs/run_<time>.npz
```

What happens:
1. The 6 arm joints are enabled where they rest.
2. A smooth move (6 s) to the start pose: tool 34° down, about 0.43 m in front of the base and 0.31 m high.
3. A 140 × 90 mm rounded rectangle at 15 -> 120 mm/s (26 s).
4. A move back (6 s), then the joints are disabled. The gripper is not touched.

Ctrl+C stops and moves back slowly; a second Ctrl+C disables at once. When disabled, the arm falls onto its rest,
so start from a supported pose.

Our arm gave: control period 8.00 ms (median), no tracking error > 0.06 rad, rectangle path / steady / jitter /
P95 = 0.44 / 0.32 / 0.27 / 0.77 mm.

### 3.2 Paired held-out test: before / after the mid-band work (~4 × 4 min)

Joint ranges: J2 29-120°, J3 20-135°, J4 -73..+80°. Check the clearance around the arm first. Each run
starts and ends at the trajectory's first pose; `run_arm.py` moves there first.

```bash
P34=data/real_logs/params/steady_ff_v34.json; P41=params/b601_rs_params.json
python examples/run_arm.py --traj data/trajectories/test902.npz --params $P34    # trajectory 902: v34 first
python examples/run_arm.py --traj data/trajectories/test902.npz --params $P41
python examples/run_arm.py --traj data/trajectories/test903.npz --params $P41    # trajectory 903: v41 first
python examples/run_arm.py --traj data/trajectories/test903.npz --params $P34
python examples/evaluate_run.py runs/<902 v34>.npz --compare runs/<902 v41>.npz
python examples/evaluate_run.py runs/<903 v34>.npz --compare runs/<903 v41>.npz
```

On our arm, all 12 mid-band cells improved:
- path deviation -20 to -46 %;
- jitter -26 to -56 %;
- overall 0.69 -> 0.53 mm and 0.75 -> 0.48 mm.

On another arm the ripple and gear phases are not ours (rule 8). Expect the direction of the changes, not the
numbers, and do 3.3 first for the full effect.

`evaluate_run.py` lists every joint excursion over 0.5°. Explain each one. On our arm, a wrist cable pulled J6
(-1.8° at J6 +69°): a hardware issue, not a parameter.

### 3.3 Identify your own arm

1. **Run with the start parameters.** Use a few trajectories with mid speeds, for example the two test trajectories
   with `--params params/b601_rs_start.json`. Logs go to `runs/`.
2. **Ripple and missing torque:**

   ```bash
   python examples/identify_logs.py params/b601_rs_start.json runs/a.npz runs/b.npz --payload ... --out my.json
   ```

3. **Run again with `my.json`, then identify again.** Two or three rounds remove the bias.
4. **Mid-band gear periods and J2 map** (method: docs/zh/method.md step 4b):

   ```bash
   python examples/identify_mid_band.py --logs runs/a.npz runs/b.npz runs/c.npz --params my.json --out gear.json
   ```

   Accept a period only if every run gives the same amplitude and phase per direction. Copy the entries into
   `"gear_ripple"` of `my.json`. For the J2 map, `--check` the runs that already use the terms, add `--posmap`, and
   keep it only if the held-out reduction is clearly positive.
5. **Paired test as in 3.2,** with your start parameters vs `my.json`.

## 4. How to report

- The environment: OS, Python, numpy and mujoco versions, and the SDK commit.
- The commands that were run, in order.
- The check table (`repro/out/report.md`).
- Per real-arm run:
  - date and time, parameter file, trajectory, payload;
  - motor temperatures if known;
  - path / steady / jitter / P95;
  - joint excursions and their explanation.
- Paired comparisons: per band and in %, with the run order.
- Anything unexpected, as it happened (failed runs, stops, noises the person heard).

## 5. Pitfalls we hit (each cost hours)

- **Time alignment.** The motor holds each 8 ms command, so every joint lags about 5.5 ms. Measure and learn errors
  against `q_cmd - v_ref * 5.5 ms`. Otherwise the delay looks like viscous friction (`b = Kp × delay`).
- **Use the gains that were really applied.** That means the scheduled Kp / Kd at each sample.
- **At 1-4 Hz the inertia term is as large as `Kp e`.** A disturbance estimate without `M(q) ë` is wrong in
  amplitude and phase.
- **Fit periodic terms per direction of motion.** Direction-dependent parts cancel in a pooled fit: our J3
  96-per-turn term showed 8 % pooled but 49-57 % in one direction.
- **The host model must be the one the parameters were identified with.** The link inertials in
  `sim/assets/b601_rs_desc.json` are the measured Seeed RS URDF. With the older inertials, J2 gravity was
  0.52 N·m off.
- **Trajectories built by inverse kinematics need smoothing** before they go to the arm. Raw differentiation gave
  8.9 rad/s² and about 4000 rad/s³ spikes; the inertia feed-forward turns those into torque kicks.
- **6th-harmonic ripple at mid speed is not a lever.** At 10-40 Hz the arm's inertia filters it: twice the
  compensation, same residual.
- **Hardware first.** A cable pulling a joint, a hot J3, or a loose CAN wire looks like a parameter problem in the
  data. Check the tracking-anomaly list before tuning.

## 6. Files

| Path | What |
|---|---|
| `rebot_sysid/feedforward.py` | feed-forward, gain schedule, ripple (temperature), `GearRipple`, slow bias estimator |
| `rebot_sysid/runner.py` | `MitRunner` (125 Hz MIT loop for any backend), `SeeedArm` (official SDK) |
| `rebot_sysid/ident.py`, `periodic.py` | identification: delay, ripple, missing torque; gear periods, J2 map |
| `rebot_sysid/metrics.py` | path / steady / jitter / along-path / P95, per speed band, grades |
| `examples/run_arm.py` | one-command run, sim or real arm |
| `examples/evaluate_run.py` | evaluate / compare runs, tracking anomalies |
| `examples/identify_logs.py`, `identify_mid_band.py` | identification from logs |
| `examples/trajectory_from_log.py` | turn a log into a trajectory for `run_arm.py --traj` |
| `data/real_logs/`, `data/trajectories/` | our runs (8 ms streams) and the two held-out test trajectories |
| `repro/check.py`, `repro/expected.json` | automatic reproduction of levels 0-2 |
| `docs/zh/` | results and theory, method, validation, transfer to another arm, learning from data |
