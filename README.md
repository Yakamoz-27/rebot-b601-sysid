# reBot B601-RS: system identification and feed-forward tuning

**English** | [中文](README_zh.md)

Measured parameters, identification tools and real-arm logs for the **Seeed reBot Arm B601-RS** (RobStride RS06 / RS00
motors, MIT mode, 125 Hz). Everything is measured with the motor encoders only.

> **Work in progress.** Parameters and conclusions are updated as new data comes in. Current parameter version:
> `steady_ff_v45` (2026-12-15; v0.4 was `steady_ff_v41`, 2026-12-13), see [CHANGELOG.md](CHANGELOG.md). The documentation of
> earlier versions is kept unchanged in [docs/versions/](docs/versions/).

> [!TIP]
> **Latest update v0.5 (2026-12-15): the logged encoder position is a fixed 6–7.5 ms old.** The "measured" joint angle
> logged next to each command is the controller's cached value, 6–7.5 ms old (J6 … J1). Every analysis that compared
> measured and commanded positions in time was biased by it: the v0.4 viscous feed-forward (0.44–0.92) mostly cancelled
> this logging age and drove the real joints ~7 ms AHEAD of the plan. Identified on true time (raw CAN frames), the
> physical viscous friction is only 0–0.16.
>
> - Stepwise real-arm validation (v42–v45): tool-point true timing from 7.4 ms early to 1.6 ms early, true along-path
>   error 0.51 → 0.32 mm, path accuracy unchanged, high speed not worse.
> - Path and steady deviation are not affected by the logging age (≤ 1 %); all conclusions based on them stand.
> - Details (Chinese): [docs/zh/update_2026-12-15_timebase.md](docs/zh/update_2026-12-15_timebase.md); reproduce:
>   `python examples/timing_check.py`; tools: `rebot_sysid/timing.py`. Affected places below are marked "v0.5 update".

> [!NOTE]
> **Scope: generalises reasonably.**
>
> - **Where it was identified:** on our arm only. The end is the stock gripper + TPU base + wrist camera, 127 g extra.
>   The workspace is the tool in front of the robot at z ≈ 0.2–0.55 m, 5–200 mm/s, motors at 30–65 °C.
> - **What carries over:** most terms are properties of the motors and gears, so they carry over to the same model.
> - **What to identify on each arm:** the phases of the ripple and gear-mesh torques, the constant gravity offsets and
>   the payload, see [below](#can-i-use-these-parameters-on-my-arm).
> - **Outside that workspace:** accuracy drops gradually; it does not fail. The enlarged XYZ sequence stays at 0.79 mm
>   overall, with one 4.3 mm transient where J2 reaches far out ([figure](media/real_xyz_large.png)).
>
> A fully global set needs more data across regions, payloads, temperatures and arms; the method is in
> [docs/zh/learning.md](docs/zh/learning.md).

> [!IMPORTANT]
> **Why the reBot B601-RS shakes and misses its path, and what fixes it** (all measured on the real arm with the motor encoders)
>
> 1. **The command arrives 5–6.5 ms late.**
>    - **Cause:** the motor holds each 8 ms command until the next one (zero-order hold, 4 ms late on average) and CAN adds ~1 ms. The tool trails the path, and in identification the delay shows up as fake viscous friction.
>    - **Fix:** sample the reference **5.5 ms ahead** when sending, and use the same 5.5 ms wherever errors are measured or learned.
>    - **v0.5 update:** the "5–6.5 ms late" was measured on logged positions and is mostly the logging age; on true time, with the 5.5 ms lead and no viscous feed-forward, the joints are about on time. The 5.5 ms lead stays; where errors are learned, align by lead + logging age (~12 ms), and identify on true-time positions. See the [update](docs/zh/update_2026-12-15_timebase.md).
> 2. **Torque the feed-forward does not give, the position loop has to get from an error** (`error = missing torque ÷ Kp`).
>    - **Cause:** the URDF has no friction, viscous damping or rotor inertia, and gravity is off by a constant per joint.
>    - **Fix:** identify the gravity scale + offsets, Stribeck / Coulomb + viscous friction and rotor inertia; J1 Kp 80 → 150, J4–J6 Kp 50 → 80.
>    - **v0.5 update:** identified on true time, viscous friction is only 0–0.16 N·m·s/rad (the 0.44–0.92 of v0.4 was mostly the logging age) and the rotor inertia is smaller; the current set moved there step by step.
> 3. **Motor torque ripple makes slow joints stop and go.**
>    - **Cause:** the ripple repeats with the electrical angle, 126 / 140 times per joint turn. J2/J3 also have a load-proportional 6th harmonic, and the 1st harmonic grows with motor temperature. A compensation in the wrong phase or too large does the same damage: our J6 had 6× too much.
>    - **Fix:** identify amplitude and phase on each arm, scale the 1st harmonic with temperature, and keep it on while holding.
> 4. **Gearbox periodic torque is the main source of visible jitter at common speeds (15–150 mm/s).**
>    - **Cause:** a torque that repeats with the joint angle, 96 / 192 times per turn on J2/J3 and 108 / 240 on J4, excites the **2–3 Hz resonance** of J2/J3.
>    - **Fix:** compensate it per direction of motion in the mid band; J2/J3 Kd 10 → 12.
> 5. **J2 also lacks a slowly varying, position-dependent torque** (bearing / gear friction).
>    - **Fix:** a low-order J2 position map in the mid band.
> 6. **Gains are a trade-off per speed.**
>    - **Cause:** too soft and the joints sag and stick, then jump (J4); too much damping and the motors hum (J1 at speed, J2/J3 Kd ≥ 14).
>    - **Fix:** look up Kp / Kd from each joint's own planned speed, see [the table](#kp--kd-per-speed-band).
> 7. **Hardware limits:**
>    - at 1 rad/s the drive gives J3 about 2 N·m less torque than commanded;
>    - J3 sometimes sticks above ~55 °C;
>    - a pulled wrist cable drags J6/J5.
>
> **Result** on trajectories never used for tuning:
>
> - path deviation **0.69–0.75 → 0.48–0.53 mm**;
> - jitter **0.44–0.50 → 0.27–0.28 mm**;
> - no stop-and-go at low speed.
>
> Details: [docs/zh/results.md](docs/zh/results.md).

<p align="center"><img src="media/sim_compare.gif" width="760" alt="Side-by-side MuJoCo animation: start parameters vs tuned parameters on a rounded rectangle at 15 to 120 mm/s, deviation drawn 20x"></p>
<p align="center"><sub>MuJoCo: start parameters (left) vs tuned parameters (right) on the same rounded rectangle, 15 → 120 mm/s.
Gray: planned path. Color: measured tool path with its deviation drawn 20× larger.</sub></p>

## XYZ continuous sequence on the real arm

<p align="center"><img src="media/real_xyz_sequence.gif" width="360" alt="Real reBot B601-RS running the XYZ continuous sequence with steady_ff_v41"></p>
<p align="center"><sub>Real arm, enlarged sequence, <code>steady_ff_v41</code> (our phone video, cropped to follow the arm; <a href="media/real_xyz_sequence.mp4">MP4</a>).</sub></p>

The tool translates along X, Y and Z, rotates about its Y and Z axes, then moves back and forth in a tilted plane. The
nine moves are blended into one motion that never stops. The enlarged version (±200 / 200 / 180 mm, 31.6 s) has a path
deviation of 0.79 mm, most segments 0.3–0.8 mm. The planner and two ready-to-run trajectories are in
[xyz_sequence/](xyz_sequence/README.md).

```bash
python examples/run_arm.py --traj xyz_sequence/xyz_sequence_standard.npz --sim   # or without --sim on the real arm
```

This is the fastest motion in the repository, with joints up to 1.9 rad/s. On the real arm, clear the space, keep
someone at the arm and start with the standard size.

## Run it with one command

```bash
pip install -r requirements.txt
python examples/run_arm.py --sim                     # no hardware: MuJoCo, our parameters vs the start parameters
```

On a real arm (official Seeed SDK [reBotArm_control_py](https://github.com/Seeed-Projects/reBotArm_control_py) with motorbridge, arm on CAN):

```bash
python examples/run_arm.py                           # our parameters, demo rectangle 15 -> 120 mm/s
python examples/run_arm.py --params my_params.json   # your own parameter file (same keys, any values)
python examples/run_arm.py --traj my_traj.csv        # your own joint trajectory: t,q1..q6 (s, rad)
python examples/run_arm.py --payload none            # stock arm: gripper only, no TPU base / wrist camera
python examples/run_arm.py --payload 0.2,-0.1,0,0    # your own end payload: kg, centre of mass x,y,z (m, gripper_end)
```

**`--payload`** sets the end payload in the gravity / inertia model:

- **Default `ours`:** the stock gripper + TPU base + wrist camera, 127 g extra. Our parameters were identified with
  this end; at the demo pose it adds 0.37 / 0.44 N·m of gravity torque on J2 / J3.
- **Stock arm** (no base or camera): use `none`.
- **Another end effector:** give its mass and centre of mass (one static identification, docs/zh/method.md step 3).

**What a run does:** it enables the 6 arm joints where they are, moves smoothly to the trajectory start, runs it,
moves back and disables. The gripper is not touched; Ctrl+C moves back slowly. Parameters are used as given and
tracking errors are only recorded. Each run is saved to `runs/`, ready for `examples/identify_logs.py` to refine your
parameters.

In your own project, use the same controller:

```python
from rebot_sysid.runner import MitRunner, SeeedArm
run = MitRunner(SeeedArm(), "params/b601_rs_params.json", payload="ours")   # any backend with enable/read/send/disable
run.enable(); run.goto(q_start, seconds=6)    # MIT mode, smooth move to the start
run.play({"t": t, "q": q})                    # your joint trajectory (v, a optional), any sample rate
run.goto(run.start_q, seconds=6); run.disable(); run.save("my_run.npz")
```

Only the feed-forward (in your own MIT loop), or identification from your own logs:

```python
from rebot_sysid import FeedForward, load_params
ff = FeedForward(load_params("b601_rs_params"), dyn)     # dyn.gravity(q), dyn.inverse(q, v, a)
kp, kd, v_des, tau_ff, parts = ff.command(q_ref, v_ref, a_ref, q_meas, v_meas)   # refs sampled 5.5 ms ahead
```

```bash
python examples/identify_logs.py my_params.json run1.npz run2.npz --out my_params_new.json
```

## What we found, by speed band

| Tool speed | Main problems | What fixed it |
|---|---|---|
| **Low**, < 15 mm/s | <ul><li>Motor ripple makes joints stop and go: the 1st harmonic on J5/J6, the 6th on J2/J3</li><li>Static friction stick-slip</li><li>J4 sticks, then jumps</li></ul> | <ul><li>Re-identify the ripple: J6 0.175 → 0.029 N·m, J5 0 → 0.068</li><li>Compensate the 6th harmonic on J2/J3</li><li>Friction direction blend 0.01 → 0.003 rad/s</li><li>J4 Kp 120</li><li>Slow online bias estimator</li></ul> |
| **Common**, 15–150 mm/s | <ul><li>Missing viscous, gravity offsets and Coulomb mismatch give a steady offset</li><li>Gearbox periodic torque, amplified by the 2–3 Hz resonance, gives visible jitter</li><li>J2 has a position-dependent torque</li><li>Ripple grows with temperature</li></ul> | <ul><li>Fit the feed-forward on all runs, every speed band weighted equally</li><li>Stiffer gains: J1 Kp 150, J4–J6 Kp 80</li><li>Estimator aligned with the 5.5 ms lead</li><li><b>Only inside this band:</b> gear-mesh compensation (per direction), J2 position map, temperature-scaled ripple, J2/J3 Kd 12</li></ul> |
| **High**, 150–350 mm/s | <ul><li>No rotor inertia in the URDF</li><li>Viscous too high at speed</li><li>J1 hum</li><li>The drive gives less torque</li></ul> | <ul><li>Rotor-inertia feed-forward (used at 0.8×)</li><li>Viscous × 0.8</li><li>J1 Kd 7 / 6 while moving</li></ul> |

**Where each term acts:**

- The physical feed-forward acts at all speeds and is adopted only if no speed band gets worse.
- The mid-band additions are weighted by each joint's planned speed and are exactly zero below 0.02 and above
  0.4 rad/s, so the low- and high-speed behaviour does not change.

### Kp / Kd per speed band

Each joint looks up its gains from its own planned speed (rad/s), linearly between the listed points. At hold every
joint uses the hold values.

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| Kp at hold | 150 | 150 | 150 | 80 | 80 | 80 |
| Kp moving, ≤ 0.3 rad/s | 150 | 150 | 150 | **120** | 80 | 80 |
| Kp moving, ≥ 0.45 rad/s (linear 0.3–0.45) | 150 | 150 | 150 | 80 | 80 | 80 |
| Kd at hold | 10 | 10 | 10 | 5 | 4 | 4 |
| Kd moving, ≤ 0.03 rad/s | **7** | 10 | 10 | 5 | 4 | 4 |
| Kd moving, 0.05–0.2 rad/s (linear 0.03–0.05 and 0.2–0.25) | 7 | **12** | **12** | 5 | 4 | 4 |
| Kd moving, 0.25 / 0.3 / ≥ 0.4 rad/s | 6.75 / 6.5 / 6 | 10 | 10 | 5 | 4 | 4 |

J2 speed vs tool speed, roughly (depends on pose and direction):

| J2 speed (rad/s) | 0.03 | 0.05–0.2 | 0.3 | ≥ 0.45 |
|---|---|---|---|---|
| Tool speed | ≈ 10 mm/s | ≈ 20–80 mm/s | ≈ 120 mm/s | ≈ 180 mm/s and up |

The bold entries:

- **J4 Kp 120:** less stick-and-jump. Its steady error at 0.05–0.3 rad/s is 40–50 % lower than with Kp 80.
- **J1 Kd 7 while moving (6 at ≥ 0.4 rad/s):** removes the hum at speed. Kp stays 150; hold keeps Kd 10.
- **J2 / J3 Kd 12 at 0.05–0.2 rad/s:** damps the 2–3 Hz resonance. Kd 14 or more makes the motors hum.

Gain rate limits and blend times: [docs/zh/results.md](docs/zh/results.md) §6.1.

## Results on the real arm

**Held-out test:** two random trajectories at test workspace positions never used for tuning or identification. They
spend 90 % of the time at 15–150 mm/s, with all six joints moving. Each trajectory ran once with the set before the
mid-band work (v34) and once with v41, in opposite order on the two trajectories so that motor heating does not favour
one set.

Each cell: path deviation / steady deviation / jitter (mm, RMS), and the worst 5 % of the time (P95).

| Trajectory | Before (v34) | Now (v41) |
|---|---|---|
| test:902 (v41 ran second, warmer) | 0.69 / 0.48 / 0.44, P95 1.35 | **0.53 / 0.42 / 0.27, P95 0.99** |
| test:903 (v41 ran first) | 0.75 / 0.48 / 0.50, P95 1.49 | **0.48 / 0.37 / 0.28, P95 0.94** |

All 12 mid-band cells improve: path deviation −20 to −46 %, jitter −26 to −56 %. Details:
[docs/zh/validation.md](docs/zh/validation.md).

**Step by step:** the same trajectory before and after, single runs (run-to-run noise is about ±19 %). Full table:
[media/real_results.md](media/real_results.md).

| Comparison | Before | After |
|---|---|---|
| Random trajectory 3–200 mm/s, start → identified feed-forward + J1 stiffness | 1.03 / 0.82 / 0.54 | 0.85 / 0.63 / 0.53 |
| Random trajectory, ripple re-identified | 0.73 / 0.49 / 0.48 | 0.62 / 0.43 / 0.40 |
| Slow X lines 3–20 mm/s, + J2/J3 6th harmonic | 0.69 / 0.54 / 0.35 | 0.60 / 0.50 / 0.26 |
| XYZ warm-up up to 350 mm/s, start → + rotor inertia | 1.03 / 0.90 / 0.37 | 0.83 / 0.66 / 0.40 |

<p align="center"><img src="media/real_midband.png" width="900" alt="Real arm, held-out test trajectories: path, steady deviation and jitter per speed band before and after the mid-band work; J3 error at mid speed with and without the gear-mesh compensation"></p>
<p align="center"><img src="media/real_low_speed.png" width="820" alt="Real arm: J6 stop-and-go before and after ripple re-identification; J3 6th-harmonic jitter before and after compensation"></p>
<p align="center"><img src="media/real_bands.png" width="900" alt="Real arm: path and steady deviation per speed band, before and after"></p>

## Can I use these parameters on my arm?

Yes: `examples/run_arm.py` runs them as they are on any B601-RS. For the best accuracy, identify a few of them on your
own arm (they depend on how it was assembled and zeroed):

- ✅ **Use as is:** gains and speed tables, rotor inertia, viscous friction, Stribeck shape, slow-bias settings, the
  126 / 140 ripple cycles per turn and the 5.5 ms command lead. These depend on the motor type and the structure.
- ⚠️ **Start with ours, refit after 2–3 runs:**
  - Coulomb / static friction;
  - the gravity scale;
  - the temperature slope of the 1st-harmonic ripple (measured on our motors only).
- ❌ **Identify your own:**
  - **Torque ripple** (`ripple`) and **gear-mesh / J2 position terms** (`gear_ripple`): set them to `[]`, then
    identify. Their phase is relative to *your* joint zero: 0.5° of zero placement is 63° of phase, and a
    compensation in the wrong phase doubles the ripple.
  - **Gravity constant offsets:** set them to 0, then identify.
  - **Payload:** set it with `--payload`.
  - **J1 cable spring:** our arm's `joint_spring`; set yours to 0.

Fastest route: [docs/zh/transfer.md](docs/zh/transfer.md).

## Learning from more data

`Kp × steady error = missing torque` is linear in the feed-forward parameters, so all runs can be pooled in one fit.
More data helps in three ways:

- **More stable:** more runs give a more stable result.
- **More accurate:** rounds of *identify, run again, identify* remove the bias.
- **Finer:** with enough data, parameters can depend on load, temperature and speed.

Some parameters are collinear, so accept a set by its accuracy on a trajectory not used for identification, not by
the values themselves. Plan and data protocol: [docs/zh/learning.md](docs/zh/learning.md).

<p align="center"><img src="media/learning_curve.png" width="900" alt="Simulated learning curve: parameter error and held-out path deviation vs number of runs, one-shot vs three rounds"></p>

## Simulation

The simulated plant uses the effects identified on the real arm, so it shows the mechanisms one at a time. It has no
link elasticity, temperature drift or real stiction, so its errors are smaller than on the real arm; use the real-arm
numbers for expectations.

| | |
|---|---|
| ![low speed](media/sim_low_speed.png) | ![identification](media/sim_identify.png) |
| Low speed: an over-compensated ripple makes J6 stop and go | Identification from run logs only, checked on a trajectory not used for it |
| ![bands](media/sim_bands.png) | ![latency](media/sim_latency.png) |
| Per speed band: naive, start, identified, tuned | Every joint lags by the same ~5 ms; the command lead removes it |

```bash
python examples/demo_sim.py                          # media/sim_*.png (~1 min)
MUJOCO_GL=egl python examples/render_compare.py      # media/sim_compare.gif
python examples/real_figures.py                      # real-arm figures from data/real_logs
python examples/learning_curve.py                    # learning curve (~3 min)
```

## Reproduce everything (also with an AI agent)

```bash
python repro/check.py          # unit tests + our real-arm logs + simulation, no hardware, 27 checks (v0.4: 18), ~5 min
```

[AGENTS.md](AGENTS.md) ([中文 AGENTS_zh.md](AGENTS_zh.md)) is the step-by-step guide for an AI coding agent. Claude
Code reads it through `CLAUDE.md`; Codex and others read `AGENTS.md`. It covers the real-arm protocol, the safety rules
and how to report.

Chinese guide for people: [docs/zh/agent_reproduction.md](docs/zh/agent_reproduction.md).

## What is in here

| | |
|---|---|
| `params/b601_rs_params.json` | The full parameter set: gain speed tables, gravity, friction, viscous, rotor inertia, torque ripple, mid-band gear-mesh and J2 position terms, slow bias estimator |
| `rebot_sysid/` | Small numpy library: feed-forward and gain schedule (`feedforward.py`), identification (`ident.py`), path metrics (`metrics.py`), dataset (`dataset.py`), the 125 Hz `MitRunner` loop (`runner.py`) |
| `data/real_logs/` | 14 real runs (8 ms command / feedback streams), incl. 2 held-out test trajectories |
| `sim/` | MuJoCo model of the arm (Seeed meshes) and a simulated MIT motor |
| `examples/` | `run_arm.py`, demos and the identification script |
| `xyz_sequence/` | Planner and trajectories of the XYZ continuous sequence |
| `docs/zh/` | Full write-up (Chinese): [results and theory](docs/zh/results.md), [step-by-step method](docs/zh/method.md), [held-out validation](docs/zh/validation.md), [another arm](docs/zh/transfer.md), [learning from more data](docs/zh/learning.md) |

## Evaluation

Tool point from the encoder angles (forward kinematics), reference = `TCP(q_cmd − v_ref · 5.5 ms)`:

- **path deviation**: distance to the planned path (RMS). It ignores timing.
- **steady deviation**: its 0.5 s moving average, the part that keeps pulling to one side and can be compensated.
- **jitter**: path deviation minus steady deviation.
- **P95**: the worst 5 % of the time.

**Grade A** means path deviation ≤ 0.5 mm, steady deviation ≤ 0.3 mm and P95 ≤ 1.0 mm. The 16-bit feedback is 0.022°
per step, about 0.2 mm at the tool, so grade A is close to what the encoders can resolve.

## Safety

These parameters were used on our arm only, inside joint limits with a 10° margin. Joint errors over 0.06 rad are only
logged; over 20° the run stops and the arm returns slowly to zero.

Start slowly and keep a hand on the power switch. Do not use our ripple terms or gravity offsets on another arm.

## License

Software: Apache-2.0 ([LICENSE](LICENSE)). The arm meshes in `sim/assets` are derived from Seeed's
[reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm) (CERN-OHL-W-2.0), see [NOTICE](NOTICE).
