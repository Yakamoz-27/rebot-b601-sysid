# reBot B601-RS: system identification and feed-forward tuning

**English** | [中文](README_zh.md)

> **Work in progress.** Tuning on the real arm is still going on: parameters and conclusions are
> updated as new data comes in. Current parameter version: `steady_ff_v41` (2026-12-13), see
> [CHANGELOG.md](CHANGELOG.md).

> [!NOTE]
> **Scope: generalises reasonably, with a few known limits.** The parameters were identified on one arm
> (ours: stock gripper + TPU base + wrist camera, 127 g extra at the end) in the workspace our project
> uses: tool in front of the robot at z ≈ 0.2–0.55 m, 5–200 mm/s, J2 ≈ 0.6–1.9 rad, motors at 30–65 °C.
>
> - **Carries over:** most terms are properties of the motors and gears, not of where the arm moves: the
>   5.5 ms command lead, rotor inertia, viscous and Coulomb friction, the speed-scheduled gains, and how
>   many ripple / gear-mesh periods there are per turn. On held-out positions never used for tuning the
>   path deviation still dropped from 0.69–0.75 to 0.48–0.53 mm. Other B601-RS arms have the same motors and
>   gears, so we expect the same there (not yet tested on a second arm).
> - **Identify on each arm:** the phases of the motor ripple and gear-mesh torques (they are relative to that
>   arm's joint zero), the constant gravity offsets and the end-effector payload.
> - **Local by design:** the J2 position map acts only for J2 in 0.59–1.89 rad; the temperature
>   coefficients were fitted at 37–60 °C.
> - **At the edges accuracy drops gradually, it does not fail:** an enlarged XYZ sequence (translations
>   200 / 200 / 180 mm) stayed at 0.79 mm overall (grade B, most segments 0.3–0.8 mm), with one 4.3 mm
>   transient where J2 stretches to 116–121° ([figure](media/real_xyz_large.png)).
>
> A fully global set needs more data at the extremes: far reach, high / low, J1 turned far, unusual tool
> orientations, heavier payloads, the full temperature range and more than one arm, refitted with the same
> tools ([docs/zh/learning.md](docs/zh/learning.md)).

> [!IMPORTANT]
> **Why the reBot B601-RS shakes and misses its path, and what fixes it** (all measured on the real arm with the motor encoders)
>
> 1. **The command arrives late.** The motor holds each 8 ms MIT command (zero-order hold, 4 ms on average) and CAN adds ~1 ms, so every joint lags its reference by the same **5–6.5 ms**. The tool trails the path, and the delay shows up as fake viscous friction in any identification. **Fix:** sample the reference **5.5 ms ahead** and use the same 5.5 ms wherever errors are measured or learned.
> 2. **Torque the feed-forward does not give, the position loop has to get from an error** (`error = missing torque ÷ Kp`). Without a feed-forward for friction, viscous damping and rotor inertia (missing from the URDF), and with gravity off by a constant per joint, the tool keeps a steady offset and lags in accelerations. **Fix:** identified gravity scale + offset, Stribeck/Coulomb + viscous friction, rotor inertia; stiffer gains (J1 Kp 80 → 150, J4–J6 50 → 80).
> 3. **Motor torque ripple** repeats with the electrical angle (126 / 140 times per joint turn) and makes slow joints **stop and go**: the 1st harmonic on every joint (0.03–0.7 N·m), a load-proportional 6th harmonic on J2/J3, and the 1st harmonic grows with motor temperature. A compensation in the wrong phase or too large does the same damage (our J6 had 6× too much). **Fix:** identify amplitude and phase on each arm, scale the 1st harmonic with temperature, keep it on while holding.
> 4. **The gearbox adds a torque that repeats 96 times per turn on J2/J3 (and 192), 108 / 240 times on J4**, partly flipping with the direction of motion. At common speeds it falls right on the **2–3 Hz closed-loop resonance** of J2/J3 and is the main cause of the visible jitter at 15–150 mm/s. **Fix:** compensate it per direction in the mid speed band, plus J2/J3 Kd 10 → 12 at 0.05–0.2 rad/s.
> 5. **J2 needs a slowly varying, position-dependent torque** (bearing / gear friction along the stroke), seen as a steady offset that depends on where the arm is. **Fix:** a low-order J2 position map (mid band).
> 6. **Gains are a trade-off per speed**: too soft and the joints sag and stick (J4), too much damping and the motors hum (J1 at high speed, J2/J3 Kd ≥ 14). **Fix:** Kp / Kd looked up from each joint's own planned speed.
> 7. **Hardware limits you should know about:** the drive gives up to ~2 N·m less torque than commanded at 1 rad/s (J3); J3 sometimes sticks above ~55 °C; a wrist cable that gets pulled drags J6/J5.
>
> Result on trajectories never used for tuning: tool path deviation **0.69–0.75 → 0.48–0.53 mm**, jitter **0.44–0.50 → 0.27–0.28 mm**, no stop-and-go at low speed. Details: [docs/zh/results.md](docs/zh/results.md).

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

`--payload` sets the end mass in the gravity / inertia model. The default `ours` is our TPU base + wrist camera
(127 g) on the stock gripper, the end our parameters were identified with; at the demo pose it adds 0.37 / 0.44
N·m of gravity torque on J2 / J3, so it matters. Without them use `none`; with a
different end effector give its mass and centre of mass (one static identification, docs/zh/method.md step 3), and
refit the gravity scale / offsets after a few runs.

It enables the 6 arm joints where they are, moves smoothly to the trajectory start, runs it, moves back and
disables (the gripper is not touched; Ctrl+C stops and moves back slowly). **No project-specific limits are
applied**: gains and parameter values are used as given, tracking errors are only recorded. Each run is saved
to `runs/` in the same format as `data/real_logs`, so `examples/identify_logs.py` can refine your parameters.
On our arm: control period 8.00 ms (median), demo rectangle path / steady / jitter / P95 = 0.44 / 0.32 / 0.27 /
0.77 mm, no tracking error above 0.06 rad.

In your own project, use the same controller (our parameters or yours):

```python
from rebot_sysid.runner import MitRunner, SeeedArm
run = MitRunner(SeeedArm(), "params/b601_rs_params.json", payload="ours")   # or your JSON; payload "none" / dict
run.enable()                                  # MIT mode, holds the current pose
run.goto(q_start, seconds=6)                  # smooth joint move
run.play({"t": t, "q": q})                    # your joint trajectory (v, a optional), any sample rate
run.goto(run.start_q, seconds=6); run.disable(); run.save("my_run.npz")
```

`MitRunner` takes any backend with `enable / read / send / disable` (e.g. your own CAN driver) and any
dynamics model with `gravity(q)` / `inverse(q, v, a)` (default: the MuJoCo model in `sim/` with the end payload
you choose).

Measured parameters, identification tools and real-arm logs for the **Seeed reBot Arm B601-RS**
(RobStride RS06 / RS00 motors in MIT mode). Our arm carries the stock gripper **plus a TPU base and a wrist
camera** (127 g extra at the end, identified from static poses); all numbers below are with that end. They take
the tool path of our arm from about **1.1 mm**
to about **0.5 mm** of path deviation (RMS) on trajectories never used for tuning, with joints within
**1–2 encoder steps** (0.02–0.04°), halve the jitter at the common speeds (15–150 mm/s) and remove the
low-speed stop-and-go. Everything is measured with the motor encoders only.

<p align="center"><img src="media/sim_compare.gif" width="760" alt="Side-by-side MuJoCo animation: start parameters vs tuned parameters on a rounded rectangle at 15 to 120 mm/s, deviation drawn 20x"></p>
<p align="center"><sub>MuJoCo: start parameters (left) vs tuned parameters (right) on the same rounded rectangle, 15 → 120 mm/s.
Gray: planned path. Color: measured tool path with its deviation drawn 20× larger.</sub></p>

## XYZ continuous sequence on the real arm

<p align="center"><img src="media/real_xyz_sequence.gif" width="360" alt="Real reBot B601-RS running the XYZ continuous sequence with steady_ff_v41"></p>
<p align="center"><sub>Real arm, enlarged sequence, <code>steady_ff_v41</code> (our phone video, cropped to follow the arm; <a href="media/real_xyz_sequence.mp4">MP4</a>).</sub></p>

The tool translates along X, Y and Z, rotates about its Y and Z axes and moves in a tilted plane: nine moves blended
into one motion that never stops (corners are rounded by overlapping the ramps). On the real arm with
`steady_ff_v41`, the enlarged version (±200 / 200 / 180 mm, 31.6 s) has a path deviation of 0.79 mm RMS (grade B),
most segments 0.3–0.8 mm. The planner (ours, unchanged since it first ran on the arm), two ready-to-run
trajectories and how to regenerate them are in [xyz_sequence/](xyz_sequence/README.md).

```bash
python examples/run_arm.py --traj xyz_sequence/xyz_sequence_standard.npz --sim   # or without --sim on the real arm
```

This is the fastest motion in the repository (joints up to 1.9 rad/s): on the real arm clear the space, keep someone
at the arm and start with the standard size.

## Reproduce everything (also with an AI agent)

```bash
python repro/check.py          # unit tests + our real-arm logs + simulation, no hardware, 18 checks, ~5 min
```

It reproduces, from the data in this repository:
- the held-out results;
- the J6 ripple finding;
- the gear-mesh periods (J2/J3 96 per turn, J4 108 / 240), against the shipped parameters;
- the J2 position map;
- the simulation.

[AGENTS.md](AGENTS.md) ([中文 AGENTS_zh.md](AGENTS_zh.md)) is the step-by-step guide for an AI coding agent: Claude Code reads it through `CLAUDE.md`,
Codex and others read `AGENTS.md`. It covers levels 0-2, the real-arm protocol (smoke test, paired held-out test
with `data/trajectories/`, identifying your own arm), safety rules, how to report, and the pitfalls we hit.
Chinese guide for people: [docs/zh/agent_reproduction.md](docs/zh/agent_reproduction.md).

## What is in here

| | |
|---|---|
| `params/b601_rs_params.json` | Our full tuned parameter set: speed-scheduled Kp/Kd, gravity, Stribeck friction, viscous, rotor inertia (armature), motor torque-ripple harmonics (1st harmonic scaled by motor temperature at mid speed), gear-mesh period and J2 position terms for the mid speed band, slow online bias estimator |
| `rebot_sysid/` | Small numpy library: feed-forward + gain schedule + bias estimator (`feedforward.py`, incl. `GearRipple`), identification from run logs (`ident.py`), encoder-based path metrics (`metrics.py`), per-window dataset and bootstrap uncertainty (`dataset.py`) |
| `data/real_logs/` | 14 real runs (8 ms command / feedback streams), paired before / after on the same trajectories, incl. 2 held-out test trajectories |
| `sim/` | MuJoCo model of the arm (Seeed meshes) and a simulated MIT motor: 8 ms zero-order hold, CAN delay, 16-bit feedback, friction, armature, torque ripple |
| `rebot_sysid/runner.py` | `MitRunner`: the 125 Hz MIT loop (5.5 ms lead, gains, feed-forward, bias estimator, logging) for the real arm (`SeeedArm`, official SDK) or any backend; your own parameters and trajectories welcome |
| `examples/` | `run_arm.py` (one-command run, sim or real arm), demos and the identification script |
| `xyz_sequence/` | The continuous XYZ demo sequence: our planner, two ready-to-run trajectories, regeneration script |
| `docs/zh/` | Full write-up (Chinese): [results and theory](docs/zh/results.md), [step-by-step method](docs/zh/method.md), [held-out test validation](docs/zh/validation.md), [can another arm use these parameters?](docs/zh/transfer.md), [learning from more data](docs/zh/learning.md) |

## Can I use these parameters on my arm?

Yes: `examples/run_arm.py` runs them as they are on any B601-RS. For the best accuracy, **re-identify a few of them on your own arm** (they depend on how your arm was assembled and zeroed):

- ✅ Gains and speed tables, rotor inertia, viscous friction, Stribeck shape, slow-bias settings,
  the 126 / 140 ripple cycles per turn, the 5.5 ms command lead (at 125 Hz). These depend on the
  motor type and the arm's structure, which are the same on every B601-RS.
- ⚠️ Coulomb / static friction and the gravity scale: start with ours, then refit after 2–3 runs.
- ❌ **Torque-ripple amplitudes and phases** (`ripple[].terms`). The phase is relative to where *your*
  joint zero sits on the motor's electrical angle: 0.5° of zero placement is 63° of phase. A ripple
  compensation in the wrong phase doubles the ripple. Set `"ripple": []` and identify your own.
- ❌ **Gear-mesh and position terms** (`gear_ripple`: J2/J3 96 per turn and its 2nd harmonic, J4 108 / 240,
  the slow J2 position map). Their phase depends on where the gear mesh sits relative to your joint zero,
  exactly like the ripple. Set `"gear_ripple": []` and identify your own (method in docs/zh/method.md).
- ⚠️ The temperature slope of the 1st-harmonic ripple (`ripple[].temp_gain`) is probably a drive
  property, but it was measured on our motors only; check it with runs at different temperatures.
- ❌ Gravity constant offsets (current-sensor offsets, cables): set them to 0 and identify.
- ❌ End-effector payload (ours: TPU base + wrist camera on the stock gripper, 127 g extra): `--payload none`
  for a stock arm, or one static run with your own end effector. Our J1 cable spring (`joint_spring`): set it to 0.

Details and the fastest route: [docs/zh/transfer.md](docs/zh/transfer.md).

## Quick start

```bash
pip install -r requirements.txt
```

Identify ripple and feed-forward corrections from your own logs (8 ms streams of `t, q_cmd, v_ref,
q_meas`; optional `a_ref, kp, kd`) and write an updated parameter file:

```bash
python examples/identify_logs.py my_params.json run1.npz run2.npz --out my_params_new.json
```

Try it on our real logs. It finds that our old J6 ripple compensation (0.175 N·m) was about six
times too large (needed: 0.030 N·m), which was the cause of the J6 stop-and-go we saw:

```bash
python examples/identify_logs.py data/real_logs/params/steady_ff_v18.json data/real_logs/random431_ripple_old.npz --no-ff
```

Use the feed-forward in your own MIT loop:

```python
from rebot_sysid import FeedForward, load_params
ff = FeedForward(load_params("b601_rs_params"), dyn)     # dyn.gravity(q), dyn.inverse(q, v, a)
kp, kd, v_des, tau_ff, parts = ff.command(q_ref, v_ref, a_ref, q_meas, v_meas)   # refs sampled 5.5 ms ahead
# optional: temps=motor temperatures (deg C) for the temperature-scaled ripple; without them the factor is 1
```

Simulation demos (MuJoCo):

```bash
python examples/demo_sim.py                          # figures media/sim_*.png and media/sim_results.md (~1 min)
MUJOCO_GL=egl python examples/render_compare.py      # media/sim_compare.gif
python examples/real_figures.py                      # real-arm figures from data/real_logs
```

## What we found, by speed band

| Tool speed | Problem (root cause) | What fixed it |
|---|---|---|
| **Low**, < 15 mm/s | Motor torque ripple repeats with the electrical angle and makes joints stop and go: the 1st harmonic on J5/J6, the 6th harmonic on J2/J3 (about 1.7 % of the load torque). Static friction stick-slip. J4 too soft, so it sticks and then jumps | Re-identify the ripple correctly (J6 compensation 0.175 → 0.029 N·m, J5 0 → 0.068). Compensate the 6th harmonic on J2/J3. Friction direction blend 0.01 → 0.003 rad/s. J4 Kp 120 below 0.3 rad/s. Slow online bias estimator |
| **Common**, 15–150 mm/s | Torque the feed-forward does not supply is pushed back by the position loop as a steady error (error = missing torque ÷ Kp): viscous friction missing, gravity offsets, Coulomb mismatch. The bias estimator learned on the command that is sampled ahead and pushed joints ahead. **Most of the jitter comes from the gearbox**: a torque that repeats 96 times per output turn on J2/J3 (plus its 2nd harmonic) and 108 / 240 times on J4, partly flipping with the direction of motion, and it is excited near the 2–3 Hz closed-loop resonance of J2/J3. J2 also needs a slowly varying, position-dependent torque. The 1st-harmonic motor ripple grows with motor temperature | Fit gravity scale + offset, Coulomb, viscous on all runs, weighting every speed band equally. Raise stiffness (J1 Kp 80 → 150, J4–J6 50 → 80). Align the estimator with the 5.5 ms lead. Then, **only inside this band**: compensate the gear-mesh periods (identified per direction, inertia included), a low-order J2 position map, the 1st-harmonic ripple scaled by motor temperature, and J2/J3 Kd 10 → 12 at 0.05–0.2 rad/s |
| **High**, 150–350 mm/s | No rotor inertia (armature) in the URDF. Viscous too high at speed. J1 hum at high gain. The drive gives less torque at high speed | Armature feed-forward (0.10 / 0.15 / 0.12 / 0.05 / 0.03 / 0.04 kg·m², used at 0.8×). Viscous × 0.8. J1 Kd 7 / 6 while moving. 5.5 ms command lead |

**Kp / Kd per speed band** (current parameters, `params/b601_rs_params.json`). Each joint looks up its own gains
from **its own planned speed** (rad/s), linearly between the listed points; at hold every joint uses the hold values.

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| Kp at hold | 150 | 150 | 150 | 80 | 80 | 80 |
| Kp moving, ≤ 0.3 rad/s | 150 | 150 | 150 | **120** | 80 | 80 |
| Kp moving, ≥ 0.45 rad/s (linear 0.3–0.45) | 150 | 150 | 150 | 80 | 80 | 80 |
| Kd at hold | 10 | 10 | 10 | 5 | 4 | 4 |
| Kd moving, ≤ 0.03 rad/s | **7** | 10 | 10 | 5 | 4 | 4 |
| Kd moving, 0.05–0.2 rad/s (linear 0.03–0.05 and 0.2–0.25) | 7 | **12** | **12** | 5 | 4 | 4 |
| Kd moving, 0.25 / 0.3 / ≥ 0.4 rad/s | 6.75 / 6.5 / 6 | 10 | 10 | 5 | 4 | 4 |

Roughly, for J2 at our working poses: 0.03 rad/s ≈ 10 mm/s at the tool, 0.05–0.2 rad/s ≈ 20–80 mm/s,
0.3 rad/s ≈ 120 mm/s, ≥ 0.45 rad/s ≈ 180 mm/s and faster (depends on pose and direction).

- **J4 Kp 120 at low and common speeds:** J4 sticks and then jumps; the error it builds up before breaking free
  scales with 1/Kp. Its steady error at 0.05–0.3 rad/s drops 40–50 % against Kp 80, with no extra noise.
  Back to 80 above 0.45 rad/s.
- **J1 Kd 10 → 7 while moving (6 at ≥ 0.4 rad/s):** J1 at 150 / 10 amplifies the motor's velocity noise into an
  audible hum at speed; Kp stays 150 (lowering it makes J1 lag). Hold keeps Kd 10.
- **J2 / J3 Kd 12 at 0.05–0.2 rad/s:** damps the 2–3 Hz closed-loop resonance that the gear-mesh torque excites at
  common speeds. Kd 14 or more makes the motors hum; above 0.25 rad/s the extra damping brings nothing.
- Gains change at most 100 / s (Kp) and 60 / s (Kd), blend in over 0.15 s when a motion starts and back to the hold
  values over 0.5–0.6 s when it ends.

**The delay.** The motor holds each 8 ms command (zero-order hold, 4 ms on average) and the command
arrives about 1 ms late over CAN. Shifting the measured positions in time shows that every joint lags
by the same 5–6.5 ms, whatever its gain, motor type or load. So the reference is sampled 5.5 ms ahead
when it is sent. The same 5.5 ms must be used wherever errors are measured or learned. Otherwise the
delay looks like viscous friction (`b = Kp × delay` on every joint), or an online estimator pushes the
joints ahead.

**The parameter rule.** Physical feed-forward (gravity, friction, viscous, armature, ripple) acts at
all speeds and must not get worse in any speed band. Gains are looked up from each joint's own
planned speed, act only inside their band, and the hold uses the base values. The mid-band additions
(gear terms, J2 position map, temperature-scaled ripple, Kd 12) are weighted by each joint's planned
speed and are exactly zero below 0.02 and above 0.4 rad/s, so the validated low and high speed
behaviour does not change.

**What did not work.** Scaling the 6th-harmonic ripple at mid speed: at 10–40 Hz the arm's inertia
filters it, a larger compensation did not change the measured residual (0.107 → 0.096 N·m for twice
the torque), and its effect on position is below half an encoder step.

## Learning from more data

Every run is a batch of regression samples (`Kp x steady error = missing torque` is linear in the
feed-forward parameters), so all runs can be pooled. More runs shrink the spread of the identified
values; a few rounds of *identify, run again, identify* remove their bias; and with enough data the
parameters can become functions of the conditions they depend on (6th-harmonic ripple vs load, 1st
harmonic vs motor temperature, gains vs each joint's speed). Accept parameters by the accuracy on a
trajectory not used for identification, not by the values themselves: some of them are collinear.
Plan and data protocol: [docs/zh/learning.md](docs/zh/learning.md).

<p align="center"><img src="media/learning_curve.png" width="900" alt="Simulated learning curve: parameter error and held-out path deviation vs number of runs, one-shot vs three rounds"></p>

```bash
python examples/learning_curve.py      # ~3 min
```

## Results on the real arm

Same trajectory before and after, single runs (run-to-run noise about ±19 %). Path deviation /
steady deviation / jitter, mm, RMS ([full table](media/real_results.md)):

| Comparison | Before | After |
|---|---|---|
| Random trajectory 3–200 mm/s, start → identified feed-forward + J1 stiffness | 1.03 / 0.82 / 0.54 (C) | 0.85 / 0.63 / 0.53 (B) |
| Random trajectory, ripple re-identified | 0.73 / 0.49 / 0.48 | 0.62 / 0.43 / 0.40 |
| Slow X lines 3–20 mm/s, + J2/J3 6th harmonic | 0.69 / 0.54 / 0.35 | 0.60 / 0.50 / 0.26 |
| Common speeds 5–150 mm/s, → final set | 0.72 / 0.45 / 0.51 | 0.63 / 0.39 / 0.44 |
| XYZ warm-up up to 350 mm/s, start → + armature | 1.03 / 0.90 / 0.37 (C) | 0.83 / 0.66 / 0.40 (B) |

Before the mid-band work, over all of our runs: path deviation about 1.1 → 0.6 mm, steady deviation 1.0 → 0.3–0.5 mm,
worst 5 % of the time 2–4 → 1.0–1.5 mm, joint steady error 3–21 → 1–2 encoder steps. Every speed band
was grade B (A: path ≤ 0.5, steady ≤ 0.3, P95 ≤ 1.0 mm).

### Common speeds on held-out test trajectories (mid-band work, 2026-12-13)

Two random trajectories at **test workspace positions never used for tuning or identification**
(15–150 mm/s for 90 % of the time, no horizontal tool orientation, all six joints moving), each run
once with the set before the mid-band work (`steady_ff_v34`) and once with `steady_ff_v41`, in opposite
order on the two trajectories so that motor heating does not favour one set:

| Trajectory | Before (v34) | Mid-band set (v41) |
|---|---|---|
| test:902 (v41 ran second, warmer) | 0.69 / 0.48 / 0.44, P95 1.35 | **0.53 / 0.42 / 0.27, P95 0.99** |
| test:903 (v41 ran first) | 0.75 / 0.48 / 0.50, P95 1.49 | **0.48 / 0.37 / 0.28, P95 0.94** |

In all 12 mid-band cells: path deviation −20 to −46 %, jitter −26 to −56 %, steady deviation −5 to −35 %.
Motor high-frequency torque (noise) J2/J3 0.15–0.16 → 0.17 N·m. Two cells reach grade A; the rest
miss A only on the steady deviation (0.31–0.49 mm), mostly from J2. The ≥ 150 mm/s difference on
test:903 is partly heat: v34 ran second there with J3 at 65 °C. Details: [docs/zh/validation.md](docs/zh/validation.md).

<p align="center"><img src="media/real_midband.png" width="900" alt="Real arm, held-out test trajectories: path, steady deviation and jitter per speed band before and after the mid-band work; J3 error at mid speed with and without the gear-mesh compensation"></p>

<p align="center"><img src="media/real_low_speed.png" width="820" alt="Real arm: J6 stop-and-go before and after ripple re-identification; J3 6th-harmonic jitter before and after compensation"></p>
<p align="center"><img src="media/real_bands.png" width="900" alt="Real arm: path and steady deviation per speed band, before and after"></p>

## Simulation

The simulated plant uses the effects identified on the real arm, so it shows the mechanisms one at a
time. It has no link elasticity, temperature drift or real stiction, so its errors are smaller than
on the real arm. Use the real-arm numbers above for expectations. Since 2026-12-13 the plant also has
the gear-mesh and J2 position torques at every speed; the tuned set compensates them only in the mid
band (as on the real arm) and the identification script does not identify them, which is why the
simulated "identified" and "tuned" errors are a little larger than in v0.1.

| | |
|---|---|
| ![low speed](media/sim_low_speed.png) | ![identification](media/sim_identify.png) |
| Low speed: an over-compensated ripple makes J6 stop and go; tool speed and path deviation at 5–10 mm/s | Identification from run logs only (ripple, missing-torque fit, gains, bias), checked on a trajectory not used for it |
| ![bands](media/sim_bands.png) | ![latency](media/sim_latency.png) |
| Per speed band: naive (v_des = 0, gravity only), start, identified, tuned | Every joint lags by the same ~5 ms; the command lead removes it |

![path](media/sim_path.png)

## Evaluation

Tool point from the encoder angles (forward kinematics), reference = `TCP(q_cmd − v_ref · 5.5 ms)`:

- **path deviation**: distance to the planned path (RMS). It ignores timing.
- **steady deviation**: its 0.5 s moving average, the part that keeps pulling to one side and can be compensated.
- **jitter**: path deviation minus steady deviation.
- **along-path**: lag or lead along the motion.
- **P95**: the worst 5 % of the time.

The 16-bit feedback is 0.022° per step, about 0.2 mm at the tool, so grade A is close to what encoders can resolve.

## Safety

These parameters were used on one arm with a TPU base and a wrist camera on the stock gripper (127 g extra), inside joint limits with 10° margin
and a tracking-error check (on our arm joint errors over 0.06 rad are logged for analysis and over 20°
stop the run, followed by a slow return to zero). Start slowly, keep a hand on the power switch, and do not use our ripple
terms or gravity offsets on another arm (see above).

## License

Software: Apache-2.0 ([LICENSE](LICENSE)). The arm meshes in `sim/assets` are derived from Seeed's
[reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm) (CERN-OHL-W-2.0), see [NOTICE](NOTICE).
