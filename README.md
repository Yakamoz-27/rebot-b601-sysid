# reBot B601-RS: system identification and feed-forward tuning

**English** | [中文](README_zh.md)

> **Work in progress.** Tuning on the real arm is still going on: parameters and conclusions are
> updated as new data comes in. Current parameter version: `steady_ff_v34` (2026-12-13), see
> [CHANGELOG.md](CHANGELOG.md).

Measured parameters, identification tools and real-arm logs for the **Seeed reBot Arm B601-RS**
(RobStride RS06 / RS00 motors in MIT mode). They take the tool path of our arm from about **1.1 mm**
to about **0.6 mm** of path deviation (RMS), with joints within **1–2 encoder steps** (0.02–0.04°),
and remove the low-speed stop-and-go. Everything is measured with the motor encoders only.

<p align="center"><img src="media/sim_compare.gif" width="760" alt="Side-by-side MuJoCo animation: start parameters vs tuned parameters on a rounded rectangle at 15 to 120 mm/s, deviation drawn 20x"></p>
<p align="center"><sub>MuJoCo: start parameters (left) vs tuned parameters (right) on the same rounded rectangle, 15 → 120 mm/s.
Gray: planned path. Color: measured tool path with its deviation drawn 20× larger.</sub></p>

## What is in here

| | |
|---|---|
| `params/b601_rs_params.json` | Our full tuned parameter set: speed-scheduled Kp/Kd, gravity, Stribeck friction, viscous, rotor inertia (armature), motor torque-ripple harmonics, slow online bias estimator |
| `rebot_sysid/` | Small numpy library: feed-forward + gain schedule + bias estimator (`feedforward.py`), identification from run logs (`ident.py`), encoder-based path metrics (`metrics.py`), per-window dataset and bootstrap uncertainty (`dataset.py`) |
| `data/real_logs/` | 10 real runs (8 ms command / feedback streams), paired before / after on the same trajectories |
| `sim/` | MuJoCo model of the arm (Seeed meshes) and a simulated MIT motor: 8 ms zero-order hold, CAN delay, 16-bit feedback, friction, armature, torque ripple |
| `examples/` | Demos and the identification script |
| `docs/zh/` | Full write-up (Chinese): [results and theory](docs/zh/results.md), [step-by-step method](docs/zh/method.md), [can another arm use these parameters?](docs/zh/transfer.md), [learning from more data](docs/zh/learning.md) |

## Can I use these parameters on my arm?

Mostly yes, **except three things you must identify on your own arm**:

- ✅ Gains and speed tables, rotor inertia, viscous friction, Stribeck shape, slow-bias settings,
  the 126 / 140 ripple cycles per turn, the 5.5 ms command lead (at 125 Hz). These depend on the
  motor type and the arm's structure, which are the same on every B601-RS.
- ⚠️ Coulomb / static friction and the gravity scale: start with ours, then refit after 2–3 runs.
- ❌ **Torque-ripple amplitudes and phases** (`ripple[].terms`). The phase is relative to where *your*
  joint zero sits on the motor's electrical angle: 0.5° of zero placement is 63° of phase. A ripple
  compensation in the wrong phase doubles the ripple. Set `"ripple": []` and identify your own.
- ❌ Gravity constant offsets (current-sensor offsets, cables): set them to 0 and identify.
- ❌ End-effector payload (ours: 127 g gripper + wrist camera + TPU base): one static run with your
  own end effector. Our J1 cable spring (`joint_spring`): set it to 0.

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
| **Common**, 15–150 mm/s | Torque the feed-forward does not supply is pushed back by the position loop as a steady error (error = missing torque ÷ Kp): viscous friction missing, gravity offsets, Coulomb mismatch. The bias estimator learned on the command that is sampled ahead and pushed joints ahead | Fit gravity scale + offset, Coulomb, viscous on all runs, weighting every speed band equally. Raise stiffness (J1 Kp 80 → 150, J4–J6 50 → 80). Align the estimator with the 5.5 ms lead |
| **High**, 150–350 mm/s | No rotor inertia (armature) in the URDF. Viscous too high at speed. J1 hum at high gain. The drive gives less torque at high speed | Armature feed-forward (0.10 / 0.15 / 0.12 / 0.05 / 0.03 / 0.04 kg·m², used at 0.8×). Viscous × 0.8. J1 Kd 7 / 6 while moving. 5.5 ms command lead |

**The delay.** The motor holds each 8 ms command (zero-order hold, 4 ms on average) and the command
arrives about 1 ms late over CAN. Shifting the measured positions in time shows that every joint lags
by the same 5–6.5 ms, whatever its gain, motor type or load. So the reference is sampled 5.5 ms ahead
when it is sent. The same 5.5 ms must be used wherever errors are measured or learned. Otherwise the
delay looks like viscous friction (`b = Kp × delay` on every joint), or an online estimator pushes the
joints ahead.

**The parameter rule.** Physical feed-forward (gravity, friction, viscous, armature, ripple) acts at
all speeds and must not get worse in any speed band. Gains are looked up from each joint's own
planned speed, act only inside their band, and the hold uses the base values.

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

Over all of our runs: path deviation about 1.1 → 0.6 mm, steady deviation 1.0 → 0.3–0.5 mm,
worst 5 % of the time 2–4 → 1.0–1.5 mm, joint steady error 3–21 → 1–2 encoder steps. Every speed band
is now grade B (A: path ≤ 0.5, steady ≤ 0.3, P95 ≤ 1.0 mm).

<p align="center"><img src="media/real_low_speed.png" width="820" alt="Real arm: J6 stop-and-go before and after ripple re-identification; J3 6th-harmonic jitter before and after compensation"></p>
<p align="center"><img src="media/real_bands.png" width="900" alt="Real arm: path and steady deviation per speed band, before and after"></p>

## Simulation

The simulated plant uses the effects identified on the real arm, so it shows the mechanisms one at a
time. It has no link elasticity, temperature drift or real stiction, so its errors are smaller than
on the real arm. Use the real-arm numbers above for expectations.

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

These parameters were used on one arm with a 127 g end effector, inside joint limits with 10° margin
and a tracking-error guard. Start slowly, keep a hand on the power switch, and do not use our ripple
terms or gravity offsets on another arm (see above).

## License

Software: Apache-2.0 ([LICENSE](LICENSE)). The arm meshes in `sim/assets` are derived from Seeed's
[reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm) (CERN-OHL-W-2.0), see [NOTICE](NOTICE).
