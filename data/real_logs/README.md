# Real-arm logs

19 runs on our reBot B601-RS (14 up to v0.4, 5 added in v0.5) (stock gripper plus a TPU base and a wrist camera, 127 g extra), paired before / after on the
same trajectory. `test902_*` / `test903_*` are two held-out test trajectories (workspace positions never used for
tuning), each run with the set before the mid-band work (v34) and with v41, in opposite order. One row every 8 ms (one MIT command). `index.json` lists the files and what changed.

| field | unit | meaning |
|---|---|---|
| `t` | s | time |
| `q_cmd` | rad | position sent to the motor = planned reference sampled 5.5 ms ahead |
| `v_ref` | rad/s | planned joint velocity (sent as v_des) |
| `q_meas` | rad | position reported by the motor (16-bit MIT feedback) |
| `v_meas` | rad/s | velocity reported by the motor |

Nominal reference for evaluation and identification: `q_ref = q_cmd - v_ref * 0.0055`.

**v0.5 (2026-12-15):** five more runs, paired on the same trajectories in one session: `dev460_v41 / _v42 / _v45`
(mid speed) and `high201_v44 / _v45` (64–187 mm/s). They carry three more fields:

| field | unit | meaning |
|---|---|---|
| `q_true` | rad | true-time joint position at each send: raw CAN-frame positions interpolated to the send time |
| `feedback_age_ms` | ms | per joint, how old `q_meas` is compared with `q_true` (about 6–7.5 ms, J6 ... J1) |
| `temp_c` | °C | motor temperature from the CAN frames, per row |

`q_meas` in every log here (also the older ones) is the controller's cached position and is ~6–7.5 ms old. Path and
steady deviation are the same with either; for timing (lag, along-path) and for identification use `q_true`
(`examples/timing_check.py`, `rebot_sysid/timing.py`, docs/zh/update_2026-12-15_timebase.md).
`params/<set>.json` is the full parameter set each run used (gains, friction, ripple, ...).
Kp / Kd per row follow from the gain tables in that file (`rebot_sysid.GainSchedule`).
