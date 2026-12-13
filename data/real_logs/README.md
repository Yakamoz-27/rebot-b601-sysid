# Real-arm logs

14 runs on our reBot B601-RS (stock gripper plus a TPU base and a wrist camera, 127 g extra), paired before / after on the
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
`params/<set>.json` is the full parameter set each run used (gains, friction, ripple, ...).
Kp / Kd per row follow from the gain tables in that file (`rebot_sysid.GainSchedule`).
