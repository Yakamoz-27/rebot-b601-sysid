# Changelog / 更新记录

Parameters and conclusions are still being updated as the real-arm tuning goes on.
参数和结论会随实机调参继续更新。



## 2026-12-15 — v0.5: the logged encoder position is 6–7.5 ms old; true-time identification / 记录的编码器值有固定延迟，按真实时间重新辨识

- Finding / 发现：the joint position logged next to each MIT command is the controller's cached value (MotorBridge
  active report), a constant 5.75–7.25 ms old (J6 … J1; ~0.5 ms more counting CAN/USB latency), measured against the
  raw CAN frames in 209 runs. Timing analyses on logged positions were biased by it: the v0.4 viscous feed-forward
  (0.44–0.92 N·m·s/rad) mostly cancelled this age and drove the real joints ~7 ms ahead of the plan. Path and steady
  deviation are not affected (≤ 1 %), so the earlier accuracy results stand.
  与每条指令一起记录的关节角是控制器缓存的旧值，固定晚 5.75–7.25 ms（J6 … J1；计入 CAN/USB 约再加 0.5 ms），209 次运行对照原始 CAN 帧测得。
  按时间比较实测和指令的分析都被它带偏：v0.4 的黏性前馈（0.44–0.92）主要在抵消这个延迟，让关节实际提前规划轨迹约 7 ms。
  路径距离偏差、稳定偏差不受影响（≤ 1%），以前的精度结论成立。
- True-time identification / 真实时间辨识：physical viscous friction 0 / 0.08 / 0.10 / 0.07 / 0.07 / 0.16 N·m·s/rad,
  independent of Kp; extra rotor inertia 0.01 / 0.075 / 0.02 / 0 / 0 / 0 kg·m²; gravity, Coulomb, ripple, gear terms and
  the J1 cable spring reproduce the earlier values. 物理黏性 0–0.16、与 Kp 无关；附加转子惯量更小；其余参数与之前一致。
- Parameters / 参数：`steady_ff_v45` (v0.4: v41) — viscous 0.1128 / 0.0894 / 0.1148 / 0.071 / 0.070 / 0.157,
  armature 0.0399 / 0.075 / 0.0468 / 0.0195 / 0.0103 / 0.0169, `slow_bias.ref_lead_s` 0.0055 → 0.012 (command lead +
  logging age); everything else as v41. Reached in steps (the set rule allows ×0.5–2 per step), each paired on the real
  arm with the previous step: tool-point true timing 7.4 → 1.6 ms early, true along-path error 0.51 → 0.32 mm, path
  accuracy unchanged, high speed (64–187 mm/s) not worse.
  分步修改（每步 0.5–2 倍），每步都与上一步在实机上成对验证：末端真实时间提前 7.4 → 1.6 ms，真实沿路径偏差 0.51 → 0.32 mm，路径精度不变，高速不变差。
- Data / 数据：`data/real_logs/dev460_v41|v42|v45`, `high201_v44|v45` with `q_true` (CAN-frame positions at each
  send), `feedback_age_ms` and `temp_c`. 新增 5 条实机日志，带真实时间关节角、记录延迟和电机温度。
- Code / 代码：`rebot_sysid/timing.py` (`feedback_age`, `true_lag`, `shift_forward`), `examples/timing_check.py`,
  `tests/test_timing.py`; the simulated plant now reads positions 5.75–7.25 ms old like the real arm (`sim/plant.py`,
  `feedback_age_s`). 新增时间基准工具、示例和测试；仿真里的位置读数也按实机的延迟变旧。
- Reproduction / 复现：`repro/check.py` 27 checks (9 new time-base checks); the sim expected values change because the
  simulated plant changed (start 0.99 → 1.02 mm C, ours 0.19 → 0.20 mm A), not to make a check pass.
  共 27 项检查（新增 9 项时间基准）；仿真期望值的变化来自仿真模型本身的改动（起点 0.99 → 1.02 mm，C 级；我们的参数 0.19 → 0.20 mm，A 级）。
- Docs / 文档：the v0.4 documentation is kept unchanged in `docs/versions/v0.4_2026-12-13/`; the new findings are in
  `docs/zh/update_2026-12-15_timebase.md`; affected places in the main docs are marked "v0.5 update" (nothing removed).
  v0.4 文档原样保存在 `docs/versions/`；新发现写在更新说明里；主文档受影响处标注"v0.5 更新"，没有删除原文。
- Open / 未完成：J1–J3 still ~1–1.5 ms early (J4–J6 within ±1 ms) — per-joint command lead / estimator alignment
  needs a driver change; `metrics` / `evaluate_run.py` still score `q_meas` by default (use `timing_check.py` for timing).
  J1–J3 仍提前 1–1.5 ms，需要按关节设置超前；评价工具默认仍用 `q_meas`，时间类指标请看 `timing_check.py`。

## 2026-12-13 — XYZ continuous sequence / XYZ 连续序列

- `xyz_sequence/`: our sequence planner (unchanged since 2026-10-26), standard and enlarged trajectories, regeneration
  script (reproduces the standard trajectory within 0.002 deg with Seeed's RS URDF).
  我们的序列规划器（2026-10-26 以来未改）、标准版和放大版轨迹、重新生成脚本。
- Real-arm video (`media/real_xyz_sequence.*`): our own phone video, cropped to follow the arm, no audio.
  实机视频：我们自己拍的手机视频，画面跟随机械臂裁剪，去掉了声音。
- Fix: `examples/run_arm.py --sim --traj` resamples trajectories to the 1 ms simulation step (5 ms trajectories were
  played 5x too fast). 修复：仿真前把轨迹重采样到 1 ms（5 ms 轨迹原先被快放 5 倍）。

## 2026-12-13 — scope / 适用范围

- Scope / 适用范围：the parameters generalise reasonably within the normal workspace and to other B601-RS arms;
  ripple / gear phases, gravity offsets and payload are identified per arm; the J2 position map and temperature
  coefficients are local; accuracy drops gradually at the edges (README "Scope").
  可以适当推广到常规工作空间和同型号机械臂；波纹和齿轮相位、重力常值偏差、末端负载每台自己辨识；J2 位置补偿和温度系数只在局部生效；
  到了边缘精度逐渐下降（见 README"适用范围"）。
- Evidence / 依据：enlarged XYZ sequence with `steady_ff_v41` — whole sequence 0.79 mm (B); at the far end of the
  200 mm X stroke (J2 116–121°, outside the tuned range) a 4.3 mm transient. `media/real_xyz_large.png`.
  放大版 XYZ 序列：整体 0.79 mm（B 级），X 平移远端（J2 116–121°，超出调参范围）瞬间偏离 4.3 mm。

## 2026-12-13 — v0.4 (private, work in progress): reproduce everything, also with an agent

- `repro/check.py` + `repro/expected.json`: one command reproduces levels 0-2 from the repository's own data (18 checks:
  unit tests, held-out results, J6 ripple finding, gear-mesh periods vs the shipped parameters, residual with the terms,
  J2 position map, simulation). 一条命令复现第 0–2 级（18 项检查）。
- `AGENTS.md` / `AGENTS_zh.md` (English / Chinese, + `CLAUDE.md`): step-by-step guide for AI coding agents, with the real-arm protocol and safety rules;
  `docs/zh/agent_reproduction.md`: the same for people, in Chinese. 给智能体和人的复现指南。
- New tools: `rebot_sysid/periodic.py` and `examples/identify_mid_band.py` (gear periods per direction with the inertia
  term, J2 position map with the slow-bias estimator replayed), `examples/evaluate_run.py` (evaluate / compare runs,
  tracking anomalies), `examples/trajectory_from_log.py`; `data/trajectories/test902.npz`, `test903.npz` (the held-out
  trajectories, for `run_arm.py --traj`); `tests/` (pytest). 新工具、测试轨迹和单元测试。

## 2026-12-13 — v0.3 (private, work in progress): run it with one command

- `examples/run_arm.py`: one command to run a parameter set, in MuJoCo (`--sim`) or on a real arm through the
  official Seeed SDK; `--params` for your own parameter file, `--traj` for your own joint trajectory.
  一条命令运行参数集：仿真或真机（官方 SDK）；可换成自己的参数文件和关节轨迹。
- `rebot_sysid/runner.py` (`MitRunner`, `SeeedArm`): the 125 Hz MIT loop for your own project, with any backend.
  No project-specific limits: parameters and gains are used as given, tracking errors are only recorded.
  可直接用于自己项目的 125 Hz MIT 控制循环；不加本项目专用限制，跟踪误差只记录。
- README: a box at the top with the causes of the shaking / inaccuracy and the fixes. README 开头说明抖动和不准的原因及解决办法。
- First real-arm runs (our arm, official SDK path, demo rectangle 15 -> 120 mm/s): loop 8.00 ms median, no
  tracking error above 0.06 rad; rectangle path / steady / jitter / P95 **0.44 / 0.32 / 0.27 / 0.77 mm**.
  首次真机运行：控制周期中位 8.00 ms，没有超过 0.06 rad 的跟踪误差；矩形段 0.44 / 0.32 / 0.27 / 0.77 mm。
- End payload is now explicit and selectable: our end is the stock gripper **plus a TPU base and a wrist camera**
  (127 g extra, E0 static identification; wording corrected everywhere). `--payload ours | none | kg,x,y,z` in
  `run_arm.py` and `identify_logs.py`, `payload=` in `MitRunner` / `sim.model.Nominal`.
  末端负载可选：我们是原装夹爪 + TPU 底座 + 腕部相机（多 127 g）；原装机械臂用 `--payload none`，其他末端填质量和质心。
- Host model fixed: the link inertials in `sim/assets/b601_rs_desc.json` are now the measured values of Seeed's
  RS URDF (2026-11-23), the model the parameters were identified with (gravity torques were up to 0.52 N·m off on J2).
  First run with the old inertials: 0.50 / 0.37 / 0.28 / 0.88 mm, J2 steady error 2.8 -> 1.55 encoder steps after
  the fix. Simulation results, GIF and learning curve regenerated.
  主机模型修正：连杆惯性参数改为 Seeed 实测 URDF 的值（与辨识参数时一致，之前 J2 重力矩最多差 0.52 N·m）。

## 2026-12-13 — v0.2 (private, work in progress): common speeds 15–150 mm/s

- Parameters / 参数：`steady_ff_v41`（`params/b601_rs_params.json`）. All additions act only inside the mid speed band
  (weighted by each joint's planned speed, zero below 0.02 and above 0.4 rad/s); low and high speed behaviour is unchanged.
  新增各项只在中速段生效（按关节计划转速加权，0.02 rad/s 以下和 0.4 rad/s 以上为 0），低速和高速不变。
  - 1st-harmonic ripple scaled by motor temperature (`ripple[].temp_gain`). 一次波纹按电机温度修正。
  - J2/J3 Kd 10 → 12 at 0.05–0.2 rad/s. J2/J3 在 0.05–0.2 rad/s 时 Kd 12。
  - Gear-mesh periods, per direction (`gear_ripple`): J2/J3 96 per output turn (+ 192 on J3), J4 108 and 240.
    齿轮啮合周期补偿（正反转分开）。
  - Low-order J2 position map (`gear_ripple`, 1 per turn, angle window). J2 低阶位置补偿。
- Code / 代码：`rebot_sysid.GearRipple`, `Ripple` temp_gain, `FeedForward.command(..., temps=)`; same numbers as the
  controller running on the arm. The simulated plant now also has the gear-mesh and J2 position torques.
  与机械臂上运行的控制器结果一致；仿真对象也加入了这些力矩。
- Data / 数据：4 runs on 2 held-out test trajectories (`test902_*`, `test903_*`), figure `media/real_midband.png`,
  [docs/zh/validation.md](docs/zh/validation.md).
- Results / 结果（held-out test trajectories / 测试轨迹）：path 0.69–0.75 → 0.48–0.53 mm, jitter 0.44–0.50 → 0.27–0.28 mm,
  P95 1.35–1.49 → 0.94–0.99 mm; all 12 mid-band cells better (path −20 to −46 %, jitter −26 to −56 %).
- Conclusions / 结论：
  - Most mid-speed jitter comes from gear-mesh torques (J3: 49–57 % of its error in one direction), amplified by the
    2–3 Hz closed-loop resonance of J2/J3. 中速抖动主要来自齿轮啮合周期力矩，被 J2/J3 的 2–3 Hz 闭环共振放大。
  - The 6th-harmonic ripple is not a lever at mid speed: at 10–40 Hz the arm's inertia filters it.
    中速段的 6 次谐波被手臂惯量滤掉，不是有效手段。
  - Remaining gap to grade A: steady deviation, mostly J2, depending on pose / load. 离 A 级差在稳定偏差，主要是 J2。

## 2026-12-13 — v0.1 (private, work in progress)

- Parameters / 参数：`steady_ff_v34`（`params/b601_rs_params.json`）。
- Conclusions / 结论：
  - J2 1st-harmonic ripple residual follows motor temperature (r = +0.92 over 34 runs), not speed.
    J2 一次谐波剩余随电机温度变化（34 次运行 r = +0.92），不是随转速。
  - J2/J3 6th harmonic grows with load torque (low speed). J2/J3 6 次谐波随负载增大（低速）。
- Tools, real logs, MuJoCo demos, learning curve. 工具、实机记录、MuJoCo 演示、学习曲线。
