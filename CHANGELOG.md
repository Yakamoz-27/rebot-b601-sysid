# Changelog / 更新记录

Parameters and conclusions are still being updated as the real-arm tuning goes on.
参数和结论会随实机调参继续更新。

## 2026-12-13 — v0.1 (private, work in progress)

- Parameters / 参数：`steady_ff_v34`（`params/b601_rs_params.json`）。
- Conclusions / 结论：
  - J2 1st-harmonic ripple residual follows motor temperature (r = +0.92 over 34 runs), not speed.
    J2 一次谐波剩余随电机温度变化（34 次运行 r = +0.92），不是随转速。
  - J2/J3 6th harmonic grows with load torque; mid-speed form still being identified.
    J2/J3 6 次谐波随负载增大，中速段的形式还在辨识。
- Tools, real logs, MuJoCo demos, learning curve. 工具、实机记录、MuJoCo 演示、学习曲线。
