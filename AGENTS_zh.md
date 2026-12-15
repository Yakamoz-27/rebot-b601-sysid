# AGENTS_zh.md：用 AI 编程智能体复现本仓库（中文版）

[English](AGENTS.md) | **中文**

本文件写给 AI 编程智能体（Claude Code、Codex、Cursor 等），也写给使用它们的人。内容包括：要运行什么、结果必须是什么、怎样安全地操作真机、怎样报告。内容与英文版 [AGENTS.md](AGENTS.md) 一致；给人看的使用说明见 [docs/zh/agent_reproduction.md](docs/zh/agent_reproduction.md)。

## 0. 基本规则（先读）

1. **先做离线部分。** 下面第 0–2 级完全不碰硬件，先把它们做完。
2. **真机只有在人同意后才能动。** 每一条真机命令执行前，都要先告诉人会动什么：哪些关节、多大范围、多长时间、多快。然后等对话里明确说"可以"。同时必须有人在机械臂旁边，手放在电源开关附近。同意一次运行，不代表同意下一次。
3. **CAN 总线上只能有一个控制程序。** 使能前确认没有别的程序在控制机械臂：ROS 驱动、网页控制台、其他脚本、其他智能体或会话都不行。两个控制程序同时在一条总线上会互相抢。
4. **不要事后改标准。** 看到结果之后，不许修改参数、阈值或 `repro/expected.json`。每次运行都要记录，失败的也算。有偏差就照实报告，不要掩盖。
5. **末端负载。** `--payload` 必须和实际末端一致：
   - `ours`：我们的原装夹爪 + TPU 底座 + 腕部相机，比原装多 127 g；
   - `none`：原装机械臂，只有夹爪；
   - `kg,x,y,z`：你自己的末端。

   模型里漏掉这 127 g，末端会一直偏约 1 mm（仿真中路径偏差 0.19 → 1.01 mm）。抖动不受影响。
6. **温度。** 任一电机超过 65 °C 就休息。我们这台的 J3 超过约 55 °C 时偶尔会卡住。
7. **配对比较。** 比较两套参数时，要在同一条轨迹上各跑一次，并且不同轨迹之间交替先后顺序。单次运行之间本身就有约 ±19% 的波动。
8. **测试中绝不重新标定电机零位。** 波纹项和齿轮周期项都和关节零位绑定，重新标零后必须重新辨识。

## 1. 环境安装

```bash
python -m pip install -r requirements.txt          # numpy、mujoco、matplotlib、imageio、pillow、pytest
# 只有真机需要：Seeed 官方 SDK（含 motorbridge），以及 1 Mbit/s 的 CAN（sudo 请让人自己输入）
python -m pip install git+https://github.com/Seeed-Projects/reBotArm_control_py.git
sudo ip link set can0 up type can bitrate 1000000
```

需要 Python 3.10 或 3.11，Seeed SDK 要求低于 3.12。

## 2. 第 0–2 级：一条命令，不需要硬件

```bash
python repro/check.py            # 单核约 5 分钟；加 --quick 跳过仿真
```

运行后会生成 `repro/out/report.md`，所有检查都通过时退出码为 0。v0.5（2026-12-15）起共 27 项检查（v0.4 为 18 项）：

| 级别 | 复现内容 | 数据来源 |
|---|---|---|
| 0 | 单元测试：前馈各项只在自己的速度段生效、方向翻转、角度窗口、温度修正、125 Hz 控制循环、末端负载模型、评价指标 | `tests/` |
| 1 | 中速段专项前后，两条测试轨迹的结果（每次运行的路径偏差 / 稳定偏差 / 抖动 / 最差 5%） | `data/real_logs/test90*_v*.npz` |
| 1 | J6 波纹：原来的补偿 0.175 N·m 大了约 6 倍（实际需要 0.030） | `random431_ripple_old.npz` |
| 1 | 齿轮啮合周期：扫描峰值 J2 每转 96 / 126 次、J3 96 / 192 次、J4 108 / 240 次；按方向拟合的力矩与仓库参数 `gear_ripple` 相差不超过 15% / 12°；在已经用了这些补偿的运行中，剩余不超过 0.03 N·m | `*_v34.npz`、`*_v41.npz` |
| 1 | J2 位置补偿：用一次运行拟合的补偿，能把另一次运行的慢变力矩缺口方差降低至少 30%（我们得到 50% / 70%） | `test90*_v41.npz` |
| 1 | 时间基准（v0.5）：每个关节记录的位置都晚 5.5–8 ms；末端真实时间 v41 提前 7.4 ms、v45 提前 1.6 ms（dev:460、high:201）；用记录值和真实时间位置算出的路径距离偏差、稳定偏差相差不超过 0.02 mm | `dev460_*.npz`、`high201_*.npz` |
| 2 | 仿真演示矩形：起点参数路径偏差 0.99 mm（C 级）→ 我们的参数 0.19 mm（A 级）；v0.5 起仿真里的位置读数也晚 5.75–7.25 ms（与实机一致），参数为 v45，结果为 1.02 mm（C 级）→ 0.20 mm（A 级） | `examples/run_arm.py --sim` |

如果某项检查没通过，照实报告：运行了什么命令、输出是什么，并把得到的数字和期望值并排列出来。先找原因，不要先改东西。常见原因是 MuJoCo 或 numpy 版本不同（数值上有微小差异），或者参数文件被改过。

单独使用的工具：

```bash
python examples/evaluate_run.py data/real_logs/test902_v34.npz --compare data/real_logs/test902_v41.npz
python examples/identify_mid_band.py --posmap          # 用我们的记录辨识齿轮周期和 J2 位置补偿
python examples/identify_logs.py data/real_logs/params/steady_ff_v18.json data/real_logs/random431_ripple_old.npz --no-ff
python examples/demo_sim.py                            # 出图；会覆盖 media/sim_*.png
python examples/real_figures.py                        # 出图；会覆盖 media/real_*.png
```

## 3. 第 3 级：真机（必须有人在场，见规则 2）

### 3.1 冒烟测试：我们的参数，演示矩形（约 40 秒）

```bash
python examples/run_arm.py --payload ours        # 或 none / kg,x,y,z：按机械臂上实际装的东西填
python examples/evaluate_run.py runs/run_<时间>.npz
```

运行过程：
1. 在机械臂当前停放的位置使能 6 个关节。
2. 平滑移动 6 秒到起点：工具朝下倾斜 34°，位于底座前方约 0.43 m、高约 0.31 m。
3. 走一个 140 × 90 mm 的圆角矩形，速度 15 → 120 mm/s，共 26 秒。
4. 移回原位（6 秒），然后失能。夹爪不动。

按 Ctrl+C 会停止并慢慢移回原位；再按一次会立即失能。失能后机械臂会落到支撑上，所以起始姿态必须有可靠支撑。

我们这台的结果：控制周期中位 8.00 ms，没有超过 0.06 rad 的跟踪误差，矩形段路径偏差 / 持续偏离 / 抖动 / 最差 5% = 0.44 / 0.32 / 0.27 / 0.77 mm。

### 3.2 测试集配对对比：中速段专项前后（约 4 次 × 4 分钟）

关节范围：J2 29–120°，J3 20–135°，J4 −73..+80°。先检查机械臂周围有没有足够空间。每次运行都从轨迹的第一个姿态开始、在那里结束，`run_arm.py` 会先自动移过去。

```bash
P34=data/real_logs/params/steady_ff_v34.json; P41=params/b601_rs_params.json
python examples/run_arm.py --traj data/trajectories/test902.npz --params $P34    # 轨迹 902：先跑 v34
python examples/run_arm.py --traj data/trajectories/test902.npz --params $P41
python examples/run_arm.py --traj data/trajectories/test903.npz --params $P41    # 轨迹 903：先跑 v41
python examples/run_arm.py --traj data/trajectories/test903.npz --params $P34
python examples/evaluate_run.py runs/<902 v34>.npz --compare runs/<902 v41>.npz
python examples/evaluate_run.py runs/<903 v34>.npz --compare runs/<903 v41>.npz
```

我们这台在中速段的 12 格全部改善：
- 路径偏差 −20% 到 −46%；
- 抖动 −26% 到 −56%；
- 整体 0.69 → 0.53 mm、0.75 → 0.48 mm。

在别的机械臂上，波纹和齿轮周期的相位和我们的不同（见规则 8）。所以应该看**变化方向**是否一致，不要直接对比数值；想得到完整效果，先做 3.3。

`evaluate_run.py` 会列出所有超过 0.5° 的关节偏差，每一条都要解释。例如在我们这台上，腕部线缆在 J6 转到 +69° 附近时把 J6 拖住了（落后 1.8°），这是硬件问题，不是参数问题。

### 3.3 在你自己的机械臂上辨识

1. **用起点参数运行。** 选几条带中速段的轨迹，例如两条测试轨迹，加 `--params params/b601_rs_start.json`。记录会保存在 `runs/`。
2. **辨识波纹和缺的力矩：**

   ```bash
   python examples/identify_logs.py params/b601_rs_start.json runs/a.npz runs/b.npz --payload ... --out my.json
   ```

3. **用 `my.json` 再跑一轮，再辨识一次。** 迭代 2–3 轮可以去掉偏差。
4. **辨识中速段的齿轮周期和 J2 位置补偿**（方法见 docs/zh/method.md 第 4b 步）：

   ```bash
   python examples/identify_mid_band.py --logs runs/a.npz runs/b.npz runs/c.npz --params my.json --out gear.json
   ```

   只采用每次运行中、每个方向的幅值和相位都一致的周期，把这些条目复制到 `my.json` 的 `"gear_ripple"` 里。J2 位置补偿的做法：用 `--check` 指定已经用上这些补偿的运行，再加 `--posmap`；只有在另一条轨迹上验证确实明显改善时才保留。
5. **像 3.2 那样做配对对比：** 起点参数对比 `my.json`。

## 4. 怎样报告

- **环境**：操作系统、Python 版本、numpy 和 mujoco 版本、SDK 的提交号。
- **按顺序列出运行过的命令。**
- **检查表**：`repro/out/report.md`。
- **每次真机运行**：
  - 日期时间、参数文件、轨迹、末端负载；
  - 已知的电机温度；
  - 路径偏差、持续偏离、抖动、最差 5%；
  - 关节偏差记录，以及每一条的解释。
- **配对对比**：各速度段的变化百分比，并写明先后顺序。
- **所有意外情况**，按实际发生的写：失败的运行、中途停止、人听到的异响等。

## 5. 我们踩过的坑（每一个都花了几个小时）

- **时间对齐。** 电机会保持每条 8 ms 的指令，所以每个关节都晚约 5.5 ms。测误差、学误差时都要对齐到 `q_cmd − v_ref × 5.5 ms`。否则这段延迟会伪装成黏性摩擦（`b = Kp × 延迟`）。
- **用实际生效的增益。** 也就是每个采样时刻按速度表查出来的 Kp / Kd。
- **在 1–4 Hz，惯性项和 `Kp·e` 一样大。** 估计扰动时如果不算 `M(q)·ë`，幅值和相位都会错。
- **周期项要按运动方向分开拟合。** 随方向变化的部分在合在一起拟合时会互相抵消：我们 J3 每转 96 次的分量，合在一起只占 8%，单看一个方向却占 49–57%。
- **主机端的模型必须和辨识参数时用的模型一致。** `sim/assets/b601_rs_desc.json` 里的连杆惯性参数用的是 Seeed 实测 RS URDF 的值。之前用旧参数时，J2 的重力矩差了 0.52 N·m。
- **用逆运动学生成的轨迹，上真机前要先平滑。** 直接求导会出现 8.9 rad/s² 的加速度和约 4000 rad/s³ 的加加速度尖峰，惯性前馈会把它们变成力矩冲击。
- **中速段的 6 次谐波波纹不是有效手段。** 在 10–40 Hz，手臂惯量把它滤掉了：补偿加倍，剩余基本不变。
- **先排查硬件。** 线缆拉住关节、J3 发热、CAN 线松动，在数据上看起来都像参数问题。调参之前先看一遍跟踪异常列表。

## 6. 文件

| 路径 | 内容 |
|---|---|
| `rebot_sysid/feedforward.py` | 前馈、增益速度表、波纹（含温度修正）、`GearRipple`、慢速在线估计器 |
| `rebot_sysid/runner.py` | `MitRunner`（125 Hz MIT 控制循环，可接任何底层）、`SeeedArm`（官方 SDK） |
| `rebot_sysid/ident.py`、`periodic.py` | 辨识：延迟、波纹、缺的力矩；齿轮周期、J2 位置补偿 |
| `rebot_sysid/metrics.py` | 路径偏差 / 稳定偏差 / 抖动 / 沿路径偏差 / 最差 5%，分速度段，分级 |
| `examples/run_arm.py` | 一条命令运行，仿真或真机 |
| `examples/evaluate_run.py` | 评估或对比运行，列出跟踪异常 |
| `examples/identify_logs.py`、`identify_mid_band.py` | 从运行记录辨识 |
| `examples/trajectory_from_log.py` | 把一次记录变成可以用 `run_arm.py --traj` 执行的轨迹 |
| `data/real_logs/`、`data/trajectories/` | 我们的运行记录（8 ms 一帧），以及两条测试轨迹 |
| `repro/check.py`、`repro/expected.json` | 第 0–2 级的自动复现和期望值 |
| `docs/zh/` | 结果与原理、辨识方法、测试集验证、迁移到另一台机械臂、用更多数据学习 |
