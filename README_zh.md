# reBot B601-RS：系统辨识与前馈调参

[English](README.md) | **中文**

这个仓库提供 **Seeed reBot Arm B601-RS**（RobStride RS06 / RS00 电机，MIT 模式，125 Hz）的实测参数、辨识工具和实机记录。全部只用电机编码器测量。

> **开发中。** 参数和结论会随新数据更新。当前参数版本是 `steady_ff_v45`（2026-12-15；上一版 v0.4 是 `steady_ff_v41`，2026-12-13），更新记录见 [CHANGELOG.md](CHANGELOG.md)，之前版本的文档原样保存在 [docs/versions/](docs/versions/)。

> [!TIP]
> **最新更新 v0.5（2026-12-15）：记录的编码器值有固定延迟。** 和每条指令一起记录的"实测关节角"是控制器缓存的旧值，固定晚约 6–7.5 ms（J6 … J1）。以前按时间比较"实测"和"指令"的分析都被它带偏了：v0.4 参数里的黏性前馈（0.44–0.92）其实是在抵消这个记录延迟，让关节**实际提前**规划轨迹约 7 ms。按真实时间（原始 CAN 帧）重新辨识，物理黏性只有 0–0.16。
>
> - 分步上机验证（v42–v45）：末端真实时间从提前 7.4 ms 降到 1.6 ms，真实沿路径偏差 0.51 → 0.32 mm，路径精度不变，高速段不变差。
> - 路径距离偏差、稳定偏差不受记录延迟影响（≤ 1%），以前基于它们的结论都成立。
> - 详细说明：[docs/zh/update_2026-12-15_timebase.md](docs/zh/update_2026-12-15_timebase.md)；复现：`python examples/timing_check.py`；工具：`rebot_sysid/timing.py`。下面各节里受影响的地方标了"v0.5 更新"。

> [!NOTE]
> **适用范围：可以适当推广。**
>
> - **在哪里辨识的**：只在我们这一台上辨识。末端是原装夹爪 + TPU 底座 + 腕部相机，多 127 g。工作范围是末端在机械臂前方、高 0.2–0.55 m，速度 5–200 mm/s，电机温度 30–65 °C。
> - **哪些可以直接沿用**：大部分参数是电机和减速器的属性，同型号可以直接用。
> - **哪些要每台自己辨识**：波纹和齿轮力矩的相位、重力常值偏差、末端负载，见[下文](#我的机械臂能直接用这套参数吗)。
> - **超出这个范围**：精度逐渐变差，不会失效。放大版 XYZ 序列整段 0.79 mm，只在 J2 远伸处有一次 4.3 mm 的瞬间偏离（[图](media/real_xyz_large.png)）。
>
> 要做到完全全局，还需要更多区域、负载、温度和机械臂的数据，方法见 [docs/zh/learning.md](docs/zh/learning.md)。

> [!IMPORTANT]
> **reBot B601-RS 为什么会抖、走不准，以及怎么解决**（全部在实机上用电机编码器测得）
>
> 1. **指令晚到 5–6.5 ms。**
>    - **原因**：电机把每条 8 ms 指令保持到下一条（零阶保持，平均晚 4 ms），CAN 再晚约 1 ms。末端因此拖在路径后面，辨识时这段延迟还会伪装成黏性摩擦。
>    - **解决**：发送时把参考提前 **5.5 ms** 取值。测误差、学误差的地方也都用同一个 5.5 ms 对齐。
>    - **v0.5 更新**：其中"晚 5–6.5 ms"是按记录值测的，大部分是记录延迟；按真实时间，加了 5.5 ms 超前、不带黏性前馈时关节基本准时。5.5 ms 超前仍然正确，但学误差的地方要按"超前 + 记录延迟"约 12 ms 对齐，辨识要用真实时间的位置。见[更新说明](docs/zh/update_2026-12-15_timebase.md)。
> 2. **前馈没给够的力矩，只能靠位置误差去顶**（`误差 = 缺的力矩 ÷ Kp`）。
>    - **原因**：URDF 里没有摩擦、黏性和转子惯量；重力每个关节还差一个常值。
>    - **解决**：辨识重力系数 + 常值偏差、Stribeck / 库仑 + 黏性摩擦、转子惯量；J1 Kp 80 → 150，J4–J6 Kp 50 → 80。
>    - **v0.5 更新**：按真实时间辨识，黏性只有 0–0.16 N·m·s/rad（v0.4 用的 0.44–0.92 多半是记录延迟），转子惯量也更小；当前参数已分步改过去。
> 3. **电机力矩波纹让慢速关节走一下、停一下。**
>    - **原因**：波纹按电角度重复，关节每转 126 / 140 次。J2/J3 还有和负载成正比的 6 次谐波，1 次谐波会随电机温度变大。补偿相位错了或补太多，效果一样糟：我们的 J6 曾经补大了 6 倍。
>    - **解决**：每台机械臂自己辨识幅值和相位；1 次谐波按温度修正；静止保持时也补。
> 4. **减速器周期力矩是常用速度下可见抖动的主要来源（15–150 mm/s）。**
>    - **原因**：力矩按角度重复，J2/J3 每转 96 / 192 次，J4 每转 108 / 240 次，正好激起 J2/J3 约 **2–3 Hz 的共振**。
>    - **解决**：在中速段按运动方向分别补偿；J2/J3 Kd 10 → 12。
> 5. **J2 还缺一个随位置缓慢变化的力矩**（轴承 / 齿轮摩擦）。
>    - **解决**：在中速段加 J2 低阶位置补偿。
> 6. **增益要按速度取舍。**
>    - **原因**：太软，关节会下垂、卡住再跳（J4）；阻尼太大，电机嗡嗡响（J1 高速时、J2/J3 Kd ≥ 14）。
>    - **解决**：Kp / Kd 按各关节自己的计划转速查表，见[下表](#各速度段的-kp--kd)。
> 7. **硬件限制**：
>    - 驱动器在 1 rad/s 时，J3 实际给出的力矩比要求少约 2 N·m；
>    - J3 超过约 55 °C 时偶尔会卡住；
>    - 腕部线缆被拉住时会拖住 J6/J5。
>
> **效果**（在调参时从没用过的轨迹上）：
>
> - 路径偏差 **0.69–0.75 → 0.48–0.53 mm**；
> - 抖动 **0.44–0.50 → 0.27–0.28 mm**；
> - 低速不再走走停停。
>
> 详见 [docs/zh/results.md](docs/zh/results.md)。

<p align="center"><img src="media/sim_compare.gif" width="760" alt="MuJoCo 双臂对比动画"></p>
<p align="center"><sub>MuJoCo 仿真：左边是起点参数，右边是调好的参数，走同一个圆角矩形，速度 15 → 120 mm/s。灰线是规划路径，彩色线是实测末端路径，偏差放大 20 倍。</sub></p>

## 实机 XYZ 连续序列

<p align="center"><img src="media/real_xyz_sequence.gif" width="360" alt="实机 reBot B601-RS 用 steady_ff_v41 跑 XYZ 连续序列"></p>
<p align="center"><sub>实机放大版序列，参数 <code>steady_ff_v41</code>（我们自己用手机拍的，画面跟随机械臂裁剪；<a href="media/real_xyz_sequence.mp4">MP4</a>）。</sub></p>

末端沿 X、Y、Z 平移，绕自身 Y、Z 轴转动，再在倾斜平面里往返。九段动作连成一个整体，中间不停。放大版（±200 / 200 / 180 mm，31.6 s）的路径偏差是 0.79 mm，大部分段在 0.3–0.8 mm。规划器和两条可以直接运行的轨迹在 [xyz_sequence/](xyz_sequence/README.md)。

```bash
python examples/run_arm.py --traj xyz_sequence/xyz_sequence_standard.npz --sim   # 去掉 --sim 就在真机上跑
```

这是仓库里最快的动作，关节最高 1.9 rad/s。在真机上跑时，要把周围清空、有人守着，并且先跑标准尺寸。

## 一条命令运行

```bash
pip install -r requirements.txt
python examples/run_arm.py --sim                     # 不需要硬件：MuJoCo 仿真，对比我们的参数和起点参数
```

真机需要 Seeed 官方 SDK [reBotArm_control_py](https://github.com/Seeed-Projects/reBotArm_control_py) 和 motorbridge，并接好 CAN：

```bash
python examples/run_arm.py                           # 用我们的参数，走演示圆角矩形 15 → 120 mm/s
python examples/run_arm.py --params my_params.json   # 用你自己的参数文件（键相同，值随意）
python examples/run_arm.py --traj my_traj.csv        # 用你自己的关节轨迹：t,q1..q6（秒、弧度）
python examples/run_arm.py --payload none            # 原装机械臂：只有夹爪，没有 TPU 底座和腕部相机
python examples/run_arm.py --payload 0.2,-0.1,0,0    # 你自己的末端：质量 kg，质心 x,y,z（米，gripper_end 坐标系）
```

**`--payload`** 决定重力和惯性模型里的末端负载：

- **默认 `ours`**：原装夹爪 + TPU 底座 + 腕部相机，多 127 g。参数就是在这个末端下辨识的；在演示姿态下，它让 J2 / J3 的重力矩多 0.37 / 0.44 N·m。
- **原装机械臂**：没有底座和相机，用 `none`。
- **别的末端**：填它的质量和质心（做一次静态辨识，见 docs/zh/method.md 第 3 步）。

**运行过程**：在当前位置使能 6 个关节，平滑移到起点，执行轨迹，再移回原位并失能。夹爪不动；按 Ctrl+C 会慢慢移回原位。参数按文件原样使用，跟踪误差只记录、不中断。每次运行保存在 `runs/`，可以直接交给 `examples/identify_logs.py` 修正参数。

在你自己的项目里用同一个控制器：

```python
from rebot_sysid.runner import MitRunner, SeeedArm
run = MitRunner(SeeedArm(), "params/b601_rs_params.json", payload="ours")   # 底层可换成任何实现 enable/read/send/disable 的驱动
run.enable(); run.goto(q_start, seconds=6)    # MIT 模式，平滑移到起点
run.play({"t": t, "q": q})                    # 你的关节轨迹（v、a 可选），任意采样率
run.goto(run.start_q, seconds=6); run.disable(); run.save("my_run.npz")
```

只用前馈（接你自己的 MIT 循环），或者用自己的运行记录辨识：

```python
from rebot_sysid import FeedForward, load_params
ff = FeedForward(load_params("b601_rs_params"), dyn)     # dyn.gravity(q), dyn.inverse(q, v, a)
kp, kd, v_des, tau_ff, parts = ff.command(q_ref, v_ref, a_ref, q_meas, v_meas)   # 参考量按提前 5.5 ms 取值
```

```bash
python examples/identify_logs.py my_params.json run1.npz run2.npz --out my_params_new.json
```

## 各速度段的问题和解决办法

| 末端速度 | 主要问题 | 有效的调整 |
|---|---|---|
| **低速** < 15 mm/s | <ul><li>电机波纹让关节走走停停：J5/J6 是 1 次谐波，J2/J3 是 6 次谐波</li><li>静摩擦黏滑</li><li>J4 卡住再跳</li></ul> | <ul><li>重新辨识波纹：J6 0.175 → 0.029 N·m，J5 0 → 0.068</li><li>J2/J3 补 6 次谐波</li><li>摩擦方向过渡 0.01 → 0.003 rad/s</li><li>J4 Kp 120</li><li>慢速在线估计器</li></ul> |
| **常用中速** 15–150 mm/s | <ul><li>前馈缺黏性、重力常值，库仑不准，造成持续偏离</li><li>减速器周期力矩被 2–3 Hz 共振放大，造成可见抖动</li><li>J2 有随位置变化的力矩</li><li>波纹随温度变大</li></ul> | <ul><li>全部运行合并、各速度段等权，拟合前馈</li><li>提高刚度：J1 Kp 150，J4–J6 Kp 80</li><li>估计器按 5.5 ms 对齐</li><li><b>只在这一段</b>加：齿轮周期补偿（分方向）、J2 位置补偿、波纹温度修正、J2/J3 Kd 12</li></ul> |
| **高速** 150–350 mm/s | <ul><li>URDF 没有转子惯量</li><li>高速时黏性偏大</li><li>J1 嗡嗡响</li><li>驱动器给不足力矩</li></ul> | <ul><li>转子惯量前馈（按 0.8 倍补）</li><li>黏性 × 0.8</li><li>J1 运动中 Kd 7 / 6</li></ul> |

**生效范围**：

- 物理前馈在所有速度下都生效，采用前要确认每个速度段都没有变差。
- 中速段新增的各项按各关节计划转速加权，在 0.02 rad/s 以下和 0.4 rad/s 以上严格为 0，所以低速、高速的表现不受影响。

### 各速度段的 Kp / Kd

每个关节按自己的计划转速（rad/s）查表，表中各点之间线性插值；静止保持时用保持值。

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| Kp：静止保持 | 150 | 150 | 150 | 80 | 80 | 80 |
| Kp：运动 ≤ 0.3 rad/s | 150 | 150 | 150 | **120** | 80 | 80 |
| Kp：运动 ≥ 0.45 rad/s（0.3–0.45 线性过渡） | 150 | 150 | 150 | 80 | 80 | 80 |
| Kd：静止保持 | 10 | 10 | 10 | 5 | 4 | 4 |
| Kd：运动 ≤ 0.03 rad/s | **7** | 10 | 10 | 5 | 4 | 4 |
| Kd：运动 0.05–0.2 rad/s（0.03–0.05、0.2–0.25 线性过渡） | 7 | **12** | **12** | 5 | 4 | 4 |
| Kd：运动 0.25 / 0.3 / ≥ 0.4 rad/s | 6.75 / 6.5 / 6 | 10 | 10 | 5 | 4 | 4 |

J2 转速和末端速度的大致对应如下（随姿态和方向变化）：

| J2 转速（rad/s） | 0.03 | 0.05–0.2 | 0.3 | ≥ 0.45 |
|---|---|---|---|---|
| 末端速度 | ≈ 10 mm/s | ≈ 20–80 mm/s | ≈ 120 mm/s | ≈ 180 mm/s 以上 |

加粗的几项：

- **J4 Kp 120**：减少卡住再跳。0.05–0.3 rad/s 的稳定误差比 Kp 80 时降 40–50%。
- **J1 运动中 Kd 7（≥ 0.4 rad/s 时为 6）**：去掉高速时的嗡嗡声。Kp 保持 150；静止时仍用 Kd 10。
- **J2 / J3 在 0.05–0.2 rad/s 时 Kd 12**：压住 2–3 Hz 共振。Kd ≥ 14 会嗡嗡响。

增益切换的速率和过渡时间见 [docs/zh/results.md](docs/zh/results.md) 第 6.1 节。

## 实机结果

**测试集验证**：两条随机轨迹都取 test 组工作位置，调参和辨识时从没用过。90% 的时间在 15–150 mm/s，六个关节都在动。每条轨迹分别用中速专项前的参数（v34）和 v41 各跑一次；两条轨迹的先后顺序相反，抵消电机发热的影响。

每格依次是：路径距离偏差 / 稳定偏差 / 抖动（mm，均方根），以及最差 5% 时刻。

| 轨迹 | 之前（v34） | 现在（v41） |
|---|---|---|
| test:902（v41 后跑，更热） | 0.69 / 0.48 / 0.44，最差 5% 1.35 | **0.53 / 0.42 / 0.27，最差 5% 0.99** |
| test:903（v41 先跑） | 0.75 / 0.48 / 0.50，最差 5% 1.49 | **0.48 / 0.37 / 0.28，最差 5% 0.94** |

中速段 12 格全部改善：路径偏差 −20% 到 −46%，抖动 −26% 到 −56%。详见 [docs/zh/validation.md](docs/zh/validation.md)。

**逐步改进**：同一轨迹前后各跑一次，单次运行之间约有 ±19% 的波动。完整表格见 [media/real_results.md](media/real_results.md)。

| 对比 | 之前 | 之后 |
|---|---|---|
| 随机轨迹 3–200 mm/s：起点 → 辨识的前馈 + J1 刚度 | 1.03 / 0.82 / 0.54 | 0.85 / 0.63 / 0.53 |
| 随机轨迹：重新辨识波纹 | 0.73 / 0.49 / 0.48 | 0.62 / 0.43 / 0.40 |
| X 向低速直线 3–20 mm/s：+ J2/J3 6 次谐波 | 0.69 / 0.54 / 0.35 | 0.60 / 0.50 / 0.26 |
| XYZ 暖机（最高 350 mm/s）：起点 → + 转子惯量 | 1.03 / 0.90 / 0.37 | 0.83 / 0.66 / 0.40 |

<p align="center"><img src="media/real_midband.png" width="900" alt="实机测试轨迹：中速段专项前后各速度段的路径偏差、稳定偏差、抖动；J3 中速时有无齿轮周期补偿的误差"></p>
<p align="center"><img src="media/real_low_speed.png" width="820" alt="实机：J6 走走停停与 J3 6 次谐波抖动，前后对比"></p>
<p align="center"><img src="media/real_bands.png" width="900" alt="实机：各速度段路径偏差和稳定偏差，前后对比"></p>

## 我的机械臂能直接用这套参数吗？

可以：`examples/run_arm.py` 在任何一台 B601-RS 上都能直接运行这套参数。想要最好的精度，有几项要在自己的机械臂上辨识（它们和每台的装配、标零有关）：

- ✅ **直接用**：增益和速度表、转子惯量、黏性、Stribeck 形状、慢速估计器、每转 126 / 140 个波纹周期、5.5 ms 指令超前。这些由电机型号和结构决定。
- ⚠️ **先用我们的，跑 2–3 次后重新拟合**：
  - 库仑 / 静摩擦；
  - 重力系数；
  - 一次波纹的温度斜率（只在我们的电机上测过）。
- ❌ **必须自己辨识**：
  - **力矩波纹**（`ripple`）和**齿轮周期、J2 位置项**（`gear_ripple`）：先设为 `[]` 再辨识。它们的相位相对你自己的关节零位：标零差 0.5°，相位就差 63°；相位反了等于把波纹放大一倍。
  - **重力常值偏差**：置 0 后辨识。
  - **末端负载**：用 `--payload` 设置。
  - **J1 走线弹簧**：我们这台的 `joint_spring`，你的置 0。

最快路线见 [docs/zh/transfer.md](docs/zh/transfer.md)。

## 用更多数据学习更准的参数

`Kp × 稳定误差 = 前馈缺的力矩` 对前馈参数是线性的，所以所有运行可以合在一起拟合。数据多了有三方面收益：

- **更稳**：运行越多，结果越稳。
- **更准**：迭代"辨识 → 再跑 → 再辨识"，能去掉偏差。
- **更细**：数据足够后，参数还可以随负载、温度、转速变化。

有些参数彼此共线，所以验收看没参与辨识的轨迹上的精度，不看参数值本身。思路和数据采集协议见 [docs/zh/learning.md](docs/zh/learning.md)。

<p align="center"><img src="media/learning_curve.png" width="900" alt="仿真学习曲线：参数误差和留出轨迹精度随运行数的变化"></p>

## 仿真

仿真对象用的是实机辨识出的效应，可以逐项看清机理。但它没有连杆弹性、温度漂移和真实的静摩擦，所以误差比实机小；预期效果以实机数据为准。

| | |
|---|---|
| ![低速](media/sim_low_speed.png) | ![辨识](media/sim_identify.png) |
| 低速：波纹补偿过量让 J6 走走停停 | 只用运行记录辨识，在没参与辨识的轨迹上检验 |
| ![各速度段](media/sim_bands.png) | ![延迟](media/sim_latency.png) |
| 各速度段：原始、起点、辨识、调好的参数 | 每个关节都晚约 5 ms，指令超前把它消掉 |

```bash
python examples/demo_sim.py                          # media/sim_*.png（约 1 分钟）
MUJOCO_GL=egl python examples/render_compare.py      # media/sim_compare.gif
python examples/real_figures.py                      # 由 data/real_logs 生成实机对比图
python examples/learning_curve.py                    # 学习曲线（约 3 分钟）
```

## 复现全部结果（也可以交给 AI 智能体）

```bash
python repro/check.py          # 单元测试 + 我们的实机记录 + 仿真，不需要硬件，共 27 项检查（v0.4 为 18 项），约 5 分钟
```

[AGENTS_zh.md](AGENTS_zh.md)（英文版 [AGENTS.md](AGENTS.md)）是给 AI 编程智能体的逐步指南。Claude Code 会通过 `CLAUDE.md` 读到它，Codex 等工具直接读 `AGENTS.md`。里面有真机流程、安全规则和报告格式。

给人看的中文使用说明见 [docs/zh/agent_reproduction.md](docs/zh/agent_reproduction.md)。

## 内容

| | |
|---|---|
| `params/b601_rs_params.json` | 全套参数：增益速度表、重力、摩擦、黏性、转子惯量、力矩波纹、中速段齿轮周期和 J2 位置补偿、慢速估计器 |
| `rebot_sysid/` | 只依赖 numpy 的小库：前馈和增益表（`feedforward.py`）、辨识（`ident.py`）、路径评价（`metrics.py`）、数据表（`dataset.py`）、125 Hz 控制循环 `MitRunner`（`runner.py`） |
| `data/real_logs/` | 14 次实机运行的 8 ms 指令 / 反馈记录，含 2 条测试轨迹 |
| `sim/` | MuJoCo 模型（Seeed 网格）和 MIT 电机仿真 |
| `examples/` | `run_arm.py`、演示脚本和辨识脚本 |
| `xyz_sequence/` | XYZ 连续序列的规划器和轨迹 |
| `docs/zh/` | [结果与原理](docs/zh/results.md)、[逐步辨识方法](docs/zh/method.md)、[测试集验证](docs/zh/validation.md)、[另一台机械臂能不能直接用](docs/zh/transfer.md)、[用更多数据学习](docs/zh/learning.md) |

## 评价口径

末端点由编码器角度做正运动学得到，参考点 = `TCP(q_cmd − v_ref · 5.5 ms)`：

- **路径距离偏差**：到规划路径的距离（均方根），不管快慢。
- **稳定偏差**：路径距离偏差的 0.5 s 滑动平均，也就是持续偏在一边、可以补偿的部分。
- **抖动**：路径距离偏差减去稳定偏差。
- **最差 5% 时刻**：路径距离偏差的第 95 百分位。

**A 级**：路径距离偏差 ≤ 0.5 mm、稳定偏差 ≤ 0.3 mm、最差 5% 时刻 ≤ 1.0 mm。16 位反馈每刻度 0.022°，换到末端约 0.2 mm，所以 A 级已经接近编码器能分辨的极限。

## 安全

这些参数只在我们这一台上用过。运行时关节离限位留了 10° 余量；跟踪误差超过 0.06 rad 只记录，超过 20° 就停止运行并慢速回零。

上机时先慢速运行，手放在电源开关旁边。不要把我们的波纹项和重力常值偏差用到另一台机械臂上。

## 许可证

软件：Apache-2.0（[LICENSE](LICENSE)）。`sim/assets` 里的机械臂网格来自 Seeed 的 [reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm)（CERN-OHL-W-2.0），见 [NOTICE](NOTICE)。
