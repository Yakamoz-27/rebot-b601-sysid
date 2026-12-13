# XYZ continuous sequence / XYZ 连续序列

<p align="center"><img src="../media/real_xyz_sequence.gif" width="320" alt="Real reBot B601-RS running the enlarged XYZ continuous sequence with steady_ff_v41, background removed"></p>
<p align="center"><sub>Real arm, enlarged sequence, parameters <code>steady_ff_v41</code> (phone video, background removed with SAM2).
Full video: <a href="../media/real_xyz_sequence.mp4">media/real_xyz_sequence.mp4</a>.</sub></p>

One continuous, blended demonstration of the tool moving along and around its axes, without stopping between moves:

1. translate along X: 0 → +A → −A, then from there along Y: +B → −B, then along Z: +C → −C (no return between axes), then straight back to the ready pose;
2. rotate about tool Y: 0 → +a → −a → 0, then about tool Z the same way;
3. tilt the tool so the working plane is about 25° off the table, move X: +x → −x and Y: +y → −y in that tilted plane, then translate back and untilt in one move.

Consecutive moves in different directions overlap their deceleration and acceleration, so corners are rounded and the arm never stops; only reversals on one line pass through zero speed. The joint path comes from a continuous damped-least-squares IK (each sample starts from the previous solution), then a quintic spline in time; a joint that would exceed its speed slows its move down, one that would exceed acceleration / jerk / torque lengthens the ramps.

| File | Sizes | Duration | Peak tool speed / rotation |
|---|---|---|---|
| `xyz_sequence_standard.npz` | X / Y / Z ±150 / 150 / 120 mm, about Y / Z ±30° / 45°, tilted plane ±100 mm | 22.7 s | 170–312 mm/s, 46–53°/s |
| `xyz_sequence_large.npz` | ±200 / 200 / 180 mm, ±30° / 50°, tilted plane ±130 mm (the largest our checks allow at this ready pose) | 31.6 s | 110–295 mm/s, 46–53°/s |

Each file holds `t` (s), `q`, `v`, `a` (6 joints, rad) every 5 ms, from the ready pose J1–J6 = 0, 69.14, 63.37, 5.77, 0, 0°
back to it. Joints stay 10° inside their limits; joint speed reaches 1.9 rad/s.

## Run it / 运行

```bash
python examples/run_arm.py --traj xyz_sequence/xyz_sequence_standard.npz --sim   # MuJoCo, no hardware
python examples/run_arm.py --traj xyz_sequence/xyz_sequence_standard.npz         # real arm (Seeed SDK on CAN)
```

On the real arm this is the fastest motion in the repository: clear the space around the arm, keep someone at it, nothing
else on the CAN bus, and start with the standard size. Set `--payload` to your end effector.

真机上这是仓库里最快的动作（关节最高 1.9 rad/s）：机械臂周围清空，有人守着，CAN 总线上不要有别的程序，先跑标准尺寸。`--payload` 设成你自己的末端。

## Results / 结果

| | path deviation (RMS) | steady | jitter | grade |
|---|---|---|---|---|
| real arm, large, `steady_ff_v41` | 0.79 mm | 0.69 mm | 0.30 mm | B |
| simulation, standard: start → our parameters | 1.22 → 0.26 mm | 1.06 → 0.19 | 0.42 → 0.15 | C → A |
| simulation, large: start → our parameters | 1.23 → 0.24 mm | 1.15 → 0.18 | 0.32 → 0.13 | C → A |

On the real arm every segment of the large sequence stays at 0.3–0.8 mm except one 4.3 mm transient at the far end of
the X stroke, where J2 stretches to 116–121°: outside the range our parameters were tuned in (README "Scope").
The standard size stays inside it.

真机放大版各段都在 0.3–0.8 mm，只有 X 平移最远处（J2 伸到 116–121°，超出调参范围）有一次 4.3 mm 的瞬间偏离；标准尺寸在调参范围之内。

## Regenerate / 重新生成

`planner/` is our sequence planner exactly as it has run every XYZ sequence on our arm since 2026-10-26
(`video_sequence.py`, `video_axes.py`, `ellipse.py`). It lives inside Seeed's SDK and uses its IK, so:

1. `git clone https://github.com/Seeed-Projects/reBotArm_control_py`
2. copy `planner/*.py` into `reBotArm_control_py/reBotArm_control_py/trajectory/`
3. save `inverse_kinematics.py` of https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS (commit `aa807cf`) as
   `reBotArm_control_py/reBotArm_control_py/kinematics/inverse_kinematics_web.py` (unmodified)

```bash
python xyz_sequence/make_trajectory.py --sdk path/to/reBotArm_control_py \
    --urdf path/to/reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf \
    --translations 150 150 120 --rotations 30 45 --tilted 100 --out my_sequence.npz
```

With Seeed's RS URDF this reproduces `xyz_sequence_standard.npz` within 0.002°. Larger sizes may fail the IK at the joint
limits (J4 limits the rotation about Y to 30° and the tilted plane to about 130 mm from this ready pose; J5 limits the
rotation about Z to about 50°).

用 Seeed 的 RS URDF 重新生成，和仓库里的 `xyz_sequence_standard.npz` 最大只差 0.002°。尺寸再大会在关节限位处求不出解：从这个准备位出发，绕 Y 最多 30°、倾斜平面约 130 mm（J4 限位），绕 Z 约 50°（J5 限位）。
