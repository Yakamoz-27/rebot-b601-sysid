"""Plan the continuous XYZ demo sequence and save it as a joint trajectory for examples/run_arm.py.

  python xyz_sequence/make_trajectory.py --sdk /path/to/reBotArm_control_py --urdf /path/to/ReBot_Arm_RS.urdf \
      [--translations 150 150 120] [--rotations 30 45] [--tilted 100] --out my_sequence.npz

Setup (once): this uses the planner in xyz_sequence/planner/ inside Seeed's reBotArm_control_py SDK.
  1. git clone https://github.com/Seeed-Projects/reBotArm_control_py
  2. copy xyz_sequence/planner/{video_sequence,video_axes,ellipse}.py into reBotArm_control_py/trajectory/
  3. save inverse_kinematics.py of https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS (commit aa807cf) as
     reBotArm_control_py/kinematics/inverse_kinematics_web.py  (the official Web / SDK DLS IK, unmodified)
The tool point is the frame "xyz_tcp" (5.191 mm beyond gripper_end along its x axis); it is added when the URDF
has none. Limits as on our arm: joints kept 10 deg inside their limits, joint velocity / acceleration / jerk
<= 1.98 rad/s, 7.92 rad/s^2, 72 rad/s^3 (the "video" envelope), rigid-body torque <= 50 % of the URDF effort.
The sequence starts and ends at the ready pose (J1 0, J2 69.14, J3 63.37, J4 5.77, J5 0, J6 0 deg).
"""
import argparse
import math
import os
import sys

import numpy as np

READY_DEG = [0.0, 69.13504895897728, 63.369994023824766, 5.765054936763729, 0.0, 0.0]
JOINTS = [f"joint{i}" for i in range(1, 7)]
MARGIN = math.radians(10.0)


def load_model(urdf):
    import pinocchio as pin
    full = pin.buildModelFromUrdf(urdf)
    if not full.existFrame("xyz_tcp"):
        parent = full.getFrameId("gripper_end")
        f = full.frames[parent]
        full.addFrame(pin.Frame("xyz_tcp", f.parentJoint, parent, f.placement * pin.SE3(np.eye(3), np.array([0.005191, 0, 0])),
                                pin.FrameType.OP_FRAME))
    lock = [i for i, name in enumerate(full.names) if i and name not in JOINTS]
    model = pin.buildReducedModel(full, lock, pin.neutral(full))
    sweep = pin.Model(model)
    sweep.lowerPositionLimit = model.lowerPositionLimit + MARGIN
    sweep.upperPositionLimit = model.upperPositionLimit - MARGIN
    return sweep


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sdk", required=True, help="path of the reBotArm_control_py repository")
    ap.add_argument("--urdf", required=True, help="RS URDF (e.g. reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf)")
    ap.add_argument("--translations", nargs=3, type=float, default=[150, 150, 120], help="X Y Z half-strokes, mm (<= 200)")
    ap.add_argument("--rotations", nargs=2, type=float, default=[30, 45], help="about tool Y and Z, deg")
    ap.add_argument("--tilted", type=float, default=100, help="X / Y half-strokes in the tilted plane, mm")
    ap.add_argument("--speed", type=float, default=350, help="nominal TCP cruise, mm/s")
    ap.add_argument("--rot-speed", type=float, default=120, help="nominal rotation cruise, deg/s")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    sys.path.insert(0, os.path.abspath(a.sdk))
    from scipy.interpolate import make_interp_spline
    from reBotArm_control_py.trajectory.video_sequence import SequenceOptions, default_program, plan_video_sequence

    model = load_model(a.urdf)
    ready = np.radians(READY_DEG)
    program = default_program(translations=np.array(a.translations) / 1000, rotations=np.radians(a.rotations),
                              tilted=(a.tilted / 1000,) * 2)
    opt = SequenceOptions(translation_speed=a.speed / 1000, rotation_speed=math.radians(a.rot_speed), ramp_time=0.3,
                          blend_fraction=1.0, max_velocity=0.99 * 2.0, max_acceleration=0.99 * 8.0,
                          max_jerk=0.90 * 80.0, sample_period=0.005)
    plan = plan_video_sequence(model, ready, program, opt)
    t, q = np.asarray(plan["time"], float), np.asarray(plan["positions"], float)
    z = np.zeros(6)
    sp = make_interp_spline(t, q, k=5, bc_type=([(1, z), (2, z)], [(1, z), (2, z)]), axis=0)
    tg = np.round(np.arange(0.0, t[-1] + 1e-9, 0.005), 6)
    np.savez_compressed(a.out, t=tg, q=sp(tg), v=sp(tg, 1), a=sp(tg, 2))
    print(f"{a.out}: {tg[-1]:.1f} s, {len(tg)} samples; max joint speed {np.abs(sp(tg, 1)).max():.2f} rad/s")


if __name__ == "__main__":
    main()
