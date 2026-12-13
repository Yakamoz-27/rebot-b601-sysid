"""MuJoCo model of the reBot B601-RS built from sim/assets/b601_rs_desc.json.

make_xml(arms=...) returns an MJCF string. Each arm gets a name prefix, so several arms can stand
side by side in one scene (used for the before / after videos). Per-joint plant parameters
(armature, viscous damping, Coulomb friction) are set from the `plant` dict; the host-side
"nominal" model is the same tree with those set to zero.
"""
from __future__ import annotations

import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ASSETS = os.path.join(HERE, "assets")
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
# Our end effector on top of the stock gripper (the gripper itself is in the URDF): a TPU base and a wrist
# camera (bracket + camera), 127 g at this centre of mass in the gripper_end frame, identified by E0 (static poses).
PAYLOAD = dict(mass=0.12703, com=[-0.1105, -0.04, -0.03077])
PAYLOADS = {"ours": PAYLOAD, "none": None}


def payload_of(payload):
    """True / "ours" -> our TPU base + wrist camera; False / None / "none" -> stock arm (gripper only);
    dict(mass=kg, com=[x, y, z] m in gripper_end) or "mass,x,y,z" -> your own end effector."""
    if payload is True:
        return PAYLOAD
    if payload is False or payload is None:
        return None
    if isinstance(payload, str):
        if payload in PAYLOADS:
            return PAYLOADS[payload]
        m, x, y, z = (float(v) for v in payload.split(","))
        return dict(mass=m, com=[x, y, z])
    return dict(mass=float(payload["mass"]), com=[float(v) for v in payload["com"]])


def rpy_quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def _f(v):
    return " ".join(f"{x:.9g}" for x in v)


def load_desc():
    with open(os.path.join(ASSETS, "b601_rs_desc.json")) as f:
        return json.load(f)


def _body(desc, link, prefix, plant, payload, indent):
    pad = " " * indent
    L = desc["links"][link]
    out = []
    if "mass" in L:
        i = L["inertia"]
        out.append(f'{pad}<inertial pos="{_f(L["com"])}" mass="{L["mass"]:.6g}" '
                   f'fullinertia="{_f([i[0], i[1], i[2], i[3], i[4], i[5]])}"/>')
    for k, v in enumerate(L["visuals"]):
        name = os.path.splitext(v["mesh"])[0]
        out.append(f'{pad}<geom type="mesh" mesh="{name}" pos="{_f(v["pos"])}" quat="{_f(rpy_quat(*v["rpy"]))}" '
                   f'rgba="{_f(v["rgba"])}" contype="0" conaffinity="0" group="1"/>')
    if link == "gripper_end":
        out.append(f'{pad}<site name="{prefix}tcp" pos="0.005191 0 0" size="0.006" rgba="1 0.3 0.1 1"/>')
        pl = payload_of(payload)
        if pl and pl["mass"] > 0:
            out.append(f'{pad}<body name="{prefix}payload" pos="{_f(pl["com"])}">')
            out.append(f'{pad}  <inertial pos="0 0 0" mass="{pl["mass"]}" diaginertia="4e-5 4e-5 4e-5"/>')
            out.append(f'{pad}</body>')
    for j in desc["joints"]:
        if j["parent"] != link:
            continue
        child = j["child"]
        out.append(f'{pad}<body name="{prefix}{child}" pos="{_f(j["pos"])}" quat="{_f(rpy_quat(*j["rpy"]))}">')
        if j["type"] == "revolute" and j["name"] in ARM_JOINTS:
            k = ARM_JOINTS.index(j["name"])
            lo, hi = j["range"]
            out.append(f'{pad}  <joint name="{prefix}{j["name"]}" type="hinge" axis="{_f(j["axis"])}" '
                       f'range="{lo} {hi}" limited="false" armature="{plant["armature"][k]:.6g}" '
                       f'damping="{plant["damping"][k]:.6g}" frictionloss="{plant["frictionloss"][k]:.6g}"/>')
        out += _body(desc, child, prefix, plant, payload, indent + 2)
        out.append(f"{pad}</body>")
    return out


def make_xml(arms=({"prefix": "", "pos": (0, 0, 0)},), plant=None, payload=True, timestep=0.001,
             scene=True, plain=False):
    desc = load_desc()
    zero = [0.0] * 6
    plant = plant or dict(armature=zero, damping=zero, frictionloss=zero)
    meshes = sorted({v["mesh"] for L in desc["links"].values() for v in L["visuals"]})
    x = ['<mujoco model="b601_rs">',
         f'  <compiler angle="radian" meshdir="{os.path.join(ASSETS, "meshes")}" autolimits="true"/>',
         f'  <option timestep="{timestep}" integrator="implicitfast" gravity="0 0 -9.81">',
         '    <flag contact="disable"/>',
         '  </option>',
         f'  <size memory="4M"/>',
         '  <visual><global offwidth="1600" offheight="900"/><quality shadowsize="4096"/>'
         '<headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/></visual>',
         '  <asset>']
    x += [f'    <mesh name="{os.path.splitext(m)[0]}" file="{m}"/>' for m in meshes]
    x += ['    <texture name="grid" type="2d" builtin="checker" rgb1="0.93 0.93 0.93" rgb2="0.86 0.86 0.86" '
          'width="512" height="512"/>',
          '    <material name="grid" texture="grid" texrepeat="12 12" reflectance="0.05"/>',
          '    <texture name="sky" type="skybox" builtin="gradient" rgb1="1 1 1" rgb2="0.85 0.88 0.92" '
          'width="512" height="512"/>',
          '  </asset>', '  <worldbody>']
    if scene:
        x += [f'    <light pos="0.6 -0.6 1.6" dir="-0.4 0.4 -1" diffuse="0.7 0.7 0.7" castshadow="{"false" if plain else "true"}"/>',
              '    <geom name="floor" type="plane" size="3 3 0.05" ' + ('rgba="0.96 0.96 0.96 1"' if plain else 'material="grid"')
              + ' contype="0" conaffinity="0"/>']
    for a in arms:
        p = a["prefix"]
        x.append(f'    <body name="{p}base_link" pos="{_f(a["pos"])}">')
        x += _body(desc, "base_link", p, plant, payload, 6)
        x.append("    </body>")
    x += ['  </worldbody>', '</mujoco>']
    return "\n".join(x)


def joint_ids(model, prefix=""):
    import mujoco
    return [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, prefix + j)] for j in ARM_JOINTS]


class Nominal:
    """Host-side dynamics (no armature, no friction): gravity(q) and inverse(q, v, a) via mj_inverse."""

    def __init__(self, payload=True):          # see payload_of(): "ours" (default), "none" or your own
        import mujoco
        self.mj = mujoco
        self.m = mujoco.MjModel.from_xml_string(make_xml(payload=payload, scene=False))
        self.d = mujoco.MjData(self.m)
        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, "tcp")

    def inverse(self, q, v, a):
        self.d.qpos[:] = q
        self.d.qvel[:] = v
        self.d.qacc[:] = a
        self.mj.mj_inverse(self.m, self.d)
        return self.d.qfrc_inverse.copy()

    def gravity(self, q):
        return self.inverse(q, np.zeros(6), np.zeros(6))

    def tcp(self, q):
        """Tool point (m) and rotation matrix for one configuration."""
        self.d.qpos[:] = q
        self.mj.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.site].copy(), self.d.site_xmat[self.site].reshape(3, 3).copy()

    def tcp_many(self, Q):
        return np.array([self.tcp(q)[0] for q in Q])

    def jac(self, q):
        self.d.qpos[:] = q
        self.mj.mj_kinematics(self.m, self.d)
        self.mj.mj_comPos(self.m, self.d)
        jp, jr = np.zeros((3, 6)), np.zeros((3, 6))
        self.mj.mj_jacSite(self.m, self.d, jp, jr, self.site)
        return jp, jr
