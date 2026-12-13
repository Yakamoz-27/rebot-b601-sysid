"""Feed-forward torque, speed-scheduled gains and the slow online bias estimator for the
reBot B601-RS in RobStride MIT mode. numpy only; the rigid-body terms come from a dynamics
backend you pass in (MuJoCo, Pinocchio, ...).

The motor runs    tau_motor = Kp (q_des - q) + Kd (v_des - v) + tau_ff
and this module computes Kp, Kd and tau_ff for one command from the planned reference
(q_ref, v_ref, a_ref, already sampled COMMAND_LEAD ahead) and the last feedback (q_meas, v_meas):

  tau_ff = s * g(q_ref) + c                        gravity: scale + constant offset
         + [M qdd + C qd](ref) + armature * a_ref  rigid-body inertia + reflected rotor inertia
         + [Fc + (Fs - Fc) exp(-(v/vs)^2)] tanh(v/w) + b v,   v = v_ref   Stribeck + viscous
         + ripple(q_meas + v_meas * lead)          motor torque ripple (electrical angle harmonics)
         + spring(q_ref)                           optional cable spring
         + slow_bias(v_ref)                        slow online estimator (SlowBias)

All friction, inertia and gravity terms use the planned reference only, so they add no
measurement noise. Parameters use the JSON layout of params/b601_rs_params.json.
"""
from __future__ import annotations

import numpy as np

STEP_RAD = 8 * np.pi / 65536          # one MIT position-feedback step: 16 bit over +-4 pi (0.022 deg)
COMMAND_LEAD_S = 0.0055               # sample the reference this far ahead (ZOH 4 ms + CAN ~1 ms)


def _vec(x, n=6, default=0.0):
    return np.full(n, default, float) if x is None else np.asarray(x, float).reshape(-1)[:n]


OFFICIAL_KP = [80.0, 150.0, 150.0, 50.0, 50.0, 50.0]    # official reBot B601-RS MIT gains
OFFICIAL_KD = [5.0, 10.0, 10.0, 5.0, 4.0, 4.0]


class GainSchedule:
    """Kp/Kd per joint, interpolated over each joint's own |planned speed|. Hold uses the base values.
    Without mit_kp / mit_kd in the parameters the official gains are used."""

    def __init__(self, p: dict):
        kp, kd = p.get("mit_kp", OFFICIAL_KP), p.get("mit_kd", OFFICIAL_KD)
        self.kp_hold = _vec(kp)
        self.kd_hold = _vec(p.get("mit_kd_hold", kd))
        self.kd_move = _vec(kd)
        self.kp_table = p.get("mit_kp_speed_table")
        self.kd_table = p.get("mit_kd_speed_table")

    @staticmethod
    def _interp(table, speed, j, key):
        sp = np.asarray(table["speeds_rad_s"], float)
        vals = np.asarray(table[key], float)[:, j]
        return float(np.interp(abs(speed), sp, vals))

    def gains(self, v_ref, moving=True):
        if not moving:
            return self.kp_hold.copy(), self.kd_hold.copy()
        kp, kd = self.kp_hold.copy(), self.kd_move.copy()
        for j in range(6):
            if self.kp_table:
                kp[j] = self._interp(self.kp_table, v_ref[j], j, "kp")
            if self.kd_table:
                kd[j] = self._interp(self.kd_table, v_ref[j], j, "kd")
        return kp, kd


class Ripple:
    """Motor torque-ripple compensation: sum_k c_k cos(k N theta) + s_k sin(k N theta) per joint,
    theta = q_meas + v_meas * lead_s. Optional per-entry speed_gain / load_gain schedules."""

    def __init__(self, entries):
        self.entries = []
        for e in entries or ():
            h = np.asarray(e["terms"], float).reshape(-1, 3)
            self.entries.append((int(e["joint"]), float(e["cycles_per_rev"]), float(e.get("lead_s", 0.0)), h,
                                 e.get("speed_gain"), e.get("load_gain")))

    @staticmethod
    def _factor(h, cfg, kind, speed, gravity):
        f = np.ones(len(h))
        if not cfg or speed is None:
            return f
        x = float(np.interp(abs(speed), cfg["speeds_rad_s"], cfg["gain" if kind == "gain" else "weight"]))
        if kind == "gain":
            m = x
        else:
            if gravity is None:
                return f
            m = (1.0 - x) + x * min(abs(gravity) / float(cfg.get("ref_nm", 1.0)), 2.0)
        sel = set(int(k) for k in cfg["harmonics"])
        for i, k in enumerate(h[:, 0]):
            if int(k) in sel:
                f[i] = m
        return f

    def torque(self, q, v, v_ref=None, gravity=None):
        tau = np.zeros(6)
        for j, n, lead, h, sg, lg in self.entries:
            ang = h[:, 0] * n * (q[j] + v[j] * lead)
            spd = None if v_ref is None else v_ref[j]
            f = self._factor(h, sg, "gain", spd, None) * self._factor(h, lg, "load", spd,
                                                                       None if gravity is None else gravity[j])
            tau[j] += float(np.sum(f * (h[:, 1] * np.cos(ang) + h[:, 2] * np.sin(ang))))
        return tau


class SlowBias:
    """Slow online bias estimator. One integrator per joint and motion direction learns
    Kp * (time-aligned tracking error) with time constant tau_s, leaks over leak_s, is limited,
    learns only while the joint follows a motion with |a_ref| < a_gate, decays at hold.
    The error is aligned with the command lead: e = q_cmd - v_ref * ref_lead_s - q_meas.
    Without that alignment a moving joint looks v * lead behind and gets pushed ahead."""

    def __init__(self, cfg: dict, n=6):
        self.n = n
        self.joints = list(cfg.get("joints", range(n)))
        self.tau, self.leak = float(cfg.get("tau_s", 1.0)), float(cfg.get("leak_s", 10.0))
        self.limit = _vec(cfg.get("limit", [0.3, 0.3, 0.3, 0.15, 0.15, 0.15]))
        self.a_gate, self.ref_lead = float(cfg.get("a_gate", 0.5)), float(cfg.get("ref_lead_s", 0.0))
        self.v_on, self.db, self.hold_decay = 0.002, STEP_RAD, float(cfg.get("hold_decay_s", 2.0))
        self.d = np.zeros((2, n))
        self.g = np.zeros(n)
        self.v = np.zeros(n)
        self.last = None

    def torque(self, v_ref):
        w = 0.5 * (1.0 + np.tanh(np.asarray(v_ref) / 0.01))
        return self.g * (w * self.d[0] + (1.0 - w) * self.d[1])

    def update(self, q_cmd, q_meas, v_ref, a_ref, kp, now, moving):
        self.v = np.asarray(v_ref, float)
        last, self.last = self.last, (now, np.asarray(q_meas, float).copy())
        if last is None:
            return
        dt = now - last[0]
        if not 0.0 < dt < 0.1:
            return
        for j in self.joints:
            jm = moving and abs(v_ref[j]) > self.v_on
            self.g[j] = min(1.0, self.g[j] + dt / 0.3) if jm else max(0.0, self.g[j] - dt / 0.5)
            if jm and abs(a_ref[j]) < self.a_gate:
                e = q_cmd[j] - v_ref[j] * self.ref_lead - q_meas[j]
                e = np.sign(e) * max(abs(e) - self.db, 0.0)
                self.d[0 if v_ref[j] > 0 else 1, j] += dt / self.tau * kp[j] * e
            elif not moving:
                self.d[:, j] -= dt / self.hold_decay * self.d[:, j]
            self.d[:, j] -= dt / self.leak * self.d[:, j]
            self.d[:, j] = np.clip(self.d[:, j], -self.limit[j], self.limit[j])


class FeedForward:
    """Assemble Kp, Kd and tau_ff for one MIT command.

    dyn must provide  gravity(q) -> (6,)  and  inverse(q, v, a) -> (6,)  (= M a + C v + g)
    for the nominal model (URDF + end-effector payload, no armature).
    """

    def __init__(self, params: dict, dyn, use_vdes=True, command_lead_s=COMMAND_LEAD_S):
        p = params
        self.dyn = dyn
        self.use_vdes = use_vdes
        self.lead = command_lead_s
        self.sched = GainSchedule(p)
        f = p.get("friction", {})
        self.fc, self.fs = _vec(f.get("coulomb_nm")), _vec(f.get("static_nm", f.get("coulomb_nm")))
        self.b = _vec(f.get("viscous_nm_s"))
        self.vs, self.w = float(f.get("stribeck_rad_s", 0.05)), float(f.get("smoothing_rad_s", 0.01))
        self.g_scale = _vec(p.get("gravity_ff_scale"), default=1.0)
        self.g_off = _vec(p.get("gravity_ff_offset_nm"))
        self.inertia = float(p.get("inertia_ff", 1.0))
        self.arm = _vec(p.get("armature_kgm2"))
        self.ripple = Ripple(p.get("ripple"))
        sp = p.get("joint_spring") or {}
        self.sk, self.sq0, self.slim = _vec(sp.get("k_nm_per_rad")), _vec(sp.get("q0_rad")), _vec(sp.get("limit_nm"))
        self.bias = SlowBias(p["slow_bias"]) if p.get("slow_bias") else None

    def friction(self, v):
        level = self.fc + (self.fs - self.fc) * np.exp(-(v / self.vs) ** 2)
        return level * np.tanh(v / self.w) + self.b * v

    def command(self, q_ref, v_ref, a_ref, q_meas, v_meas, moving=True):
        """Return (kp, kd, v_des, tau_ff, parts) for references already sampled at t + lead."""
        g = self.dyn.gravity(q_ref)
        parts = {"gravity": self.g_scale * g + self.g_off}
        if moving:
            parts["inertia"] = self.inertia * (self.dyn.inverse(q_ref, v_ref, a_ref) - g) + self.arm * a_ref
            parts["friction"] = self.friction(v_ref)
        parts["ripple"] = self.ripple.torque(q_meas, v_meas, v_ref if moving else None, g)
        parts["spring"] = np.clip(self.sk * (q_ref - self.sq0), -self.slim, self.slim)
        if self.bias is not None:
            parts["slow_bias"] = self.bias.torque(v_ref)
        kp, kd = self.sched.gains(v_ref, moving)
        v_des = v_ref if (self.use_vdes and moving) else np.zeros(6)
        return kp, kd, v_des, sum(parts.values()), parts
