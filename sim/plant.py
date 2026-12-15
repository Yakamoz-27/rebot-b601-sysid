"""Simulated reBot B601-RS under RobStride MIT control, close enough to show the effects this
project identifies and compensates:

  * host sends (q_des, v_des, Kp, Kd, tau_ff) every 8 ms; the motor holds it (zero-order hold) and
    it arrives ~0.9 ms late  ->  ~5 ms effective delay
  * the motor's PD runs at 1 kHz on its own encoder; its velocity estimate is noisy
  * feedback over CAN is 16-bit (one step = 0.022 deg), and the position the host reads at each send is a
    cached value 5.75-7.25 ms old (J6 ... J1), as measured on the real arm on 2026-12-15 (rebot_sysid.timing,
    docs/zh/update_2026-12-15_timebase.md). The host log's q_meas is that stale value, as on the real arm;
    q_true_1khz is the true angle
  * plant: rigid body + end payload + reflected rotor inertia (armature) + viscous + Coulomb friction
  * motor torque ripple: harmonics of the electrical angle (126 / 140 cycles per turn); the 6th
    harmonic of J2/J3 grows with the load torque (~1.7 % of it)
  * gravity differs from the nominal model by a scale and a constant (current-sensor offset)
  * gear-mesh periods (J2/J3 96 per output turn + 2nd harmonic, J4 108 / 240) and a slow J2
    position-dependent torque, partly flipping with the direction of motion (identified 2026-12-13;
    present at every speed here, the tuned set compensates them only in the mid speed band)

The "true" plant numbers are the values identified on the real arm (TRUTH below). They are used
here to show mechanisms; the measured results on the real arm are in docs/.
"""
from __future__ import annotations

import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
from model import Nominal, joint_ids, make_xml  # noqa: E402
from rebot_sysid import load_params  # noqa: E402
from rebot_sysid.feedforward import FeedForward, GearRipple  # noqa: E402

STEP = 8 * np.pi / 65536
TORQUE_LIMIT = np.array([36, 36, 36, 14, 14, 14], float)


def make_truth():
    """Plant truth from the identified real-arm values (tuned parameter set + effects it misses)."""
    p = load_params("b601_rs_params")
    f = p["friction"]
    rip = []
    for e in p["ripple"]:
        terms = [t for t in e["terms"] if t[0] != 6]
        rip.append(dict(joint=e["joint"], N=e["cycles_per_rev"], terms=np.array(terms, float)))
    h6 = {}
    for e in p["ripple"]:
        for k, c, s in e["terms"]:
            if k == 6:
                a = np.hypot(c, s)
                h6[e["joint"]] = (c / a, s / a)
    return dict(
        armature=np.array(p["armature_kgm2"]) / 0.8,          # v0.4: fit value, the tuned set used 0.8 of it
        # (v0.5: the set's armature was halved toward the true-time identification; the plant keeps /0.8 here)
        damping=np.array(f["viscous_nm_s"]),                  # v0.5: close to the true-time identified viscous friction
        frictionloss=np.array(f["coulomb_nm"]),
        g_scale=np.array(p["gravity_ff_scale"]),
        g_offset=np.array(p["gravity_ff_offset_nm"]),
        ripple=rip, h6=h6, h6_ratio=0.017,
        # the identified gear / position terms act at every speed on the real arm (weight 1 everywhere)
        gear=GearRipple([dict(e, weight=[1.0] * len(e["weight"])) for e in p.get("gear_ripple", [])]),
        vel_noise=0.01, transport_s=0.0009, period_s=0.008,
        # v0.5: age of the position the host reads (MotorBridge active-report cache), J1..J6, measured 2026-12-15
        feedback_age_s=np.array([7.25, 6.75, 6.5, 6.25, 6.0, 5.75]) / 1000.0)


class MitArmSim:
    def __init__(self, truth=None, seed=0):
        self.T = truth or make_truth()
        plant = dict(armature=self.T["armature"], damping=self.T["damping"], frictionloss=self.T["frictionloss"])
        self.m = mujoco.MjModel.from_xml_string(make_xml(plant=plant, scene=False))
        self.d = mujoco.MjData(self.m)
        self.idx = joint_ids(self.m)
        self.nom = Nominal()
        self.rng = np.random.default_rng(seed)

    def ripple(self, q, v, g):
        """Torque the motors add on top of what they are told (the compensation cancels this)."""
        tau = np.zeros(6)
        for e in self.T["ripple"]:
            j, N, h = e["joint"], e["N"], e["terms"]
            ang = h[:, 0] * N * q[j]
            r = -(h[:, 1] * np.cos(ang) + h[:, 2] * np.sin(ang))
            tau[j] += r.sum()
        for j, (c, s) in self.T["h6"].items():
            ang = 6 * (126.0 if j < 3 else 140.0) * q[j]
            tau[j] -= self.T["h6_ratio"] * abs(g[j]) * (c * np.cos(ang) + s * np.sin(ang))
        if self.T.get("gear") is not None:
            tau -= self.T["gear"].torque(q, np.zeros(6), v)       # direction from the true velocity
        return tau

    def run(self, traj, params, lead_s=0.0055, use_vdes=True, hold_s=1.0, record_true=True):
        """Execute a joint trajectory (dict t, q, v, a at 1 kHz). The first hold_s is a settling hold.
        Returns the host log (8 ms) and, optionally, the true joint angles at 1 kHz."""
        dt = self.m.opt.timestep
        n_per = int(round(self.T["period_s"] / dt))
        delay = int(round(self.T["transport_s"] / dt)) or 1
        Q, V, A = traj["q"], traj["v"], traj["a"]
        n = len(Q)
        h0 = int(round(hold_s / dt))
        ff = FeedForward(params, self.nom, use_vdes=use_vdes, command_lead_s=lead_s)
        lead_n = int(round(lead_s / dt))
        age_n = np.round(np.asarray(self.T.get("feedback_age_s", np.zeros(6))) / dt).astype(int)
        hist_q, hist_v = [], []                              # true q / v per physics step, for the stale feedback

        def ref(i):
            i = min(max(i, 0), n - 1)
            return Q[i], V[i], A[i]

        d = self.d
        d.qpos[self.idx] = Q[0]
        d.qvel[:] = 0.0
        mujoco.mj_forward(self.m, d)
        cmd = (np.array(params["mit_kp"], float), np.array(params.get("mit_kd_hold", params["mit_kd"]), float),
               Q[0].copy(), np.zeros(6), self.nom.gravity(Q[0]))
        pending = []
        log = {k: [] for k in ("t", "q_ref", "v_ref", "a_ref", "q_cmd", "q_meas", "kp", "kd", "tau_ff", "tau_motor")}
        true_q = []
        g_true = self.nom.gravity(Q[0])
        tau_acc = np.zeros(6)
        steps = h0 + n
        for k in range(steps):
            i = k - h0                                       # trajectory sample index (negative = settling)
            q = d.qpos[self.idx].copy()
            v = d.qvel[self.idx].copy()
            hist_q.append(q); hist_v.append(v)
            if k % n_per == 0:                               # host tick
                old = [max(0, k - a) for a in age_n]         # the host sees each joint age_n steps late
                q_seen = np.array([hist_q[o][j] for j, o in enumerate(old)])
                v_seen = np.array([hist_v[o][j] for j, o in enumerate(old)])
                q_meas = np.round(q_seen / STEP) * STEP
                v_meas = v_seen + self.rng.normal(0, self.T["vel_noise"], 6)
                moving = 0 <= i < n
                qr, vr, ar = ref(i + lead_n)
                kp, kd, vdes, tff, _ = ff.command(qr, vr, ar, q_meas, v_meas, moving=moving)
                pending.append((k + delay, (kp, kd, qr.copy(), vdes.copy(), tff)))
                if ff.bias is not None:
                    ff.bias.update(qr, q_meas, vr, ar, kp, k * dt, moving)
                g_true = self.T["g_scale"] * self.nom.gravity(q) + self.T["g_offset"]
                g_nom = self.nom.gravity(q)
                if 0 <= i < n:
                    q0, v0, a0 = ref(i)
                    log["t"].append(i * dt); log["q_ref"].append(q0.copy()); log["v_ref"].append(v0.copy())
                    log["a_ref"].append(a0.copy()); log["q_cmd"].append(qr.copy()); log["q_meas"].append(q_meas)
                    log["kp"].append(kp.copy()); log["kd"].append(kd.copy()); log["tau_ff"].append(tff.copy())
                    log["tau_motor"].append(tau_acc / n_per)
                tau_acc = np.zeros(6)
            while pending and pending[0][0] <= k:
                cmd = pending.pop(0)[1]
            kp, kd, qd, vd, tff = cmd
            v_m = v + self.rng.normal(0, self.T["vel_noise"], 6)
            tau = np.clip(kp * (qd - q) + kd * (vd - v_m) + tff, -TORQUE_LIMIT, TORQUE_LIMIT)
            tau_acc += tau
            extra = -((self.T["g_scale"] - 1.0) * g_nom + self.T["g_offset"])
            d.qfrc_applied[self.idx] = tau + self.ripple(q, v, g_true) + extra
            mujoco.mj_step(self.m, d)
            if record_true and i >= 0:
                true_q.append(q)
        out = {k: np.asarray(v) for k, v in log.items()}
        if record_true:
            out["q_true_1khz"] = np.asarray(true_q)
        return out
