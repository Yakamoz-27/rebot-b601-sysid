"""One continuous, blended TCP demonstration sequence (video style).

Pose model, relative to the ready TCP pose (R0, p0) and in its tool frame:
    R(t) = R0 Exp(w(t)),  p(t) = p0 + R0 d(t)
d (m) and w (rad) are sums of legs.  A leg moves [d; w] by a straight delta
with the rest-to-rest profile of video_axes (quintic-smoothstep velocity
ramps, constant cruise); a leg may translate and rotate at once (the slower
of the two cruise speeds sets its timing).  default_program() builds:
  translations  X: 0->+A->-A, then from that end point Y: +B->-B, then Z:
                +C->-C (no return between axes), then straight back to the
                safe ready pose
  rotations     about tool Y: 0->+a->-a->0, then about tool Z (no tool-X roll)
  tilted plane  tilt the tool (working plane no longer parallel to the
                table), tilted X: +x->-x, then tilted Y: +y->-y, then
                translate back and untilt in one leg
Consecutive legs whose directions are not (anti)parallel overlap by
blend_fraction of the shorter adjoining ramp: the deceleration of one leg
coincides with the acceleration of the next, their sum rounds the corner, so
the sequence never stops between legs of different direction.  Reversals along
one line still pass through zero velocity.
The joint path comes from the upstream Web/SDK DLS IK (continuation in time,
bisected when a joint step exceeds max_joint_step); a quintic spline in time
gives q', q'', q'''.  Per move, a joint-velocity excess lowers the cruise
speed and an acceleration/jerk/torque excess lengthens the ramps (the cruise
speed is kept), until every joint stays inside the v/a/jerk envelope and the
rigid-body torque inside torque_fraction of the URDF effort limit.
Offline only: never imports ROS or touches motors.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
import pinocchio as pin
from scipy.interpolate import make_interp_spline

from ..kinematics.inverse_kinematics_web import IKParams, solve_ik
from .ellipse import PathIKError, _configuration
from .video_axes import _PEAK_S1, _PEAK_S2, _leg_progress

DEFAULT_TILT = (math.radians(15), math.radians(20), 0.0)   # tool-frame rotation vector


def _leg(move, label, d=(0, 0, 0), w=(0, 0, 0)):
    return dict(move=move, label=label,
                delta=np.concatenate([np.asarray(d, dtype=float), np.asarray(w, dtype=float)]))


def default_program(translations=(0.15, 0.15, 0.12), rotations=(math.radians(30), math.radians(45)),
                    tilt=DEFAULT_TILT, tilted=(0.10, 0.10)):
    """Legs of the demonstration (see module docstring); lengths in m / rad."""
    ex, ey, ez = np.eye(3)
    A, B, C = map(float, translations)
    a, b = map(float, rotations)
    tilt = np.asarray(tilt, dtype=float)
    x, y = map(float, tilted)
    values = np.array([A, B, C, a, b, x, y])
    if (not np.all(np.isfinite(values)) or np.any(values <= 0)
            or not np.all(np.isfinite(tilt)) or np.linalg.norm(tilt) <= 0):
        raise ValueError("sequence amplitudes must be finite and positive, the tilt finite and non-zero")
    R = pin.exp3(tilt)
    ux, uy = R @ ex, R @ ey   # tilted tool axes, in the ready tool frame
    return [
        _leg("TX", "TX", d=A*ex), _leg("TX", "TX", d=-2*A*ex),
        _leg("TY", "TY", d=B*ey), _leg("TY", "TY", d=-2*B*ey),
        _leg("TZ", "TZ", d=C*ez), _leg("TZ", "TZ", d=-2*C*ez),
        _leg("safe", "back_to_ready", d=A*ex+B*ey+C*ez),
        _leg("RY", "RY", w=a*ey), _leg("RY", "RY", w=-2*a*ey), _leg("RY", "RY", w=a*ey),
        _leg("RZ", "RZ", w=b*ez), _leg("RZ", "RZ", w=-2*b*ez), _leg("RZ", "RZ", w=b*ez),
        _leg("tilted", "tilt", w=tilt),
        _leg("tilted_X", "tilted_X", d=x*ux), _leg("tilted_X", "tilted_X", d=-2*x*ux),
        _leg("tilted_Y", "tilted_Y", d=y*uy), _leg("tilted_Y", "tilted_Y", d=-2*y*uy),
        _leg("tilted", "untilt_back", d=x*ux+y*uy, w=-tilt),
    ]


@dataclass
class SequenceOptions:
    translation_speed: float = 0.35          # nominal TCP cruise, m/s
    rotation_speed: float = math.radians(120.0)
    ramp_time: float = 0.30                  # nominal velocity ramp, s
    blend_fraction: float = 1.0              # overlap, fraction of the shorter adjoining ramp
    max_velocity: float = 1.5
    max_acceleration: float = 4.0
    max_jerk: float = 30.0
    torque_fraction: float = 0.5
    sample_period: float = 0.005
    ik_period: float = 0.01
    ik_tolerance: float = 1e-9
    ik_step: float = 1.0                     # DLS step; 1 = full Gauss-Newton step
    max_joint_step: float = 0.02
    singularity_floor: float = 0.02
    characteristic_length: float = 0.3
    position_tolerance: float = 5e-4
    rotation_tolerance: float = 2e-3

    def validate(self):
        for name, value in vars(self).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if not self.blend_fraction <= 1:
            raise ValueError("blend_fraction must be in (0, 1]")
        if not self.ik_step <= 1:
            raise ValueError("ik_step must be in (0, 1]")
        if self.torque_fraction > 1:
            raise ValueError("torque_fraction must be <= 1")
        if not 0.05 <= self.ramp_time <= 3:
            raise ValueError("ramp_time must be in [0.05, 3] s")


def _leg_timing(distance, speed, ramp):
    accel = _PEAK_S1 * speed / ramp
    jerk = _PEAK_S2 * speed / ramp ** 2
    v = min(speed, math.sqrt(accel * distance / _PEAK_S1),
            (distance ** 2 * jerk / _PEAK_S2) ** (1 / 3))
    t_ramp = max(_PEAK_S1 * v / accel, math.sqrt(_PEAK_S2 * v / jerk))
    return dict(duration=t_ramp + distance / v, ramp=t_ramp, speed=v)


class _Timeline:
    """Legs with start times; delta-weighted profiles summed into x = [d; w]."""

    def __init__(self, program, opt, speed_scales, ramp_scales, names):
        self.legs = []
        for spec in program:
            if not np.all(np.isfinite(spec["delta"])):
                raise ValueError(f"leg {spec['label']}: non-finite delta")
            d = float(np.linalg.norm(spec["delta"][:3]))
            w = float(np.linalg.norm(spec["delta"][3:]))
            if d == 0 and w == 0:
                raise ValueError(f"leg {spec['label']}: zero-length leg")
            # Fraction of the leg per second at nominal cruise; the slower part decides.
            rates = [r for r in ((opt.translation_speed / d) if d > 0 else None,
                                 (opt.rotation_speed / w) if w > 0 else None) if r is not None]
            k = names.index(spec["move"])
            base = _leg_timing(1.0, min(rates) / speed_scales[k], opt.ramp_time * ramp_scales[k])
            rotation_bound = w > 0 and (d == 0 or w / opt.rotation_speed >= d / opt.translation_speed)
            self.legs.append(dict(spec, kind="r" if rotation_bound else "t",
                                  translation=d, rotation=w,
                                  duration=base["duration"], ramp=base["ramp"],
                                  speed=base["speed"]))
        scale_units = np.r_[np.full(3, opt.translation_speed), np.full(3, opt.rotation_speed)]
        start = 0.0
        for i, leg in enumerate(self.legs):
            if i:
                prev = self.legs[i - 1]
                # Directions compared in seconds at nominal cruise (m and rad mixed
                # otherwise): a translation reversal inside a rotating leg is a reversal.
                a, b = prev["delta"] / scale_units, leg["delta"] / scale_units
                cosine = abs(float(a @ b) / (np.linalg.norm(a) * np.linalg.norm(b)))
                if leg["translation"] > 0 and prev["translation"] > 0:
                    dt_, dp_ = leg["delta"][:3], prev["delta"][:3]
                    if float(dt_ @ dp_) / (np.linalg.norm(dt_) * np.linalg.norm(dp_)) < -0.99:
                        cosine = 1.0
                overlap = (opt.blend_fraction * min(prev["ramp"], leg["ramp"])
                           if cosine < 0.99 else 0.0)
                start = prev["start"] + prev["duration"] - overlap
            leg["start"] = start
        self.duration = max(leg["start"] + leg["duration"] for leg in self.legs)

    def evaluate(self, t):
        """x(t) (6) and three derivatives."""
        t = np.atleast_1d(np.asarray(t, dtype=float))
        out = np.zeros((4, t.size, 6))
        for leg in self.legs:
            local = t - leg["start"]
            mask = local > 0
            if not np.any(mask):
                continue
            profile = dict(duration=leg["duration"], ramp=leg["ramp"], speed=leg["speed"],
                           s0=0.0, s1=1.0, sign=1)
            values = _leg_progress(profile, local[mask], 1.0)
            for k, value in enumerate(values):
                out[k, mask] += value[:, None] * leg["delta"][None, :]
        return out


def _pose(initial, x):
    return pin.SE3(initial.rotation @ pin.exp3(x[3:]), initial.translation + initial.rotation @ x[:3])


def _solve_path(model, frame, q_start, initial, timeline, opt):
    params = IKParams(max_iter=400, tolerance=opt.ik_tolerance, step_size=opt.ik_step, damping=1e-6)
    data = model.createData()
    count = max(2, int(math.ceil(timeline.duration / opt.ik_period)))
    grid = np.linspace(0.0, timeline.duration, count + 1)
    poses = timeline.evaluate(grid)[0]

    def solve(t, seed, index, x=None):
        desired = _pose(initial, timeline.evaluate(t)[0, 0] if x is None else x)
        result = solve_ik(model, data, frame, desired, seed, params)
        if not result.success:
            raise PathIKError(model, data, frame, desired, result, index, count + 1,
                              t / timeline.duration)
        return _configuration(model, result.q)

    times, qs = [0.0], [q_start.copy()]

    def advance(t0, q0, t1, index, x=None, depth=0):
        q1 = solve(t1, q0, index, x)
        if np.max(np.abs(q1 - q0)) <= opt.max_joint_step:
            return [(t1, q1)]
        if depth >= 8:
            raise ValueError(f"IK branch jump near t={t1:.3f} s")
        middle = 0.5 * (t0 + t1)
        first = advance(t0, q0, middle, index, None, depth + 1)
        return first + advance(middle, first[-1][1], t1, index, x, depth + 1)

    for index, (t, x) in enumerate(zip(grid[1:], poses[1:]), 1):
        for tt, q in advance(times[-1], qs[-1], t, index, x):
            times.append(tt)
            qs.append(q)
    return np.array(times), np.array(qs)


def plan_video_sequence(model, q_start, program=None, options=None, max_rounds=10):
    opt = options or SequenceOptions()
    opt.validate()
    program = default_program() if program is None else list(program)
    if not program:
        raise ValueError("sequence needs at least one leg")
    names = list(dict.fromkeys(spec["move"] for spec in program))
    q_start = _configuration(model, q_start)
    data = model.createData()
    frame = model.getFrameId("xyz_tcp")
    pin.framesForwardKinematics(model, data, q_start)
    initial = data.oMf[frame].copy()
    effort = np.asarray(model.effortLimit[:model.nv], dtype=float) * opt.torque_fraction
    speed_scales, ramp_scales = np.ones(len(names)), np.ones(len(names))
    reserve = 1.02
    for round_ in range(max_rounds):
        timeline = _Timeline(program, opt, speed_scales, ramp_scales, names)
        knots, qs = _solve_path(model, frame, q_start, initial, timeline, opt)
        qs[-1] = q_start
        spline = make_interp_spline(knots, qs, k=5)
        d1, d2, d3 = spline.derivative(1), spline.derivative(2), spline.derivative(3)
        dense = np.linspace(0.0, timeline.duration, max(4001, int(timeline.duration / 0.002)))
        v, a, j = d1(dense), d2(dense), d3(dense)
        q_dense = spline(dense)
        step = 5
        tau = np.array([pin.rnea(model, data, q, vi, ai)
                        for q, vi, ai in zip(q_dense[::step], v[::step], a[::step])])
        rv = reserve * np.max(np.abs(v), axis=1) / opt.max_velocity
        ra = reserve * np.max(np.abs(a), axis=1) / opt.max_acceleration
        rj = reserve * np.max(np.abs(j), axis=1) / opt.max_jerk
        torque_ratio = np.repeat(np.max(np.abs(tau) / effort, axis=1), step)[:len(dense)]
        worst = np.ones((len(names), 3))      # velocity, acceleration-like, jerk
        for leg in timeline.legs:
            window = (dense >= leg["start"]) & (dense <= leg["start"] + leg["duration"])
            if np.any(window):
                k = names.index(leg["move"])
                worst[k] = np.maximum(worst[k], [np.max(rv[window]),
                                                 max(np.max(ra[window]), np.max(torque_ratio[window])),
                                                 np.max(rj[window])])
        if np.all(worst <= 1.0):
            break
        # Velocity: lower the cruise (joint velocity is linear in it).  Then
        # acceleration/jerk: lengthen the ramps (a ~ V/Tr, j ~ V/Tr^2); once
        # the ramps are long, curvature terms (~V^2) need a lower speed too.
        speed_scales *= np.maximum(worst[:, 0], 1.0) * np.where(worst[:, 0] > 1, 1.01, 1.0)
        need = np.maximum(worst[:, 1] / np.maximum(worst[:, 0], 1.0),
                          np.sqrt(worst[:, 2] / np.maximum(worst[:, 0], 1.0)))
        ramp_scales *= np.where(need > 1.0, need * 1.02, 1.0)
        long_ramps = ramp_scales * opt.ramp_time > 1.2
        speed_scales *= np.where(long_ramps & (need > 1.0), np.sqrt(need), 1.0)
    else:
        raise ValueError("no feasible timing for the sequence within the motion envelope")

    # Geometry: limits, interpolation error against the pose model, singularity.
    if (np.any(q_dense < model.lowerPositionLimit - 1e-10)
            or np.any(q_dense > model.upperPositionLimit + 1e-10)):
        raise ValueError("sequence path exceeds reserved joint limits")
    x_dense = timeline.evaluate(dense)[0]
    max_pos = max_rot = 0.0
    min_sigma = float("inf")
    for q, x in zip(q_dense[::2], x_dense[::2]):
        pin.framesForwardKinematics(model, data, q)
        actual, desired = data.oMf[frame], _pose(initial, x)
        max_pos = max(max_pos, float(np.linalg.norm(actual.translation - desired.translation)))
        max_rot = max(max_rot, float(np.linalg.norm(pin.log3(desired.rotation.T @ actual.rotation))))
        jac = pin.computeFrameJacobian(model, data, q, frame, pin.LOCAL_WORLD_ALIGNED)
        jac[:3] /= opt.characteristic_length
        min_sigma = min(min_sigma, float(np.linalg.svd(jac, compute_uv=False)[-1]))
    if max_pos > opt.position_tolerance or max_rot > opt.rotation_tolerance:
        raise ValueError(f"sequence IK interpolation error: {max_pos} m / {max_rot} rad")
    if min_sigma < opt.singularity_floor:
        raise ValueError(f"Path too close to singularity: scaled sigma_min={min_sigma:.6g}")

    intervals = max(1, int(math.floor(timeline.duration / opt.sample_period)))
    time = np.linspace(0.0, timeline.duration, intervals + 1)
    q, velocity, acceleration = spline(time), d1(time), d2(time)
    q[0] = q[-1] = q_start
    velocity[[0, -1]] = 0.0
    acceleration[[0, -1]] = 0.0
    xyz, rotations, links = [], [], []
    for configuration in q:
        pin.framesForwardKinematics(model, data, configuration)
        xyz.append(data.oMf[frame].translation.copy())
        rotations.append(data.oMf[frame].rotation.copy())
        links.append(np.array([np.zeros(3)] + [data.oMi[i].translation.copy()
                                               for i in range(1, model.njoints)]
                              + [data.oMf[frame].translation.copy()]))
    xyz, rotations = np.array(xyz), np.array(rotations)
    phases = []
    for leg in timeline.legs:
        cruise = leg["duration"] - 2 * leg["ramp"]
        phases.append(dict(move=leg["move"], label=leg["label"],
                           kind="rotation" if leg["kind"] == "r" else "translation",
                           start_s=float(leg["start"]), end_s=float(leg["start"] + leg["duration"]),
                           cruise_s=[float(leg["start"] + leg["ramp"]),
                                     float(leg["start"] + leg["duration"] - leg["ramp"])]
                           if cruise > 1e-9 else None,
                           translation_m=leg["translation"], rotation_rad=leg["rotation"],
                           delta=leg["delta"].tolist()))
    summary = []
    for index, name in enumerate(names):
        legs = [leg for leg in timeline.legs if leg["move"] == name]
        start = min(leg["start"] for leg in legs)
        end = max(leg["start"] + leg["duration"] for leg in legs)
        own = np.zeros(len(time), dtype=bool)
        other = np.zeros(len(time), dtype=bool)
        for leg in timeline.legs:
            active = (time >= leg["start"]) & (time <= leg["start"] + leg["duration"])
            if leg["move"] == name:
                own |= active
            else:
                other |= active
        # Peaks only where this move alone is active (not blends or other moves).
        mask = own & ~other
        if mask.sum() < 2:
            mask = own
        dt = np.diff(time)
        tcp_all = np.r_[0.0, np.linalg.norm(np.diff(xyz, axis=0), axis=1) / dt]
        rot_all = np.r_[0.0, [np.linalg.norm(pin.log3(a.T @ b)) / h
                              for a, b, h in zip(rotations, rotations[1:], dt)]]
        tcp, rot = tcp_all[mask], rot_all[mask]
        rotating = all(leg["translation"] == 0 for leg in legs)
        summary.append(dict(name=name, kind="rotate" if rotating else "translate",
                            # One-sided amplitude: the 0 -> +A leg (the reversal leg is 2A long).
                            amplitude=float(min(v for v in (leg["rotation"] if rotating else leg["translation"]
                                                            for leg in legs) if v > 0)),
                            unit="rad" if rotating else "m",
                            start_s=float(start), end_s=float(end),
                            active_s=float(np.sum(np.diff(time)[own[1:]])),
                            speed_scale=float(speed_scales[index]), ramp_s=float(opt.ramp_time * ramp_scales[index]),
                            peak_tcp_mm_s=float(np.max(tcp) * 1000),
                            peak_tcp_deg_s=float(np.degrees(max(rot)))))
    return dict(time=time, positions=q, velocities=velocity, accelerations=acceleration,
                xyz=xyz, rotations=rotations, links=np.array(links),
                # Planned TCP pose at time t (not serialised): execution checks.
                pose_at=lambda tt: _pose(initial, timeline.evaluate(tt)[0, 0]),
                diagnostics=dict(
                    phase_law="video_sequence_blended_legs",
                    ik_solver="upstream Web/SDK DLS inverse_kinematics_web.solve_ik",
                    moves=summary, phases=phases, rounds=round_ + 1,
                    blend_fraction=opt.blend_fraction,
                    nominal_translation_speed=opt.translation_speed,
                    nominal_rotation_speed=opt.rotation_speed, nominal_ramp_s=opt.ramp_time,
                    duration_s=float(timeline.duration), samples=len(time),
                    max_position_error_m=max_pos, max_orientation_error_rad=max_rot,
                    min_scaled_singular_value=min_sigma,
                    max_velocity_rad_s=float(np.max(np.abs(v))),
                    max_acceleration_rad_s2=float(np.max(np.abs(a))),
                    max_jerk_rad_s3=float(np.max(np.abs(j))),
                    torque_fraction_of_effort=float(np.max(torque_ratio) * opt.torque_fraction),
                    limit_ratios=dict(velocity=float(np.max(rv)), acceleration=float(np.max(ra)),
                                      jerk=float(np.max(rj))),
                    validation="dense Cartesian kinematics; exact execution checks required separately",
                    collision_checked=False, hardware_executed=False))
