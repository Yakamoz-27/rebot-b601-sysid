"""Video-style TCP axis sweeps: official IK path + smooth constant-speed legs.

Geometry (one tool axis, signed fraction s in [-1, 1] of the amplitude A):
  translation: p(s) = p0 + R0 e_i A s,  R(s) = R0
  rotation:    p(s) = p0,                R(s) = R0 Exp(e_i A s)
The joint path q(s) is continued from the ready pose toward both ends with the
upstream Web/SDK damped-least-squares solver (inverse_kinematics_web.solve_ik,
byte-identical copy), at a tolerance tight enough to differentiate q(s).  A
quintic spline in s supplies q', q'' and q'''; the spline slope is checked
against the Jacobian solution J(q)^-1 xi of the same straight line/rotation.

Timing: each leg 0->+A, +A->-A, ..., -A->0 is rest-to-rest with
quintic-smoothstep velocity ramps (continuous acceleration and jerk) and a
constant Cartesian cruise speed shared by the axis.  The planner picks the
highest cruise speed (<= nominal) and the shortest ramp (>= nominal) that keep
every joint inside the v/a/jerk envelope, keep a minimum constant-speed
fraction of the longest leg, and keep the rigid-body torque (gravity +
inertia) inside a fraction of the URDF effort limit.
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

# Quintic smoothstep S(u)=10u^3-15u^4+6u^5 used as the velocity ramp shape.
_PEAK_S1 = 1.875                 # max S'(u)
_PEAK_S2 = 10.0 / math.sqrt(3.0)  # max |S''(u)|


@dataclass
class VideoAxisOptions:
    translation_speed: float = 0.20      # nominal TCP cruise, m/s
    rotation_speed: float = math.radians(60.0)  # nominal cruise, rad/s
    ramp_time: float = 0.40              # nominal velocity ramp, s
    cycles: int = 1                      # 0 -> +A -> -A (-> +A -> -A ...) -> 0
    min_cruise_fraction: float = 0.35    # of the longest leg spent at constant speed
    max_velocity: float = 1.5
    max_acceleration: float = 4.0
    max_jerk: float = 30.0
    torque_fraction: float = 0.5         # of the URDF effort limit
    sample_period: float = 0.008
    translation_step: float = 0.001      # IK path spacing, m
    rotation_step: float = math.radians(0.25)
    ik_tolerance: float = 1e-10
    max_joint_step: float = 0.01         # between neighbouring IK samples, rad
    singularity_floor: float = 0.02
    characteristic_length: float = 0.3
    position_tolerance: float = 5e-4
    rotation_tolerance: float = 2e-3

    def validate(self):
        for name, value in vars(self).items():
            if name == "cycles":
                if not isinstance(value, int) or not 1 <= value <= 5:
                    raise ValueError("cycles must be an integer in [1, 5]")
                continue
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if self.torque_fraction > 1:
            raise ValueError("torque_fraction must be <= 1")
        if self.min_cruise_fraction >= 0.9:
            raise ValueError("min_cruise_fraction must be < 0.9")
        if not 0.05 <= self.ramp_time <= 3:
            raise ValueError("ramp_time must be in [0.05, 3] s")


def _legs(amplitude, speed, ramp, cycles):
    """Rest-to-rest legs in physical units (m or rad) for one sweep pattern."""
    offsets = [0.0] + [(-1.0) ** i for i in range(2 * cycles)] + [0.0]
    accel = _PEAK_S1 * speed / ramp
    jerk = _PEAK_S2 * speed / ramp ** 2
    legs, start = [], 0.0
    for a, b in zip(offsets, offsets[1:]):
        distance = abs(b - a) * amplitude
        # Short legs cannot reach the nominal cruise with the same a/jerk caps.
        v = min(speed, math.sqrt(accel * distance / _PEAK_S1),
                (distance ** 2 * jerk / _PEAK_S2) ** (1 / 3))
        t_ramp = max(_PEAK_S1 * v / accel, math.sqrt(_PEAK_S2 * v / jerk))
        duration = t_ramp + distance / v
        legs.append(dict(start=start, duration=duration, ramp=t_ramp, speed=v,
                         s0=a, s1=b, sign=1 if b > a else -1))
        start += duration
    return legs


def _leg_progress(leg, tau, amplitude):
    """Signed fraction s and d/dt^k s (k=1..3) inside one leg, tau in [0, T]."""
    T, Tr, v = leg["duration"], leg["ramp"], leg["speed"] / amplitude
    tau = np.clip(np.asarray(tau, dtype=float), 0.0, T)
    d = np.zeros((4, tau.size))

    def ramp_up(x):
        u = np.clip(x / Tr, 0.0, 1.0)
        dist = v * Tr * (2.5 * u ** 4 - 3 * u ** 5 + u ** 6)
        vel = v * (10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5)
        acc = v / Tr * (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4)
        jrk = v / Tr ** 2 * (60 * u - 180 * u ** 2 + 120 * u ** 3)
        return dist, vel, acc, jrk

    up = tau <= Tr
    down = tau >= T - Tr
    mid = ~(up | down)
    dist, vel, acc, jrk = ramp_up(tau[up])
    d[:, up] = dist, vel, acc, jrk
    d[0, mid] = v * Tr / 2 + v * (tau[mid] - Tr)
    d[1, mid] = v
    total = v * (T - Tr)
    dist, vel, acc, jrk = ramp_up(T - tau[down])
    d[:, down] = total - dist, vel, -acc, jrk
    sign = leg["sign"]
    return leg["s0"] + sign * d[0], sign * d[1], sign * d[2], sign * d[3]


def sweep_progress(t, legs, amplitude):
    """Signed fraction s(t) and three time derivatives for the whole sweep."""
    t = np.atleast_1d(np.asarray(t, dtype=float))
    out = np.zeros((4, t.size))
    for i, leg in enumerate(legs):
        last = i == len(legs) - 1
        mask = (t >= leg["start"]) & ((t <= leg["start"] + leg["duration"]) if last
                                      else (t < leg["start"] + leg["duration"]))
        if np.any(mask):
            out[:, mask] = _leg_progress(leg, t[mask] - leg["start"], amplitude)
    return out


def _target(initial, axis, rotation, amplitude, s):
    direction = np.eye(3)[axis]
    if rotation:
        return pin.SE3(initial.rotation @ pin.exp3(direction * amplitude * s),
                       initial.translation.copy())
    return pin.SE3(initial.rotation.copy(),
                   initial.translation + initial.rotation @ direction * amplitude * s)


def _continue_path(model, frame, q_start, initial, axis, rotation, amplitude, opt):
    """Official DLS IK from the ready pose to s=+1 and s=-1 (same branch).

    Near a singularity q(s) changes quickly; the interval is then bisected
    (down to 1/256 of the base spacing) instead of accepting a large step.  A
    step that stays large at that resolution is treated as a branch jump.
    """
    step = opt.rotation_step if rotation else opt.translation_step
    count = max(40, int(math.ceil(amplitude / step)))
    grid = np.linspace(0.0, 1.0, count + 1)
    params = IKParams(max_iter=400, tolerance=opt.ik_tolerance, step_size=0.5, damping=1e-6)
    data = model.createData()

    def solve(s, seed, index):
        desired = _target(initial, axis, rotation, amplitude, s)
        result = solve_ik(model, data, frame, desired, seed, params)
        if not result.success:
            raise PathIKError(model, data, frame, desired, result, index, count + 1,
                              float(np.arcsin(np.clip(s, -1, 1)) / (2 * np.pi)))
        return _configuration(model, result.q)

    def advance(s0, q0, s1, index, depth=0):
        q1 = solve(s1, q0, index)
        if np.max(np.abs(q1 - q0)) <= opt.max_joint_step:
            return [(s1, q1)]
        if depth >= 8:
            raise ValueError(f"IK branch jump at axis offset {s1 * amplitude:g}")
        middle = 0.5 * (s0 + s1)
        first = advance(s0, q0, middle, index, depth + 1)
        return first + advance(middle, first[-1][1], s1, index, depth + 1)

    sides = []
    for sign in (-1.0, 1.0):
        points = [(0.0, q_start.copy())]
        for index, s in enumerate(grid[1:], 1):
            points += advance(points[-1][0], points[-1][1], sign * s, index)
        sides.append(points)
    ordered = sides[0][:0:-1] + sides[1]
    return (np.array([s for s, _ in ordered]), np.array([q for _, q in ordered]))


def plan_axis_video(model, q_start, axis, rotation, amplitude, options):
    opt = options
    opt.validate()
    q_start = _configuration(model, q_start)
    data = model.createData()
    frame = model.getFrameId("xyz_tcp")
    pin.framesForwardKinematics(model, data, q_start)
    initial = data.oMf[frame].copy()
    knots, qs = _continue_path(model, frame, q_start, initial, axis, rotation, amplitude, opt)
    spline = make_interp_spline(knots, qs, k=5)
    d1, d2, d3 = spline.derivative(1), spline.derivative(2), spline.derivative(3)

    # Geometry checks on a dense grid: limits, Cartesian error, singularity,
    # and the spline slope against the Jacobian solution of the same path.
    direction = np.eye(3)[axis]
    twist = np.zeros(6)
    if rotation:
        twist[3:] = initial.rotation @ direction * amplitude
    else:
        twist[:3] = initial.rotation @ direction * amplitude
    dense = np.linspace(-1.0, 1.0, max(2001, 4 * len(knots)))
    dense_q, dense_d1 = spline(dense), d1(dense)
    if (np.any(dense_q < model.lowerPositionLimit - 1e-10)
            or np.any(dense_q > model.upperPositionLimit + 1e-10)):
        raise ValueError("video sweep path exceeds reserved joint limits")
    max_pos = max_rot = slope_error = 0.0
    min_sigma = float("inf")
    for s, q, dq in zip(dense, dense_q, dense_d1):
        pin.framesForwardKinematics(model, data, q)
        actual, desired = data.oMf[frame], _target(initial, axis, rotation, amplitude, s)
        max_pos = max(max_pos, float(np.linalg.norm(actual.translation - desired.translation)))
        max_rot = max(max_rot, float(np.linalg.norm(pin.log3(desired.rotation.T @ actual.rotation))))
        jac = pin.computeFrameJacobian(model, data, q, frame, pin.LOCAL_WORLD_ALIGNED)
        slope_error = max(slope_error, float(np.linalg.norm(jac @ dq - twist)
                                             / np.linalg.norm(twist)))
        scaled = jac.copy()
        scaled[:3] /= opt.characteristic_length
        min_sigma = min(min_sigma, float(np.linalg.svd(scaled, compute_uv=False)[-1]))
    if max_pos > opt.position_tolerance or max_rot > opt.rotation_tolerance:
        raise ValueError(f"video sweep IK interpolation error: {max_pos} m / {max_rot} rad")
    if slope_error > 1e-3:
        raise ValueError(f"spline slope disagrees with Jacobian path velocity: {slope_error:.2e}")
    if min_sigma < opt.singularity_floor:
        raise ValueError(f"Path too close to singularity: scaled sigma_min={min_sigma:.6g}")

    nominal = opt.rotation_speed if rotation else opt.translation_speed

    def evaluate(t, legs):
        s, ds, dds, ddds = sweep_progress(t, legs, amplitude)
        q1, q2, q3 = d1(s), d2(s), d3(s)
        return (spline(s), q1 * ds[:, None],
                q2 * ds[:, None] ** 2 + q1 * dds[:, None],
                q3 * ds[:, None] ** 3 + 3 * q2 * (ds * dds)[:, None] + q1 * ddds[:, None])

    def end(legs):
        return legs[-1]["start"] + legs[-1]["duration"]

    # 2% reserve covers the final quintic reconstruction of 8 ms samples.
    reserve = 1.02

    def ratios(speed, ramp):
        legs = _legs(amplitude, speed, ramp, opt.cycles)
        grid = np.linspace(0.0, end(legs), max(4001, int(end(legs) / 0.002)))
        _, v, a, j = evaluate(grid, legs)
        return (reserve * float(np.max(np.abs(v))) / opt.max_velocity,
                reserve * float(np.max(np.abs(a))) / opt.max_acceleration,
                reserve * float(np.max(np.abs(j))) / opt.max_jerk), legs

    effort = np.asarray(model.effortLimit[:model.nv], dtype=float) * opt.torque_fraction

    def torque(legs):
        t = np.linspace(0.0, end(legs), max(2001, int(end(legs) / 0.004)))
        q, v, a, _ = evaluate(t, legs)
        tau = np.array([pin.rnea(model, data, qi, vi, ai) for qi, vi, ai in zip(q, v, a)])
        return float(np.max(np.abs(tau) / effort)), np.max(np.abs(tau), axis=0)

    # Fastest member of the family: highest cruise speed <= nominal whose
    # joint velocity fits, then the shortest ramp >= opt.ramp_time whose
    # joint acceleration and jerk fit (curvature terms grow with speed, so
    # the speed is lowered when no ramp up to 3 s is feasible).  Joint
    # velocity is linear in the Cartesian speed for every ramp length.
    (rv, _, _), _ = ratios(nominal, opt.ramp_time)
    speed = nominal / max(1.0, rv)
    limiting = "nominal" if rv <= 1.0 else "velocity"
    for _ in range(60):
        r, legs = ratios(speed, opt.ramp_time)
        if max(r) <= 1.0:
            ramp = opt.ramp_time
        else:
            r_long, _ = ratios(speed, 3.0)
            if max(r_long) > 1.0:
                speed *= 0.93
                limiting = "acceleration" if r_long[1] >= r_long[2] else "jerk"
                continue
            lo, hi = opt.ramp_time, 3.0
            for _ in range(25):
                middle = 0.5 * (lo + hi)
                if max(ratios(speed, middle)[0]) <= 1.0:
                    hi = middle
                else:
                    lo = middle
            ramp = hi
            if limiting in ("nominal", "velocity"):
                limiting = ("ramp_acceleration" if r[1] >= r[2] else "ramp_jerk")
        r, legs = ratios(speed, ramp)
        longest = max(legs, key=lambda leg: leg["duration"])
        if (longest["duration"] - 2 * longest["ramp"]) < opt.min_cruise_fraction * longest["duration"]:
            # Keep a visible constant-speed phase instead of a pure S-curve.
            speed *= 0.93
            limiting = "cruise_fraction"
            continue
        torque_ratio, torque_peak = torque(legs)
        if torque_ratio <= 1.0:
            break
        speed *= 0.93
        limiting = "torque"
    else:
        raise ValueError("no feasible speed for this sweep within the motion envelope")
    duration = end(legs)
    time_bounds = dict(velocity_ratio=r[0], acceleration_ratio=r[1], jerk_ratio=r[2],
                       ramp_s=float(ramp), torque_ratio=torque_ratio)
    scale = nominal / speed
    # Never shorter than the sample period: the executor rejects dt < 5 ms.
    intervals = max(1, int(math.floor(duration / opt.sample_period)))
    if intervals > 200000:
        raise ValueError("Retimed trajectory exceeds 200001 samples")
    time = np.linspace(0.0, duration, intervals + 1)
    q, velocity, acceleration, jerk = evaluate(time, legs)
    q[0] = q[-1] = q_start
    velocity[[0, -1]] = 0.0
    acceleration[[0, -1]] = 0.0
    if (np.max(np.abs(velocity)) > opt.max_velocity
            or np.max(np.abs(acceleration)) > opt.max_acceleration
            or np.max(np.abs(jerk)) > opt.max_jerk):
        raise ValueError("video sweep output exceeds motion limits")

    xyz, rotations, links = [], [], []
    for configuration in q:
        pin.framesForwardKinematics(model, data, configuration)
        xyz.append(data.oMf[frame].translation.copy())
        rotations.append(data.oMf[frame].rotation.copy())
        links.append(np.array([np.zeros(3)] + [data.oMi[i].translation.copy()
                                               for i in range(1, model.njoints)]
                              + [data.oMf[frame].translation.copy()]))
    # Constant-speed windows: legs that reach the common cruise speed.
    peak_speed = max(leg["speed"] for leg in legs)
    cruise_legs = [leg for leg in legs if leg["duration"] - 2 * leg["ramp"] > 1e-9
                   and abs(leg["speed"] - peak_speed) <= 1e-9 * peak_speed]
    cruise = [[leg["start"] + leg["ramp"], leg["start"] + leg["duration"] - leg["ramp"]]
              for leg in cruise_legs]
    return dict(time=time, positions=q, velocities=velocity, accelerations=acceleration,
                xyz=np.array(xyz), rotations=np.array(rotations), links=np.array(links),
                diagnostics=dict(
                    limit_ratios=time_bounds,
                    phase_law="video_smooth_legs",
                    ik_solver="upstream Web/SDK DLS inverse_kinematics_web.solve_ik",
                    ik_tolerance=opt.ik_tolerance,
                    legs=[dict(leg) for leg in legs], cycles=opt.cycles,
                    nominal_speed=nominal, nominal_ramp_s=opt.ramp_time, ramp_s=float(ramp),
                    retime_scale=scale,
                    cruise_windows_s=[[float(a), float(b)] for a, b in cruise],
                    cruise_signs=[int(leg["sign"]) for leg in cruise_legs],
                    cruise_speed=float(peak_speed),
                    cruise_speed_unit="rad/s" if rotation else "m/s",
                    cruise_time_fraction=float(sum(b - a for a, b in cruise) / duration),
                    reversal_times_s=[float(leg["start"] + leg["duration"]) for leg in legs[:-1]],
                    limiting_constraint=limiting,
                    duration_s=float(duration), samples=len(time),
                    max_position_error_m=max_pos, max_orientation_error_rad=max_rot,
                    spline_slope_relative_error=slope_error,
                    min_scaled_singular_value=min_sigma,
                    max_velocity_rad_s=float(np.max(np.abs(velocity))),
                    max_acceleration_rad_s2=float(np.max(np.abs(acceleration))),
                    max_jerk_rad_s3=float(np.max(np.abs(jerk))),
                    rigid_body_torque_peak_nm=torque_peak.tolist(),
                    torque_fraction_of_effort=float(torque_ratio * opt.torque_fraction),
                    joint_closure_error_rad=0.,
                    validation="dense Cartesian kinematics; exact execution checks required separately",
                    collision_checked=False, hardware_executed=False))


def video_offsets(times, diagnostics, amplitude):
    """Planned signed offset (m or rad) at execution times, for verification."""
    return sweep_progress(times, diagnostics["legs"], amplitude)[0] * amplitude
