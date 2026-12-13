"""Offline RS ellipse planning. No motor, CAN or ROS commands are issued.

IK is solved on a six-axis reduced model (fingers locked). A periodic cubic
joint spline and a quintic time law give one closed lap with rest endpoints.
Limits and Cartesian errors are checked on a dense grid, not formally proven
over continuous time. Collision checking is the caller's responsibility.
"""
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pinocchio as pin
from scipy.interpolate import CubicSpline
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import minimize_scalar

from ..kinematics.inverse_kinematics import IKParams, solve_ik


RS_URDF = Path(__file__).resolve().parents[2] / "urdf/RS/urdf/ReBot_Arm_RS.urdf"
JOINT_NAMES = [f"joint{i}" for i in range(1, 7)]


class PathIKError(ValueError):
    """Failed continuation point, with separate physical error units."""
    def __init__(self, model, data, frame, desired, result, index, knots, phase):
        pin.framesForwardKinematics(model, data, result.q)
        actual = data.oMf[frame]
        self.phase = float(phase)
        pos_mm = np.linalg.norm(actual.translation-desired.translation)*1000
        rot_deg = np.rad2deg(np.linalg.norm(pin.log3(desired.rotation.T@actual.rotation)))
        margins = np.minimum(result.q-model.lowerPositionLimit, model.upperPositionLimit-result.q)
        j = int(np.argmin(margins))
        side = "下限" if result.q[j]-model.lowerPositionLimit[j] < model.upperPositionLimit[j]-result.q[j] else "上限"
        super().__init__(
            f"IK failed at knot {index}/{knots-1}：位置残差 {pos_mm:.4f} mm，"
            f"姿态残差 {rot_deg:.5f}°；最近限位 J{j+1} {side}，余量 {np.rad2deg(margins[j]):.4f}°。"
            "当前准备位/连续关节分支未找到满足要求的解；这不是全局不可达证明。")


@dataclass(frozen=True)
class EllipseOptions:
    radius_x: float = 0.04
    radius_z: float = 0.025
    duration: float = 30.0
    sample_period: float = 0.02
    knots: int = 241
    max_velocity: float = 0.15
    max_acceleration: float = 0.15
    max_jerk: float = 0.5
    max_joint_step: float = 0.08
    position_tolerance: float = 0.0005
    rotation_tolerance: float = 0.002
    singularity_floor: float = 0.02
    characteristic_length: float = 0.3
    optimize_timing: bool = False
    time_weight: float = 1.0

    def validate(self):
        for name, value in vars(self).items():
            if name=="optimize_timing":
                if not isinstance(value,bool):raise ValueError("optimize_timing must be boolean")
                continue
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if not isinstance(self.knots, int) or not 25 <= self.knots <= 10001:
            raise ValueError("knots must be an integer in [25, 10001]")
        if self.duration / self.sample_period > 200000:
            raise ValueError("Too many output samples")


def load_rs_model(urdf=RS_URDF):
    full = pin.buildModelFromUrdf(str(urdf))
    lock = [i for i, name in enumerate(full.names) if i and name not in JOINT_NAMES]
    model = pin.buildReducedModel(full, lock, pin.neutral(full))
    if model.nq != 6 or model.nv != 6 or list(model.names)[1:] != JOINT_NAMES:
        raise ValueError("Expected the B601-RS six revolute arm joints")
    if not model.existFrame("xyz_tcp"):
        raise ValueError("Missing xyz_tcp frame")
    return model


def _configuration(model, q):
    q = np.asarray(q, dtype=float)
    if q.shape != (6,) or not np.all(np.isfinite(q)):
        raise ValueError("q_start must contain six finite angles in radians")
    if np.any(q < model.lowerPositionLimit) or np.any(q > model.upperPositionLimit):
        raise ValueError("q_start violates URDF joint limits")
    return q.copy()


def _time_law(tau):
    u = 10*tau**3 - 15*tau**4 + 6*tau**5
    du = 30*tau**2 - 60*tau**3 + 30*tau**4
    ddu = 60*tau - 180*tau**2 + 120*tau**3
    dddu = 60 - 360*tau + 360*tau**2
    return u, du, ddu, dddu


def _ramp_time_law(tau, fraction):
    """Monotone phase with quintic velocity ramps and a constant-speed middle."""
    tau=np.asarray(tau,float)
    if not .04<=fraction<=.5:raise ValueError("phase ramp fraction outside bounds")
    speed=1/(1-fraction)
    u=speed*(tau-.5*fraction)
    du=np.full_like(tau,speed);ddu=np.zeros_like(tau);dddu=np.zeros_like(tau)
    for mask,reverse in ((tau<fraction,False),(tau>1-fraction,True)):
        x=((1-tau[mask]) if reverse else tau[mask])/fraction
        integral=2.5*x**4-3*x**5+x**6
        v,a,j,_=_time_law(x)
        u[mask]=1-speed*fraction*integral if reverse else speed*fraction*integral
        du[mask]=speed*v
        ddu[mask]=(-1 if reverse else 1)*speed*a/fraction
        dddu[mask]=speed*j/fraction**2
    return u,du,ddu,dddu


def _path_time_warp(spline, blend):
    """Monotone local timing from smoothed joint-path arc length.

    Only the path parameter changes; the Cartesian/geometric path is unchanged.
    This is a bounded timing-family search, not a global time-optimal solver.
    """
    u = np.linspace(0., 1., 1601)
    tangent = spline(u, 1)
    magnitude = np.linalg.norm(tangent, axis=1)
    floor = max(1e-9, .08*float(np.max(magnitude)))
    density = np.sqrt(magnitude**2+floor**2)
    density /= np.trapz(density, u)
    clock = cumulative_trapezoid((1-blend)+blend*density, u, initial=0.)
    clock /= clock[-1]
    warp = CubicSpline(clock, u)
    # Check derivative minima inside every cubic interval, not only knots.
    a, b, c, _ = warp.c
    h = np.diff(clock)
    critical = np.divide(-b, 3*a, out=np.zeros_like(a), where=np.abs(a)>1e-18)
    critical = np.clip(critical, 0., h)
    if min(np.min(c), np.min(3*a*h*h+2*b*h+c),
           np.min(3*a*critical**2+2*b*critical+c)) <= 0:
        raise ValueError("local timing map is not monotone")
    return warp


def _evaluate(spline, tau, ramp=None, warp=None):
    u, du, ddu, dddu = _time_law(tau) if ramp is None else _ramp_time_law(tau,ramp)
    u = np.clip(u, 0, 1)
    if warp is not None:
        w1, w2, w3 = warp(u, 1), warp(u, 2), warp(u, 3)
        u, du, ddu, dddu = (np.clip(warp(u), 0., 1.), w1*du,
            w2*du**2+w1*ddu, w3*du**3+3*w2*du*ddu+w1*dddu)
    first, second = spline(u, 1), spline(u, 2)
    q = spline(u)
    v = first * du[:, None]
    a = second * du[:, None]**2 + first * ddu[:, None]
    j = (spline(u, 3)*du[:, None]**3
         + 3*second*du[:, None]*ddu[:, None] + first*dddu[:, None])
    return q, v, a, j


def plan_ellipse(model, q_start, options=None):
    """Return sampled trajectory and diagnostics; raise on any failed check.

    The ellipse begins at FK(q_start); its centre is radius_x toward -base X.
    Rotation remains FK(q_start). No initial move from an unknown robot state
    is implied. A real robot must already be at q_start before replay.
    """
    opt = options or EllipseOptions()
    opt.validate()
    q_start = _configuration(model, q_start)
    data = model.createData()
    frame = model.getFrameId("xyz_tcp")
    pin.framesForwardKinematics(model, data, q_start)
    initial = data.oMf[frame].copy()
    center = initial.translation.copy()
    center[0] -= opt.radius_x

    def target(u):
        theta = 2*np.pi*u
        return pin.SE3(initial.rotation, center + np.array([
            opt.radius_x*np.cos(theta), 0., opt.radius_z*np.sin(theta)]))

    plan = plan_closed_pose_path(model, q_start, target, opt)
    plan["center"] = center
    return plan


def plan_closed_pose_path(model, q_start, target, options=None):
    """Plan a closed callable SE(3) path with the same checks as the ellipse.

    target(u) must return an independent pin.SE3 in base_link for u in [0, 1].
    Both endpoints must coincide with FK(q_start). No hardware is accessed.
    """
    opt = options or EllipseOptions()
    opt.validate()
    q_start = _configuration(model, q_start)
    data = model.createData()
    frame = model.getFrameId("xyz_tcp")
    pin.framesForwardKinematics(model, data, q_start)
    initial = data.oMf[frame].copy()
    for u in (0., 1.):
        pose = target(u)
        if (np.linalg.norm(pose.translation-initial.translation) > 1e-7
                or np.linalg.norm(pin.log3(initial.rotation.T@pose.rotation)) > 1e-7):
            raise ValueError("Closed path endpoints must match FK(q_start)")
    qs = [q_start]
    us = np.linspace(0., 1., opt.knots)
    ik = IKParams(max_iter=250, tolerance=1e-7)
    for index, u in enumerate(us[1:], 1):
        result = solve_ik(model, data, frame, target(u), qs[-1], ik)
        if not result.success:
            raise PathIKError(model, data, frame, target(u), result, index, opt.knots, u)
        q = _configuration(model, result.q)
        if np.max(np.abs(q-qs[-1])) > opt.max_joint_step:
            raise ValueError(f"IK branch jump at knot {index}; shrink path or increase knots")
        qs.append(q)
    qs = np.array(qs)
    if np.max(np.abs(qs[-1]-q_start)) > 0.001:
        raise ValueError("Closed Cartesian loop did not return to the starting joint branch")
    qs[-1] = q_start
    spline = CubicSpline(us, qs, bc_type="periodic")

    # Inspect the interpolated curve, not only IK knots. Scale linear and angular
    # Jacobian rows consistently before comparing singular values.
    dense_u = np.linspace(0, 1, max(2401, opt.knots*10))
    dense_q = spline(dense_u)
    if (np.any(dense_q < model.lowerPositionLimit-1e-10)
            or np.any(dense_q > model.upperPositionLimit+1e-10)):
        raise ValueError("Interpolated trajectory exceeds joint limits")
    max_pos, max_rot, min_sigma = 0., 0., float("inf")
    for u, q in zip(dense_u, dense_q):
        pin.framesForwardKinematics(model, data, q)
        actual, desired = data.oMf[frame], target(u)
        max_pos = max(max_pos, float(np.linalg.norm(actual.translation-desired.translation)))
        max_rot = max(max_rot, float(np.linalg.norm(pin.log3(desired.rotation.T@actual.rotation))))
        jac = pin.computeFrameJacobian(model, data, q, frame, pin.LOCAL).copy()
        jac[:3] /= opt.characteristic_length
        min_sigma = min(min_sigma, float(np.linalg.svd(jac, compute_uv=False)[-1]))
    if max_pos > opt.position_tolerance or max_rot > opt.rotation_tolerance:
        raise ValueError(f"Interpolated Cartesian error too large: {max_pos} m, {max_rot} rad")
    if min_sigma < opt.singularity_floor:
        raise ValueError(f"Path too close to singularity: scaled sigma_min={min_sigma:.6g}")

    # Derivatives are with respect to normalized time. Each candidate first
    # redistributes time along the same path, then stretches its duration to
    # satisfy the joint derivative bounds without changing inter-axis geometry.
    dense_tau = np.linspace(0, 1, max(10001, opt.knots*40))
    reference_time = None
    def candidate(ramp, warp=None):
        _,v,a,j=_evaluate(spline,dense_tau,ramp,warp)
        limits = dict(minimum=opt.duration,
                    velocity=float(1.05*np.max(np.abs(v))/opt.max_velocity),
                    acceleration=float(1.05*np.sqrt(np.max(np.abs(a))/opt.max_acceleration)),
                    jerk=float(1.05*np.cbrt(np.max(np.abs(j))/opt.max_jerk)))
        minimum = max(limits.values())
        # J = w_T*T/T_ref + w_J*mean((jerk/j_max)^2), w_J=0.02.
        # For a fixed timing shape jerk scales as 1/T^3, so the optimal
        # unconstrained T has a closed form; hard bounds remain mandatory.
        effort = float(np.mean((j/opt.max_jerk)**2))
        normalization = minimum if reference_time is None else reference_time
        duration = max(minimum, (6*.02*effort*normalization/opt.time_weight)**(1/7))
        objective = opt.time_weight*duration/normalization+.02*effort/duration**6
        return dict(bounds=limits,duration=duration,objective=objective,
                    normalized_jerk_energy=effort/duration**6,ramp=ramp,warp=warp,blend=0.)
    # A fixed normalization makes objectives comparable across timing shapes.
    ramp=None
    initial = candidate(None)
    baseline_duration=max(initial["bounds"].values())
    reference_time = baseline_duration
    best = candidate(None)
    uniform_best_duration = best["duration"]
    if opt.optimize_timing:
        # Uniform and local schedules compete under the same time/jerk objective.
        for blend in (0., .15, .3, .45, .6, .75, .9):
            warp = None if blend == 0 else _path_time_warp(spline, blend)
            search=minimize_scalar(lambda r:candidate(r,warp)["objective"],bounds=(.04,.5),
                                   method="bounded",options={"xatol":.001,"maxiter":25})
            ramps=[.04,.5]
            if search.success and np.isfinite(search.x):ramps.append(float(search.x))
            for value in ramps:
                trial = candidate(value,warp)
                trial["blend"] = blend
                if blend == 0:
                    uniform_best_duration = min(uniform_best_duration, trial["duration"])
                if trial["objective"] < best["objective"]:
                    best = trial
    ramp, warp = best["ramp"], best["warp"]
    time_bounds = best["bounds"]
    _,v,a,j=_evaluate(spline,dense_tau,ramp,warp)
    duration = best["duration"]
    count = int(np.ceil(duration/opt.sample_period))+1
    if count > 200001:
        raise ValueError("Retimed trajectory exceeds 200001 samples")
    t = np.linspace(0, duration, count)
    q, velocity, acceleration, jerk = _evaluate(spline, t/duration,ramp,warp)
    velocity /= duration
    acceleration /= duration**2
    jerk /= duration**3
    if (np.max(np.abs(velocity)) > opt.max_velocity
            or np.max(np.abs(acceleration)) > opt.max_acceleration
            or np.max(np.abs(jerk)) > opt.max_jerk):
        raise ValueError("Output samples exceed motion limits")
    xyz, rotations, links = [], [], []
    for configuration in q:
        pin.framesForwardKinematics(model, data, configuration)
        xyz.append(data.oMf[frame].translation.copy())
        rotations.append(data.oMf[frame].rotation.copy())
        links.append(np.array([np.zeros(3)] + [
            data.oMi[i].translation.copy() for i in range(1, model.njoints)
        ] + [data.oMf[frame].translation.copy()]))
    return dict(time=t, positions=q, velocities=velocity, accelerations=acceleration,
                xyz=np.array(xyz), rotations=np.array(rotations), links=np.array(links),
                diagnostics=dict(
                    time_bounds_s=time_bounds,
                    phase_law="quintic_position" if ramp is None else "quintic_velocity_ramps",
                    ramp_fraction=ramp,
                    local_time_blend=best["blend"],
                    timing_objective=best["objective"],
                    time_weight=opt.time_weight,
                    jerk_weight=.02,
                    normalized_jerk_energy=best["normalized_jerk_energy"],
                    uniform_schedule_duration_s=uniform_best_duration,
                    unoptimized_duration_s=baseline_duration,
                    limiting_constraint=max(time_bounds,key=time_bounds.get),
                    duration_s=float(duration), samples=count,
                    max_position_error_m=max_pos, max_orientation_error_rad=max_rot,
                    min_scaled_singular_value=min_sigma,
                    max_velocity_rad_s=float(max(np.max(np.abs(v))/duration,
                                                 np.max(np.abs(velocity)))),
                    max_acceleration_rad_s2=float(max(np.max(np.abs(a))/duration**2,
                                                      np.max(np.abs(acceleration)))),
                    max_jerk_rad_s3=float(max(np.max(np.abs(j))/duration**3,
                                              np.max(np.abs(jerk)))),
                    joint_closure_error_rad=float(np.max(np.abs(q[-1]-q[0]))),
                    validation="dense sampled kinematics; not continuous collision validation",
                    collision_checked=False, hardware_executed=False))
