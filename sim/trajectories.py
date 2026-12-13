"""Tool-path trajectories for the demos: Cartesian paths with smooth speed profiles, turned into
joint references q, v, a at 1 kHz by a continuous damped least-squares IK (each sample starts from
the previous solution, so the IK never jumps to another branch)."""
from __future__ import annotations

import numpy as np

READY_Q = np.array([0.0, 1.2066, 1.106, 0.1006, 0.0, 0.0])   # project ready pose (J2 69.1, J3 63.4, J4 5.8 deg)
DEMO_Q = np.array([0.0, 1.35, 1.45, -0.7, 0.0, 0.0])          # demo start: tool 34 deg down, tool point x 0.43 z 0.31 m


def smoothstep5(x):
    x = np.clip(x, 0.0, 1.0)
    return x ** 3 * (10 - 15 * x + 6 * x * x)


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class Path:
    """Arc-length parametrised polyline (dense samples), optional closed loop."""

    def __init__(self, pts, closed=False):
        pts = np.asarray(pts, float)
        if closed:
            pts = np.vstack([pts, pts[:1]])
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        self.s = np.r_[0.0, np.cumsum(seg)]
        self.pts, self.L, self.closed = pts, float(self.s[-1]), closed

    def __call__(self, s):
        s = np.mod(s, self.L) if self.closed else np.clip(s, 0.0, self.L)
        return np.stack([np.interp(s, self.s, self.pts[:, i]) for i in range(3)], -1)


def line(p0, p1, n=2000):
    return Path(np.linspace(p0, p1, n))


def rounded_rect(center, w, h, r, normal_rot=np.eye(3), n=4000):
    """Rounded rectangle in the plane spanned by normal_rot's x / y columns."""
    hw, hh = w / 2 - r, h / 2 - r
    pts = []
    for cx, cy, a0 in ((hw, -hh, -np.pi / 2), (hw, hh, 0.0), (-hw, hh, np.pi / 2), (-hw, -hh, np.pi)):
        for a in np.linspace(a0, a0 + np.pi / 2, 60):
            pts.append([cx + r * np.cos(a), cy + r * np.sin(a)])
    pts = np.asarray(pts)
    # resample uniformly
    seg = np.linalg.norm(np.diff(np.vstack([pts, pts[:1]]), axis=0), axis=1)
    s = np.r_[0, np.cumsum(seg)]
    loop = np.vstack([pts, pts[:1]])
    su = np.linspace(0, s[-1], n, endpoint=False)
    xy = np.stack([np.interp(su, s, loop[:, 0]), np.interp(su, s, loop[:, 1])], 1)
    p3 = center + xy[:, :1] * normal_rot[:, 0] + xy[:, 1:] * normal_rot[:, 1]
    return Path(p3, closed=True)


def stop_to_stop(L, v, a_max=0.5):
    """Speed profile from rest to rest over length L (m) with cruise speed v (m/s); quintic ramps.
    Returns a function t -> speed and the duration."""
    tr = max(0.25, 1.875 * v / a_max)                 # quintic: peak acc = 1.875 v / tr
    if v * tr > L:                                    # too short for this speed: lower the speed
        v = L / tr
    tc = (L - v * tr) / v
    T = 2 * tr + tc

    def speed(t):
        return v * (smoothstep5(t / tr) - smoothstep5((t - tr - tc) / tr))
    return speed, T


def levels(knots, a_max=0.5):
    """Speed profile through levels [(v, hold_s), ...], starting and ending at rest; quintic ramps."""
    pieces, t, v_prev = [], 0.0, 0.0
    for v, hold in list(knots) + [(0.0, 0.0)]:
        tr = max(0.25, 1.875 * abs(v - v_prev) / a_max)
        pieces.append((t, tr, v_prev, v))
        t += tr + hold
        v_prev = v
    T = t

    def speed(tt):
        out = np.zeros_like(np.asarray(tt, float))
        for t0, tr, va, vb in pieces:
            m = tt >= t0
            out = np.where(m, va + (vb - va) * smoothstep5((tt - t0) / tr), out)
        return out
    return speed, T


class Builder:
    """Concatenate segments into one joint trajectory at dt (default 1 kHz)."""

    def __init__(self, nominal, q_start=READY_Q, R=None, dt=0.001):
        self.nom, self.dt = nominal, dt
        self.q = np.array(q_start, float)
        p, R0 = nominal.tcp(self.q)
        self.R = R0 if R is None else R
        # turn the tool from the start orientation to R in small steps (stays on the same IK branch)
        rv = _rotvec(self.R @ R0.T)
        for s in np.linspace(0.0, 1.0, 101)[1:]:
            self.q = self.ik(p, _expm(rv * s) @ R0, self.q, iters=20)
        self.q = self.ik(p, self.R, self.q, iters=100)
        self.p = nominal.tcp(self.q)[0]
        self.Q, self.labels = [], []

    def ik(self, p, R, q, iters=6, damp=1e-6):
        for _ in range(iters):
            pc, Rc = self.nom.tcp(q)
            ep = p - pc
            er = 0.5 * sum(np.cross(Rc[:, i], R[:, i]) for i in range(3))
            if np.linalg.norm(ep) < 1e-10 and np.linalg.norm(er) < 1e-10:
                break
            jp, jr = self.nom.jac(q)
            J = np.vstack([jp, jr])
            q = q + J.T @ np.linalg.solve(J @ J.T + damp * np.eye(6), np.r_[ep, er])
        return q

    def hold(self, seconds, label="hold"):
        n = int(round(seconds / self.dt))
        self.Q += [self.q.copy()] * n
        self.labels += [label] * n

    def follow(self, path, speed, T, label, s0=0.0):
        """Move along path (relative to its start, translated to the current tool point)."""
        n = int(np.ceil(T / self.dt))
        t = np.arange(1, n + 1) * self.dt
        s = s0 + np.cumsum(speed(t)) * self.dt
        offset = self.p - path(s0)
        for si in s:
            self.q = self.ik(path(si) + offset, self.R, self.q)
            self.Q.append(self.q.copy())
            self.labels.append(label)
        self.p = self.nom.tcp(self.q)[0]

    def result(self):
        Q = np.asarray(self.Q)
        t = np.arange(len(Q)) * self.dt
        V = np.gradient(Q, self.dt, axis=0)
        A = np.gradient(V, self.dt, axis=0)
        return dict(t=t, q=Q, v=V, a=A, label=np.asarray(self.labels))


def _rotvec(R):
    a = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    if a < 1e-12:
        return np.zeros(3)
    return a / (2 * np.sin(a)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def _expm(w):
    a = np.linalg.norm(w)
    if a < 1e-12:
        return np.eye(3)
    k = w / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def tilted_R(nominal, q=READY_Q, pitch_deg=40.0):
    """Tool orientation of the ready pose, tilted down by pitch_deg about the base y axis."""
    return rot_y(np.radians(pitch_deg)) @ nominal.tcp(q)[1]
