"""Demo trajectories. Each returns dict(t, q, v, a, label) at 1 kHz."""
from __future__ import annotations

import numpy as np

import trajectories as T


def low_speed_line(nom):
    """Tool 34 deg down, straight line along base X, 40 mm out and back at 5 and 10 mm/s."""
    b = T.Builder(nom, q_start=T.DEMO_Q)
    b.hold(0.5)
    for v in (0.005, 0.010):
        for sgn in (1, -1):
            sp, dur = T.stop_to_stop(0.04, v)
            b.follow(T.line([0, 0, 0], [sgn * 0.04, 0, 0]), sp, dur, f"x {v * 1000:.0f} mm/s")
            b.hold(0.4)
    return b.result()


def j6_slow_roll(nom, speed=0.03, angle=0.35):
    """Only J6 turns (tool roll) at 0.03 rad/s, out and back; the tool point stays put."""
    b = T.Builder(nom, q_start=T.DEMO_Q)
    q0 = b.q.copy()
    dt = b.dt
    Q = [q0] * 500
    for sgn in (1, -1):
        sp, dur = T.stop_to_stop(angle, speed, a_max=0.2)
        t = np.arange(1, int(np.ceil(dur / dt)) + 1) * dt
        s = np.cumsum(sp(t)) * dt
        start = Q[-1][5]
        for si in s:
            q = q0.copy()
            q[5] = start + sgn * si
            Q.append(q)
        Q += [Q[-1]] * 400
    Q = np.asarray(Q)
    V = np.gradient(Q, dt, axis=0)
    return dict(t=np.arange(len(Q)) * dt, q=Q, v=V, a=np.gradient(V, dt, axis=0), label=np.array(["j6"] * len(Q)))


def speed_rect(nom, levels=((0.015, 8.0), (0.040, 6.0), (0.080, 5.0), (0.120, 5.0))):
    """Rounded rectangle 140 x 90 mm (corner radius 30 mm) in the horizontal plane, tool 34 deg
    down; the speed steps smoothly 15 -> 40 -> 80 -> 120 mm/s without stopping."""
    b = T.Builder(nom, q_start=T.DEMO_Q)
    b.hold(0.5)
    path = T.rounded_rect(np.zeros(3), 0.14, 0.09, 0.03)
    sp, dur = T.levels(levels)
    b.follow(path, sp, dur, "rect")
    b.hold(0.5)
    return b.result()


def fast_lines(nom, v=0.25, L=0.12):
    """Straight lines along base Y at 250 mm/s, out and back twice."""
    b = T.Builder(nom, q_start=T.DEMO_Q)
    b.hold(0.5)
    for _ in range(2):
        for sgn in (1, -1):
            sp, dur = T.stop_to_stop(L, v, a_max=1.5)
            b.follow(T.line([0, 0, 0], [0, sgn * L, 0]), sp, dur, "y fast")
            b.hold(0.3)
    return b.result()


def mixed(nom):
    """Low-speed line, speed rectangle and fast lines in one plan (for the per-speed-band table),
    joined by smooth joint-space moves. label[i] names the part each sample belongs to."""
    parts = [(low_speed_line(nom), "line"), (speed_rect(nom), "rect"), (fast_lines(nom), "fast")]
    qs, labels = [parts[0][0]["q"]], [np.array([parts[0][1]] * len(parts[0][0]["q"]))]
    for (a, _), (b, name) in zip(parts[:-1], parts[1:]):
        qa, qb = a["q"][-1], b["q"][0]
        s = T.smoothstep5(np.linspace(0, 1, 1500))[:, None]
        qs += [qa + (qb - qa) * s, b["q"]]
        labels += [np.array(["join"] * 1500), np.array([name] * len(b["q"]))]
    q = np.vstack(qs)
    dt = 0.001
    v = np.gradient(q, dt, axis=0)
    return dict(t=np.arange(len(q)) * dt, q=q, v=v, a=np.gradient(v, dt, axis=0), label=np.concatenate(labels))


BANDS_MM_S = ((5, 15, 0.20), (15, 40, 0.30), (40, 80, 0.25), (80, 150, 0.20), (150, 220, 0.05))


def random_plan(nom, seed, n_parts=5):
    """Random plan near the demo pose: out-and-back lines in random directions and rounded loops
    of random size, with speeds drawn from BANDS_MM_S (several speed levels per loop)."""
    rng = np.random.default_rng(seed)

    def speed():
        p = np.array([b[2] for b in BANDS_MM_S])
        lo, hi, _ = BANDS_MM_S[rng.choice(len(BANDS_MM_S), p=p / p.sum())]
        return rng.uniform(lo, hi) / 1000.0

    b = T.Builder(nom, q_start=T.DEMO_Q)
    b.hold(0.5)
    for _ in range(n_parts):
        if rng.random() < 0.45:
            a = rng.uniform(0, 2 * np.pi)
            d = np.array([np.cos(a), np.sin(a), rng.uniform(-0.4, 0.4)])
            d /= np.linalg.norm(d)
            L = rng.uniform(0.04, 0.10)
            v = speed()
            for sgn in (1, -1):
                sp, dur = T.stop_to_stop(L, v, a_max=1.0)
                b.follow(T.line([0, 0, 0], sgn * L * d), sp, dur, "line")
                b.hold(0.2)
        else:
            w, h = rng.uniform(0.05, 0.12), rng.uniform(0.04, 0.09)
            r = rng.uniform(0.015, min(w, h) / 2)
            loop = T.rounded_rect(np.zeros(3), w, h, r, normal_rot=T.rot_z(rng.uniform(0, np.pi)))
            levels = []
            for _k in range(rng.integers(1, 4)):
                v = speed()
                v = min(v, np.sqrt(0.5 * r))                 # centripetal acceleration <= 0.5 m/s^2
                levels.append((v, rng.uniform(1.0, 3.0)))
            sp, dur = T.levels(levels)
            b.follow(loop, sp, dur, "loop")
        b.hold(0.2)
    return b.result()


def held_out(nom):
    """A trajectory never used for identification: other shape, other speeds, other direction."""
    b = T.Builder(nom, q_start=T.DEMO_Q)
    b.hold(0.5)
    sp, dur = T.levels(((0.010, 6.0), (0.060, 5.0), (0.150, 4.0)))
    b.follow(T.rounded_rect(np.zeros(3), 0.10, 0.10, 0.04), sp, dur, "loop")
    b.hold(0.5)
    for sgn in (1, -1):
        sp, dur = T.stop_to_stop(0.08, 0.2, a_max=1.5)
        b.follow(T.line([0, 0, 0], [sgn * 0.08, 0, 0]), sp, dur, "x fast")
        b.hold(0.3)
    return b.result()
