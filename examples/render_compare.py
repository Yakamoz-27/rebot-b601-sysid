"""Side-by-side MuJoCo animation: start parameters (left) vs tuned parameters (right) on the same
rounded rectangle with speeds 15 -> 40 -> 80 -> 120 mm/s. The planned path is drawn in gray, the
measured tool path (from the simulated 16-bit encoders) in color with its deviation magnified 20x.

  MUJOCO_GL=egl python examples/render_compare.py      # writes media/sim_compare.gif (~1 min)
"""
from __future__ import annotations

import os
import sys

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "sim"))
import scenarios as S  # noqa: E402
from model import Nominal, joint_ids, make_xml  # noqa: E402
from plant import MitArmSim  # noqa: E402
from rebot_sysid import load_params, metrics  # noqa: E402

K = 20.0                      # deviation magnification
Y_OFF = 0.30                  # arms stand at y = -/+ Y_OFF
W, H, FPS, SPEEDUP = 800, 450, 10, 2.5
COL = {"start": (0.957, 0.447, 0.188, 1.0), "tuned": (0.145, 0.490, 0.878, 1.0)}


def font(size):
    for f in ("DejaVuSans.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default()


def main():
    nom = Nominal()
    sim = MitArmSim(seed=1)
    traj = S.speed_rect(nom)
    runs = {}
    for name, pset in (("start", "b601_rs_start"), ("tuned", "b601_rs_params")):
        log = sim.run(traj, load_params(pset))
        pr = nom.tcp_many(log["q_ref"])
        pa = nom.tcp_many(log["q_meas"])
        s = metrics.series(log["t"], pr * 1000, pa * 1000)
        near = pa - s["e_c"] / 1000
        runs[name] = dict(log=log, s=s, planned=pr, shown=near + K * s["e_c"] / 1000, dev=np.linalg.norm(s["e_c"], axis=1))

    xml = make_xml(arms=[{"prefix": "a", "pos": (0, -Y_OFF, 0)}, {"prefix": "b", "pos": (0, Y_OFF, 0)}], plain=True)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    ia, ib = joint_ids(m, "a"), joint_ids(m, "b")
    r = mujoco.Renderer(m, H, W, max_geom=20000)
    cam = mujoco.MjvCamera()
    centre = runs["start"]["planned"].mean(0)
    cam.lookat[:] = [centre[0] - 0.02, 0.0, centre[2] - 0.06]
    cam.distance, cam.azimuth, cam.elevation = 0.78, 180.0, -58.0
    f_big, f_small = font(19), font(14)

    def add_line(scn, p0, p1, rgba, width):
        if scn.ngeom >= scn.maxgeom:
            return
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), np.array(rgba, np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, p0, p1)
        scn.ngeom += 1

    t_log = runs["start"]["log"]["t"]
    q_true = {k: v["log"]["q_true_1khz"] for k, v in runs.items()}
    T_end = t_log[-1]
    frames = []
    for tau in np.arange(0.0, T_end, SPEEDUP / FPS):
        i1k = min(int(tau * 1000), len(q_true["start"]) - 1)
        d.qpos[ia] = q_true["start"][i1k]
        d.qpos[ib] = q_true["tuned"][i1k]
        mujoco.mj_forward(m, d)
        r.update_scene(d, cam)
        scn = r.scene
        n = int(np.searchsorted(t_log, tau))
        for name, yo in (("start", -Y_OFF), ("tuned", Y_OFF)):
            R = runs[name]
            off = np.array([0, yo, 0])
            P = R["planned"][::4] + off
            for a, b in zip(P[:-1], P[1:]):
                add_line(scn, a, b, (0.25, 0.25, 0.25, 0.8), 0.0010)
            Sx = R["shown"][: max(n, 2):2] + off
            for a, b in zip(Sx[:-1], Sx[1:]):
                add_line(scn, a, b, COL[name], 0.0026)
        img = Image.fromarray(r.render())
        dr = ImageDraw.Draw(img)
        dr.rectangle((0, 0, W, 44), fill=(255, 255, 255))
        dr.rectangle((0, H - 58, W, H), fill=(255, 255, 255))
        sp = runs["start"]["s"]["speed"][min(n, len(t_log) - 1)]
        dr.text((18, 12), f"planned speed {sp:5.0f} mm/s     t = {tau:4.1f} s", fill=(25, 25, 25), font=f_big)
        for name, x in (("start", 24), ("tuned", W // 2 + 24)):
            dev = runs[name]["dev"][: max(n, 1)]
            rms = float(np.sqrt(np.mean(dev ** 2)))
            label = "start parameters" if name == "start" else "tuned parameters"
            col = tuple(int(255 * c) for c in COL[name][:3])
            dr.text((x, H - 50), label, fill=col, font=f_big)
            dr.text((x, H - 26), f"path deviation RMS so far {rms:.2f} mm (drawn x{K:.0f})", fill=(60, 60, 60), font=f_small)
        frames.append(np.asarray(img))
    out = os.path.join(ROOT, "media", "sim_compare.gif")
    # one shared palette from a few frames plus swatches of the label / trace colours
    swatch = np.zeros((40, W, 3), np.uint8)
    for k, c in enumerate(COL.values()):
        swatch[:, k * 60:(k + 1) * 60] = [int(255 * x) for x in c[:3]]
    ref = Image.fromarray(np.vstack([frames[len(frames) // 3], frames[-1], swatch])).quantize(
        colors=128, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)
    pal = [Image.fromarray(f).quantize(palette=ref, dither=Image.Dither.NONE) for f in frames]
    pal[0].save(out, save_all=True, append_images=pal[1:], duration=int(1000 / FPS), loop=0, optimize=True)
    print(f"{len(frames)} frames -> {out} ({os.path.getsize(out) / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
