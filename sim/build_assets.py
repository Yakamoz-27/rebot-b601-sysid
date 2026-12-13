"""Build the MuJoCo assets shipped in sim/assets from Seeed's reBot-DevArm RS URDF.

You only need this to regenerate the assets. It reads the URDF and meshes of
https://github.com/Seeed-Projects/reBot-DevArm (Rebot_Arm_description/RS, CERN-OHL-W-2.0),
decimates the visual meshes and writes

  sim/assets/b601_rs_desc.json   kinematic tree, inertials, visual geoms (read by sim/model.py)
  sim/assets/meshes/*.stl        decimated visual meshes

Needs: numpy, trimesh, fast_simplification.

  python sim/build_assets.py --devarm /path/to/reBot-DevArm
"""
import argparse
import json
import os
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def floats(text, n=3):
    vals = [float(x) for x in (text or "").split()]
    return vals if vals else [0.0] * n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--devarm", required=True, help="path to a clone of Seeed-Projects/reBot-DevArm")
    ap.add_argument("--keep", type=float, default=0.08, help="fraction of faces kept per mesh")
    args = ap.parse_args()

    import trimesh
    import fast_simplification

    desc_dir = os.path.join(args.devarm, "Rebot_Arm_description", "RS")
    urdf = os.path.join(desc_dir, "urdf", "ReBot_Arm_RS.urdf")
    root = ET.parse(urdf).getroot()
    colors = {}
    for mat in root.iter("material"):
        c = mat.find("color")
        if mat.get("name") and c is not None:
            colors[mat.get("name")] = [float(x) for x in c.get("rgba").split()]

    out_mesh = os.path.join(HERE, "assets", "meshes")
    os.makedirs(out_mesh, exist_ok=True)
    links = {}
    for link in root.findall("link"):
        name = link.get("name")
        inert = link.find("inertial")
        entry = {"visuals": []}
        if inert is not None:
            i = inert.find("inertia")
            entry["mass"] = float(inert.find("mass").get("value"))
            entry["com"] = floats(inert.find("origin").get("xyz"))
            entry["inertia"] = [float(i.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
        for vis in link.findall("visual"):
            mesh = vis.find("geometry/mesh")
            if mesh is None:
                continue
            src = os.path.normpath(os.path.join(os.path.dirname(urdf), mesh.get("filename")))
            base = os.path.splitext(os.path.basename(src))[0].lower() + ".stl"
            dst = os.path.join(out_mesh, base)
            if not os.path.exists(dst):
                m = trimesh.load(src)
                target = max(300, int(len(m.faces) * args.keep))
                if len(m.faces) > target:
                    v, f = fast_simplification.simplify(m.vertices, m.faces, 1.0 - target / len(m.faces))
                    m = trimesh.Trimesh(v, f)
                m.export(dst)
            mat = vis.find("material")
            rgba = None
            if mat is not None:
                c = mat.find("color")
                rgba = [float(x) for x in c.get("rgba").split()] if c is not None else colors.get(mat.get("name"))
            o = vis.find("origin")
            entry["visuals"].append({
                "mesh": base,
                "pos": floats(o.get("xyz")) if o is not None else [0, 0, 0],
                "rpy": floats(o.get("rpy")) if o is not None else [0, 0, 0],
                "rgba": rgba or [0.7, 0.7, 0.7, 1.0],
            })
        links[name] = entry

    joints = []
    for j in root.findall("joint"):
        o = j.find("origin")
        a = j.find("axis")
        lim = j.find("limit")
        joints.append({
            "name": j.get("name"),
            "type": j.get("type"),
            "parent": j.find("parent").get("link"),
            "child": j.find("child").get("link"),
            "pos": floats(o.get("xyz")),
            "rpy": floats(o.get("rpy")),
            "axis": floats(a.get("xyz")) if a is not None else [0, 0, 1],
            "range": [float(lim.get("lower")), float(lim.get("upper"))] if lim is not None else None,
        })
    desc = {
        "source": "Seeed-Projects/reBot-DevArm Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf (CERN-OHL-W-2.0)",
        "links": links,
        "joints": joints,
    }
    with open(os.path.join(HERE, "assets", "b601_rs_desc.json"), "w") as f:
        json.dump(desc, f, indent=1)
    size = sum(os.path.getsize(os.path.join(out_mesh, x)) for x in os.listdir(out_mesh))
    print(f"wrote {len(links)} links, {len(joints)} joints, meshes {size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
