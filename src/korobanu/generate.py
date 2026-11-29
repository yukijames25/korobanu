"""Spec -> MJCF (+ the tray STL it references).

The tray is written as a real, watertight, non-convex STL mesh (an open-top
box), the way it would come out of a CAD tool. That keeps the mesh-related
pitfalls (units, inertia mode) realistic.
"""
from __future__ import annotations

import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from . import analytic

KP_ARM = 300.0          # arm position-servo stiffness, N m / rad
ARMATURE_ARM = 0.01     # reflected gearbox inertia, kg m^2
KV_WHEEL = 2.0          # wheel velocity-servo gain, N m s / rad
SOLREF = "0.004 1"


def tray_triangles(L, W, H, wall, floor) -> np.ndarray:
    """Open-top tray centred on its outer box centre; (n, 3, 3) outward-facing triangles."""
    a, b, c = L / 2, W / 2, H / 2
    ai, bi = a - wall, b - wall
    zf = -c + floor
    sq = [(-1, -1), (1, -1), (1, 1), (-1, 1)]           # CCW seen from +z
    ob = [(sx * a, sy * b, -c) for sx, sy in sq]
    ot = [(sx * a, sy * b, c) for sx, sy in sq]
    it = [(sx * ai, sy * bi, c) for sx, sy in sq]
    ib = [(sx * ai, sy * bi, zf) for sx, sy in sq]
    quads = [(ob[0], ob[3], ob[2], ob[1]), (ib[0], ib[1], ib[2], ib[3])]
    for i in range(4):
        j = (i + 1) % 4
        quads.append((ob[i], ob[j], ot[j], ot[i]))      # outer wall
        quads.append((ot[i], ot[j], it[j], it[i]))      # top rim
        quads.append((it[i], it[j], ib[j], ib[i]))      # inner wall
    tris = []
    for p0, p1, p2, p3 in quads:
        tris.append((p0, p1, p2))
        tris.append((p0, p2, p3))
    return np.asarray(tris, dtype=float)


def write_stl(path: Path, tris: np.ndarray) -> None:
    with open(path, "wb") as f:
        f.write(b"korobanu tray".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for t in tris:
            n = np.cross(t[1] - t[0], t[2] - t[0])
            n = n / (np.linalg.norm(n) or 1.0)
            f.write(struct.pack("<12fH", *n, *t[0], *t[1], *t[2], 0))


def _f(*vals) -> str:
    return " ".join(f"{v:.6g}" for v in vals)


def build_mjcf(spec, stl_name="tray.stl") -> ET.Element:
    c, b, w, a, t = spec["chassis"], spec["battery"], spec["wheels"], spec["arm"], spec["tests"]
    mm = lambda v: np.asarray(v, dtype=float) / 1000
    L, W, H = mm(c["size_mm"])
    z0 = c["clearance_mm"] / 1000 + H / 2
    r = w["radius_mm"] / 1000

    root = ET.Element("mujoco", model=spec["name"])
    ET.SubElement(root, "compiler", angle="degree", autolimits="true")
    ET.SubElement(root, "option", timestep="0.001", integrator="implicitfast", cone="elliptic", impratio="10")
    d = ET.SubElement(root, "default")
    ET.SubElement(d, "geom", solref=SOLREF, friction=_f(t["floor_friction"], 0.005, 0.0001))
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "mesh", name="tray", file=stl_name, inertia="exact")

    wb = ET.SubElement(root, "worldbody")
    ET.SubElement(wb, "light", pos="0 0 3", dir="0 0 -1")
    ET.SubElement(wb, "geom", name="floor", type="plane", size="5 5 0.1")
    ch = ET.SubElement(wb, "body", name="chassis", pos=_f(0, 0, z0))
    ET.SubElement(ch, "freejoint", name="root")
    ET.SubElement(ch, "geom", name="tray", type="mesh", mesh="tray", mass=_f(c["mass_kg"]))
    bs, bp = mm(b["size_mm"]), mm(b["pos_mm"])
    ET.SubElement(ch, "geom", name="battery", type="box", size=_f(*(bs / 2)), pos=_f(*bp),
                  mass=_f(b["mass_kg"]))

    ax, wbase, tr = w["axle_x_mm"] / 1000, w["wheelbase_mm"] / 1000, w["track_mm"] / 1000
    wheels = (("wheel_fl", 1, 1), ("wheel_fr", 1, -1), ("wheel_rl", -1, 1), ("wheel_rr", -1, -1))
    for nm, sx, sy in wheels:
        wbody = ET.SubElement(ch, "body", name=nm, pos=_f(ax + sx * wbase / 2, sy * tr / 2, r - z0))
        ET.SubElement(wbody, "joint", name=nm, type="hinge", axis="0 1 0")
        ET.SubElement(wbody, "geom", name=nm, type="sphere", size=_f(r), mass=_f(w["mass_kg"]))

    mx, my = mm(a["mount_mm"])
    ph = a["post_height_mm"] / 1000
    L1, L2 = mm(a["links_mm"])
    lr, pr = a["link_radius_mm"] / 1000, a["payload_radius_mm"] / 1000
    post = ET.SubElement(ch, "body", name="arm_post", pos=_f(mx, my, H / 2))
    ET.SubElement(post, "geom", name="arm_post", type="box", size=_f(0.015, 0.015, ph / 2),
                  pos=_f(0, 0, ph / 2), mass=_f(a["post_mass_kg"]))
    l1 = ET.SubElement(post, "body", name="link1", pos=_f(0, 0, ph))
    ET.SubElement(l1, "joint", name="shoulder", type="hinge", axis="0 -1 0",
                  range=_f(*a["shoulder_range_deg"]), armature=_f(ARMATURE_ARM))
    ET.SubElement(l1, "geom", name="link1", type="capsule", fromto=_f(0, 0, 0, L1, 0, 0),
                  size=_f(lr), mass=_f(a["link_mass_kg"][0]))
    l2 = ET.SubElement(l1, "body", name="link2", pos=_f(L1, 0, 0))
    ET.SubElement(l2, "joint", name="elbow", type="hinge", axis="0 -1 0",
                  range=_f(*a["elbow_range_deg"]), armature=_f(ARMATURE_ARM))
    ET.SubElement(l2, "geom", name="link2", type="capsule", fromto=_f(0, 0, 0, L2, 0, 0),
                  size=_f(lr), mass=_f(a["link_mass_kg"][1]))
    ET.SubElement(l2, "geom", name="payload", type="sphere", size=_f(pr), pos=_f(L2, 0, 0),
                  mass=_f(a["payload_kg"]))
    ET.SubElement(l2, "site", name="tool_tip", pos=_f(L2, 0, 0), size="0.005")

    act = ET.SubElement(root, "actuator")
    for j in ("shoulder", "elbow"):
        ET.SubElement(act, "position", name=j, joint=j, kp=_f(KP_ARM), dampratio="1",
                      inheritrange="1", forcerange="-20 20")
    for nm, _, _ in wheels:
        tq = t["estop_torque_nm"]
        ET.SubElement(act, "velocity", name=nm, joint=nm, kv=_f(KV_WHEEL), forcerange=_f(-tq, tq))
    return root


def write_model(spec, out_dir, stl_scale=1.0) -> Path:
    """Write <out_dir>/model.xml and tray.stl; returns the MJCF path."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    c = spec["chassis"]
    L, W, H = (np.asarray(c["size_mm"], float) / 1000)
    tris = tray_triangles(L, W, H, c["wall_mm"] / 1000, c["floor_mm"] / 1000) * stl_scale
    write_stl(out / "tray.stl", tris)
    root = build_mjcf(spec)
    ET.indent(root)
    path = out / "model.xml"
    ET.ElementTree(root).write(path, encoding="unicode")
    return path


def expectations(spec) -> dict:
    """What a correct model of this spec must satisfy (used by `audit --spec`)."""
    a = spec["arm"]
    return {
        "mass_kg": analytic.total_mass(spec),
        "com0_m": analytic.com(spec, [0, 0]).tolist(),
        "extent_m": analytic.expected_extent(spec).tolist(),
        "joints": {
            "shoulder": {"axis": [0, -1, 0], "range_deg": list(a["shoulder_range_deg"])},
            "elbow": {"axis": [0, -1, 0], "range_deg": list(a["elbow_range_deg"])},
        },
        "root_body": "chassis",
    }
