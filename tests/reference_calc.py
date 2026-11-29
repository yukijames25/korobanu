"""Independent closed-form answer keys.

Deliberately does NOT import korobanu: it reads the resolved spec YAML and
recomputes every answer from scratch with plain math, so a bug in
korobanu.analytic cannot silently agree with itself.

Frame: origin on the ground under the tray's box centre, x forward, z up.
"""
from __future__ import annotations

import math

import yaml

g = 9.81


def load(path):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def point_masses(s, q1_deg, q2_deg):
    ch, bat, wh, arm = s["chassis"], s["battery"], s["wheels"], s["arm"]
    L, W, H = (v / 1000 for v in ch["size_mm"])
    wall, flr = ch["wall_mm"] / 1000, ch["floor_mm"] / 1000
    zc = ch["clearance_mm"] / 1000 + H / 2            # tray box centre height
    # open-top tray: full box minus the pocket (pocket centre is flr/2 above box centre)
    v_box = L * W * H
    v_pocket = (L - 2 * wall) * (W - 2 * wall) * (H - flr)
    tray_z = zc + (0 - v_pocket * flr / 2) / (v_box - v_pocket)
    pts = [(ch["mass_kg"], 0.0, 0.0, tray_z)]
    bx, by, bz = (v / 1000 for v in bat["pos_mm"])
    pts.append((bat["mass_kg"], bx, by, zc + bz))
    r = wh["radius_mm"] / 1000
    half_wb, half_tr = wh["wheelbase_mm"] / 2000, wh["track_mm"] / 2000
    ax = wh["axle_x_mm"] / 1000
    for sx in (1, -1):
        for sy in (1, -1):
            pts.append((wh["mass_kg"], ax + sx * half_wb, sy * half_tr, r))
    top = zc + H / 2
    mx, my = arm["mount_mm"][0] / 1000, arm["mount_mm"][1] / 1000
    ph = arm["post_height_mm"] / 1000
    pts.append((arm["post_mass_kg"], mx, my, top + ph / 2))
    sx_, sz_ = mx, top + ph
    l1, l2 = arm["links_mm"][0] / 1000, arm["links_mm"][1] / 1000
    a1, a12 = math.radians(q1_deg), math.radians(q1_deg + q2_deg)
    ex, ez = sx_ + l1 * math.cos(a1), sz_ + l1 * math.sin(a1)
    tx, tz = ex + l2 * math.cos(a12), ez + l2 * math.sin(a12)
    pts.append((arm["link_mass_kg"][0], sx_ + l1 / 2 * math.cos(a1), my, sz_ + l1 / 2 * math.sin(a1)))
    pts.append((arm["link_mass_kg"][1], ex + l2 / 2 * math.cos(a12), my, ez + l2 / 2 * math.sin(a12)))
    pts.append((arm["payload_kg"], tx, my, tz))
    return pts, (tx, my, tz)


def answers(s):
    q1, q2 = s["arm"]["pose_deg"]
    pts, tip = point_masses(s, q1, q2)
    M = sum(p[0] for p in pts)
    cx = sum(p[0] * p[1] for p in pts) / M
    cy = sum(p[0] * p[2] for p in pts) / M
    cz = sum(p[0] * p[3] for p in pts) / M
    wh = s["wheels"]
    ax = wh["axle_x_mm"] / 1000
    xf, xr = ax + wh["wheelbase_mm"] / 2000, ax - wh["wheelbase_mm"] / 2000
    yh = wh["track_mm"] / 2000
    tip_deg = {
        "forward": math.degrees(math.atan((xf - cx) / cz)),
        "backward": math.degrees(math.atan((cx - xr) / cz)),
        "left": math.degrees(math.atan((yh - cy) / cz)),
        "right": math.degrees(math.atan((yh + cy) / cz)),
    }
    # holding torque = gravity moment of everything outboard of the joint, about the joint
    arm = s["arm"]
    l1, l2 = arm["links_mm"][0] / 1000, arm["links_mm"][1] / 1000
    m1, m2, mp = arm["link_mass_kg"][0], arm["link_mass_kg"][1], arm["payload_kg"]
    a1, a12 = math.radians(q1), math.radians(q1 + q2)
    shoulder_x = arm["mount_mm"][0] / 1000
    elbow_x = shoulder_x + l1 * math.cos(a1)
    lever = lambda x: x                                     # horizontal lever arms
    t_sh = g * (m1 * lever(l1 / 2 * math.cos(a1))
                + m2 * lever(elbow_x + l2 / 2 * math.cos(a12) - shoulder_x)
                + mp * lever(tip[0] - shoulder_x))
    t_el = g * (m2 * (l2 / 2 * math.cos(a12)) + mp * (tip[0] - elbow_x))
    # reach poses (forward kinematics)
    poses = {}
    for p in [(q1, q2), (0, 0), (45, -45), (90, 0), (30, 60), (60, -90)]:
        lo1, hi1 = arm["shoulder_range_deg"]
        lo2, hi2 = arm["elbow_range_deg"]
        if lo1 <= p[0] <= hi1 and lo2 <= p[1] <= hi2:
            poses[f"{p[0]},{p[1]}"] = list(point_masses(s, *p)[1])
    L = s["chassis"]["size_mm"][0] / 1000
    rear_static = M * g * (xf - cx) / (xf - xr)
    return {
        "mass_kg": M,
        "com_m": [cx, cy, cz],
        "tip_deg": tip_deg,
        "torque_nm": {"shoulder": t_sh, "elbow": t_el},
        "tip_pos_m": poses,
        "reach_ahead_mm": (tip[0] - L / 2) * 1000,
        "rear_axle_static_n": rear_static,
    }
