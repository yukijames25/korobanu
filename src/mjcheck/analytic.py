"""Closed-form answers for a spec (no MuJoCo involved).

Robot frame: origin on the ground directly under the tray's box centre,
x forward, y left, z up. All values SI unless the name says otherwise.
"""
from __future__ import annotations

import math

import numpy as np

G = 9.81


def _mm(v):
    return np.asarray(v, dtype=float) / 1000.0


def tray_com_offset(spec) -> float:
    """z offset (m) of the open-top tray's centre of mass from its box centre."""
    c = spec["chassis"]
    L, W, H = _mm(c["size_mm"])
    t, f = c["wall_mm"] / 1000, c["floor_mm"] / 1000
    v_out = L * W * H
    v_pocket = (L - 2 * t) * (W - 2 * t) * (H - f)
    return -v_pocket * (f / 2) / (v_out - v_pocket)


def arm_points(spec, pose_deg=None):
    """Shoulder, elbow, tip positions and the two link unit vectors."""
    c, a = spec["chassis"], spec["arm"]
    H = c["size_mm"][2] / 1000
    top = c["clearance_mm"] / 1000 + H
    mx, my = _mm(a["mount_mm"])
    s = np.array([mx, my, top + a["post_height_mm"] / 1000])
    q1, q2 = np.radians(pose_deg if pose_deg is not None else a["pose_deg"])
    u1 = np.array([math.cos(q1), 0.0, math.sin(q1)])
    u2 = np.array([math.cos(q1 + q2), 0.0, math.sin(q1 + q2)])
    L1, L2 = _mm(a["links_mm"])
    e = s + L1 * u1
    tip = e + L2 * u2
    return s, e, tip, u1, u2


def parts(spec, pose_deg=None):
    """List of (name, mass, com) for every rigid part."""
    c, b, w, a = spec["chassis"], spec["battery"], spec["wheels"], spec["arm"]
    L, W, H = _mm(c["size_mm"])
    z0 = c["clearance_mm"] / 1000 + H / 2
    top = z0 + H / 2
    out = [("tray", c["mass_kg"], np.array([0, 0, z0 + tray_com_offset(spec)]))]
    bp = _mm(b["pos_mm"])
    out.append(("battery", b["mass_kg"], np.array([bp[0], bp[1], z0 + bp[2]])))
    r = w["radius_mm"] / 1000
    ax, wb, tr = w["axle_x_mm"] / 1000, w["wheelbase_mm"] / 1000, w["track_mm"] / 1000
    for nm, sx, sy in (("wheel_fl", 1, 1), ("wheel_fr", 1, -1), ("wheel_rl", -1, 1), ("wheel_rr", -1, -1)):
        out.append((nm, w["mass_kg"], np.array([ax + sx * wb / 2, sy * tr / 2, r])))
    mx, my = _mm(a["mount_mm"])
    ph = a["post_height_mm"] / 1000
    out.append(("arm_post", a["post_mass_kg"], np.array([mx, my, top + ph / 2])))
    s, e, tip, u1, u2 = arm_points(spec, pose_deg)
    L1, L2 = _mm(a["links_mm"])
    out.append(("link1", a["link_mass_kg"][0], s + u1 * L1 / 2))
    out.append(("link2", a["link_mass_kg"][1], e + u2 * L2 / 2))
    out.append(("payload", a["payload_kg"], tip))
    return out


def total_mass(spec) -> float:
    if spec.get("expected_mass_kg"):
        return float(spec["expected_mass_kg"])
    return float(sum(m for _, m, _ in parts(spec)))


def com(spec, pose_deg=None):
    ps = parts(spec, pose_deg)
    m = sum(p[1] for p in ps)
    return sum(p[1] * p[2] for p in ps) / m


def support(spec):
    """Wheel contact rectangle: x_rear, x_front, y_half."""
    w = spec["wheels"]
    ax, wb, tr = w["axle_x_mm"] / 1000, w["wheelbase_mm"] / 1000, w["track_mm"] / 1000
    return ax - wb / 2, ax + wb / 2, tr / 2


def tip_angles_deg(spec, pose_deg=None) -> dict:
    """Static tip-over angle per direction: atan(d / h)."""
    xc, yc, h = com(spec, pose_deg)
    xr, xf, yh = support(spec)
    d = {"forward": xf - xc, "backward": xc - xr, "left": yh - yc, "right": yh + yc}
    return {k: math.degrees(math.atan2(v, h)) for k, v in d.items()}


def reach(spec, pose_deg=None) -> dict:
    s, e, tip, _, _ = arm_points(spec, pose_deg)
    L = spec["chassis"]["size_mm"][0] / 1000
    return {"tip": tip, "ahead_of_front_mm": (tip[0] - L / 2) * 1000}


def holding_torque(spec, pose_deg=None) -> dict:
    """Static joint torques (N m) needed to hold the arm; positive lifts the arm."""
    a = spec["arm"]
    q1, q2 = np.radians(pose_deg if pose_deg is not None else a["pose_deg"])
    L1, L2 = _mm(a["links_mm"])
    m1, m2 = a["link_mass_kg"]
    mp = a["payload_kg"]
    c1, c12 = math.cos(q1), math.cos(q1 + q2)
    tau_e = G * (m2 * L2 / 2 * c12 + mp * L2 * c12)
    tau_s = G * (m1 * L1 / 2 * c1 + m2 * (L1 * c1 + L2 / 2 * c12) + mp * (L1 * c1 + L2 * c12))
    return {"shoulder": tau_s, "elbow": tau_e}


def wheel_spin_inertia(spec) -> float:
    w = spec["wheels"]
    return 0.4 * w["mass_kg"] * (w["radius_mm"] / 1000) ** 2   # sphere wheel


def rear_axle_load(spec, decel, pose_deg=None) -> float:
    """Rear-axle normal force (N) while decelerating at `decel` (m/s^2) on flat ground.

    Moment balance about the front contact line, including the change in
    wheel spin momentum (4 wheels, sphere inertia)."""
    m = sum(p[1] for p in parts(spec, pose_deg))
    xc, _, h = com(spec, pose_deg)
    xr, xf, _ = support(spec)
    r = spec["wheels"]["radius_mm"] / 1000
    iw = wheel_spin_inertia(spec)
    return (m * G * (xf - xc) - m * decel * h - 4 * iw * decel / r) / (xf - xr)


def lift_decel(spec, pose_deg=None) -> float:
    """Deceleration (m/s^2) at which the rear wheels unload (quasi-static)."""
    m = sum(p[1] for p in parts(spec, pose_deg))
    xc, _, h = com(spec, pose_deg)
    _, xf, _ = support(spec)
    r = spec["wheels"]["radius_mm"] / 1000
    iw = wheel_spin_inertia(spec)
    return m * G * (xf - xc) / (m * h + 4 * iw / r)


def estop_decel(spec) -> float:
    """Deceleration (m/s^2) from the per-wheel brake torque limit, assuming no wheel slips."""
    m = sum(p[1] for p in parts(spec))
    r = spec["wheels"]["radius_mm"] / 1000
    t = spec["tests"]["estop_torque_nm"]
    iw = wheel_spin_inertia(spec)
    return 4 * t / (r * (m + 4 * iw / r ** 2))


def estop_quasistatic(spec, pose_deg=None) -> dict:
    """Quasi-static e-stop with wheel lock-up.

    Each axle brakes with min(2T/r, mu*N_axle); axle loads shift with the
    deceleration. Solved by fixed-point iteration. Wheel spin inertia and
    transients are ignored, so this is a *prediction* to compare the
    simulation against, not an exact answer."""
    m = sum(p[1] for p in parts(spec, pose_deg))
    xc, _, h = com(spec, pose_deg)
    xr, xf, _ = support(spec)
    wb = xf - xr
    r = spec["wheels"]["radius_mm"] / 1000
    t = spec["tests"]["estop_torque_nm"]
    mu = spec["tests"]["floor_friction"]
    cap = 2 * t / r
    a = estop_decel(spec)
    for _ in range(200):
        n_r = max(0.0, (m * G * (xf - xc) - m * a * h) / wb)
        n_f = m * G - n_r
        f = min(cap, mu * n_f) + min(cap, mu * n_r)
        a_new = f / m
        if abs(a_new - a) < 1e-9:
            break
        a = 0.5 * (a + a_new)
    n_r = (m * G * (xf - xc) - m * a * h) / wb
    return {"decel_mps2": a, "rear_locked": mu * max(n_r, 0) < cap,
            "front_locked": mu * (m * G - max(n_r, 0)) < cap, "rear_load_n": n_r,
            "lift_predicted": n_r <= 0.0}


def expected_extent(spec) -> np.ndarray:
    """Axis-aligned size (m) of the robot at qpos0 (arm straight), for unit checks."""
    c, w, a = spec["chassis"], spec["wheels"], spec["arm"]
    L, W, H = _mm(c["size_mm"])
    r = w["radius_mm"] / 1000
    xr, xf, yh = support(spec)
    s, e, tip, _, _ = arm_points(spec, [0, 0])
    pr, lr = a["payload_radius_mm"] / 1000, a["link_radius_mm"] / 1000
    xmin = min(-L / 2, xr - r, s[0] - lr)
    xmax = max(L / 2, xf + r, tip[0] + pr)
    ymax = max(W / 2, yh + r)
    zmax = max(c["clearance_mm"] / 1000 + H, s[2] + max(lr, pr))
    return np.array([xmax - xmin, 2 * ymax, zmax])


def summary(spec) -> dict:
    pose = spec["arm"]["pose_deg"]
    tq = holding_torque(spec)
    return {
        "mass_kg": total_mass(spec),
        "com_m": com(spec).tolist(),
        "com0_m": com(spec, [0, 0]).tolist(),
        "tip_deg": tip_angles_deg(spec),
        "reach_ahead_mm": reach(spec)["ahead_of_front_mm"],
        "tip_pos_m": reach(spec)["tip"].tolist(),
        "torque_nm": tq,
        "rear_load_static_n": rear_axle_load(spec, 0.0),
        "lift_decel_mps2": lift_decel(spec),
        "estop_noslip_decel_mps2": estop_decel(spec),
        "estop": estop_quasistatic(spec),
        "pose_deg": list(pose),
    }
