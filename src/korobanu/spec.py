"""Design spec: load, fill defaults, validate.

Spec files are YAML or JSON. Lengths are in millimetres, masses in kg,
angles in degrees (the units people read off a CAD tool). Everything is
converted to SI inside the package.
"""
from __future__ import annotations

import copy
import json
from pathlib import Path

import yaml

DEFAULTS: dict = {
    "name": "robot",
    "chassis": {
        "size_mm": [240, 160, 60],      # L (x), W (y), H (z) of the tray's outer box
        "wall_mm": 4,                   # tray wall thickness
        "floor_mm": 4,                  # tray floor thickness
        "clearance_mm": 20,             # tray bottom above ground
        "mass_kg": 1.2,
    },
    "battery": {
        "size_mm": [90, 60, 30],
        "pos_mm": [-30, 0, None],       # centre relative to tray centre; z=None -> resting on tray floor
        "mass_kg": 0.6,
    },
    "wheels": {
        "radius_mm": 35,
        "mass_kg": 0.12,
        "wheelbase_mm": 200,
        "track_mm": 240,
        "axle_x_mm": 0,                 # x of wheelbase centre relative to tray centre
    },
    "arm": {
        "mount_mm": [60, 0],            # (x, y) of the arm post on the tray top
        "post_height_mm": 30,           # shoulder axis height above tray top
        "post_mass_kg": 0.15,
        "links_mm": [140, 120],
        "link_mass_kg": [0.18, 0.12],
        "link_radius_mm": 12,
        "payload_kg": 0.3,
        "payload_radius_mm": 20,
        "pose_deg": [0, 0],             # test pose (shoulder, elbow); 0,0 = straight forward, horizontal
        "shoulder_range_deg": [-30, 120],
        "elbow_range_deg": [-150, 150],
    },
    "tests": {
        "tilt_friction": 4.0,           # high-friction tilt-table mat so the robot tips before it slides
        "floor_friction": 0.9,
        "brake_speed_mps": 0.5,
        "brake_decel_mps2": 0.5,        # gentle ramp used to validate the dynamic model
        "estop_torque_nm": 0.15,        # per-wheel brake torque limit for the emergency stop
    },
    "requirements": {
        "min_tip_deg": 20,
        "min_reach_mm": 200,            # tool tip ahead of the tray front face, at the test pose
        "max_shoulder_torque_nm": 1.2,
        "no_lift_on_estop": True,
    },
    "expected_mass_kg": None,           # None -> sum of the part masses above
}


def _merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


class SpecError(ValueError):
    pass


def load_spec(src) -> dict:
    """Load a spec from a path or a dict, merged over DEFAULTS and validated."""
    if isinstance(src, (str, Path)):
        p = Path(src)
        text = p.read_text(encoding="utf-8")
        raw = json.loads(text) if p.suffix.lower() == ".json" else yaml.safe_load(text)
        if "name" not in (raw or {}):
            raw = dict(raw or {}, name=p.stem)
    else:
        raw = src
    spec = _merge(DEFAULTS, raw or {})
    validate(spec)
    return spec


def validate(spec: dict) -> None:
    c, w, b, a = spec["chassis"], spec["wheels"], spec["battery"], spec["arm"]
    L, W, H = c["size_mm"]
    if min(L, W, H) <= 0:
        raise SpecError("chassis.size_mm must be positive")
    if c["wall_mm"] * 2 >= min(L, W) or c["floor_mm"] >= H:
        raise SpecError("chassis walls/floor too thick for the tray size")
    r = w["radius_mm"]
    if w["track_mm"] / 2 - r < W / 2 + 3:
        raise SpecError(
            f"wheels would intersect the tray: need track/2 - radius >= W/2 + 3 mm "
            f"({w['track_mm'] / 2 - r:.1f} < {W / 2 + 3:.1f})")
    if c["clearance_mm"] <= 0:
        raise SpecError("chassis.clearance_mm must be > 0")
    if a["post_height_mm"] < a["link_radius_mm"] + 2:
        raise SpecError("arm.post_height_mm must exceed link radius + 2 mm (links would hit the tray)")
    for k in ("mass_kg",):
        for part in (c, b, w):
            if part[k] <= 0:
                raise SpecError("all masses must be > 0")
    if len(a["links_mm"]) != 2 or len(a["link_mass_kg"]) != 2:
        raise SpecError("arm has exactly two links (links_mm, link_mass_kg)")
    bx, by, bz = b["pos_mm"]
    if bz is None:
        b["pos_mm"][2] = -H / 2 + c["floor_mm"] + b["size_mm"][2] / 2
    lo = a["shoulder_range_deg"]
    if not (lo[0] <= a["pose_deg"][0] <= lo[1]):
        raise SpecError("arm.pose_deg[0] outside shoulder range")
    lo = a["elbow_range_deg"]
    if not (lo[0] <= a["pose_deg"][1] <= lo[1]):
        raise SpecError("arm.pose_deg[1] outside elbow range")


def dump_spec(spec: dict, path: Path) -> None:
    Path(path).write_text(yaml.safe_dump(spec, sort_keys=False, allow_unicode=True), encoding="utf-8")
