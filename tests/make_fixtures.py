"""Regenerate tests/fixtures/defects/* (planted-defect models).

Each fixture starts from the clean model of variant v15 and plants exactly one
defect, the way it typically arrives from a CAD export or a careless edit.
The fixtures are committed; this script documents how they were made.

    python tests/make_fixtures.py
"""
from __future__ import annotations

import json
import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

from korobanu import generate, variants
from korobanu.spec import dump_spec

HERE = Path(__file__).resolve().parent
OUT = HERE / "fixtures" / "defects"
BASE = "v15"


def _base_spec():
    return next(s for s in variants.variant_specs() if s["name"] == BASE)


def _edit(path: Path, fn):
    tree = ET.parse(path)
    fn(tree.getroot())
    ET.indent(tree.getroot())
    tree.write(path, encoding="unicode")


def _find(root, tag, name):
    return next(e for e in root.iter(tag) if e.get("name") == name)


def units_mm(root):
    pass  # the STL itself is written in millimetres (see below); the MJCF is untouched


def default_density(root):
    del _find(root, "geom", "battery").attrib["mass"]


def legacy_inertia(root):
    del _find(root, "mesh", "tray").attrib["inertia"]     # falls back to MuJoCo's default, "legacy"


def initial_overlap(root, spec):
    # a "stow" keyframe whose folded elbow puts the payload inside the tray
    c = spec["chassis"]
    z0 = (c["clearance_mm"] + c["size_mm"][2] / 2) / 1000
    qpos = [0, 0, z0, 1, 0, 0, 0, 0, 0, 0, 0, 0, math.radians(-150)]
    kf = ET.SubElement(root, "keyframe")
    ET.SubElement(kf, "key", name="stow", qpos=" ".join(f"{v:.6g}" for v in qpos))


def wrong_axis(root):
    _find(root, "joint", "shoulder").set("axis", "0 0 1")


def range_radian(root):
    root.find("compiler").set("angle", "radian")          # ranges are still written in degrees


DEFECTS = [
    ("d1_units_mm", "Tray STL exported in millimetres, referenced without scale=\"0.001\"", "UNITS_SCALE", units_mm),
    ("d2_default_density", "Battery geom lost its mass attribute -> MuJoCo default density 1000 kg/m^3",
     "DEFAULT_DENSITY", default_density),
    ("d3_legacy_inertia", "Non-convex tray mesh left at the default inertia=\"legacy\"", "MESH_INERTIA_LEGACY",
     legacy_inertia),
    ("d4_initial_overlap", "'stow' keyframe folds the elbow so the payload sits inside the tray",
     "INITIAL_PENETRATION", initial_overlap),
    ("d5_wrong_axis", "Shoulder hinge axis set to z (yaw) instead of -y (pitch)", "JOINT_AXIS_MISMATCH", wrong_axis),
    ("d6_range_radian", "compiler angle=\"radian\" while joint ranges are written in degrees", "JOINT_RANGE_UNITS",
     range_radian),
]


def main():
    spec = _base_spec()
    if OUT.exists():
        shutil.rmtree(OUT)
    for did, desc, code, fn in DEFECTS:
        d = OUT / did
        model = generate.write_model(spec, d, stl_scale=1000.0 if did == "d1_units_mm" else 1.0)
        _edit(model, (lambda r, f=fn: f(r, spec)) if fn is initial_overlap else fn)
        dump_spec(spec, d / "spec.yaml")
        (d / "defect.json").write_text(json.dumps({"id": did, "description": desc, "expect_code": code,
                                                   "base_variant": BASE}, indent=1), encoding="utf-8")
        print(d)


if __name__ == "__main__":
    main()
