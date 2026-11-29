"""The 24 synthetic design variants used for the stand-in evaluation.

3 wheelbases x 2 ride heights x 2 arm lengths x 2 payloads. All other
parameters stay at the spec defaults. Deterministic: same list every time.
"""
from __future__ import annotations

import itertools
from pathlib import Path

from .spec import dump_spec, load_spec

WHEELBASES_MM = (150, 200, 250)
CLEARANCES_MM = (20, 50)
ARMS = {"short": ([120, 100], [0.16, 0.10]), "long": ([160, 140], [0.20, 0.14])}
PAYLOADS_KG = (0.2, 0.4)


def variant_specs() -> list[dict]:
    out = []
    for i, (wb, cl, arm, pl) in enumerate(itertools.product(WHEELBASES_MM, CLEARANCES_MM, ARMS, PAYLOADS_KG), 1):
        links, lmass = ARMS[arm]
        raw = {
            "name": f"v{i:02d}",
            "description": f"wheelbase {wb} mm, clearance {cl} mm, {arm} arm, payload {pl} kg",
            "chassis": {"clearance_mm": cl},
            "wheels": {"wheelbase_mm": wb},
            "arm": {"links_mm": links, "link_mass_kg": lmass, "payload_kg": pl},
        }
        out.append(load_spec(raw))
    return out


def write_variants(out_dir) -> list[Path]:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for s in variant_specs():
        p = out / f"{s['name']}.yaml"
        dump_spec(s, p)
        paths.append(p)
    return paths
