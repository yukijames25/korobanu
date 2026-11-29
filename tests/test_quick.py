"""Fast regression tests (a few seconds). The full stand-in evaluation is tests/run_eval.py."""
import json
import math
from pathlib import Path

import pytest

import reference_calc
from korobanu import analytic, audit, cli, generate, simtests, variants
from korobanu.spec import SpecError, load_spec

HERE = Path(__file__).resolve().parent
VARIANTS = HERE.parent / "examples" / "variants"
FIXTURES = HERE / "fixtures" / "defects"


@pytest.mark.parametrize("path", sorted(VARIANTS.glob("*.yaml")), ids=lambda p: p.stem)
def test_closed_forms_match_independent_reference(path):
    s = load_spec(path)
    a = analytic.summary(s)
    k = reference_calc.answers(reference_calc.load(path))
    assert a["mass_kg"] == pytest.approx(k["mass_kg"], abs=1e-12)
    for d in k["tip_deg"]:
        assert a["tip_deg"][d] == pytest.approx(k["tip_deg"][d], abs=1e-9)
    for j in ("shoulder", "elbow"):
        assert a["torque_nm"][j] == pytest.approx(k["torque_nm"][j], abs=1e-12)


def test_answer_keys_are_current():
    keys = json.loads((HERE / "answer_keys.json").read_text(encoding="utf-8"))
    for p in sorted(VARIANTS.glob("*.yaml")):
        assert keys[p.stem]["mass_kg"] == pytest.approx(reference_calc.answers(reference_calc.load(p))["mass_kg"])


def test_variants_are_deterministic():
    assert [s["name"] for s in variants.variant_specs()] == [f"v{i:02d}" for i in range(1, 25)]


def test_clean_model_has_no_findings(tmp_path):
    s = variants.variant_specs()[14]
    p = generate.write_model(s, tmp_path)
    assert audit.audit(p, generate.expectations(s)) == []


@pytest.mark.parametrize("fdir", sorted(d for d in FIXTURES.iterdir() if d.is_dir()), ids=lambda d: d.name)
def test_planted_defect_detected(fdir):
    r = cli.check_fixture(fdir, with_sim=False)
    assert r["detected"], [f["code"] for f in r["findings"]]


def test_tilt_and_torque_one_variant(tmp_path):
    s = variants.variant_specs()[14]
    p = generate.write_model(s, tmp_path)
    rig = simtests.Rig(p, s)
    tip = simtests.tilt(rig, "forward", s["arm"]["pose_deg"], s["tests"]["tilt_friction"])
    assert abs(tip["angle_deg"] - analytic.tip_angles_deg(s)["forward"]) <= 1.0
    tq = simtests.holding_torque(rig, s["arm"]["pose_deg"])
    assert tq["shoulder"] == pytest.approx(analytic.holding_torque(s)["shoulder"], rel=0.02)


def test_spec_rejects_wheels_inside_tray():
    with pytest.raises(SpecError):
        load_spec({"wheels": {"track_mm": 180}})
