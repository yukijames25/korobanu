"""Stand-in evaluation runner (answer keys + planted defects + speed + reproducibility).

    python tests/run_eval.py              # run the evaluation, write docs/eval_results.json + docs/report.html
    python tests/run_eval.py --make-keys  # (re)write tests/answer_keys.json from examples/variants/*.yaml

Criteria (fixed before the run; do not loosen them here without saying so in docs/EVALUATION.md):
  C1 tip-over angle   |sim - key| <= 1.0 deg, every direction of every variant
  C2 reach            |sim tip - key tip| <= 1.0 mm, every pose of every variant
  C3 holding torque   |sim - key| / |key| <= 2 %, shoulder and elbow
  C4 mass             |model - key| / key <= 1 %
  C5 planted defects  every fixture's intended check fires (>= 5 fixtures)
  C6 false alarms     0 audit findings on the 24 clean variants
  C7 speed            each full 24-variant sweep (generate + simulate + audit) < 60 s
  C8 reproducible     two sweeps give bit-identical simulation results
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import reference_calc  # noqa: E402

VARIANTS = ROOT / "examples" / "variants"
KEYS = HERE / "answer_keys.json"
FIXTURES = HERE / "fixtures" / "defects"
BUILD = ROOT / "build" / "eval"
DOCS = ROOT / "docs"

TOL = {"tip_deg": 1.0, "reach_mm": 1.0, "torque_rel": 0.02, "mass_rel": 0.01}


def make_keys():
    keys = {}
    for p in sorted(VARIANTS.glob("*.yaml")):
        keys[p.stem] = reference_calc.answers(reference_calc.load(p))
    KEYS.write_text(json.dumps(keys, indent=1), encoding="utf-8")
    print(f"wrote {len(keys)} answer keys -> {KEYS}")


def _sim_signature(results):
    """Everything the simulation produced, for the bit-identical comparison."""
    return json.dumps([r["sim"] for r in results], sort_keys=True, default=float)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--make-keys", action="store_true")
    args = ap.parse_args()

    from korobanu import analytic, cli, variants
    from korobanu.spec import load_spec

    if args.make_keys:
        variants.write_variants(VARIANTS)
        make_keys()
        return 0

    keys = json.loads(KEYS.read_text(encoding="utf-8"))
    specs = sorted(VARIANTS.glob("*.yaml"))
    assert len(specs) == 24 and set(keys) == {p.stem for p in specs}, "answer keys and variant specs out of sync"

    # cross-check: package closed forms vs the independent reference (should agree to rounding)
    cross = 0.0
    for p in specs:
        s = load_spec(p)
        a = analytic.summary(s)
        k = keys[p.stem]
        cross = max(cross, max(abs(a["tip_deg"][d] - k["tip_deg"][d]) for d in k["tip_deg"]),
                    abs(a["torque_nm"]["shoulder"] - k["torque_nm"]["shoulder"]),
                    abs(a["mass_kg"] - k["mass_kg"]))

    runs = []
    for i in (1, 2):
        out = BUILD / f"run{i}"
        if out.exists():
            shutil.rmtree(out)
        t0 = time.perf_counter()
        results, defects, meta, html = cli.sweep(specs, out, FIXTURES if i == 1 else None, quiet=True)
        runs.append({"results": results, "defects": defects, "seconds": meta["seconds"],
                     "wall_with_fixtures": time.perf_counter() - t0, "html": html})
        print(f"sweep {i}: {meta['seconds']:.1f} s for {len(results)} variants")

    res = runs[0]["results"]
    rows = []
    worst = {"tip_deg": 0.0, "reach_mm": 0.0, "torque_rel": 0.0, "mass_rel": 0.0}
    fails = {k: [] for k in worst}
    for r in res:
        k = keys[r["name"]]
        sim = r["sim"]
        tip_err = {}
        for d, ang in k["tip_deg"].items():
            s_ = sim["tilt"][d]["angle_deg"]
            tip_err[d] = abs(s_ - ang) if s_ is not None else math.inf
        reach_err = 0.0
        for rr in sim["reach"]:
            kt = k["tip_pos_m"][f"{rr['pose_deg'][0]},{rr['pose_deg'][1]}"]
            reach_err = max(reach_err, math.dist(rr["tip_m"], kt) * 1000)
        tq_err = max(abs(sim["torque"][j] - k["torque_nm"][j]) / abs(k["torque_nm"][j]) for j in ("shoulder", "elbow"))
        m_err = abs(sim["mass_com"]["mass_kg"] - k["mass_kg"]) / k["mass_kg"]
        row = {"variant": r["name"], "tip_err_deg": max(tip_err.values()), "tip_err_by_dir": tip_err,
               "reach_err_mm": reach_err, "torque_err_rel": tq_err, "mass_err_rel": m_err,
               "audit_findings": len(r["audit"]), "verified": r["verified"], "design_ok": r["design_ok"]}
        rows.append(row)
        for key, val in (("tip_deg", row["tip_err_deg"]), ("reach_mm", reach_err), ("torque_rel", tq_err),
                         ("mass_rel", m_err)):
            worst[key] = max(worst[key], val)
            if val > TOL[key]:
                fails[key].append(r["name"])

    defects = runs[0]["defects"]
    detected = [d for d in defects if d["detected"]]
    false_alarms = sum(row["audit_findings"] for row in rows)
    repro = _sim_signature(runs[0]["results"]) == _sim_signature(runs[1]["results"])
    crit = [
        ("C1 tip-over angle within 1.0 deg (96 angles)", not fails["tip_deg"], f"worst {worst['tip_deg']:.3f} deg"),
        ("C2 reach within 1.0 mm", not fails["reach_mm"], f"worst {worst['reach_mm']:.2e} mm"),
        ("C3 holding torque within 2 %", not fails["torque_rel"], f"worst {worst['torque_rel'] * 100:.4f} %"),
        ("C4 mass within 1 %", not fails["mass_rel"], f"worst {worst['mass_rel'] * 100:.2e} %"),
        (f"C5 planted defects detected", len(detected) == len(defects) and len(defects) >= 5,
         f"{len(detected)}/{len(defects)}"),
        ("C6 zero false alarms on clean variants", false_alarms == 0, f"{false_alarms} findings"),
        ("C7 24-variant sweep under 60 s", all(r["seconds"] < 60 for r in runs),
         " / ".join(f"{r['seconds']:.1f} s" for r in runs)),
        ("C8 reproducible (bit-identical sim results)", repro, "identical" if repro else "DIFFERENT"),
    ]
    print()
    for name, ok, detail in crit:
        print(f"  [{'PASS' if ok else 'FAIL'}] {name:<48} {detail}")
    print(f"  (package closed forms vs independent reference: max diff {cross:.2e})")
    for d in defects:
        print(f"  defect {d['id']:<20} expect {d['expect_code']:<22} {'detected' if d['detected'] else 'MISSED'}"
              f"  (also failing sim checks: {', '.join(d.get('verify_failed', [])) or '-'})")

    DOCS.mkdir(exist_ok=True)
    import mujoco
    out = {
        "mujoco": mujoco.__version__, "python": sys.version.split()[0],
        "criteria": [{"name": n, "pass": ok, "detail": det} for n, ok, det in crit],
        "worst": worst, "fails": fails, "cross_check_max_diff": cross,
        "sweep_seconds": [r["seconds"] for r in runs], "per_variant": rows,
        "defects": [{k: d[k] for k in ("id", "expect_code", "detected", "verify_failed")} |
                    {"codes": sorted({f["code"] for f in d["findings"]})} for d in defects],
    }
    (DOCS / "eval_results.json").write_text(json.dumps(out, indent=1, default=float), encoding="utf-8")
    shutil.copy(runs[0]["html"], DOCS / "report.html")
    shutil.copy(runs[0]["html"].with_suffix(".json"), DOCS / "report.json")
    print(f"\nwrote {DOCS / 'eval_results.json'} and {DOCS / 'report.html'}")
    return 0 if all(ok for _, ok, _ in crit) else 1


if __name__ == "__main__":
    sys.exit(main())
