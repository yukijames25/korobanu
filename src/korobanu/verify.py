"""Run the MuJoCo tests on a model and put each result next to its closed-form answer."""
from __future__ import annotations

import math
import os
import time
import traceback
from pathlib import Path

import numpy as np

from . import analytic, audit, generate, simtests

# Acceptance tolerances (fixed before the evaluation; see docs/EVALUATION.md)
TOL = {
    "tip_deg": 1.0,           # tilt-table angle vs atan(d/h)
    "reach_mm": 1.0,          # FK tool-tip position vs geometry
    "torque_rel": 0.02,       # holding torque vs sum(m g r)
    "torque_abs_nm": 0.002,   # floor for near-zero torques
    "mass_rel": 0.01,
    "com_mm": 1.0,
    "brake_load_w": 0.02,     # rear-axle load during a gentle brake ramp, as a fraction of weight
    "estop_decel_rel": 0.10,  # e-stop deceleration vs quasi-static lock-up prediction (informational)
}


def _rel(p) -> str:
    """Path relative to the working directory, so reports don't carry home-directory paths."""
    try:
        return Path(os.path.relpath(p)).as_posix()
    except ValueError:
        return Path(p).name


def _chk(cid, label, kind, ana, sim, err, tol, unit, ok=None):
    if ok is None:
        ok = err is not None and not (isinstance(err, float) and math.isnan(err)) and err <= tol
    return {"id": cid, "label": label, "kind": kind, "analytic": ana, "sim": sim,
            "error": err, "tol": tol, "unit": unit, "pass": bool(ok)}


def verify(spec, model_path, with_audit=True) -> dict:
    t0 = time.perf_counter()
    ana = analytic.summary(spec)
    pose = spec["arm"]["pose_deg"]
    checks, errors = [], []
    sim = {}
    try:
        sim = simtests.run_all(model_path, spec)
    except Exception as e:  # noqa: BLE001
        errors.append(f"simulation failed: {e!r}")
        errors.append(traceback.format_exc(limit=2))
    errors += sim.pop("errors", [])

    if "mass_com" in sim:
        mc = sim["mass_com"]
        em = ana["mass_kg"]
        checks.append(_chk("mass", "Total mass", "verify", em, mc["mass_kg"],
                           abs(mc["mass_kg"] - em) / em, TOL["mass_rel"], "rel"))
        dc = float(np.linalg.norm(np.asarray(mc["com_m"]) - np.asarray(ana["com_m"]))) * 1000
        checks.append(_chk("com", "Centre of mass position", "verify", ana["com_m"], mc["com_m"],
                           dc, TOL["com_mm"], "mm"))
    if "tilt" in sim:
        for k, r in sim["tilt"].items():
            a_ = ana["tip_deg"][k]
            s_ = r["angle_deg"]
            err = abs(s_ - a_) if s_ is not None else None
            checks.append(_chk(f"tip_{k}", f"Tip-over angle, {k}", "verify", a_, s_, err, TOL["tip_deg"], "deg"))
    if "reach" in sim:
        worst = 0.0
        for r in sim["reach"]:
            tip_a = analytic.arm_points(spec, r["pose_deg"])[2]
            worst = max(worst, float(np.linalg.norm(np.asarray(r["tip_m"]) - tip_a)) * 1000)
        test_tip = next(r["tip_m"] for r in sim["reach"] if list(r["pose_deg"]) == list(pose))
        L = spec["chassis"]["size_mm"][0]
        sim_reach = test_tip[0] * 1000 - L / 2
        checks.append(_chk("reach", f"Tool-tip position, worst of {len(sim['reach'])} poses", "verify",
                           ana["reach_ahead_mm"], sim_reach, worst, TOL["reach_mm"], "mm"))
    if "torque" in sim:
        for j in ("shoulder", "elbow"):
            a_, s_ = ana["torque_nm"][j], sim["torque"][j]
            err = abs(s_ - a_) / max(abs(a_), TOL["torque_abs_nm"] / TOL["torque_rel"])
            checks.append(_chk(f"torque_{j}", f"Holding torque, {j}", "verify", a_, s_, err,
                               TOL["torque_rel"], "rel"))
    if "brake" in sim:
        b = sim["brake"]
        w = b["weight_n"]
        a_load = analytic.rear_axle_load(spec, b["decel_mps2"])
        checks.append(_chk("brake_load", f"Rear-axle load while braking at {b['decel_mps2']:.2f} m/s^2",
                           "verify", a_load, b["rear_load_n"], abs(b["rear_load_n"] - a_load) / w,
                           TOL["brake_load_w"], "of weight"))
        a0 = analytic.rear_axle_load(spec, 0.0)
        checks.append(_chk("cruise_load", "Rear-axle load while cruising", "verify", a0,
                           b["rear_load_cruise_n"], abs(b["rear_load_cruise_n"] - a0) / w,
                           TOL["brake_load_w"], "of weight"))
    if "estop" in sim:
        e = sim["estop"]
        p = ana["estop"]
        err = abs(e["decel_mps2"] - p["decel_mps2"]) / p["decel_mps2"] if not math.isnan(e["decel_mps2"]) else None
        checks.append(_chk("estop_decel", "E-stop deceleration (quasi-static lock-up model)", "predict",
                           p["decel_mps2"], e["decel_mps2"], err, TOL["estop_decel_rel"], "rel"))
        lifted = e["max_rear_lift_mm"] > 1.0
        checks.append(_chk("estop_lift", "E-stop rear-wheel lift (predicted vs simulated)", "predict",
                           p["lift_predicted"], lifted, None, None, "", ok=(lifted == p["lift_predicted"])))

    # design requirements, judged on the simulated values
    req = spec["requirements"]
    if "tilt" in sim and all(r["angle_deg"] is not None for r in sim["tilt"].values()):
        mt = min(r["angle_deg"] for r in sim["tilt"].values())
        checks.append(_chk("req_tip", f"Min tip-over angle >= {req['min_tip_deg']} deg", "design",
                           None, mt, None, req["min_tip_deg"], "deg", ok=mt >= req["min_tip_deg"]))
    if "reach" in sim:
        checks.append(_chk("req_reach", f"Reach ahead of bumper >= {req['min_reach_mm']} mm", "design",
                           None, sim_reach, None, req["min_reach_mm"], "mm", ok=sim_reach >= req["min_reach_mm"]))
    if "torque" in sim:
        ts = abs(sim["torque"]["shoulder"])
        checks.append(_chk("req_torque", f"Shoulder holding torque <= {req['max_shoulder_torque_nm']} N m",
                           "design", None, ts, None, req["max_shoulder_torque_nm"], "N m",
                           ok=ts <= req["max_shoulder_torque_nm"]))
    if "estop" in sim and req.get("no_lift_on_estop"):
        lm = sim["estop"]["max_rear_lift_mm"]
        checks.append(_chk("req_estop", "No rear-wheel lift on e-stop", "design", None, lm, None, 1.0, "mm",
                           ok=lm <= 1.0))

    findings = audit.audit(model_path, generate.expectations(spec)) if with_audit else []
    kinds = {k: [c for c in checks if c["kind"] == k] for k in ("verify", "predict", "design")}
    return {
        "name": spec["name"],
        "description": spec.get("description", ""),
        "model": _rel(model_path),
        "analytic": ana,
        "sim": sim,
        "checks": checks,
        "audit": findings,
        "errors": errors,
        "verified": bool(kinds["verify"]) and all(c["pass"] for c in kinds["verify"]) and not errors,
        "design_ok": bool(kinds["design"]) and all(c["pass"] for c in kinds["design"]),
        "audit_ok": not findings,
        "seconds": time.perf_counter() - t0,
    }
