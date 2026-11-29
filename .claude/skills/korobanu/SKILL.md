---
name: korobanu
description: Check a MuJoCo mobile-robot design (chassis + 2-link arm) against closed-form answers instead of trusting the numbers. Use when asked to design, modify, compare or sanity-check a robot chassis/arm in MuJoCo, sweep design parameters (wheelbase, ride height, arm length, payload), or audit an MJCF exported from CAD (Fusion 360, Onshape, URDF converters) for wrong units, default density, legacy mesh inertia, overlapping geoms at start, or wrong joint axes/ranges.
---

# korobanu: verify, don't trust

`korobanu` runs MuJoCo tests (tilt table, reach, holding torque, braking and e-stop) and puts every simulated number next to its closed-form answer. It also audits MJCF files for CAD-export pitfalls. Use it so the numbers you report to the user have already been checked.

Run commands from the repository root with the project venv (`.venv/Scripts/python -m korobanu.cli ...` on Windows, `.venv/bin/korobanu ...` elsewhere, or `korobanu ...` if it is on PATH).

## Workflow

1. **Write or edit a spec** (YAML, mm / kg / deg). Start from `examples/my_robot.yaml`; unspecified keys take the defaults in `src/korobanu/spec.py`. Never hand-edit the generated MJCF to change the design: change the spec.
2. **Test it**: `korobanu test SPEC.yaml --out build/NAME --json build/NAME/result.json`
   - Exit code 0 = every MuJoCo result matched its closed-form answer (`verified=True`).
   - `design_ok` = meets the spec's `requirements` (judged on simulated values).
3. **Compare many designs**: put the specs in one folder, then `korobanu sweep SPEC_DIR -o build/sweep`. It writes `build/sweep/report.html` and `report.json` (ranking plus analytic-vs-sim tables).
4. **Audit an external MJCF** (CAD export or a file someone else edited):
   `korobanu audit model.xml` for generic checks, or `korobanu audit model.xml --spec SPEC.yaml` to also check mass, CoM, size and joint axes/ranges against the design. Exit code 1 means there are findings.
5. **Test an external MJCF against a spec**: `korobanu test SPEC.yaml --model model.xml`. The model must follow the naming convention in `src/korobanu/simtests.py`: root body `chassis` with a free joint, sphere wheels `wheel_fl/fr/rl/rr`, hinges `shoulder`/`elbow` with position actuators of the same name, and a site `tool_tip`.

## Reporting rules

- Report the **analytic and simulated values together**, with the error and the tolerance (tip-over 1°, tool-tip position 1 mm, torque 2 %, mass 1 %, brake load 2 % of weight).
- If `verified` is False, say so first. The model does not match its spec, so its design numbers cannot be trusted. Look at which check failed and at the audit findings before you change anything.
- The e-stop rows are labelled `predict`: they compare the simulation with a quasi-static lock-up estimate, **not** an exact answer. Present the differences as dynamics the simulation captures (wheel skid, hop, transients), not as errors.
- Audit codes and their usual fixes:
  - `UNITS_SCALE`: add `scale="0.001 0.001 0.001"` to mm meshes.
  - `DEFAULT_DENSITY`: give the geom a `mass`.
  - `MESH_INERTIA_LEGACY`: set `inertia="exact"`, or `"convex"` if the mesh is not watertight.
  - `INITIAL_PENETRATION`: fix the pose or keyframe.
  - `JOINT_RANGE_UNITS`: fix the compiler `angle` or the range values.
  - `JOINT_AXIS_MISMATCH`: fix the axis sign or direction.
- Do not loosen tolerances to make a check pass. If something fails, report it.
- **Check every number you propose as a fix.** If you suggest a new payload, link length, motor size or battery position, write that change into a copy of the spec and run `korobanu test` on it before you state the result. Report the verified value, e.g. "payload 0.20 kg → shoulder 1.201 N·m (checked)". Do not give numbers from mental arithmetic. If you have not run the check, label the number as an unchecked estimate.

## Example requests → commands

- "Sweep the wheelbase from 150 to 250 mm in 10 mm steps and pick the longest-reach design that still tips at 25° or more": write one spec per wheelbase into `build/specs/`, run `korobanu sweep build/specs -o build/sweep`, read `report.json`, keep the variants with `verified` and min tip ≥ 25°, then rank them by reach.
- "Is this Fusion export OK?": `korobanu audit path/to/model.xml` (plus `--spec` if the user has the design numbers).
- "Will it lift its rear wheels on an emergency stop?": `korobanu test SPEC.yaml`, then read the `estop` lift row and the `max_rear_lift_mm` value.
