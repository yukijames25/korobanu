"""Static audit of an MJCF file for the usual CAD-export / hand-editing pitfalls.

Generic checks (no spec needed):
  UNITS_SCALE            robot or a mesh is implausibly large/small (mm exported as m)
  DEFAULT_DENSITY        a mass-carrying geom has neither mass nor density -> 1000 kg/m^3 (water)
  MESH_INERTIA_LEGACY    a mass-carrying mesh uses inertia="legacy" (MuJoCo's default)
  INITIAL_PENETRATION    geoms overlap at qpos0 or at a keyframe
  JOINT_RANGE_UNITS      hinge range beyond +-2*pi rad: degrees read as radians
  JOINT_QPOS0_OUT_OF_RANGE
Checks against a spec / expectations:
  MASS_MISMATCH (>1 %), COM_MISMATCH (>2 mm), EXTENT_MISMATCH, JOINT_MISSING,
  JOINT_AXIS_MISMATCH (>2 deg), JOINT_RANGE_MISMATCH (>1 deg)
"""
from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np

PEN_TOL_M = 0.0005
MASS_TOL = 0.01
COM_TOL_M = 0.002
AXIS_TOL_DEG = 2.0
RANGE_TOL_DEG = 1.0


def _finding(code, severity, message, where=""):
    return {"code": code, "severity": severity, "message": message, "where": where}


def _contributes(spec, body, geom) -> bool:
    c = spec.compiler
    ifg = c.inertiafromgeom
    if ifg == mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE:
        return False
    if body.explicitinertial and ifg != mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_TRUE:
        return False
    lo, hi = c.inertiagrouprange
    if not (lo <= geom.group <= hi):
        return False
    return geom.type not in (mujoco.mjtGeom.mjGEOM_PLANE, mujoco.mjtGeom.mjGEOM_HFIELD)


def _world_aabb(m, d):
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for g in range(m.ngeom):
        if m.geom_type[g] in (mujoco.mjtGeom.mjGEOM_PLANE, mujoco.mjtGeom.mjGEOM_HFIELD):
            continue
        c, h = m.geom_aabb[g, :3], m.geom_aabb[g, 3:]
        R = d.geom_xmat[g].reshape(3, 3)
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    p = d.geom_xpos[g] + R @ (c + h * np.array([sx, sy, sz]))
                    lo, hi = np.minimum(lo, p), np.maximum(hi, p)
    return lo, hi


def _name(m, objtype, i):
    return mujoco.mj_id2name(m, objtype, i) or f"#{i}"


def _legacy_effect(path, mesh_name):
    """Compile once more with the mesh switched to exact (or convex); report the change."""
    base = mujoco.MjModel.from_xml_path(str(path))
    for mode in (mujoco.mjtMeshInertia.mjMESH_INERTIA_EXACT, mujoco.mjtMeshInertia.mjMESH_INERTIA_CONVEX):
        try:
            s = mujoco.MjSpec.from_file(str(path))
            for me in s.meshes:
                if me.name == mesh_name:
                    me.inertia = mode
            alt = s.compile()
        except Exception:
            continue
        worst = None
        for b in range(1, base.nbody):
            dcom = np.linalg.norm(base.body_ipos[b] - alt.body_ipos[b])
            di = np.abs(base.body_inertia[b] - alt.body_inertia[b]) / np.maximum(alt.body_inertia[b], 1e-12)
            score = dcom * 1000 + di.max() * 100
            if worst is None or score > worst[0]:
                worst = (score, _name(base, mujoco.mjtObj.mjOBJ_BODY, b), dcom * 1000, di.max() * 100)
        mode_name = "exact" if mode == mujoco.mjtMeshInertia.mjMESH_INERTIA_EXACT else "convex"
        if worst:
            return (f"switching to inertia=\"{mode_name}\" moves body '{worst[1]}' CoM by "
                    f"{worst[2]:.2f} mm and changes its principal inertia by up to {worst[3]:.1f} %")
    return "could not compile an exact/convex variant to quantify the effect"


def audit(model_path, expect: dict | None = None, pen_tol=PEN_TOL_M) -> list[dict]:
    path = Path(model_path)
    out: list[dict] = []
    try:
        spec = mujoco.MjSpec.from_file(str(path))
        m = mujoco.MjModel.from_xml_path(str(path))
    except Exception as e:  # noqa: BLE001
        return [_finding("COMPILE_ERROR", "error", str(e).strip().splitlines()[0])]
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)

    # ---- units
    lo, hi = _world_aabb(m, d)
    size = float(np.max(hi - lo)) if np.isfinite(lo).all() else 0.0
    if size > 5.0:
        out.append(_finding("UNITS_SCALE", "error",
                            f"model is {size:.1f} m across; a desk-sized robot exported in millimetres "
                            f"but read as metres looks exactly like this (x1000)", "model"))
    elif 0 < size < 0.01:
        out.append(_finding("UNITS_SCALE", "error", f"model is only {size * 1000:.2f} mm across (scaled twice?)",
                            "model"))
    for i in range(m.nmesh):
        a, n = m.mesh_vertadr[i], m.mesh_vertnum[i]
        v = m.mesh_vert[a:a + n]
        ext = float(np.max(v.max(0) - v.min(0)))
        if ext > 5.0:
            sm = spec.meshes[i]
            out.append(_finding("UNITS_SCALE", "error",
                                f"mesh '{sm.name}' ({sm.file}) spans {ext:.1f} m: STL is probably in mm; "
                                f"add scale=\"0.001 0.001 0.001\"", f"mesh:{sm.name}"))

    # ---- default density / visual geoms carrying mass
    for body in spec.bodies:
        if body.name == "world":
            continue
        for g in body.geoms:
            if not _contributes(spec, body, g):
                continue
            if math.isnan(g.mass) and g.density == 1000.0:
                bid = m.body(body.name).id
                out.append(_finding(
                    "DEFAULT_DENSITY", "error",
                    f"geom '{g.name or '(unnamed)'}' in body '{body.name}' has no mass or density, so MuJoCo "
                    f"uses 1000 kg/m^3 (water); body mass came out as {m.body_mass[bid]:.4g} kg",
                    f"geom:{g.name}"))

    # ---- mesh inertia mode
    used = {}
    for body in spec.bodies:
        for g in body.geoms:
            if g.type == mujoco.mjtGeom.mjGEOM_MESH and _contributes(spec, body, g):
                used[g.meshname] = body.name
    for me in spec.meshes:
        if me.name in used and me.inertia == mujoco.mjtMeshInertia.mjMESH_INERTIA_LEGACY:
            out.append(_finding("MESH_INERTIA_LEGACY", "warn",
                                f"mesh '{me.name}' uses inertia=\"legacy\" (MuJoCo's default), which is wrong "
                                f"for non-convex meshes; {_legacy_effect(path, me.name)}", f"mesh:{me.name}"))

    # ---- initial penetration (qpos0 + keyframes)
    poses = [("qpos0", m.qpos0.copy())] + [(_name(m, mujoco.mjtObj.mjOBJ_KEY, k) or f"key{k}",
                                            m.key_qpos[k].copy()) for k in range(m.nkey)]
    for label, q in poses:
        d.qpos[:] = q
        mujoco.mj_forward(m, d)
        deepest: dict = {}
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist < -pen_tol:
                pair = (min(c.geom1, c.geom2), max(c.geom1, c.geom2))
                deepest[pair] = max(deepest.get(pair, 0.0), -c.dist)
        for (g1, g2), depth in sorted(deepest.items()):
            n1, n2 = _name(m, mujoco.mjtObj.mjOBJ_GEOM, g1), _name(m, mujoco.mjtObj.mjOBJ_GEOM, g2)
            out.append(_finding("INITIAL_PENETRATION", "error",
                                f"at {label}: '{n1}' and '{n2}' overlap by {depth * 1000:.1f} mm "
                                f"(the solver will kick them apart on the first step)", f"{n1}|{n2}"))
    d.qpos[:] = m.qpos0
    mujoco.mj_forward(m, d)

    # ---- joint ranges
    for j in range(m.njnt):
        if m.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE or not m.jnt_limited[j]:
            continue
        lo_r, hi_r = m.jnt_range[j]
        nm = _name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
        if max(abs(lo_r), abs(hi_r)) > 2 * math.pi + 1e-6:
            out.append(_finding("JOINT_RANGE_UNITS", "error",
                                f"hinge '{nm}' range is [{lo_r:.3g}, {hi_r:.3g}] rad (> 2*pi): degrees written "
                                f"under compiler angle=\"radian\"?", f"joint:{nm}"))
        q0 = m.qpos0[m.jnt_qposadr[j]]
        if not (lo_r - 1e-9 <= q0 <= hi_r + 1e-9):
            out.append(_finding("JOINT_QPOS0_OUT_OF_RANGE", "warn",
                                f"hinge '{nm}' starts at {q0:.3g} rad, outside its range", f"joint:{nm}"))

    # ---- expectations
    if expect:
        root = expect.get("root_body")
        try:
            rid = m.body(root).id if root else 1
        except KeyError:
            rid = 1
        mass = float(m.body_subtreemass[rid])
        em = expect.get("mass_kg")
        if em and abs(mass - em) / em > MASS_TOL:
            out.append(_finding("MASS_MISMATCH", "error",
                                f"total mass {mass:.4g} kg vs declared {em:.4g} kg ({(mass / em - 1) * 100:+.1f} %)",
                                f"body:{root}"))
        ec = expect.get("com0_m")
        if ec is not None:
            dc = float(np.linalg.norm(d.subtree_com[rid] - np.asarray(ec)))
            if dc > COM_TOL_M:
                out.append(_finding("COM_MISMATCH", "error",
                                    f"centre of mass is {dc * 1000:.1f} mm from the declared position", f"body:{root}"))
        ee = expect.get("extent_m")
        if ee is not None and size > 0 and not any(f["code"] == "UNITS_SCALE" for f in out):
            ratio = size / float(np.max(ee))
            if not (0.67 < ratio < 1.5):
                out.append(_finding("EXTENT_MISMATCH", "error",
                                    f"model size {size:.3g} m vs declared {np.max(ee):.3g} m (x{ratio:.2f})", "model"))
        for jn, je in (expect.get("joints") or {}).items():
            try:
                jid = m.joint(jn).id
            except KeyError:
                out.append(_finding("JOINT_MISSING", "error", f"joint '{jn}' not found", f"joint:{jn}"))
                continue
            if "axis" in je:
                a_ = np.asarray(je["axis"], float)
                a_ /= np.linalg.norm(a_)
                cosang = float(np.clip(np.dot(d.xaxis[jid], a_), -1, 1))
                ang = math.degrees(math.acos(cosang))
                if ang > AXIS_TOL_DEG:
                    out.append(_finding("JOINT_AXIS_MISMATCH", "error",
                                        f"joint '{jn}' axis is {np.round(d.xaxis[jid], 3).tolist()} (world), "
                                        f"declared {a_.tolist()} ({ang:.0f} deg off)", f"joint:{jn}"))
            if "range_deg" in je and m.jnt_limited[jid]:
                got = np.degrees(m.jnt_range[jid])
                if np.max(np.abs(got - np.asarray(je["range_deg"]))) > RANGE_TOL_DEG:
                    out.append(_finding("JOINT_RANGE_MISMATCH", "error",
                                        f"joint '{jn}' range is {np.round(got, 1).tolist()} deg, declared "
                                        f"{je['range_deg']} deg", f"joint:{jn}"))
    return out
