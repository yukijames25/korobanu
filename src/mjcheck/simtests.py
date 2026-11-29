"""Physics tests run in MuJoCo.

Every test reads only the compiled model and simulation output; the closed-form
answers in `analytic` are computed separately and compared afterwards.

Naming convention the tests rely on (the generator follows it; an external
MJCF must too): free-jointed root body `chassis`, sphere wheels
`wheel_fl/fr/rl/rr` (body, joint, geom and velocity actuator share the name),
hinge joints `shoulder`/`elbow` with position actuators of the same name, and a
site `tool_tip`.
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

from . import analytic

WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
UPHILL = {  # which wheels lose load when the robot tips in that direction
    "forward": ("wheel_rl", "wheel_rr"),
    "backward": ("wheel_fl", "wheel_fr"),
    "left": ("wheel_fr", "wheel_rr"),
    "right": ("wheel_fl", "wheel_rl"),
}
DIRS = {"forward": (1, 0), "backward": (-1, 0), "left": (0, 1), "right": (0, -1)}
G = analytic.G


class SimUnstable(RuntimeError):
    pass


class Rig:
    def __init__(self, model_path, spec):
        self.spec = spec
        self.m = mujoco.MjModel.from_xml_path(str(model_path))
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.root = m.body("chassis").id
        self.wheel_geom = {w: m.geom(w).id for w in WHEELS}
        self.wheel_body = {w: m.body(w).id for w in WHEELS}
        self.wheel_dof = {w: m.jnt_dofadr[m.joint(w).id] for w in WHEELS}
        self.wheel_act = {w: m.actuator(w).id for w in WHEELS}
        self.arm_qadr = [m.jnt_qposadr[m.joint(j).id] for j in ("shoulder", "elbow")]
        self.arm_act = [m.actuator(j).id for j in ("shoulder", "elbow")]
        self.site = m.site("tool_tip").id
        self.free_dof = m.jnt_dofadr[m.body_jntadr[self.root]]
        self.r = float(m.geom_size[self.wheel_geom["wheel_fl"], 0])
        self.mass = float(m.body_subtreemass[self.root])
        self.weight = self.mass * G
        self.dt = float(m.opt.timestep)
        self.friction0 = m.geom_friction.copy()
        self.forcerange0 = m.actuator_forcerange.copy()
        self.gain0 = m.actuator_gainprm.copy()
        self.bias0 = m.actuator_biasprm.copy()
        self.cone0, self.impratio0 = m.opt.cone, m.opt.impratio
        c = spec["chassis"]
        self.z0 = (c["clearance_mm"] + c["size_mm"][2] / 2) / 1000   # spec root height
        self._f6 = np.zeros(6)

    # ---------- helpers
    def restore(self):
        m = self.m
        m.geom_friction[:] = self.friction0
        m.actuator_forcerange[:] = self.forcerange0
        m.actuator_gainprm[:] = self.gain0
        m.actuator_biasprm[:] = self.bias0
        m.opt.cone, m.opt.impratio = self.cone0, self.impratio0
        m.opt.gravity[:] = (0, 0, -G)

    def reset(self, pose_deg):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        q = np.radians(pose_deg)
        for adr, act, v in zip(self.arm_qadr, self.arm_act, q):
            d.qpos[adr] = v
            d.ctrl[act] = v
        mujoco.mj_forward(m, d)

    def step(self, n=1):
        mujoco.mj_step(self.m, self.d, nstep=n)
        if self.d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number:
            raise SimUnstable(f"MuJoCo reported an unstable simulation (bad qacc) at t={self.d.time:.3f} s")

    def to_robot(self, p_world):
        """World point -> robot frame (ground under the tray centre), using qpos0 root pose."""
        d = self.d
        R = d.xmat[self.root].reshape(3, 3)
        return R.T @ (p_world - d.xpos[self.root]) + np.array([0, 0, self.z0])

    def normal_force(self, geoms) -> float:
        m, d = self.m, self.d
        total = 0.0
        for i in range(d.ncon):
            con = d.contact[i]
            if con.geom1 in geoms or con.geom2 in geoms:
                mujoco.mj_contactForce(m, d, i, self._f6)
                total += self._f6[0]
        return total

    def lift(self, wheels) -> float:
        """Smallest wheel-bottom height above the floor among `wheels` (m)."""
        return min(self.d.xpos[self.wheel_body[w], 2] - self.r for w in wheels)

    def lock_wheels(self):
        m = self.m
        for a in self.wheel_act.values():
            m.actuator_forcerange[a] = (-50, 50)
            m.actuator_gainprm[a, 0] = 50.0
            m.actuator_biasprm[a, 2] = -50.0


# ---------------------------------------------------------------- static tests
def mass_com(rig: Rig, pose_deg):
    rig.restore()
    rig.reset(pose_deg)
    com = rig.to_robot(rig.d.subtree_com[rig.root].copy())
    return {"mass_kg": rig.mass, "com_m": com.tolist()}


def reach(rig: Rig, poses):
    """Tool-tip position by forward kinematics at each pose (robot frame)."""
    out = []
    for pose in poses:
        rig.reset(pose)
        out.append({"pose_deg": list(pose), "tip_m": rig.to_robot(rig.d.site_xpos[rig.site].copy()).tolist()})
    return out


def holding_torque(rig: Rig, pose_deg, settle=1.5, avg=0.3):
    rig.restore()
    rig.reset(pose_deg)
    rig.lock_wheels()
    n_settle = int((settle - avg) / rig.dt)
    rig.step(n_settle)
    acc = np.zeros(2)
    n = int(avg / rig.dt)
    for _ in range(n):
        rig.step()
        acc += rig.d.actuator_force[rig.arm_act]
    tau = acc / n
    return {"shoulder": float(tau[0]), "elbow": float(tau[1])}


# ---------------------------------------------------------------- tilt table
def _tilt_run(rig: Rig, direction, pose_deg, friction, start_deg, rate_dps, max_deg=85.0):
    """Ramp the gravity vector (== tilting the table) and log uphill wheel load."""
    m, d = rig.m, rig.d
    rig.restore()
    m.geom_friction[:, 0] = friction
    # Test-rig setting, not a model property: elliptic cones with a high impratio stop
    # the soft-friction creep that otherwise lets lightly loaded wheels slide and the
    # robot yaw on the slope (seen as +1.5..1.8 deg errors sideways with pyramidal cones).
    m.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    m.opt.impratio = 20.0
    rig.reset(pose_deg)
    rig.lock_wheels()
    ex, ey = DIRS[direction]
    up_geoms = {rig.wheel_geom[w] for w in UPHILL[direction]}
    up_wheels = UPHILL[direction]

    def set_angle(th):
        s, c = math.sin(math.radians(th)), math.cos(math.radians(th))
        m.opt.gravity[:] = (G * s * ex, G * s * ey, -G * c)

    set_angle(0.0)
    rig.step(int(0.3 / rig.dt))
    # fast pre-tilt to the start angle, then let it settle
    th = 0.0
    fast = 30.0 * rig.dt
    while th < start_deg:
        th = min(start_deg, th + fast)
        set_angle(th)
        rig.step()
    rig.step(int(0.2 / rig.dt))
    xy0 = d.xpos[rig.root, :2].copy()
    angles, loads = [], []
    inc = rate_dps * rig.dt
    tipped = False
    while th < max_deg:
        th += inc
        set_angle(th)
        rig.step()
        angles.append(th)
        loads.append(rig.normal_force(up_geoms))
        if rig.lift(up_wheels) > 0.005:
            tipped = True
            break
    slid = float(np.linalg.norm(d.xpos[rig.root, :2] - xy0))
    return np.array(angles), np.array(loads), tipped, slid


def tilt(rig: Rig, direction, pose_deg, friction, eps=1e-3):
    """Tip-over angle (deg): the table angle at which the uphill wheels' load reaches zero.

    Coarse ramp (30 deg/s) to find the neighbourhood, then a slow ramp (2 deg/s)
    from 3 deg below it. The reported angle is the last sample where the uphill
    load was still >= eps * weight before the robot tipped."""
    a, f, tipped, slid = _tilt_run(rig, direction, pose_deg, friction, 0.0, 30.0)
    if not tipped:
        return {"angle_deg": None, "tipped": False, "slid_m": slid, "note": "did not tip by 85 deg"}
    coarse = _last_loaded(a, f, eps * rig.weight)
    start = max(0.0, coarse - 3.0)
    a, f, tipped, slid = _tilt_run(rig, direction, pose_deg, friction, start, 2.0, min(85.0, coarse + 10.0))
    if not tipped:
        return {"angle_deg": None, "tipped": False, "slid_m": slid, "note": "fine ramp did not tip"}
    return {"angle_deg": _last_loaded(a, f, eps * rig.weight), "coarse_deg": coarse,
            "tipped": True, "slid_m": slid}


def _last_loaded(angles, loads, thr):
    idx = np.nonzero(loads >= thr)[0]
    if len(idx) == 0:
        return float(angles[0]) if len(angles) else 0.0
    return float(angles[idx[-1]])


# ---------------------------------------------------------------- dynamic tests
def _drive(rig: Rig, pose_deg, v0):
    m, d = rig.m, rig.d
    rig.restore()
    rig.reset(pose_deg)
    rig.step(int(0.3 / rig.dt))
    d.qvel[rig.free_dof] = v0
    w0 = v0 / rig.r
    for w in WHEELS:
        d.qvel[rig.wheel_dof[w]] = w0
        d.ctrl[rig.wheel_act[w]] = w0
    rig.step(int(0.4 / rig.dt))


def _sample(rig: Rig, rear_geoms):
    d = rig.d
    mujoco.mj_subtreeVel(rig.m, d)
    R = d.xmat[rig.root].reshape(3, 3)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
    return (d.time, d.subtree_linvel[rig.root, 0], rig.normal_force(rear_geoms),
            rig.lift(("wheel_rl", "wheel_rr")), tilt)


def brake_ramp(rig: Rig, pose_deg, v0, decel):
    """Drive at v0, then ramp the wheel speed command down at `decel`.

    Measures the achieved deceleration and the rear-axle load in the middle of
    the ramp (quasi-steady), plus the load while cruising."""
    _drive(rig, pose_deg, v0)
    rear = {rig.wheel_geom["wheel_rl"], rig.wheel_geom["wheel_rr"]}
    cruise = [rig.normal_force(rear)]
    for _ in range(100):
        rig.step()
        cruise.append(rig.normal_force(rear))
    t_ramp = v0 / decel
    t0 = rig.d.time
    log = []
    while rig.d.time - t0 < t_ramp + 0.3:
        tt = rig.d.time - t0
        cmd = max(0.0, v0 - decel * tt) / rig.r
        for w in WHEELS:
            rig.d.ctrl[rig.wheel_act[w]] = cmd
        rig.step()
        log.append(_sample(rig, rear))
    log = np.array(log)
    tt = log[:, 0] - t0
    win = (tt > 0.25 * t_ramp) & (tt < 0.75 * t_ramp)
    slope = np.polyfit(tt[win], log[win, 1], 1)[0]
    return {
        "decel_mps2": float(-slope),
        "rear_load_n": float(log[win, 2].mean()),
        "rear_load_cruise_n": float(np.mean(cruise)),
        "max_rear_lift_mm": float(max(0.0, log[:, 3].max()) * 1000),
        "weight_n": rig.weight,
    }


def estop(rig: Rig, pose_deg, v0):
    """Drive at v0, then command zero wheel speed: brakes saturate at their torque limit."""
    _drive(rig, pose_deg, v0)
    rear = {rig.wheel_geom["wheel_rl"], rig.wheel_geom["wheel_rr"]}
    for w in WHEELS:
        rig.d.ctrl[rig.wheel_act[w]] = 0.0
    t0 = rig.d.time
    log, rear_surface = [], []
    rdofs = [rig.wheel_dof["wheel_rl"], rig.wheel_dof["wheel_rr"]]
    while rig.d.time - t0 < 1.5:
        rig.step()
        log.append(_sample(rig, rear))
        rear_surface.append(float(np.mean(rig.d.qvel[rdofs])) * rig.r)
    log = np.array(log)
    v = log[:, 1]
    moving = v > 0.2 * v0
    rs = np.array(rear_surface)
    skid = bool(moving.any() and np.median(rs[moving] / v[moving]) < 0.5)
    tt = log[:, 0] - t0
    if moving.sum() > 20:
        sel = moving & (tt > 0.02)
        decel = float(-np.polyfit(tt[sel], v[sel], 1)[0])
    else:
        decel = float("nan")
    k = 10   # 10 ms finite difference for the peak
    peak = float(np.max(-(v[k:] - v[:-k]) / (tt[k:] - tt[:-k])))
    return {
        "decel_mps2": decel,
        "peak_decel_mps2": peak,
        "min_rear_load_n": float(log[:, 2].min()),
        "max_rear_lift_mm": float(max(0.0, log[:, 3].max()) * 1000),
        "max_tilt_deg": float(log[:, 4].max()),
        "rear_skid": skid,
        "stop_time_s": float(tt[np.argmax(v < 0.01)]) if (v < 0.01).any() else None,
    }


# ---------------------------------------------------------------- all tests
def reach_poses(spec):
    a = spec["arm"]
    cand = [tuple(a["pose_deg"]), (0, 0), (45, -45), (90, 0), (30, 60), (60, -90)]
    s, e = a["shoulder_range_deg"], a["elbow_range_deg"]
    out = []
    for p in cand:
        if s[0] <= p[0] <= s[1] and e[0] <= p[1] <= e[1] and list(p) not in [list(x) for x in out]:
            out.append(p)
    return out


def run_all(model_path, spec) -> dict:
    rig = Rig(model_path, spec)
    pose = spec["arm"]["pose_deg"]
    t = spec["tests"]
    tests = {
        "mass_com": lambda: mass_com(rig, pose),
        "reach": lambda: reach(rig, reach_poses(spec)),
        "torque": lambda: holding_torque(rig, pose),
        "tilt": lambda: {k: tilt(rig, k, pose, t["tilt_friction"]) for k in DIRS},
        "brake": lambda: brake_ramp(rig, pose, t["brake_speed_mps"], t["brake_decel_mps2"]),
        "estop": lambda: estop(rig, pose, t["brake_speed_mps"]),
    }
    res, errors = {}, []
    for name, fn in tests.items():
        try:
            res[name] = fn()
        except SimUnstable as e:
            errors.append(f"{name}: {e}")
            rig.d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number = 0
    rig.restore()
    if errors:
        res["errors"] = errors
    return res
