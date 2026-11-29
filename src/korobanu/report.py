"""Single-file HTML (+ JSON) report."""
from __future__ import annotations

import html
import json
import math
from pathlib import Path

import numpy as np

CSS = """
:root{--bg:#f7f7f5;--panel:#fff;--ink:#1d2125;--muted:#5d6670;--line:#e2e4e7;--ok:#1f7a4d;--okbg:#e5f4ec;
--bad:#b3261e;--badbg:#fbe9e7;--warn:#8a5a00;--warnbg:#fdf3dc;--accent:#2754c5}
@media (prefers-color-scheme:dark){:root{--bg:#14171a;--panel:#1c2024;--ink:#e6e8ea;--muted:#9aa3ad;--line:#2c3238;
--ok:#5fd39a;--okbg:#173527;--bad:#ff8a80;--badbg:#3d1d1b;--warn:#ffcc66;--warnbg:#3a2f14;--accent:#8fb0ff}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);
font:14px/1.5 system-ui,-apple-system,"Segoe UI","Hiragino Sans","Yu Gothic UI",sans-serif}
main{max-width:1180px;margin:0 auto;padding:28px 16px 60px}
h1{font-size:24px;margin:0 0 4px}h2{font-size:17px;margin:34px 0 8px}p.sub{color:var(--muted);margin:0 0 18px}
.tiles{display:grid;grid-template-columns:repeat(auto-fit,minmax(165px,1fr));gap:12px}
.tile{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:14px 16px}
.tile .k{color:var(--muted);font-size:12px;text-transform:uppercase;letter-spacing:.04em}
.tile .v{font-size:26px;font-weight:650;margin-top:2px;font-variant-numeric:tabular-nums}
.tile .d{color:var(--muted);font-size:12.5px}
.wrap{overflow-x:auto;background:var(--panel);border:1px solid var(--line);border-radius:10px}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}
th,td{padding:6px 9px;border-bottom:1px solid var(--line);text-align:right;white-space:nowrap}
th{font-size:12px;color:var(--muted);font-weight:600;background:var(--panel);position:sticky;top:0}
td.l,th.l{text-align:left}tr:last-child td{border-bottom:0}
.pill{display:inline-block;padding:1px 8px;border-radius:99px;font-size:12px;font-weight:600}
.ok{color:var(--ok);background:var(--okbg)}.bad{color:var(--bad);background:var(--badbg)}.warn{color:var(--warn);background:var(--warnbg)}
.mut{color:var(--muted)}.small{font-size:12.5px}
td.msg{white-space:normal;text-align:left;max-width:560px}
.note{color:var(--muted);font-size:12.5px;margin-top:8px}
code{font-family:ui-monospace,Consolas,monospace;font-size:12.5px}
"""


def _e(s) -> str:
    return html.escape(str(s))


def _pill(ok, yes="pass", no="FAIL"):
    return f'<span class="pill {"ok" if ok else "bad"}">{yes if ok else no}</span>'


def _num(v, nd=2):
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return '<span class="mut">-</span>'
    return f"{v:.{nd}f}"


def _check(r, cid):
    return next((c for c in r["checks"] if c["id"] == cid), None)


def _cell_pair(c, nd=2, scale=1.0, err_nd=2, err_scale=1.0, err_unit=""):
    if c is None:
        return '<td class="mut">-</td>' * 3
    a = c["analytic"] * scale if isinstance(c["analytic"], (int, float)) else None
    s = c["sim"] * scale if isinstance(c["sim"], (int, float)) else None
    e = c["error"] * err_scale if c["error"] is not None else None
    cls = "" if c["pass"] else ' class="bad"'
    return f"<td>{_num(a, nd)}</td><td>{_num(s, nd)}</td><td{cls}>{_num(e, err_nd)}{err_unit}</td>"


def _verification_table(results):
    rows = []
    for r in results:
        tips = [_check(r, f"tip_{k}") for k in ("forward", "backward", "left", "right")]
        worst_tip = max((c for c in tips if c), key=lambda c: c["error"] if c["error"] is not None else 1e9)
        tf = _check(r, "tip_forward")
        rows.append(
            f'<tr><td class="l"><b>{_e(r["name"])}</b></td><td class="l small mut">{_e(r["description"])}</td>'
            + _cell_pair(tf)
            + f'<td{"" if worst_tip["pass"] else " class=bad"}>{_num(worst_tip["error"], 2)}</td>'
            + _cell_pair(_check(r, "reach"), 1, 1, 4)
            + _cell_pair(_check(r, "torque_shoulder"), 3, 1, 3, 100, " %")
            + _cell_pair(_check(r, "mass"), 3, 1, 3, 100, " %")
            + f'<td>{_num(_check(r, "com")["error"], 4) if _check(r, "com") else "-"}</td>'
            + f'<td>{_num(_check(r, "brake_load")["error"] * 100, 3) if _check(r, "brake_load") else "-"} %</td>'
            + f'<td>{_pill(r["verified"])}</td></tr>')
    head = ("<tr><th class=l>variant</th><th class=l>design</th>"
            "<th>tip fwd<br>analytic °</th><th>tip fwd<br>sim °</th><th>err °</th><th>worst of 4<br>dirs, err °</th>"
            "<th>reach<br>analytic mm</th><th>reach<br>sim mm</th><th>tip pos<br>err mm</th>"
            "<th>shoulder τ<br>analytic N·m</th><th>shoulder τ<br>sim N·m</th><th>err</th>"
            "<th>mass<br>spec kg</th><th>mass<br>model kg</th><th>err</th><th>CoM<br>err mm</th>"
            "<th>brake load<br>err (of W)</th><th>verified</th></tr>")
    return f'<div class="wrap"><table>{head}{"".join(rows)}</table></div>'


def _dynamic_table(results):
    rows = []
    for r in results:
        e, p = r["sim"].get("estop", {}), r["analytic"]["estop"]
        bl = _check(r, "brake_load")
        dc, lf = _check(r, "estop_decel"), _check(r, "estop_lift")
        lifted = e.get("max_rear_lift_mm", 0) > 1.0
        rows.append(
            f'<tr><td class="l"><b>{_e(r["name"])}</b></td>'
            f'<td>{_num(bl["analytic"] if bl else None)}</td><td>{_num(bl["sim"] if bl else None)}</td>'
            f'<td>{_num(r["analytic"]["lift_decel_mps2"])}</td>'
            f'<td>{_num(p["decel_mps2"])}</td><td>{_num(e.get("decel_mps2"))}</td>'
            f'<td{"" if (dc and dc["pass"]) else " class=warn"}>{_num(dc["error"] * 100 if dc and dc["error"] is not None else None, 1)} %</td>'
            f'<td>{_num(e.get("peak_decel_mps2"))}</td>'
            f'<td>{"yes" if e.get("rear_skid") else "no"}</td>'
            f'<td>{"yes" if p["lift_predicted"] else "no"}</td>'
            f'<td>{_num(e.get("max_rear_lift_mm"), 1)}</td><td>{_num(e.get("max_tilt_deg"), 1)}</td>'
            f'<td>{_pill(lf and lf["pass"], "agree", "differ")}</td></tr>')
    head = ("<tr><th class=l>variant</th><th>rear load @ramp<br>analytic N</th><th>sim N</th>"
            "<th>lift decel<br>quasi-static m/s²</th><th>e-stop decel<br>predicted m/s²</th><th>sim m/s²</th><th>diff</th>"
            "<th>peak decel<br>sim m/s²</th><th>rear wheels<br>skid (sim)</th><th>lift<br>predicted</th>"
            "<th>rear lift<br>sim mm</th><th>max tilt<br>sim °</th><th>lift verdict</th></tr>")
    return f'<div class="wrap"><table>{head}{"".join(rows)}</table></div>'


def _design_table(results):
    def key(r):
        mt = _check(r, "req_tip")
        rc = _check(r, "req_reach")
        return (not r["design_ok"], -(rc["sim"] if rc else 0), -(mt["sim"] if mt else 0))
    rows = []
    for rank, r in enumerate(sorted(results, key=key), 1):
        cells = []
        for cid, nd in (("req_tip", 1), ("req_reach", 0), ("req_torque", 2), ("req_estop", 1)):
            c = _check(r, cid)
            if c is None:
                cells.append('<td class="mut">-</td>')
            else:
                cells.append(f'<td><span class="pill {"ok" if c["pass"] else "bad"}">{_num(c["sim"], nd)}</span></td>')
        rows.append(f'<tr><td>{rank}</td><td class="l"><b>{_e(r["name"])}</b></td>'
                    f'<td class="l small mut">{_e(r["description"])}</td>{"".join(cells)}'
                    f'<td>{_pill(r["design_ok"], "meets all", "no")}</td>'
                    f'<td>{_pill(r["audit_ok"], "clean", str(len(r["audit"])) + " findings")}</td></tr>')
    req = results[0]["checks"] if results else []
    lbl = {c["id"]: c["label"] for c in req if c["kind"] == "design"}
    head = ("<tr><th>#</th><th class=l>variant</th><th class=l>design</th>"
            + "".join(f"<th>{_e(lbl.get(k, k))}</th>" for k in ("req_tip", "req_reach", "req_torque", "req_estop"))
            + "<th>requirements</th><th>audit</th></tr>")
    return f'<div class="wrap"><table>{head}{"".join(rows)}</table></div>'


def _defect_table(defects):
    rows = []
    for dd in defects:
        codes = sorted({f["code"] for f in dd["findings"]})
        msgs = "<br>".join(f'<code>{_e(f["code"])}</code> {_e(f["message"])}' for f in dd["findings"]) or "-"
        vfail = ", ".join(dd.get("verify_failed", [])) or "-"
        rows.append(f'<tr><td class="l"><b>{_e(dd["id"])}</b></td><td class="l msg">{_e(dd["description"])}</td>'
                    f'<td class="l"><code>{_e(dd["expect_code"])}</code></td>'
                    f'<td>{_pill(dd["detected"], "detected", "MISSED")}</td>'
                    f'<td class="l msg small">{msgs}</td><td class="l small">{_e(vfail)}</td></tr>')
    head = ("<tr><th class=l>fixture</th><th class=l>planted defect</th><th class=l>expected check</th>"
            "<th>result</th><th class=l>audit findings</th><th class=l>sim checks that also failed</th></tr>")
    return f'<div class="wrap"><table>{head}{"".join(rows)}</table></div>'


def render_html(results, defects=None, meta=None) -> str:
    meta = meta or {}
    n = len(results)
    nv = sum(r["verified"] for r in results)
    nd = sum(r["design_ok"] for r in results)
    na = sum(len(r["audit"]) for r in results)
    tip_err = max((c["error"] for r in results for c in r["checks"]
                   if c["id"].startswith("tip_") and c["error"] is not None), default=float("nan"))
    tq_err = max((c["error"] for r in results for c in r["checks"]
                  if c["id"].startswith("torque_")), default=float("nan"))
    tiles = [
        ("Verification", f"{nv}/{n}", "variants where every MuJoCo result matched its closed-form answer"),
        ("Worst tip-over error", f"{tip_err:.2f}°", "tolerance 1.0° (4 directions per variant)"),
        ("Worst torque error", f"{tq_err * 100:.3f} %", "tolerance 2 %"),
        ("Meets requirements", f"{nd}/{n}", "design verdict from simulated values"),
        ("Audit findings (clean)", f"{na}", "false alarms on the clean variants"),
    ]
    if defects is not None:
        tiles.append(("Planted defects", f"{sum(d['detected'] for d in defects)}/{len(defects)}", "detected by the audit"))
    tiles_html = "".join(f'<div class="tile"><div class="k">{_e(k)}</div><div class="v">{_e(v)}</div>'
                         f'<div class="d">{_e(d)}</div></div>' for k, v, d in tiles)
    sub = " · ".join(_e(x) for x in [f"MuJoCo {meta.get('mujoco', '?')}", f"{n} variants",
                                       f"{meta.get('seconds', 0):.1f} s total" if meta.get("seconds") else ""] if x)
    parts = [
        f"<!doctype html><html lang='en'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
        f"<title>korobanu report</title><style>{CSS}</style></head><body><main>",
        "<h1>korobanu — design verification report</h1>",
        f"<p class='sub'>{sub}</p>",
        f"<div class='tiles'>{tiles_html}</div>",
        "<h2>1. Simulation vs closed-form answer</h2>",
        _verification_table(results),
        "<p class='note'>Tip-over: tilt-table test (gravity vector ramped at 2°/s after a coarse pass; angle where the "
        "uphill wheels' load reaches zero) vs atan(d/h). Reach: forward kinematics of the compiled model at up to 6 poses vs "
        "link geometry. Torque: position servo holding the test pose, averaged after settling, vs Σ m·g·r. "
        "Brake load: rear-axle normal force during a 0.5 m/s² ramp vs moment balance incl. wheel spin inertia.</p>",
        "<h2>2. Dynamic test: braking and emergency stop</h2>",
        _dynamic_table(results),
        "<p class='note'>The e-stop prediction is quasi-static (axle-load transfer + wheel lock-up) and is not an exact "
        "answer; differences come from transients, wheel hop and skidding, which only the simulation captures.</p>",
        "<h2>3. Design ranking against requirements</h2>",
        _design_table(results),
    ]
    if defects is not None:
        parts += ["<h2>4. Planted-defect fixtures (audit)</h2>", _defect_table(defects)]
    parts.append("</main></body></html>")
    return "".join(parts)


def _jsonable(o):
    if isinstance(o, dict):
        return {k: _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    return o


def write(out_dir, results, defects=None, meta=None):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    data = {"meta": meta or {}, "variants": results, "defects": defects}
    (out / "report.json").write_text(json.dumps(_jsonable(data), indent=1, ensure_ascii=False), encoding="utf-8")
    (out / "report.html").write_text(render_html(results, defects, meta), encoding="utf-8")
    return out / "report.html"
