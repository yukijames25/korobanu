"""korobanu command line.

  korobanu gen SPEC -o DIR              spec -> model.xml + tray.stl
  korobanu variants -o DIR              write the 24 stand-in design specs
  korobanu test SPEC [--model XML]      run the MuJoCo tests, compare with closed-form answers
  korobanu audit XML [--spec SPEC]      static audit for CAD-export pitfalls
  korobanu sweep SPEC... -o DIR         gen + test + audit many specs, write report.html/json
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import mujoco

from . import __version__, audit, generate, report, variants, verify
from .spec import SpecError, load_spec


def _specs_from(args_specs):
    paths = []
    for s in args_specs:
        p = Path(s)
        if p.is_dir():
            paths += sorted(list(p.glob("*.yaml")) + list(p.glob("*.yml")) + list(p.glob("*.json")))
        else:
            paths.append(p)
    return paths


def _fmt(v, nd=3):
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, (int, float)):
        return f"{v:.{nd}f}"
    if isinstance(v, list):
        return "[" + ", ".join(_fmt(x, 4) for x in v) + "]"
    return "-" if v is None else str(v)


def print_result(r, file=sys.stdout):
    print(f"\n== {r['name']}  {r['description']}", file=file)
    for c in r["checks"]:
        mark = "ok  " if c["pass"] else ("WARN" if c["kind"] == "predict" else "FAIL")
        err = "" if c["error"] is None else f"  err {_fmt(c['error'], 4)} {c['unit']} (tol {c['tol']})"
        print(f"  [{mark}] {c['kind']:<7} {c['label']:<52} analytic {_fmt(c['analytic'])}  sim {_fmt(c['sim'])}{err}",
              file=file)
    for f in r["audit"]:
        print(f"  [{f['severity'].upper():4}] audit   {f['code']}: {f['message']}", file=file)
    for e in r["errors"]:
        print(f"  [ERR ] {e}", file=file)
    print(f"  verified={r['verified']}  design_ok={r['design_ok']}  audit_clean={r['audit_ok']}  "
          f"({r['seconds']:.2f} s)", file=file)


def check_fixture(fdir, with_sim=True) -> dict:
    """Audit one planted-defect fixture directory (defect.json + spec.yaml + model.xml)."""
    fdir = Path(fdir)
    meta = json.loads((fdir / "defect.json").read_text(encoding="utf-8"))
    spec = load_spec(fdir / "spec.yaml")
    findings = audit.audit(fdir / "model.xml", generate.expectations(spec))
    out = dict(meta, findings=findings, detected=any(f["code"] == meta["expect_code"] for f in findings))
    if with_sim:
        try:
            r = verify.verify(spec, fdir / "model.xml", with_audit=False)
            out["verify_failed"] = [c["id"] for c in r["checks"] if c["kind"] == "verify" and not c["pass"]]
            out["sim_errors"] = r["errors"][:1]
        except Exception as e:  # noqa: BLE001
            out["verify_failed"] = [f"simulation crashed: {e!r}"]
    return out


def sweep(spec_paths, out_dir, fixtures=None, quiet=False):
    out = Path(out_dir)
    t0 = time.perf_counter()
    results = []
    for p in spec_paths:
        spec = load_spec(p)
        model = generate.write_model(spec, out / "models" / spec["name"])
        r = verify.verify(spec, model)
        results.append(r)
        if not quiet:
            flag = "verified" if r["verified"] else "VERIFICATION FAILED"
            print(f"{spec['name']:<6} {flag:<20} design_ok={r['design_ok']!s:<5} audit={len(r['audit'])} "
                  f"({r['seconds']:.2f} s)")
    sweep_s = time.perf_counter() - t0
    defects = None
    if fixtures:
        defects = [check_fixture(d) for d in sorted(Path(fixtures).iterdir()) if (d / "defect.json").exists()]
    meta = {"mujoco": mujoco.__version__, "korobanu": __version__, "seconds": sweep_s, "n": len(results)}
    html = report.write(out, results, defects, meta)
    return results, defects, meta, html


def main(argv=None):
    ap = argparse.ArgumentParser(prog="korobanu", description="Verify MuJoCo robot designs against closed-form answers.")
    ap.add_argument("--version", action="version", version=f"korobanu {__version__} (MuJoCo {mujoco.__version__})")
    sub = ap.add_subparsers(dest="cmd", required=True)

    g = sub.add_parser("gen", help="generate MJCF + STL from a spec")
    g.add_argument("spec")
    g.add_argument("-o", "--out", required=True)

    v = sub.add_parser("variants", help="write the 24 stand-in design specs")
    v.add_argument("-o", "--out", required=True)

    t = sub.add_parser("test", help="run MuJoCo tests and compare with closed-form answers")
    t.add_argument("spec")
    t.add_argument("--model", help="test this MJCF instead of generating one from the spec")
    t.add_argument("--out", default=None, help="where to generate the model (default: build/<name>)")
    t.add_argument("--json", help="write the full result as JSON")
    t.add_argument("--no-audit", action="store_true")

    a = sub.add_parser("audit", help="static audit of an MJCF file")
    a.add_argument("model")
    a.add_argument("--spec", help="design spec: also check mass, CoM, size and joint axes/ranges against it")
    a.add_argument("--json", help="write findings as JSON")

    s = sub.add_parser("sweep", help="gen + test + audit many specs and write an HTML/JSON report")
    s.add_argument("specs", nargs="+", help="spec files or directories")
    s.add_argument("-o", "--out", required=True)
    s.add_argument("--fixtures", help="directory of planted-defect fixtures to include in the report")

    args = ap.parse_args(argv)
    try:
        if args.cmd == "gen":
            spec = load_spec(args.spec)
            print(generate.write_model(spec, args.out))
            return 0
        if args.cmd == "variants":
            for p in variants.write_variants(args.out):
                print(p)
            return 0
        if args.cmd == "test":
            spec = load_spec(args.spec)
            model = Path(args.model) if args.model else generate.write_model(
                spec, Path(args.out or Path("build") / spec["name"]))
            r = verify.verify(spec, model, with_audit=not args.no_audit)
            print_result(r)
            if args.json:
                Path(args.json).write_text(json.dumps(report._jsonable(r), indent=1), encoding="utf-8")
            return 0 if r["verified"] else 1
        if args.cmd == "audit":
            exp = generate.expectations(load_spec(args.spec)) if args.spec else None
            fs = audit.audit(args.model, exp)
            for f in fs:
                print(f"[{f['severity'].upper():5}] {f['code']}: {f['message']}")
            print(f"{len(fs)} finding(s)" if fs else "no findings")
            if args.json:
                Path(args.json).write_text(json.dumps(fs, indent=1), encoding="utf-8")
            return 1 if fs else 0
        if args.cmd == "sweep":
            results, defects, meta, html = sweep(_specs_from(args.specs), args.out, args.fixtures)
            nv = sum(r["verified"] for r in results)
            print(f"\n{nv}/{len(results)} verified, {sum(r['design_ok'] for r in results)} meet requirements, "
                  f"{meta['seconds']:.1f} s -> {html}")
            if defects is not None:
                print(f"planted defects detected: {sum(d['detected'] for d in defects)}/{len(defects)}")
            return 0 if nv == len(results) else 1
    except SpecError as e:
        print(f"spec error: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
