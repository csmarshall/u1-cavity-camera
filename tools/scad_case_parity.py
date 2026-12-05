"""
Parity grid for the OpenSCAD case port (scad/elp_case.scad) against CadQuery (cad/elp_16mp_case.py).

Builds each CadQuery part without labels (fonts differ between the tools), exports it with a fine
tessellation, renders the same part from OpenSCAD with -D overrides and compares with
scad_parity.check. Grid: phone x cable_side x fit x floor for base and lid, and
tpu_preload x comb_pitch for the pads. Prints a table of symmetric-difference ratios.

    ~/.venvs/snapmaker-u1-camera-mount/bin/python tools/scad_case_parity.py [--quick] [--log-level DEBUG]
"""
import argparse
import itertools
import logging
import os
import re
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path[:0] = [ROOT + "/cad", ROOT + "/tools"]
import cadquery as cq  # noqa: E402
import elp_16mp_case as case  # noqa: E402
import scad_export  # noqa: E402
import scad_parity  # noqa: E402
import u1_wedge_kit as uk  # noqa: E402

log = logging.getLogger("scad_case_parity")
SCAD = os.path.join(ROOT, "scad", "elp_case.scad")
# Export fine enough that the CadQuery mesh is not the dominant tessellation error
CQ_TOLERANCE, CQ_ANGULAR = 0.005, 0.05
# Per-part tolerance overrides, by part kind ("base", "lid", "tpu"); default is the harness's
TOLERANCES: dict[str, float] = {}


def direct_floor() -> float:
    """Floor of the final kit's case, from u1_wedge_kit.Kit.direct_params (not a copy of its arithmetic)."""
    kit = uk.Kit(uk.KitParams())
    return kit.direct_params("side+Y").floor


def params_for(phone: str, side: int, fit: float, floor: float, **extra: object) -> case.Params:
    """The case Params for one grid point: final-kit scope, labels off."""
    return case.Params(cable_exit="side_end", cable_side=side, protector_phone=phone, fit=fit,
                       floor=floor, model_label=(), **extra)


def defines_for(p: case.Params, part: str, **extra: object) -> dict[str, str]:
    """The -D overrides that make elp_case.scad build `part` for Params `p`, labels off."""
    lit = scad_export.scad_literal
    d = {"case_part": lit(part), "labels": "false", "protector_phone": lit(p.protector_phone),
         "cable_side": lit(p.cable_side), "fit": lit(p.fit), "floor": lit(p.floor)}
    d.update({k: lit(v) for k, v in extra.items()})
    return d


def export_cq(shape: cq.Workplane, path: str) -> None:
    """Fine STL of a CadQuery part."""
    cq.exporters.export(shape, path, tolerance=CQ_TOLERANCE, angularTolerance=CQ_ANGULAR)


def check_scad_uses_fields() -> None:
    """Every Params field the generated file holds is read by elp_case.scad (no dead parameters)."""
    with open(SCAD) as f:
        text = f.read()
    unused = [n for n in scad_export.CASE_FIELDS if not re.search(rf"\b{n}\b", text)]
    if unused:
        raise RuntimeError(f"case_params.scad holds fields elp_case.scad never reads: {unused}")


def run(quick: bool) -> list[tuple]:
    """Run the grid; return rows of (label, ratio, only_cq, only_scad, tolerance, ok)."""
    check_scad_uses_fields()
    floors = {"default": case.Params().floor, "direct": direct_floor()}
    log.info("Floors: %s", floors)
    grid = list(itertools.product(["iphone17pro", "iphone18pro"], [1, -1], [0.2, 0.3, 0.4], floors))
    if quick:
        grid = [g for g in grid if g[2] == 0.3]
    rows: list[tuple] = []
    with tempfile.TemporaryDirectory() as td:
        cq_path = os.path.join(td, "cq.stl")

        def one(label: str, kind: str, shape: cq.Workplane, defines: dict[str, str]) -> None:
            export_cq(shape, cq_path)
            tol = TOLERANCES.get(kind, scad_parity.DEFAULT_TOLERANCE)
            try:
                d = scad_parity.check(cq_path, SCAD, defines, tolerance=1.0)
            except Exception as e:  # keep the grid going; the row reports the failure
                log.error("%s: %s", label, e)
                rows.append((label, float("nan"), 0.0, 0.0, tol, False))
                return
            rows.append((label, d.ratio, d.only_cq, d.only_scad, tol, d.ratio <= tol))

        for phone, side, fit, fl in grid:
            p = params_for(phone, side, fit, floors[fl])
            case.validate(p)
            tag = f"{phone} side{side:+d} fit{fit} floor={fl}"
            one(f"base {tag}", "base", case.build_base(p), defines_for(p, "base"))
            one(f"lid  {tag}", "lid", case.build_lid(p), defines_for(p, "lid"))
        p = params_for("iphone17pro", -1, 0.3, floors["direct"])   # print orientations, as the kit prints them
        one("print_base direct side-1", "base", case.print_base(p, case.build_base(p)), defines_for(p, "print_base"))
        one("print_lid  direct side-1", "lid", case.print_lid(p, case.build_lid(p)), defines_for(p, "print_lid"))
        one("print_tpu  direct side-1", "tpu", case.print_lid(p, case.build_tpu_pads(p)), defines_for(p, "print_tpu"))
        for pre, pitch in itertools.product([0.0, 0.1, 0.3], [2.4, 4.8]):
            p = params_for("iphone17pro", 1, 0.3, floors["default"], tpu_preload=pre, comb_pitch=pitch)
            one(f"tpu  preload{pre} pitch{pitch}", "tpu", case.build_tpu_pads(p),
                defines_for(p, "tpu", tpu_preload=pre, comb_pitch=pitch))
    return rows


def main() -> None:
    """Run the grid, print the table, exit non-zero if any case is over its tolerance."""
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--quick", action="store_true", help="fit 0.3 only")
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "WARNING"))
    a = ap.parse_args()
    logging.basicConfig(level=a.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
                        datefmt="%Y-%m-%dT%H:%M:%S%z")
    rows = run(a.quick)
    print(f"{'case':58s} {'ratio %':>8s} {'only CQ':>9s} {'only SCAD':>10s} {'tol %':>6s}  result")
    for label, ratio, ocq, osc, tol, ok in rows:
        print(f"{label:58s} {100 * ratio:8.3f} {ocq:9.2f} {osc:10.2f} {100 * tol:6.2f}  {'ok' if ok else 'FAIL'}")
    bad = [r for r in rows if not r[5]]
    print(f"\n{len(rows) - len(bad)}/{len(rows)} within tolerance")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
