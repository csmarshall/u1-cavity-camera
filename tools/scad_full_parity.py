#!/usr/bin/env python3
"""
Parity of the OpenSCAD Customizer front end (scad/u1_camera_kit.scad) against CadQuery, part by part,
exactly as a user exports them: every printable part in its print orientation, through the front end's
own dropdowns, for every pose-table row (or an even spread of N rows).

This is the end-to-end check of the port: it covers what the per-file parity runs cannot, namely the
case + wedge fusion (case_base() with kit_wedge_case_frame(), i.e. the table's inverse matrix), the
front end's variable overrides (phone, fit, thick floor, cable side) and the print orientations.
Labels are off on both sides (the two tools' fonts differ).

A pass shows the SCAD export matches the CadQuery part for the same settings. It does not show either
matches the real board or printer: the CadQuery checks behind each pose-table row and the test prints do.

Usage:
    python3 tools/scad_full_parity.py [--cache scad/.pose_cache] [--rows all|N] [--jobs N]
"""
import argparse
import concurrent.futures as cf
import logging
import multiprocessing
import os
import sys
import tempfile
import time
from dataclasses import replace
from typing import Dict, List, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(ROOT, "cad")]

import cadquery as cq  # noqa: E402

import elp_16mp_case as case  # noqa: E402
import scad_kit_parity as skp  # noqa: E402
import scad_parity  # noqa: E402
import scad_pose_table as spt  # noqa: E402
import u1_wedge_kit as uk  # noqa: E402

log = logging.getLogger("scad_full_parity")
FRONT = os.path.join(ROOT, "scad", "u1_camera_kit.scad")
# TPU pad settings the front end offers (its pad_preload / finger_pitch dropdowns), checked on one row
PAD_GRID = [(pre, pitch) for pre in (0.05, 0.1, 0.2, 0.3) for pitch in (2.4, 4.8)]


def cq_parts(row: Dict, pad: Tuple[float, float] | None = None) -> Dict[str, cq.Workplane]:
    """CadQuery's print-orientation parts for a table row, labels off (as build_direct_pose writes them)."""
    key = tuple(row["key"])
    p = row["pose"]
    angle = p["angle"]
    kit = spt.kit_for_pose(key, (angle, p["dy"], p["dz"], p["shift"]))
    vname, rot = spt.split_case(kit)
    kit.variants = {k: replace(v, model_label=()) for k, v in kit.variants.items()}
    cp = kit.direct_params(vname)
    if pad is None:
        body, _ = uk.build_case_wedge(kit, vname, rot, angle)
        out = {"case_wedge": case.print_base(cp, body), "lid": case.print_lid(cp, case.build_lid(cp)),
               "lid_tpu": case.print_lid(cp, case.build_tpu_pads(cp)),
               "wall_plate": uk.Kit.print_back_down(kit.build_shoe_plate(), 0.0)}
        for t in (5.0, 10.0):
            kit.spacer_t = t
            out[f"spacer_{t:g}"] = kit.print_spacer(kit.build_spacer())
        return out
    pp = replace(cp, tpu_preload=pad[0], comb_pitch=pad[1])
    return {f"lid_tpu_pre{pad[0]:g}_pitch{pad[1]:g}": case.print_lid(pp, case.build_tpu_pads(pp))}


def defines(row: Dict, part: str, pad: Tuple[float, float] | None = None) -> Dict[str, str]:
    """The front end's Customizer values for a row and part."""
    phone, spacer, rail_clear, fit = row["key"]
    d = {"part": f'"{part}"', "phone": f'"{phone}"', "mount_spacer": f"{spacer:g}", "slot_clearance": f"{rail_clear:g}",
         "board_fit": f"{fit:g}", "engrave_labels": "false"}
    if pad is not None:
        d["pad_preload"], d["finger_pitch"] = f"{pad[0]:g}", f"{pad[1]:g}"
    return d


def parity_row(row: Dict, tolerance: float, pad: Tuple[float, float] | None = None) -> Dict:
    """Ratios for every front-end part of one row (or one TPU pad setting): {part: {ratio, only_cq, only_scad} | {error}}."""
    t0 = time.time()
    out: Dict[str, Dict] = {}
    with tempfile.TemporaryDirectory() as td:
        for name, shape in cq_parts(row, pad).items():
            scad_part = "lid_tpu" if name.startswith("lid_tpu") else name
            try:
                cq_stl = os.path.join(td, f"{name}_cq.stl")
                skp._export(shape, cq_stl)
                d = scad_parity.check(cq_stl, FRONT, defines(row, scad_part, pad), tolerance=1.0)
                out[name] = {"ratio": d.ratio, "only_cq": d.only_cq, "only_scad": d.only_scad}
            except Exception as e:  # report every part, not just the first failure
                out[name] = {"error": f"{type(e).__name__}: {e}"}
    return {"key": row["key"], "parts": out, "seconds": time.time() - t0}


def _worker(job: Tuple[Dict, float, Tuple[float, float] | None]) -> Dict:
    logging.basicConfig(level=os.environ.get("LOG_LEVEL", "WARNING"),
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s", datefmt="%Y-%m-%dT%H:%M:%S%z")
    return parity_row(*job)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--cache", default=os.path.join(ROOT, "scad", ".pose_cache"),
                    help="pose-table row cache (the data scad/poses.scad was generated from)")
    ap.add_argument("--rows", default="all", help="'all', or N rows spread evenly over the table")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--tolerance", type=float, default=scad_parity.DEFAULT_TOLERANCE)
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"))
    a = ap.parse_args()
    os.environ["LOG_LEVEL"] = a.log_level
    logging.basicConfig(level=a.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
                        datefmt="%Y-%m-%dT%H:%M:%S%z")
    rows = skp.load_rows(a.cache)
    if not rows:
        raise SystemExit(f"no rows in {a.cache}: run cad/scad_pose_table.py first")
    if a.rows != "all":
        n = int(a.rows)
        rows = [rows[int(i * len(rows) / n)] for i in range(n)]
    jobs: List[Tuple[Dict, float, Tuple[float, float] | None]] = [(r, a.tolerance, None) for r in rows]
    jobs += [(rows[0], a.tolerance, pad) for pad in PAD_GRID]
    log.info("%d rows + %d pad settings on %d processes", len(rows), len(PAD_GRID), a.jobs)
    ctx = multiprocessing.get_context("spawn")
    failures: List[str] = []
    worst: Dict[str, float] = {}
    with cf.ProcessPoolExecutor(max_workers=a.jobs, mp_context=ctx) as ex:
        for r in ex.map(_worker, jobs):
            tag = spt.key_tag(tuple(r["key"]))
            cells = []
            for name, c in sorted(r["parts"].items()):
                if "error" in c:
                    failures.append(f"{tag} {name}: {c['error'][:300]}")
                    cells.append(f"{name} ERROR")
                    continue
                kind = "lid_tpu" if name.startswith("lid_tpu") else name
                worst[kind] = max(worst.get(kind, 0.0), c["ratio"])
                cells.append(f"{name} {100 * c['ratio']:.3f}%")
                if c["ratio"] > a.tolerance:
                    failures.append(f"{tag} {name}: {100 * c['ratio']:.3f}% (only CQ {c['only_cq']:.2f}, "
                                    f"only SCAD {c['only_scad']:.2f} mm^3)")
            log.info("%s (%.0f s): %s", tag, r["seconds"], ", ".join(cells))
    print("\nworst per part:")
    for name, w in sorted(worst.items()):
        print(f"  {name:<14} {100 * w:.3f}%")
    print(f"tolerance {100 * a.tolerance:.2f}%; {len(jobs)} jobs; {len(failures)} failures")
    for f in failures:
        print("FAIL", f)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
