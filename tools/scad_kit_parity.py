#!/usr/bin/env python3
"""
Parity of the OpenSCAD mount parts (scad/kit.scad) against CadQuery, over the pose table (scad/poses.scad).

For every table row (or a subset): the wall plate, the 5 and 10 mm spacers (world frame and as printed),
and the wedge in the world frame. CadQuery rebuilds each part from the row's pose with the same code the
kit uses (Kit.build_shoe_plate / build_spacer / print_spacer / build_wedge); OpenSCAD builds it from the
table row. The ratio is the symmetric-difference volume over the CadQuery volume (tools/scad_parity.py).

A pass shows the SCAD copy matches CadQuery for the same pose; it says nothing about whether the pose is
right (that is what the checks behind the table are for), and the table's matrices are shared by both sides
only for the wedge's frame, which is why the row's m_case/m_pose are also probed in scad_pose_table.

Usage:
    python3 tools/scad_kit_parity.py --cache DIR [--rows all|N] [--jobs N] [--tolerance 0.005]
"""
import argparse
import concurrent.futures as cf
import glob
import json
import logging
import multiprocessing
import os
import sys
import tempfile
import time
from typing import Dict, List, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(ROOT, "cad")]

import cadquery as cq  # noqa: E402

import scad_parity  # noqa: E402
import scad_pose_table as spt  # noqa: E402
import u1_wedge_kit as uk  # noqa: E402

log = logging.getLogger("scad_kit_parity")
KIT_SCAD = os.path.join(ROOT, "scad", "kit.scad")


def _export(shape: cq.Workplane, path: str) -> None:
    cq.exporters.export(shape, path, tolerance=0.005, angularTolerance=0.05)


def _scad_defines(row: Dict, part: str, t: Optional[float] = None) -> Dict[str, str]:
    phone, spacer, rail_clear, fit = row["key"]
    d = {"kit_part": f'"{part}"', "kit_phone": f'"{phone}"', "kit_spacer_mm": f"{spacer:g}", "kit_rail_clear": f"{rail_clear:g}",
         "kit_fit": f"{fit:g}"}
    if t is not None:
        d["kit_spacer_t"] = f"{t:g}"
    return d


def parity_row(row: Dict, tolerance: float) -> Dict[str, Dict]:
    """Ratios for every part of one row: {part: {ratio, only_cq, only_scad}} (errors become {error})."""
    key = tuple(row["key"])
    p = row["pose"]
    pose = (p["angle"], p["dy"], p["dz"], p["shift"])
    kit = spt.kit_for_pose(key, pose)
    out: Dict[str, Dict] = {}
    with tempfile.TemporaryDirectory() as td:
        def one(name: str, shape: cq.Workplane, part: str, t: Optional[float] = None) -> None:
            cq_stl, sc_stl = os.path.join(td, f"{name}_cq.stl"), os.path.join(td, f"{name}_scad.stl")
            try:
                _export(shape, cq_stl)
                scad_parity.run_openscad(KIT_SCAD, sc_stl, _scad_defines(row, part, t))
                d = scad_parity.compare(cq_stl, sc_stl)
                out[name] = {"ratio": d.ratio, "only_cq": d.only_cq, "only_scad": d.only_scad, "vol": d.vol_cq}
            except Exception as e:  # report every part, not just the first failure
                out[name] = {"error": f"{type(e).__name__}: {e}"}

        plate = kit.build_shoe_plate()
        one("plate", plate, "wall_plate")
        one("plate_print", uk.Kit.print_back_down(plate, 0.0), "wall_plate_print")
        for t in sorted(set(kit.kp.spacer_kit)):
            kit.spacer_t = t
            sp = kit.build_spacer()
            one(f"spacer{t:g}", sp, "spacer", t)
            one(f"spacer{t:g}_print", kit.print_spacer(sp), "spacer_print", t)
        kit.spacer_t = key[1]
        one("wedge_world", kit.build_wedge(p["angle"]), "wedge_world")
    return out


def _worker(row: Dict, tolerance: float) -> Dict:
    logging.basicConfig(level=os.environ.get("LOG_LEVEL", "WARNING"),
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s", datefmt="%Y-%m-%dT%H:%M:%S%z")
    t0 = time.time()
    res = parity_row(row, tolerance)
    return {"key": row["key"], "parts": res, "seconds": time.time() - t0}


def load_rows(cache: str) -> List[Dict]:
    """The passing rows from the pose table's JSON cache (the data scad/poses.scad was generated from)."""
    rows = []
    for path in sorted(glob.glob(os.path.join(cache, "row_*.json"))):
        with open(path) as fh:
            r = json.load(fh)
        if r["ok"]:
            rows.append(r["row"])
    return rows


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--cache", required=True, help="pose-table row cache dir (scad_pose_table.py --cache)")
    ap.add_argument("--rows", default="all", help="'all', or N: every row first, then evenly spread N of them")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--tolerance", type=float, default=scad_parity.DEFAULT_TOLERANCE)
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"))
    a = ap.parse_args()
    os.environ["LOG_LEVEL"] = a.log_level
    logging.basicConfig(level=a.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
                        datefmt="%Y-%m-%dT%H:%M:%S%z")
    rows = load_rows(a.cache)
    if a.rows != "all":
        n = int(a.rows)
        rows = [rows[int(i * len(rows) / n)] for i in range(n)]
    log.info("%d rows on %d processes", len(rows), a.jobs)
    results = []
    ctx = multiprocessing.get_context("spawn")
    with cf.ProcessPoolExecutor(max_workers=a.jobs, mp_context=ctx) as ex:
        for r in ex.map(_worker, rows, [a.tolerance] * len(rows)):
            results.append(r)
            log.info("row %s done in %.0f s", spt.key_tag(tuple(r["key"])), r["seconds"])
    names = sorted({n for r in results for n in r["parts"]})
    print(f"\n{'row':<36}" + "".join(f"{n:>16}" for n in names))
    worst, failures = {}, []
    for r in results:
        cells = []
        for n in names:
            c = r["parts"].get(n, {})
            if "error" in c:
                cells.append("ERROR")
                failures.append(f"{spt.key_tag(tuple(r['key']))} {n}: {c['error']}")
            else:
                cells.append(f"{100 * c['ratio']:.3f}%")
                worst[n] = max(worst.get(n, 0.0), c["ratio"])
                if c["ratio"] > a.tolerance:
                    failures.append(f"{spt.key_tag(tuple(r['key']))} {n}: {100 * c['ratio']:.3f}% "
                                    f"(only CQ {c['only_cq']:.2f}, only SCAD {c['only_scad']:.2f} mm^3)")
        print(f"{spt.key_tag(tuple(r['key'])):<36}" + "".join(f"{c:>16}" for c in cells))
    print(f"{'WORST':<36}" + "".join(f"{100 * worst.get(n, 0):>15.3f}%" for n in names))
    print(f"\ntolerance {100 * a.tolerance:.2f}%; {len(results)} rows; {len(failures)} failures")
    for f in failures:
        print("FAIL", f)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
