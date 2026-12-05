#!/usr/bin/env python3
"""
Precompute the validated pose of every kit combination for the OpenSCAD port (scad/kit.scad).

OpenSCAD cannot run the iterative search behind the final pose (u1_wedge_kit.final_pose: spacer
raise, then a standoff search along Kit.entry_path with collision checks), so CadQuery runs it
here for each point of a grid and writes the results, with every number the SCAD mount parts need,
to the generated table scad/poses.scad. A row goes in only when the full build_direct_pose passes
(case checks, pose checks, printability, rail fit, spacer stacks); the rest are listed as rejected
with the reason. Rows are cached as JSON, so an interrupted run resumes and the table can be
re-emitted without recomputing.

Library use (the parity script): kit_for_pose() puts a Kit in the state of a row.

Usage:
    python3 cad/scad_pose_table.py [--out scad/poses.scad] [--cache DIR] [--jobs N] [--grid full|small]
"""
import argparse
import concurrent.futures as cf
import itertools
import json
import logging
import math
import multiprocessing
import os
import tempfile
import time
from dataclasses import replace
from typing import Dict, List, Optional, Tuple

import cadquery as cq
import numpy as np

import elp_16mp_case as case
import u1_front_mount as fm
import u1_wedge_kit as uk

log = logging.getLogger("scad_pose_table")

# The grid. fit and rail_clear defaults are the middle of their ranges (KitParams.rail_clear, case.Params.fit)
PHONES = ("iphone17pro", "iphone18pro")
SPACERS = (0.0, 5.0)
RAIL_CLEARS = (0.25, 0.35, 0.45)
FITS = (0.2, 0.3, 0.4)
KEY_NAMES = ("phone", "spacer", "rail_clear", "fit")

Key = Tuple[str, float, float, float]


def grid(kind: str) -> List[Key]:
    """Every key of the full grid, or two rows for development."""
    if kind == "small":
        return [("iphone17pro", 0.0, 0.35, 0.3), ("iphone17pro", 5.0, 0.35, 0.3)]
    return list(itertools.product(PHONES, SPACERS, RAIL_CLEARS, FITS))


def key_tag(key: Key) -> str:
    """File-name-safe tag of a key."""
    return "{}_s{:g}_rc{:g}_fit{:g}".format(*key)


def make_kit(key: Key) -> uk.Kit:
    """A fresh Kit for the key's phone, rail clearance and case fit."""
    phone, _, rail_clear, fit = key
    kp = uk.KitParams(protector_phone=phone, rail_clear=rail_clear, case_fit=fit)
    return uk.Kit(kp)


def split_case(kit: uk.Kit) -> Tuple[str, int]:
    """KitParams.chosen_case 'variant:rot' -> (variant, rot)."""
    vname, rot = kit.kp.chosen_case.rsplit(":", 1)
    return vname, int(rot)


def kit_for_pose(key: Key, pose: Tuple[float, float, float, float]) -> uk.Kit:
    """A Kit in the state build_direct_pose gives it for `pose` (what the table row records)."""
    kit = make_kit(key)
    vname, _ = split_case(kit)
    _, dy, dz, shift = pose
    kit.slide = None
    kit.set_drop(-dz)
    kit.shift = shift
    kit.g.axis_Y = dy
    kit.half_w = kit.direct_params(vname).out_w / 2
    kit.spacer_t = kit.rail_y = key[1]
    return kit


def _mat(rows: List[List[float]]) -> np.ndarray:
    return np.array(rows, dtype=float)


def _from_flat(m: List[float]) -> np.ndarray:
    return _mat([m[0:4], m[4:8], m[8:12], m[12:16]])


def _translate(x: float, y: float, z: float) -> np.ndarray:
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


def _rot_z(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return _mat([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])


def rigid_inverse(m: np.ndarray) -> np.ndarray:
    """Inverse of a rotation + translation matrix as (R^T, -R^T t); checks it is a proper rotation (no mirror)."""
    r, t = m[:3, :3], m[:3, 3]
    if abs(np.linalg.det(r) - 1.0) > 1e-9 or np.abs(r @ r.T - np.eye(3)).max() > 1e-9:
        raise RuntimeError(f"pose matrix is not a proper rotation:\n{m}")
    out = np.eye(4)
    out[:3, :3] = r.T
    out[:3, 3] = -r.T @ t
    return out


def pose_matrices(kit: uk.Kit, angle: float, rot: int) -> Dict[str, np.ndarray]:
    """
    pose: mount frame -> world (Kit.posed: the camera slid `shift` up its axis, then the angle).
    case: case frame -> world (to_mount_frame first: turned `rot` about the lens axis, outer floor at floor_bot).
    Both are measured from the CadQuery pose and checked against Kit.posed on a probe point.
    """
    pose = _from_flat(fm._case_to_world(kit.g, angle)) @ _translate(-kit.shift, 0, 0)
    to_case = pose @ _translate(0, 0, kit.g.floor_bot) @ _rot_z(rot)
    probe = (3.1, -2.2, 5.7)
    want = kit.posed(kit.to_mount_frame(cq.Workplane().add(cq.Vertex.makeVertex(*probe)), rot), angle).val().toTuple()
    got = (to_case @ np.array([*probe, 1.0]))[:3]
    if np.abs(np.array(want) - got).max() > 1e-6:
        raise RuntimeError(f"pose matrix disagrees with Kit.posed: {want} vs {got}")
    return {"pose": pose, "case": to_case, "case_inv": rigid_inverse(to_case)}


def kit_constants(kit: uk.Kit) -> Dict[str, object]:
    """Row-independent numbers the SCAD mount parts need, read off the live Kit."""
    kp, mp, g = kit.kp, kit.mp, kit.g
    return {
        "plate_x0": g.plate_x0, "plate_x1": g.plate_x1, "plate_h": mp.plate_h, "plate_t": mp.plate_t,
        "plate_r": mp.plate_r, "screw_xs": list(g.screw_xs()), "screw_clear_d": mp.screw_clear_d,
        "screw_csk_d": mp.screw_csk_d,
        "below_gap": kp.below_gap, "below_slope_deg": kp.below_slope_deg,
        "rail_base_w": kp.rail_base_w, "rail_h": kp.rail_h, "rail_flank_deg": kp.rail_flank_deg,
        "rail_tip": kp.rail_tip, "shoe_len": kp.shoe_len, "shoe_cap": kp.shoe_cap,
        "carrier_wall": kp.carrier_wall, "rail_c": kit.rail_c, "rail_top_w": kit.rail_top_w,
        "spacer_kit": list(kp.spacer_kit), "spacer_variant_t": kp.spacer_variant_t,
        "chosen_case": kp.chosen_case,
        # The thick case floor the wedge fuses to (Kit.direct_params): the SCAD front end builds the base with it
        "direct_floor": kit.direct_params(split_case(kit)[0]).floor,
        "cable_side": kit.variants[split_case(kit)[0]].cable_side,
    }


def row_data(key: Key, pose: Tuple[float, float, float, float], standoff: float, stack_fits: List[float]) -> Dict:
    """Everything the table records for one passing row (pose already final)."""
    kit = kit_for_pose(key, pose)
    vname, rot = split_case(kit)
    angle = pose[0]
    m = pose_matrices(kit, angle, rot)
    f = kit.wedge_faces(angle)
    # Which way up each spacer of the set prints (the lower overhang wins), for the SCAD print wrapper
    rots = {}
    for t in sorted(set(kit.kp.spacer_kit)):
        kit.spacer_t = t
        rots[t] = kit.spacer_print_rot(kit.build_spacer())
    kit.spacer_t = key[1]
    return {
        "key": list(key),
        "pose": {"angle": angle, "dy": pose[1], "dz": pose[2], "shift": pose[3]},
        "standoff": standoff,
        "m_case": m["case"].tolist(), "m_case_inv": m["case_inv"].tolist(), "m_pose": m["pose"].tolist(),
        "hull": [[v.x, v.y, v.z] for v in f["a_pts"] + f["b_ord"]],
        "ya": f["ya"], "wa": f["wa"], "za0": f["za0"], "za1": f["za1"],
        "floor_bot": kit.g.floor_bot, "wedge_hw": kit.wedge_hw,
        "shoe_z0": kit.shoe_z[0], "shoe_z1": kit.shoe_z[1], "shoe_top": kit.shoe_top, "shoe_hw": kit.shoe_hw,
        "stack_fits": stack_fits,
        "spacer_print_rot": {f"{t:g}": r for t, r in rots.items()},
        "constants": kit_constants(kit),
    }


def compute_row(key: Key, cache_dir: str) -> Dict:
    """Run the full CadQuery pipeline for one key; returns {'ok': True, 'row': ...} or {'ok': False, 'reason': ...}."""
    logging.basicConfig(level=os.environ.get("LOG_LEVEL", "WARNING"),
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s", datefmt="%Y-%m-%dT%H:%M:%S%z")
    path = os.path.join(cache_dir, f"row_{key_tag(key)}.json")
    if os.path.exists(path):
        with open(path) as fh:
            return json.load(fh)
    t0 = time.time()
    phone, spacer, _, _ = key
    try:
        kit = make_kit(key)
        plate = kit.build_shoe_plate()
        vname, rot = split_case(kit)
        pose, standoff = uk.final_pose(kit, vname, rot, spacer)
        kit.spacer_t = kit.rail_y = 0.0
        with tempfile.TemporaryDirectory() as td:
            uk.build_direct_pose(kit, plate, *pose, vname=vname, rot=rot, out=td, spacer=spacer)
        res = {"ok": True, "row": row_data(key, pose, standoff, list(kit.stack_fits))}
    except Exception as e:  # any failed check rejects the row; the reason goes in the table
        log.error("Row %s rejected: %s: %s", key_tag(key), type(e).__name__, e)
        res = {"ok": False, "key": list(key), "reason": f"{type(e).__name__}: {e}"}
    res["seconds"] = round(time.time() - t0, 1)
    with open(path, "w") as fh:
        json.dump(res, fh)
    return res


# ---------- SCAD emission ----------
def fmt(v: object) -> str:
    """Python value -> OpenSCAD literal (full float precision: no rounding of the poses)."""
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float, np.floating)):
        return repr(float(v)) if not float(v).is_integer() else repr(int(v)) if abs(v) < 1e15 else repr(float(v))
    if isinstance(v, str):
        return json.dumps(v)
    if isinstance(v, dict):
        return "[" + ", ".join(f"[{fmt(k)}, {fmt(x)}]" for k, x in v.items()) + "]"
    return "[" + ", ".join(fmt(x) for x in v) + "]"


ROW_FIELDS = ("pose", "standoff", "m_case", "m_case_inv", "m_pose", "hull", "ya", "wa", "za0", "za1", "floor_bot",
              "wedge_hw", "shoe_z0", "shoe_z1", "shoe_top", "shoe_hw", "stack_fits", "spacer_print_rot")


def emit(results: List[Dict], path: str, command: str) -> None:
    """Write the generated table."""
    ok = sorted((r["row"] for r in results if r["ok"]), key=lambda r: [str(x) for x in r["key"]])
    bad = [r for r in results if not r["ok"]]
    consts = ok[0]["constants"]
    for r in ok:
        if r["constants"] != consts:
            raise RuntimeError(f"constants differ between rows: {r['key']}")
    lines = [
        "// GENERATED by cad/scad_pose_table.py. DO NOT EDIT: every number here comes from CadQuery (the source of truth).",
        f"// Regenerate: {command}",
        f"// {len(ok)} validated rows, {len(bad)} rejected. Grid: phone x spacer x rail_clear x fit; each row passed",
        "// u1_wedge_kit.final_pose and the full build_direct_pose (case, pose, printability and rail-fit checks).",
        "",
        "// ---- constants the mount parts need ----",
    ]
    for k, v in consts.items():
        lines.append(f"{'K_' + k.upper()} = {fmt(v)};")
    lines += ["", "// Row = list of [name, value]; read with kit_row_get(). Keys: " + ", ".join(KEY_NAMES),
              "// m_case / m_case_inv: case frame (thick-floor base, outer floor at Z=0) <-> world, as rows for multmatrix().",
              "// m_pose: mount frame (outer floor at floor_bot, not turned) -> world. hull: face A (4) then face B (4) corners, world.",
              "KIT_POSES = ["]
    for r in ok:
        fields = dict(zip(KEY_NAMES, r["key"]))
        fields.update({k: r[k] for k in ROW_FIELDS})
        lines.append("  " + fmt(fields) + ",")
    lines += ["];", "", "// Combinations CadQuery rejected, with the failing check: [phone, spacer, rail_clear, fit, reason]",
              "KIT_POSES_REJECTED = ["]
    for r in sorted(bad, key=lambda r: [str(x) for x in r["key"]]):
        lines.append("  " + fmt(r["key"] + [r["reason"]]) + ",")
    lines += ["];", ""]
    with open(path, "w") as fh:
        fh.write("\n".join(lines) + "\n")
        offered = "; ".join(f"{n} " + "/".join(v if isinstance(v, str) else f"{v:g}" for v in vals)
                            for n, vals in zip(KEY_NAMES, (PHONES, SPACERS, RAIL_CLEARS, FITS)))
        fh.write(LOOKUP.replace("@OFFERED@", offered))
    log.info("Wrote %s: %d rows, %d rejected", path, len(ok), len(bad))


LOOKUP = r'''
// ---- lookup ----
function kit_row_get(row, name) = let(v = [for (kv = row) if (kv[0] == name) kv[1]]) assert(len(v) == 1, str("pose table has no field ", name)) v[0];

function _kit_same(a, b) = abs(a - b) < 1e-6;
function _kit_key_label(phone, spacer, rail_clear, fit) = str("phone=", phone, " spacer=", spacer, " rail_clear=", rail_clear, " fit=", fit);

// The validated row for this combination. Stops with a message when CadQuery has no passing row for it.
function kit_pose_row(phone, spacer, rail_clear, fit) =
    let(hits = [for (r = KIT_POSES) if (kit_row_get(r, "phone") == phone && _kit_same(kit_row_get(r, "spacer"), spacer)
                                    && _kit_same(kit_row_get(r, "rail_clear"), rail_clear) && _kit_same(kit_row_get(r, "fit"), fit)) r],
        bad = [for (b = KIT_POSES_REJECTED) if (b[0] == phone && _kit_same(b[1], spacer) && _kit_same(b[2], rail_clear) && _kit_same(b[3], fit)) b[4]])
    assert(len(hits) == 1, len(bad) > 0
        ? str("No validated pose for ", _kit_key_label(phone, spacer, rail_clear, fit), ": CadQuery rejected it (", bad[0], ")")
        : str("No validated pose for ", _kit_key_label(phone, spacer, rail_clear, fit),
              ". Offered: @OFFERED@"))
    hits[0];
'''


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", default="scad/poses.scad")
    ap.add_argument("--cache", default=None, help="row cache dir (default: <out dir>/.pose_cache)")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--grid", choices=["full", "small"], default="full")
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"), choices=["DEBUG", "INFO", "WARNING", "ERROR"])
    a = ap.parse_args()
    os.environ["LOG_LEVEL"] = a.log_level
    logging.basicConfig(level=a.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
                        datefmt="%Y-%m-%dT%H:%M:%S%z")
    cache = a.cache or os.path.join(os.path.dirname(os.path.abspath(a.out)), ".pose_cache")
    os.makedirs(cache, exist_ok=True)
    keys = grid(a.grid)
    log.info("%d rows on %d processes (cache %s)", len(keys), a.jobs, cache)
    t0 = time.time()
    results: List[Dict] = []
    ctx = multiprocessing.get_context("spawn")
    with cf.ProcessPoolExecutor(max_workers=a.jobs, mp_context=ctx) as ex:
        futs = {ex.submit(compute_row, k, cache): k for k in keys}
        for fut in cf.as_completed(futs):
            r = fut.result()
            results.append(r)
            k = futs[fut]
            log.info("[%d/%d] %s: %s (%.0f s)", len(results), len(keys), key_tag(k),
                     "ok" if r["ok"] else "REJECTED " + r["reason"], r.get("seconds", 0))
    log.info("Grid done in %.0f s", time.time() - t0)
    cmd = "python3 cad/scad_pose_table.py" + ("" if a.grid == "full" else f" --grid {a.grid}")
    emit(results, a.out, cmd)


if __name__ == "__main__":
    main()
