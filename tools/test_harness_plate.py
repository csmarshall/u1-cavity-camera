"""
One ready-to-print Snapmaker Orca project for the test print (Charles, 2026-12-03): both final
cases (wedge straight on the plate, and the raised one for a spacer), the two-material lid (rigid
+ TPU comb pads), the wall plate, the stackable spacer set (KitParams.spacer_kit) and N cable clips
for dressing the camera cable inside the enclosure, with the print settings baked in.

The cable clip is a downloaded STL (passed with --clip, not committed: its licence is unknown).
Its base gets a VHB pad: TAPE_W along the cable (Charles's roll of 0.94 in VHB = 24 mm) so a
strip cut off the roll covers it exactly, PAD_L across it, PAD_T thick.

Settings: the flattened U1 machine preset, the 0.16 mm process (the lid's ring groove, labels and
TPU anchor want it; one layer height for the plate because the prime tower needs it), the user's
PCTG preset on filament 1 and TPU on filament 2 with the TPU tuned for a direct-drive tool head.
Snapmaker Orca's CLI applies them, arranges the plate, writes the project 3MF and slices it as a
check (the gcode estimate is reported). Both cases carry per-object bridge settings (CASE_SET) for
the ceiling inside the case back.

    python3 tools/test_harness_plate.py --clip ~/Downloads/clip.stl [--clips 20] [--out local/]
"""
import argparse
import json
import logging
import os
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile

import cadquery as cq
import trimesh

R = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path[:0] = [R + "/cad", R + "/tools"]
import multipart_3mf  # noqa: E402
import orca_presets as op  # noqa: E402
import u1_wedge_kit as uk  # noqa: E402

log = logging.getLogger("test_harness_plate")

TAPE_W = 24.0           # VHB roll width, mm (0.94 in): the pad's long side, along the cable (Charles, 2026-12-03)
PAD_L = 18.0            # pad width across the cable (a bit past the 14.5 mm clip)
PAD_T = 1.2             # pad thickness (6 layers at 0.16)
PAD_R = 1.5             # pad corner radius

PRINTER = "Snapmaker U1 (0.4 nozzle)"
PROCESS = "0.16mm Standard @Snapmaker U1 (0.4 nozzle)"
RIGID = "CHCKX PCTG @U1"
TPU = "Inland TPU @U1"
PROCESS_SET = {
    "wall_loops": "3",                  # thin walls everywhere; 3 makes them solid
    "sparse_infill_density": "25%",
    "sparse_infill_pattern": "gyroid",
    "enable_support": "0",              # everything is designed support-free
    "enable_prime_tower": "1",          # TPU oozes at each tool change
}
# Per-object settings for both cases: the inside of the case back prints as a 9 x 46 mm bridge over
# the open cavity (the wedge fixes the case open side down) and sagged at the 0.16 profile's
# 50 mm/s thin bridges (Charles, 2026-12-03). Slower, round (nozzle-thick) strands sag less in
# PCTG, and a second bridge layer across the first stiffens the ceiling before the solid layers.
CASE_SET = {
    "bridge_speed": "25",
    "thick_bridges": "1",
    "enable_extra_bridge_layer": "external_bridge_only",
    "bridge_flow": "0.95",
}
TPU_SET = {
    "nozzle_temperature": ["225"], "nozzle_temperature_initial_layer": ["225"],
    "filament_max_volumetric_speed": ["3.5"],      # caps TPU at ~25-30 mm/s
    "filament_retraction_length": ["0.8"], "filament_retraction_speed": ["25"],
    "filament_z_hop": ["0"],
}


def clip_with_pad(path: str) -> trimesh.Trimesh:
    """The downloaded clip with a VHB pad fused under its base, base on z=0, centred on the origin."""
    clip = trimesh.load(path, force="mesh")
    if not clip.is_watertight:
        raise RuntimeError(f"{path} is not watertight")
    (x0, y0, z0), (x1, y1, _) = clip.bounds
    # The base is the largest downward face at the bottom; check the clip sits on it
    down = clip.face_normals[:, 2] < -0.99
    base_area = clip.area_faces[down & (abs(clip.triangles_center[:, 2] - z0) < 1e-3)].sum()
    if base_area < 0.5 * (x1 - x0) * (y1 - y0):
        raise RuntimeError(f"clip has no flat base at its bottom ({base_area:.0f} mm^2)")
    # Cable axis: the clip's profile is extruded along the axis with the big flat end faces
    ends = {ax: clip.area_faces[abs(clip.face_normals[:, ax]) > 0.99].sum() for ax in (0, 1)}
    along = max(ends, key=ends.get)
    w, l = (TAPE_W, PAD_L) if along == 0 else (PAD_L, TAPE_W)     # the long side runs with the cable
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    if w < x1 - x0 or l < y1 - y0:
        raise RuntimeError("VHB pad smaller than the clip base")
    pad = (cq.Workplane("XY").box(w, l, PAD_T + 0.02, centered=(True, True, False))
           .edges("|Z").fillet(PAD_R).translate((cx, cy, z0 - PAD_T)))
    v, t = pad.val().tessellate(0.01, 0.1)
    pad_m = trimesh.Trimesh([p.toTuple() for p in v], t, process=True)
    out = trimesh.boolean.union([clip, pad_m], engine="manifold")
    if not out.is_watertight or len(out.split()) != 1:
        raise RuntimeError("clip + pad is not one watertight body")
    out.apply_translation((-cx, -cy, -out.bounds[0][2]))
    log.info("Clip %.1f x %.1f mm, cable along %s; pad %.0f x %.0f x %.1f mm", x1 - x0, y1 - y0, "XY"[along], w, l, PAD_T)
    return out


def load(path: str) -> trimesh.Trimesh:
    """A committed print STL, checked closed."""
    m = trimesh.load(path, force="mesh")
    if not m.is_watertight:
        raise RuntimeError(f"{path} is not watertight")
    return m


def arrays(m: trimesh.Trimesh):
    """(vertices, faces) for multipart_3mf."""
    return m.vertices.tolist(), m.faces.tolist()


TEMPLATE = os.path.join(R, "..", "m6_ptfe_adapters", "m6_ptfe_adapters.3mf")  # a U1 project Charles saved in Orca 2.4.1
TEMPLATE_SLOT = {RIGID: 3, TPU: 2}      # template filament slot (0-based) whose bookkeeping values each filament borrows
GAP = 6.0                               # between objects on the plate
TOWER = (225.0, 225.0)                  # prime tower corner (x, y), out of the way of the objects


def project_settings() -> dict:
    """
    Project settings from a project saved in the Orca GUI (so every key and list shape is one the
    GUI writes), with the 0.16 mm process + PROCESS_SET and two filaments: RIGID then TPU (+ TPU_SET).
    Orca resets any option not listed in different_settings_to_system to the named preset on load,
    so every override is listed there: slot 0 = process, then one per filament, then the machine.
    """
    with zipfile.ZipFile(TEMPLATE) as z:
        cfg = json.loads(z.read("Metadata/project_settings.config"))
    if cfg["printer_settings_id"] != PRINTER:
        raise RuntimeError(f"template printer is {cfg['printer_settings_id']!r}, not {PRINTER!r}")
    proc = op.flatten("process", PROCESS)
    changed_proc = []
    for k, v in {**proc, **PROCESS_SET}.items():
        if k in op.NOT_SETTINGS or k not in cfg:
            continue
        cur = cfg[k]
        if isinstance(cur, list) and not isinstance(v, list):
            v = [v] * len(cur)
        elif not isinstance(cur, list) and isinstance(v, list) and len(set(v)) == 1:
            v = v[0]
        cfg[k] = v
        if k in PROCESS_SET:
            changed_proc.append(k)
    cfg["print_settings_id"] = PROCESS
    fils = [(RIGID, op.flatten("filament", RIGID), {}), (TPU, op.flatten("filament", TPU), TPU_SET)]
    n_old = len(cfg["filament_settings_id"])
    for k in list(cfg):
        v = cfg[k]
        if k in op.NOT_SETTINGS or not isinstance(v, list):
            continue
        if k in fils[0][1]:                                     # a filament preset key: one value per filament
            vals = []
            for name, pre, over in fils:
                x = over.get(k, pre[k])
                x = x if isinstance(x, list) else [x]
                vals.append(x[0] if x else "nil")
            cfg[k] = vals
        elif len(v) == n_old and k.startswith("filament_"):     # per-filament bookkeeping not in presets
            cfg[k] = [v[TEMPLATE_SLOT[name]] for name, _, _ in fils]
    cfg["filament_settings_id"] = [RIGID, TPU]
    cfg["filament_colour"] = ["#8C9099", "#3FBF9F"]
    n = len(fils)
    cfg["flush_volumes_matrix"] = ["0" if i == j else "140" for i in range(n) for j in range(n)]
    cfg["flush_volumes_vector"] = ["140"] * (2 * n)
    cfg["inherits_group"] = [""] + ["" for _ in fils] + [cfg["inherits_group"][-1]]
    cfg["different_settings_to_system"] = ([";".join(sorted(changed_proc))] + [";".join(sorted(over)) for _, _, over in fils]
                                           + [cfg["different_settings_to_system"][-1]])
    cfg["wipe_tower_x"] = [str(TOWER[0])] * len(cfg["wipe_tower_x"])
    cfg["wipe_tower_y"] = [str(TOWER[1])] * len(cfg["wipe_tower_y"])
    log.info("Project settings: %s, %s; filaments %s; process overrides %s", PRINTER, PROCESS, cfg["filament_settings_id"], changed_proc)
    return cfg


def layout(meshes: list, bed=(270.0, 270.0)) -> list:
    """Shelf-pack footprints (largest first) on the bed, clear of the prime tower; [(x, y) of each mesh's min corner]."""
    order = sorted(range(len(meshes)), key=lambda i: -meshes[i].extents[1] * meshes[i].extents[0])
    pos = [None] * len(meshes)
    x, y, row_h = GAP + 5, GAP + 5, 0.0
    for i in order:
        w, h = meshes[i].extents[:2]
        if x + w > bed[0] - GAP:
            x, y, row_h = GAP + 5, y + row_h + GAP, 0.0
        tower_hit = x + w > TOWER[0] - GAP and y + h > TOWER[1] - GAP
        if tower_hit:
            x, y, row_h = GAP + 5, y + row_h + GAP, 0.0
        if y + h > min(bed[1] - GAP, TOWER[1] - GAP if x + w > TOWER[0] - GAP else bed[1] - GAP):
            raise RuntimeError("plate full")
        pos[i] = (x, y)
        x += w + GAP
        row_h = max(row_h, h)
    return pos


def main() -> None:
    """Build the plate, apply the presets with Snapmaker Orca's CLI, slice it as a check."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--clip", required=True, help="downloaded cable clip STL")
    ap.add_argument("--clips", type=int, default=20)
    ap.add_argument("--phone", default="", help="'' for iPhone 17 Pro, '_iphone18pro' for the 18 Pro files")
    ap.add_argument("--out", default=os.path.join(R, "local"))
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"))
    args = ap.parse_args()
    logging.basicConfig(level=args.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s")
    os.makedirs(args.out, exist_ok=True)
    stl = os.path.join(R, "stl")
    clip = clip_with_pad(os.path.expanduser(args.clip))
    clip.export(os.path.join(args.out, "cable_clip_vhb24.stl"))
    lid = load(f"{stl}/pose_lid_sidepY{args.phone}.stl")
    tpu = load(f"{stl}/pose_lid_sidepY{args.phone}_tpu.stl")
    # The two finals as cad/u1_wedge_kit.py --pose [--spacer] names them (the pose is in the name)
    import glob
    def one(pattern: str) -> str:
        hits = [h for h in glob.glob(f"{stl}/{pattern}") if args.phone or "iphone" not in os.path.basename(h)]
        if len(hits) != 1:
            raise RuntimeError(f"expected one {pattern} in stl/, found {hits}")
        return hits[0]
    case_ = load(one("pose_casewedge_sidepY_45deg_*_shift35" + (args.phone or "") + ".stl"))
    raised = load(one("pose_casewedge_sidepY_45deg_*_spacer5" + (args.phone or "") + ".stl"))
    plate = load(f"{stl}/kit_wall_plate.stl")
    # The spacer set (KitParams.spacer_kit): they stack, so one each of 5 + 10 for the raised case and
    # another 5 + 10 to push either case further out
    kp = uk.KitParams()
    spacers = [(f"spacer {t:g} mm", load(f"{stl}/spacer_{t:g}mm.stl")) for t in kp.spacer_kit]
    named = [("case + wedge (no spacer)", [("case + wedge", case_, 1)]),
             ("case + wedge (for a 5 mm spacer or more)", [("case + wedge raised", raised, 1)]),
             ("lid", [("lid (rigid)", lid, 1), ("hold-down pads (TPU)", tpu, 2)]),
             ("wall plate", [("wall plate", plate, 1)])] + \
            [(f"{n} #{i + 1}", [(n, m, 1)]) for i, (n, m) in enumerate(spacers)] + \
            [(f"cable clip {i + 1}", [("cable clip", clip, 1)]) for i in range(args.clips)]
    # Each object's parts share its frame; place by the first part's footprint (the lid's covers its pads)
    pos = layout([parts[0][1] for _, parts in named])
    objects = []
    for (name, parts), (x, y) in zip(named, pos):
        lo = parts[0][1].bounds[0]
        obj = {"name": name, "at": (x - lo[0], y - lo[1]), "parts": [(pn, arrays(m), e) for pn, m, e in parts]}
        if name.startswith("case + wedge"):
            obj["settings"] = CASE_SET
        objects.append(obj)
    out3mf = os.path.join(args.out, f"test_harness{args.phone}.3mf")
    multipart_3mf.write_plate(out3mf, objects)
    with zipfile.ZipFile(out3mf, "a", zipfile.ZIP_DEFLATED) as z:
        z.writestr("Metadata/project_settings.config", json.dumps(project_settings(), indent=4))
    with tempfile.TemporaryDirectory() as tmp:
        cmd = [op.CLI, "--datadir", os.path.join(tmp, "data"), "--allow-newer-file", "--slice", "0", "--outputdir", tmp, out3mf]
        log.info("Slicing with Snapmaker Orca's CLI as a check")
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
        log.debug("CLI stdout:\n%s\nstderr:\n%s", r.stdout[-4000:], r.stderr[-4000:])
        gcode = [f for f in os.listdir(tmp) if f.endswith(".gcode")]
        if r.returncode != 0 or not gcode:
            raise RuntimeError(f"Orca CLI failed (exit {r.returncode}): {r.stderr[-1500:] or r.stdout[-1500:]}")
        with open(os.path.join(tmp, gcode[0])) as f:
            g = f.read()
        shutil.copy(os.path.join(tmp, gcode[0]), os.path.join(args.out, f"test_harness{args.phone}.gcode"))
    est = re.findall(r"; (estimated printing time.*|total filament used \[g\].*|filament used \[g\].*|total layers count.*)", g)
    print("wrote", out3mf)
    for e in est:
        print(" ", e)


if __name__ == "__main__":
    main()
