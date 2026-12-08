# snapmaker-u1-camera-mount

Printable case (and, later, a tilt mount) for the **ELP-USB16MP02-AF100** 16 MP autofocus USB camera board, for mounting on the Snapmaker U1 top cover.

The camera is a 62.3 × 9 × 5.5 mm strip board with a Sony IMX298 sensor and a lens with a ~97° horizontal field of view. It plugs into the U1's rear USB port and shows up as a second camera with the paxx12 Extended Firmware (`usb: paxx12` under `[camera]`).

## Customize it (OpenSCAD, no install needed)

The final kit is also an **OpenSCAD Customizer model**: pick a part and a few settings from dropdowns, render, and export the STL.

- **In a browser:** upload `dist/u1_camera_kit_makerworld.scad` to MakerWorld's Parametric Model Maker (one self-contained file).
- **On your computer:** open `scad/u1_camera_kit.scad` in [OpenSCAD](https://openscad.org) (free; Window > Customizer).

| Setting | Choices | What it does |
|---|---|---|
| Part | case with built-in wedge, lid, lid TPU pads, wall plate, 5 mm spacer, 10 mm spacer, assembled preview | Each part comes out in its print orientation, no supports |
| Lens protector | iPhone 17 Pro, iPhone 18 Pro | The lid's ring takes that phone's individual camera lens protectors |
| Spacer the case is built for | 0, 5 mm | 0: the case hangs on the plate and takes 0–10 mm of spacers. 5: further out and lower, takes 5–30 mm |
| Slot clearance | 0.25, 0.35, 0.45 mm | Key-and-slot fit, per side. Tune it to your printer (0.45 is not available with the 5 mm spacer) |
| Board fit | 0.2, 0.3, 0.4 mm | Clearance around the camera board, per side |
| TPU pad preload | 0.05, 0.1, 0.2, 0.3 mm | How hard the lid's TPU pads press on the board |
| TPU finger spacing | 2.4, 4.8 mm | Fewer, softer fingers at 4.8 |
| Engrave labels | on / off | Model and part names inside the case and lid |

The settings are dropdowns, not free sliders. Every combination that moves the camera is one the CadQuery model (`cad/`, the source of truth) built and checked: case fit, lens view, clearance to the cover, toolhead and window, the key-and-slot entry path, and printability. Those results are stored in `scad/poses.scad`. A combination it rejected stops the render and gives the reason. The OpenSCAD parts are checked against the CadQuery ones by `tools/scad_full_parity.py`, which proves the two models agree. It does not prove the design fits your board; the test prints do that.

For two-material lids, render `lid` and `lid_tpu` separately and load them as one object in your slicer, TPU on the second filament.

Regenerating after a design change: `python3 cad/scad_export.py --case-params scad/case_params.scad`, `python3 cad/scad_pose_table.py` (about 10 minutes), the three parity scripts (`tools/scad_case_parity.py`, `tools/scad_kit_parity.py`, `tools/scad_full_parity.py`), then `python3 tools/scad_bundle.py`.

## What's here

| Path | What |
|---|---|
| `cad/elp_16mp_case.py` | Parametric CadQuery model. All dimensions are in the `Params` dataclass. |
| `stl/elp_16mp_base.stl` | Base: screw-closed (2× M3 × 10 countersunk into M3 nuts slid into slots in the end blocks), with heat-shrink cable nozzle. |
| `stl/elp_16mp_lid.stl` | Lid, already flipped for printing. |
| `stl/elp_16mp_coupon_{base,lid}.stl` | Snap test coupon (snap closure only, for PETG/ASA): the -X end of the case (12 mm slice) to test the hook click and release before a full print. |
| `stl/elp_16mp_size_mockup.stl` | Solid block with the assembled case's outside shape, nozzle and lens window included, plus a crosshair on the lens axis. Print it to find a mount spot inside the printer. |
| `cad/u1_front_mount.py` | (Retired: the hinge was a dead end; kept for its shared geometry.) Tilt mount for the U1's front vertical feature: VHB/M3 wall plate, snap-in cradle, M3 friction hinge, and a fixed-angle wedge. `--side above/below`, `--orientation landscape/portrait`, `--wedge-angle N`. |
| `stl/mount_wall_plate.stl`, `stl/mount_cradle.stl` | Hinge, camera above the feature. M3 x 30 socket head, nyloc and washers through the knuckles. |
| `stl/mount_wall_plate_below.stl`, `stl/mount_cradle_below.stl` | Hinge, camera hanging below the feature. The plate goes on upside down, with an arm at each end (M3 x 20 and M3 x 35 pins). |
| `stl/mount_cradle_portrait.stl` | Cradle for the portrait (9:16) orientation, used with the standard wall plate. |
| `stl/mount_wedge*_45deg.stl` | One-piece fixed wedges at 45 degrees. Rebuild with `--wedge-angle` once the hinge has found your angle (read it with a phone inclinometer on the lid). |
| `step/u1_front_mount*.step` | Mount assemblies in printer coordinates: X along the wall, Y into the printer, Z up, wall at Y=0, plus the 16:9 view pyramid. |
| `stl/slidetest_*.stl` | **Slide test mount** (`u1_wedge_kit.py --slide-test`, no cradle or clip). Print this first to find the right camera elevation. The case slides onto the wedge's dovetail tongue from its bottom end (on the bench, before the wedge goes on the plate rail) and clicks every 1 mm, by hand with no tools, from 19 (case top level with the plate top) to 40 (just under the window keep-out). Each click moves the camera about 0.7 mm up and 0.7 mm in. Read the number at the wedge's raised pointer on the case-side scale while watching the stream. Uses `pose_lid_sidepY.stl`, `pose_cable_cap_sidepY.stl` and `kit_wall_plate.stl`. |
| `stl/pose_*.stl` | **Final mount** (`u1_wedge_kit.py --pose ANGLE DY DZ SHIFT`). Current: 45, 17.5, 0, **35**, cable out of the +X side face by the top end, the X+ Y+ corner (`side+Y:180`). **Two lens-protector versions:** the default files take **iPhone 17 Pro** individual lens protectors (ring Ø16.20). The same pair with an `_iphone18pro` suffix (`pose_casewedge_sidepY_45deg_dy17.5_dz0_shift35_iphone18pro.stl`, `pose_lid_sidepY_iphone18pro.stl`) takes **iPhone 18 Pro** protectors (ring Ø16.58, 2.11 tall). On each phone all three rear rings are the same size, so any cover in a set fits; 17 Pro and 18 Pro covers do not fit each other. Rebuild either with `--phone iphone17pro|iphone18pro`. **TPU pad coupon first (recommended):** `stl/tpu_pad_coupon.3mf` is a 84 mm strip with three 20 mm ledges in the lid's cross-section, each with a 95A TPU pad: **A** solid (as the lid has now), **B** the same pad printed hollow (per-part Orca settings stored in the 3MF: 1 wall, 0 % infill, no top/bottom layers), **C** a comb of 45° blades. Notches on the strip: 1/2/3 = A/B/C. Press each onto the board to pick the give; the lid then gets that pad (`tools/tpu_coupon.py`). **The lid is two materials, one print:** open **`pose_lid_sidepY.3mf`** in Snapmaker Orca. It is one object with two parts already assigned: the lid (any rigid filament: PC-GF, PCTG, PETG...) on filament 1 and the hold-down pads (TPU) on filament 2 (checked by loading it with Snapmaker Orca's command line). The pads are a **comb** of 45° blades (picked from the coupon, 2026-12-03) and are **mechanically locked** into the ledges, so they hold whatever the rigid filament and however badly it bonds to TPU: a chain of TPU necks rises through the ledge tip into a TPU spine running inside the ledge, under rigid bridges, so the pad cannot pull off or slide out (`tpu_anchor_*`; `self_check` nudges the pads off and sideways and requires them to hit the lid). Section: `docs/renders/section_tpu_anchor.png`. The same pair is also there as `pose_lid_sidepY.stl` + `pose_lid_sidepY_tpu.stl` if you prefer to assemble it yourself. The rigid PC-GF ledges stop 3 mm above the board and the TPU pads carry on down, squeezing 0.1 mm onto the board's edges (0.3 was too much; the comb is now half as many fingers, 4.8 mm apart) and conforming over the parts that run to its edges. **Joints (2026-12-03):** every joint is the same **key and slot**, so they are interchangeable: an 8 mm dovetail key runs up the front of the plate and of each spacer, and the piece in front (a spacer, or the case + wedge) drops onto it with a slot closed at its top, so its weight seats it. Below its dovetail each slot is a plain **U** with no lips (2026-12-04): the case's back wall closes the slot's bottom and runs under the plate, so a straight drop from high above is impossible. **To fit a piece: lift it about 9.5 mm above seated, push it straight in so the key sits in the U, then let it drop**; the key rides up into the dovetail to the closed top. **Assemble the stack on the bench, test-fit it, then stick the plate up with VHB in one go.** The case's back wall passes under the plate, so a **standoff** between the wedge's long face and the case back (found by `standoff()`, the smallest that keeps that whole path clear with 1 mm of slack) moves the case 5–5.5 mm out along its lens axis. Cases: `pose_casewedge_sidepY_45deg_dy21.04_dz-3.54_shift35.stl` (no spacer; takes 0–10 mm of spacers) and `pose_casewedge_sidepY_45deg_dy26.39_dz0.61_shift35_spacer5.stl` (for a 5 mm spacer; takes 5–30 mm). `check_slot_on_key` proves every slot clears its key by 0.35 mm and that each piece goes on along that lift, push-in and drop path (`Kit.entry_path`) without touching what is behind it. **Spacer set:** `spacer_5mm.stl` and `spacer_10mm.stl`, print two of each. They stack in any order (same slot behind, same rail in front): on the no-spacer case any stack of 0–30 mm moves the camera straight out at the same height; the raised case needs at least 5 mm and takes up to 30. Every stack total is checked against the cover, toolhead and window (`check_stacks`). Use them if the 45° view shows too much foreground at the bottom. **Print 3 parts:** `pose_casewedge_sidepY_45deg_dy17.5_dz0_shift35.stl` (the case with the wedge built into its back, one print, open side down; it slides onto the wall plate's rail), `pose_lid_sidepY.stl` (outer face down), and `kit_wall_plate.stl`. The wedge was a separate part keyed and screwed to the case while the slide test needed it; it is built in now (Charles, 2026-11-30). Lens position: measured (27.90 mm from the board's tab end to the camera block), so the lens sits 1.25 mm toward the connector end. **Hardware:** 2× M3 × 12 button head + 2× M3 nuts (lid: through-bolts, nut in a hex pocket in the case back), 1 iPhone **17** Pro individual lens protector (or 18 Pro with the `_iphone18pro` files), 9 mm 3:1 adhesive-lined heat shrink, VHB for the plate. Renders: `docs/renders/final_45_dy17.5_dz0_shift35_*.png` (`tools/render_pose.py --final`). |
| `stl/pose_*_end_wide_cableR*` | **Wide (landscape) case** (#18, 2026-12-07). The same wall plate, spacers, tilt (45°) and height as the portrait final; only the camera box is turned 90° on the wedge, with its lens centred on the plate and the cable out the plug-end short side, on the printer's right as you stand in front of it. It does not tuck under the lip, so it sits 8 mm out instead of 21 (closest that passes every check: at 6 mm the case reaches the rail), and its ends sit beside the lip ribs at lip height (case 7.2 mm out from the lip face; Charles: the ribs stand out less than 7 mm). The wedge's footprint on the case back turns with the case, so it stays on the 13 mm tall back and prints without support. Cases: `pose_casewedge_end_wide_cableR_45deg_dy8_dz-3.54_shift35.stl` (no spacer; takes 0–30 mm of spacers) and `..._dy13_..._spacer5.stl` (for a 5 mm spacer; 5–30 mm); lids `pose_lid_end_wide_cableR.3mf` (lid + TPU pads), each also with an `_iphone18pro` version. **Everything for one wide case on one plate:** `pose_parts_end_wide_cableR_45deg_dy8_dz-3.54_shift35.3mf` (or the `dy13_..._spacer5` one): the case + wedge, and the lid with its TPU pads as one two-material object (rigid on filament 1, TPU on filament 2); the wall plate is the shared one, printed separately. The case floor label is turned 180° on the wide case so it reads upright as mounted, seen from the bed side (`docs/renders/wide_case_label_as_mounted.png`; the build checks it from the engraved glyphs). Build: `u1_wedge_kit.py --pose 45 8 -3.54 35 --wide -90 [--spacer 5 with dy 13] [--phone X]`. **The wall plate has no screw holes now** (VHB only; `KitParams.plate_screws` brings them back). |
| `cad/u1_wedge_kit.py` | **Portrait-below test kit** (current direction). One wall plate with a dovetail rail, wedges at 30/45/60/75 degrees, and one universal cradle. Each wedge slides on the rail and carries the cradle on a square key with one countersunk M3 x 10 screw. The cradle fits the end, side +Y and side -Y cases either way up, giving 6 cable exits per angle. Built from Charles's measurements (each rounded down): lip 25 mm, a 15 mm gap under it, the shell at 45 degrees from vertical, and the toolhead at front-most travel 45 mm below and 10 mm in from the lip, as a keep-out zone. The ribs are 57 mm apart at the front centre, so the plate is 55 mm wide. |
| `stl/kit_rail_coupon_*.stl` | **Rail fit coupon** (issue #12): a 20 mm length of plate + rail and three slot blocks at 0.25 / 0.35 / 0.45 mm clearance, marked with 1 / 2 / 3 notches. A ten-minute print: check which block slides on by hand without rocking before reprinting the plate and wedge, and set `KitParams.rail_clear` to it if it isn't 0.35. The clearance is now measured normal to every face. Before 2026-11-30 the flanks were only shifted sideways, which left 0.14 mm of real gap at a nominal 0.2, and the wedge jammed. The slot mouths are flared 0.8 mm (this also relieves the first-layer squish) and the rail's entry end is tapered 1.5 mm. |
| `stl/kit_wall_plate.stl`, `stl/kit_cradle_universal.stl`, `stl/kit_wedge_*deg_slope35.stl` | Kit parts in print orientation. The plate prints back down, the cradle floor down, and the wedges on their side (angle label up). Ready to print. Wedges are `kit_wedge_{30,45,60,75}deg_gap15_slope45.stl`; for other angles, rebuild with `--angles`. |
| `step/elp_16mp_case.step` | Assembled base + lid (screw version) for CAD. |
| `step/elp_16mp_iteration.step` | For positioning the camera in your own CAD. Named bodies: `case_base`, `case_lid`, `ref_camera_mock`, `ref_size_mockup_offset_-40y`, and two 450 mm field-of-view pyramids (`ref_fov_stream_16x9` at 97 × 65°, `ref_fov_sensor_4x3` at 97 × 81°). Units are mm. The origin is the board centre, Z = 0 is the outside of the base floor, the lens faces +Z, X is the board length, and the cable nozzle is at +X. The sensor's long axis is assumed to run along X. |
| `viewer/index.html` | Self-contained three.js viewer with explode, section cut and FOV cone. Open it in a browser. |

## Design

- **Fit**: board drops in lens-up onto two side rails, 0.3 mm clearance per side. Ribs on the lid press the board edges down.
- **Lens window**: a cone in the lid sized from the lens's ~109° diagonal FOV so the lid never vignettes the image.
- **Labels**: both parts carry the board size the case holds ("FITS BOARD / 62.3 x 9 mm", derived from `pcb_l` x `pcb_w` so any board that size is known to fit; Charles, 2026-12-08) and their name, engraved 0.4 mm inside: **TOP** on the lid's underside between the hold-down ledges, **CASE** on the floor under the board. Whoever has the case knows what fits in it and which part is which (`model_label`, `lid_tag`, `case_tag`). The built-in wedge no longer carries the old angle ("45°") label.
- **Lens cover**: the lid carries a replica of an **iPhone 17 Pro** rear camera ring: a flush Ø16.20 disc (Apple's accessory dimensional drawing, sheet 1 detail D) with a 2.1 × 1.98 mm groove round it for a lens protector's metal skirt (a typical 0.6 mm skirt plus 1.5 mm spare, so different brands fit as long as they grip the Ø16.20 ring), on a Ø22.4 head. Buy individual-lens protectors for the iPhone 17 Pro, which are glass in an aluminium ring, and stick one on. The iPhone 18 Pro ring is Ø16.58, so its protectors won't fit; set `lens_ring_d = 16.58` to use those. The lid is 2.6 mm thick to hold the groove. The protector's clear glass is ASSUMED to be ≥ 13.0 mm (`ring_clear_d`); the window needs 12.68 mm at the lid top. Measure a protector before trusting that margin.
- **Closure**: 2× M3 × 12 button heads through-bolted: on the lid top, through a clearance hole in lid and end block, into an M3 nut dropped into a hex pocket in the case back (Charles, 2026-11-30). Nothing self-taps into PC-GF. Before 2026-11-30 the lid and base screw holes were cut 2.85 mm off along X by a face-workplane origin bug: the +X hole broke out of the end face. All holes are now cut as explicit solids, and `self_check()` places a mock screw and nut in each. Set `closure="snap"` (and `max_strain=0.02`) for the snap-hook version: a cantilever hook at each end of the lid (0.5 mm catch, ~1.9% strain), which only suits PETG/ASA.
- **Cable**: exits through a cable bay (so the 4-pin plug can turn) and a ridged heat-shrink nozzle. The bore and nozzle are split at the lid seam: the lower half is part of the base and the upper half part of the lid, so there is **no loose cap** (#16). Lay the cable in the base's groove, screw the lid on, then shrink 9 mm 3:1 adhesive-lined tube (slid on from the JST end beforehand) over the nozzle. The base prints **open side down**, with the lid seam on the bed and its nozzle half split face down, so the floor bridges the 9.6 mm cavity (`max_bridge` is checked). The lid prints outer face down, and its nozzle half is cut flat at the lid face to lie on the bed.
- **Self-check**: the script fails if parts collide with each other or with a stand-in for the camera, if a part isn't a single valid solid, or if walls or webs get thinner than 0.8 mm.

Assembled size: 81.9 × 13.2 × 11.6 mm, 92 mm long including the nozzle.

## Assumptions to verify on the real board

ELP publishes no mechanical drawing. These are guesses, and each is a parameter:

- `lens_x`, `lens_y`: lens assumed centred on the board.
- `aperture_d`: front lens element assumed 3 mm.
- `pcb_t`: PCB assumed 1.0 mm thick.
- Connector position unknown. The cable bay assumes the plug ends within `cable_bay_l` (4 mm) of the board end.
- `cable_w`: 3.6 mm bore. Adjust to the actual cable diameter plus about 0.3 mm.

## Printing

- PC-GF (Charles's choice). Printed PC-GF breaks at about 2.5% strain, so everything that flexes is held to 1% (`max_strain` in `cad/elp_16mp_case.py`): the lid is screwed shut, and the slide test's detent finger runs at 0.6%. Glass fibre is abrasive, so use a hardened nozzle. PLA is out: the top of the enclosure runs warm and PLA creeps.
- Base upright, lid outer face down. No supports needed for either part.
- Heat shrink: about 9 mm, 3:1, adhesive-lined, about 20 mm long. Slide it on from the 4-pin plug end before connecting the cable.

## Build

```sh
pip install cadquery
python3 cad/elp_16mp_case.py --out out --log-level DEBUG
```

## Roadmap

- [ ] Tilt mount for the U1 top cover (pivot with 5° detents, or a fixed wedge)
- [ ] Update `lens_x`/`lens_y`/connector parameters from caliper measurements

## Handing off to Claude Code

`CLAUDE.md` has the full design context and conventions. `HANDOFF_PROMPT.md` is the prompt to start a session with.
