#!/usr/bin/env python3
"""
Parametric two-piece case for the ELP-USB16MP02-AF100 strip camera module
(Sony IMX298, 16 MP, autofocus, "100 degree" no-distortion lens, HFOV ~97 deg).

Published envelope: 62.3 x 9 x 5.5 mm (L x W x total stack). ELP publishes no
mechanical drawing, so lens position, lens aperture size, connector position
and PCB thickness are ASSUMPTIONS exposed as parameters below. Measure the
board and adjust.

Lid closure options (closure):
  "screw" - (default) two M2 countersunk screws through the lid into pilot holes
            in the end blocks. Default since Charles prints in PC-GF, which
            allows only ~1% flex strain (see max_strain).
  "snap"  - one cantilever hook hangs from each end of the lid into a pocket in
            the base end block. A barb on the hook clicks into a window in the
            outer end face. Needs ~1.9% strain: PETG/ASA only (set max_strain).

Cable exit options (cable_exit):
  "end"  - (default) U-slot through the +X short end, with a cable bay so the
           4-pin plug can turn, and stop nubs so the board can't slide into it.
  "side" - U-slot through a long wall at cable_x.

Coordinate system: X = board length, Y = board width, Z = up (lens faces +Z).
Origin is the centre of the board footprint, Z=0 is the outside of the base floor.

Usage:
    python3 elp_16mp_case.py [--out DIR] [--log-level DEBUG]
Requires: cadquery (pip install cadquery)
"""
import argparse
import json
import logging
import math
import os
from dataclasses import dataclass, asdict

import cadquery as cq

log = logging.getLogger("elp_16mp_case")


# Phone lens protectors the lid can take: Apple's rear camera ring per phone, from its accessory
# dimensional drawings (developer.apple.com/download/files/accessories/dimensional-drawings/
# iphone-17-pro.pdf and iphone-18-pro.pdf, sheet 1 detail D: all three rear rings are the same,
# "3X"; side view: camera plateau to rear camera glass). clear_d is ASSUMED: the protector's clear
# glass inside its printed border, scaled with the ring; measure one before relying on it.
PHONES = {
    "iphone17pro": dict(ring_d=16.20, ring_h=1.88, clear_d=13.0),
    "iphone18pro": dict(ring_d=16.58, ring_h=2.11, clear_d=13.3),
}


@dataclass
class Params:
    # --- Board (published) ---
    pcb_l: float = 62.3          # board length
    pcb_w: float = 9.0           # board width
    # (ELP publishes 5.5 mm total thickness; Charles's measurement of the real module, 2026-11-30,
    # puts the lens about 7 mm above the board, so the stack below is built from his numbers.)

    # --- Board (ASSUMED - verify with calipers) ---
    pcb_t: float = 1.0           # bare PCB thickness
    # Lens position along the board: Charles's caliper, 2026-11-30: 27.90 mm from the board's tab end
    # (-X; the connector is at +X, the cable end) to the near edge of the module block
    lens_block_from_tab: float = 27.90
    lens_y: float = 0.0          # lens centre offset from board centre along Y
    # Camera module on the board, measured by Charles (2026-11-30, "roughly"): a square block with a
    # round lens barrel centred on top (the barrel likely rides on the autofocus mover)
    lens_block: float = 9.0      # block width and length
    lens_block_h: float = 4.0    # block height above the board
    lens_barrel_d: float = 5.5   # barrel diameter
    lens_barrel_h: float = 3.0   # barrel height above the block ("almost 3")

    # --- Optics (HFOV published, rest assumed) ---
    hfov_deg: float = 97.0       # published horizontal FOV
    aspect_w: float = 4.0        # sensor aspect 4656x3496 is 4:3
    aspect_h: float = 3.0
    # Clear lens on top of the barrel: the barrel less its border ring. Charles measured the border
    # at 1.5-2 mm and asked for 1 mm to be safe (2026-11-30): a bigger aperture only widens the window.
    lens_border: float = 1.0
    window_margin: float = 0.6   # extra radius so the lid edge never vignettes
    # Lens cover: a round glass cover slip glued into a recess in the lid's
    # underside, 0.4 mm above the lens (front_gap), where the window opening is
    # smallest. Close to the lens means a small slip and almost no glare. The lid
    # prints face down, so the recess faces up in print (no overhang).
    lens_slip: bool = False      # off since the lid carries a phone lens protector (lens_ring); still buildable
    slip_d: float = 8.0          # 8 mm round #1.5 cover glass (lab stock item)
    slip_t: float = 0.19         # #1.5 is 0.16-0.19 mm; use the thick end
    slip_fit: float = 0.15       # radial clearance in the recess
    slip_glue: float = 0.06      # extra recess depth for the glue film
    slip_min_seat: float = 0.6   # slip overlap onto the ledge around the window, for glue
    # Lens cover: an off-the-shelf phone camera lens protector (Charles, 2026-11-30). The lid
    # carries a replica of one iPhone rear camera ring (PHONES): a flush disc with a groove round it
    # for the protector's metal skirt. 17 Pro and 18 Pro protectors do not fit each other's ring.
    lens_ring: bool = True
    protector_phone: str = "iphone17pro"   # key into PHONES; Charles: 17 Pro by default, 18 Pro as a variant
    # Spare room outside a typical protector's skirt (protector_skirt_t), so other brands fit: only
    # the ring replica (lens_ring_d) has to match. Charles picked 1.5 mm (2026-11-30) from a
    # comparison of 1.0 / 1.5 / 2.4 (head D21.4 / 22.4 / 24.2).
    skirt_spare: float = 1.5
    ring_groove_extra: float = 0.0   # groove this much deeper than the ring is tall (no skirt is longer than the ring)
    ring_head_wall: float = 1.0  # lid material outside the groove
    ring_floor: float = 0.5      # lid left above the groove (prints as a bridge round the ring)
    # Buttresses on the case's long walls under the lid head's overhang (the head is wider than the
    # case): full width at the lid seam, tapering down the wall over this many times the overhang
    # (Charles, 2026-11-30). The base prints seam down, so they stand on their wide end.
    head_brace_ratio: float = 2.0
    # Stand-in protector for the viewer, renders and checks (never printed): ASSUMED typical sizes
    protector_glass_t: float = 0.35  # glass disc on the ring top
    protector_skirt_t: float = 0.6   # aluminium skirt wall round the ring
    protector_skirt_l: float = 1.2   # skirt length down the ring, below the glass

    # --- Fit ---
    fit: float = 0.3             # clearance per side around the PCB
    back_gap: float = 1.0        # space under PCB: the back is flat in Charles's photos (was 2.5), solder bumps only
    front_gap: float = 0.4       # air between lens top and lid underside

    # --- Shell ---
    wall: float = 1.8            # long side wall thickness
    floor: float = 1.6           # base floor thickness
    lid_t_min: float = 2.6       # lid plate thickness, unless the protector groove needs more (lid_t)
    rail_w: float = 0.8          # width of the ledge the PCB edges sit on
    corner_r: float = 2.0        # outer vertical corner radius
    # Solid block at each end (holds the snap pocket, or the lid through-bolt and its nut pocket);
    # validate() checks the webs beside the nut pocket.
    ear_l: float = 8.4

    # --- Closure ---
    closure: str = "screw"       # "screw" (default since PC-GF: nothing flexes) or "snap" (hooks need ~2% strain)
    # snap-hook options
    hook_t: float = 0.9          # arm thickness (flex direction, X)
    hook_w: float = 4.0          # arm width (Y)
    hook_len: float = 7.0        # arm length below the lid underside
    barb_h: float = 0.7          # barb engagement depth
    barb_catch: float = 1.0      # height of the flat catch face region of the barb
    barb_ramp: float = 1.0       # height of the 45-ish lead-in ramp under the barb
    hook_clear: float = 0.2      # clearance around the arm in its pocket
    end_wall: float = 1.5        # plastic between pocket and the outer end face (the window wall)
    hook_y_cable_end: float = 3.3  # hook Y on the cable end (off-centre to clear the slot and nozzle)
    # Allowed repeated-flex strain for the print material. Charles prints in PC-GF (2026-11-24): printed
    # 30% GF-PC breaks at ~2.5% (Owens Corning XSTRAND GF30-PC TDS), so flexures get ~1%. PETG/ASA was 2%.
    max_strain: float = 0.01
    # Longest flat bridge allowed in print: the base prints open side down (print_base), so its
    # floor bridges the cavity. 10 mm is a conservative span for PC-GF on a tuned profile.
    max_bridge: float = 10.0
    # screw options: an M3 button head on the lid top, a clearance hole straight through lid and
    # end block, and the hex nut in a pocket in the case back (Charles 2026-11-30: through-bolt,
    # nothing cut into PC-GF and no nut slot in the side; he has M3 button heads 6/8/10/12 and
    # M3 nuts). The nut sits where the screw tip runs min_thread_past_nut past it; the pocket
    # reaches from the back up to the nut.
    screw_clear_d: float = 3.4   # M3 clearance, lid and base
    screw_head_d: float = 5.7    # ISO 7380 M3 button head diameter (sits on the lid top)
    lid_screw_l: float = 12.0    # M3 x 12 button head, length under the head
    nut_af: float = 5.5          # M3 hex nut across flats (ISO 4032)
    nut_t: float = 2.4           # M3 hex nut thickness
    nut_clear: float = 0.2       # nut pocket clearance per side
    min_thread_past_nut: float = 0.5   # screw tip at least one M3 pitch past the nut

    # --- Cable exit ---
    cable_exit: str = "end"      # "end" (+X short side), "side_end" (long wall at the +X bay, with nozzle), or "side" (legacy long-wall slot)
    cable_w: float = 3.6         # slot width (fits a 4-wire bundle; widen for a flat cable)
    cable_bay_l: float = 4.0     # free space past the board end for the plug and cable bend
    cable_y: float = -2.4        # end-slot centre across the end wall
    # Heat-shrink nozzle on the cable exit: a ridged tube split at the lid seam. The cable axis
    # runs at the lid's underside (z = base_h), so the lower half of the bore and nozzle belongs to
    # the base and the upper half to the lid: no loose cap (Charles, 2026-11-30; the old separate
    # cap and lid tongue are gone). The base prints open side down (lid seam on the bed, nozzle
    # half split face down, dome up); the lid prints outer face down, so its nozzle half is cut
    # flat at the lid's outer face and lies on the bed. Heat shrink over both halves + cable
    # closes the tube and grips the ridges.
    nozzle: bool = True
    nozzle_r: float = 3.4        # outer radius at the ridge peaks
    nozzle_valley_r: float = 2.7 # outer radius in the valleys
    nozzle_collar_l: float = 1.0 # plain full-radius section at the root
    nozzle_ridges: int = 3       # number of barbs
    ridge_pitch: float = 3.0     # barb spacing
    cable_clear: float = 0.15    # radial clearance between the cable and the bore (cable OD = cable_w - 2x this)
    stop_l: float = 1.0          # length of the board stop nubs at the bay boundary
    stop_w: float = 1.0          # width of each nub (PCB edge zone only)
    cable_x: float = 26.0        # side-slot centre along X
    cable_side: int = 1          # side / side_end wall: +1 = +Y, -1 = -Y
    side_exit_gap: float = 0.3   # side_end: bore clearance past the board stop nubs

    # --- PCB hold-down ledges on the lid (press on the PCB long edges) ---
    # Continuous ledges along each long cavity wall, broken only around the lens block. They
    # replace four 0.7 x 5 mm ribs that snapped off in PC-GF (Charles, 2026-11-30).
    ledge_w: float = 1.0         # ledge width at its tip (covers the PCB's outer edge band)
    ledge_gusset: float = 1.0    # 45 deg fillet-like gusset at the root, under the lid
    ledge_gap: float = 0.15      # clearance to the cavity wall (also locates the lid across Y)
    # Clear space round the lens block (Charles, 2026-11-30): the ledges stop this far from it, and
    # the lid is cut straight through at that radius (lens_clear_r) under the conical window
    ledge_lens_clear: float = 0.9
    ledge_end_clear: float = 0.5    # gap between the ledge ends and the cavity ends
    # Soft hold-down (Charles, 2026-11-30: parts run to the board's edges): the rigid ledges stop
    # tpu_pad_h above the board and a TPU pad, co-printed with the lid on the U1's second toolhead
    # and keyed into the ledge, carries on down and squeezes tpu_preload onto the board, conforming
    # over the edge parts. ASSUMED: no part within the ledge width of an edge is taller than
    # tpu_pad_h (the rigid ledge would touch it).
    tpu_pad_h: float = 3.0       # rigid ledge stops this far above the board top
    # 0.3 was too much: the printed fingers had to be trimmed to seat the lid (Charles, 2026-12-04)
    tpu_preload: float = 0.1     # pad reaches this far past the board top (compression)
    # Mechanical anchor, so the pad holds whatever rigid filament it is printed against (Charles,
    # 2026-12-03: other people will print it; TPU barely bonds to some shells). Co-printing goes
    # layer by layer, so the TPU can run under rigid material: a "rivet chain" of TPU necks rises
    # from the pad through the ledge tip into a TPU spine running along inside the ledge. The rigid
    # bridges between the necks sit under the spine, so the pad cannot pull off, and the necks stop
    # it sliding along the ledge, even with zero adhesion. Rigid walls either side of the anchor
    # stay >= tpu_anchor_wall_min (1.5 lines at 0.4 nozzle; they carry the pull in tension along
    # the whole run, not as a thin flexure).
    tpu_anchor_w: float = 0.8        # neck and spine width (across the ledge, Y): two TPU lines
    tpu_neck_l: float = 1.6          # neck length along the ledge (X)
    tpu_neck_h: float = 0.8          # neck height = rigid bridge thickness over the spine
    tpu_spine_h: float = 0.8         # spine height inside the ledge
    tpu_anchor_pitch: float = 4.0    # neck spacing along the ledge
    tpu_anchor_end: float = 1.0      # rigid left between the spine and each run end
    tpu_anchor_wall_min: float = 0.6
    # Pad shape (Charles picked C from the coupon, 2026-12-03): "comb" = a thin TPU base under the
    # ledge carrying blades that lean 45 deg along the ledge, each bending over a part on its own
    # (95A TPU is too stiff solid); "solid" = the old full-height block.
    tpu_pad_style: str = "comb"
    comb_base_t: float = 0.6         # TPU base under the ledge tip, carrying the necks and blades
    comb_blade_t: float = 0.8        # blade thickness (normal to its face): two TPU lines
    comb_pitch: float = 4.8          # blade spacing along the ledge; 2.4 was too stiff and crowded (Charles, 2026-12-04: half the fingers)
    # The board's connector (white 4-pin, top side, at the cable end): the pads stop short of it.
    # Photo estimate of the plug body along the board, ASSUMED until measured.
    connector_l: float = 6.0

    # --- Labels, engraved inside both parts (Charles, 2026-11-30) ---
    # So whoever has the case knows what fits in it, and which part is which: the board size it
    # holds on two rows on one side (Charles, 2026-12-08: the size, not a specific camera, so other
    # boards of that size are known to fit), the part name (TOP / CASE) on the other. Lid: its underside between
    # the ledges (faces up as printed: a clean top surface). Case: the floor under the board (faces
    # down as printed: the letters are stroke-wide bridges).
    # The two rows: None = derived from pcb_l x pcb_w (label_rows); () = no label at all
    model_label: tuple | None = None
    lid_tag: str = "TOP"
    case_tag: str = "CASE"
    label_h: float = 1.8         # model rows, letter height
    label_gap: float = 0.5       # between the two model rows
    tag_h_max: float = 4.0       # part name letter height, if the band allows
    label_margin: float = 0.5    # clear of the band's edges (ledges, rails)
    label_depth: float = 0.4     # engraving depth
    # The case floor label turned in place, deg (0 or 180), so it reads upright where the case is
    # mounted: the kit sets 180 for the wide case, whose floor faces the bed upside down (#18)
    case_label_turn: int = 0

    # --- Snap test coupon ---
    # The hooks flex across FDM layer lines (lid prints face down, arms stand
    # vertical), so the bulk-material strain check is optimistic. Print this
    # slice of the -X end (base + lid, hook at y=0) to test the click and the
    # release before committing to a full case.
    coupon_l: float = 12.0       # length of the slice from the -X outer face

    # --- Size mockup ---
    # A solid block with the assembled case's outside shape (nozzle and lens
    # window included) to hold up inside the printer and find a mount spot
    # that clears the cover, gantry and toolhead. Lens face up, prints with no
    # supports.
    mock_mark_d: float = 0.4     # depth of the engraved lens crosshair
    mock_mark_w: float = 0.6     # width of the crosshair lines
    mock_mark_lx: float = 24.0   # crosshair arm length along X (Y arm is derived from out_w)
    mock_mark_edge: float = 1.0  # plain margin left between the Y arm and the long faces

    # --- FOV reference bodies (iteration STEP only; never printed) ---
    # Pyramids from the lens front along +Z so the view can be checked against
    # the printer in CAD. paxx12 firmware streams USB cameras at 16:9 only, so
    # the stream frame is HFOV x atan(tan(HFOV/2) * 9/16), assuming 1080p is the
    # full sensor width scaled (unverified; a centre crop would be narrower).
    fov_ref_len: float = 450.0   # pyramid length, mm: past the bed at the bottom of Z travel
    stream_aspect_w: float = 16.0
    stream_aspect_h: float = 9.0

    # --- Derived geometry ---
    @property
    def lens_x(self):
        """Lens centre along X from the board centre: from the measured tab-end distance (tab end at -X)."""
        return -self.pcb_l / 2 + self.lens_block_from_tab + self.lens_block / 2

    @property
    def bay(self):
        if self.cable_exit == "end":
            return self.cable_bay_l
        if self.cable_exit == "side_end":
            # Derived: stop nubs, clearance, the bore, and a min web to the end block
            return self.stop_l + self.side_exit_gap + self.cable_w + 0.8
        return 0.0

    @property
    def label_rows(self) -> tuple:
        """The label's two rows: model_label if given, else the board size the case holds."""
        if self.model_label is not None:
            return tuple(self.model_label)
        return ("FITS BOARD", f"{self.pcb_l:g} x {self.pcb_w:g} mm")

    @property
    def cav_l(self): return self.pcb_l + 2 * self.fit

    @property
    def cav_x0(self): return -self.cav_l / 2

    @property
    def cav_x1(self): return self.cav_l / 2 + self.bay

    @property
    def cav_w(self): return self.pcb_w + 2 * self.fit

    @property
    def out_x0(self): return self.cav_x0 - self.ear_l

    @property
    def out_x1(self): return self.cav_x1 + self.ear_l

    @property
    def out_l(self): return self.out_x1 - self.out_x0

    @property
    def out_w(self): return self.cav_w + 2 * self.wall

    @property
    def z_pcb_bottom(self): return self.floor + self.back_gap

    @property
    def z_pcb_top(self): return self.z_pcb_bottom + self.pcb_t

    @property
    def z_lens_top(self): return self.z_pcb_top + self.lens_block_h + self.lens_barrel_h

    @property
    def base_h(self): return self.z_lens_top + self.front_gap

    @property
    def use_nozzle(self): return self.nozzle and self.cable_exit in ("end", "side_end")

    @property
    def exit_wall(self):
        """Thickness of the wall the cable passes through: end block or long wall."""
        return self.ear_l if self.cable_exit == "end" else self.wall

    @property
    def exit_x(self):
        """side_end: X of the cable axis, just past the board stop nubs in the bay."""
        return self.cav_l / 2 + self.stop_l + self.side_exit_gap + self.cable_w / 2

    def place_exit(self, wp: cq.Workplane) -> cq.Workplane:
        """
        Exit frame -> case frame. Exit frame: u along the cable outward (u=0 on the
        outer face of the wall it leaves through), v across it, z as the case.
        """
        if self.cable_exit == "side_end":
            return (wp.rotate((0, 0, 0), (0, 0, 1), 90 * self.cable_side)
                    .translate((self.exit_x, self.cable_side * self.out_w / 2, 0)))
        return wp.translate((self.out_x1, self.cable_y, 0))

    @property
    def cable_z(self):
        """Cable axis height through the end wall (nozzle axis), else None."""
        return self.base_h if self.use_nozzle else None


    @property
    def nozzle_l(self): return self.nozzle_collar_l + self.nozzle_ridges * self.ridge_pitch + 0.5

    @property
    def nut_corner(self):
        """Hex nut corner-to-corner."""
        return self.nut_af * 2 / math.sqrt(3)

    @property
    def nut_pocket_d(self):
        """Corner-to-corner of the hex nut pocket (flats across X, corners along Y)."""
        return (self.nut_af + 2 * self.nut_clear) * 2 / math.sqrt(3)

    @property
    def screw_y_end(self):
        """
        Y of the cable-end screw for the end exit: the clearance hole keeps a 0.8 mm web to the
        cable bore, which runs through the same end block.
        """
        return self.cable_y + self.cable_w / 2 + 0.8 + self.screw_clear_d / 2

    @property
    def screw_pts(self):
        """Absolute (x, y) of both lid screws."""
        pos_y = self.screw_y_end if self.cable_exit == "end" else 0.0
        return [(self.out_x0 + self.ear_l / 2, 0.0), (self.out_x1 - self.ear_l / 2, pos_y)]

    @property
    def nut_z(self):
        """(bottom, top) of the nut in its pocket, the screw tip min_thread_past_nut below it."""
        bot = self.lid_screw_tip_z + self.min_thread_past_nut
        return bot, bot + self.nut_t

    @property
    def lid_screw_tip_z(self):
        """Z of the lid screws' tip (button head on the lid top)."""
        return self.base_h + self.lid_t - self.lid_screw_l

    @property
    def lens_clear_r(self):
        """Radius of the straight-through clearance round the lens block, in the lid under the window."""
        return self.lens_block / 2 + self.ledge_lens_clear

    @property
    def ring_skirt_w(self):
        """Radial width of the protector-skirt groove: a typical skirt plus skirt_spare."""
        return self.protector_skirt_t + self.skirt_spare

    @property
    def phone(self):
        if self.protector_phone not in PHONES:
            raise ValueError(f"protector_phone must be one of {sorted(PHONES)}, got {self.protector_phone!r}")
        return PHONES[self.protector_phone]

    @property
    def lens_ring_d(self):
        """Diameter of the phone's rear camera ring (the replica on the lid)."""
        return self.phone["ring_d"]

    @property
    def lens_ring_h(self):
        """Height of the phone's camera ring over its plateau: no protector skirt is longer."""
        return self.phone["ring_h"]

    @property
    def ring_clear_d(self):
        """ASSUMED clear glass of a protector for this phone."""
        return self.phone["clear_d"]

    @property
    def lid_t(self):
        """Lid thickness: lid_t_min, or more if the protector groove plus its floor needs it."""
        return max(self.lid_t_min, self.ring_groove_depth + self.ring_floor) if self.lens_ring else self.lid_t_min

    @property
    def ring_head_r(self):
        """Radius of the lid's round head carrying the lens ring replica (0 without one)."""
        return self.lens_ring_d / 2 + self.ring_skirt_w + self.ring_head_wall if self.lens_ring else 0.0

    @property
    def ring_groove_depth(self):
        return self.lens_ring_h + self.ring_groove_extra

    @property
    def ledge_xs(self):
        """[(x0, x1), ...] of the hold-down ledge runs: the board pocket less the lens block."""
        lens0 = self.lens_x - self.lens_block / 2 - self.ledge_lens_clear
        lens1 = self.lens_x + self.lens_block / 2 + self.ledge_lens_clear
        x0, x1 = self.cav_x0 + self.ledge_end_clear, self.pcb_l / 2 - self.connector_l
        return [r for r in ((x0, lens0), (lens1, x1)) if r[1] - r[0] > 1.0]

    def hooks(self):
        """One dict per hook: direction (+1 = +X end), Y centre, and key X/Z planes."""
        out = []
        for d, x_face in ((-1, self.out_x0), (1, self.out_x1)):
            y = self.hook_y_cable_end if (d > 0 and self.cable_exit == "end") else 0.0
            x_win_in = x_face - d * self.end_wall           # inner face of the window wall
            x_arm_out = x_win_in - d * self.hook_clear      # arm outer face (barb side)
            x_arm_in = x_arm_out - d * self.hook_t          # arm inner face
            x_pocket_in = x_arm_in - d * (self.barb_h + self.hook_clear)  # room to flex
            z_tip = self.base_h - self.hook_len
            out.append(dict(d=d, y=y, x_face=x_face, x_win_in=x_win_in, x_arm_out=x_arm_out,
                            x_arm_in=x_arm_in, x_pocket_in=x_pocket_in, z_tip=z_tip,
                            z_catch=z_tip + self.barb_ramp + self.barb_catch))
        return out

    # --- Derived optics ---
    @property
    def tan_half_dfov(self):
        """tan(half diagonal FOV) for a rectilinear lens, derived from HFOV and aspect."""
        tan_h = math.tan(math.radians(self.hfov_deg / 2))
        return tan_h * math.hypot(self.aspect_w, self.aspect_h) / self.aspect_w

    @property
    def vfov_deg(self):
        """Vertical FOV from HFOV and aspect, rectilinear lens."""
        tan_h = math.tan(math.radians(self.hfov_deg / 2))
        return 2 * math.degrees(math.atan(tan_h * self.aspect_h / self.aspect_w))

    def fov_deg_for_aspect(self, aspect_w: float, aspect_h: float) -> tuple:
        """(horizontal, vertical) FOV in degrees for a frame of this aspect at full sensor width."""
        tan_h = math.tan(math.radians(self.hfov_deg / 2))
        return self.hfov_deg, 2 * math.degrees(math.atan(tan_h * aspect_h / aspect_w))

    @property
    def aperture_d(self):
        """Clear diameter of the lens front: the barrel less its border on each side."""
        return self.lens_barrel_d - 2 * self.lens_border

    def rays_d_at(self, height_above_lens: float) -> float:
        """Diameter of the accepted ray bundle (diagonal FOV from the aperture) at a height above the lens."""
        return 2 * (self.aperture_d / 2 + height_above_lens * self.tan_half_dfov)

    def window_d_at(self, height_above_lens: float) -> float:
        """Window diameter needed at a given height above the lens front."""
        return 2 * (self.aperture_d / 2 + height_above_lens * self.tan_half_dfov + self.window_margin)


def validate(p: Params) -> None:
    """Fail early on parameter combinations that cannot produce a usable part."""
    if p.cable_exit not in ("end", "side", "side_end"):
        raise ValueError("cable_exit must be 'end', 'side_end' or 'side'")
    if p.cable_exit in ("side", "side_end") and p.cable_side not in (1, -1):
        raise ValueError("cable_side must be +1 or -1")
    if p.closure not in ("snap", "screw"):
        raise ValueError("closure must be 'snap' or 'screw'")
    if p.rail_w * 2 >= p.cav_w:
        raise ValueError("rail_w too large: rails would close the cavity")
    min_web = 0.8
    if p.cav_w > p.max_bridge:
        raise ValueError(f"the floor bridges {p.cav_w:.1f} mm when the base prints open side down (limit {p.max_bridge})")

    if p.cable_exit == "side":
        if abs(p.cable_x) + p.cable_w / 2 > p.cav_l / 2:
            raise ValueError("cable slot falls outside the cavity; reduce |cable_x|")
        if p.cable_side not in (1, -1):
            raise ValueError("cable_side must be +1 or -1")
    elif p.cable_exit == "end" and abs(p.cable_y) + p.cable_w / 2 > p.cav_w / 2:
        raise ValueError("end cable slot is wider than the cavity at cable_y")
    if p.cable_exit == "side_end" and p.use_nozzle:
        if p.exit_x + p.nozzle_r > p.out_x1 - p.corner_r:
            raise ValueError("side nozzle runs into the case's rounded +X corner")
        log.debug("Side exit at x=%.2f on the %s wall, bay %.2f mm", p.exit_x,
                  "+Y" if p.cable_side > 0 else "-Y", p.bay)

    if p.use_nozzle:
        if p.nozzle_valley_r - p.cable_w / 2 < 0.8:
            raise ValueError("nozzle wall too thin in the valleys; raise nozzle_valley_r or narrow cable_w")
        if p.lid_t - p.cable_w / 2 < min_web - 1e-6:
            raise ValueError(f"cable bore leaves {p.lid_t - p.cable_w / 2:.2f} mm of lid over it (lid_t {p.lid_t})")
        if p.cable_z - p.nozzle_r < 0:
            raise ValueError("nozzle hangs below the case back")
        log.debug("Nozzle split at the lid seam z=%.2f: lid half cut flat %.2f mm at the lid face",
                  p.cable_z, max(0.0, p.nozzle_r - p.lid_t))
        if p.cable_exit == "end" and abs(p.cable_y) + p.nozzle_r > p.out_w / 2:
            raise ValueError("nozzle sticks out past the long side of the case")
        if p.closure == "snap" and p.cable_exit == "end":
            h = p.hooks()[1]
            win_lo = h["y"] - p.hook_w / 2 - p.hook_clear
            gap = win_lo - (p.cable_y + p.nozzle_r)
            log.debug("Nozzle to snap release window gap %.2f mm", gap)
            if gap < 0:
                raise ValueError("nozzle covers the cable-end snap release window")

    if p.closure == "screw":
        # Through-bolt: the tip stays inside the case back, the nut pocket keeps a web each side in
        # the end block and stays clear of the lid seam
        tip = p.lid_screw_tip_z
        z_bot, z_top = p.nut_z
        x_web = (p.ear_l - (p.nut_af + 2 * p.nut_clear)) / 2      # flats across X
        if tip < 0:
            raise ValueError(f"M3 x {p.lid_screw_l:g} sticks {-tip:.2f} mm out of the case back; use a shorter screw")
        if x_web < min_web:
            raise ValueError(f"nut pocket leaves {x_web:.2f} mm either side in the end block; raise ear_l")
        if z_top + p.nut_clear > p.base_h - min_web:
            raise ValueError(f"M3 x {p.lid_screw_l:g} is too short: the nut pocket would reach the lid seam")
        for x, y in p.screw_pts:
            if abs(y) + p.screw_head_d / 2 > p.out_w / 2:
                raise ValueError(f"lid screw head at y={y:.2f} hangs off the lid edge")
        log.debug("Lid screws M3 x %g button head: tip z=%.2f, nut z %.2f..%.2f in a pocket from the back, %.2f mm webs",
                  p.lid_screw_l, tip, z_bot, z_top, x_web)
    else:
        # Cantilever strain at full deflection: eps = 1.5 * t * delta / L^2
        strain = 1.5 * p.hook_t * p.barb_h / p.hook_len ** 2
        log.debug("Snap hook flex strain %.2f%% (limit %.2f%%)", strain * 100, p.max_strain * 100)
        if strain > p.max_strain:
            raise ValueError(f"hook strain {strain:.3f} > {p.max_strain}; lengthen or thin the arm")
        if p.hook_len > p.base_h - p.floor - 0.4:
            raise ValueError("hook_len would hit the base floor")
        for h in p.hooks():
            pocket_depth = abs(h["x_win_in"] - h["x_pocket_in"])
            if pocket_depth > p.ear_l - min_web:
                raise ValueError("snap pocket does not fit in the end block; increase ear_l")
            half = p.hook_w / 2 + p.hook_clear
            if abs(h["y"]) + half > p.out_w / 2 - 1.0:
                raise ValueError("snap pocket too close to the long outer wall")
            if h["d"] > 0 and p.cable_exit == "end":
                gap = abs(h["y"] - p.cable_y) - half - p.cable_w / 2
                if gap < min_web:
                    raise ValueError(f"cable-end snap pocket is only {gap:.2f} mm from the cable slot")
                log.debug("Cable-end hook web to slot %.2f mm", gap)

    if p.closure == "snap":
        h = p.hooks()[0]
        # The coupon must contain the whole pocket plus a solid wall stub past it
        if p.out_x0 + p.coupon_l < h["x_pocket_in"] + min_web + 2.0:
            raise ValueError("coupon_l too short to contain the -X snap pocket and a wall stub")

    outer_d = p.window_d_at(p.front_gap + p.lid_t)
    if p.lens_slip:
        depth = p.slip_t + p.slip_glue
        r_rec = p.slip_d / 2 + p.slip_fit
        if p.lid_t - depth < 0.8:
            raise ValueError("slip recess leaves under 0.8 mm of lid above it")
        if p.out_w / 2 - (abs(p.lens_y) + r_rec) < min_web:
            raise ValueError(f"slip recess ({2 * r_rec:.1f} mm) leaves under {min_web} mm to the lid's long edges")
        hole_r = p.window_d_at(p.front_gap + depth) / 2
        seat = p.slip_d / 2 - hole_r
        log.debug("Cover slip %.1f mm: window hole at the ledge %.2f mm dia, seat overlap %.2f mm",
                  p.slip_d, 2 * hole_r, seat)
        if seat < p.slip_min_seat:
            raise ValueError(f"cover slip only overlaps the ledge by {seat:.2f} mm; use a bigger slip")
    if p.mock_mark_lx / 2 + abs(p.lens_x) > p.out_l / 2 - min_web:
        raise ValueError("mockup crosshair X arm runs off the end of the case")
    if p.mock_mark_lx <= outer_d + 4.0:
        raise ValueError("mockup crosshair X arm would be hidden inside the lens window")
    if p.lens_ring:
        seat_in = max(outer_d / 2, p.lens_clear_r)
        if p.lens_ring_d / 2 - seat_in < 1.0:
            raise ValueError(f"protector seat round the window is only {p.lens_ring_d / 2 - seat_in:.2f} mm wide")
        if p.lid_t - p.ring_groove_depth < p.ring_floor - 1e-6:
            raise ValueError(f"lid_t {p.lid_t} leaves under {p.ring_floor} mm over the {p.ring_groove_depth:.2f} mm protector groove")
        # Every accepted ray leaves the lid inside the protector's clear glass
        # Every accepted ray passes the protector's clear glass, at the glass's top face
        need = p.rays_d_at(p.front_gap + p.lid_t + p.protector_glass_t)
        log.debug("Field of view at the protector glass top: %.2f mm across, clear glass %.2f (ASSUMED)", need, p.ring_clear_d)
        if need > p.ring_clear_d:
            raise ValueError(f"the field of view is {need:.2f} mm across at the protector glass, wider than its clear glass "
                             f"({p.ring_clear_d} mm)")
        for x, y in p.screw_pts:
            gap = math.hypot(x - p.lens_x, y - p.lens_y) - p.ring_head_r - p.screw_head_d / 2
            if gap < min_web:
                raise ValueError(f"lid screw at x={x:.1f} runs into the lens-ring head ({gap:.2f} mm)")
        log.debug("Lens ring: D%.2f disc, groove %.2f wide x %.2f deep, head D%.1f, window %.2f in %.1f clear glass",
                  p.lens_ring_d, p.ring_skirt_w, p.ring_groove_depth, 2 * p.ring_head_r, outer_d, p.ring_clear_d)
    elif outer_d / 2 + abs(p.lens_y) > p.out_w / 2 - min_web:
        raise ValueError(f"lens window ({outer_d:.2f} mm) too wide for a {p.out_w:.1f} mm lid")
    if not p.ledge_xs:
        raise ValueError("no room for the lid's hold-down ledges beside the lens block")
    band = p.ledge_w + p.ledge_gusset
    if (band - p.tpu_anchor_w) / 2 < p.tpu_anchor_wall_min - 1e-6:
        raise ValueError(f"TPU anchor ({p.tpu_anchor_w} mm) leaves under {p.tpu_anchor_wall_min} mm of ledge wall")
    if p.tpu_neck_h + p.tpu_spine_h > (p.base_h - p.z_pcb_top - p.tpu_pad_h) - min_web:
        raise ValueError("TPU anchor too tall for the ledge")
    if p.tpu_pad_style not in ("comb", "solid"):
        raise ValueError("tpu_pad_style must be 'comb' or 'solid'")
    if p.tpu_pad_style == "comb" and p.comb_pitch - p.comb_blade_t * math.sqrt(2) < 0.4:
        raise ValueError("comb blades closer than one line: they would print as a solid block")
    if p.label_rows:
        for part in ("lid", "case"):
            _, half, _, _ = label_zone(p, part)
            if 2 * p.label_h + p.label_gap > 2 * half:
                raise ValueError(f"two {p.label_h} mm model rows do not fit the {2 * half:.1f} mm band in the {part}")
        if p.lid_t - p.label_depth < 0.8 or p.floor - p.label_depth < 0.8:
            raise ValueError("label engraving leaves under 0.8 mm of lid or floor")
        if p.case_label_turn not in (0, 180):
            raise ValueError(f"case_label_turn must be 0 or 180, got {p.case_label_turn}")
    if p.cav_w / 2 - p.ledge_gap - p.ledge_w - p.ledge_gusset < p.lens_block / 2 and \
            any(x0 < p.lens_x + p.lens_block / 2 and x1 > p.lens_x - p.lens_block / 2 for x0, x1 in p.ledge_xs):
        raise ValueError("hold-down ledge overlaps the lens block")
    log.debug("Diagonal FOV %.1f deg, window d=%.2f (inner) -> %.2f (outer)",
              2 * math.degrees(math.atan(p.tan_half_dfov)), p.window_d_at(p.front_gap), outer_d)
    log.debug("Parameter validation passed")


def _box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    """Axis-aligned box from absolute bounds (any corner order)."""
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return (cq.Workplane("XY").workplane(offset=z0).center((x0 + x1) / 2, (y0 + y1) / 2)
            .box(x1 - x0, y1 - y0, z1 - z0, centered=(True, True, False)))


def build_nozzle(p: Params) -> cq.Workplane:
    """
    Solid ridged nozzle (bore and slot are cut later together with the end block).

    Profile, moving outward along +X: full-radius collar, then barbs that ramp
    down toward the tip and step back up vertically. The vertical faces point
    at the case, so recovered heat shrink sitting in a valley has to climb a
    sheer step to slide off: same idea as a hose barb.
    """
    r, rv, c, n, pitch = p.nozzle_r, p.nozzle_valley_r, p.nozzle_collar_l, p.nozzle_ridges, p.ridge_pitch
    pts = [(0.0, 0.0), (0.0, r), (c, r)]
    for i in range(1, n + 1):
        x = c + i * pitch
        pts.append((x, rv))
        if i < n:
            pts.append((x, r))          # sheer catch face
    pts += [(p.nozzle_l, rv), (p.nozzle_l, 0.0)]
    log.debug("Nozzle profile: %s", pts)

    body = (cq.Workplane("XY").polyline(pts).close()
            .revolve(360, (0, 0, 0), (1, 0, 0))
            .translate((-0.2, 0, p.cable_z)))  # 0.2 overlap fuses it to the wall face
    # Flat on top at the lid's outer face, so the lid's half lies on the bed as printed
    return p.place_exit(body).intersect(_box(-200, 200, -200, 200, -50, p.base_h + p.lid_t))


def nozzle_half(p: Params, upper: bool) -> cq.Workplane:
    """The nozzle's half above (lid) or below (base) the lid seam, outside the wall, bore cut."""
    seam = p.cable_z
    zs = (seam, seam + 50) if upper else (seam - 50, seam)
    half = build_nozzle(p).intersect(_box(-200, 200, -200, 200, *zs))
    return half.cut(_cable_bore(p, -1, p.cable_w / 2))


def _cable_bore(p: Params, u0: float, r: float) -> cq.Workplane:
    """Cylinder on the cable axis from exit-frame u0 (negative = inside the wall) to past the nozzle tip."""
    u1 = p.nozzle_l + 0.1
    return p.place_exit(cq.Workplane().add(cq.Solid.makeCylinder(r, u1 - u0, pnt=cq.Vector(u0, 0, p.cable_z),
                                                                 dir=cq.Vector(1, 0, 0))))


def _exit_box(p: Params, u0, u1, v0, v1, z0, z1) -> cq.Workplane:
    """Box given in the exit frame."""
    return p.place_exit(_box(u0, u1, v0, v1, z0, z1))


def mock_cable(p: Params) -> cq.Workplane:
    """Cable stand-in along the bore, cable_clear smaller in radius than the bore."""
    return _cable_bore(p, -(p.exit_wall + 0.1), p.cable_w / 2 - p.cable_clear)


def print_lid(p: Params, part: cq.Workplane) -> cq.Workplane:
    """Lid (or lid coupon) in print orientation: outer face on the bed, ribs and hooks up, no supports."""
    return part.translate((0, 0, -(p.base_h + p.lid_t))).rotate((0, 0, 0), (1, 0, 0), 180)


def print_base(p: Params, part: cq.Workplane) -> cq.Workplane:
    """
    Base in print orientation: open side (the lid seam) down on the bed, so its half of the
    split nozzle lies split face down. The floor prints as a bridge across the cavity.
    """
    return part.translate((0, 0, -p.base_h)).rotate((0, 0, 0), (1, 0, 0), 180)


def build_base(p: Params) -> cq.Workplane:
    """Tray: PCB drops in lens-up and rests on two side rails."""
    log.info("Building base: %.1f x %.1f x %.1f mm, cable=%s, closure=%s",
             p.out_l, p.out_w, p.base_h, p.cable_exit, p.closure)
    hw, cw = p.out_w / 2, p.cav_w / 2

    base = _box(p.out_x0, p.out_x1, -hw, hw, 0, p.base_h).edges("|Z").fillet(p.corner_r)
    base = base.cut(_box(p.cav_x0, p.cav_x1, -cw, cw, p.floor, p.base_h + 1))

    for side in (1, -1):
        base = base.union(_box(p.cav_x0, p.cav_l / 2, side * cw, side * (cw - p.rail_w),
                               p.floor, p.z_pcb_bottom))
    log.debug("PCB seat z=%.2f, PCB top z=%.2f, lens top z=%.2f",
              p.z_pcb_bottom, p.z_pcb_top, p.z_lens_top)

    if p.cable_exit in ("end", "side_end"):
        x0 = p.cav_l / 2
        for side in (1, -1):
            base = base.union(_box(x0, x0 + p.stop_l, side * cw, side * (cw - p.stop_w),
                                   p.floor, p.z_pcb_top + 1.0))
        if p.use_nozzle:
            # Lower half of the nozzle, and the lower half of the bore as a groove in the wall top
            base = base.union(nozzle_half(p, upper=False))
            base = base.cut(_cable_bore(p, -(p.exit_wall + 0.1), p.cable_w / 2))
            log.debug("Nozzle: axis z=%.2f (lid seam), peak r=%.2f, valley r=%.2f, length %.1f",
                      p.cable_z, p.nozzle_r, p.nozzle_valley_r, p.nozzle_l)
        else:
            base = base.cut(_box(p.cav_x1 - 0.1, p.out_x1 + 0.1,
                                 p.cable_y - p.cable_w / 2, p.cable_y + p.cable_w / 2,
                                 p.floor, p.base_h + 1))
        log.debug("Cable exit %s, w=%.2f, bay %.1f mm", p.cable_exit, p.cable_w, p.bay)
    else:
        y_in = p.cable_side * (cw - p.rail_w - 0.1)
        y_out = p.cable_side * (hw + 0.1)
        base = base.cut(_box(p.cable_x - p.cable_w / 2, p.cable_x + p.cable_w / 2,
                             y_in, y_out, p.floor, p.base_h + 1))
        log.debug("Side slot x=%.1f on %s wall", p.cable_x, "+Y" if p.cable_side > 0 else "-Y")

    braces = build_head_braces(p)
    if braces is not None:
        base = base.union(braces)
    label = build_label(p, "case")
    if label is not None:
        base = base.cut(label)

    if p.closure == "screw":
        _, z_top = p.nut_z
        for x, y in p.screw_pts:
            # Clearance hole all the way through, and a hex pocket from the back up to the nut
            base = base.cut(cq.Workplane().add(cq.Solid.makeCylinder(
                p.screw_clear_d / 2, p.base_h + 2, pnt=cq.Vector(x, y, -1), dir=cq.Vector(0, 0, 1))))
            base = base.cut(cq.Workplane("XY", origin=(x, y, -1)).transformed(rotate=(0, 0, 30))
                            .polygon(6, p.nut_pocket_d).extrude(z_top + p.nut_clear + 1))
        log.debug("Lid through-bolts at %s, nut pockets from the back to z=%.2f", p.screw_pts, z_top + p.nut_clear)
    else:
        for h in p.hooks():
            half = p.hook_w / 2 + p.hook_clear
            # Vertical pocket, open at the top, deep enough for the arm tip plus clearance
            base = base.cut(_box(h["x_win_in"], h["x_pocket_in"], h["y"] - half, h["y"] + half,
                                 h["z_tip"] - 0.4, p.base_h + 1))
            # Window through the end face: barb sits here; its top edge is the catch
            base = base.cut(_box(h["x_face"] + h["d"] * 0.1, h["x_win_in"] - h["d"] * 0.1,
                                 h["y"] - half, h["y"] + half,
                                 h["z_tip"] - 0.4, h["z_catch"] + 0.1))
            log.debug("Snap pocket %s end: y=%.2f, catch z=%.2f", "+X" if h["d"] > 0 else "-X",
                      h["y"], h["z_catch"])
    return base


def _hook(p: Params, h: dict) -> cq.Workplane:
    """Cantilever arm plus barb, modelled in assembled position."""
    d, y, hw = h["d"], h["y"], p.hook_w / 2
    arm = _box(h["x_arm_in"], h["x_arm_out"], y - hw, y + hw, h["z_tip"], p.base_h)
    # Barb profile in the XZ plane: flat catch face on top, ramp underneath toward the tip
    xa, xb = h["x_arm_out"], h["x_arm_out"] + d * p.barb_h
    z0, z1, z2 = h["z_tip"], h["z_tip"] + p.barb_ramp, h["z_catch"]
    barb = (cq.Workplane("XZ", origin=(0, y + hw, 0))
            .polyline([(xa, z0), (xb, z1), (xb, z2), (xa, z2)]).close()
            .extrude(p.hook_w))
    return arm.union(barb)


def build_lid(p: Params) -> cq.Workplane:
    """Flat lid with FOV-sized conical lens window, hold-down ribs and closure features."""
    z0, hw = p.base_h, p.out_w / 2
    d_in, d_out = p.window_d_at(p.front_gap), p.window_d_at(p.front_gap + p.lid_t)
    log.info("Building lid: %.1f x %.1f x %.1f mm, cone window %.2f -> %.2f mm",
             p.out_l, p.out_w, p.lid_t, d_in, d_out)

    lid = _box(p.out_x0, p.out_x1, -hw, hw, z0, z0 + p.lid_t).edges("|Z").fillet(p.corner_r)
    if p.lens_ring:
        lid = lid.union(build_ring_head(p, z0, z0 + p.lid_t))
        # Groove for the protector's skirt, down from the outer face, round the flush ring disc
        r0, r1 = p.lens_ring_d / 2, p.lens_ring_d / 2 + p.ring_skirt_w
        zg = z0 + p.lid_t - p.ring_groove_depth
        groove = (cq.Workplane().add(cq.Solid.makeCylinder(r1, p.ring_groove_depth + 1, pnt=cq.Vector(p.lens_x, p.lens_y, zg)))
                  .cut(cq.Workplane().add(cq.Solid.makeCylinder(r0, p.ring_groove_depth + 2, pnt=cq.Vector(p.lens_x, p.lens_y, zg - 0.5)))))
        lid = lid.cut(groove)

    eps = 0.05
    slope = (d_out - d_in) / 2 / p.lid_t
    cone = cq.Solid.makeCone(d_in / 2 - slope * eps, d_out / 2 + slope * eps, p.lid_t + 2 * eps,
                             pnt=cq.Vector(p.lens_x, p.lens_y, z0 - eps), dir=cq.Vector(0, 0, 1))
    lid = lid.cut(cq.Workplane().add(cone))
    # Straight-through clearance round the lens block, under the cone's wider top
    lid = lid.cut(cq.Workplane().add(cq.Solid.makeCylinder(p.lens_clear_r, p.lid_t + 2,
                                                           pnt=cq.Vector(p.lens_x, p.lens_y, z0 - 1))))
    if p.lens_slip:
        lid = lid.cut(build_slip_recess(p))

    if p.closure == "screw":
        # Clearance holes for the button heads, as explicit solids: a face workplane once put the
        # holes 2.85 mm off in X (base pilots too), breaking the +X hole out of the end face
        for x, y in p.screw_pts:
            hole = cq.Solid.makeCylinder(p.screw_clear_d / 2, p.lid_t + 2, pnt=cq.Vector(x, y, z0 - 1),
                                         dir=cq.Vector(0, 0, 1))
            lid = lid.cut(cq.Workplane().add(hole))
    else:
        for h in p.hooks():
            lid = lid.union(_hook(p, h))
        log.debug("Added %d snap hooks", len(p.hooks()))

    if p.use_nozzle:
        # Upper half of the nozzle, and the upper half of the bore as a groove in the lid underside
        lid = lid.union(nozzle_half(p, upper=True))
        lid = lid.cut(_cable_bore(p, -(p.exit_wall + 0.1), p.cable_w / 2))

    lid = lid.union(build_ledges(p))
    label = build_label(p, "lid")
    if label is not None:
        lid = lid.cut(label)
    return lid


def label_zone(p: Params, part: str):
    """
    Where a part's label goes: ([model run, tag run] as (x0, x1), half-width of the band across Y,
    the engraved face's z, and the face's outward normal z). Lid: the underside between the
    ledges, one run each side of the lens. Case: the floor top between the rails, split in two.
    """
    if part == "lid":
        half = p.cav_w / 2 - p.ledge_gap - p.ledge_w - p.ledge_gusset - p.label_margin
        return model_label_runs(p), half, p.base_h, -1
    half = p.cav_w / 2 - p.rail_w - p.label_margin
    x0, x1 = p.cav_x0 + 1.0, p.cav_l / 2 - 1.0
    mid = (x0 + x1) / 2
    return [(x0, mid - 0.5), (mid + 0.5, x1)], half, p.floor, 1


def build_label(p: Params, part: str):
    """
    A part's label, engraved label_depth into the face label_zone() names: the model on two rows
    centred in the first run, the part name (lid_tag / case_tag) as large as the band allows in
    the second, reading the right way round from inside the case. None when there is no label.
    """
    if not p.label_rows:
        return None
    runs, half, z, nz = label_zone(p, part)
    tag = p.lid_tag if part == "lid" else p.case_tag
    up = (0, -1, 0) if nz < 0 else (0, 1, 0)          # the face's plane 'up', in world Y
    xdir = 1
    if part == "case" and p.case_label_turn == 180:
        # Each line turned 180 deg in place: reads the other way along X, rows swap, and the runs swap
        # so it still reads model first, then the part name
        up, xdir = (0, -up[1], 0), -1
        runs = runs[::-1]
    out = None

    def text(xc, dy, line, h):
        # Start 0.01 mm proud of the face (outward, along nz) so the cut opens through it; the old
        # `z - nz * 0.01` started 0.01 mm inside and left every label a sealed void under a skin
        plane = cq.Plane(origin=(xc, p.lens_y + up[1] * dy, z + nz * 0.01), xDir=(xdir, 0, 0), normal=(0, 0, nz))
        return cq.Workplane(plane).text(line, h, -(p.label_depth + 0.01), kind="bold",
                                        halign="center", valign="center", combine=False, clean=False)
    (m0, m1), (t0, t1) = runs
    row = (p.label_h + p.label_gap) / 2
    for dy, line in zip((row, -row), p.label_rows):
        t = text((m0 + m1) / 2, dy, line, p.label_h)
        out = t if out is None else out.union(t)
    out = out.union(text((t0 + t1) / 2, 0.0, tag, min(p.tag_h_max, 2 * half)))
    return out


def check_label(p: Params, part: str, shape: cq.Workplane) -> None:
    """The part's label lies inside its runs and band, and really cuts the part."""
    label = build_label(p, part)
    if label is None:
        return
    runs, half, z, nz = label_zone(p, part)
    x_lo, x_hi = min(r[0] for r in runs), max(r[1] for r in runs)
    b = label.val().BoundingBox() if len(label.solids().vals()) == 1 else \
        cq.Workplane().add(cq.Compound.makeCompound(label.solids().vals())).val().BoundingBox()
    if b.xmin < x_lo - 1e-6 or b.xmax > x_hi + 1e-6 or max(abs(b.ymin - p.lens_y), abs(b.ymax - p.lens_y)) > half + 1e-6:
        raise RuntimeError(f"{part} label runs outside its band (x {b.xmin:.1f}..{b.xmax:.1f} vs {x_lo:.1f}..{x_hi:.1f}, "
                           f"y half {max(abs(b.ymin), abs(b.ymax)):.2f} vs {half:.2f})")
    # The cut must cross the face it engraves, or it leaves a sealed void under a skin
    past_face = b.zmax - z if nz > 0 else z - b.zmin
    if past_face < 1e-3:
        raise RuntimeError(f"{part} label stops {-past_face:.3f} mm short of its face: a sealed void, not an engraving")
    for sol in label.solids().vals():
        sb = sol.BoundingBox()
        inside = [r for r in runs if sb.xmin >= r[0] - 1e-6 and sb.xmax <= r[1] + 1e-6]
        if not inside:
            raise RuntimeError(f"{part} label glyph at x {sb.xmin:.1f}..{sb.xmax:.1f} straddles the gap between runs")
    if sum(s_.Volume() for s_ in label.intersect(shape).solids().vals()) > 1e-6:
        raise RuntimeError(f"{part} label was not cut out of the {part}")


def model_label_runs(p: Params) -> list:
    """(x0, x1) of the two label runs on the lid underside: the ledge runs, kept off the ring groove."""
    keep = (p.lens_ring_d / 2 + p.ring_skirt_w + 0.8) if p.lens_ring else p.lens_clear_r + 0.8
    runs = []
    for x0, x1 in p.ledge_xs:
        if x1 <= p.lens_x:
            runs.append((x0, min(x1, p.lens_x - keep)))
        else:
            runs.append((max(x0, p.lens_x + keep), x1))
    return runs


def build_ring_head(p: Params, z0: float, z1: float) -> cq.Workplane:
    """Round head on the lid outline at the lens, big enough for the lens ring, its groove and a wall."""
    return cq.Workplane().add(cq.Solid.makeCylinder(p.ring_head_r, z1 - z0, pnt=cq.Vector(p.lens_x, p.lens_y, z0)))


def build_head_braces(p: Params) -> cq.Workplane:
    """
    Tapered buttresses under the lid head where it overhangs both long walls: in each cross-section
    a triangle from the wall face at the seam out to the head's edge, and down the wall face
    head_brace_ratio x the overhang, clipped to the head's round outline. Part of the base; None
    when the head does not overhang.
    """
    hw, r = p.out_w / 2, p.ring_head_r
    over = r - hw - abs(p.lens_y)
    if not p.lens_ring or over <= 0:
        return None
    z1 = p.base_h
    h = min(p.head_brace_ratio * over, z1)        # never below the case back (the thin-floor case is short)
    head = cq.Workplane().add(cq.Solid.makeCylinder(r, h + 0.01, pnt=cq.Vector(p.lens_x, p.lens_y, z1 - h)))
    out = None
    for side in (1, -1):
        tri = [(side * (hw - 0.01), z1), (side * r, z1), (side * (hw - 0.01), z1 - h)]
        wedge = cq.Workplane("YZ", origin=(p.lens_x - r - 1, 0, 0)).polyline(tri).close().extrude(2 * r + 2)
        brace = head.intersect(wedge)
        out = brace if out is None else out.union(brace)
    log.debug("Head braces: %.2f mm overhang each side, %.1f mm tall", over, h)
    return out


def _ledge_band(p: Params, side: int):
    """(y_wall, y_inner) of the hold-down band on one side: ledge_gap off the wall, ledge_w + gusset wide."""
    y_wall = side * (p.cav_w / 2 - p.ledge_gap)
    return y_wall, y_wall - side * (p.ledge_w + p.ledge_gusset)


def _tpu_anchor(p: Params, yc: float, x0: float, x1: float, z_pad: float, up: int = 1) -> cq.Workplane:
    """
    TPU rivet chain for a pad whose top face is z_pad under a rigid ledge run x0..x1 (centred on yc):
    necks tpu_neck_h tall through the ledge tip, joined by a spine above them. up = +1 when the
    ledge is above the pad (lid frame), -1 when below (the coupon as printed). Cut it from the
    ledge and union it to the pad.
    """
    xs0, xs1 = x0 + p.tpu_anchor_end, x1 - p.tpu_anchor_end
    span = xs1 - xs0
    n = int((span - p.tpu_neck_l) // p.tpu_anchor_pitch) + 1
    if n < 2:
        raise ValueError(f"ledge run {x1 - x0:.1f} mm too short for two TPU anchor necks")
    lead = (span - p.tpu_neck_l - (n - 1) * p.tpu_anchor_pitch) / 2     # centre the necks on the spine
    a = p.tpu_anchor_w / 2
    zr = lambda z0, h: (z_pad + up * z0, z_pad + up * (z0 + h))
    out = None
    for i in range(n):
        xn = xs0 + lead + i * p.tpu_anchor_pitch
        za, zb = zr(-0.01, p.tpu_neck_h + 0.02)
        neck = _box(xn, xn + p.tpu_neck_l, yc - a, yc + a, min(za, zb), max(za, zb))
        out = neck if out is None else out.union(neck)
    za, zb = zr(p.tpu_neck_h, p.tpu_spine_h)
    return out.union(_box(xs0, xs1, yc - a, yc + a, min(za, zb), max(za, zb)))


def _tpu_pad_body(p: Params, x0: float, x1: float, y_a: float, y_b: float, z_pad: float, z_tip: float) -> cq.Workplane:
    """
    One pad (without its anchor) between the ledge tip z_pad and the tip z_tip, across y_a..y_b,
    along x0..x1, in p.tpu_pad_style. Works either way up (z_tip below or above z_pad).
    """
    lo, hi = min(y_a, y_b), max(y_a, y_b)
    if p.tpu_pad_style == "solid":
        return _box(x0, x1, lo, hi, min(z_pad, z_tip), max(z_pad, z_tip))
    d = 1 if z_tip < z_pad else -1                  # +1: blades hang down from the ledge
    z_base = z_pad - d * p.comb_base_t
    pad = _box(x0, x1, lo, hi, min(z_pad, z_base), max(z_pad, z_base))
    h = abs(z_base - z_tip)                         # blade height = its run along X at 45 deg
    w = p.comb_blade_t * math.sqrt(2)               # blade width along X (a 45 deg cut)
    n = int((x1 - x0 - h - w) // p.comb_pitch) + 1
    for b in range(n):
        xb = x0 + b * p.comb_pitch
        prof = [(xb, z_base + d * 0.01), (xb + w, z_base + d * 0.01), (xb + w + h, z_tip), (xb + h, z_tip)]
        pad = pad.union(cq.Workplane("XZ", origin=(0, hi, 0)).polyline(prof).close().extrude(hi - lo))
    return pad


def build_ledges(p: Params) -> cq.Workplane:
    """
    Rigid hold-down ledges hanging from the lid along both long cavity walls, ledge_gap off the wall,
    ledge_w + ledge_gusset thick, stopping tpu_pad_h above the board (the TPU pads go the rest of
    the way), with the pads' TPU anchors (_tpu_anchor) cut out of the tip. Extruded along X over each
    run in ledge_xs.
    """
    z0, z_pad = p.base_h, p.z_pcb_top + p.tpu_pad_h
    out = None
    for side in (1, -1):
        y_wall, y_in = _ledge_band(p, side)
        yc = (y_wall + y_in) / 2
        for x0, x1 in p.ledge_xs:
            run = _box(x0, x1, y_wall, y_in, z_pad, z0 + 0.01)
            run = run.cut(_tpu_anchor(p, yc, x0, x1, z_pad))
            out = run if out is None else out.union(run)
    log.debug("Ledges: rigid %.2f mm, %.1f mm thick, stop %.1f mm above the board; runs %s", z0 - z_pad,
              p.ledge_w + p.ledge_gusset, p.tpu_pad_h, p.ledge_xs)
    return out


def build_tpu_pads(p: Params) -> cq.Workplane:
    """
    The TPU hold-down pads (a second part of the lid, printed in TPU in the same job): under each
    ledge run, the band's width, from the ledge down to tpu_preload past the board top (a comb by
    default, see tpu_pad_style), anchored up into the ledge. Assembled position, case frame.
    """
    z_pad, z_bot = p.z_pcb_top + p.tpu_pad_h, p.z_pcb_top - p.tpu_preload
    out = None
    for side in (1, -1):
        y_wall, y_in = _ledge_band(p, side)
        yc = (y_wall + y_in) / 2
        for x0, x1 in p.ledge_xs:
            pad = _tpu_pad_body(p, x0, x1, y_wall, y_in, z_pad, z_bot).union(_tpu_anchor(p, yc, x0, x1, z_pad))
            out = pad if out is None else out.union(pad)
    return out


def coupon_box(p: Params) -> cq.Workplane:
    """Bounding slab for the snap test coupon: the -X end of the case, coupon_l long."""
    return _box(p.out_x0 - 1, p.out_x0 + p.coupon_l, -50, 50, -1, 50)


def build_coupon(p: Params, base: cq.Workplane, lid: cq.Workplane) -> tuple:
    """Slice the -X end off base and lid (assembled position) for a print test of the snap."""
    box = coupon_box(p)
    return base.intersect(box), lid.intersect(box)


def build_size_mockup(p: Params) -> cq.Workplane:
    """
    Solid stand-in for the assembled case: base plus lid envelope, nozzle with
    cable channel, the lid's FOV cone, and an engraved crosshair on the lens
    axis. Its outside shape matches the real assembly (checked in self_check).
    """
    hw, z_top = p.out_w / 2, p.base_h + p.lid_t
    log.info("Building size mockup: %.1f x %.1f x %.1f mm", p.out_l, p.out_w, z_top)
    body = _box(p.out_x0, p.out_x1, -hw, hw, 0, z_top).edges("|Z").fillet(p.corner_r)
    if p.lens_ring:
        body = body.union(build_ring_head(p, p.base_h, z_top))
        braces = build_head_braces(p)
        if braces is not None:
            body = body.union(braces)
    if p.use_nozzle:
        body = body.union(build_nozzle(p))
        r_b = p.cable_w / 2
        body = body.cut(_cable_bore(p, -0.2, r_b))
    # Lens window cone, same as the lid, so the opening reads true
    d_in, d_out = p.window_d_at(p.front_gap), p.window_d_at(p.front_gap + p.lid_t)
    slope = (d_out - d_in) / 2 / p.lid_t
    eps = 0.05
    cone = cq.Solid.makeCone(d_in / 2 - slope * eps, d_out / 2 + slope * eps, p.lid_t + 2 * eps,
                             pnt=cq.Vector(p.lens_x, p.lens_y, p.base_h - eps), dir=cq.Vector(0, 0, 1))
    body = body.cut(cq.Workplane().add(cone))
    # Crosshair on the lens axis, engraved into the top face around the cone
    half_lx, half_w = p.mock_mark_lx / 2, p.mock_mark_w / 2
    half_ly = hw - p.mock_mark_edge
    z0 = z_top - p.mock_mark_d
    for (dx, dy) in ((half_lx, half_w), (half_w, half_ly)):
        body = body.cut(_box(p.lens_x - dx, p.lens_x + dx, p.lens_y - dy, p.lens_y + dy, z0, z_top + 1))
    log.debug("Mockup crosshair %.1f x %.1f mm, %.1f deep at lens (%.1f, %.1f)",
              2 * half_lx, 2 * half_ly, p.mock_mark_d, p.lens_x, p.lens_y)
    return body


def build_fov_pyramid(p: Params, aspect_w: float, aspect_h: float) -> cq.Workplane:
    """
    Field-of-view reference solid: apex at the lens front centre, opening along
    +Z, fov_ref_len long. The sensor long axis is ASSUMED along X.
    """
    hfov, vfov = p.fov_deg_for_aspect(aspect_w, aspect_h)
    half_x = p.fov_ref_len * math.tan(math.radians(hfov / 2))
    half_y = p.fov_ref_len * math.tan(math.radians(vfov / 2))
    apex = 0.02   # loft needs a non-degenerate start; 0.02 mm square at the lens front
    log.debug("FOV pyramid %g:%g -> %.1f x %.1f deg, %.0f x %.0f mm at %.0f mm",
              aspect_w, aspect_h, hfov, vfov, 2 * half_x, 2 * half_y, p.fov_ref_len)
    return (cq.Workplane("XY", origin=(p.lens_x, p.lens_y, p.z_lens_top + 0.01)).rect(apex, apex)
            .workplane(offset=p.fov_ref_len).rect(2 * half_x, 2 * half_y).loft())


def slip_recess_depth(p: Params) -> float:
    return p.slip_t + p.slip_glue


def build_slip_recess(p: Params) -> cq.Workplane:
    """Round pocket up into the lid underside, centred on the lens."""
    r = p.slip_d / 2 + p.slip_fit
    return cq.Workplane().add(cq.Solid.makeCylinder(r, slip_recess_depth(p) + 0.01,
                                                    pnt=cq.Vector(p.lens_x, p.lens_y, p.base_h - 0.01),
                                                    dir=cq.Vector(0, 0, 1)))


def build_slip(p: Params) -> cq.Workplane:
    """The cover slip itself, seated against the top of the recess (glue film below the lid)."""
    z_top = p.base_h + slip_recess_depth(p)
    return cq.Workplane().add(cq.Solid.makeCylinder(p.slip_d / 2, p.slip_t,
                                                    pnt=cq.Vector(p.lens_x, p.lens_y, z_top - p.slip_glue - p.slip_t),
                                                    dir=cq.Vector(0, 0, 1)))


def build_ray_envelope(p: Params, length: float) -> cq.Workplane:
    """
    Every ray the lens can accept (full 4:3 sensor), out to `length` above the lens front.

    The entrance aperture is a disc of aperture_d; the frame is a pyramid. Their
    Minkowski sum at height h is the h-scaled frame rectangle with corners
    rounded by the aperture radius, which is linear in h, so a loft between two
    rounded rectangles is exact. A point-apex pyramid would miss vignetting
    because the real aperture is 3 mm wide.
    """
    r = p.aperture_d / 2
    tan_h = math.tan(math.radians(p.hfov_deg / 2))
    tan_v = tan_h * p.aspect_h / p.aspect_w
    eps = 0.01   # keeps the start section a valid rounded rectangle, not a bare circle

    def section(h: float) -> cq.Sketch:
        return (cq.Sketch().rect(2 * (h * tan_h + r) + eps, 2 * (h * tan_v + r) + eps)
                .vertices().fillet(r))

    z0 = p.z_lens_top + 0.01
    return (cq.Workplane("XY", origin=(p.lens_x, p.lens_y, z0))
            .placeSketch(section(0.0), section(length).moved(cq.Location(cq.Vector(0, 0, length))))
            .loft())


def mock_protector(p: Params) -> cq.Workplane:
    """
    Stand-in iPhone lens protector on the lid's ring replica (assembled, case frame): a glass disc
    the ring's diameter sitting on the ring top, and an aluminium skirt round the ring reaching into
    the groove. Typical sizes, ASSUMED; it shows the part and proves the groove takes one.
    """
    z_top = p.base_h + p.lid_t
    r = p.lens_ring_d / 2
    glass = cq.Solid.makeCylinder(r + p.protector_skirt_t, p.protector_glass_t,
                                  pnt=cq.Vector(p.lens_x, p.lens_y, z_top))
    skirt = (cq.Workplane().add(cq.Solid.makeCylinder(r + p.protector_skirt_t, p.protector_skirt_l + 0.01,
                                                      pnt=cq.Vector(p.lens_x, p.lens_y, z_top - p.protector_skirt_l)))
             .cut(cq.Workplane().add(cq.Solid.makeCylinder(r + 0.05, p.protector_skirt_l + 1,
                                                           pnt=cq.Vector(p.lens_x, p.lens_y, z_top - p.protector_skirt_l - 0.5)))))
    return skirt.union(cq.Workplane().add(glass))


def mock_module(p: Params) -> cq.Workplane:
    """Stand-in for the camera: the PCB, the square module block and the round lens barrel on top."""
    pcb = _box(-p.pcb_l / 2, p.pcb_l / 2, -p.pcb_w / 2, p.pcb_w / 2, p.z_pcb_bottom, p.z_pcb_top)
    hb = p.lens_block / 2
    block = _box(p.lens_x - hb, p.lens_x + hb, p.lens_y - hb, p.lens_y + hb, p.z_pcb_top, p.z_pcb_top + p.lens_block_h)
    barrel = cq.Workplane().add(cq.Solid.makeCylinder(p.lens_barrel_d / 2, p.lens_barrel_h + 0.01,
                                                      pnt=cq.Vector(p.lens_x, p.lens_y, p.z_pcb_top + p.lens_block_h - 0.01)))
    return pcb.union(block).union(barrel)


def self_check(p: Params, base: cq.Workplane, lid: cq.Workplane) -> None:
    """Interference and validity checks against a mock module."""
    module = mock_module(p)
    checks = {"base vs lid": base.intersect(lid),
              "base vs module": base.intersect(module),
              "lid vs module": lid.intersect(module)}
    if p.use_nozzle:
        cable = mock_cable(p)
        checks.update({"cable vs base": cable.intersect(base), "cable vs lid": cable.intersect(lid)})
        # Outside the wall, the base's half + the lid's half must rebuild the whole ridged nozzle
        # (minus the bore), or the heat shrink has a gap to fall into
        r_out = p.nozzle_r + 1
        zone = _exit_box(p, 0, p.nozzle_l + 1, -r_out, r_out, -50, 50)
        want = build_nozzle(p).cut(_cable_bore(p, -1, p.cable_w / 2)).intersect(zone).val().Volume()
        got = sum(s_.Volume() for part in (base, lid) for s_ in part.intersect(zone).solids().vals())
        log.debug("Nozzle outside the wall: base half + lid half = %.2f mm^3, full nozzle = %.2f mm^3", got, want)
        if abs(got - want) > 0.01 * want:
            raise RuntimeError(f"base half + lid half ({got:.1f} mm^3) do not rebuild the nozzle ({want:.1f} mm^3)")
    if p.closure == "screw":
        # Each lid screw (M3 shank, tip to lid top) and its nut, in place, must sit in free space
        z_bot, _ = p.nut_z
        for i, (x, y) in enumerate(p.screw_pts):
            shank = cq.Workplane().add(cq.Solid.makeCylinder(
                1.5, p.base_h + p.lid_t - p.lid_screw_tip_z,
                pnt=cq.Vector(x, y, p.lid_screw_tip_z), dir=cq.Vector(0, 0, 1)))
            nut = (cq.Workplane("XY", origin=(x, y, z_bot)).transformed(rotate=(0, 0, 30))
                   .polygon(6, p.nut_corner).extrude(p.nut_t))       # flats across X, as the pocket
            checks.update({f"screw {i} vs base": shank.intersect(base), f"screw {i} vs lid": shank.intersect(lid),
                           f"nut {i} vs base": nut.intersect(base), f"nut {i} vs lid": nut.intersect(lid)})
    if p.label_rows:
        check_label(p, "lid", lid)
        check_label(p, "case", base)
    pads = build_tpu_pads(p)
    pcb = _box(-p.pcb_l / 2, p.pcb_l / 2, -p.pcb_w / 2, p.pcb_w / 2, p.z_pcb_bottom, p.z_pcb_top)
    checks["TPU pads vs lid"] = pads.intersect(lid)
    checks["TPU pads vs camera module (above the board)"] = pads.intersect(module.cut(pcb))
    checks["TPU pads vs base"] = pads.intersect(base)
    # Interlock: nudged 0.3 mm off the board (-Z, the pull-off direction), along the ledge (+-X) or
    # across it (+-Y), the pads must run into the rigid lid. A pad held only by adhesion fails -Z.
    # Proves translation is blocked; says nothing about tear strength.
    for d in [(0, 0, -0.3), (0.3, 0, 0), (-0.3, 0, 0), (0, 0.3, 0), (0, -0.3, 0)]:
        hit = sum(s_.Volume() for s_ in pads.translate(d).intersect(lid).solids().vals())
        log.debug("TPU pads nudged %s: %.3f mm^3 into the lid", d, hit)
        if hit < 1e-3:
            raise RuntimeError(f"TPU pads are not interlocked: free to move {d}")
    pressed = sum(s_.Volume() for s_ in pads.intersect(pcb).solids().vals())
    log.debug("TPU pads press %.2f mm^3 into the board (preload %.2f mm)", pressed, p.tpu_preload)
    if pressed <= 0:
        raise RuntimeError("TPU pads do not reach the board")
    if p.lens_ring:
        # A typical protector seats on the ring with its skirt in the groove, touching nothing else
        checks["protector vs lid"] = mock_protector(p).intersect(lid)
    for name, solid in checks.items():
        vol = sum(s.Volume() for s in solid.solids().vals())
        log.debug("Interference %s: %.4f mm^3", name, vol)
        if vol > 1e-6:
            raise RuntimeError(f"Interference detected ({name}): {vol:.3f} mm^3")
    for name, part in (("base", base), ("lid", lid)):
        if len(part.solids().vals()) != 1 or not part.val().isValid():
            raise RuntimeError(f"{name} is not a single valid solid")
    # Size mockup must match the assembled envelope it stands in for. Base and
    # lid are built by separate code paths, so this catches drift between them
    # and the mockup; it cannot catch a wrong Params value shared by all three.
    mockup = build_size_mockup(p)
    if len(mockup.solids().vals()) != 1 or not mockup.val().isValid():
        raise RuntimeError("size mockup is not a single valid solid")
    asm = base.union(lid)
    bb_asm = asm.val().BoundingBox()
    bb_mock = mockup.val().BoundingBox()
    for axis in ("xmin", "xmax", "ymin", "ymax", "zmin", "zmax"):
        delta = abs(getattr(bb_asm, axis) - getattr(bb_mock, axis))
        if delta > 0.01:
            raise RuntimeError(f"size mockup {axis} differs from the assembly by {delta:.3f} mm")
    log.debug("Size mockup envelope matches assembly: %.2f x %.2f x %.2f mm",
              bb_mock.xlen, bb_mock.ylen, bb_mock.zlen)
    if p.closure == "snap":
        c_base, c_lid = build_coupon(p, base, lid)
        for name, part in (("coupon base", c_base), ("coupon lid", c_lid)):
            if len(part.solids().vals()) != 1 or not part.val().isValid():
                raise RuntimeError(f"{name} is not a single valid solid")
        # The whole -X hook must be inside the coupon, or it tests a truncated arm
        hook = _hook(p, p.hooks()[0])
        kept = hook.intersect(coupon_box(p)).val().Volume()
        if abs(kept - hook.val().Volume()) > 1e-6:
            raise RuntimeError("snap coupon truncates the -X hook")
        log.debug("Coupon: base %.1f mm^3, lid %.1f mm^3", c_base.val().Volume(), c_lid.val().Volume())
    if p.lens_slip:
        slip = build_slip(p)
        for name, part in (("lid", lid), ("module", module)):
            v = sum(s_.Volume() for s_ in slip.intersect(part).solids().vals())
            if v > 1e-6:
                raise RuntimeError(f"cover slip interferes with the {name} ({v:.4f} mm^3)")
        # Every accepted ray must pass through the glass, not around its edge:
        # within the slip's thickness, the ray envelope must sit inside the disc
        rays = build_ray_envelope(p, 5.0)
        z0 = slip.val().BoundingBox().zmin
        slab = _box(-50, 50, -50, 50, z0, z0 + p.slip_t)
        outside = sum(s_.Volume() for s_ in rays.intersect(slab).cut(slip).solids().vals())
        log.debug("Ray envelope outside the cover slip: %.5f mm^3", outside)
        if outside > 1e-4:
            raise RuntimeError("some of the field of view passes around the cover slip")
    # The lid window must pass every ray the lens accepts on the full 4:3 frame
    rays = build_ray_envelope(p, p.front_gap + p.lid_t + 1.0)
    clip = lid.intersect(rays)
    vol = sum(s.Volume() for s in clip.solids().vals())
    log.debug("Lid vs lens ray envelope: %.4f mm^3", vol)
    if vol > 1e-3:
        raise RuntimeError(f"lid vignettes the full-sensor FOV ({vol:.3f} mm^3 in the view)")
    log.info("Self-check passed: single valid solids, no interference with mock module")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="out", help="output directory")
    ap.add_argument("--closure", choices=["snap", "screw"], default=Params.closure)
    ap.add_argument("--cable-exit", choices=["end", "side_end", "side"], default="end")
    ap.add_argument("--cable-side", type=int, choices=[1, -1], default=1, help="side_end/side: +1 = +Y wall, -1 = -Y wall")
    ap.add_argument("--phone", choices=sorted(PHONES), default=Params.protector_phone,
                    help="which iPhone's lens protectors the lid takes (files get a suffix unless it is the default)")
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"),
                    choices=["DEBUG", "INFO", "WARNING", "ERROR"])
    args = ap.parse_args()
    logging.basicConfig(level=args.log_level,
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
                        datefmt="%Y-%m-%dT%H:%M:%S%z")

    p = Params(closure=args.closure, cable_exit=args.cable_exit, cable_side=args.cable_side, protector_phone=args.phone)
    log.debug("Parameters: %s", asdict(p))
    try:
        validate(p)
        base = build_base(p)
        lid = build_lid(p)
        self_check(p, base, lid)
    except Exception:
        log.exception("Case generation failed")
        raise

    os.makedirs(args.out, exist_ok=True)
    flip_lid = lambda part: print_lid(p, part)
    lid_print = flip_lid(lid)
    exports = {
        "elp_16mp_base.stl": print_base(p, base),
        "elp_16mp_lid.stl": lid_print,
        "view_lid.stl": lid,
        "view_module.stl": mock_module(p),
        "elp_16mp_case.step": cq.Assembly().add(base, name="base").add(lid, name="lid").toCompound(),
    }
    exports["elp_16mp_size_mockup.stl"] = build_size_mockup(p)
    exports["view_base.stl"] = base
    exports["elp_16mp_lid_tpu.stl"] = print_lid(p, build_tpu_pads(p))   # same frame as the lid: load both as one object
    if p.lens_ring:
        exports["view_protector.stl"] = mock_protector(p)
    # Iteration STEP: named, coloured bodies in assembled position, case coordinates
    iteration = (cq.Assembly(name="elp_16mp_iteration")
                 .add(base, name="case_base", color=cq.Color(0.31, 0.49, 0.67))
                 .add(lid, name="case_lid", color=cq.Color(0.85, 0.55, 0.23))
                 .add(mock_module(p), name="ref_camera_mock", color=cq.Color(0.24, 0.60, 0.37))
                 .add(mock_protector(p) if p.lens_ring else cq.Workplane(), name="ref_lens_protector",
                      color=cq.Color(0.62, 0.84, 1.0, 0.45))
                 .add(build_size_mockup(p).translate((0, -40, 0)), name="ref_size_mockup_offset_-40y",
                      color=cq.Color(0.69, 0.37, 0.63))
                 .add(build_fov_pyramid(p, p.stream_aspect_w, p.stream_aspect_h), name="ref_fov_stream_16x9",
                      color=cq.Color(0.88, 0.29, 0.29, 0.25))
                 .add(build_fov_pyramid(p, p.aspect_w, p.aspect_h), name="ref_fov_sensor_4x3",
                      color=cq.Color(0.95, 0.65, 0.2, 0.15)))
    if p.closure == "snap":
        c_base, c_lid = build_coupon(p, base, lid)
        exports["elp_16mp_coupon_base.stl"] = c_base
        exports["elp_16mp_coupon_lid.stl"] = flip_lid(c_lid)
    # Non-default variants get a suffix so they never overwrite the default files
    sfx = ("" if p.closure == Params.closure else f"_{p.closure}") + \
          ("" if p.cable_exit == "end" else f"_{p.cable_exit}{'+Y' if p.cable_side > 0 else '-Y'}") + \
          ("" if p.protector_phone == Params.protector_phone else f"_{p.protector_phone}")
    if sfx:
        exports = {n.replace(".stl", f"{sfx}.stl").replace(".step", f"{sfx}.step"): v for n, v in exports.items()}
    iteration_path = os.path.join(args.out, f"elp_16mp_iteration{sfx}.step")
    iteration.save(iteration_path)
    log.info("Wrote %s (%d bytes)", iteration_path, os.path.getsize(iteration_path))
    for name, shape in exports.items():
        path = os.path.join(args.out, name)
        if name.endswith(".stl"):
            cq.exporters.export(shape, path, tolerance=0.02, angularTolerance=0.1)
        else:
            cq.exporters.export(shape, path)
        log.info("Wrote %s (%d bytes)", path, os.path.getsize(path))
    geom = {"lens_x": p.lens_x, "lens_y": p.lens_y, "lens_top_z": p.z_lens_top,
            "hfov_deg": p.hfov_deg, "vfov_deg": p.vfov_deg,
            "dfov_deg": 2 * math.degrees(math.atan(p.tan_half_dfov))}
    with open(os.path.join(args.out, f"viewer_params{sfx}.json"), "w") as f:
        json.dump(geom, f, indent=1)
    log.debug("Viewer params: %s", geom)
    log.info("Assembled outer size: %.1f x %.1f x %.1f mm", p.out_l, p.out_w, p.base_h + p.lid_t)


if __name__ == "__main__":
    main()
