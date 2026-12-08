#!/usr/bin/env python3
"""
Portrait-below test kit: try camera angles and cable-exit corners with as
few unique prints as possible, then fuse the winner into one fixed part.

Pieces:
  wall plate  - VHB/M3 plate for the U1's front lip with a dovetail rail
                along X and an end stop. Stays on the printer.
  wedges      - one per angle (30/45/60/75 by default). Each slides onto the
                rail and carries a square key on its angled face, with an M3
                pilot hole for one countersunk M3 x 10. Each is placed so the
                camera hangs below the lip, tucked under the sloping cover,
                as close to the lip as THAT angle allows.
  cradle      - universal, symmetric about the lens: square key pockets at
                both ends of its floor, so it mounts either way up (swaps
                the cable between top and bottom corners), and wall notches
                at all four corners for side-exit cases.
  cases       - end exit, side_end +Y, side_end -Y (elp_16mp_case.py); one
                nozzle halves on base and lid (no loose cap).

Frames: world as in u1_front_mount.py (X along the wall, Y into the printer,
Z up, lip face at Y=0, plate on Z 0..plate_h). Portrait below: the case hangs
with its long axis vertical, lens into the printer, tilted down by the wedge
angle. Positions come from u1_front_mount.Geometry(portrait, below).

The cover slope under the lip (below_slope_deg) is ASSUMED until measured;
only the wedges depend on it, and they regenerate in seconds.

Usage:
    python3 cad/u1_wedge_kit.py [--out out] [--angles 30 45 60 75] [--slope 35] [--viewer] [--log-level DEBUG]
"""
import argparse
import json
import logging
import math
import os
import tempfile
from dataclasses import dataclass, asdict, replace
from typing import Dict, List, Tuple

import cadquery as cq

import elp_16mp_case as case
import u1_front_mount as fm

log = logging.getLogger("u1_wedge_kit")


@dataclass
class KitParams:
    angles: Tuple[float, ...] = (30.0, 45.0, 60.0, 75.0)
    # Measured by Charles 2026-11-24, each rounded DOWN (toward less space):
    lip_h: float = 25.0              # A: flat height of the lip
    below_gap: float = 15.0          # B: open gap behind the lip plane, under its bottom edge
    below_slope_deg: float = 45.0    # C: outer shell, outward from vertical
    toolhead_dz: float = 45.0        # D: lip bottom edge down to the toolhead top, toolhead at front-most travel
    toolhead_dy: float = 10.0        # E: lip inner face to the toolhead front, same position
    rib_spacing: float = 57.0        # F: rib spacing on the lip's inner face; the plate fits between two ribs
    toolhead_margin: float = 2.0     # extra keep-out around the toolhead
    window_z: float = 40.0           # lip bottom edge up to the removable window's bottom edge (Charles, 2026-11-24)
    window_margin: float = 2.0       # nothing may come closer than this to the window line
    rib_clear: float = 1.0           # plate clearance to each rib
    # The plate goes up on VHB only (Charles, 2026-12-07: remove the screw holes); True brings back the
    # two countersunk M3 holes
    plate_screws: bool = False
    # How much lower the camera hangs (its top end below the lip's bottom edge lets it
    # tuck back into the gap; costs depth). The viewer compares several.
    drop: float = 0.0
    # Charles's pick in the Pose explorer (2026-11-24): angle_deg, dy_mm, dz_mm (+ up), camera_shift_mm,
    # and the case variant:turn (side+Y:180 = cable out of the +X side face by the top end, the X+ Y+
    # corner, at the lid seam; Charles 2026-11-30, back to his first pick after trying end:0 and side-Y:0).
    # Shift 35 is the slide-test reading (Charles, 2026-11-30). --pose defaults to it and the viewer's explorer opens on it.
    chosen_pose: Tuple[float, float, float, float] = (45.0, 17.5, 0.0, 35.0)
    chosen_case: str = "side+Y:180"
    # Which iPhone's lens protectors the lid takes (case.PHONES); --phone overrides. The default
    # (17 Pro) keeps the plain file names, other phones get a suffix.
    protector_phone: str = "iphone17pro"
    # PCB clearance per side (case.Params.fit), set on every case variant. The default is the case's own;
    # the OpenSCAD pose table (scad_pose_table.py) sweeps it.
    case_fit: float = case.Params.fit
    viewer_drops: Tuple[float, ...] = (0.0,)   # raising/lowering was compared and dropped (Charles: keep position)
    # Dovetail rail on the plate (profile in YZ, running along X)
    rail_base_w: float = 8.0         # width at the plate face (Z)
    rail_h: float = 3.0              # height off the plate face (Y)
    rail_flank_deg: float = 45.0     # TOP flank angle from the plate face; 45 prints support-free
    # BOTTOM flank: square to the plate face (Charles, 2026-12-03: the joints go together one way only).
    # The asymmetric profile cannot slide on upside down, and the 45 deg hook stays on top, where the
    # case's weight levers the joint off the plate. Every joint (plate -> spacer -> wedge) uses it.
    rail_flank_bottom_deg: float = 90.0
    # Slot clearance per side. 0.2 jammed part-way on (PC-GF test print, Charles 2026-11-30): the
    # rail's 45 deg flanks overhang as printed (plate back down) and the wedge's bed-side mouth
    # carries the first layer's squish. stl/kit_rail_coupon_* tries this value and one either side.
    rail_clear: float = 0.35
    rail_lead_in: float = 0.8        # 45 deg flare at both slot mouths; doubles as elephant's-foot relief
    rail_tip: float = 1.5            # taper at the rail's -X (entry) end
    rail_coupon_step: float = 0.1    # fit coupon slots at rail_clear - step, rail_clear, + step (1, 2, 3 notches)
    rail_coupon_l: float = 20.0      # coupon rail length
    stop_l: float = 3.0              # end stop length at the rail's +X end
    # Square key between wedge and cradle
    key_w: float = 10.0
    key_h: float = 3.0
    key_clear: float = 0.2
    key_inset: float = 9.0           # key centre from each cradle end (case X)
    pad_w: float = 14.0              # wedge face around the key
    pilot_d: float = 2.5             # M3 self-tap pilot in the key
    pilot_depth: float = 8.0
    # Final (cradle-free) mount: the wedge is built into the case back (Charles, 2026-11-30: no
    # keys, screws or nuts between them now the slide is gone). Its pad on the case back is
    # direct_pad_l long, centred where the case back meets rail height.
    direct_pad_l: float = 34.0
    # Spacer (Charles, 2026-12-03): a separate block between plate and wedge, slot on its back for the
    # plate's rail and the same rail on its front for the wedge. It pushes the case out from the wall,
    # opening the gap between the plate's bottom edge and the case so the camera can go up
    # (Kit.max_raise works out how far; the removable window's keep-out stops it a few mm up).
    # --spacer builds that variant; 0 = the wedge straight on the plate.
    spacer_variant_t: float = 5.0
    # The printed spacer set (Charles, 2026-12-03): spacers stack (same slot behind, same rail in
    # front), so extra ones push the camera straight out at the same height, e.g. if the 45 deg view
    # shows too much foreground at the bottom. Every stack total from this set is checked.
    spacer_kit: Tuple[float, ...] = (5.0, 10.0, 5.0, 10.0)
    # Final-mount joints (Charles, 2026-12-03): plate, spacer and case + wedge are assembled and test-fitted
    # on the bench, then the whole stack goes up in one go (VHB on the plate's back). Each joint is a
    # vertical foot in a shoe: a dovetail rail running up the face, and a slot closed at its top that
    # drops over it, so the camera's weight seats every joint and the closed top is the stop.
    # "slide" = the one-way horizontal dovetail (7d5bd06); the cradle kit and slide test keep their own.
    final_joint: str = "shoe"
    # Every joint is the same pair (Charles, 2026-12-03: interchangeable, any slot drops onto any key):
    # a key runs up the front of the piece behind (plate, spacer) and the piece in front (spacer, case
    # + wedge) drops onto it with a slot closed at its top, a lipless U below its dovetail (see shoe_entry_lift).
    shoe_len: float = 8.0            # key length up the face (engagement), centred on the plate; 10 needed a
                                     # 6 mm standoff whose drop put the case in the toolhead keep-out once spaced out
    shoe_cap: float = 1.6            # closed top of each slot, resting on the key's top end
    # Below its dovetail the slot is a plain U with no lips (Charles, 2026-12-04). The case's back
    # wall closes the slot's open bottom and runs under the plate, so a straight drop from clear
    # above can never work. Instead: lift the piece one key length (shoe_entry_lift), push it
    # straight in so the key sits in the U, then drop it so the key rides up into the dovetail
    # to the closed top. shoe_entry_step is the step the assembly-path checks move in.
    shoe_entry_lift: float = 9.5     # >= shoe_len + 2 * rail_clear: the key is below the dovetail lips
    shoe_entry_step: float = 0.5
    # Slack on that path: every point is also checked this much higher, since a hand-held part
    # wanders (the first build only cleared at exactly zero and its plate edge rubbed the case back)
    shoe_path_margin: float = 1.0
    # The case's back wall passes under the plate, so a case lowered onto the key would hit it on the
    # way down. A standoff between the wedge's long face and the case back (the case moved straight
    # out along its lens axis) clears that path (Charles: fine, it puts the camera more into the
    # cavity); standoff() finds the smallest that works, in standoff_step steps.
    standoff_step: float = 0.5
    raise_step: float = 0.5          # resolution of the max_raise search
    screw_clear_d: float = 3.4
    screw_csk_d: float = 6.5         # M3 countersunk head, flush with the cradle floor top
    # Universal cradle
    cradle_floor_t: float = 4.6      # thick enough to hold the key pockets under a flush M3 head
    # Placement
    lip_gap: float = 0.6             # min clearance from moving parts to plate/rail/cover
    label_depth: float = 0.6
    carrier_wall: float = 1.6        # wedge material outside the dovetail slot
    max_overhang_area: float = 60.0  # mm^2 per printable (cradle lips + key edges)
    # Slide TEST build (issue #10): the case rides a dovetail on a wedge tongue along its own axis
    # (the explorer's shift) and clicks into a detent every 1 mm, tool-free, so Charles can find the
    # right elevation by hand while watching the stream, read the scale, then print the keyed final
    # (--pose ANGLE DY DZ <reading>). Travel: case top level with the plate top -> window keep-out.
    slide_tongue_l: float = 22.0     # tongue length along the case axis (holds the 10 mm detent finger)
    slide_pad_l: float = 24.0        # wedge contact pad length along the case axis
    slide_groove_w: float = 5.0      # dovetail width at the case back (widens inward at 45 deg); 5.6 came
                                     # within 0.7 mm of the side cable bore at the closed end
    slide_groove_d: float = 1.2      # dovetail depth
    slide_clear: float = 0.3         # tongue-to-groove clearance, flanks (horizontal) and ceiling
    slide_end_clear: float = 0.5     # closed groove end past the travel
    slide_top_margin: float = 0.5    # travel stops this far short of the window keep-out
    # Detent: a spring finger in the tongue with a bump that clicks into V-notches in the groove
    # ceiling, one per scale tick. The finger flexes in the wedge's print plane (it prints on its
    # side), so it bends along the layers, not across them.
    detent_pitch: float = 1.0        # one click per scale tick (Charles: 1 mm)
    detent_notch_d: float = 0.45     # V-notch depth; 45 deg flanks need 2x depth <= pitch
    finger_l: float = 10.0           # root to bump: strain goes as 1/L^2 (PC-GF allows ~1%, see case max_strain)
    finger_w: float = 3.0
    finger_t: float = 1.0
    finger_slot: float = 0.4         # cut each side of the finger
    finger_relief: float = 0.4       # room under the finger beyond its full deflection
    # Scale (Charles: bolder, readable inside the printer). It lives on the case's floor band
    # (floor_t tall), so tick + number heights are budgeted against that band in check_slide.
    scale_depth: float = 0.8         # engraving depth: deep enough to throw a shadow or take paint
    scale_tick_w: float = 0.5        # 1 mm ticks: leaves a 0.5 mm land between neighbours
    scale_major_w: float = 0.7       # every-5 ticks (wider still would close the 0.4 mm land)
    scale_minor_h: float = 1.3
    scale_major_h: float = 2.2
    scale_text_h: float = 3.0        # numbers every 5 mm
    scale_gap: float = 0.3           # band edge to ticks, ticks to numbers
    # Raised pointer on the wedge's +X face, reaching over the case's scale band
    pointer_proud: float = 1.0       # stands this far off the face
    pointer_base_w: float = 3.0      # width at its root on the wedge
    pointer_len: float = 5.0         # root to the case back plane
    pointer_reach: float = 1.2       # tip past the case back, over the ticks


def _box(*a) -> cq.Workplane:
    return case._box(*a)


def _exact_zmin(w: cq.Workplane) -> float:
    """Lowest Z from the exact geometry: cq's BoundingBox() also counts a stale tessellation (~0.03 mm low)."""
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(w.val().wrapped, box, False, False)
    return box.CornerMin().Z()


def _vol(w: cq.Workplane) -> float:
    return sum(s.Volume() for s in w.solids().vals())


def _clean(w: cq.Workplane) -> cq.Workplane:
    """Merge coplanar faces when OCC can; some lofted/cut shapes make its upgrader fail, keep them as is."""
    try:
        return w.clean()
    except Exception as e:      # OCP Standard_Failure (zero-norm normal) has no narrower Python type
        log.debug("clean() skipped: %s", e)
        return w


def _convex_hull(points: List[cq.Vector]) -> cq.Solid:
    """Convex hull solid of 3D points (scipy for the facets, OCC for the solid)."""
    from scipy.spatial import ConvexHull
    pts = [(p.x, p.y, p.z) for p in points]
    hull = ConvexHull(pts)
    faces = []
    for simplex, eq in zip(hull.simplices, hull.equations):
        tri = [cq.Vector(*pts[i]) for i in simplex]
        # Orient each triangle outward (scipy's facet normal is eq[:3])
        n = (tri[1] - tri[0]).cross(tri[2] - tri[0])
        if n.dot(cq.Vector(*eq[:3])) < 0:
            tri = [tri[0], tri[2], tri[1]]
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon(tri, close=True)))
    solid = cq.Solid.makeSolid(cq.Shell.makeShell(faces)).fix()
    return solid


def _ivol(a: cq.Workplane, b: cq.Workplane) -> float:
    """Overlap volume; OCC returns a null shape (ValueError) when two solids don't touch at all."""
    try:
        return _vol(a.intersect(b))
    except ValueError:
        return 0.0


class Kit:
    """Derived geometry shared by builders and checks."""

    def __init__(self, kp: KitParams):
        self.kp = kp
        ph, ft = kp.protector_phone, kp.case_fit
        self.cp = case.Params(protector_phone=ph, fit=ft)     # reference case for the pose frame
        self.variants = {
            "end": case.Params(protector_phone=ph, fit=ft),
            "side+Y": case.Params(cable_exit="side_end", cable_side=1, protector_phone=ph, fit=ft),
            "side-Y": case.Params(cable_exit="side_end", cable_side=-1, protector_phone=ph, fit=ft),
        }
        # The cradle kit predates the lid's lens-protector ring (case.Params.lens_ring): its lips
        # would run into the D21 head. The cradle was dropped for the cradle-free final, which is
        # what carries the ring, so the kit's own checks use the plain lid.
        self.cradle_variants = {k: replace(v, lens_ring=False) for k, v in self.variants.items()}
        # Universal cradle length: symmetric about the lens and inside every variant's ends
        half = min(min(-v.out_x0, v.out_x1) for v in self.variants.values())
        self.mp = fm.MountParams(orientation="portrait", mount_side="below", hinge_end=-1,
                                 below_slope_deg=kp.below_slope_deg, below_gap=kp.below_gap,
                                 floor_t=kp.cradle_floor_t,
                                 tilt_max=0.0, tilt_step=5.0)
        self.g = fm.Geometry(self.cp, self.mp)
        self.base_axis_Z = self.g.axis_Z
        self.set_drop(kp.drop)
        self.shift = 0.0                              # camera slid up its own axis, mm (custom pose only)
        self.slide = None                             # Slide geometry once setup_slide() has run (cradle-free mount)
        self.half_w = None                            # wedge half-width (world X); None = the cradle's, g.wall_out
        self.rail_y = 0.0                             # rail / slot offset out from the plate face: the spacer's front rail
        self.spacer_t = 0.0                           # spacer between plate and wedge, mm (0 = none)
        self.stack_fits: List[float] = []             # spacer-stack totals that fit, set by build_direct_pose
        # Wide case (#18, Charles 2026-12-07: "take the mount you had and just rotate the case 90 deg"):
        # the portrait final's wedge and pose unchanged, the case turned case_turn deg on its back about
        # the wedge pad centre (mount x turn_x, set by build_direct_pose), cable out its +X short end
        self.case_turn = 0
        self.turn_x = 0.0
        self.turn_dx = 0.0
        self.label_turn = 0                           # case floor label turn (case.Params.case_label_turn)
        self.g.cradle_x0, self.g.cradle_x1 = -(half - self.mp.end_margin), half - self.mp.end_margin
        # The kit plate has no hinge arms: it sits between two ribs on the lip
        hp = kp.rib_spacing / 2 - kp.rib_clear
        self.g.plate_x0, self.g.plate_x1 = -hp, hp
        inset = self.mp.screw_inset
        self.g.screw_xs = (lambda: (-hp + inset, hp - inset)) if kp.plate_screws else (lambda: ())
        if self.mp.plate_h > kp.lip_h:
            raise ValueError(f"plate_h {self.mp.plate_h} is taller than the lip ({kp.lip_h})")
        self.rail_c = self.mp.plate_h / 2
        self.rail_top_w = kp.rail_base_w + 2 * kp.rail_h / math.tan(math.radians(kp.rail_flank_deg))
        # Key pockets at both ends and the middle: the wedge attaches at whichever is nearest the rail,
        # so a raised camera is held further down its case
        self.key_xs = (self.g.cradle_x0 + kp.key_inset, 0.0, self.g.cradle_x1 - kp.key_inset)
        log.debug("Cradle x %.2f..%.2f, keys at %s, rail top width %.1f",
                  self.g.cradle_x0, self.g.cradle_x1, self.key_xs, self.rail_top_w)

    def set_drop(self, drop: float) -> None:
        """Hang the camera `drop` mm lower (the below-mode mount frame is flipped, so +Z there is down)."""
        self.g.axis_Z = self.base_axis_Z + drop
        self.drop = drop

    @property
    def wedge_hw(self) -> float:
        """Wedge half-width: the cradle's for the kit, the case's for the cradle-free mount (flat sides either way)."""
        return self.g.wall_out if self.half_w is None else self.half_w

    def posed(self, part: cq.Workplane, angle: float) -> cq.Workplane:
        """
        Case-frame part -> world at `angle`, with the camera (and its cradle) slid
        `self.shift` mm up its own axis (toward case -X, which is up in portrait-below).
        Same composition as the viewer's Pose explorer: m(angle) * Translate_case(-shift, 0, 0).
        """
        if self.shift:
            part = part.translate((-self.shift, 0, 0))
        return self.g.to_world(self.g.pose(part, angle))

    def _pad_world_z(self, x: float, angle: float) -> float:
        return self.posed(cq.Workplane().add(cq.Vertex.makeVertex(x, 0, self.g.floor_bot)), angle).val().Z

    def rail_height_x(self, angle: float) -> float:
        """Cradle-frame X on the floor's outer centre line whose world Z is the rail centre (Z is linear in x)."""
        x0, x1 = self.g.cradle_x0, self.g.cradle_x1
        z0, z1 = self._pad_world_z(x0, angle), self._pad_world_z(x1, angle)
        if abs(z1 - z0) < 1e-9:
            return 0.0
        return x0 + (self.rail_c - z0) * (x1 - x0) / (z1 - z0)

    def pad_pair(self, angle: float) -> Tuple[float, float]:
        """
        The two adjacent key pockets the long pad spans: the pair whose centre is nearest
        rail height, so the wedge is a short, square-on fill between plate face and cradle
        back. At shift 0 this is the top + middle pair (the kit's original choice).
        """
        target = self.rail_height_x(angle)
        pairs = list(zip(self.key_xs[:-1], self.key_xs[1:]))
        best = min(pairs, key=lambda p: abs((p[0] + p[1]) / 2 - target))
        xc = (best[0] + best[1]) / 2
        log.debug("%.0f deg, shift %.1f: rail height at cradle x=%.2f; pad on pockets %s (centre %.2f, "
                  "world Z off rail by %.2f mm)", angle, self.shift, target, best, xc,
                  self._pad_world_z(xc, angle) - self.rail_c)
        return best

    # ---------- plate ----------
    def rail_profile(self, grow: float = 0.0) -> List[Tuple[float, float]]:
        """
        Dovetail cross-section (y, z), offset by `grow` perpendicular to every face (negative shrinks
        it). The flanks move sideways by grow / sin(flank angle): shifting them by `grow` itself (as
        before 2026-11-30) left only grow * sin 45 = 0.14 mm of real gap at a nominal 0.2.
        """
        kp, mp = self.kp, self.mp
        yb = mp.plate_t + self.rail_y                               # the face the rail stands on
        y0, y1 = yb - 1.0, yb + kp.rail_h + grow                    # 1 mm into that face: no stray faces
        th_t, th_b = math.radians(kp.rail_flank_deg), math.radians(kp.rail_flank_bottom_deg)
        top = lambda y: kp.rail_base_w / 2 + (y - yb) / math.tan(th_t) + grow / math.sin(th_t)
        bot = lambda y: kp.rail_base_w / 2 + (y - yb) / math.tan(th_b) + grow / math.sin(th_b)
        c = self.rail_c
        return [(y0, c - bot(y0)), (y1, c - bot(y1)), (y1, c + top(y1)), (y0, c + top(y0))]

    def _profile_hull(self, ends: List[Tuple[float, float]]) -> cq.Workplane:
        """Convex hull of rail profiles: [(x, grow), ...] -> a tapered prism along X (the profile is convex)."""
        pts = [cq.Vector(x, y, z) for x, grow in ends for y, z in self.rail_profile(grow)]
        return cq.Workplane().add(_convex_hull(pts))

    def rail(self, grow: float = 0.0, x0=None, x1=None, tip: float = 0.0) -> cq.Workplane:
        """
        Dovetail rail (world), optionally grown by `grow` all round (for the slot). `tip` > 0 tapers
        the -X (entry) end over that length, shrinking the profile by `tip`, so the wedge's slot
        finds the rail without catching an edge.
        """
        kp, mp = self.kp, self.mp
        x0 = self.g.plate_x0 + mp.plate_r if x0 is None else x0
        x1 = self.g.plate_x1 - mp.plate_r - kp.stop_l if x1 is None else x1
        if tip <= 0:
            return fm._prism_x(self.rail_profile(grow), x0, x1)
        body = fm._prism_x(self.rail_profile(grow), x0 + tip - 0.01, x1)
        return body.union(self._profile_hull([(x0, grow - tip), (x0 + tip, grow)]))

    def slot(self, clear: float = None, faces: Tuple[float, float] = None) -> cq.Workplane:
        """
        The wedge's dovetail slot: the rail grown by `clear` (default rail_clear) all through,
        flared by rail_lead_in at both mouths (x = +/- wedge half-width). The flare is also the
        elephant's-foot relief: the wedge prints on its -X face, so one mouth is on the bed.
        """
        kp, w = self.kp, self.wedge_hw
        clear = kp.rail_clear if clear is None else clear
        li = kp.rail_lead_in
        faces = (-w, w) if faces is None else faces
        slot = fm._prism_x(self.rail_profile(clear), -50, 50)
        for side, face in zip((-1, 1), faces):
            slot = slot.union(self._profile_hull([(face + side * 1.0, clear + li + 1.0), (face - side * li, clear)]))
        return slot

    def rail_coupon_clears(self) -> Tuple[float, ...]:
        """Clearances the fit coupon tries: the design value and one step either side."""
        kp = self.kp
        return (kp.rail_clear - kp.rail_coupon_step, kp.rail_clear, kp.rail_clear + kp.rail_coupon_step)

    def build_rail_coupon(self) -> Tuple[cq.Workplane, Dict[float, cq.Workplane]]:
        """
        Fit coupon for the plate rail (issue #12): a short length of plate + rail (tapered entry,
        printed back down like the plate) and one slot block per clearance in rail_coupon_clears()
        (printed on its -X face like the wedge, mouths flared the same), marked with 1, 2, 3
        notches on the +Y face in that order. Print, try each, and set rail_clear to the one that
        slides on by hand without rocking.
        """
        kp, mp = self.kp, self.mp
        L, w = kp.rail_coupon_l, self.wedge_hw
        plate = _box(0, L, 0, mp.plate_t, 0, mp.plate_h).union(self.rail(x0=0, x1=L, tip=kp.rail_tip))
        za0 = self.rail_c - self.rail_top_w / 2 - 2.0
        za1 = self.rail_c + self.rail_top_w / 2 + 2.0
        blocks = {}
        for n, clear in enumerate(self.rail_coupon_clears(), start=1):
            y_car = mp.plate_t + kp.rail_h + clear + kp.carrier_wall
            block = _box(-w, w, mp.plate_t, y_car, za0, za1).cut(self.slot(clear))
            for i in range(n):
                xn = -w + 2.0 + 1.6 * i
                block = block.cut(_box(xn, xn + 0.8, y_car - 0.6, y_car + 0.1, za1 - 3.0, za1 + 0.1))
            blocks[clear] = _clean(block)
        return plate, blocks

    def build_plate(self) -> cq.Workplane:
        kp, mp = self.kp, self.mp
        plate = self.g_plate_body()
        stop_x0 = self.g.plate_x1 - mp.plate_r - kp.stop_l
        stop = _box(stop_x0, stop_x0 + kp.stop_l, mp.plate_t - 1.0, mp.plate_t + kp.rail_h,
                    self.rail_c - self.rail_top_w / 2, self.rail_c + self.rail_top_w / 2)
        return plate.union(self.rail(tip=kp.rail_tip)).union(stop)

    @property
    def is_shoe(self) -> bool:
        """The final mount's vertical key-and-slot joints (not the cradle kit or the slide test)."""
        return self.half_w is not None and self.slide is None and self.kp.final_joint == "shoe"

    @property
    def shoe_z(self) -> Tuple[float, float]:
        """(bottom, top) of each key, centred on the plate."""
        return self.rail_c - self.kp.shoe_len / 2, self.rail_c + self.kp.shoe_len / 2

    @property
    def shoe_top(self) -> float:
        """Top of a slotted piece: rail_clear over the key's top, then the shoe_cap that rests on it."""
        return self.shoe_z[1] + self.kp.rail_clear + self.kp.shoe_cap

    @property
    def shoe_hw(self) -> float:
        """Half-width of a slotted piece: the slot at its widest plus carrier_wall each side (wider than the case)."""
        kp = self.kp
        return max(self.wedge_hw, self.rail_top_w / 2 + kp.rail_clear / math.sin(math.radians(kp.rail_flank_deg))
                   + kp.carrier_wall)

    def vrail_profile(self, yb: float, grow: float = 0.0) -> List[Tuple[float, float]]:
        """Key cross-section (x, y) standing on the face Y=yb (a dovetail widening outward), offset by `grow` normal to every face."""
        kp = self.kp
        th = math.radians(kp.rail_flank_deg)
        y0, y1 = yb - 1.0, yb + kp.rail_h + grow
        half = lambda y: kp.rail_base_w / 2 + (y - yb) / math.tan(th) + grow / math.sin(th)
        return [(-half(y0), y0), (-half(y1), y1), (half(y1), y1), (half(y0), y0)]

    def _vprism(self, prof: List[Tuple[float, float]], z0: float, z1: float) -> cq.Workplane:
        return cq.Workplane("XY", origin=(0, 0, z0)).polyline(prof).close().extrude(z1 - z0)

    def _vhull(self, ends: List[Tuple[float, float, float]]) -> cq.Workplane:
        """Convex hull of key profiles [(z, yb, grow), ...]: a taper along Z."""
        pts = [cq.Vector(x, y, z) for z, yb, grow in ends for x, y in self.vrail_profile(yb, grow)]
        return cq.Workplane().add(_convex_hull(pts))

    def vrail(self, yb: float) -> cq.Workplane:
        """The key on the face Y=yb over shoe_z, its top end tapered by rail_tip so a slot drops on without catching."""
        rz0, rz1 = self.shoe_z
        tip = self.kp.rail_tip
        return self._vprism(self.vrail_profile(yb), rz0, rz1 - tip + 0.01).union(
            self._vhull([(rz1 - tip, yb, 0.0), (rz1, yb, -tip)]))

    def vslot(self, yb: float) -> cq.Workplane:
        """
        The slot for the key on Y=yb: the key grown by rail_clear, closed rail_clear over its top,
        dovetailed down to rail_clear under the key's bottom, and below that a lipless U (as wide
        as the dovetail at its widest) open to the face and all the way down, so the key goes in
        sideways at the entry lift.
        """
        c = self.kp.rail_clear
        prof = self.vrail_profile(yb, c)
        z_dov = self.shoe_z[0] - c
        hx = max(abs(x) for x, _ in prof)
        ys = [y for _, y in prof]
        u = _box(-hx, hx, min(ys), max(ys), -200.0, z_dov + 0.01)
        return self._vprism(prof, z_dov, self.shoe_z[1] + c).union(u)

    def entry_path(self) -> List[Tuple[float, float]]:
        """
        (dy, dz) offsets of a slotted piece on its way onto the key, ending seated at (0, 0): held
        shoe_entry_lift up and rail_h + rail_clear + 1 mm out from the face, pushed straight in,
        then dropped. Every step is shoe_entry_step, and every point again shoe_path_margin higher.
        """
        kp = self.kp
        if kp.shoe_entry_lift < kp.shoe_len + 2 * kp.rail_clear - 1e-6:
            raise ValueError(f"shoe_entry_lift {kp.shoe_entry_lift} leaves the key under the dovetail lips")
        st, out, up = kp.shoe_entry_step, kp.rail_h + kp.rail_clear + 1.0, kp.shoe_entry_lift
        n_in, n_dn = int(math.ceil(out / st)), int(math.ceil(up / st))
        path = ([(out - i * out / n_in, up) for i in range(n_in)]
                + [(0.0, up - i * up / n_dn) for i in range(n_dn + 1)])
        return path + [(dy, dz + kp.shoe_path_margin) for dy, dz in path]

    def build_shoe_plate(self) -> cq.Workplane:
        """The final mount's wall plate: the plate slab with one key up its front, centred."""
        return _clean(self.g_plate_body().union(self.vrail(self.mp.plate_t)))

    def build_spacer(self) -> cq.Workplane:
        """
        The spacer (world, at the plate): spacer_t thick, as tall as the wedge's face on the plate,
        the wedge's width plus a stop. Its back takes the plate's rail (slot flared at both mouths),
        its front carries the same rail (tapered entry at -X) and a stop at +X, so the wedge slides
        on exactly as it does onto the plate.
        """
        kp, mp, w, s = self.kp, self.mp, self.wedge_hw, self.spacer_t
        if self.is_shoe:
            # Its slot drops onto the plate's key (or the spacer behind's); the same key runs up its front
            hx = self.shoe_hw
            body = _box(-hx, hx, mp.plate_t, mp.plate_t + s, self.shoe_z[0], self.shoe_top).cut(self.vslot(mp.plate_t))
            return _clean(body.union(self.vrail(mp.plate_t + s)))
        za0, za1 = self.rail_c - self.rail_top_w / 2 - 2.0, self.rail_c + self.rail_top_w / 2 + 2.0
        xs = w + kp.rail_clear                      # the stop face, clear of the wedge's end as built
        x1 = xs + kp.stop_l
        body = _box(-w, x1, mp.plate_t, mp.plate_t + s, za0, za1)
        keep = self.rail_y
        try:
            self.rail_y = 0.0
            back = self.slot(faces=(-w, x1))
            self.rail_y = s
            front = self.rail(x0=-w, x1=w, tip=kp.rail_tip)
        finally:
            self.rail_y = keep
        stop = _box(xs, x1, mp.plate_t + s - 1.0, mp.plate_t + s + kp.rail_h,
                    self.rail_c - self.rail_top_w / 2, self.rail_c + self.rail_top_w / 2)
        return _clean(body.cut(back).union(front).union(stop))

    def print_spacer(self, sp: cq.Workplane) -> cq.Workplane:
        """
        Shoe: upside down, the slot's closed top on the bed (no bridge), both dovetails vertical prisms.
        Slide: standing on its +X (stop) end. Either way nothing overhangs but the rail tip's taper.
        """
        if self.is_shoe:
            return self._shoe_spacer_print(sp)[1]
        sp = sp.rotate((0, 0, 0), (0, 1, 0), 90)
        return sp.translate((0, 0, -_exact_zmin(sp)))

    def _shoe_spacer_print(self, sp: cq.Workplane) -> Tuple[int, cq.Workplane]:
        """(turn about X in degrees, printed spacer): upright (closed bottom on the bed) or upside down, whichever overhangs less."""
        best = None
        for r in (0, 180):
            c = sp.rotate((0, 0, 0), (1, 0, 0), r)
            c = c.translate((0, 0, -_exact_zmin(c)))
            area = fm.overhang_area(c)
            if best is None or area < best[0]:
                best = (area, r, c)
        return best[1], best[2]

    def spacer_print_rot(self, sp: cq.Workplane) -> int:
        """Which turn about X (0 or 180) print_spacer chose for a shoe spacer; the OpenSCAD print wrapper repeats it."""
        return self._shoe_spacer_print(sp)[0]

    def max_raise(self, angle: float, held: List[cq.Workplane]) -> float:
        """
        How far up the held parts (case-frame envelopes, at the current pose) can go once the
        spacer has pushed them spacer_t out from the wall: stepped by raise_step until anything
        reaches the cover, the plate + rail, the spacer, the toolhead or the window.
        """
        kp, g = self.kp, self.g
        keep_rail = self.rail_y
        try:
            self.rail_y = 0.0
            plate = self.build_shoe_plate() if self.is_shoe else self.build_plate()
        finally:
            self.rail_y = keep_rail
        keep = [g.to_world(g.cover()), self.toolhead(), self.window(), plate,
                _box(-500, 500, -1, self.mp.plate_t + kp.lip_gap, 0, self.mp.plate_h)]
        if self.spacer_t > 0:
            keep.append(self.build_spacer())
        posed = [self.posed(h, angle).translate((0, self.spacer_t, 0)) for h in held]
        d = 0.0
        while d < 50:
            nxt = d + kp.raise_step
            if any(_ivol(p.translate((0, 0, nxt)), k) > 1e-3 for p in posed for k in keep):
                break
            d = nxt
        log.info("Spacer %.1f mm: the camera can go %.1f mm up", self.spacer_t, d)
        return d

    def g_plate_body(self) -> cq.Workplane:
        """Plate slab with countersunk M3 holes (from u1_front_mount, no hinge)."""
        return fm.build_plate(self.g, with_knuckle=False)

    # ---------- cradle ----------
    def build_cradle(self) -> cq.Workplane:
        """Universal cradle in case coordinates: notches at all four corners, key pockets at both ends."""
        kp, mp, g = self.kp, self.mp, self.g
        cradle = fm.build_cradle(g, with_knuckles=False)
        side = self.variants["side+Y"]
        half = side.nozzle_r + 0.6
        top = g.case_top + mp.lip_gap + mp.lip_t + 1
        for xs in (side.exit_x, -side.exit_x):
            for s in (1, -1):
                cradle = cradle.cut(_box(xs - half, xs + half, s * (g.wall_in - 0.1), s * (g.wall_out + 20),
                                         g.floor_bot + mp.floor_t - 0.01, top))
        kw = kp.key_w / 2 + kp.key_clear
        for xk in self.key_xs:
            cradle = cradle.cut(_box(xk - kw, xk + kw, -kw, kw, g.floor_bot - 0.01, g.floor_bot + kp.key_h + 0.2))
            # Countersunk M3 from the floor top, flush, through to the pocket
            csk = cq.Solid.makeCone(kp.screw_csk_d / 2, 0, kp.screw_csk_d / 2,
                                    pnt=cq.Vector(xk, 0, -mp.fit + 0.01), dir=cq.Vector(0, 0, -1))
            hole = cq.Solid.makeCylinder(kp.screw_clear_d / 2, mp.floor_t + 1,
                                         pnt=cq.Vector(xk, 0, g.floor_bot - 0.5), dir=cq.Vector(0, 0, 1))
            cradle = cradle.cut(cq.Workplane().add(csk)).cut(cq.Workplane().add(hole))
        return cradle

    def lip_xs_universal(self) -> Tuple[float, ...]:
        return self.g.lip_xs()

    # ---------- placement ----------
    def moving_parts(self) -> List[cq.Workplane]:
        """Cradle plus every case variant's outside envelope, both ways round, in case coordinates."""
        parts = [self.build_cradle()]
        for v in self.variants.values():
            env = case.build_size_mockup(v)
            parts += [env, env.rotate((0, 0, 0), (0, 0, 1), 180)]
        return parts

    def toolhead(self) -> cq.Workplane:
        """Toolhead keep-out (world): at front-most travel it reaches toolhead_dy from the lip face, toolhead_dz below the lip."""
        kp = self.kp
        return _box(-500, 500, kp.toolhead_dy - kp.toolhead_margin, 500, -500, -kp.toolhead_dz + kp.toolhead_margin)

    def window(self) -> cq.Workplane:
        """Keep-out (world) behind the lip from the removable window's bottom edge up: Charles doesn't want the camera in it."""
        kp = self.kp
        return _box(-500, 500, 0, 500, kp.window_z - kp.window_margin, 500)

    def place(self, angle: float, parts: List[cq.Workplane]) -> float:
        """Smallest hinge-reference distance from the wall that clears plate, rail and cover at `angle`."""
        kp, g = self.kp, self.g
        obstacles = (_box(-500, 500, -1, self.mp.plate_t + kp.rail_h + kp.lip_gap, 0, self.mp.plate_h)
                     .union(g.cover()))
        world = lambda w: g.to_world(w)  # noqa: E731
        cover_w = world(obstacles).union(self.toolhead()).union(self.window())

        def clear(ay: float) -> bool:
            g.axis_Y = ay
            return all(_ivol(self.posed(p, angle), cover_w) < 1e-3 for p in parts)

        lo = self.mp.plate_t + kp.rail_h + kp.lip_gap
        # Moving out from the lip first frees the cover, then (further out) runs into the
        # toolhead, so step outward to the first clear position, then bisect back toward the lip
        hi = None
        for i in range(41):
            ay = lo + i * 2.0
            if clear(ay):
                hi = ay
                break
        if hi is None:
            raise RuntimeError(f"{angle:.0f} deg: no position clears both the cover and the toolhead")
        if hi == lo:
            g.axis_Y = lo
            return lo
        lo = hi - 2.0
        for _ in range(6):
            mid = (lo + hi) / 2
            lo, hi = (lo, mid) if clear(mid) else (mid, hi)
        g.axis_Y = hi
        return hi

    # ---------- wedge ----------
    def wedge_faces(self, angle: float) -> Dict:
        """
        The wedge's two end faces in world coordinates, whose convex hull is its body: face A on the
        plate (or spacer) front, face B the pad on the case back. Keys: a_pts, b_ord (4 corners each,
        in matching order), ya, wa, za0, za1 (face A's Y, half-width, Z range), x_top, x_mid (cradle
        kit pockets, else None), w (wedge half-width). Split out of build_wedge so the OpenSCAD
        pose table can read the same numbers.
        """
        kp, mp, g = self.kp, self.mp, self.g
        w = self.wedge_hw
        # Face A on the plate front, tall enough to swallow the rail
        za0 = self.rail_c - self.rail_top_w / 2 - 2.0
        za1 = self.rail_c + self.rail_top_w / 2 + 2.0
        ya = mp.plate_t + self.spacer_t
        wa = w
        if self.is_shoe:
            # Face A sits on the front of the shoe behind (plate's, or the last spacer's), as wide as
            # a shoe and as tall as the channel; the hull then tapers to the case-wide pad. It reaches
            # down to the plate's bottom edge: steepens the hull's underside (an overhang, case back up)
            wa = self.shoe_hw
            za0, za1 = 0.0, self.shoe_top
        a_pts = [cq.Vector(-wa, ya, za0), cq.Vector(wa, ya, za0), cq.Vector(wa, ya, za1), cq.Vector(-wa, ya, za1)]
        # Face B: pad on the cradle floor's outer plane around the upper key. Case -X
        # is up in portrait-below; pair corners by their world position: A's top edge
        # with the pad's upper edge, bottom with lower, -X with -X.
        hp = kp.pad_w / 2

        # Long pad across two adjacent pockets: two keys, two M3 screws, ~3x the contact
        # area of one key and no twist (Charles's call). Which pair depends on the camera
        # shift: the one nearest rail height (top + middle when unshifted).
        # Slide (cradle-free mount): one pad centred at rail height carrying the tongue and bolt.
        if self.slide is not None:
            x_top = x_mid = None
            xk, hp = self.slide["xt0"], kp.slide_pad_l / 2
        elif self.half_w is not None:
            # Final mount: the wedge is built into the case back, centred at rail height
            x_top = x_mid = None
            xk, hp = self.rail_height_x(angle), kp.direct_pad_l / 2
        else:
            x_top, x_mid = self.pad_pair(angle)
            xk = (x_top + x_mid) / 2
            hp = (x_mid - x_top) / 2 + kp.pad_w / 2

        def pad(x, y):
            v = self.posed(cq.Workplane().add(cq.Vertex.makeVertex(x, y, g.floor_bot)), angle).val()
            return cq.Vector(*v.toTuple())

        # Pad extent across (dx, mount x) and along (dy, mount y) the case back. Wide case: the case is
        # turned 90 deg on the same pad centre, so the pad turns with it (the case is only 2*w tall now)
        dx, dy = (w, hp) if self.case_turn else (hp, w)
        lower = sorted([pad(xk + dx, -dy), pad(xk + dx, dy)], key=lambda v: v.x)   # (-X, +X) in world
        upper = sorted([pad(xk - dx, -dy), pad(xk - dx, dy)], key=lambda v: v.x)
        if not (upper[0].z > lower[0].z):
            raise RuntimeError(f"{angle:.0f} deg: expected the case -X end to be up in portrait-below")
        log.debug("%.0f deg, drop %.0f: wedge attaches at cradle pocket x=%.1f", angle, self.drop, xk)
        b_ord = [lower[0], lower[1], upper[1], upper[0]]   # matches A: (-X,bottom) (+X,bottom) (+X,top) (-X,top)
        return dict(a_pts=a_pts, b_ord=b_ord, ya=ya, wa=wa, za0=za0, za1=za1, x_top=x_top, x_mid=x_mid, w=w)

    def build_wedge(self, angle: float) -> cq.Workplane:
        """Wedge for `angle` in world coordinates (call place() first)."""
        kp, mp, g = self.kp, self.mp, self.g
        f = self.wedge_faces(angle)
        a_pts, b_ord, ya, wa, za0, za1, x_top, x_mid, w = (f[k] for k in (
            "a_pts", "b_ord", "ya", "wa", "za0", "za1", "x_top", "x_mid", "w"))
        # Convex hull of the 8 corners: always a valid solid. A ruled loft between the two
        # faces twists (self-intersects) when the long pad's edges pair up badly.
        loft = _convex_hull(a_pts + b_ord)
        if loft.Volume() <= 0 or not loft.isValid():
            raise RuntimeError(f"{angle:.0f} deg wedge: hull is invalid (volume {loft.Volume():.1f})")
        hull = cq.Workplane().add(loft)
        # At shallow angles the pad's lower edge tucks behind the lip face: keep the
        # wedge out of the plate slab and the cover
        # Rail carrier: a solid block that wraps the dovetail with carrier_wall all round,
        # so shallow wedges (whose loft hugs the plate) still hold the rail
        if not self.is_shoe:
            y_car = ya + kp.rail_h + kp.rail_clear + kp.carrier_wall
            carrier = _box(-wa, wa, ya, y_car, za0, za1)
            hull = hull.union(carrier)
        hull = hull.cut(_box(-500, 500, -100, ya, 0, mp.plate_h)).cut(g.to_world(g.cover()))
        hull = _clean(hull)
        if self.slide is not None:
            wedge = self._slide_wedge_features(hull, angle)
            return self._label_wedge(wedge, angle, w)
        if self.is_shoe:
            # Built into the case back, hanging on the vertical rail (plate's, or the spacer's front).
            # The root is wider than the case: trim anything past the case's back plane so the wider
            # hull never reaches up beside the case
            past_back = self.posed(_box(-500, 500, -500, 500, g.floor_bot, 500), angle)
            # ... and flare it out from the case's long edges at 45 deg only: it prints case back up,
            # so wider-than-case material must step out no faster than one layer per layer
            hw, fb = self.wedge_hw, g.floor_bot
            flare = None
            for sgn in (1, -1):
                prof = [(sgn * hw, fb + 0.01), (sgn * (hw + 300), fb - 300), (sgn * 600, fb - 300), (sgn * 600, fb + 0.01)]
                if self.case_turn:
                    # Wide case: its long edges run along mount y at x = turn_x +/- hw
                    prof = [(self.turn_x + u, z) for u, z in prof]
                    side = cq.Workplane("XZ", origin=(0, 500, 0)).polyline(prof).close().extrude(1000)
                else:
                    side = cq.Workplane("YZ", origin=(-500, 0, 0)).polyline(prof).close().extrude(1000)
                flare = side if flare is None else flare.union(side)
            return _clean(hull.cut(past_back).cut(self.posed(flare, angle)).cut(self.vslot(ya)))
        if self.half_w is not None:
            # Built into the case back: the hull and the rail slot, no angle label (Charles, 2026-11-30)
            return _clean(hull.cut(self.slot()))
        # Key on face B, pilot hole into it (the cradle kit)
        kw = kp.key_w / 2
        key_local, pilots_local = None, []
        for xp in (x_top, x_mid):
            kb = _box(xp - kw, xp + kw, -kw, kw, g.floor_bot - 0.01, g.floor_bot + kp.key_h)
            pb = cq.Workplane().add(cq.Solid.makeCylinder(
                kp.pilot_d / 2, kp.pilot_depth, pnt=cq.Vector(xp, 0, g.floor_bot + kp.key_h + 0.01),
                dir=cq.Vector(0, 0, -1)))
            key_local = kb if key_local is None else key_local.union(kb)
            pilots_local.append(pb)
        key = self.posed(key_local, angle)
        pilots = [self.posed(pb, angle) for pb in pilots_local]
        # Drill the body first, then add pre-drilled keys: drilling after the union
        # makes OCC return a null shape at some angles
        body = hull
        for pb in pilots:
            body = body.cut(pb)
        for pb in pilots:
            key = key.cut(pb)
        wedge = body.union(key)
        # Dovetail slot through the wedge along X
        wedge = wedge.cut(self.slot())
        return self._label_wedge(wedge, angle, w)

    def detent_layout(self) -> Dict[str, float]:
        """Tongue height, bump height and finger deflection, all derived from the groove and notch sizes."""
        kp = self.kp
        th = kp.slide_groove_d - kp.slide_clear        # tongue stays clear of the groove ceiling: the pad seats
        bump_h = kp.slide_clear + kp.detent_notch_d - 0.05   # tip sits just short of a notch's apex
        defl = bump_h - kp.slide_clear                  # pushed down by this between notches
        strain = 3 * kp.finger_t * defl / (2 * kp.finger_l ** 2)
        return dict(th=th, bump_h=bump_h, defl=defl, strain=strain)

    def _slide_wedge_features(self, hull: cq.Workplane, angle: float) -> cq.Workplane:
        """Dovetail tongue with the detent finger and bump, the rail slot, and the raised scale pointer."""
        kp, g, sl, lay = self.kp, self.g, self.slide, self.detent_layout()
        fb, xt, w = g.floor_bot, sl["xt0"], self.wedge_hw
        hw0 = kp.slide_groove_w / 2 - kp.slide_clear     # tongue half width at the case back
        tongue = fm._prism_x(self._dovetail(hw0, lay["th"] + 0.01, fb - 0.01),
                             xt - kp.slide_tongue_l / 2, xt + kp.slide_tongue_l / 2)
        # Finger: from the root at xt + finger_l to the bump at xt, finger_t thick under the tongue top;
        # free it with a slot each side and a relief pocket below (into the wedge body)
        z_top = fb + lay["th"]
        z_fb = z_top - kp.finger_t
        fw, sw = kp.finger_w / 2, kp.finger_w / 2 + kp.finger_slot
        x_tip = xt - kp.detent_pitch                     # finger runs a little past the bump
        free = _box(x_tip - kp.finger_slot, xt + kp.finger_l, -sw, sw, z_fb - lay["defl"] - kp.finger_relief, z_top + 1)
        finger = _box(x_tip, xt + kp.finger_l + 0.01, -fw, fw, z_fb, z_top)
        bump = (cq.Workplane("XZ", origin=(0, fw, 0))
                .polyline([(xt - lay["bump_h"], z_top - 0.01), (xt + lay["bump_h"], z_top - 0.01),
                           (xt, z_top + lay["bump_h"])]).close().extrude(2 * fw))
        # Raised pointer: a triangular plate standing pointer_proud off the +X face, its tip
        # reaching pointer_reach over the case's scale band (outside the case, so it slides by)
        side = sl["side"]
        pointer = (cq.Workplane("XZ", origin=(0, side * w - side * 0.01, 0))
                   .polyline([(xt - kp.pointer_base_w / 2, fb - kp.pointer_len),
                              (xt + kp.pointer_base_w / 2, fb - kp.pointer_len),
                              (xt, fb + kp.pointer_reach)]).close()
                   .extrude(-side * (kp.pointer_proud + 0.01)))
        # Where it reaches over the case it must stand clear of the case side, so the case slides by
        clear = 0.3
        pointer = pointer.cut(_box(xt - 5, xt + 5, -(w + clear) if side < 0 else -500, (w + clear) if side > 0 else 500,
                                   fb, fb + 10))
        body = hull.union(self.posed(tongue, angle)).cut(self.posed(free, angle))
        body = body.union(self.posed(finger.union(bump), angle))
        body = body.cut(self.slot())
        return _clean(body.union(self.posed(pointer, angle)))

    def _label_wedge(self, wedge: cq.Workplane, angle: float, w: float) -> cq.Workplane:
        """Engrave the angle on the wedge's +X side face where it fits."""
        kp = self.kp
        # Angle label on the +X side face
        # Angle label on the +X side face: search a grid over that face for a spot
        # where the whole label lands on solid material (the slot, the clipped
        # corners and the face's shape vary with angle and hang depth)
        def label_at(y, z, size):
            return (cq.Workplane("YZ", origin=(w + 0.01, y, z))
                    .text(f"{angle:.0f}", size, -kp.label_depth, kind="bold", combine=False, clean=False))
        # Candidate spots on the largest +X face, nearest its centre first (a whole-bbox
        # grid made the build take >10 min)
        side = max(wedge.faces(">X").vals(), key=lambda f: f.Area())
        fb, fc = side.BoundingBox(), side.Center()
        cands = [(fb.ymin + 2 + i * 1.5, fb.zmin + 2 + j * 1.5)
                 for i in range(int((fb.ylen - 4) / 1.5) + 1) for j in range(int((fb.zlen - 4) / 1.5) + 1)]
        cands.sort(key=lambda c: (c[0] - fc.y) ** 2 + (c[1] - fc.z) ** 2)
        txt = None
        for size in (3.6, 2.8):
            # Reference: the part of the label behind the face plane (it starts 0.01 mm proud)
            ref = _vol(label_at(0, 0, size).intersect(_box(-500, w, -500, 500, -500, 500)))
            for y, z in cands[:120]:
                cand = label_at(y, z, size)
                if _ivol(cand, wedge) > 0.95 * ref:   # >= 95% of the label on material
                    txt = cand
                    break
            if txt is not None:
                break
        if txt is None:
            log.warning("%.0f deg wedge (drop %.0f): side face too small for a label; leaving it blank",
                        angle, self.drop)
            return _clean(wedge)
        wedge = _clean(wedge.cut(txt))
        if len(wedge.solids().vals()) != 1 or not wedge.val().isValid():
            log.debug("%.0f deg wedge solids: %s", angle,
                      [(round(s_.Volume(), 1), s_.isValid()) for s_ in wedge.solids().vals()])
        return wedge

    # ---------- direct mount (no cradle) ----------
    def direct_params(self, vname: str) -> case.Params:
        """
        Case variant for mounting the wedge straight to the case back. The floor grows by the
        cradle's fit + floor, so the case's outer floor lands exactly on the cradle's old outer
        face (g.floor_bot) and the lens stays where the pose put it; the extra floor holds the
        key pockets and the flush M3 heads the cradle floor used to.
        """
        return replace(self.variants[vname], floor=self.variants[vname].floor + self.mp.fit + self.mp.floor_t,
                       case_label_turn=self.label_turn)

    def to_mount_frame(self, part: cq.Workplane, rot: int = 0) -> cq.Workplane:
        """
        Case part (outer floor at Z=0) -> mount frame (outer floor at g.floor_bot), turned `rot` deg about the lens axis.
        Wide case (case_turn != 0): the case is also turned case_turn deg on its back with its lens on the
        wedge pad centre line (mount x = turn_x; the case slides turn_dx along its length so the lens, not the
        case middle, sits there: Charles, 2026-12-07, lens centred on the plate).
        """
        if self.case_turn:
            return (part.translate((-self.turn_dx, 0, 0)).rotate((0, 0, 0), (0, 0, 1), rot + self.case_turn)
                    .translate((self.turn_x, 0, self.g.floor_bot)))
        return part.rotate((0, 0, 0), (0, 0, 1), rot).translate((0, 0, self.g.floor_bot))

    def from_mount_frame(self, part: cq.Workplane, rot: int = 0) -> cq.Workplane:
        """Inverse of to_mount_frame: mount frame -> case frame (outer floor at Z=0)."""
        if self.case_turn:
            return (part.translate((-self.turn_x, 0, -self.g.floor_bot))
                    .rotate((0, 0, 0), (0, 0, 1), -(rot + self.case_turn)).translate((self.turn_dx, 0, 0)))
        return part.translate((0, 0, -self.g.floor_bot)).rotate((0, 0, 0), (0, 0, 1), -rot)

    def setup_slide(self, angle: float, vname: str, rot: int, held_mount: List[cq.Workplane]) -> Dict:
        """
        Slide geometry for the cradle-free mount at the current pose (axis_Y, drop and shift = the
        nominal pick, already set). The wedge is world-fixed and built at the nominal shift; the
        case slides under it. A case point at mount x sits under the wedge's mount-x `xt0` when
        x - s = xt0 - s_nom, so the tick for shift s goes at x = xt0 + (s - s_nom).
        Travel: the top of `held_mount` (mount-frame case parts) moves linearly with s, so solve for
        level-with-plate-top (s_min) and the window keep-out less slide_top_margin (s_max).
        """
        kp, g = self.kp, self.g
        s_nom = self.shift
        xt0 = self.rail_height_x(angle)

        def top_z(s: float) -> float:
            self.shift = s
            z = max(self.posed(part, angle).val().BoundingBox().zmax for part in held_mount)
            self.shift = s_nom
            return z
        z0, z1 = top_z(0.0), top_z(10.0)
        rate = (z1 - z0) / 10.0
        if rate <= 0:
            raise RuntimeError(f"{angle:.0f} deg: shifting the camera does not raise it (rate {rate:.3f})")
        s_min = (self.mp.plate_h - z0) / rate
        s_max = (kp.window_z - kp.window_margin - kp.slide_top_margin - z0) / rate
        if not s_min <= s_nom <= s_max:
            raise RuntimeError(f"nominal shift {s_nom:.1f} is outside the travel {s_min:.1f}..{s_max:.1f}")
        # Which mount-frame side faces world +X: the scale and index go there (the wedge's +X face
        # is on top as printed, and it is the side Charles reads from the front of the printer)
        probe = lambda y: self.posed(cq.Workplane().add(cq.Vertex.makeVertex(0, y, g.floor_bot)), angle).val().X
        side = 1 if probe(1.0) > probe(0.0) else -1
        lo, hi = xt0 + s_min - s_nom, xt0 + s_max - s_nom          # tongue/bolt centre sweep in case mount-x
        self.slide = dict(angle=angle, rot=rot, vname=vname, s_nom=s_nom, s_min=s_min, s_max=s_max,
                          xt0=xt0, side=side, lo=lo, hi=hi, rate=rate)
        log.info("Slide: shift %.1f..%.1f mm (nominal %.1f), %.2f mm up per mm of slide, tongue at case x %.1f",
                 s_min, s_max, s_nom, rate, xt0)
        return self.slide

    def _dovetail(self, half_w: float, depth: float, z0: float) -> List[Tuple[float, float]]:
        """Dovetail cross-section (y, z): `half_w` at z0 (the case back), widening at 45 deg for `depth`."""
        return [(-half_w, z0), (half_w, z0), (half_w + depth, z0 + depth), (-half_w - depth, z0 + depth)]

    def detent_xs(self) -> List[Tuple[int, float]]:
        """(shift, case mount-x) of every detent notch: one under the bump at each whole-mm shift."""
        sl = self.slide
        return [(s, sl["xt0"] + s - sl["s_nom"])
                for s in range(math.ceil(sl["s_min"]), math.floor(sl["s_max"]) + 1)]

    def slide_open_dir(self) -> int:
        """Mount-x direction the dovetail runs out of the case: the non-cable end (local -X in every variant)."""
        return -1 if self.slide["rot"] == 0 else 1

    def slide_base_cuts(self, p: case.Params) -> Tuple[cq.Workplane, cq.Workplane, float]:
        """
        (track, scale, expected scale volume) in the mount frame with the case turned: the dovetail,
        closed at the cable end (the stop at that end of the travel) and open at the other so the case
        slides on, the detent notches in its ceiling, and the engraved scale.
        """
        kp, g, sl = self.kp, self.g, self.slide
        fb, ec = g.floor_bot, kp.slide_end_clear
        closed = (sl["lo"] - kp.slide_tongue_l / 2 - ec) if self.slide_open_dir() > 0 else (sl["hi"] + kp.slide_tongue_l / 2 + ec)
        gx0, gx1 = (closed, 500) if self.slide_open_dir() > 0 else (-500, closed)
        track = fm._prism_x(self._dovetail(kp.slide_groove_w / 2, kp.slide_groove_d + 0.01, fb - 0.01), gx0, gx1)
        nd, zc, nw = kp.detent_notch_d, fb + kp.slide_groove_d, kp.finger_w / 2 + 0.5
        for _, x in self.detent_xs():
            notch = (cq.Workplane("XZ", origin=(0, nw, 0))
                     .polyline([(x - nd, zc - 0.01), (x + nd, zc - 0.01), (x, zc + nd)]).close().extrude(2 * nw))
            track = track.union(notch)
        # Scale on the floor band of the world-+X side: 1 mm ticks, long ones + numbers every 5
        hw, side, d = p.out_w / 2, sl["side"], kp.scale_depth
        y_in, y_out = side * (hw - d), side * (hw + 0.1)
        ticks, expected = None, 0.0
        for s, x in self.detent_xs():
            major = s % 5 == 0
            th = kp.scale_major_h if major else kp.scale_minor_h
            tw = kp.scale_major_w if major else kp.scale_tick_w
            t = _box(x - tw / 2, x + tw / 2, min(y_in, y_out), max(y_in, y_out),
                     fb + kp.scale_gap, fb + kp.scale_gap + th)
            expected += tw * d * th
            ticks = t if ticks is None else ticks.union(t)
            if major:
                # Reads upright (toward the lens) from outside the face
                plane = cq.Plane(origin=(x, side * (hw + 0.01), fb + 2 * kp.scale_gap + kp.scale_major_h),
                                 xDir=(-side, 0, 0), normal=(0, side, 0))
                txt = cq.Workplane(plane).text(f"{s}", kp.scale_text_h, -(d + 0.01), kind="bold",
                                               halign="center", valign="bottom", combine=False, clean=False)
                ticks = ticks.union(txt)
        return track, ticks, expected

    def build_direct_base(self, vname: str) -> cq.Workplane:
        """
        Thick-floor base for the cradle-free mount. With a slide set up (the test build): the
        dovetail, detent notches and engraved scale (issue #10). Without (the final): the plain
        thick-floor base, which build_direct_pose fuses with the wedge.
        """
        p = self.direct_params(vname)
        base = case.build_base(p)
        if self.slide is not None:
            rot = self.slide["rot"]
            track, scale, _ = self.slide_base_cuts(p)
            base = base.cut(self.from_mount_frame(track, rot)).cut(self.from_mount_frame(scale, rot))
            return _clean(base)
        return base

    def from_world(self, part: cq.Workplane, angle: float) -> cq.Workplane:
        """
        Exact inverse of posed(): world -> mount frame. Built as (R^T, -R^T t) in a gp_Trsf, since
        cq.Matrix.inverse() picks up enough roundoff for OCC to reject it as non-orthogonal; det(R)
        is checked so a mirror cannot sneak in.
        """
        from OCP.gp import gp_Trsf
        m = fm._matmul(fm._case_to_world(self.g, angle), [1, 0, 0, -self.shift, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])
        r = [[m[4 * i + j] for j in range(3)] for i in range(3)]
        t = [m[3], m[7], m[11]]
        det = (r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
               + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]))
        if abs(det - 1.0) > 1e-6:
            raise RuntimeError(f"pose matrix is not a proper rotation (det {det})")
        rt = [[r[j][i] for j in range(3)] for i in range(3)]
        ti = [-sum(rt[i][k] * t[k] for k in range(3)) for i in range(3)]
        trsf = gp_Trsf()
        trsf.SetValues(*rt[0], ti[0], *rt[1], ti[1], *rt[2], ti[2])
        return cq.Workplane().add(cq.Shape.cast(part.val().moved(cq.Location(trsf)).wrapped))

    # ---------- print orientation ----------
    @staticmethod
    def print_back_down(w: cq.Workplane, back_y: float) -> cq.Workplane:
        """World Y -> print Z, back face (Y=back_y) on the bed."""
        return w.rotate((0, 0, 0), (1, 0, 0), 90).translate((0, 0, -back_y))

    def print_wedge(self, w: cq.Workplane) -> cq.Workplane:
        """
        Wedge on its -X side face: its profile is a prism along X, so the dovetail
        slot is a vertical channel, the label (+X face) is on top, and only the key's
        underside overhangs. Works for every angle, including ones that tuck behind
        the lip face and so have no single flat back.
        """
        return w.rotate((0, 0, 0), (0, 1, 0), -90).translate((0, 0, self.wedge_hw))

    def print_cradle(self, w: cq.Workplane) -> cq.Workplane:
        return w.translate((0, 0, -self.g.floor_bot))


def _min_dist(a: cq.Workplane, b: cq.Workplane) -> float:
    """Exact minimum distance between two shapes (0 if they touch or overlap)."""
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    d = BRepExtrema_DistShapeShape(a.val().wrapped, b.val().wrapped)
    d.Perform()
    if not d.IsDone():
        raise RuntimeError("distance computation failed")
    return d.Value()


def check_rail_fit(kit: Kit, slotted: cq.Workplane, clear: float, what: str) -> None:
    """
    The rail sits in `slotted` with at least `clear` all round, everywhere along the slot (the
    flared mouths only add room), and the tapered entry stays inside the slot's profile. Built
    from rail_profile() on both sides, so this proves the slot and rail agree with each other and
    with `clear`; it cannot catch a print that comes out oversize (that is the coupon's job).
    """
    w = kit.wedge_hw
    rail = kit.rail(x0=-w - 2.0, x1=w + 2.0)
    gap = _min_dist(rail, slotted)
    log.debug("Rail fit, %s: min gap %.3f mm (want %.3f)", what, gap, clear)
    if gap < clear - 1e-3:
        raise RuntimeError(f"{what}: rail-to-slot gap {gap:.3f} mm is under the {clear:.2f} mm clearance")
    if kit.kp.rail_tip >= kit.kp.rail_h:
        raise ValueError(f"rail_tip {kit.kp.rail_tip} would taper the rail away entirely (rail_h {kit.kp.rail_h})")


def rail_coupon_files(kit: Kit) -> Dict[str, cq.Workplane]:
    """Checked, print-oriented rail fit coupon (issue #12): {file name: shape}."""
    kp = kit.kp
    rail_piece, blocks = kit.build_rail_coupon()
    files = {"kit_rail_coupon_plate.stl": Kit.print_back_down(rail_piece, 0.0)}
    for n, (clear, block) in enumerate(blocks.items(), start=1):
        if len(block.solids().vals()) != 1 or not block.val().isValid():
            raise RuntimeError(f"rail coupon block {clear:.2f} is not a single valid solid")
        check_rail_fit(kit, block, clear, f"rail coupon {clear:.2f}")
        files[f"kit_rail_coupon_slot_{clear:.2f}_{n}notch.stl"] = kit.print_wedge(block)
    for name, shape in files.items():
        if abs(_exact_zmin(shape)) > 1e-3:
            raise RuntimeError(f"{name} is not on the bed")
        area = fm.overhang_area(shape)
        log.debug("Overhang %s: %.1f mm^2", name, area)
        if area > kp.max_overhang_area:
            raise RuntimeError(f"{name}: {area:.0f} mm^2 of >45 deg overhang")
    log.info("Rail coupon: slots at %s mm, each checked against the rail", ", ".join(f"{c:.2f}" for c in blocks))
    return files


def check_slot_on_key(kit: Kit, piece: cq.Workplane, yb: float, what: str, behind: cq.Workplane) -> None:
    """
    `piece` (its slot on the key standing on Y=yb, the front of `behind`: the plate or a spacer):
      - the slot keeps rail_clear from the key all round (exact min distance);
      - it can actually go on along Kit.entry_path (lifted, pushed in so the key sits in the
        lipless U, dropped onto the dovetail): the piece never touches `behind` on the way.
    """
    kp = kit.kp
    gap = _min_dist(kit.vrail(yb), piece)
    log.debug("Slot on key, %s at Y=%.2f: min gap %.3f mm (want %.3f)", what, yb, gap, kp.rail_clear)
    if gap < kp.rail_clear - 1e-3:
        raise RuntimeError(f"{what}: key-to-slot gap {gap:.3f} mm is under the {kp.rail_clear:.2f} mm clearance")
    for dy, dz in kit.entry_path():
        hit = _ivol(piece.translate((0, dy, dz)), behind)
        if hit > 1e-3:
            raise RuntimeError(f"{what} cannot go onto its key: blocked {dy:.1f} mm out, {dz:.1f} mm up ({hit:.3f} mm^3)")
    log.debug("Slot on key, %s: goes on in at %.1f mm up, then drops; path clear", what, kp.shoe_entry_lift)


def check_pose(kit: Kit, a: float, wedge: cq.Workplane, plate: cq.Workplane,
               held: List[Tuple[str, cq.Workplane]],
               envelopes: List[Tuple[str, cq.Workplane]] = ()) -> None:
    """
    Pose checks at angle `a` (axis_Y, drop and shift already set). `held` lists, in case
    coordinates, everything the wedge carries (cradle and/or case parts):
      - the lens points where the angle says;
      - nothing held reaches the cover, the plate + rail, the toolhead keep-out or the window;
      - the wedge clears the cover, plate, toolhead, window and everything it holds, and
        wraps the rail.
    `envelopes` (solid outside envelopes, e.g. the size mockup with no key pockets) are
    checked against the keep-outs only, never against the wedge.
    """
    kp, g = kit.kp, kit.g
    d = g.world_dir((0, 0, 1), a)
    want = (0.0, math.cos(math.radians(a)), -math.sin(math.radians(a)))
    if max(abs(x - y) for x, y in zip(d, want)) > 1e-6:
        raise RuntimeError(f"{a:.0f} deg: lens points {d}, expected {want}")
    th, win = kit.toolhead(), kit.window()
    cover_w = g.to_world(g.cover())
    plate_body = kit.g_plate_body()
    keep_outs = [("cover", cover_w), ("plate", plate_body), ("rail", plate), ("toolhead keep-out", th),
                 (f"window (above {kp.window_z - kp.window_margin:.0f} mm over the lip edge)", win)]
    if kit.spacer_t > 0:
        keep_outs.append(("spacer", kit.build_spacer()))
    for name, part in list(held) + list(envelopes):
        posed = kit.posed(part, a)
        for kname, k in keep_outs:
            if _ivol(posed, k) > 1e-3:
                raise RuntimeError(f"{a:.0f} deg: the {name} reaches the {kname}")
        if (name, part) in envelopes:
            continue
        if _ivol(posed, wedge) > 1e-3:
            raise RuntimeError(f"{a:.0f} deg wedge interferes with the {name}")
    for kname, k in keep_outs:
        if _ivol(wedge, k) > 1e-3:
            raise RuntimeError(f"{a:.0f} deg wedge runs into the {kname}")
    if kit.is_shoe:
        check_slot_on_key(kit, wedge, kit.mp.plate_t + kit.spacer_t, f"{a:.0f} deg wedge",
                          kit.build_spacer() if kit.spacer_t else plate)
        return
    # The slot must be fully enclosed by wedge material around the rail
    rail_env = kit.rail(x0=-kit.wedge_hw, x1=kit.wedge_hw)
    hull_band = wedge.union(kit.rail(grow=kp.rail_clear, x0=-kit.wedge_hw, x1=kit.wedge_hw))
    # Rail volume NOT covered by wedge+slot must be ~0 (an intersection's volume can
    # double-count overlapping pieces, so measure what's left over instead)
    try:
        uncovered = _vol(rail_env.cut(hull_band))
    except ValueError:
        uncovered = 0.0
    if uncovered > 0.01 * _vol(rail_env):
        raise RuntimeError(f"{a:.0f} deg wedge does not surround the rail")
    check_rail_fit(kit, wedge, kp.rail_clear, f"{a:.0f} deg wedge")


def self_check(kit: Kit, wedges: Dict[float, cq.Workplane], placements: Dict[float, float],
               plate: cq.Workplane, cradle: cq.Workplane) -> None:
    """Validity, fit, clearance against the cover, rail engagement, pose sign and printability."""
    kp, g, mp = kit.kp, kit.g, kit.mp
    for name, part in [("plate", plate), ("cradle", cradle)] + [(f"wedge {a:.0f}", w) for a, w in wedges.items()]:
        if len(part.solids().vals()) != 1 or not part.val().isValid():
            raise RuntimeError(f"{name} is not a single valid solid")
    # Cradle holds every case variant both ways round
    for vname, v in kit.cradle_variants.items():
        parts = [case.build_base(v), case.build_lid(v)]
        for rot in (0, 180):
            for p in parts:
                vol = _ivol(cradle, p.rotate((0, 0, 0), (0, 0, 1), rot))
                if vol > 1e-3:
                    raise RuntimeError(f"cradle interferes with the {vname} case at {rot} deg ({vol:.3f} mm^3)")
    rays = case.build_ray_envelope(case.Params(), 40.0)
    if _ivol(cradle, rays) > 1e-3:
        raise RuntimeError("cradle vignettes the camera")
    held = [("cradle", cradle)]
    for vname, v in kit.cradle_variants.items():
        env = case.build_size_mockup(v)
        held += [(f"{vname} case", env), (f"{vname} case flipped", env.rotate((0, 0, 0), (0, 0, 1), 180))]
    for a, wedge in wedges.items():
        g.axis_Y = placements[a]
        check_pose(kit, a, wedge, plate, held)
    printables = {"plate": Kit.print_back_down(plate, 0.0), "cradle": kit.print_cradle(cradle)}
    printables.update({f"wedge {a:.0f}": kit.print_wedge(w) for a, w in wedges.items()})
    for name, part in printables.items():
        bb = part.val().BoundingBox()
        if abs(bb.zmin) > 1e-3:
            raise RuntimeError(f"{name} does not sit on the bed (zmin {bb.zmin:.3f})")
        area = fm.overhang_area(part)
        allowed = kp.max_overhang_area
        if name == "cradle":
            # Key-pocket ceilings are flat 10 mm bridges (printable); lips are 1 mm catches
            pocket = kp.key_w + 2 * kp.key_clear
            allowed = len(kit.key_xs) * pocket ** 2 + 4 * mp.lip_l * (mp.lip_in + mp.fit) + 10.0
        if name.startswith("wedge"):
            # Printed on its side, each key's underside is a short (key_h) overhang
            allowed = kp.max_overhang_area + 2 * kp.key_w * kp.key_h
        log.debug("Overhang %s: %.1f mm^2 (allowed %.0f)", name, area, allowed)
        if area > allowed:
            raise RuntimeError(f"{name}: {area:.0f} mm^2 of >45 deg overhang")
    log.info("Kit self-check passed: %d wedges, cradle fits 3 cases x 2 ways, cover, toolhead and window clear, printable",
             len(wedges))


def build_case_wedge(kit: Kit, vname: str, rot: int, angle: float) -> Tuple[cq.Workplane, cq.Workplane]:
    """
    The final's one piece: the thick-floor case base with the wedge built into its back, in the
    case frame (as case.build_base), plus the wedge alone in world (for the pose and rail checks).
    """
    base = kit.build_direct_base(vname)
    wedge = kit.build_wedge(angle)
    fused = kit.posed(kit.to_mount_frame(base, rot), angle).union(wedge)
    fused = _clean(kit.from_mount_frame(kit.from_world(fused, angle), rot))
    if len(fused.solids().vals()) != 1 or not fused.val().isValid():
        raise RuntimeError("case + wedge did not fuse into one valid solid")
    # The wedge only meets the case back: the case's own volume is unchanged inside its outline
    return fused, wedge


def spacer_pose(kit: Kit, pose: Tuple[float, float, float, float], vname: str, rot: int,
                spacer: float) -> Tuple[float, float, float, float]:
    """The pose with a `spacer` mm spacer: out from the wall by the spacer, up by Kit.max_raise."""
    if not spacer:
        return tuple(pose)
    a, dy, dz, sh = pose
    kit.slide, kit.shift, kit.g.axis_Y = None, sh, dy
    kit.set_drop(-dz)
    p = kit.direct_params(vname)
    kit.half_w = p.out_w / 2
    kit.spacer_t = spacer
    held = [kit.to_mount_frame(x, rot) for x in (case.build_size_mockup(p), case.build_lid(p), case.mock_protector(p))]
    up = kit.max_raise(a, held)
    return (a, dy + spacer, dz + up, sh)


def stack_totals(kit: Kit) -> List[float]:
    """Every spacer-stack thickness the printed set (KitParams.spacer_kit) can make, 0 included."""
    from itertools import combinations
    ks = kit.kp.spacer_kit
    return sorted({round(sum(c), 3) for r in range(len(ks) + 1) for c in combinations(ks, r)})


def check_stacks(kit: Kit, angle: float, base_spacer: float, held: List[Tuple[str, cq.Workplane]],
                 wedge: cq.Workplane) -> List[float]:
    """
    The case built for `base_spacer` with more spacers stacked behind it: the whole case + wedge
    + lid moves straight out by (total - base_spacer). Checks each stack total from the printed
    set (>= base_spacer) against the cover, toolhead and window, and returns the totals that fit.
    """
    g = kit.g
    keep = [("cover", g.to_world(g.cover())), ("toolhead keep-out", kit.toolhead()), ("window", kit.window())]
    posed = [(n, kit.posed(p, angle)) for n, p in held] + [("wedge", wedge)]
    ok = []
    for total in stack_totals(kit):
        if total < base_spacer:
            continue
        extra = total - base_spacer
        hits = [f"{n} x {k}" for n, p in posed for k, o in keep if _ivol(p.translate((0, extra, 0)), o) > 1e-3]
        log.info("Spacer stack %g mm on the case built for %g: %s", total, base_spacer, "; ".join(hits) or "clear")
        if not hits:
            ok.append(total)
    return ok


def standoff(kit: Kit, pose: Tuple[float, float, float, float], vname: str, rot: int,
             spacer: float) -> float:
    """
    Smallest standoff (standoff_step steps) between the wedge's long face and the case back that
    lets the case + lid go onto the key along Kit.entry_path without touching the plate or
    the spacer: the case moves straight out along its lens axis, (dy, dz) += n * (cos a, -sin a).
    """
    kp = kit.kp
    a, dy, dz, sh = pose
    kit.slide, kit.shift = None, sh
    p = kit.direct_params(vname)
    kit.half_w = p.out_w / 2
    kit.spacer_t = kit.rail_y = spacer
    behind = kit.build_shoe_plate()
    if spacer:
        behind = behind.union(kit.build_spacer())
    held = [kit.to_mount_frame(x, rot) for x in (kit.build_direct_base(vname), case.build_lid(p))]
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    n = 0.0
    while n <= 40.0:
        kit.g.axis_Y = dy + n * ca
        kit.set_drop(-(dz - n * sa))
        posed = [kit.posed(h, a) for h in held]
        if all(_ivol(q.translate((0, dy, t)), behind) < 1e-3
               for q in posed for dy, t in kit.entry_path()):
            log.info("Standoff %.1f mm lets the case drop onto a %.0f mm key (spacer %g)", n, kp.shoe_len, spacer)
            return n
        n += kp.standoff_step
    raise RuntimeError("no standoff up to 40 mm lets the case drop onto its key")


def final_pose(kit: Kit, vname: str, rot: int, spacer: float) -> Tuple[Tuple[float, float, float, float], float]:
    """(pose, standoff) of the final: chosen pose, out + up by the spacer, then the standoff (key-and-slot joints)."""
    pose = spacer_pose(kit, kit.kp.chosen_pose, vname, rot, spacer)
    if kit.kp.final_joint != "shoe":
        return pose, 0.0
    n = standoff(kit, pose, vname, rot, spacer)
    a, dy, dz, sh = pose
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    return (a, round(dy + n * ca, 2), round(dz - n * sa, 2), sh), n


def wide_cable_tag(kit: Kit, angle: float, rot: int) -> str:
    """Which world side (seen from the front, +X = right) the wide case's cable end points to: "_cableR" / "_cableL"."""
    xs = [kit.posed(kit.to_mount_frame(cq.Workplane().add(cq.Vertex.makeVertex(x, 0, 0)), rot), angle).val().X
          for x in (0.0, 10.0)]
    return "_cableR" if xs[1] > xs[0] else "_cableL"


# Snapmaker U1 bed, mm: objects are laid out in a row about its centre, PLATE_GAP apart
U1_BED = (270.0, 270.0)
PLATE_GAP = 10.0


def _stl_arrays(shape: cq.Workplane, what: str) -> Tuple[list, list]:
    """
    (vertices, triangles) of a shape meshed exactly as its STL is (same exporter and tolerances), and
    refused unless closed: per-solid tessellation left a 4-edge T-junction on the spacer-5 wide case.
    """
    import trimesh
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, "part.stl")
        cq.exporters.export(shape, path, tolerance=0.02, angularTolerance=0.1)
        m = trimesh.load(path, force="mesh")
    m.merge_vertices()
    if not (m.is_watertight and m.is_winding_consistent):
        raise RuntimeError(f"{what}: mesh for the plate 3MF is not closed")
    return m.vertices.tolist(), m.faces.tolist()


def write_parts_plate(path: str, objects: List[Tuple[str, list]]) -> None:
    """
    One Orca plate of print-frame objects [(name, [(part name, shape, extruder), ...]), ...], laid
    in a row across the bed centre. Each object's parts stay registered to each other; the check
    refuses a row wider or deeper than the bed and any object off the bed surface.
    """
    import multipart_3mf
    boxes = []
    for name, parts in objects:
        bb = cq.Compound.makeCompound([s_ for _, shape, _ in parts for s_ in shape.solids().vals()]).BoundingBox()
        zmin = min(_exact_zmin(shape) for _, shape, _ in parts)    # OCC's bounding box is padded; this is not
        if abs(zmin) > 1e-3:
            raise RuntimeError(f"{name} is not on the bed (zmin {zmin:.3f})")
        boxes.append(bb)
    width = sum(b.xlen for b in boxes) + PLATE_GAP * (len(boxes) - 1)
    depth = max(b.ylen for b in boxes)
    if width > U1_BED[0] or depth > U1_BED[1]:
        raise RuntimeError(f"parts row {width:.0f} x {depth:.0f} mm does not fit the {U1_BED[0]:.0f} mm bed")
    x = (U1_BED[0] - width) / 2
    plate = []
    for (name, parts), bb in zip(objects, boxes):
        at = (x - bb.xmin, U1_BED[1] / 2 - (bb.ymin + bb.ymax) / 2)
        plate.append({"name": name, "at": at, "parts": [(pn, _stl_arrays(shape, pn), e) for pn, shape, e in parts]})
        log.debug("Plate %s at x %.1f..%.1f", name, x, x + bb.xlen)
        x += bb.xlen + PLATE_GAP
    multipart_3mf.write_plate(path, plate)


def label_up_z(kit: Kit, p: case.Params, angle: float, rot: int) -> float:
    """
    World Z of the case floor label's first model row minus that of its second, from the engraved
    glyphs themselves: positive when the label reads upright (first row on top) as mounted.
    """
    runs, _, _, _ = case.label_zone(p, "case")
    m0, m1 = runs[1] if p.case_label_turn == 180 else runs[0]      # build_label swaps the runs when turned

    def zc(q: case.Params) -> float:
        # The model-run glyphs only (the part name is the same in both labels), as mounted
        sols = [s_ for s_ in case.build_label(q, "case").solids().vals() if m0 <= s_.Center().x <= m1]
        world = kit.posed(kit.to_mount_frame(cq.Workplane().add(sols), rot), angle).solids().vals()
        return sum(s_.Center().z * s_.Volume() for s_ in world) / sum(s_.Volume() for s_ in world)
    # Both rows' centroid sits midway between the rows, so the first row alone is half the gap above it
    return 2 * (zc(replace(p, model_label=p.model_label[:1])) - zc(p))


def build_direct_pose(kit: Kit, plate: cq.Workplane, angle: float, dy: float, dz: float, shift: float,
                      vname: str, rot: int, out: str, spacer: float = 0.0) -> List[str]:
    """
    The final, cradle-free mount for a pose picked in the viewer's Pose explorer (or read off the
    slide test build's scale): the case base with the wedge built into its back, one print that
    slides onto the wall plate's rail, plus the lid (the lens lands where the explorer put it).
    Explorer semantics: dy is the hinge-reference axis from the lip face (axis_Y), dz is + up so
    drop = -dz, and the camera slides `shift` mm up its own axis. `vname`/`rot` pick the case
    variant and which end is up (the cable corner). Runs the case's own checks, the pose checks
    and printability, then writes the case-with-wedge and lid STLs.
    """
    kp = kit.kp
    kit.slide = None
    kit.set_drop(-dz)
    kit.shift = shift
    kit.g.axis_Y = dy
    p = kit.direct_params(vname)
    kit.half_w = p.out_w / 2
    kit.spacer_t = kit.rail_y = spacer
    if kit.case_turn:
        # Wide case: centred on the pad, wherever the case back meets rail height at this pose
        kit.turn_x = kit.rail_height_x(angle)
        kit.turn_dx = p.lens_x
        log.info("Wide case: turned %d deg on its back, centred at mount x %.2f", kit.case_turn, kit.turn_x)
        # Its floor label runs level across the printer: turn it so it reads upright as mounted (Charles, 2026-12-08)
        if p.model_label:
            kit.label_turn = 0
            if label_up_z(kit, kit.direct_params(vname), angle, rot) < 0:
                kit.label_turn = 180
            p = kit.direct_params(vname)
            dz_rows = label_up_z(kit, p, angle, rot)
            log.debug("Case label turned %d deg: first row %.2f mm above the second as mounted", kit.label_turn, dz_rows)
            if dz_rows <= 0:
                raise RuntimeError(f"case label reads upside down as mounted (rows {dz_rows:.2f} mm)")
    if spacer:
        need = kp.rail_h + kp.rail_clear + kp.carrier_wall
        if spacer < need - 1e-6:
            raise ValueError(f"a {spacer} mm spacer cannot hold the plate's rail behind its own (needs {need:.2f})")
    log.info("Direct pose: %.1f deg, dy %.1f, dz %.1f, camera shift %.1f mm, %s case turned %d deg, floor %.1f mm",
             angle, dy, dz, shift, vname, rot, p.floor)
    case.validate(p)
    lid = case.build_lid(p)
    body, wedge = build_case_wedge(kit, vname, rot, angle)
    plain = kit.build_direct_base(vname)
    case.self_check(p, plain, lid)         # board fit, lens window, lid screws, nozzle, size mockup
    # The wedge may only add material outside the case outline (below its back), so everything
    # self_check proved about the plain base still holds for the one-piece part
    hw = p.out_w / 2
    outline = _box(p.out_x0 - 20, p.out_x1 + 20, -hw - 20, hw + 20, 0.0, p.base_h + p.lid_t + 20)
    added = body.cut(plain)
    inside = _ivol(added, outline)
    log.debug("Wedge material inside the case outline: %.4f mm^3 (added %.1f mm^3 behind the case back)", inside, _vol(added))
    if inside > 1e-3:
        raise RuntimeError(f"the built-in wedge reaches into the case ({inside:.3f} mm^3)")
    # The lid's nuts drop into pockets in the case back: the wedge must leave each one open
    for x, y in p.screw_pts:
        mouth = (cq.Workplane("XY", origin=(x, y, -40)).transformed(rotate=(0, 0, 30))
                 .polygon(6, p.nut_pocket_d + 1.0).extrude(40.01))
        blocked = _ivol(mouth, added)
        if blocked > 1e-3:
            raise RuntimeError(f"the built-in wedge covers the nut pocket at x={x:.1f} ({blocked:.3f} mm^3)")
    if len(plate.solids().vals()) != 1 or not plate.val().isValid():
        raise RuntimeError("plate is not a single valid solid")
    # Pose checks: the wedge against the cover, plate, toolhead and window and round the rail; the
    # case (as an envelope: it is fused to the wedge) and the lid against the keep-outs
    check_pose(kit, angle, wedge, plate, [("lid", kit.to_mount_frame(lid, rot))],
               envelopes=[("case base", kit.to_mount_frame(kit.build_direct_base(vname), rot)),
                          ("lens protector", kit.to_mount_frame(case.mock_protector(p), rot)),
                          ("case envelope", kit.to_mount_frame(case.build_size_mockup(p), rot))])
    # Printability: open side down (case.print_base). On top of what the standard base overhangs
    # that way (its floor bridging the cavity), the wedge standing on the case back may add up to
    # the same allowance a separate wedge had
    std = kit.variants[vname]
    allowed = fm.overhang_area(case.print_base(std, case.build_base(std))) + kp.max_overhang_area
    printables = {"plate": (Kit.print_back_down(plate, 0.0), kp.max_overhang_area),
                  "case + wedge": (case.print_base(p, body), allowed)}
    if spacer:
        sp = kit.build_spacer()
        if len(sp.solids().vals()) != 1 or not sp.val().isValid():
            raise RuntimeError("spacer is not a single valid solid")
        # Its back on the plate's rail: the same clearance all round as the wedge on the spacer
        if kit.is_shoe:
            check_slot_on_key(kit, sp, kit.mp.plate_t, "spacer", plate)
            plate_rail = None
        else:
            kit.rail_y = 0.0                     # the plate's own rail, through the spacer's length
            plate_rail = kit.rail(x0=-kit.wedge_hw - 2.0, x1=kit.wedge_hw + kp.rail_clear + kp.stop_l + 2.0)
            kit.rail_y = spacer
        gap = _min_dist(plate_rail, sp) if plate_rail is not None else kp.rail_clear
        log.debug("Spacer on the plate rail: min gap %.3f mm (want %.3f)", gap, kp.rail_clear)
        if gap < kp.rail_clear - 1e-3:
            raise RuntimeError(f"spacer-to-plate-rail gap {gap:.3f} mm is under the {kp.rail_clear:.2f} mm clearance")
        # The wedge's face sits on the spacer's front, the spacer's back on the plate face
        if _min_dist(sp, wedge) > kp.rail_clear + 1e-3 or _min_dist(sp, kit.g_plate_body()) > 1e-3:
            raise RuntimeError("spacer does not bridge the plate and the wedge")
        printables["spacer"] = (kit.print_spacer(sp), kp.max_overhang_area)
    for name, (part, limit) in printables.items():
        if abs(_exact_zmin(part)) > 1e-3:
            raise RuntimeError(f"{name} does not sit on the bed")
        area = fm.overhang_area(part)
        log.debug("Overhang %s: %.1f mm^2 (allowed %.0f)", name, area, limit)
        if area > limit:
            raise RuntimeError(f"{name}: {area:.0f} mm^2 of >45 deg overhang")
    log.info("Direct pose self-check passed: case fit, lens clear, cover/plate/toolhead/window clear, rail fit, printable")
    os.makedirs(out, exist_ok=True)
    tag = f"{angle:g}deg_dy{dy:g}_dz{dz:g}_shift{shift:g}" + (f"_spacer{spacer:g}" if spacer else "")
    vtag = vname.replace("+", "p").replace("-", "m") + (f"_wide{wide_cable_tag(kit, angle, rot)}" if kit.case_turn else "")
    ptag = "" if p.protector_phone == KitParams.protector_phone else f"_{p.protector_phone}"
    pads = case.build_tpu_pads(p)
    files = {f"pose_casewedge_{vtag}_{tag}{ptag}.stl": case.print_base(p, body),
             f"pose_lid_{vtag}{ptag}.stl": case.print_lid(p, lid),
             # TPU pads in the lid's own print frame: load both STLs as one object, TPU on this part
             f"pose_lid_{vtag}{ptag}_tpu.stl": case.print_lid(p, pads),
             "kit_wall_plate.stl": Kit.print_back_down(plate, 0.0)}
    if kit.is_shoe:
        # The whole case + wedge (not just the wedge) drops onto its key without touching what is behind
        behind = plate.union(kit.build_spacer()) if spacer else plate
        check_slot_on_key(kit, kit.posed(kit.to_mount_frame(body, rot), angle), kit.mp.plate_t + spacer,
                          "case + wedge", behind)
    # Every stack the printed spacer set makes, on this case (the raised case needs its own spacer)
    fits = check_stacks(kit, angle, spacer, [("case", kit.to_mount_frame(case.build_size_mockup(p), rot)),
                                             ("lid", kit.to_mount_frame(lid, rot)),
                                             ("lens protector", kit.to_mount_frame(case.mock_protector(p), rot))], wedge)
    log.info("Spacer stacks that fit this case: %s mm", ", ".join(f"{t:g}" for t in fits))
    kit.stack_fits = fits                    # read by scad_pose_table.py
    for t in sorted(set(kp.spacer_kit)):
        keep_t = kit.spacer_t
        kit.spacer_t = t
        sp_t = kit.print_spacer(kit.build_spacer())
        kit.spacer_t = keep_t
        if len(sp_t.solids().vals()) != 1 or not sp_t.val().isValid() or abs(_exact_zmin(sp_t)) > 1e-3:
            raise RuntimeError(f"{t:g} mm spacer is not a single valid solid on the bed")
        area = fm.overhang_area(sp_t)
        if area > kp.max_overhang_area:
            raise RuntimeError(f"{t:g} mm spacer: {area:.0f} mm^2 of >45 deg overhang")
        files[f"spacer_{t:g}mm.stl"] = sp_t
    # The viewer's "Case only" view shows the final too (assembled, case frame)
    view_files = {"view_base.stl": body, "view_lid.stl": lid, "view_tpu.stl": pads, "view_module.stl": case.mock_module(p),
                  "view_protector.stl": case.mock_protector(p)}
    # Every printed body lands in print orientation, on the bed (the lid was once exported as
    # assembled). The TPU pads are a second part of the lid object: they ride on its ledges, so they
    # must sit above the bed, touching the lid's slots and not floating
    for name, shape in files.items():
        if name.endswith("_tpu.stl"):
            continue
        zmin = _exact_zmin(shape)
        if abs(zmin) > 1e-3:
            raise RuntimeError(f"{name} is not on the bed (zmin {zmin:.3f})")
    lid_p, pads_p = case.print_lid(p, lid), case.print_lid(p, pads)
    gap = _min_dist(lid_p, pads_p)
    if _exact_zmin(pads_p) <= 1e-3 or gap > 1e-3:
        raise RuntimeError(f"TPU pads are not seated on the lid in the print frame (gap {gap:.3f} mm)")
    paths = []
    # The lid as one two-material object for Orca: rigid lid on extruder 1, TPU pads on extruder 2
    import multipart_3mf
    threemf = os.path.join(out, f"pose_lid_{vtag}{ptag}.3mf")
    multipart_3mf.write(threemf, f"lid {vtag}{ptag}", [("lid (rigid)", lid_p, 1), ("hold-down pads (TPU)", pads_p, 2)])
    paths.append(threemf)
    if kit.case_turn:
        # The wide case's own parts on one plate (Charles, 2026-12-08): case + wedge, and the lid with its
        # TPU pads as one two-material object. The wall plate is the portrait one, so it is not repeated here
        plate3mf = os.path.join(out, f"pose_parts_{vtag}_{tag}{ptag}.3mf")
        write_parts_plate(plate3mf, [(f"case + wedge {vtag}", [("case + wedge (rigid)", files[f"pose_casewedge_{vtag}_{tag}{ptag}.stl"], 1)]),
                                     (f"lid {vtag}{ptag}", [("lid (rigid)", lid_p, 1), ("hold-down pads (TPU)", pads_p, 2)])])
        paths.append(plate3mf)
    for name, shape in {**files, **view_files}.items():
        path = os.path.join(out, name)
        # Print files fine; viewer meshes coarser (the engraved labels are dense and the page has a size limit)
        tol = (0.02, 0.1) if name in files else (0.05, 0.3)
        cq.exporters.export(shape, path, tolerance=tol[0], angularTolerance=tol[1])
        log.info("Wrote %s", path)
        paths.append(path)
    return paths


def build_slide_test(kit: Kit, plate: cq.Workplane, angle: float, dy: float, dz: float, shift: float,
                     vname: str, rot: int, out: str) -> List[str]:
    """
    The slide TEST build (issue #10): the case rides a dovetail on the wedge's tongue along its own
    axis and clicks into a detent every detent_pitch mm, tool-free, from level with the plate top
    to the window keep-out. The wedge is built at `shift` (the nominal) and is world-fixed. Find
    the elevation by hand while watching the stream, read the scale at the pointer, then print the
    final with --pose ANGLE DY DZ <reading>. Runs the case's checks, every pose check at both travel
    ends and the nominal, the slide checks and printability; writes slidetest wedge + base STLs
    (the lid is the final's).
    """
    kp = kit.kp
    kit.set_drop(-dz)
    kit.shift = shift
    kit.g.axis_Y = dy
    p = kit.direct_params(vname)
    kit.half_w = p.out_w / 2
    log.info("Slide test: %.1f deg, dy %.1f, dz %.1f, nominal shift %.1f mm, %s case turned %d deg",
             angle, dy, dz, shift, vname, rot)
    case.validate(p)
    lid = case.build_lid(p)
    outer = [kit.to_mount_frame(x, rot) for x in [case.build_base(p), lid]]
    sl = kit.setup_slide(angle, vname, rot, outer)
    check_slide(kit, p)
    base = kit.build_direct_base(vname)
    case.self_check(p, base, lid)                        # base/lid/board fit and the lens window
    wedge = kit.build_wedge(angle)
    for name, part in [("plate", plate), ("wedge", wedge), ("base", base)]:
        if len(part.solids().vals()) != 1 or not part.val().isValid():
            raise RuntimeError(f"{name} is not a single valid solid")
    held = [("case base", kit.to_mount_frame(base, rot)), ("lid", kit.to_mount_frame(lid, rot))]
    env = [("case envelope", kit.to_mount_frame(case.build_size_mockup(p), rot))]
    # The wedge is world-fixed; the case slides under it. Every pose check at both travel ends and
    # the nominal: also the tongue-in-dovetail, bump-in-notch and closed-end stop test (each of
    # these is a whole-mm detent position only at integer shifts, so check the nearest detents)
    ends = (math.ceil(sl["s_min"]), round(sl["s_nom"]), math.floor(sl["s_max"]))
    for s in ends:
        kit.shift = s
        check_pose(kit, angle, wedge, plate, held, envelopes=env)
        log.debug("Pose checks pass at detent %d", s)
    # Between detents the bump rides the ceiling: it must hit it (or the detent does nothing)
    kit.shift = ends[1] + kp.detent_pitch / 2
    if _ivol(kit.posed(held[0][1], angle), wedge) < 1e-3:
        raise RuntimeError("the detent bump does not touch the groove ceiling between notches")
    kit.shift = sl["s_nom"]
    # Scale and detent truth through the real pose (not the tick formula): with the case slid to
    # s, the case point where tick/notch s sits must land under the wedge's pointer/bump in world
    fb = kit.g.floor_bot
    pt = lambda x: cq.Workplane().add(cq.Vertex.makeVertex(x, 0, fb))
    index_w = kit.posed(pt(sl["xt0"]), angle).val()
    for s, x in kit.detent_xs()[:: max(1, len(kit.detent_xs()) - 1)]:
        kit.shift = s
        miss = (kit.posed(pt(x), angle).val().Center() - index_w.Center()).Length
        kit.shift = sl["s_nom"]
        if miss > 1e-6:
            raise RuntimeError(f"tick/notch for shift {s} lands {miss:.3f} mm off the pointer")
    # Printability. Base (floor down): the dovetail ceiling is a straight bridge and its notches
    # and the scale engravings have small ceilings. Wedge (on its side): the tongue's lower flank
    # is a 45 deg face and the material over the finger's upper slot bridges it.
    track, scale, _ = kit.slide_base_cuts(p)
    groove_in = kp.slide_groove_w + 2 * kp.slide_groove_d
    x0, x1 = (p.out_x0, p.out_x1) if rot == 0 else (-p.out_x1, -p.out_x0)
    closed = (sl["lo"] - kp.slide_tongue_l / 2 - kp.slide_end_clear) if kit.slide_open_dir() > 0 \
        else (sl["hi"] + kp.slide_tongue_l / 2 + kp.slide_end_clear)
    groove_l = (x1 - closed) if kit.slide_open_dir() > 0 else (closed - x0)
    allowed_base = (fm.overhang_area(case.build_base(p)) + groove_in * groove_l
                    + 2 * math.sqrt(2) * kp.detent_notch_d * (kp.finger_w + 1.0) * len(kit.detent_xs())
                    + fm.overhang_area(scale) + 1.0)
    allowed_wedge = (kp.max_overhang_area + kp.slide_tongue_l * kp.slide_groove_d * math.sqrt(2)
                     + (kp.finger_l + 2 * kp.detent_pitch) * (kp.slide_groove_d + kp.finger_relief + 1.0))
    printables = {"plate": (Kit.print_back_down(plate, 0.0), kp.max_overhang_area),
                  "wedge": (kit.print_wedge(wedge), allowed_wedge),
                  "base": (base, allowed_base)}
    for name, (part, allowed) in printables.items():
        bb = part.val().BoundingBox()
        if abs(bb.zmin) > 1e-3:
            raise RuntimeError(f"{name} does not sit on the bed (zmin {bb.zmin:.3f})")
        area = fm.overhang_area(part)
        log.debug("Overhang %s: %.1f mm^2 (allowed %.0f)", name, area, allowed)
        if area > allowed:
            raise RuntimeError(f"{name}: {area:.0f} mm^2 of >45 deg overhang")
    log.info("Slide test self-check passed: case fit, lens clear, cover/plate/toolhead/window clear over the whole "
             "travel (%d..%d, %d detents), detent + scale on the pointer, printable",
             ends[0], ends[2], len(kit.detent_xs()))
    os.makedirs(out, exist_ok=True)
    tag = f"{angle:g}deg_dy{dy:g}_dz{dz:g}_nominal{shift:g}"
    vtag = vname.replace("+", "p").replace("-", "m")
    files = {f"slidetest_wedge_{tag}.stl": kit.print_wedge(wedge),
             f"slidetest_base_{vtag}_{tag}.stl": base}
    paths = []
    for name, shape in files.items():
        path = os.path.join(out, name)
        cq.exporters.export(shape, path, tolerance=0.02, angularTolerance=0.1)
        log.info("Wrote %s", path)
        paths.append(path)
    return paths


def check_slide(kit: Kit, p: case.Params) -> None:
    """Slide-test stack and extents: dovetail webs, detent geometry and strain, scale budget, travel on the case back."""
    kp, sl, lay = kit.kp, kit.slide, kit.detent_layout()
    min_web = 0.8
    hw_in = kp.slide_groove_w / 2 + kp.slide_groove_d
    side_web = p.out_w / 2 - hw_in - kp.scale_depth
    if side_web < min_web:
        raise RuntimeError(f"dovetail leaves {side_web:.2f} mm of floor beside it")
    roof = p.floor - kp.slide_groove_d - kp.detent_notch_d
    if roof < min_web:
        raise RuntimeError(f"only {roof:.2f} mm of floor over the detent notches")
    if 2 * kp.detent_notch_d > kp.detent_pitch:
        raise RuntimeError("detent notches overlap: 45-degree flanks need 2 x depth <= pitch")
    if lay["strain"] > p.max_strain:     # the print material's flex limit lives once, in case.Params
        raise RuntimeError(f"detent finger strain {100 * lay['strain']:.2f}% > {100 * p.max_strain:.1f}%")
    if kp.slide_pad_l < kp.slide_tongue_l:
        raise RuntimeError("the wedge pad is shorter than its tongue")
    if kp.finger_w / 2 + kp.finger_slot > kp.slide_groove_w / 2 - kp.slide_clear:
        raise RuntimeError("finger + slots are wider than the tongue at the case back")
    # Scale legibility budget: ticks and numbers inside the floor band, lands between ticks,
    # and the widest number clear of its neighbours 5 mm away
    text_top = 2 * kp.scale_gap + kp.scale_major_h + kp.scale_text_h
    if text_top > p.floor - kp.scale_gap:
        raise RuntimeError(f"scale needs {text_top:.1f} mm of floor band, only {p.floor:.1f}")
    land = kp.detent_pitch - (kp.scale_major_w + kp.scale_tick_w) / 2
    if land < 0.4:
        raise RuntimeError(f"only {land:.2f} mm between scale ticks: they print as one blob")
    widest = max((cq.Workplane("XY").text(f"{v}", kp.scale_text_h, 0.5, kind="bold", combine=False, clean=False)
                  .val().BoundingBox().xlen) for v in range(5 * math.ceil(sl["s_min"] / 5), int(sl["s_max"]) + 1, 5))
    if widest > 5.0 - 2 * kp.scale_gap:
        raise RuntimeError(f"scale numbers are {widest:.1f} mm wide: they run into each other at 5 mm pitch")
    # Closed end inside the case back; pad on the case back over the whole travel (mount x, case turned)
    x0, x1 = (p.out_x0, p.out_x1) if sl["rot"] == 0 else (-p.out_x1, -p.out_x0)
    closed = (sl["lo"] - kp.slide_tongue_l / 2 - kp.slide_end_clear) if kit.slide_open_dir() > 0 \
        else (sl["hi"] + kp.slide_tongue_l / 2 + kp.slide_end_clear)
    if not x0 + p.corner_r + min_web <= closed <= x1 - p.corner_r - min_web:
        raise RuntimeError(f"dovetail's closed end {closed:.1f} runs out of the case back ({x0:.1f}..{x1:.1f})")
    px0, px1 = sl["lo"] - kp.slide_pad_l / 2, sl["hi"] + kp.slide_pad_l / 2
    if px0 < x0 + p.corner_r or px1 > x1 - p.corner_r:
        raise RuntimeError(f"wedge pad leaves the case back over the travel ({px0:.1f}..{px1:.1f})")
    # The dovetail and notches keep min_web from every void already in the case (cable bore, snap
    # pockets, cavity): grow the track and look for any of the case's inner voids inside it
    track, _, _ = kit.slide_base_cuts(p)
    plain = kit.to_mount_frame(case.build_base(p), sl["rot"])
    hw, fb = p.out_w / 2, kit.g.floor_bot
    inner = _box(x0 + p.corner_r, x1 - p.corner_r, -hw + 0.01, hw - 0.01, fb + 0.01, fb + p.base_h).cut(plain)
    # Grown by min_web all round (approximately): the dovetail itself, a slab over its ceiling, and
    # a strip over the notches (they only span the finger width + 1)
    gd, nd = kp.slide_groove_d, kp.detent_notch_d
    grown = (fm._prism_x(kit._dovetail(kp.slide_groove_w / 2 + min_web, gd, fb - 0.01), x0 - 1, x1 + 1)
             .union(_box(x0 - 1, x1 + 1, -hw_in - min_web, hw_in + min_web, fb + gd - 0.01, fb + gd + min_web))
             .union(_box(x0 - 1, x1 + 1, -(kp.finger_w / 2 + 0.5 + min_web), kp.finger_w / 2 + 0.5 + min_web,
                         fb + gd, fb + gd + nd + min_web)))
    near = _ivol(grown, inner)
    if near > 1e-3:
        raise RuntimeError(f"the dovetail comes within {min_web} mm of a void in the case ({near:.2f} mm^3)")
    log.debug("Slide test: dovetail %.1f->%.1f wide x %.1f deep, side web %.2f, roof %.2f, closed end %.1f; "
              "bump %.2f high, finger deflection %.2f mm, strain %.2f%%; pad sweep %.1f..%.1f",
              kp.slide_groove_w, 2 * hw_in, kp.slide_groove_d, side_web, roof, closed,
              lay["bump_h"], lay["defl"], 100 * lay["strain"], px0, px1)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="out")
    ap.add_argument("--angles", type=float, nargs="+", default=list(KitParams.angles))
    ap.add_argument("--slope", type=float, default=KitParams.below_slope_deg,
                    help="cover face below the lip, deg from vertical (ASSUMED until measured)")
    ap.add_argument("--gap", type=float, default=KitParams.below_gap,
                    help="open gap behind the lip plane under its bottom edge, mm (ASSUMED until measured)")
    ap.add_argument("--drop", type=float, default=KitParams.drop, help="hang the camera this much lower, mm")
    ap.add_argument("--viewer", action="store_true", help="also write viewer meshes + viewer_kit.json")
    ap.add_argument("--pose", type=float, nargs="*", metavar="N",
                    help="build one wedge for a Pose-explorer export instead of the kit series: angle_deg, "
                         "dy_mm, dz_mm (+ up), camera_shift_mm. Builds the cradle-free final mount (keys + M3 "
                         "from inside the case). Bare --pose uses KitParams.chosen_pose.")
    ap.add_argument("--slide-test", type=float, nargs="*", metavar="N",
                    help="build the slide TEST mount instead: the case clicks along a dovetail every 1 mm with a "
                         "scale, to find the right elevation by hand. Same four numbers as --pose (the shift is "
                         "the nominal); bare --slide-test uses KitParams.chosen_pose.")
    ap.add_argument("--spacer", type=float, nargs="?", const=KitParams.spacer_variant_t, default=0.0,
                    help="with --pose: put a spacer this thick (bare: KitParams.spacer_variant_t) between plate and "
                         "wedge; the camera moves out by it and up as far as Kit.max_raise allows")
    ap.add_argument("--phone", choices=sorted(case.PHONES), default=KitParams.protector_phone,
                    help="which iPhone's lens protectors the lid takes (non-default phones get a file suffix)")
    ap.add_argument("--case", default=KitParams.chosen_case,
                    help="case variant and turn for --pose, VARIANT:0|180 (default side+Y:180 = cable out the +X "
                         "side face by the top end, the X+ Y+ corner)")
    ap.add_argument("--wide", type=int, choices=[90, -90],
                    help="with bare --pose: the wide case (#18). The portrait final's pose and wedge (from --case), "
                         "with the end-exit case turned this many degrees on its back about the wedge pad, cable out "
                         "its plug-end short side; the file name says which side (cableR/cableL, seen from the front)")
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"),
                    choices=["DEBUG", "INFO", "WARNING", "ERROR"])
    args = ap.parse_args()
    logging.basicConfig(level=args.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
                        datefmt="%Y-%m-%dT%H:%M:%S%z")
    kp = KitParams(angles=tuple(args.angles), below_slope_deg=args.slope, below_gap=args.gap, drop=args.drop,
                   protector_phone=args.phone)
    log.debug("Kit parameters: %s", asdict(kp))
    kit = Kit(kp)
    plate, cradle = kit.build_plate(), kit.build_cradle()
    if args.pose is not None and kp.final_joint == "shoe":
        plate = kit.build_shoe_plate()
    if args.pose is not None or args.slide_test is not None:
        build = build_direct_pose if args.pose is not None else build_slide_test
        pose = tuple(args.pose if args.pose is not None else args.slide_test) or kp.chosen_pose
        if len(pose) != 4:
            raise SystemExit("--pose takes ANGLE DY DZ SHIFT (or nothing, for KitParams.chosen_pose)")
        vname, rot = args.case.rsplit(":", 1)
        if vname not in kit.variants or rot not in ("0", "180"):
            raise SystemExit(f"--case must be one of {list(kit.variants)} with :0 or :180, got {args.case}")
        if args.pose is not None and not args.pose and kp.final_joint == "shoe":
            # Bare --pose: the chosen pose (+ spacer) plus the standoff the key-and-slot joint needs
            pose, n = final_pose(kit, vname, int(rot), args.spacer)
            log.info("Final pose %s (spacer %g, standoff %.1f)", pose, args.spacer, n)
            kit.spacer_t = kit.rail_y = 0.0
            if args.wide:
                # Same pose and wedge as the portrait final above; only the case turns (and exits at its end)
                kit.case_turn, vname, rot = args.wide, "end", "0"
            build(kit, plate, *pose, vname=vname, rot=int(rot), out=args.out, spacer=args.spacer)
            return
        if args.wide:
            # Explicit pose for the wide case (its own standoff: it does not tuck under the lip)
            kit.case_turn = args.wide
            build(kit, plate, *pose, vname="end", rot=0, out=args.out, spacer=args.spacer)
            return
        if args.spacer and args.pose is not None:
            # Out by the spacer, then up as far as the gap under the plate and the window allow
            pose = spacer_pose(kit, pose, vname, int(rot), args.spacer)
            log.info("Spacer %.1f mm: pose %s", args.spacer, pose)
            build(kit, plate, *pose, vname=vname, rot=int(rot), out=args.out, spacer=args.spacer)
            return
        build(kit, plate, *pose, vname=vname, rot=int(rot), out=args.out)
        return
    parts = kit.moving_parts()
    wedges, placements = {}, {}
    skipped = []
    for a in kp.angles:
        try:
            placements[a] = kit.place(a, parts)
        except RuntimeError as e:
            log.warning("Skipping %.0f deg: %s", a, e)
            skipped.append(a)
            continue
        wedges[a] = kit.build_wedge(a)
        log.info("Wedge %.0f deg: reference axis %.1f mm from the lip", a, placements[a])
    if not wedges:
        raise SystemExit("no wedge angle fits between the cover and the toolhead")
    self_check(kit, wedges, placements, plate, cradle)

    os.makedirs(args.out, exist_ok=True)
    tag = f"gap{kp.below_gap:.0f}_slope{kp.below_slope_deg:.0f}" + ("" if kp.drop == 0 else f"_drop{kp.drop:.0f}")
    files = {"kit_wall_plate.stl": Kit.print_back_down(plate, 0.0),
             "kit_cradle_universal.stl": kit.print_cradle(cradle)}
    for a, w in wedges.items():
        files[f"kit_wedge_{a:.0f}deg_{tag}.stl"] = kit.print_wedge(w)
    files.update(rail_coupon_files(kit))
    for name, shape in files.items():
        path = os.path.join(args.out, name)
        cq.exporters.export(shape, path, tolerance=0.02, angularTolerance=0.1)
        log.info("Wrote %s", path)

    if args.viewer:
        by_drop = {}
        for d in kp.viewer_drops:
            kit.set_drop(d)
            pl, wd = {}, {}
            for a in kp.angles:
                try:
                    pl[a] = kit.place(a, parts)
                except RuntimeError as e:
                    log.warning("Viewer: drop %.0f, %.0f deg skipped: %s", d, a, e)
                    continue
                wd[a] = kit.build_wedge(a)
            by_drop[d] = (wd, pl)
        write_viewer(kit, by_drop, plate, cradle, args.out)


def explorer_block(kit: Kit, names: Dict[str, str], out_dir: str) -> dict:
    """
    Data for the viewer's "Pose explorer": the case->world matrix at tilt 0 with the hinge
    axis on the lip face (axis_Y = 0, drop 0), plus the world point of that axis. The viewer poses
        world = Translate(0, dy, dz) * R_x(-a about axis) * m0_0 * Translate_case(-s, 0, 0)
    where s = t * (cradle_x1 - cradle_x0 - pad_w) is the camera shift up its own axis (the camera slides up its own axis; the viewer re-places the wedge pad on the cradle back
    at the case X whose world Z equals the rail centre, clamped to the cradle). It is asserted here against the real pose, fm._case_to_world, for several (a, axis_Y, drop).
    A positive drop hangs the camera lower, so dz = -drop (the mount frame is flipped for "below").
    """
    g = kit.g
    kit.set_drop(0.0)
    g.axis_Y = 0.0
    m0 = fm._case_to_world(g, 0.0)
    axis = g.to_world(cq.Workplane().add(cq.Vertex.makeVertex(0, g.axis_Y, g.axis_Z))).val().toTuple()
    for a, ay, drop in ((20.0, 0.0, 0.0), (45.0, 33.0, 0.0), (60.0, 12.5, 7.0), (85.0, 40.0, 15.0)):
        kit.set_drop(drop)
        g.axis_Y = ay
        shift = 0.0 if a < 30 else 0.7 * (g.cradle_x1 - g.cradle_x0 - kit.kp.pad_w)
        want = fm._matmul(fm._case_to_world(g, a), [1, 0, 0, -shift, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])
        trans = [1, 0, 0, 0, 0, 1, 0, ay, 0, 0, 1, -drop, 0, 0, 0, 1]
        got = fm._matmul(fm._matmul(trans, fm._matmul(fm._rot_x_about(axis, -a), m0)), [1, 0, 0, -shift, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])
        err = max(abs(x - y) for x, y in zip(want, got))
        log.debug("Explorer formula at a=%.0f axis_Y=%.1f drop=%.1f: max error %.2e", a, ay, drop, err)
        if err > 1e-6:
            raise RuntimeError(f"explorer pose formula disagrees with the CAD pose at a={a}, axis_Y={ay}, drop={drop}, shift={shift}")
    kit.set_drop(0.0)
    g.axis_Y = 0.0
    mp, kp = kit.mp, kit.kp
    tips = {}
    for vname, v in kit.variants.items():
        tip = v.place_exit(cq.Workplane().add(cq.Vertex.makeVertex(v.nozzle_l, 0, v.cable_z))).val().toTuple()
        tips[vname.replace("+", "p").replace("-", "m")] = list(tip)
    # Cradle-free mount (what --pose builds): thick-floor base and lid per variant,
    # already in the mount frame (outer floor at floor_bot), so the explorer poses them like the
    # cradle-held case. The nozzle tips move with the thicker floor.
    # The chosen pose: the final wedge is a world-fixed mesh the explorer shows when its
    # angle/dy/dz match the pick (the slide test's travel still feeds the status line's clicks)
    a0, dy0, dz0, s0 = kp.chosen_pose
    cv, crot = kp.chosen_case.rsplit(":", 1)
    kit.set_drop(-dz0)
    kit.shift, g.axis_Y = s0, dy0
    cp = kit.direct_params(cv)
    kit.half_w = cp.out_w / 2
    outer = [kit.to_mount_frame(x, int(crot)) for x in [case.build_base(cp), case.build_lid(cp)]
]
    sl = kit.setup_slide(a0, cv, int(crot), outer)
    slide = {"s_min": sl["s_min"], "s_max": sl["s_max"], "s_nom": s0, "angle": a0, "dy": dy0, "dz": dz0}
    # Shown at the chosen pose: the FINAL wedge (built into the case back, what --pose prints), not
    # the slide test's; and the bases below are the final's plain thick floor
    kit.slide = None
    for part, shape in {"wedge": kit.build_wedge(a0)}.items():
        fn = f"viewer_kit_final_{part}.stl"
        cq.exporters.export(shape, os.path.join(out_dir, fn), tolerance=0.02, angularTolerance=0.1)
        slide[part] = fn
    # The finals the explorer can show: the wedge straight on the plate, and with the spacer
    # (Charles, 2026-12-03), each a world-fixed wedge (+ spacer) at its own pose
    picks, final_plate = [], names["plate"]
    for sp in (0.0, kp.spacer_variant_t):
        (a1, dy1, dz1, s1), _ = final_pose(kit, cv, int(crot), sp)
        kit.slide = None
        kit.set_drop(-dz1)
        kit.shift, g.axis_Y = s1, dy1
        kit.half_w = cp.out_w / 2
        kit.spacer_t = kit.rail_y = sp
        tag = f"_spacer{sp:g}" if sp else ""
        meshes = {"wedge": kit.build_wedge(a1)}
        if sp:
            meshes["spacer"] = kit.build_spacer()
        fns = []
        for part, shape in meshes.items():
            fn = f"viewer_kit_final_{part}{tag}.stl"
            cq.exporters.export(shape, os.path.join(out_dir, fn), tolerance=0.02, angularTolerance=0.1)
            fns.append(fn)
        if kit.is_shoe and not sp:
            fn = "viewer_kit_final_plate.stl"
            cq.exporters.export(kit.build_shoe_plate(), os.path.join(out_dir, fn), tolerance=0.02, angularTolerance=0.1)
            final_plate = fn
        picks.append({"label": f"Final mount + {sp:g} mm spacer" if sp else "Final mount (wedge on the plate)",
                      "spacer": sp, "angle": a1, "dy": dy1, "dz": dz1, "shift": s1, "files": fns})
        kit.spacer_t = kit.rail_y = 0.0
    kit.set_drop(0.0)
    kit.shift, g.axis_Y = 0.0, 0.0
    direct = {}
    for vname in kit.variants:
        p = kit.direct_params(vname)
        vtag = vname.replace("+", "p").replace("-", "m")
        solids = [kit.to_mount_frame(kit.build_direct_base(vname)).val()]
        meshes = {"base": cq.Workplane().add(cq.Compound.makeCompound(solids)), "lid": kit.to_mount_frame(case.build_lid(p))}
        direct[vtag] = {}
        for part, shape in meshes.items():
            fn = f"viewer_kit_direct_{vtag}_{part}.stl"
            cq.exporters.export(shape, os.path.join(out_dir, fn), tolerance=0.05, angularTolerance=0.2)
            direct[vtag][part] = fn
        tip = p.place_exit(cq.Workplane().add(cq.Vertex.makeVertex(p.nozzle_l, 0, p.cable_z)))
        tips[vtag] = list(kit.to_mount_frame(tip).val().toTuple())
    kit.slide, kit.half_w = None, None
    w = kit.direct_params("end").out_w / 2           # the cradle-free wedge is case-wide
    return {"m0": m0, "axis": list(axis), "cradle_x0": g.cradle_x0, "cradle_x1": g.cradle_x1,
            "floor_bot": g.floor_bot, "pad_x": kp.pad_w, "pad_y": 2 * w,
            "plate_t": mp.plate_t, "face_x": w,
            "face_z": [kit.rail_c - kit.rail_top_w / 2 - 2.0, kit.rail_c + kit.rail_top_w / 2 + 2.0],
            "slab": {"x": g.plate_x1, "y": mp.plate_t + kp.rail_h, "z": mp.plate_h},
            "nozzle_tips": tips, "plate": final_plate, "cradle": names["cradle"],
            "slope": kp.below_slope_deg, "gap": kp.below_gap, "toolhead": [kp.toolhead_dy - kp.toolhead_margin, kp.toolhead_dz - kp.toolhead_margin],
            "window_z": kp.window_z - kp.window_margin, "direct": direct,
            "chosen": {"angle": a0, "dy": dy0, "dz": dz0, "shift": s0, "case": kp.chosen_case}, "slide": slide,
            "picks": picks}


def write_viewer(kit: Kit, by_drop, plate, cradle, out: str) -> None:
    """
    Viewer data: shared meshes (plate, cradle, 3 case variants) plus one wedge
    per angle, and one config per angle x case variant x way round. Each config
    carries the case->world matrix M0 at its angle (no tilt slider: fixed).
    """
    g = kit.g
    # Display meshes only: the kit and explorer views show the case from outside, so they skip the
    # engraved labels inside it (dense text meshes would push the page past its size limit)
    print_variants, print_cradle_variants = kit.variants, kit.cradle_variants
    kit.variants = {k: replace(v, model_label=()) for k, v in print_variants.items()}
    kit.cradle_variants = {k: replace(v, model_label=()) for k, v in print_cradle_variants.items()}
    try:
        _write_viewer(kit, by_drop, plate, cradle, out)
    finally:
        kit.variants, kit.cradle_variants = print_variants, print_cradle_variants


def _write_viewer(kit: Kit, by_drop, plate, cradle, out: str) -> None:
    """write_viewer's body, run with label-free display variants."""
    g = kit.g
    files = {"plate": plate, "cradle": cradle}
    for vname, v in kit.cradle_variants.items():       # shown in the cradle: the plain lid (see Kit.__init__)
        base = case.build_base(v).val()
        solids = [base]
        files[f"case_{vname}_base"] = cq.Workplane().add(cq.Compound.makeCompound(solids))
        files[f"case_{vname}_lid"] = case.build_lid(v)
    for d, (wd, _) in by_drop.items():
        for a, w in wd.items():
            files[f"wedge_{a:.0f}_d{d:.0f}"] = w
    names = {}
    for k, shape in files.items():
        fn = f"viewer_kit_{k.replace('+', 'p').replace('-', 'm')}.stl"
        cq.exporters.export(shape, os.path.join(out, fn), tolerance=0.05, angularTolerance=0.2)
        names[k] = fn
    def exit_label(vname: str, rot: int, angle: float) -> str:
        """Where the cable leaves, measured: pose the nozzle tip and compare with the lens."""
        v = kit.variants[vname]
        tip = v.place_exit(cq.Workplane().add(cq.Vertex.makeVertex(v.nozzle_l, 0, v.cable_z)))
        tip = tip.rotate((0, 0, 0), (0, 0, 1), rot)
        p_ = g.to_world(g.pose(tip, angle)).val().toTuple()
        lens = g.to_world(g.pose(cq.Workplane().add(cq.Vertex.makeVertex(0, 0, 0)), angle)).val().toTuple()
        vert = "top" if p_[2] > lens[2] else "bottom"
        if vname == "end":
            return f"{vert} end"
        return f"{vert} corner, {'+X' if p_[0] > lens[0] else '-X'} side"

    configs = {}
    for d, (wd, placements) in by_drop.items():
      kit.set_drop(d)
      for a in wd:
        g.axis_Y = placements[a]
        m0 = fm._case_to_world(g, a)
        low = min(g.to_world(g.pose(p, a)).val().BoundingBox().zmin for p in kit.moving_parts())   # cradle + every case envelope
        for vname in kit.variants:
            for rot in (0, 180):
                key = f"w{a:.0f}_d{d:.0f}_{vname}_{rot}".replace("+", "p").replace("-", "m")
                configs[key] = {
                    "label": f"Wedge {a:.0f}° · cable {exit_label(vname, rot, a)}",
                    "angle": a, "m0": m0, "case_rot": rot,
                    "fixed": [names["plate"], names[f"wedge_{a:.0f}_d{d:.0f}"]], "cradle": names["cradle"],
                    "drop": d, "lowest_z": low,
                    "case_base": names[f"case_{vname}_base"], "case_lid": names[f"case_{vname}_lid"],
                    "upside_down": rot == 180, "slope": kit.kp.below_slope_deg, "gap": kit.kp.below_gap,
                    "toolhead": [kit.kp.toolhead_dy, kit.kp.toolhead_dz],
                    "plate_h": kit.mp.plate_h, "axis_from_wall": placements[a]}
    configs["_explorer"] = explorer_block(kit, names, out)
    names.update({f"direct_{v}_{k}": fn for v, d in configs["_explorer"]["direct"].items() for k, fn in d.items()})
    names["slide_wedge"] = configs["_explorer"]["slide"]["wedge"]
    names["final_plate"] = configs["_explorer"]["plate"]
    for i, pk in enumerate(configs["_explorer"]["picks"]):
        for fn in pk["files"]:
            names[f"pick{i}_{fn}"] = fn
    with open(os.path.join(out, "viewer_kit.json"), "w") as f:
        json.dump({"files": sorted(set(names.values())), "configs": configs}, f, indent=1)
    log.info("Wrote viewer kit data: %d configs, %d meshes", len(configs), len(names))


if __name__ == "__main__":
    main()
