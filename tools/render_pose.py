"""
Section + iso of the mount (plate, wedge, thick-floor case) with the cover, toolhead and window keep-outs (world).
Default: the slide TEST mount (wedge with detent tongue), sections at both slide-travel ends and the nominal shift.
--final: the FINAL mount at SHIFT (what --pose prints: the wedge built into the case), a section, isos, and the print orientation.
POSE_CASE=VARIANT:0|180 picks the case (default KitParams.chosen_case).
"""
import argparse, os, sys, logging
R = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path[:0] = [R + "/cad", R + "/tools"]
import cadquery as cq
import elp_16mp_case as case
import u1_wedge_kit as uk
import render_previews as rp
ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("pose", type=float, nargs=4, metavar=("ANGLE", "DY", "DZ", "SHIFT"))
ap.add_argument("--final", action="store_true", help="render the keyed final instead of the slide test")
ap.add_argument("--spacer", type=float, default=0.0, help="with --final: the spacer between plate and wedge, mm")
ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "WARNING"))
args = ap.parse_args()
logging.basicConfig(level=args.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s")
a, dy, dz, s = args.pose
vname, rot = os.environ.get("POSE_CASE", uk.KitParams().chosen_case).rsplit(":", 1)
rot = int(rot)
kit = uk.Kit(uk.KitParams())
plate = kit.build_plate()
kit.set_drop(-dz); kit.shift = s; kit.g.axis_Y = dy
cp = kit.direct_params(vname)
kit.half_w = cp.out_w / 2
kit.spacer_t = kit.rail_y = args.spacer        # after the plate: its rail stays on the plate face
if args.final and kit.is_shoe:
    plate = kit.build_shoe_plate()             # the final's plate: one vertical rail
lid = case.build_lid(cp)
out = R + "/docs/renders"


def keepouts():
    return [rp.Layer("cover", kit.g.to_world(kit.g.cover()).intersect(uk._box(-40, 40, -40, 40, -80, 40)).val(), 0.35),
            rp.Layer("toolhead keep-out", kit.toolhead().intersect(uk._box(-40, 40, -40, 60, -80, 40)).val(), 0.35),
            rp.Layer("window keep-out", kit.window().intersect(uk._box(-40, 40, 0, 60, 0, 48)).val(), 0.35)]


if args.final:
    kit.slide = None
    body, wedge = uk.build_case_wedge(kit, vname, rot, a)
    L = [rp.Layer("base", kit.posed(kit.to_mount_frame(body, rot), a).val()), rp.Layer("plate", plate.val()),
         rp.Layer("lid", kit.posed(kit.to_mount_frame(lid, rot), a).val()),
         rp.Layer("cover", kit.posed(kit.to_mount_frame(case.mock_protector(cp), rot), a).val(), 0.45)]
    if args.spacer:
        L.insert(2, rp.Layer("mount", kit.build_spacer().val()))
    n_parts = len(L)
    tag = f"final_{a:g}_dy{dy:g}_dz{dz:g}_shift{s:g}" + (f"_spacer{args.spacer:g}" if args.spacer else "")
    sp_txt = f", {args.spacer:g} mm spacer (purple)" if args.spacer else ""
    # Exploded along the rails: each piece lifted off the one below (vertical foot-in-shoe joints)
    ex = [rp.Layer("plate", plate.val())]
    if args.spacer:
        ex.append(rp.Layer("mount", kit.build_spacer().translate((0, 0, 25)).val()))
    ex.append(rp.Layer("base", kit.posed(kit.to_mount_frame(body, rot), a).translate((0, 0, 50 if args.spacer else 25)).val()))
    rp.render_iso(ex, f"Joints, exploded up the rails{sp_txt}: vertical foot-in-shoe (slot closed at the top drops over the rail)",
                  out + f"/{tag}_joints_iso.png", elev=20, azim=-150)
    rp.render_section(L + keepouts(), "x", 0.0, f"Final mount {a:g} deg, dy {dy:g}, shift {s:g} mm, case {vname}:{rot}: "
                      f"centreline section (wedge built into the case){sp_txt}", out + f"/{tag}_section.png")
    rp.render_iso(L[:n_parts], f"Final mount {a:g} deg, dy {dy:g}, shift {s:g} mm, case {vname}:{rot}",
                  out + f"/{tag}_iso.png", elev=15, azim=-30)
    rp.render_iso(L[:n_parts] + keepouts(), f"Final mount from below: cable end vs the cover and toolhead keep-out",
                  out + f"/{tag}_below_iso.png", elev=-25, azim=-60)
    rp.render_iso([rp.Layer("base", case.print_base(cp, body).val())],
                  "Case with the wedge built in, as printed (lid seam on the bed)", out + f"/{tag}_print_iso.png",
                  elev=25, azim=-50)
    print("wrote", out)
    sys.exit(0)
outer = [kit.to_mount_frame(x, rot) for x in [case.build_base(cp), lid]]
sl = kit.setup_slide(a, vname, rot, outer)
wedge = kit.build_wedge(a)
base = kit.build_direct_base(vname)
import math
for label, shift in (("min", math.ceil(sl["s_min"])), ("nominal", s), ("max", math.floor(sl["s_max"]))):
    kit.shift = shift
    L = [rp.Layer("mount", wedge.val()), rp.Layer("plate", plate.val()),
         rp.Layer("base", kit.posed(kit.to_mount_frame(base, rot), a).val()),
         rp.Layer("lid", kit.posed(kit.to_mount_frame(lid, rot), a).val())]
    n_parts = len(L)
    L += [rp.Layer("cover", kit.g.to_world(kit.g.cover()).intersect(uk._box(-40, 40, -40, 40, -80, 40)).val(), 0.35),
          rp.Layer("toolhead keep-out", kit.toolhead().intersect(uk._box(-40, 40, -40, 60, -80, 40)).val(), 0.35),
          rp.Layer("window keep-out", kit.window().intersect(uk._box(-40, 40, 0, 60, 0, 48)).val(), 0.35)]
    rp.render_section(L, "x", 0.0, f"Slide at shift {shift:.1f} mm ({label}; travel {sl['s_min']:.1f}..{sl['s_max']:.1f}), "
                      f"{a:g} deg, dy {dy:g}: centreline section",
                      out + f"/pose_{a:g}_dy{dy:g}_dz{dz:g}_slide_{label}_section.png")
    if label == "nominal":
        rp.render_iso(L[:n_parts], f"Pose {a:g} deg, dy {dy:g}, camera shift {s:g} mm (slide test)",
                      out + f"/pose_{a:g}_dy{dy:g}_dz{dz:g}_shift{s:g}_iso.png", elev=15, azim=-30)
print("wrote", out)
