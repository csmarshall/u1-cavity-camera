"""
Section + iso of the mount (plate, wedge, thick-floor case) with the cover, toolhead and window keep-outs (world).
Default: the slide TEST mount (wedge with detent tongue), sections at both slide-travel ends and the nominal shift.
--final: the keyed FINAL mount at SHIFT (what --pose prints), one section, an iso and a cable-end close-up.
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
lid = case.build_lid(cp)
out = R + "/docs/renders"


def keepouts():
    return [rp.Layer("cover", kit.g.to_world(kit.g.cover()).intersect(uk._box(-40, 40, -40, 40, -80, 40)).val(), 0.35),
            rp.Layer("toolhead keep-out", kit.toolhead().intersect(uk._box(-40, 40, -40, 60, -80, 40)).val(), 0.35),
            rp.Layer("window keep-out", kit.window().intersect(uk._box(-40, 40, 0, 60, 0, 48)).val(), 0.35)]


if args.final:
    kit.slide = None
    wedge = kit.build_wedge(a)
    base = kit.build_direct_base(vname, kit.direct_key_xs(a), rot)
    L = [rp.Layer("mount", wedge.val()), rp.Layer("plate", plate.val()),
         rp.Layer("base", kit.posed(kit.to_mount_frame(base, rot), a).val()),
         rp.Layer("lid", kit.posed(kit.to_mount_frame(lid, rot), a).val())]
    if cp.use_cap:
        L.append(rp.Layer("cable", kit.posed(kit.to_mount_frame(case.build_cable_cap(cp), rot), a).val()))
    n_parts = len(L)
    tag = f"final_{a:g}_dy{dy:g}_dz{dz:g}_shift{s:g}"
    rp.render_section(L + keepouts(), "x", 0.0, f"Final mount {a:g} deg, dy {dy:g}, shift {s:g} mm, case {vname}:{rot}: "
                      "centreline section", out + f"/{tag}_section.png")
    # Close-up through the key screws (world X = 0 is the case's centre plane: screw axes and nut slots)
    c = wedge.val().BoundingBox()
    crop = uk._box(-30, 30, c.ymin - 2, c.ymax + 6, c.zmin - 2, c.zmax + 6)
    rp.render_section([rp.Layer(l.name, l.shape.intersect(crop.val())) for l in L[:3]], "x", 0.0,
                      f"Key joint: M3 x {kit.kp.key_screw_l:g} button heads from inside the case into nuts trapped in the wedge",
                      out + f"/{tag}_keys_section.png")
    rp.render_iso(L[:n_parts], f"Final mount {a:g} deg, dy {dy:g}, shift {s:g} mm, case {vname}:{rot}",
                  out + f"/{tag}_iso.png", elev=15, azim=-30)
    rp.render_iso(L[:n_parts] + keepouts(), f"Final mount from below: cable end vs the cover and toolhead keep-out",
                  out + f"/{tag}_below_iso.png", elev=-25, azim=-60)
    print("wrote", out)
    sys.exit(0)
outer = [kit.to_mount_frame(x, rot) for x in [case.build_base(cp), lid] + ([case.build_cable_cap(cp)] if cp.use_cap else [])]
sl = kit.setup_slide(a, vname, rot, outer)
wedge = kit.build_wedge(a)
base = kit.build_direct_base(vname)
import math
for label, shift in (("min", math.ceil(sl["s_min"])), ("nominal", s), ("max", math.floor(sl["s_max"]))):
    kit.shift = shift
    L = [rp.Layer("mount", wedge.val()), rp.Layer("plate", plate.val()),
         rp.Layer("base", kit.posed(kit.to_mount_frame(base, rot), a).val()),
         rp.Layer("lid", kit.posed(kit.to_mount_frame(lid, rot), a).val())]
    if cp.use_cap:
        L.append(rp.Layer("cable", kit.posed(kit.to_mount_frame(case.build_cable_cap(cp), rot), a).val()))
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
