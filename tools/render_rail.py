"""
Rail fit review renders (issue #12), world frame (X along the wall, Y into the printer, Z up):

  rail_fit_section.png   across the rail at the coupon's middle: plate + rail and the design-clearance slot block
  rail_fit_mouth.png     along the rail through its centre: tapered rail entry and the flared slot mouths
  rail_coupon_iso.png    the coupon pieces as printed (plate back down, slot blocks on their -X face)
"""
import argparse
import logging
import os
import sys

R = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path[:0] = [R + "/cad", R + "/tools"]
import u1_wedge_kit as uk  # noqa: E402
import render_previews as rp  # noqa: E402

log = logging.getLogger("render_rail")


def main() -> None:
    """Build the rail coupon and write the three rail fit renders."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "WARNING"))
    args = ap.parse_args()
    logging.basicConfig(level=args.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s")
    kit = uk.Kit(uk.KitParams())
    kp = kit.kp
    rail_piece, blocks = kit.build_rail_coupon()
    block = blocks[kp.rail_clear]
    # Slide the design block onto the coupon rail, past the tapered entry
    seated = block.translate((kp.rail_coupon_l / 2, 0, 0))
    out = R + "/docs/renders"
    layers = [rp.Layer("plate", rail_piece.val()), rp.Layer("mount", seated.val())]
    rp.render_section(layers, "x", kp.rail_coupon_l / 2,
                      f"Rail in the slot, {kp.rail_clear:.2f} mm clearance normal to every face "
                      f"(the old 0.2 sideways shift left 0.14 on the flanks)", out + "/rail_fit_section.png")
    rp.render_section(layers, "y", kit.mp.plate_t + kp.rail_h / 2,
                      f"Along the rail: {kp.rail_tip:g} mm tapered entry (-X), {kp.rail_lead_in:g} mm flared slot mouths",
                      out + "/rail_fit_mouth.png")
    shown = [rp.Layer("plate", uk.Kit.print_back_down(rail_piece, 0.0).val())]
    for i, (clear, b) in enumerate(blocks.items()):
        shown.append(rp.Layer("mount", kit.print_wedge(b).translate((40 + 26 * i, 0, 0)).val()))
    rp.render_iso(shown, "Rail coupon as printed: rail piece + slot blocks 0.25 / 0.35 / 0.45 (1 / 2 / 3 notches)",
                  out + "/rail_coupon_iso.png", elev=35, azim=-60)
    print("wrote", out)


if __name__ == "__main__":
    main()
