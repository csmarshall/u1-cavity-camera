"""
TPU hold-down pad coupon: judge how soft each pad style is before committing the lid to one.

A rigid strip carrying three 20 mm ledges with the lid's own cross-section (ledge band width,
TPU rivet-chain anchor: holds with no adhesion, so any shell filament works), each with a 95A TPU pad, as one 3MF object for Snapmaker Orca (PC-GF filament 1,
TPU filament 2). Printed strip down, ledges and pads up (as the lid prints). Notches on the strip's
edge: 1 = A, 2 = B, 3 = C.
  A  solid pad, as the lid has now (reference)
  B  the same pad printed hollow: per-part Orca settings, 1 wall, 0 % infill, no top/bottom layers
  C  finger comb: thin blades leaning 45 deg along the ledge, each bending over a part on its own
Writes stl/tpu_pad_coupon.3mf and a render docs/renders/tpu_pad_coupon.png.
"""
import argparse
import dataclasses
import logging
import os
import sys

R = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path[:0] = [R + "/cad", R + "/tools"]
import cadquery as cq  # noqa: E402
import elp_16mp_case as case  # noqa: E402
import multipart_3mf  # noqa: E402
import render_previews as rp  # noqa: E402

log = logging.getLogger("tpu_coupon")

SEG_L = 20.0            # ledge length per variant
SEG_GAP = 6.0           # between ledges
STRIP_T = 2.0           # PC-GF strip thickness
LEDGE_H = 2.6           # rigid ledge height above the strip (room for the TPU anchor + 0.8 floor)
HOLLOW = {"wall_loops": "1", "sparse_infill_density": "0%", "top_shell_layers": "0", "bottom_shell_layers": "0"}


def build(p: case.Params):
    """(strip, [pad A, pad B, pad C]) in print orientation, strip on the bed, built with the lid's own
    pad and anchor code (case._tpu_pad_body, case._tpu_anchor) so the coupon tests what the lid gets."""
    w = p.ledge_w + p.ledge_gusset                  # the lid's ledge band width
    pad_h = p.tpu_pad_h + p.tpu_preload             # the lid's pad height
    yc = 0.0
    total = 3 * SEG_L + 4 * SEG_GAP
    strip = case._box(0, total, -w / 2 - 3, w / 2 + 3, 0, STRIP_T)
    pads = []
    z_pad = STRIP_T + LEDGE_H
    for i, style in enumerate(("solid", "solid", "comb")):
        q = dataclasses.replace(p, tpu_pad_style=style)
        x0 = SEG_GAP + i * (SEG_L + SEG_GAP)
        x1 = x0 + SEG_L
        anchor = case._tpu_anchor(q, yc, x0, x1, z_pad, up=-1)
        strip = strip.union(case._box(x0, x1, -w / 2, w / 2, STRIP_T - 0.01, z_pad).cut(anchor))
        # notches on the -Y edge: 1, 2, 3
        for n in range(i + 1):
            xn = x0 + 2 + 1.6 * n
            strip = strip.cut(case._box(xn, xn + 0.8, -w / 2 - 3.1, -w / 2 - 2.2, -0.1, STRIP_T + 0.1))
        pads.append(case._tpu_pad_body(q, x0, x1, -w / 2, w / 2, z_pad, z_pad + pad_h).union(anchor))
    return strip, pads


def main() -> None:
    """Build the coupon, check it, write the 3MF and a render."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"))
    args = ap.parse_args()
    logging.basicConfig(level=args.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s")
    p = case.Params()
    strip, pads = build(p)
    for name, part in [("strip", strip)] + [(f"pad {c}", q) for c, q in zip("ABC", pads)]:
        if len(part.solids().vals()) != 1 or not part.val().isValid():
            raise RuntimeError(f"{name} is not a single valid solid")
        v = sum(s.Volume() for s in part.intersect(strip).solids().vals()) if name != "strip" else 0
        if v > 1e-6:
            raise RuntimeError(f"{name} overlaps the strip ({v:.3f} mm^3)")
        # Same interlock proof as the lid: nudged away from the strip (+Z as printed) or sideways,
        # each pad must run into rigid material, so it holds with no adhesion at all
        for d in [(0, 0, 0.3), (0.3, 0, 0), (-0.3, 0, 0), (0, 0.3, 0), (0, -0.3, 0)] if name != "strip" else []:
            if sum(s_.Volume() for s_ in part.translate(d).intersect(strip).solids().vals()) < 1e-3:
                raise RuntimeError(f"{name} is not interlocked: free to move {d}")
    out = os.path.join(R, "stl", "tpu_pad_coupon.3mf")
    multipart_3mf.write(out, "TPU pad coupon", [("strip (rigid)", strip, 1), ("A solid (TPU)", pads[0], 2),
                                                ("B hollow (TPU)", pads[1], 2, HOLLOW), ("C comb (TPU)", pads[2], 2)])
    rp.render_iso([rp.Layer("lid", strip.val())] + [rp.Layer("TPU pad", q.val()) for q in pads],
                  "TPU pad coupon as printed: A solid, B hollow (slicer), C comb (notches 1/2/3)",
                  os.path.join(R, "docs", "renders", "tpu_pad_coupon.png"), elev=30, azim=-70)
    print("wrote", out)


if __name__ == "__main__":
    main()
