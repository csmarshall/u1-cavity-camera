#!/usr/bin/env python3
"""
Render iso and section PNG previews of the case parts for visual review.

The interference checks in elp_16mp_case.self_check() cannot catch geometry
that is valid but looks wrong, so every new feature gets looked at.

Why not cadquery's SVG exporter: it picks an arbitrary in-plane rotation for
each projection direction and scales from the 3D bounding box, so side views
come out rotated, tiny and with no way to tell handedness. Here:
  - iso views are z-buffered VTK renders (VTK ships with cadquery) with a
    labelled X/Y/Z triad, so orientation and handedness are visible in the
    picture itself;
  - sections are exact planar cuts (solid intersected with a plane face),
    plotted in true world coordinates on labelled 2D axes. No camera transform
    is involved, so a section cannot be mirrored by the renderer.

Usage:
    python3 tools/render_previews.py [--out docs/renders] [--only NAME ...] [--log-level DEBUG]
"""
import argparse
import logging
import math
import os
import sys
from dataclasses import dataclass
from typing import Callable, Dict, List, Sequence, Tuple

import cadquery as cq
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import vtk  # noqa: E402  (ships with cadquery)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad"))
import elp_16mp_case as case  # noqa: E402
import u1_front_mount as mount  # noqa: E402

log = logging.getLogger("render_previews")

MESH_TOL = 0.05              # tessellation tolerance, mm
FIG_W_IN, FIG_DPI = 12.0, 130
ISO_ELEV, ISO_AZIM = 28.0, -60.0   # camera above, in front of the -Y face, +X end to the right
ISO_PX_W, ISO_PX_H = 1600, 900
PART_COLOURS = {"base": "#4f81bd", "lid": "#e0a040", "module": "#59a14f", "mount": "#b05fa0",
                "cable": "#222222", "cover": "#9fd7ff", "TPU pad": "#3fbf9f", "cradle": "#8a8a8a", "fov": "#e04b4b",
                "bolt + nut": "#c8b020"}


def _crop_ledge(p):
    """Box round the lid's +Y hold-down ledge, board top to lid underside, for close-up sections."""
    x0, x1 = p.ledge_xs[0][0] - 1, p.ledge_xs[-1][1] + 1
    return case._box(x0, x1, 0, p.cav_w / 2 + 3, p.z_pcb_bottom - 0.5, p.base_h + p.lid_t + 0.5)


@dataclass
class Layer:
    """One part to draw: its solid, a legend name and an alpha."""
    name: str
    shape: cq.Shape
    alpha: float = 1.0


def _tessellate(shape: cq.Shape) -> List[List[Tuple[float, float, float]]]:
    """Triangles of a shape as lists of (x, y, z) tuples."""
    verts, tris = shape.tessellate(MESH_TOL, 0.2)
    pts = [v.toTuple() for v in verts]
    return [[pts[a], pts[b], pts[c]] for a, b, c in tris]


def _vtk_colour(hex_colour: str) -> Tuple[float, float, float]:
    """'#rrggbb' to a VTK 0..1 RGB tuple."""
    h = hex_colour.lstrip("#")
    return tuple(int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4))  # type: ignore[return-value]


def render_iso(layers: Sequence[Layer], title: str, path_png: str,
               elev: float = ISO_ELEV, azim: float = ISO_AZIM) -> None:
    """
    Z-buffered shaded 3D view (VTK offscreen) with feature edges and an X/Y/Z triad.

    Camera sits at (elev, azim) about the bounding-box centre, Z up. With the
    defaults it looks from above the -Y face, so +X runs to the right; the
    labelled triad in the corner makes handedness checkable in the image.
    """
    renderer = vtk.vtkRenderer()
    renderer.SetBackground(1.0, 1.0, 1.0)
    lo, hi = [1e9] * 3, [-1e9] * 3
    for layer in layers:
        poly = layer.shape.toVtkPolyData(MESH_TOL, 0.2, normals=True)
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(poly)
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*_vtk_colour(PART_COLOURS.get(layer.name, "#999999")))
        actor.GetProperty().SetOpacity(layer.alpha)
        renderer.AddActor(actor)
        edges = vtk.vtkFeatureEdges()
        edges.SetInputData(poly)
        edges.BoundaryEdgesOn(); edges.FeatureEdgesOn(); edges.SetFeatureAngle(30)
        edges.ManifoldEdgesOff(); edges.NonManifoldEdgesOff()
        edge_mapper = vtk.vtkPolyDataMapper()
        edge_mapper.SetInputConnection(edges.GetOutputPort())
        edge_mapper.ScalarVisibilityOff()
        edge_actor = vtk.vtkActor()
        edge_actor.SetMapper(edge_mapper)
        edge_actor.GetProperty().SetColor(0.1, 0.1, 0.1)
        edge_actor.GetProperty().SetLineWidth(1.5)
        renderer.AddActor(edge_actor)
        bb = layer.shape.BoundingBox()
        lo = [min(lo[0], bb.xmin), min(lo[1], bb.ymin), min(lo[2], bb.zmin)]
        hi = [max(hi[0], bb.xmax), max(hi[1], bb.ymax), max(hi[2], bb.zmax)]
        log.debug("Iso layer %s: %d cells", layer.name, poly.GetNumberOfCells())

    # Labelled triad at the -X/-Y/-Z corner of the bounding box
    triad_len = max(5.0, 0.12 * max(hi[i] - lo[i] for i in range(3)))
    axes = vtk.vtkAxesActor()
    axes.SetTotalLength(triad_len, triad_len, triad_len)
    axes.SetShaftTypeToCylinder(); axes.SetCylinderRadius(0.02)
    for cap in (axes.GetXAxisCaptionActor2D(), axes.GetYAxisCaptionActor2D(), axes.GetZAxisCaptionActor2D()):
        cap.GetTextActor().SetTextScaleModeToNone()
        cap.GetCaptionTextProperty().SetColor(0, 0, 0)
        cap.GetCaptionTextProperty().SetFontSize(16)
        cap.GetCaptionTextProperty().ShadowOff(); cap.GetCaptionTextProperty().ItalicOff()
    triad_at = (lo[0] - 1.5 * triad_len, lo[1], lo[2])
    transform = vtk.vtkTransform(); transform.Translate(*triad_at)
    axes.SetUserTransform(transform)
    renderer.AddActor(axes)

    centre = [(lo[i] + hi[i]) / 2 for i in range(3)]
    e, a = math.radians(elev), math.radians(azim)
    view_dir = (math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e))
    cam = renderer.GetActiveCamera()
    cam.SetFocalPoint(*centre)
    cam.SetPosition(*[centre[i] + 500 * view_dir[i] for i in range(3)])
    cam.SetViewUp(0, 0, 1)
    cam.SetParallelProjection(True)
    renderer.ResetCamera()
    cam.Zoom(1.15)

    text = vtk.vtkTextActor()
    text.SetInput(f"{title}  [{', '.join(layer.name for layer in layers)}]  elev {elev:.0f}, azim {azim:.0f}")
    text.GetTextProperty().SetColor(0, 0, 0); text.GetTextProperty().SetFontSize(20)
    text.SetDisplayPosition(15, 15)
    renderer.AddViewProp(text)

    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    window.AddRenderer(renderer)
    window.SetSize(ISO_PX_W, ISO_PX_H)
    window.SetMultiSamples(8)
    window.Render()
    grab = vtk.vtkWindowToImageFilter()
    grab.SetInput(window); grab.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(path_png); writer.SetInputConnection(grab.GetOutputPort()); writer.Write()
    window.Finalize()
    log.info("Rendered %s", path_png)


def _plane_face(axis: str, at: float) -> cq.Face:
    """A large planar face normal to world X or Y at the given coordinate."""
    if axis == "x":
        return cq.Face.makePlane(1000, 1000, cq.Vector(at, 0, 0), cq.Vector(1, 0, 0))
    return cq.Face.makePlane(1000, 1000, cq.Vector(0, at, 0), cq.Vector(0, 1, 0))


def render_section(layers: Sequence[Layer], axis: str, at: float, title: str, path_png: str) -> None:
    """
    Exact planar section through each layer, filled, in world coordinates.

    axis="y": the XZ plane at Y=at; screen right is +X (seen from -Y).
    axis="x": the YZ plane at X=at; screen right is +Y (seen from +X).
    """
    u_idx = 0 if axis == "y" else 1
    u_name = "X" if axis == "y" else "Y"
    fig, ax = plt.subplots(figsize=(FIG_W_IN, FIG_W_IN * 0.45))
    plane = _plane_face(axis, at)
    for layer in layers:
        cut = layer.shape.intersect(plane)
        faces = cut.Faces()
        colour = PART_COLOURS.get(layer.name, "#999999")
        for face in faces:
            for tri in _tessellate(face):
                ax.fill([v[u_idx] for v in tri], [v[2] for v in tri], color=colour,
                        alpha=layer.alpha, linewidth=0)
            for edge in face.Edges():
                pts = [edge.positionAt(t / 40).toTuple() for t in range(41)]
                ax.plot([q[u_idx] for q in pts], [q[2] for q in pts], color="black", linewidth=0.6)
        ax.plot([], [], color=colour, linewidth=8, label=layer.name)
        log.debug("Section %s=%.2f layer %s: %d faces", axis.upper(), at, layer.name, len(faces))
    ax.set_aspect("equal")
    ax.grid(True, linewidth=0.3, alpha=0.5)
    ax.set_xlabel(f"{u_name} (mm)"); ax.set_ylabel("Z (mm)")
    ax.set_title(f"{title}\nsection plane {axis.upper()} = {at:.2f} mm")
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=8, borderaxespad=0.0)   # outside: never hides geometry
    fig.tight_layout()
    fig.savefig(path_png, dpi=FIG_DPI)
    plt.close(fig)
    log.info("Rendered %s", path_png)


def views(p: case.Params, base_part: cq.Workplane = None) -> Dict[str, Callable[[str], None]]:
    """
    Named views; each takes the output PNG path and renders it. `base_part` (case frame) replaces
    the plain base: main() passes the final's case with the wedge built into its back.
    """
    base = (case.build_base(p) if base_part is None else base_part).val()
    lid = case.build_lid(p).val()
    module = case.mock_module(p).val()
    hook_cable_end = p.hooks()[1]
    cable = case.mock_cable(p).val()
    cover = [Layer("cover", case.mock_protector(p).val(), 0.45)] if p.lens_ring else []
    asm = [Layer("base", base), Layer("lid", lid), Layer("module", module)] + cover
    cable_layers = asm + [Layer("cable", cable)]
    c_base, c_lid = case.build_coupon(p, case.build_base(p), case.build_lid(p))
    coupon_base_print = c_base.val()
    # Same flip as the STL export, then park the lid beside the base on the bed
    coupon_lid_print = (c_lid.translate((0, 0, -(p.base_h + p.lid_t))).rotate((0, 0, 0), (1, 0, 0), 180)
                        .translate((0, p.out_w + 6, 0)).val())
    g = mount.Geometry(p, mount.MountParams())
    plate_w, cradle_c = mount.build_plate(g).val(), mount.build_cradle(g)
    case_parts = [base, lid]

    def mount_layers(tilt: float, with_fov: bool = False) -> list:
        """Plate fixed; cradle and case posed at `tilt` degrees down."""
        layers = [Layer("mount", plate_w), Layer("cradle", g.pose(cradle_c, tilt).val())]
        names = ["base", "lid", "base"]
        for name, part in zip(names, case_parts):
            layers.append(Layer(name, g.pose(cq.Workplane().add(part), tilt).val()))
        if with_fov:
            fov = case.build_fov_pyramid(p, p.stream_aspect_w, p.stream_aspect_h)
            layers.append(Layer("fov", g.pose(fov, tilt).val(), 0.2))
        return layers

    knuckle_x = sum(g.knuckle_spans()["cradle"][1]) / 2
    gb = mount.Geometry(p, mount.MountParams(mount_side="below"))
    plate_b, cradle_b = mount.build_plate(gb), mount.build_cradle(gb)

    def below_layers(tilt: float) -> list:
        """Below mode in the world frame: plate flipped, camera hanging under it."""
        layers = [Layer("mount", gb.to_world(plate_b).val()),
                  Layer("cradle", gb.to_world(gb.pose(cradle_b, tilt)).val())]
        for name, part in zip(["base", "lid", "base"], case_parts):
            layers.append(Layer(name, gb.to_world(gb.pose(cq.Workplane().add(part), tilt)).val()))
        return layers

    # "below" world = mount frame turned 180 deg about Y, which mirrors X
    knuckle_xb = -sum(gb.knuckle_spans()["cradle"][1]) / 2
    wedge_print = mount.print_orient_plate(mount.build_wedge_mount(g, 45.0)).val()
    snap = p.closure == "snap"
    closure_views = {
        # Cable-end hook: pocket, release window, barb engagement
        "section_hook": lambda out: render_section(
            asm, "y", hook_cable_end["y"], "Snap hooks: pocket, window, barb", out),
        # Snap coupon in print orientation: base upright, lid outer face down, side by side
        "coupon_print_iso": lambda out: render_iso(
            [Layer("base", coupon_base_print), Layer("lid", coupon_lid_print)],
            "Snap test coupon, as printed (both on the bed, no supports)", out),
    } if snap else {
        # Through one lid through-bolt: clearance hole in lid and end block, nut pocket in the back
        "section_screw": lambda out: render_section(
            asm, "y", p.screw_pts[0][1], f"Lid through-bolts: M3 x {p.lid_screw_l:g} button head on the lid, nut in a hex pocket in the case back", out),
    }
    return {
        # Hinge and landscape mount views were retired (dead end); the portrait-below
        # test kit is shown live in the viewer. Old renders: docs/renders/archive/.
        "base_iso": lambda out: render_iso([Layer("base", case.print_base(p, cq.Workplane().add(base)).val())],
                                           "Case (wedge built in), as printed: open side down", out),
        "lid_iso": lambda out: render_iso([Layer("lid", lid)],
                                          f"Lid, assembled orientation ({'hooks' if snap else 'ledges'} down)",
                                          out, elev=-25),
        "assembly_iso": lambda out: render_iso([Layer("base", base), Layer("lid", lid, 0.55)] + cover,
                                               "Assembly, with a stand-in lens protector (translucent)", out),
        # Cable axis: bore, open-top slot, nozzle ridges, bay, stop nubs
        "section_cable_axis": lambda out: render_section(
            cable_layers, *cable_axis_plane(p), "Cable axis: bore and nozzle split at the lid seam (base half + lid half), cable", out),
        "section_nozzle_end": lambda out: render_section(
            cable_layers, *nozzle_collar_plane(p), "Nozzle collar: base half + lid half around the cable", out),
        "cable_end_iso": lambda out: render_iso(
            [Layer("base", base), Layer("lid", lid, 0.5)],
            "Cable end: nozzle split at the lid seam, half on the base, half on the lid", out, elev=30, azim=-35),
        **closure_views,
        "size_mockup_iso": lambda out: render_iso(
            [Layer("mount", case.build_size_mockup(p).val())],
            "Size mockup, as printed (lens face up): outside shape of the assembled case", out),
        # Through the lens: rails, PCB seat, cone window
        "section_lens": lambda out: render_section(
            asm, "x", p.lens_x, "Lens: rails, PCB seat, FOV cone", out),
        "section_hold_down": lambda out: render_section(
            asm + [Layer("TPU pad", case.build_tpu_pads(p).val())], "x", (p.ledge_xs[0][0] + p.ledge_xs[0][1]) / 2,
            f"Hold-down: rigid ledges stop {p.tpu_pad_h:g} mm above the board, co-printed TPU pads squeeze "
            f"{p.tpu_preload:g} mm onto its edges", out),
        # Along the +Y ledge band's centre, cropped to the ledge: TPU necks + spine locked under the
        # rigid bridges, comb blades leaning along the ledge onto the board
        "section_tpu_anchor": lambda out: render_section(
            [Layer(l.name, l.shape.intersect(_crop_ledge(p).val()), l.alpha) for l in asm]
            + [Layer("TPU pad", case.build_tpu_pads(p).intersect(_crop_ledge(p)).val())], "y",
            sum(case._ledge_band(p, 1)) / 2,
            "TPU pad anchor, along the ledge: TPU necks + spine run under rigid bridges (holds with no "
            f"adhesion), {p.tpu_pad_style} pad onto the board", out),
        "section_lens_long": lambda out: render_section(
            asm, "y", p.lens_y, f"Lens, along the case: lid cut straight through at r={p.lens_clear_r:.1f}, ledges stop there", out),
        "lid_label_underside": lambda out: render_iso(
            [Layer("lid", lid)], "Lid underside: camera model + TOP engraved between the ledges (reads from inside)",
            out, elev=-80, azim=-90),
        "case_label_floor": lambda out: render_iso(
            [Layer("base", base)], "Case floor: camera model + CASE engraved under the board (reads from above)",
            out, elev=80, azim=-90),
        "lid_ring_top": lambda out: render_iso(
            [Layer("lid", lid)] + cover, f"Lid top: D{p.lens_ring_d:.2f} ring replica (iPhone 17 Pro), {p.ring_skirt_w:g} mm skirt groove, "
            f"head D{2 * p.ring_head_r:.1f}", out, elev=60, azim=-60),
    }


def cable_axis_plane(p: case.Params):
    """(axis, offset) of the section plane along the cable: end exit runs along X, side exits along Y."""
    return ("x", p.exit_x) if p.cable_exit == "side_end" else ("y", p.cable_y)


def nozzle_collar_plane(p: case.Params):
    """(axis, offset) of the section plane across the nozzle collar, just outside the wall."""
    if p.cable_exit == "side_end":
        return "y", p.cable_side * (p.out_w / 2 + p.nozzle_collar_l / 2)
    return "x", p.out_x1 + p.nozzle_collar_l / 2


def final_case():
    """The final mount's case params and its case-with-wedge (case frame), at KitParams.chosen_*."""
    import u1_wedge_kit as uk
    kp = uk.KitParams()
    kit = uk.Kit(kp)
    a, dy, dz, s = kp.chosen_pose
    vname, rot = kp.chosen_case.rsplit(":", 1)
    kit.slide = None
    kit.set_drop(-dz)
    kit.shift = s
    kit.g.axis_Y = dy
    p = kit.direct_params(vname)
    kit.half_w = p.out_w / 2
    body, _ = uk.build_case_wedge(kit, vname, int(rot), a)
    return p, body


def main() -> None:
    """Build the final mount's case (KitParams.chosen_*) and write the preview PNGs."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="docs/renders", help="output directory for PNGs")
    ap.add_argument("--only", nargs="*", help="render only these view names")
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"),
                    choices=["DEBUG", "INFO", "WARNING", "ERROR"])
    args = ap.parse_args()
    logging.basicConfig(level=args.log_level,
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
                        datefmt="%Y-%m-%dT%H:%M:%S%z")
    p, body = final_case()
    case.validate(p)
    os.makedirs(args.out, exist_ok=True)
    for name, render in views(p, body).items():
        if args.only and name not in args.only:
            continue
        render(os.path.join(args.out, f"{name}.png"))


if __name__ == "__main__":
    main()
