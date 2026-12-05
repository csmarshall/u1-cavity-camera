"""
Parity check between the OpenSCAD port (scad/) and the CadQuery source of truth (cad/).

Both sides export an STL of the same part in the same frame; the check is the volume of their
symmetric difference relative to the CadQuery part's volume. A pass shows the OpenSCAD copy
reproduces the CadQuery geometry. It does NOT show either one fits the real board or printer:
that is what the CadQuery checks and the test prints are for.

Usable as a library (run_openscad, compare) or from the command line:

    python3 tools/scad_parity.py --scad scad/u1_camera_kit.scad --cq out/x.stl -D part='"lid"' -D phone='"iphone17pro"'
"""
import argparse
import logging
import os
import shutil
import subprocess
import tempfile
from dataclasses import dataclass

import manifold3d
import numpy as np
import trimesh

log = logging.getLogger("scad_parity")

OPENSCAD = shutil.which("openscad") or "/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD"
# Relative symmetric-difference volume a part may differ by. Curved faces are tessellated
# differently on each side (CadQuery's export tolerance vs OpenSCAD's $fa/$fs), which costs a
# fraction of a percent on these parts; a misplaced feature costs far more than this.
DEFAULT_TOLERANCE = 0.005


@dataclass
class Diff:
    """Volumes (mm^3) of the two parts and of what only one of them has."""
    vol_cq: float
    vol_scad: float
    only_cq: float
    only_scad: float
    sampled: bool = False      # estimated by point sampling (manifold3d could not read a mesh faithfully)

    @property
    def ratio(self) -> float:
        """Symmetric difference over the CadQuery part's volume."""
        return (self.only_cq + self.only_scad) / self.vol_cq


def _defines(defines: dict[str, str]) -> list[str]:
    out = []
    for k, v in defines.items():
        out += ["-D", f"{k}={v}"]
    return out


def run_openscad(scad: str, out_stl: str, defines: dict[str, str] | None = None, timeout: float = 900.0) -> None:
    """Render `scad` to `out_stl` with -D overrides (values are OpenSCAD literals: strings need their quotes)."""
    cmd = [OPENSCAD, "--backend=manifold", "--export-format=binstl", "-o", out_stl, *_defines(defines or {}), scad]
    log.debug("Running %s", " ".join(cmd))
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    if r.returncode != 0 or not os.path.exists(out_stl):
        raise RuntimeError(f"openscad failed ({r.returncode}):\n{r.stderr[-4000:]}")
    for line in r.stderr.splitlines():
        if "WARNING" in line or "ERROR" in line:
            log.warning("openscad: %s", line)


def _load(path: str) -> trimesh.Trimesh:
    """
    The STL as a mesh, refusing one a slicer would have to repair: every edge must join exactly two
    faces, consistently wound. (OpenSCAD emitted non-manifold edges where two cutters' edges coincided.)
    """
    m = trimesh.load(path, force="mesh")
    m.merge_vertices()
    if not m.is_watertight or not m.is_winding_consistent:
        _, counts = np.unique(m.edges_sorted, axis=0, return_counts=True)
        raise RuntimeError(f"{path} is not watertight: {int((counts == 1).sum())} open and "
                           f"{int((counts > 2).sum())} non-manifold edges")
    return m


def _as_manifold(m: trimesh.Trimesh) -> manifold3d.Manifold | None:
    """
    The mesh as a Manifold, or None when manifold3d does not read it faithfully: on some watertight
    OpenSCAD meshes with near-zero-area slivers it rebuilds a different solid (49 mm^3 short of the
    mesh's own signed volume on a case + wedge), which would make the boolean comparison meaningless.
    """
    out = manifold3d.Manifold(manifold3d.Mesh64(vert_properties=np.asarray(m.vertices, dtype=np.float64),
                                                tri_verts=np.asarray(m.faces, dtype=np.uint64)))
    if out.status() != manifold3d.Error.NoError:
        return None
    if abs(out.volume() - m.volume) > 1e-4 * abs(m.volume) + 1e-3:
        log.warning("manifold3d reads %.2f mm^3 of a %.2f mm^3 mesh; comparing by point sampling instead",
                    out.volume(), m.volume)
        return None
    return out


def _winding(m: trimesh.Trimesh, pts: np.ndarray, chunk: int = 256) -> np.ndarray:
    """Generalised winding number of each point (1 inside, 0 outside), summing every triangle's solid angle."""
    tri = m.triangles
    out = np.empty(len(pts))
    for i in range(0, len(pts), chunk):
        p = pts[i:i + chunk, None, None, :]
        a, b, c = (tri[None, :, k, :] - p[:, :, 0, :] for k in range(3))
        la, lb, lc = (np.linalg.norm(v, axis=-1) for v in (a, b, c))
        num = np.einsum("ijk,ijk->ij", a, np.cross(b, c))
        den = (la * lb * lc + np.einsum("ijk,ijk->ij", a, b) * lc + np.einsum("ijk,ijk->ij", b, c) * la
               + np.einsum("ijk,ijk->ij", c, a) * lb)
        out[i:i + chunk] = 2.0 * np.arctan2(num, den).sum(axis=1) / (4.0 * np.pi)
    return out


# Point samples for the fallback comparison. The bounding box of a kit part is ~80 000 mm^3, so each
# sample stands for ~0.5 mm^3: a 1-sigma noise of a few mm^3 on these parts, well under the 0.5% gate
SAMPLES = 160_000


def _sampled(a: trimesh.Trimesh, b: trimesh.Trimesh) -> tuple[float, float]:
    """(only in a, only in b) volumes, mm^3, estimated from uniform points in the two parts' joint bounding box."""
    lo = np.minimum(a.bounds[0], b.bounds[0])
    hi = np.maximum(a.bounds[1], b.bounds[1])
    pts = np.random.default_rng(0).uniform(lo, hi, size=(SAMPLES, 3))
    in_a, in_b = _winding(a, pts) > 0.5, _winding(b, pts) > 0.5
    cell = float(np.prod(hi - lo)) / SAMPLES
    return float((in_a & ~in_b).sum()) * cell, float((in_b & ~in_a).sum()) * cell


def compare(cq_stl: str, scad_stl: str) -> Diff:
    """Symmetric difference of two STLs, both in the same frame (exact booleans, or point sampling as a fallback)."""
    ma, mb = _load(cq_stl), _load(scad_stl)
    a, b = _as_manifold(ma), _as_manifold(mb)
    if a is not None and b is not None:
        d = Diff(vol_cq=a.volume(), vol_scad=b.volume(), only_cq=(a - b).volume(), only_scad=(b - a).volume())
    else:
        only_cq, only_scad = _sampled(ma, mb)
        d = Diff(vol_cq=ma.volume, vol_scad=mb.volume, only_cq=only_cq, only_scad=only_scad, sampled=True)
    log.debug("%s vs %s: cq %.1f, scad %.1f, only cq %.2f, only scad %.2f mm^3%s", cq_stl, scad_stl,
              d.vol_cq, d.vol_scad, d.only_cq, d.only_scad, " (sampled)" if d.sampled else "")
    return d


def check(cq_stl: str, scad: str, defines: dict[str, str], tolerance: float = DEFAULT_TOLERANCE,
          keep: str | None = None) -> Diff:
    """Render the SCAD part, compare it with the CadQuery STL, and raise if they differ by more than `tolerance`."""
    with tempfile.TemporaryDirectory() as td:
        out = keep or os.path.join(td, "scad.stl")
        run_openscad(scad, out, defines)
        d = compare(cq_stl, out)
    what = " ".join(f"{k}={v}" for k, v in defines.items())
    log.info("Parity %s: %.3f%% (only CadQuery %.2f, only OpenSCAD %.2f mm^3)%s", what, 100 * d.ratio, d.only_cq,
             d.only_scad, " sampled" if d.sampled else "")
    if d.ratio > tolerance:
        raise RuntimeError(f"{what}: OpenSCAD differs from CadQuery by {100 * d.ratio:.2f}% "
                           f"(only CadQuery {d.only_cq:.2f}, only OpenSCAD {d.only_scad:.2f} mm^3)")
    return d


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--scad", required=True)
    ap.add_argument("--cq", required=True, help="CadQuery STL of the same part, same frame")
    ap.add_argument("-D", dest="defines", action="append", default=[], help="name=value, as for openscad -D")
    ap.add_argument("--tolerance", type=float, default=DEFAULT_TOLERANCE)
    ap.add_argument("--keep", help="also write the OpenSCAD STL here")
    ap.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"))
    a = ap.parse_args()
    logging.basicConfig(level=a.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
                        datefmt="%Y-%m-%dT%H:%M:%S%z")
    check(a.cq, a.scad, dict(d.split("=", 1) for d in a.defines), a.tolerance, a.keep)


if __name__ == "__main__":
    main()
