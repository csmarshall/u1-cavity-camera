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


def _manifold(path: str) -> manifold3d.Manifold:
    m = trimesh.load(path, force="mesh")
    m.merge_vertices()
    mesh = manifold3d.Mesh(vert_properties=np.asarray(m.vertices, dtype=np.float32),
                           tri_verts=np.asarray(m.faces, dtype=np.uint32))
    out = manifold3d.Manifold(mesh)
    if out.status() != manifold3d.Error.NoError:
        raise RuntimeError(f"{path} is not a closed manifold mesh ({out.status()})")
    return out


def compare(cq_stl: str, scad_stl: str) -> Diff:
    """Symmetric difference of two STLs, both in the same frame."""
    a, b = _manifold(cq_stl), _manifold(scad_stl)
    d = Diff(vol_cq=a.volume(), vol_scad=b.volume(), only_cq=(a - b).volume(), only_scad=(b - a).volume())
    log.debug("%s vs %s: cq %.1f, scad %.1f, only cq %.2f, only scad %.2f mm^3",
              cq_stl, scad_stl, d.vol_cq, d.vol_scad, d.only_cq, d.only_scad)
    return d


def check(cq_stl: str, scad: str, defines: dict[str, str], tolerance: float = DEFAULT_TOLERANCE,
          keep: str | None = None) -> Diff:
    """Render the SCAD part, compare it with the CadQuery STL, and raise if they differ by more than `tolerance`."""
    with tempfile.TemporaryDirectory() as td:
        out = keep or os.path.join(td, "scad.stl")
        run_openscad(scad, out, defines)
        d = compare(cq_stl, out)
    what = " ".join(f"{k}={v}" for k, v in defines.items())
    log.info("Parity %s: %.3f%% (only CadQuery %.2f, only OpenSCAD %.2f mm^3)", what, 100 * d.ratio, d.only_cq, d.only_scad)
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
