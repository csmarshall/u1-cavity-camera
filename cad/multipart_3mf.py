"""
Write a multi-part 3MF that OrcaSlicer / Snapmaker Orca opens as ONE object made of several parts,
each with its own extruder (filament), e.g. a PC-GF lid with TPU pads printed in the same job.

Layout follows Orca's own project files (src/libslic3r/Format/bbs_3mf.cpp, read 2026-11-30):
  3D/3dmodel.model            one assembly object whose <components> point at the part meshes
  3D/Objects/object_1.model   the part meshes, object ids 1..n (production-extension p:path)
  Metadata/model_settings.config   <object id=assembly> with one <part id=k subtype="normal_part">
                              per mesh, each carrying an "extruder" metadata key
Meshes are written as-is (print frame), so parts stay registered to each other.
"""
import io
import logging
import zipfile
from typing import List, Tuple

import cadquery as cq

log = logging.getLogger("multipart_3mf")

CORE = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
PROD = "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"
OBJ_PATH = "/3D/Objects/object_1.model"


def _mesh_xml(shape: cq.Workplane, tol: float, ang: float) -> Tuple[str, int]:
    """<mesh> of a shape (all its solids), and its triangle count."""
    # OCC tessellates face by face, repeating the vertices along shared edges; weld them (to 1e-5 mm)
    # so the mesh is closed, as a 3MF reader expects (unwelded, Orca saw 24k open edges)
    verts, index, tris = [], {}, []
    for solid in shape.solids().vals():
        v, t = solid.tessellate(tol, ang)
        remap = []
        for p in v:
            key = (round(p.x, 5), round(p.y, 5), round(p.z, 5))
            if key not in index:
                index[key] = len(verts)
                verts.append(key)
            remap.append(index[key])
        for a, b, c in t:
            ia, ib, ic = remap[a], remap[b], remap[c]
            if ia != ib and ib != ic and ia != ic:
                tris.append((ia, ib, ic))
    out = io.StringIO()
    out.write("<mesh><vertices>")
    for x, y, z in verts:
        out.write(f'<vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>')
    out.write("</vertices><triangles>")
    for a, b, c in tris:
        out.write(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>')
    out.write("</triangles></mesh>")
    return out.getvalue(), len(tris)


def write(path: str, name: str, parts: list, tol: float = 0.02, ang: float = 0.1) -> None:
    """
    Write `parts` [(part name, shape, extruder 1..n[, {orca setting: value}]), ...] as one object
    called `name`. The optional dict becomes per-part Orca settings (e.g. wall_loops). Shapes must
    already be in print orientation and registered to each other.
    """
    if not parts:
        raise ValueError("no parts")
    assembly_id = len(parts) + 1
    objects, comps, cfg_parts = [], [], []
    for k, part in enumerate(parts, start=1):
        pname, shape, extruder = part[:3]
        extra = part[3] if len(part) > 3 else {}
        mesh, ntri = _mesh_xml(shape, tol, ang)
        if ntri == 0:
            raise ValueError(f"part {pname!r} has no triangles")
        objects.append(f'<object id="{k}" type="model">{mesh}</object>')
        comps.append(f'<component p:path="{OBJ_PATH}" objectid="{k}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>')
        cfg_parts.append(f'    <part id="{k}" subtype="normal_part">\n'
                         f'      <metadata key="name" value="{pname}"/>\n'
                         f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
                         f'      <metadata key="extruder" value="{extruder}"/>\n'
                         + "".join(f'      <metadata key="{key}" value="{val}"/>\n' for key, val in extra.items())
                         + '    </part>\n')
        log.debug("3MF part %d %r: %d triangles, extruder %d", k, pname, ntri, extruder)
    objects_model = (f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
                     f'xmlns="{CORE}" xmlns:p="{PROD}" requiredextensions="p"><resources>'
                     + "".join(objects) + '</resources><build/></model>')
    root_model = (f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
                  f'xmlns="{CORE}" xmlns:p="{PROD}" requiredextensions="p">\n'
                  f' <metadata name="Application">u1-cavity-camera</metadata>\n'
                  f' <resources>\n  <object id="{assembly_id}" type="model"><components>' + "".join(comps)
                  + f'</components></object>\n </resources>\n <build>\n'
                  f'  <item objectid="{assembly_id}" transform="1 0 0 0 1 0 0 0 1 0 0 0" printable="1"/>\n'
                  f' </build>\n</model>\n')
    settings = (f'<?xml version="1.0" encoding="UTF-8"?>\n<config>\n  <object id="{assembly_id}">\n'
                f'    <metadata key="name" value="{name}"/>\n    <metadata key="extruder" value="{parts[0][2]}"/>\n'
                + "".join(cfg_parts) + '  </object>\n</config>\n')
    content_types = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
                     '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
                     '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
                     '<Default Extension="config" ContentType="text/xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
            '</Relationships>')
    model_rels = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
                  f'<Relationship Target="{OBJ_PATH}" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
                  '</Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", content_types)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", root_model)
        z.writestr("3D/_rels/3dmodel.model.rels", model_rels)
        z.writestr("3D/Objects/object_1.model", objects_model)
        z.writestr("Metadata/model_settings.config", settings)
    log.info("Wrote %s: one object %r with parts %s", path, name, [(q[0], q[2]) for q in parts])


def _arrays_xml(verts, tris) -> Tuple[str, int]:
    """<mesh> from plain vertex / triangle arrays (e.g. a trimesh mesh's .vertices, .faces)."""
    out = io.StringIO()
    out.write("<mesh><vertices>")
    for x, y, z in verts:
        out.write(f'<vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>')
    out.write("</vertices><triangles>")
    for a, b, c in tris:
        out.write(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>')
    out.write("</triangles></mesh>")
    return out.getvalue(), len(tris)


def write_plate(path: str, objects: List[dict]) -> None:
    """
    Write a whole plate: several objects, each placed on the bed and each made of one or more parts.
    objects: [{"name": str, "at": (x, y), "settings": {orca key: value} (optional),
               "parts": [(part name, (vertices, triangles), extruder[, {per-part settings}]), ...]}]
    Part meshes are in the object's own frame (print orientation, registered to each other); "at"
    translates the whole object. Same Orca layout as write(): one assembly object per plate object.
    """
    if not objects:
        raise ValueError("no objects")
    meshes, comps_by_obj, cfg, items = [], [], [], []
    next_id = 1
    for obj in objects:
        comps, cfg_parts = [], []
        for part in obj["parts"]:
            pname, (verts, tris), extruder = part[:3]
            extra = part[3] if len(part) > 3 else {}
            mesh, ntri = _arrays_xml(verts, tris)
            if ntri == 0:
                raise ValueError(f"part {pname!r} of {obj['name']!r} has no triangles")
            meshes.append(f'<object id="{next_id}" type="model">{mesh}</object>')
            comps.append(f'<component p:path="{OBJ_PATH}" objectid="{next_id}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>')
            cfg_parts.append(f'    <part id="{next_id}" subtype="normal_part">\n'
                             f'      <metadata key="name" value="{pname}"/>\n'
                             f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
                             f'      <metadata key="extruder" value="{extruder}"/>\n'
                             + "".join(f'      <metadata key="{k}" value="{v}"/>\n' for k, v in extra.items())
                             + '    </part>\n')
            next_id += 1
        comps_by_obj.append((obj, comps, cfg_parts))
    root_objs = []
    for obj, comps, cfg_parts in comps_by_obj:
        aid = next_id
        next_id += 1
        x, y = obj["at"]
        root_objs.append(f'  <object id="{aid}" type="model"><components>' + "".join(comps) + '</components></object>\n')
        items.append(f'  <item objectid="{aid}" transform="1 0 0 0 1 0 0 0 1 {x:.4f} {y:.4f} 0" printable="1"/>\n')
        cfg.append(f'  <object id="{aid}">\n    <metadata key="name" value="{obj["name"]}"/>\n'
                   f'    <metadata key="extruder" value="{obj["parts"][0][2]}"/>\n'
                   + "".join(f'    <metadata key="{k}" value="{v}"/>\n' for k, v in obj.get("settings", {}).items())
                   + "".join(cfg_parts) + '  </object>\n')
    objects_model = (f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
                     f'xmlns="{CORE}" xmlns:p="{PROD}" requiredextensions="p"><resources>'
                     + "".join(meshes) + '</resources><build/></model>')
    root_model = (f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
                  f'xmlns="{CORE}" xmlns:p="{PROD}" requiredextensions="p">\n'
                  f' <metadata name="Application">u1-cavity-camera</metadata>\n <resources>\n'
                  + "".join(root_objs) + ' </resources>\n <build>\n' + "".join(items) + ' </build>\n</model>\n')
    settings = '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n' + "".join(cfg) + '</config>\n'
    content_types = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
                     '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
                     '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
                     '<Default Extension="config" ContentType="text/xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
            '</Relationships>')
    model_rels = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
                  f'<Relationship Target="{OBJ_PATH}" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
                  '</Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", content_types)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", root_model)
        z.writestr("3D/_rels/3dmodel.model.rels", model_rels)
        z.writestr("3D/Objects/object_1.model", objects_model)
        z.writestr("Metadata/model_settings.config", settings)
    log.info("Wrote plate %s: %d objects", path, len(objects))
