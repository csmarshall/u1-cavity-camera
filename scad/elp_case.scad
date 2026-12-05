// ELP-USB16MP02-AF100 camera case: base, lid, TPU hold-down pads (issue #17).
// Plain OpenSCAD, no libraries. Port of cad/elp_16mp_case.py (the source of truth) for the
// final kit: closure "screw", cable_exit "side_end" (cable_side +1 or -1), lens ring, comb pads.
// Base numbers come from case_params.scad (generated from the CadQuery Params); everything
// derived is recomputed here, mirroring the Python properties, so overriding e.g. `fit` or
// `floor` moves the whole case consistently.
//
// Frame: X = board length, Y = board width, Z up (lens faces +Z), Z=0 = outside of the base floor.
// Not ported (asserted): snap closure, "end"/"side" cable exits, lens_slip, coupons, mockups.

include <case_params.scad>

/* [Output] */
// What to render
case_part = "assembled"; // [assembled, base, lid, tpu, print_base, print_lid, print_tpu, none]
// Engrave the model name and part name inside both parts (fonts differ from CadQuery)
labels = true;

/* [Hidden] */
$fa = 2;
$fs = 0.1;

assert(closure == "screw", "elp_case.scad ports closure=screw only");
assert(cable_exit == "side_end", "elp_case.scad ports cable_exit=side_end only");
assert(cable_side == 1 || cable_side == -1, "cable_side must be 1 or -1");
assert(!lens_slip, "elp_case.scad does not port lens_slip");
assert(nozzle, "elp_case.scad ports the nozzle only");
assert(tpu_pad_style == "comb" || tpu_pad_style == "solid", "tpu_pad_style must be comb or solid");

// ---- Derived geometry (mirrors elp_16mp_case.Params properties) ----
_ph = [for (e = PHONES) if (e[0] == protector_phone) e][0];
assert(_ph != undef, "protector_phone is not in PHONES");

lens_x = -pcb_l / 2 + lens_block_from_tab + lens_block / 2;
bay = stop_l + side_exit_gap + cable_w + 0.8;
cav_l = pcb_l + 2 * fit;
cav_x0 = -cav_l / 2;
cav_x1 = cav_l / 2 + bay;
cav_w = pcb_w + 2 * fit;
out_x0 = cav_x0 - ear_l;
out_x1 = cav_x1 + ear_l;
out_w = cav_w + 2 * wall;
z_pcb_bottom = floor + back_gap;
z_pcb_top = z_pcb_bottom + pcb_t;
z_lens_top = z_pcb_top + lens_block_h + lens_barrel_h;
base_h = z_lens_top + front_gap;
cable_z = base_h;
exit_x = cav_l / 2 + stop_l + side_exit_gap + cable_w / 2;
nozzle_l = nozzle_collar_l + nozzle_ridges * ridge_pitch + 0.5;
nut_pocket_d = (nut_af + 2 * nut_clear) * 2 / sqrt(3);
lens_clear_r = lens_block / 2 + ledge_lens_clear;
ring_skirt_w = protector_skirt_t + skirt_spare;
lens_ring_d = _ph[1];
lens_ring_h = _ph[2];
ring_groove_depth = lens_ring_h + ring_groove_extra;
lid_t = lens_ring ? max(lid_t_min, ring_groove_depth + ring_floor) : lid_t_min;
ring_head_r = lens_ring ? lens_ring_d / 2 + ring_skirt_w + ring_head_wall : 0;
lid_screw_tip_z = base_h + lid_t - lid_screw_l;
nut_z_bot = lid_screw_tip_z + min_thread_past_nut;
nut_z_top = nut_z_bot + nut_t;
screw_pts = [[out_x0 + ear_l / 2, 0], [out_x1 - ear_l / 2, 0]];
aperture_d = lens_barrel_d - 2 * lens_border;
tan_half_dfov = tan(hfov_deg / 2) * norm([aspect_w, aspect_h]) / aspect_w;
function window_d_at(h) = 2 * (aperture_d / 2 + h * tan_half_dfov + window_margin);
ledge_lens0 = lens_x - lens_block / 2 - ledge_lens_clear;
ledge_lens1 = lens_x + lens_block / 2 + ledge_lens_clear;
_ledge_x0 = cav_x0 + ledge_end_clear;
_ledge_x1 = pcb_l / 2 - connector_l;
ledge_xs = [for (r = [[_ledge_x0, ledge_lens0], [ledge_lens1, _ledge_x1]]) if (r[1] - r[0] > 1.0) r];
z_pad = z_pcb_top + tpu_pad_h;                       // ledge tip; the TPU pads carry on down from here

// ---- Primitives ----
module box(x0, x1, y0, y1, z0, z1) {
    translate([min(x0, x1), min(y0, y1), min(z0, z1)])
        cube([abs(x1 - x0), abs(y1 - y0), abs(z1 - z0)]);
}

// Box with rounded vertical corners
module rbox(x0, x1, y0, y1, z0, z1, r) {
    hull() for (x = [x0 + r, x1 - r], y = [y0 + r, y1 - r])
        translate([x, y, z0]) cylinder(r = r, h = z1 - z0);
}

// Exit frame (u along the cable outward, v across, z as the case) -> case frame
module place_exit() {
    translate([exit_x, cable_side * out_w / 2, 0]) rotate([0, 0, 90 * cable_side]) children();
}

// Cylinder along the cable axis from u0 to past the nozzle tip (exit frame)
module cable_bore(u0, r) {
    translate([u0, 0, cable_z]) rotate([0, 90, 0]) cylinder(r = r, h = nozzle_l + 0.1 - u0);
}

// Ridged nozzle, solid, in the exit frame: collar then barbs ramping down to the tip, sheer step back up
function nozzle_profile() = concat(
    [[0, 0], [nozzle_r, 0], [nozzle_r, nozzle_collar_l]],
    [for (i = [1 : nozzle_ridges]) each (i < nozzle_ridges
        ? [[nozzle_valley_r, nozzle_collar_l + i * ridge_pitch], [nozzle_r, nozzle_collar_l + i * ridge_pitch]]
        : [[nozzle_valley_r, nozzle_collar_l + i * ridge_pitch]])],
    [[nozzle_valley_r, nozzle_l], [0, nozzle_l]]);   // (radius, distance along the cable)

// Half of the nozzle above (lid) or below (base) the lid seam, outside the wall, bore cut. The lid
// half is cut flat at the lid's outer face so it lies on the bed as printed.
module nozzle_half(upper) {
    place_exit() difference() {
        intersection() {
            translate([-0.2, 0, cable_z]) rotate([0, 90, 0]) rotate_extrude() polygon(nozzle_profile());
            if (upper) box(-50, 50, -50, 50, cable_z, base_h + lid_t);
            else box(-50, 50, -50, 50, cable_z - 50, cable_z);
        }
        cable_bore(-1, cable_w / 2);
    }
}

// Tapered buttresses under the lid head where it overhangs the long walls
module head_braces() {
    hw = out_w / 2;
    r = ring_head_r;
    over = r - hw - abs(lens_y);
    if (lens_ring && over > 0) {
        h = min(head_brace_ratio * over, base_h);
        for (side = [1, -1]) intersection() {
            translate([lens_x, lens_y, base_h - h]) cylinder(r = r, h = h + 0.01);
            translate([lens_x - r - 1, 0, 0]) rotate([90, 0, 90]) linear_extrude(2 * r + 2)
                // tip 0.01 inside the head's rim: exactly on it, the tip touches the clipping cylinder at a
                // single point, which OpenSCAD meshes as non-manifold edges (CadQuery's OCC copes)
                polygon([[side * (hw - 0.01), base_h], [side * (r - 0.01), base_h], [side * (hw - 0.01), base_h - h]]);
        }
    }
}

// ---- Labels (engraved; fonts differ from CadQuery, so parity runs with labels off) ----
function model_label_runs() =
    let (keep = lens_ring ? lens_ring_d / 2 + ring_skirt_w + 0.8 : lens_clear_r + 0.8)
    [for (r = ledge_xs) r[1] <= lens_x ? [r[0], min(r[1], lens_x - keep)] : [max(r[0], lens_x + keep), r[1]]];

module label_text(xc, dy, line, h, depth) {
    // Local frame: text up = +Y, extruded into the part (local -Z)
    translate([xc, dy, -depth]) linear_extrude(depth + 0.01)
        text(line, size = h, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");
}

// part_is_lid: engraved on the lid underside (reads from below), else on the floor top
module label_cut(part_is_lid) {
    half = part_is_lid ? cav_w / 2 - ledge_gap - ledge_w - ledge_gusset - label_margin
                       : cav_w / 2 - rail_w - label_margin;
    runs = part_is_lid ? model_label_runs()
         : let (x0 = cav_x0 + 1, x1 = cav_l / 2 - 1, mid = (x0 + x1) / 2) [[x0, mid - 0.5], [mid + 0.5, x1]];
    z = part_is_lid ? base_h : floor;
    tag = part_is_lid ? lid_tag : case_tag;
    row = (label_h + label_gap) / 2;
    translate([0, lens_y, z]) rotate([part_is_lid ? 180 : 0, 0, 0]) {
        for (i = [0 : 1]) label_text((runs[0][0] + runs[0][1]) / 2, i == 0 ? row : -row, model_label[i], label_h, label_depth);
        label_text((runs[1][0] + runs[1][1]) / 2, 0, tag, min(tag_h_max, 2 * half), label_depth);
    }
}

// ---- Hold-down ledges and TPU pads ----
// (y at the wall, y at the inner edge) of the band on one side
function ledge_band(side) = let (yw = side * (cav_w / 2 - ledge_gap)) [yw, yw - side * (ledge_w + ledge_gusset)];

// TPU rivet chain under a ledge run x0..x1 centred on yc: necks through the ledge tip joined by a spine
// grow: overshoot past the neck's ends, for cutting it out of the ledge; 0 when it is part of the pads
// (an overshoot there makes the neck's sides coincide with the spine's, which meshes non-manifold)
module tpu_anchor(yc, x0, x1, grow = 0.01) {
    xs0 = x0 + tpu_anchor_end;
    xs1 = x1 - tpu_anchor_end;
    span = xs1 - xs0;
    n = floor((span - tpu_neck_l) / tpu_anchor_pitch) + 1;
    assert(n >= 2, "ledge run too short for two TPU anchor necks");
    lead = (span - tpu_neck_l - (n - 1) * tpu_anchor_pitch) / 2;
    a = tpu_anchor_w / 2;
    for (i = [0 : n - 1])
        box(xs0 + lead + i * tpu_anchor_pitch, xs0 + lead + i * tpu_anchor_pitch + tpu_neck_l,
            yc - a, yc + a, z_pad - grow, z_pad + tpu_neck_h + grow);
    box(xs0, xs1, yc - a, yc + a, z_pad + tpu_neck_h, z_pad + tpu_neck_h + tpu_spine_h);
}

// One pad body (no anchor) from the ledge tip down to z_tip, across y_a..y_b, along x0..x1
module tpu_pad_body(x0, x1, y_a, y_b, z_tip) {
    lo = min(y_a, y_b);
    hi = max(y_a, y_b);
    if (tpu_pad_style == "solid") box(x0, x1, lo, hi, z_tip, z_pad);
    else {
        z_base = z_pad - comb_base_t;
        h = z_base - z_tip;                       // blade height = its run along X at 45 deg
        w = comb_blade_t * sqrt(2);               // blade width along X
        n = floor((x1 - x0 - h - w) / comb_pitch) + 1;
        // Base and blades share the Y span, so the comb is one X-Z profile extruded once. A 3D union of the
        // base box and blade prisms (as CadQuery builds it) leaves blade 0's edge on the base's end edge,
        // which OpenSCAD meshes as non-manifold edges; the 2D union is the same solid with a clean mesh.
        translate([0, hi, 0]) rotate([90, 0, 0]) linear_extrude(hi - lo) union() {
            polygon([[x0, z_base], [x1, z_base], [x1, z_pad], [x0, z_pad]]);
            for (b = [0 : n - 1]) let (xb = x0 + b * comb_pitch)
                polygon([[xb, z_base + 0.01], [xb + w, z_base + 0.01], [xb + w + h, z_tip], [xb + h, z_tip]]);
        }
    }
}

module ledges() {
    for (side = [1, -1]) let (b = ledge_band(side), yc = (b[0] + b[1]) / 2)
        for (r = ledge_xs) difference() {
            box(r[0], r[1], b[0], b[1], z_pad, base_h + 0.01);
            tpu_anchor(yc, r[0], r[1]);
        }
}

// ---- Parts, assembled position, case frame ----
module case_base() {
    hw = out_w / 2;
    cw = cav_w / 2;
    difference() {
        union() {
            difference() {
                rbox(out_x0, out_x1, -hw, hw, 0, base_h, corner_r);
                box(cav_x0, cav_x1, -cw, cw, floor, base_h + 1);
            }
            for (side = [1, -1]) {
                box(cav_x0, cav_l / 2, side * cw, side * (cw - rail_w), floor, z_pcb_bottom);           // PCB rails
                box(cav_l / 2, cav_l / 2 + stop_l, side * cw, side * (cw - stop_w), floor, z_pcb_top + 1);  // stop nubs
            }
            nozzle_half(false);
            head_braces();
        }
        place_exit() cable_bore(-(wall + 0.1), cable_w / 2);
        if (labels) label_cut(false);
        for (pt = screw_pts) {
            translate([pt[0], pt[1], -1]) cylinder(d = screw_clear_d, h = base_h + 2);
            translate([pt[0], pt[1], -1]) rotate([0, 0, 30]) cylinder(d = nut_pocket_d, h = nut_z_top + nut_clear + 1, $fn = 6);
        }
    }
}

module case_lid() {
    hw = out_w / 2;
    d_in = window_d_at(front_gap);
    d_out = window_d_at(front_gap + lid_t);
    eps = 0.05;
    slope = (d_out - d_in) / 2 / lid_t;
    difference() {
        union() {
            difference() {
                union() {
                    rbox(out_x0, out_x1, -hw, hw, base_h, base_h + lid_t, corner_r);
                    if (lens_ring) translate([lens_x, lens_y, base_h]) cylinder(r = ring_head_r, h = lid_t);
                }
                if (lens_ring) {   // groove for the protector's skirt, round the flush ring disc
                    zg = base_h + lid_t - ring_groove_depth;
                    translate([lens_x, lens_y, zg]) difference() {
                        cylinder(r = lens_ring_d / 2 + ring_skirt_w, h = ring_groove_depth + 1);
                        translate([0, 0, -0.5]) cylinder(r = lens_ring_d / 2, h = ring_groove_depth + 2);
                    }
                }
                // conical lens window, then straight-through clearance round the lens block
                translate([lens_x, lens_y, base_h - eps])
                    cylinder(r1 = d_in / 2 - slope * eps, r2 = d_out / 2 + slope * eps, h = lid_t + 2 * eps);
                translate([lens_x, lens_y, base_h - 1]) cylinder(r = lens_clear_r, h = lid_t + 2);
                for (pt = screw_pts) translate([pt[0], pt[1], base_h - 1]) cylinder(d = screw_clear_d, h = lid_t + 2);
            }
            nozzle_half(true);
            ledges();
        }
        // upper half of the bore as a groove in the lid underside; labels last
        place_exit() cable_bore(-(wall + 0.1), cable_w / 2);
        if (labels) label_cut(true);
    }
}

module case_tpu_pads() {
    z_bot = z_pcb_top - tpu_preload;
    for (side = [1, -1]) let (b = ledge_band(side), yc = (b[0] + b[1]) / 2)
        for (r = ledge_xs) {
            tpu_pad_body(r[0], r[1], b[0], b[1], z_bot);
            tpu_anchor(yc, r[0], r[1], grow = 0);
        }
}

// ---- Print orientations (as case.print_base / print_lid) ----
module print_base() { rotate([180, 0, 0]) translate([0, 0, -base_h]) case_base(); }
module print_lid() { rotate([180, 0, 0]) translate([0, 0, -(base_h + lid_t)]) case_lid(); }
module print_tpu_pads() { rotate([180, 0, 0]) translate([0, 0, -(base_h + lid_t)]) case_tpu_pads(); }

if (case_part == "assembled") { case_base(); case_lid(); case_tpu_pads(); }
else if (case_part == "base") case_base();
else if (case_part == "lid") case_lid();
else if (case_part == "tpu") case_tpu_pads();
else if (case_part == "print_base") print_base();
else if (case_part == "print_lid") print_lid();
else if (case_part == "print_tpu") print_tpu_pads();
else assert(case_part == "none", "unknown case_part");
