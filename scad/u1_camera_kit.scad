// Snapmaker U1 cavity camera kit for the ELP-USB16MP02-AF100 board (github.com/csmarshall/u1-cavity-camera).
// OpenSCAD Customizer front end (issue #17): pick a part and the settings, render, export the STL.
//
// The parts are ported from the CadQuery model (cad/), which stays the source of truth and owns every
// fit check. Anything that moves the camera's pose is a dropdown: each combination offered is a row
// CadQuery built and checked (case fit, lens clear, cover / toolhead / window clear, joint entry path,
// printability) and wrote into poses.scad. A combination it rejected stops the render with the reason.
// tools/scad_full_parity.py checks these parts against the CadQuery ones.

/* [What to print] */
// Part to render (each comes out on the bed in its print orientation, no supports needed)
part = "case_wedge"; // [case_wedge:Case with built-in wedge, lid:Lid (rigid), lid_tpu:Lid hold-down pads (TPU), wall_plate:Wall plate with key, spacer_5:Spacer 5 mm, spacer_10:Spacer 10 mm, assembly:Assembled preview (not for printing)]

/* [Camera position] */
// Lens protector the lid holds (an off-the-shelf phone camera protector)
phone = "iphone17pro"; // [iphone17pro:iPhone 17 Pro, iphone18pro:iPhone 18 Pro]
// Spacer the case is built for. 0: the case hangs straight on the wall plate and also takes 5 or 10 mm of spacers. 5: the case sits further out and lower and takes 5 to 30 mm of spacers
mount_spacer = 0; // [0, 5]

/* [Fit: tune for your printer] */
// Clearance per side between each key and its slot, mm (0.45 is not offered with the 5 mm spacer: the spacer is too thin to hold that slot)
slot_clearance = 0.35; // [0.25, 0.35, 0.45]
// Clearance per side between the camera board and the case, mm
board_fit = 0.3; // [0.2, 0.3, 0.4]

/* [Lid hold-down pads (TPU)] */
// How far the TPU pads reach past the board top, mm (more presses the board harder; CadQuery rejects 0: the pads must touch the board)
pad_preload = 0.1; // [0.05, 0.1, 0.2, 0.3]
// Spacing of the TPU fingers along each pad, mm (smaller = more, stiffer fingers)
finger_pitch = 4.8; // [2.4, 4.8]

/* [Details] */
// Engrave the model and part names inside the case and lid
engrave_labels = true;

/* [Hidden] */
include <kit.scad>
include <elp_case.scad>

// Customizer values -> the ported models' own names. OpenSCAD evaluates a reassigned top-level variable
// where it was first assigned (inside the includes), so these may only read variables set above them.
protector_phone = phone;
fit = board_fit;
tpu_preload = pad_preload;
comb_pitch = finger_pitch;
labels = engrave_labels;
// The case the wedge fuses to: the thick floor and cable side the pose table was built for
floor = K_DIRECT_FLOOR;
cable_side = K_CABLE_SIDE;
cable_exit = "side_end";
// The included files' own previews stay off
case_part = "none";
kit_part = "none";

row = kit_pose_row(phone, mount_spacer, slot_clearance, board_fit);
fits = kit_row_get(row, "stack_fits");
echo(str("Pose: ", kit_row_get(row, "pose"), "; standoff ", kit_row_get(row, "standoff"), " mm; spacer stacks this case takes: ", fits, " mm"));

// The one-piece case + wedge, open side (the lid seam) down: as elp_16mp_case.print_base
module case_wedge_print() {
    rotate([180, 0, 0]) translate([0, 0, -base_h]) union() {
        case_base();
        kit_wedge_case_frame(row);
    }
}

module assembly() {
    color("silver") kit_wall_plate(row);
    if (mount_spacer > 0) color("orange") kit_spacer(mount_spacer, row);
    color("steelblue") kit_wedge_world(row);
    multmatrix(kit_row_get(row, "m_case")) {
        color("steelblue") case_base();
        color("lightsteelblue") case_lid();
        color("tomato") case_tpu_pads();
    }
}

if (part == "case_wedge") case_wedge_print();
else if (part == "lid") print_lid();
else if (part == "lid_tpu") print_tpu_pads();
else if (part == "wall_plate") kit_wall_plate_print(row);
else if (part == "spacer_5") kit_spacer_print(5, row);
else if (part == "spacer_10") kit_spacer_print(10, row);
else if (part == "assembly") assembly();
else assert(false, str("unknown part ", part));
