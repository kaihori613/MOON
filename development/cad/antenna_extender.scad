/*
DirecTV helical feed extender - top saddle version
Fits over rounded-rectangle DirecTV arm cross section.

Based on:
- Arm cross section: 74.45 mm x 20.65 mm, corner radius 4 mm
- Straight top section in side view: 90 mm
- Top section thickness in side view: 10 mm
- Helix base diameter: 100 mm
- First helix loop center must align with original DirecTV feed location

Default total setback to helix base:
209.55 mm - 76.2 mm = 133.35 mm
*/

$fn = 96;

// =====================================================
// USER VARIABLES
// =====================================================

// ---- DirecTV arm cross section ----
arm_width           = 74.45;   // mm
arm_height          = 20.65;   // mm
arm_corner_radius   = 4.0;     // mm
arm_clearance       = 0.70;    // mm, increase if print is too tight

// ---- Saddle / clamp dimensions ----
saddle_length       = 32;      // mm, how far it sits over the original arm
side_wall           = 5.0;     // mm
top_wall            = 6.0;     // mm

// ---- Helix alignment ----
original_feed_length            = 3 * 25.4;  // 76.2 mm
first_loop_center_from_bottom   = 209.55;    // mm
manual_feed_base_setback        = -1;        // set >0 to override auto calculation

feed_base_setback = (manual_feed_base_setback > 0)
                    ? manual_feed_base_setback
                    : (first_loop_center_from_bottom - original_feed_length);

// ---- Top extension from side sketch ----
straight_section_length = 90;      // mm from your side view
extra_nose_length       = max(0, feed_base_setback - straight_section_length);
beam_total_length       = straight_section_length + extra_nose_length;

// ---- Top beam ----
beam_width          = 18;      // width of top beam (in 3D)
beam_height         = 10;      // from your side view
beam_wall           = 2.4;     // hollow beam wall thickness
beam_z_offset       = 58;      // height of top beam above base reference

// ---- Diagonal braces ----
brace_diameter      = 8;
brace_y_offset      = 22;

// ---- Feed mounting base ----
feed_base_diameter      = 100;     // requested
feed_base_thickness     = 6;
feed_center_hole_d      = 20;
feed_bolt_circle_d      = 72;
feed_bolt_d             = 4.4;     // M4-ish clearance
feed_bolt_count         = 4;

// ---- Clamp bolt holes (optional) ----
add_clamp_bolts     = true;
clamp_bolt_d        = 5.2;     // M5 clearance

// ---- Visual helpers ----
show_host_arm_reference  = true;
show_feed_axis_reference = true;
show_alignment_marker    = true;
show_helix_reference     = true;

// Approximate helix display only
helix_ref_length     = 245;
helix_ref_diameter   = 100;


// =====================================================
// HELPER FUNCTIONS / MODULES
// =====================================================

module rounded_rect_2d(w, h, r) {
    hull() {
        for (sx = [-1, 1], sy = [-1, 1]) {
            translate([sx*(w/2 - r), sy*(h/2 - r)])
                circle(r = r);
        }
    }
}

module rounded_rect_x(len, w, h, r) {
    rotate([0, 90, 0])
        linear_extrude(height = len, center = true, convexity = 10)
            rounded_rect_2d(w, h, r);
}

module box_beam(len, w, h, wall) {
    difference() {
        cube([len, w, h], center = true);

        if ((w - 2*wall > 0) && (h - 2*wall > 0)) {
            cube([len + 1, w - 2*wall, h - 2*wall], center = true);
        }
    }
}

function vsub(a,b) = [a[0]-b[0], a[1]-b[1], a[2]-b[2]];
function vdot(a,b) = a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
function vcross(a,b) = [
    a[1]*b[2] - a[2]*b[1],
    a[2]*b[0] - a[0]*b[2],
    a[0]*b[1] - a[1]*b[0]
];
function vnorm(v) = sqrt(vdot(v,v));

module cylinder_between(p1, p2, d) {
    v = vsub(p2, p1);
    L = vnorm(v);

    translate(p1)
        rotate(a = acos(v[2] / L), v = vcross([0,0,1], v))
            cylinder(d = d, h = L, center = false);
}


// =====================================================
// TOP SADDLE THAT FITS OVER THE ARM
// =====================================================

module top_saddle() {

    outer_w = arm_width + 2*side_wall;
    outer_h = arm_height + top_wall;

    difference() {

        // Outer body
        translate([-saddle_length/2, 0, outer_h/2])
            cube([saddle_length, outer_w, outer_h], center = true);

        // Rounded-rectangle internal cavity
        translate([-saddle_length/2, 0, arm_height/2])
            rounded_rect_x(
                saddle_length + 1,
                arm_width + arm_clearance,
                arm_height + arm_clearance,
                arm_corner_radius
            );

        // Bottom opening so it fits ON TOP of the arm
        translate([-saddle_length/2, 0, 0])
            cube([
                saddle_length + 2,
                arm_width + arm_clearance,
                arm_height + 2
            ], center = true);

        // Optional cross bolt holes
        if (add_clamp_bolts) {
            for (xpos = [-saddle_length*0.30, -saddle_length*0.72]) {
                translate([xpos, 0, arm_height*0.55])
                    rotate([90,0,0])
                        cylinder(d = clamp_bolt_d,
                                 h = outer_w + 2,
                                 center = true);
            }
        }
    }

    // Transparent host arm reference
    if (show_host_arm_reference) {
        color([0, 0.3, 1, 0.18])
        translate([-saddle_length/2, 0, arm_height/2])
            rounded_rect_x(
                saddle_length * 1.9,
                arm_width,
                arm_height,
                arm_corner_radius
            );
    }
}


// =====================================================
// FEED MOUNT PLATE
// Axis is along X
// =====================================================

module feed_mount_plate() {
    difference() {
        rotate([0,90,0])
            cylinder(d = feed_base_diameter,
                     h = feed_base_thickness,
                     center = true);

        // Center hole
        rotate([0,90,0])
            cylinder(d = feed_center_hole_d,
                     h = feed_base_thickness + 2,
                     center = true);

        // Bolt holes
        for (i = [0 : feed_bolt_count - 1]) {
            a = 360 / feed_bolt_count * i;

            translate([
                0,
                (feed_bolt_circle_d/2) * cos(a),
                (feed_bolt_circle_d/2) * sin(a)
            ])
            rotate([0,90,0])
                cylinder(d = feed_bolt_d,
                         h = feed_base_thickness + 2,
                         center = true);
        }
    }
}


// =====================================================
// FULL EXTENDER
// X = extension direction toward helical feed
// Y = across width
// Z = vertical
//
// Saddle front face is at x = 0
// Helix base is at x = feed_base_setback
// =====================================================

module extender() {

    // Top saddle
    top_saddle();

    // Small vertical transition block near beam start
    translate([4, 0, (beam_z_offset + beam_height/2)/2])
        cube([10, beam_width, beam_z_offset + beam_height/2], center = true);

    // Main hollow top beam
    translate([beam_total_length/2, 0, beam_z_offset + beam_height/2])
        box_beam(beam_total_length, beam_width, beam_height, beam_wall);

    // End block before mount plate
    translate([beam_total_length, 0, beam_z_offset + beam_height/2])
        cube([feed_base_thickness, beam_width, beam_height], center = true);

    // Diagonal side braces (minimal material + durability)
    for (yy = [-brace_y_offset, brace_y_offset]) {

        cylinder_between(
            [-saddle_length*0.80, yy, arm_height*0.35],
            [0, yy, beam_z_offset + 1],
            brace_diameter
        );

        cylinder_between(
            [-saddle_length*0.60, yy, arm_height*0.80],
            [0, yy, beam_z_offset + beam_height - 1],
            brace_diameter * 0.85
        );
    }

    // Feed mount plate
    translate([beam_total_length + feed_base_thickness/2, 0, beam_z_offset + beam_height/2])
        feed_mount_plate();

    // Alignment marker: where helix base ends up
    if (show_alignment_marker) {
        color([1,0,0,0.9])
        translate([feed_base_setback, 0, beam_z_offset + beam_height/2])
            sphere(d = 6);
    }

    // Feed axis reference
    if (show_feed_axis_reference) {
        color([1,0,0,0.18])
        translate([(beam_total_length + feed_base_thickness)/2, 0, beam_z_offset + beam_height/2])
            cube([beam_total_length + feed_base_thickness + 60, 2, 2], center = true);
    }

    // Rough helix preview only
    if (show_helix_reference) {
        color([0.2,0.8,1,0.12])
        translate([
            feed_base_setback + feed_base_thickness + helix_ref_length/2,
            0,
            beam_z_offset + beam_height/2
        ])
        rotate([0,90,0])
            cylinder(d = helix_ref_diameter,
                     h = helix_ref_length,
                     center = true);
    }
}


// =====================================================
// ECHO INFO
// =====================================================

echo("Calculated helix base setback (mm) =", feed_base_setback);
echo("Straight section length (mm) =", straight_section_length);
echo("Extra nose length added (mm) =", extra_nose_length);
echo("Total beam length (mm) =", beam_total_length);


// =====================================================
// RENDER
// =====================================================

extender();


// =====================================================
// HOW TO ADD YOUR REAL HELIX MODEL LATER
// =====================================================
//
// 1. Put your helical feed code inside:
//
//    module helix_feed() {
//        // your helix code here
//    }
//
// 2. Then add this near the bottom (instead of helix_reference):
//
//    translate([feed_base_setback + feed_base_thickness, 0, beam_z_offset + beam_height/2])
//    rotate([0,90,0])
//    helix_feed();
//
// You may need a small extra translation depending on where the
// origin of your helix file is located.
// =====================================================