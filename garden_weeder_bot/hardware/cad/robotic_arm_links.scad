/*
 * robotic_arm_links.scad
 * ──────────────────────────────────────────────────────────────────────────
 * Parametric 2-DOF robotic arm link set for the tracked weeding robot.
 * Renders one part at a time — set render_part to "L1" or "L2".
 *
 * Geometry overview
 * -----------------
 *
 *  L1  Proximal Link (200 mm centre-to-centre)
 *  ┌────────────────────────────────────────────────────────────────────┐
 *  │ hub                  [lightening pocket]            [servo frame]  │
 *  │ (⊕)━━━━━━━━━━━━━━━━━━━━━━━━━[□□□□□□□]━━━━━━━━━━━━━━━╔══════════╗ │
 *  │  ↑                                                   ║  elbow   ║ │
 *  │ J1 shoulder pivot                                    ║  servo   ║ │
 *  │ 25T horn + 4×M3                                      ╚══════════╝ │
 *  └────────────────────────────────────────────────────────────────────┘
 *
 *  L2  Distal Link (150 mm centre-to-centre)
 *  ┌────────────────────────────────────────────────────────────────────┐
 *  │ pivot hub          tapered beam               nozzle tip block     │
 *  │ (⊕)━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━╦═══╗                 │
 *  │  ↑                                          ║ ⊙ ║ ← 1/4" NPT bore │
 *  │ J2 elbow pivot                              ╚═══╝ ← clamp kerf    │
 *  │ 25T horn + 4×M3                                                    │
 *  └────────────────────────────────────────────────────────────────────┘
 *
 * Print orientation : Flat on build plate (Z = through-thickness direction).
 * Recommended infill: ≥ 40 % gyroid, 3 perimeters.
 * Recommended material: PETG or ASA (outdoor UV + moisture resistance).
 *
 * All dimensions in millimetres.
 */


// ── Render Toggle ──────────────────────────────────────────────────────────
render_part = "L1";   // "L1" = proximal link | "L2" = distal link


// ── Global Parameters ──────────────────────────────────────────────────────
l1_length        = 200;    // Centre-to-centre length, proximal link (mm)
l2_length        = 150;    // Centre-to-centre length, distal link (mm)
link_width       = 24;     // Main structural bone width (mm)
horn_pilot_dia   = 2.6;    // Centre screw hole, 25T metal servo horn
horn_bolt_circle = 20;     // Bolt circle diameter, M3 horn assembly screws (mm)
nozzle_mount_dia = 12.0;   // 1/4" NPT spray nozzle clearance hole, L2 tip (mm)


// ── Derived Constants ──────────────────────────────────────────────────────
$fn = 128;

link_thickness = link_width * 0.5;          // 12 mm — through-depth of beam
hub_r          = horn_bolt_circle / 2 + 8;  // 18 mm — hub disc radius
                                             //   (8 mm wall past 10 mm bolt radius)
bolt_r         = horn_bolt_circle / 2;      // 10 mm — bolt circle radius
m3_clear       = 3.4;                       // M3 clearance hole diameter (mm)
rib_wall       = 4;                         // side-rail / pocket floor thickness (mm)
slit_w         = 2;                         // zip-tie slit width, X-axis (mm)
slit_h         = 4;                         // zip-tie slit height, Z-axis (mm)

// L1 servo mounting pocket frame
srv_wall  = 3;    // frame wall thickness on all 4 sides (mm)
srv_depth = 22;   // servo frame block length along X (mm)

// L2 nozzle tip block
nozzle_blk_w  = nozzle_mount_dia + 10;   // 22 mm — tip block Y width
nozzle_blk_d  = nozzle_mount_dia + 8;    // 20 mm — tip block X depth
clamp_slit_w  = 1.2;                     // clamping kerf width (mm)


// ── Shared Module: Servo Horn Bolt Pattern ─────────────────────────────────
// Subtracts the 25T disc pattern: centre pilot + 4 × M3 clearance holes
// at 90° intervals on horn_bolt_circle.  Call with the joint at local origin.
// Holes extend 1 mm past each face for clean Boolean subtraction.
module horn_holes(depth) {
    // Centre pilot screw
    translate([0, 0, -1])
        cylinder(h = depth + 2, d = horn_pilot_dia);

    // 4 × M3 horn assembly bolts on bolt circle
    for (a = [0, 90, 180, 270])
        rotate([0, 0, a])
        translate([bolt_r, 0, -1])
            cylinder(h = depth + 2, d = m3_clear);
}


// ── Shared Module: Bilateral Zip-Tie Slit Pair ────────────────────────────
// Cuts a 2 × 4 mm slit through both Y-axis side rails at X station sx.
// Slits penetrate 1 mm proud of each rail face for a clean Boolean cut.
// Cable tie route: pass tie through slit, loop around chemical delivery line.
module zip_slit_pair(sx) {
    // Y+ (front) rail slit
    translate([sx - slit_w / 2,
               link_width / 2 - rib_wall - 1,
               link_thickness / 2 - slit_h / 2])
        cube([slit_w, rib_wall + 2, slit_h]);

    // Y− (rear) rail slit
    translate([sx - slit_w / 2,
               -link_width / 2 - 1,
               link_thickness / 2 - slit_h / 2])
        cube([slit_w, rib_wall + 2, slit_h]);
}


// ── Module: L1 — Proximal Link ─────────────────────────────────────────────
//
// Coordinate origin: J1 (shoulder) joint centre, bottom face.
// X+ = toward elbow.  Y centred at 0.  Z+ = up.
//
module L1() {
    difference() {

        // ── Solid Body ─────────────────────────────────────────────────────
        union() {
            // Wide hub disc — J1 shoulder end
            // diameter = 2 × hub_r = 36 mm; accommodates full 20 mm bolt circle
            cylinder(h = link_thickness, r = hub_r);

            // Main spine beam — full rectangular cross-section
            translate([0, -link_width / 2, 0])
                cube([l1_length, link_width, link_thickness]);

            // Servo mount frame block — appended beyond J2 centre
            translate([l1_length, -link_width / 2, 0])
                cube([srv_depth, link_width, link_thickness]);
        }

        // ── Subtractions ───────────────────────────────────────────────────

        // J1 shoulder horn bolt pattern
        horn_holes(link_thickness);

        // Lightening pocket — open-top channel along spine
        // Walls: rib_wall side rails (Y±) + rib_wall floor (Z).
        // Leaves 4 mm solid bulkhead before servo frame transition at x = l1_length.
        translate([hub_r + rib_wall,
                   -link_width / 2 + rib_wall,
                   rib_wall])
            cube([l1_length - hub_r - 2 * rib_wall,
                  link_width  - 2 * rib_wall,
                  link_thickness]);             // height > beam top → open face

        // Servo mount pocket — open-top recess in frame block
        // srv_wall on left / right / front / rear; srv_wall floor remains.
        // Servo drops in from top; wiring exits through open face.
        translate([l1_length + srv_wall,
                   -link_width / 2 + srv_wall,
                   srv_wall])
            cube([srv_depth - 2 * srv_wall,
                  link_width  - 2 * srv_wall,
                  link_thickness]);             // height > beam top → open face

        // Zip-tie cable anchors (2 bilateral pairs)
        zip_slit_pair(l1_length * 0.30);   // 60 mm station
        zip_slit_pair(l1_length * 0.70);   // 140 mm station
    }
}


// ── Module: L2 — Distal Link ───────────────────────────────────────────────
//
// Coordinate origin: J2 (elbow) joint centre, bottom face.
// X+ = toward spray nozzle.  Y centred at 0.  Z+ = up.
//
module L2() {
    difference() {

        // ── Solid Body ─────────────────────────────────────────────────────
        union() {
            // Pivot hub disc — J2 elbow end (same horn pattern as L1)
            cylinder(h = link_thickness, r = hub_r);

            // Tapered beam spine
            // hull() blends a full-width slab at the hub edge to a narrower
            // slab at the nozzle block entry, creating a rigid tapered profile.
            hull() {
                // Full-width slab — hub shoulder
                translate([hub_r, -link_width / 2, 0])
                    cube([1, link_width, link_thickness]);

                // Narrowed slab — nozzle block entry
                translate([l2_length - 1, -nozzle_blk_w / 2, 0])
                    cube([1, nozzle_blk_w, link_thickness]);
            }

            // Nozzle tip block — solid mounting boss at beam terminus
            translate([l2_length, -nozzle_blk_w / 2, 0])
                cube([nozzle_blk_d, nozzle_blk_w, link_thickness]);
        }

        // ── Subtractions ───────────────────────────────────────────────────

        // J2 elbow horn bolt pattern
        horn_holes(link_thickness);

        // Nozzle bore — vertical (Z) through-hole at tip block centre
        // Accepts 1/4" NPT chemical spray nozzle shank.
        translate([l2_length + nozzle_blk_d / 2, 0, -1])
            cylinder(h = link_thickness + 2, d = nozzle_mount_dia);

        // Nozzle clamping kerf — radial slit from Y− face to bore centre
        // Kerf allows the tip block to flex shut when an M3 clamp bolt is
        // tightened, gripping the nozzle shank without adhesive.
        translate([l2_length + nozzle_blk_d / 2 - clamp_slit_w / 2,
                   -nozzle_blk_w / 2 - 1,
                   -1])
            cube([clamp_slit_w,
                  nozzle_blk_w / 2 + 1,
                  link_thickness + 2]);

        // Zip-tie cable anchors (2 bilateral pairs along tapered beam)
        zip_slit_pair(l2_length * 0.30);   // 45 mm station
        zip_slit_pair(l2_length * 0.70);   // 105 mm station
    }
}


// ── Render Dispatch ────────────────────────────────────────────────────────
if (render_part == "L1") {
    L1();
} else if (render_part == "L2") {
    L2();
} else {
    echo(str("ERROR: render_part must be \"L1\" or \"L2\" — got: ", render_part));
    color("red") sphere(r = 5);   // visible error sentinel in OpenSCAD preview
}
