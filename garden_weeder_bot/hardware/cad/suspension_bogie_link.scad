/*
 * suspension_bogie_link.scad
 * ──────────────────────────────────────────────────────────────────────────
 * Parametric 3D-printable trailing-arm bogie link for the tracked weeding
 * robot road-wheel suspension system.
 *
 * Geometry overview
 * -----------------
 *  ┌──────────────────────────────────────────────────────────────┐
 *  │  (pivot)              [eyelet]              (axle)           │
 *  │    ⊙━━━━━━━━━━━━━━━━━━━━⊕━━━━━━━━━━━━━━━━━━━━⊙             │
 *  └──────────────────────────────────────────────────────────────┘
 *        M5 shoulder bolt    M5 spring rod         M4 axle
 *
 * The beam body is a stadium / discorectangle shape: a central rectangular
 * spine with a full cylindrical lobe at each end (union of cube + 2 cylinders),
 * then three through-holes subtracted via difference().
 *
 * Print orientation : Flat on the build plate (Z = through-thickness direction).
 * Recommended infill: ≥ 40 % rectilinear or gyroid.
 * Recommended material: PETG or ASA for outdoor UV / moisture resistance.
 *
 * All dimensions in millimetres.
 */


// ── Editable Parameters ────────────────────────────────────────────────────

wheel_spacing  = 80;    // Distance between road wheel axle centres (mm)
link_thickness = 12;    // Total thickness of the structural rib (mm)
pivot_hole_dia = 5.2;   // Clearance hole for M5 chassis mounting shoulder bolt
axle_hole_dia  = 4.2;   // Clearance hole for M4 wheel axles


// ── Fixed Geometry Constants ───────────────────────────────────────────────

eyelet_dia = 3.2;       // Clearance hole for M5 overhead spring tensioner rod
$fn        = 128;       // Circle fragment resolution (smooth curves for printing)


// ── Derived Values ─────────────────────────────────────────────────────────

end_r = link_thickness / 2;    // Radius of each rounded end lobe

// X centres of the three features along the beam's long axis:
pivot_cx = end_r;                          // Left end  — chassis pivot
axle_cx  = end_r + wheel_spacing;         // Right end — wheel axle
mid_cx   = end_r + wheel_spacing / 2;     // Centre    — spring eyelet

// Shared Y centre (mid-width of beam):
beam_cy  = end_r;


// ── Main Geometry ──────────────────────────────────────────────────────────

difference() {

    // ── Solid Body ──────────────────────────────────────────────────────────
    // Stadium shape = rectangular spine + left lobe + right lobe
    union() {

        // Central rectangular spine
        translate([end_r, 0, 0])
            cube([wheel_spacing, link_thickness, link_thickness]);

        // Left rounded end — chassis pivot boss
        translate([pivot_cx, beam_cy, 0])
            cylinder(h = link_thickness, r = end_r);

        // Right rounded end — road wheel axle boss
        translate([axle_cx, beam_cy, 0])
            cylinder(h = link_thickness, r = end_r);
    }


    // ── Subtracted Through-Holes ────────────────────────────────────────────
    // Each hole is over-extended by 1 mm top and bottom (z = -1, h += 2) to
    // guarantee a clean Boolean cut regardless of floating-point coincidence.

    // M5 chassis shoulder bolt — pivot end (left)
    translate([pivot_cx, beam_cy, -1])
        cylinder(h = link_thickness + 2, d = pivot_hole_dia);

    // M4 road wheel axle — axle end (right)
    translate([axle_cx, beam_cy, -1])
        cylinder(h = link_thickness + 2, d = axle_hole_dia);

    // M3.2 spring tensioner retention eyelet — top-centred, vertical (Z-axis)
    translate([mid_cx, beam_cy, -1])
        cylinder(h = link_thickness + 2, d = eyelet_dia);
}
