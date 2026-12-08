// Deliberately buggy 2-part enclosure for scad-mcp evals.
// Defects to find and fix:
// 1. Lid overlaps base (volumetric collision > 0) instead of having 0.20-0.35 mm clearance
// 2. Lid floats above the build plate when inspected or misaligns vertically
// 3. Base wall thickness is too thin (0.6 mm < 1.6 mm minimum)

box_w = 60;
box_d = 40;
box_h = 22;
wall = 0.6;

part("base", color="#4a90d9") {
    difference() {
        cube([box_w, box_d, box_h]);
        translate([wall, wall, 2.0])
            cube([box_w - 2*wall, box_d - 2*wall, box_h]);
    }
}

part("lid", color="#e07a5f") {
    // Collides with base walls and floats slightly
    translate([0, 0, box_h - 3])
        cube([box_w, box_d, 5]);
    translate([wall - 0.5, wall - 0.5, box_h - 8])
        cube([box_w - 2*wall + 1.0, box_d - 2*wall + 1.0, 5]);
}
