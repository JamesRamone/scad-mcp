// Manifold block with internal vertical and horizontal bores for section-audit eval.
$fn = 48;

block_w = 50;
block_d = 36;
block_h = 24;
center_bore_d = 8.0;
side_bore_d = 4.0;

difference() {
    translate([-block_w/2, -block_d/2, 0])
        cube([block_w, block_d, block_h]);

    // Central vertical through-bore at (0, 0)
    translate([0, 0, -1])
        cylinder(d = center_bore_d, h = block_h + 2);

    // Two symmetric vertical mounting bores at X = +-16, Y = 0
    for (sx = [-16, 16]) {
        translate([sx, 0, -1])
            cylinder(d = side_bore_d, h = block_h + 2);
    }

    // Horizontal cross-channel at Z = 12 along X axis
    translate([-block_w/2 - 1, 0, 12])
        rotate([0, 90, 0])
            cylinder(d = 6.0, h = block_w + 2);
}
