// Bracket with a severe unsupported 90-degree horizontal overhang.
$fn = 36;

difference() {
    union() {
        // Vertical post
        cube([10, 30, 40]);
        // Severe 90-degree horizontal shelf at Z = 32 (30 mm unsupported overhang)
        translate([10, 0, 32])
            cube([30, 30, 8]);
    }
    // Two M4 mounting holes on the shelf top
    for (y = [8, 22]) {
        translate([28, y, 31])
            cylinder(d = 4.4, h = 10);
    }
    // Two M4 mounting holes on the vertical post
    for (y = [8, 22]) {
        translate([-1, y, 12])
            rotate([0, 90, 0])
                cylinder(d = 4.4, h = 12);
    }
}
