// Deliberately non-manifold geometry: two cubes touching only along a shared edge.
cube([20, 20, 10]);
translate([20, 20, 0])
    cube([20, 20, 10]);
