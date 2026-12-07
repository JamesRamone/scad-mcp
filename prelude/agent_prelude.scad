// agent_prelude.scad — Embedded automatically by scad-mcp via `include`.
// Provides overshoot-safe helpers and runtime part tagging.

_SCAD_MCP_EPS = 0.02;
eps = _SCAD_MCP_EPS;
_SCAD_MCP_PART = "";

// Tag a top-level part for per-part clearance, colored rendering, and named 3MF export.
// Keep part() calls as siblings (do not nest part() inside another part()).
module part(name, color=undef) {
    assert(is_string(name) && len(name) > 0, "part() name must be a non-empty string");
    if (_SCAD_MCP_PART == "") echo("SCAD_MCP_PART", name, color);
    if (_SCAD_MCP_PART == "" || _SCAD_MCP_PART == name) children();
}

// Overshoot-safe Z-axis cylindrical through-hole centered in X/Y, spanning Z=[at[2]..at[2]+h]
module through_hole(d, h, at = [0, 0, 0]) {
    translate([at[0], at[1], at[2] - _SCAD_MCP_EPS])
        cylinder(d = d, h = h + 2 * _SCAD_MCP_EPS, center = false);
}

// Overshoot-safe Z-axis rectangular pocket (top-open by _SCAD_MCP_EPS; `at` is the pocket bottom)
module pocket(size, at = [0, 0, 0], center_xy = true) {
    translate(at)
        translate([center_xy ? -size[0]/2 : 0, center_xy ? -size[1]/2 : 0, 0])
            cube([size[0], size[1], size[2] + _SCAD_MCP_EPS], center = false);
}
