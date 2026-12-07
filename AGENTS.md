# AGENTS.md — `scad-mcp` Architecture & Contributor Guide

This repository contains **`scad-mcp`**, a single-binary Rust MCP server and CLI that gives AI agents fast, high-signal geometry and visual feedback on top of **OpenSCAD** (`--backend=manifold`) + **BOSL2**.

## 1. Development Environment

Build and test with a standard Rust toolchain (`cargo`) and an OpenSCAD installation (a recent Manifold-enabled snapshot is recommended):

```bash
cargo check
cargo test
cargo clippy --all-targets -- -D warnings
cargo build --release
openscad --version
```

### OpenSCAD & BOSL2 Discovery
- **OpenSCAD binary:** Resolved via the `OPENSCAD_BIN` environment variable (defaults to `"openscad"` on `PATH`).
  - Detect `--backend` and `--export-format` at startup via `<openscad> --help`.
  - Pass `--backend=manifold` when supported and **`--export-format binstl`** whenever exporting STL (modern OpenSCAD snapshots default to ASCII STL otherwise).
- **BOSL2 (optional, required for BOSL2 fixtures):** Searched in `OPENSCADPATH` and standard OpenSCAD user/system library directories (Linux `~/.local/share/OpenSCAD/libraries/BOSL2`, macOS `~/Documents/OpenSCAD/libraries/BOSL2`, Windows `%USERPROFILE%\Documents\OpenSCAD\libraries\BOSL2`, and `/usr[/local]/share/openscad/libraries/BOSL2`).

## 2. Design Non-Negotiables

1. **Single Static-Friendly Rust Binary (~2–4 MB target):**
   - No Python, no `trimesh`, no Node.js, no `Xvfb`, no GPU/OpenGL crates.
   - Keep `Cargo.toml` minimal (`serde`, `serde_json`, `png` only — RFC 4648 base64 encoding and store-mode ZIP/CRC32 3MF packing live in-tree without adding crates). Avoid heavy async runtimes (`std::io` + `std::thread` + `std::process::Command` is simpler and smaller).
2. **Lean MCP Surface (<800 tokens total tool schema):**
   - Expose exactly 4 tools: `spec`, `eval`, `section`, `export` (with `file` or `code` source inputs on the modeling tools).
   - Use newline-delimited JSON-RPC 2.0 over stdio, `isError: true` for tool execution failures, and strict stderr-only logging.
3. **Strict Geometry & Compact Output:**
   - Every `eval` verifies OpenSCAD stderr (`ERROR:` / `assert()`, even when exit status is `0`), watertightness (`WT=ok` / `NM=0`, including pinch vertices), connected components, `f64` bounding box & volume, DFM metrics (bed contact area, `z_min` floating alert, overhangs `>45°` in `%` and `mm²`), and BVH-accelerated pairwise `part()` clearance/contact/collision/containment.
   - Return a compact ~100-token keyed spatial diff (updated only on successful `eval`) alongside the 4-view quad PNG.
4. **Pure-Rust Rendering, Slicing & `.3mf` Export:**
   - Render `1024×768` **Front / Right / Top / Isometric** views directly from parsed STL triangles in pure Rust (single-pass speed, per-part colors, crease/silhouette edges, backface warning tint, 5×7 bitmap labels/scale bar, and zero EGL/driver quirks).
   - Implement `section` by slicing the compiled STL(s) directly in pure Rust (OpenSCAD `projection(cut=true)` wrapping fails on BOSL2 and `use <...>` files).
   - Implement `.3mf` export with a pure-Rust ZIP packer preserving `part()` names and `unit="millimeter"`.

## 3. Module Layout

Read [`SPEC.md`](SPEC.md) for the full technical specification:

1. `src/stl.rs` — Binary STL parser (`bytes.len() == 84 + 50 * n` check, degenerate triangle filtering) + canonical exact `f32::to_bits()` vertex hashing + manifold edge & pinch-vertex topology checks + edge-based connected components + `f64` recomputed normals, bbox, and signed volume.
2. `src/dfm.rs` — Overhang area/`%` (`>45°`), bed-contact area + `z_min` alert, and pure-Rust BVH-accelerated pairwise `part()` clearance (exact triangle-triangle distance, flush contact vs. volumetric piercing, and raycast point-in-mesh containment).
3. `src/section.rs` — Pure-Rust axis-aligned STL plane slicer (`z`/`y`/`x` planes, segment chaining, contour/hole/area calculation, `EMPTY_SLICE` handling, per-part colored PNG & CLI SVG output) with content-hash mesh caching.
4. `src/render.rs` — Pure-Rust `1024×768` orthographic software rasterizer (`depth + normal + part_id + backface` buffer, directional+ambient shading, silhouette/crease post-pass, per-part colors, backface alert tint, 5×7 bitmap labels/axis triad/scale bar) producing a 2×2 quad PNG.
5. `src/export.rs` — Validated binary `.stl` and pure-Rust named multi-part `.3mf` ZIP packer (`unit="millimeter"`, store mode + CRC32).
6. `src/linter.rs` — Idempotent standalone portable prelude sync for on-disk `.scad` files (`// --- scad-mcp portable prelude ---` inserting only used/undefined symbols so files open directly in OpenSCAD GUI), wrapper-based `include` injection of `include_str!("../prelude/agent_prelude.scad")` plus trailing `part()` override, conditional `$fn = 48` (only when none of `$fn`/`$fa`/`$fs` is set), and BOSL2 library path verification.
7. `src/openscad.rs` — `openscad --backend=manifold --export-format binstl` runner (`OPENSCAD_BIN`, RAII temp dirs, timeout, stderr `ERROR:`/`assert()` detection, `ECHO: "SCAD_MCP_PART"` runtime discovery, and parallel `-D '_SCAD_MCP_PART=...'` builds via `std::thread::scope`).
8. `src/diff.rs` — Keyed transactional state cache (`Δbbox`, `Δvolume`, `Δcomponents`), updated only on successful `eval`.
9. `src/mcp.rs` & `src/main.rs` — Newline-delimited stdio MCP JSON-RPC 2.0 server (with built-in base64 encoder, adaptive `spec()` for BOSL2 availability, `initialize` `instructions`, and `isError: true` semantics) + CLI subcommands (`eval`, `section`, `export`, `spec`, `install-bosl2`, `mcp`).

## 4. Verification Checklist

- `cargo test` passes with unit tests covering:
  - STL topology: watertight cube, open shell, non-manifold edge, non-manifold pinch vertex, degenerate triangle filtering, large-coordinate (`>200 mm`) watertightness, and ASCII/truncated STL rejection.
  - DFM & BVH clearance: overhang `%`/`mm²`, bed contact & floating `z_min`, separated parts exact clearance, flush `0.00 mm` contact vs. volumetric collision, and fully nested/contained part detection.
  - Pure-Rust `section`: `z`/`x`/`y` slicing with outer contour + internal hole area, and `EMPTY_SLICE` handling.
  - Linter/prelude: `$fn` injected only when `$fn`/`$fa`/`$fs` are all absent; wrapper preserves line numbers.
  - Renderer & exporter: valid `1024×768` 4-view PNG generation and valid multi-part `.3mf` archive containing `unit="millimeter"` and named `<object>` entries.
- End-to-end tests with real `openscad` + `BOSL2`:
  - Multi-part BOSL2 fixture using `part("base")` and `part("lid")` passes `eval` with `WT=ok NM=0`, accurate inter-part clearance, and a valid 4-view PNG.
  - `section` succeeds on the BOSL2 fixture and produces a valid slice PNG/SVG.
  - `export --format 3mf` writes a valid named multi-part `.3mf`.
  - Trailing `assert(false)` after valid geometry fails `eval --strict` despite OpenSCAD exiting `0`.
- `cargo clippy --all-targets -- -D warnings` passes cleanly.
