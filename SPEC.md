# `scad-mcp` Technical Specification

## Overview

`scad-mcp` is a single-binary Rust MCP server and CLI that wraps **OpenSCAD** (`--backend=manifold`) + **BOSL2** with an agent-first feedback loop for 3D-printable mechanical CAD:

- **Wrapper-based prelude injection** (`include` of embedded `agent_prelude.scad`: `eps`, `part(name)`, `through_hole`, `pocket`) with exact user line numbers and relative-path preservation
- **Pure-Rust STL topology, DFM & BVH clearance analysis** (watertightness, non-manifold edges & pinch vertices, connected components, overhangs, bed contact, exact inter-part clearance/contact/collision/containment)
- **Transactional spatial diffs** (`Δbbox`, `Δvolume`, `Δcomponents`) keyed per model
- **Pure-Rust 1024×768 4-view quad PNG renderer** (Front / Right / Top / Isometric with per-part colors, crease/silhouette edges, backface warning tint, and scale bar)
- **Pure-Rust 2D cross-section slicer** (axis-aligned STL slicing with per-part colored PNG + CLI SVG export)
- **Pure-Rust named multi-part `.3mf` & binary `.stl` export** (`unit="millimeter"`, preserving `part()` names)

---

## 1. CLI & MCP Interface

### CLI Subcommands
```text
scad-mcp mcp                                                    # Run stdio MCP JSON-RPC 2.0 server
scad-mcp spec                                                   # Print ~500-token agent cheatsheet (adaptive to BOSL2)
scad-mcp install-bosl2 [--dir <path>] [--force]                 # Install BelfrySCAD/BOSL2 into OpenSCAD libraries dir
scad-mcp sync <file.scad>                                       # Idempotently write standalone portable prelude into <file.scad>
scad-mcp eval [--strict] [-D key=val]... [--part <name>]... [--view quad|bottom|exploded|xray] [--cut x|y|z=<mm>] [--nozzle <mm>] [--move part:dx,dy,dz[:steps]] [--out quad.png] <file.scad>
scad-mcp section --offset <mm> [--z <mm>] [--axis z|x|y] [-D key=val]... [--part <name>]... [--out slice.png|slice.svg] <file.scad>
scad-mcp export --format 3mf|stl --out <path> [--strict] [-D key=val]... [--part <name>]... <file.scad>
```

### MCP Tools (4 tools, <800 tokens total schema)

All modeling tools (`eval`, `section`, `export`) accept **either** `file: string` (path to an on-disk `.scad` file, preferred when editing files) **or** `code: string` (inline OpenSCAD source); exactly one must be provided.

1. **`spec`**
   - **Inputs:** `{}`
   - **Output:** Compact ~500-token reference covering:
     - Units (`mm`), coordinate convention (`+Z` up, rest model on `Z = 0`)
     - `$fn` policy (`48` auto-injected only if none of `$fn`/`$fa`/`$fs` is set; use `64+` for export)
     - Embedded `agent_prelude.scad` API (`eps`, `part("name") { ... }`, `through_hole(d, h, at)`, `pocket(size, at, center_xy)`) and the rule to keep `part()` calls as siblings (never nested)
     - Adaptive BOSL2 guidance: includes BOSL2 quick-start (`include <BOSL2/std.scad>`, `cuboid`, `cyl`, `diff()`/`tag("remove")`) when BOSL2 is installed, or instructs the agent to use standard OpenSCAD primitives (`cube`, `cylinder`, `linear_extrude`) and `agent_prelude.scad` helpers when BOSL2 is absent.
     - FDM clearance defaults (`0.1 mm` press-fit, `0.2 mm` sliding, `0.4 mm` loose)
     - `assert()` conventions and `section` axis/offset mapping

2. **`eval`**
   - **Inputs:**
     - `file?: string` — Path to `.scad` file (mutually exclusive with `code`)
     - `code?: string` — Inline OpenSCAD source (mutually exclusive with `file`)
     - `params?: object` — OpenSCAD `-D` parameter overrides (booleans, finite numbers, strings, nested arrays; `_SCAD_MCP_*` reserved; setting `$fn`/`$fa`/`$fs` suppresses `$fn=48` defaulting)
     - `parts?: string[]` — Filter compilation, analysis, and rendering to named `part()`s
     - `strict: bool` (default `true`) — Enforce watertightness, `NM=0`, outward winding, no untagged geometry mixed with `>= 2` `part()` calls, and fail on fatal OpenSCAD `WARNING:` diagnostics (unknown variables/modules/functions, missing `include`/`use`/`import` files, `undefined operation`, `Unable to convert` parameters). On clean multi-part models (`>= 2` `part()` calls with no untagged geometry), `eval` and `.3mf` export validate `WT`/`NM`/winding per-part so flush-contact inlays/lids pass `strict=true` even when the unioned STL has a kissing-seam NM edge (`.stl` export still validates the combined union mesh). Setting `strict=false` relaxes those geometry/part checks and keeps fatal warnings as `WARN:` (appending `(+N more warnings)` when truncated) while still failing on any OpenSCAD `ERROR:`, failed `assert()`, timeout, or non-zero exit.
     - `render: bool` (default `true`) — Include 4-view quad PNG as MCP `image` content
     - `nozzle?: number` (default `0.4`) — Nozzle diameter in `mm` for `min_wall < 2 * nozzle` thin-wall checks
     - `view?: "quad" | "bottom" | "exploded" | "xray"` (default `"quad"`) — Pure-Rust render mode (`bottom` replaces `TOP` with `-Z` bottom-up camera; `exploded` shifts `part()`s outward from assembly centroid; `xray` renders a 2-layer depth-peel translucent view)
     - `cut?: { axis: "x"|"y"|"z", offset: number }` — 1-plane Sutherland-Hodgman 3D cutaway clip during quad rendering
     - `move?: { part: string, translate?: [number, number, number], rotate?: [number, number, number], origin?: [number, number, number], steps?: number }` — Pure-Rust kinematic sweep (`steps` `1..=32`) checking clearance/collision/containment at every step and rendering the colliding or final pose
   - **Output:**
     - Text block (~100 tokens):
       ```text
       STATUS: OK | WT=ok NM=0 | parts=2 | comp=2 | 142ms
       BBOX:   60.0 x 40.0 x 24.2 mm (vol=18420.5 mm³, Δvol=+1240.0 mm³)
       DFM:    bed=2310.0 mm² | overhang(>45°)=0.0% (0.0 mm²)
       PARTS:  base <-> lid: clearance=0.20 mm (collision=0)
       ```
       - If `|z_min| > 0.05 mm`, append `z_min=<v>mm` to `DFM` (alerts if model floats off build plate).
       - If `WT != ok`, report `vol=n/a (open)` instead of an invalid signed volume.
       - On large multi-part assemblies, `PARTS:` shows all collisions and contacts plus up to the 8 closest separated pairs, appending `(+K more separated pairs)` when truncated.
     - Image content (if `render: true`): Base64-encoded 1024×768 2×2 quad PNG (`mimeType: "image/png"`).

3. **`section`**
   - **Inputs:**
     - `file?: string` / `code?: string` (mutually exclusive, one required)
     - `offset: number` (required) — Slice plane position in `mm` along `axis`
     - `axis: "z" | "x" | "y"` (default `"z"`)
   - **Output:**
     - Compact text summary: slice plane & 2D axis labels, contour & hole count, slice area (`mm²`), 2D slice bbox, and per-part spans (or `EMPTY_SLICE` with the model's valid range along `axis` when the plane misses the mesh).
     - Image content: Base64-encoded 2D cross-section PNG (per-part colored contours + coordinate axes + scale bar). Raw SVG is never dumped into MCP text output (SVG export is CLI-only via `--out slice.svg`).

4. **`export`**
   - **Inputs:**
     - `file?: string` / `code?: string` (mutually exclusive, one required)
     - `out: string` (required) — Destination file path (reject paths ending in `.scad` or symlinks resolving to `.scad`)
     - `format: "3mf" | "stl"` (default `"3mf"`)
     - `strict: bool` (default `true`) — Same validation contract as `eval`: `strict=false` relaxes topology/winding/untagged/fatal-warning checks while still failing on OpenSCAD `ERROR:` / `assert()` / timeout / non-zero exit. Under `strict=false` with untagged geometry mixed with `>= 2` `part()` calls, `.3mf` export falls back to exporting the combined assembly as a single `name="model"` object with a `WARN:` rather than duplicating untagged geometry into every part.
   - **Output:** Confirmation with canonical output path, byte size, exported part names, and final `WT`/`NM`/`bbox` summary.

### MCP Stdio Protocol Contract (`src/mcp.rs`)
- **Transport:** Newline-delimited JSON-RPC 2.0 over `stdin`/`stdout` (standard MCP stdio framing; **not** LSP `Content-Length` headers).
- **Lifecycle:** Support `initialize` (returning `protocolVersion`, `capabilities: { tools: {} }`, `serverInfo`, and a concise ~40-token `instructions` field nudging agents to call `spec` once), `notifications/initialized`, `ping`, `tools/list`, and `tools/call`.
- **Error semantics:** Tool execution failures (OpenSCAD syntax error, failed `assert()`, `strict` topology failure, invalid arguments) return a normal JSON-RPC result with `isError: true` and diagnostic text (plus rendered PNG if geometry was produced), reserving JSON-RPC protocol errors for malformed requests or unknown methods.
- **Image encoding:** Built-in ~25-line RFC 4648 base64 encoder (no extra crate), returning `{ "type": "image", "data": "<b64>", "mimeType": "image/png" }`.
- **Stdout discipline:** Never write logs, warnings, or subprocess output to `stdout`; all diagnostics go to `stderr`.

---

## 2. Pre-Flight Linter, Prelude Injection & Part Discovery (`src/linter.rs`)

Before invoking `openscad`:
1. **Read-only modeling tools & explicit `scad-mcp sync` (`file` inputs):**
   - `eval`, `section`, and `export` are strictly read-only on user `.scad` files on disk. If an on-disk `.scad` file uses undefined `agent_prelude.scad` symbols (`eps`, `part`, `through_hole`, `pocket`), `eval` emits a 1-line `NOTE:` listing them and suggesting `scad-mcp sync <file.scad>`.
   - Running `scad-mcp sync <file.scad>` idempotently writes minimal standalone definitions for only the used/undefined prelude symbols:
     - When `eps` is needed, maintains a compact 1-line `/* [Hidden] */ eps = 0.02; /* [Global] */ // scad-mcp` header at the top so top-level variable assignments (`x = base + eps;`) see `eps` in declaration order without hiding Customizer tabs below (automatically migrating any legacy multi-line eps block).
     - Maintains needed module stubs (`part`, `through_hole`, `pocket`) in a delimited block at the **bottom** of the `.scad` file (`// --- scad-mcp portable prelude ---` ... `// --- end scad-mcp portable prelude ---`) so OpenSCAD Customizer parameters above are never interrupted.
2. **Wrapper-based prelude injection & `part()` override (exact line numbers & relative paths):**
   - Write `include_str!("../prelude/agent_prelude.scad")` into the invocation's temp directory as `scad_mcp_prelude.scad`, plus a tiny `scad_mcp_part_override.scad` defining only `part()` for `_SCAD_MCP_PART` discovery/filtering.
   - For `code` inputs, write the user source unmodified to `model.scad` in the temp dir; for `file` inputs, reference the canonical on-disk path directly.
   - Generate a tiny `driver.scad` wrapper:
     ```scad
     $fn = 48; // omitted if user source sets any of $fn, $fa, or $fs
     include <.../scad_mcp_prelude.scad>
     include </abs/path/to/model_or_user.scad>
     include <.../scad_mcp_part_override.scad>
     ```
   - **Must use `include` (not `use`)** because OpenSCAD's `use` does not import variables (`eps`, `_SCAD_MCP_EPS`, `_SCAD_MCP_PART`).
   - Placing `scad_mcp_part_override.scad` **after** the user include leverages OpenSCAD's "last module definition wins" rule so `part()` discovery and `-D '_SCAD_MCP_PART=...'` filtering work seamlessly even when the user's `.scad` file defines a standalone `module part(name) { children(); }` stub.
   - Because user code lives inside its own included file, OpenSCAD reports **exact 1-based line numbers** matching the on-disk file and relative `include`/`use`/`import()` statements resolve relative to the user's directory.
3. **Pre-flight lint checks:**
   - Check whether any of `$fn`, `$fa`, or `$fs` is assigned at top-level (depth 0, outside comments/strings). Only inject `$fn = 48;` into `driver.scad` (at top, never via `-D`, which overrides user top-level assignments) if **none** of the three is set at top-level (call-site kwargs such as `cylinder(..., $fn=6)` do not suppress global `$fn=48` defaulting); emit a brief note when defaulted.
   - Reject source paths containing `>`, `\n`, or `\r` cleanly before generating `driver.scad`.
   - If `BOSL2/` is referenced, verify `BOSL2/std.scad` exists in OpenSCAD library paths (`$OPENSCADPATH` or standard OS OpenSCAD library directories) and return a 1-line hint telling the user/agent to run `scad-mcp install-bosl2` (or drop BOSL2 and use standard primitives) if missing.
   - `install-bosl2 [--dir <path>] [--force]` resolves relative `--dir` paths against the current working directory; if `--dir` does not end in `BOSL2` (case-insensitive) and does not already contain `std.scad`, it treats `--dir` as the OpenSCAD libraries directory and installs into `<dir>/BOSL2` (preserving sibling folders such as `MCAD/` even under `--force`, and refusing `--force` deletion on any non-empty directory missing `std.scad` and not named `BOSL2`).
   - Do **not** warn on bare `difference()` (high false-positive rate with BOSL2 `diff()` and non-axial cuts).
4. **Runtime part discovery (`part(name)`):**
   - Users tag multi-part models with sibling `part("base") { ... }` / `part("lid") { ... }` calls.
   - During the initial full-assembly eval (`_SCAD_MCP_PART=""`), `part()` emits `ECHO: "SCAD_MCP_PART", "<name>"`. `scad-mcp` collects and deduplicates part names in first-seen order from stderr—no brittle `.scad` text slicing, and full compatibility with shared variables, loops, conditionals, modules, `assert()`, and BOSL2.

---

## 3. OpenSCAD Runner (`src/openscad.rs`)

- **Binary configuration:** Read `OPENSCAD_BIN` env var (default `"openscad"`).
- **Capability detection:** At startup, run `<openscad> --help` once to detect `--backend` and `--export-format`. Always pass `--backend=manifold` when supported and **`--export-format binstl`** whenever exporting `.stl` (modern OpenSCAD snapshots default to ASCII STL otherwise).
- **Temp isolation & timeout:** Create an exclusive, unpredictable temp directory per invocation (`create_dir` with PID + timestamp + counter entropy, cleaned up automatically via RAII `Drop`). Enforce a configurable timeout (`SCAD_MCP_TIMEOUT_SECS`, default `30s`). On Unix, launch OpenSCAD in its own process group (`process_group(0)`) and send `SIGKILL` to `-pid` on timeout so wrapper scripts and grandchildren are terminated cleanly, while draining capped stdout/stderr buffers (`4 MiB`).
- **Strict stderr parsing:** Do **not** rely on exit status alone—OpenSCAD exits `0` even when `assert()` fails if geometry was emitted before it. Skip `ECHO:` lines before matching diagnostics, parse stderr for all `ERROR:` / `WARNING:` / `TRACE:` (capped on errors) lines, scrub internal wrapper paths and temp-relative `../../...` user file paths, fail whenever any `ERROR:` line (including `ERROR: Assertion ... failed`) is present, and classify fatal typo/missing-file warnings (`Ignoring unknown variable/module/function`, `Can't find include file`, `Can't open library/import file/file`, `undefined operation`, `Unable to convert`) so they fail `strict=true` `eval`/`export` (while remaining `WARN:` under `strict=false`).
- **Per-part compilation & untagged probe:** When the full-assembly eval discovers `>= 2` distinct `SCAD_MCP_PART` names, compile each part plus an untagged-geometry probe (`-D '_SCAD_MCP_PART="__SCAD_MCP_NONE__"'`) in a bounded worker pool (`available_parallelism().clamp(1, 8)`) to `<part>.stl`, flagging untagged top-level geometry mixed with `part()` calls.

---

## 4. Pure-Rust STL, DFM & Clearance Analyzer (`src/stl.rs`, `src/dfm.rs`)

- **Binary STL parser:**
  - Verify `bytes.len() >= 84` and `bytes.len() == 84 + 50 * tri_count` (never trust `"solid"` header sniffing; reject ASCII/truncated STLs with a clear error).
  - Parse `[normal, v0, v1, v2, attr]` records, discarding only non-finite triangles or triangles with repeated vertex keys (`k0 == k1 || k1 == k2 || k2 == k0`). Retain collinear 3-distinct-vertex triangles (e.g. Manifold T-junction seam triangles) with `area = 0.0` and `normal = [0.0, 0.0, 0.0]` so edge manifoldness, pinch-vertex checks, connected components, and STL/3MF export stay watertight, while skipping `area == 0.0` triangles in DFM, BVH/pierce/overlap checks, section slicing, and rasterization.
  - Recompute unit triangle normals in `f64` from `(v1 - v0) × (v2 - v0)` for non-degenerate triangles (do not trust stored STL normals).
- **Vertex hashing & topology checks:**
  - Canonicalize vertex keys by **exact `f32::to_bits()`** (mapping `-0.0` to `+0.0`). Avoid fixed grid quantization (e.g. `1e-5 mm`), which splits vertices across grid boundaries at `>= 100 mm` where `f32` ULP approaches/exceeds `1e-5 mm`.
  - **Edge manifoldness:** Every undirected edge must appear exactly twice with opposite orientations (`(a -> b) == 1` and `(b -> a) == 1`). Count open boundary edges (`count == 1`), orientation mismatches, and non-manifold edges (`count > 2`).
  - **Pinch-vertex check:** Verify in $O(k)$ time per vertex (via Union-Find over adjacent vertex-fan edges) that each vertex's incident triangles form a single edge-connected fan; vertices with `> 1` fan count toward `NM`.
  - **Connected components:** Union-Find across any edge with `total == 2` incident triangles so a single flipped face does not split connected components.
- **Geometry & DFM metrics (all accumulated in `f64`):**
  - Exact `bbox` (`min`, `max`, `size`).
  - Signed volume via divergence theorem: $\frac{1}{6} \sum v_0 \cdot (v_1 \times v_2)$ (only reported as valid when `WT=ok`).
  - `bed_contact_area`: sum of triangle areas where all 3 vertices have $|z - z_{\min}| < 0.05\text{ mm}$ and recomputed unit normal $n_z < -0.9$. Flag `z_min` in DFM output when $|z_{\min}| > 0.05\text{ mm}$.
  - `overhang`: total area (`mm²`) and percentage of total surface area with $n_z < -\cos(45^\circ)$ excluding bed-contact faces.
- **BVH-accelerated inter-part clearance & collision:**
  - Build a pure-Rust AABB **BVH** per `part()` mesh (~100 lines, zero external crates).
  - **Volumetric collision vs. flush contact:** Traverse BVH-vs-BVH to test strict non-coplanar triangle-triangle piercing (with `1e-4 mm` tolerance, also verifying the 3D midpoint of the intersection segment lies `> 1e-4 mm` from all edges of both triangles so grazing rotated `f32` edges do not false-collide). Distinguish coplanar/touching faces (`clearance=0.00 mm, contact`, `collision=0`) from volumetric penetration (`collision=1`).
  - **Containment (nested parts) check:** Whenever two parts' AABBs overlap and no triangles intersect, run a raycast point-in-mesh parity test (one vertex of A against B's BVH, and one vertex of B against A's BVH). If either is inside, report `collision=1 (contained)` and `clearance=0.00 mm`.
  - **Exact minimum clearance:** Best-first branch-and-bound BVH-vs-BVH traversal computing exact **triangle-triangle distance** (not vertex-only), pruning node pairs whose AABB distance exceeds the current best distance.

---

## 5. Pure-Rust Cross-Section Slicer (`src/section.rs`)

Wrapping arbitrary `.scad` files in `projection(cut=true) { ... }` causes OpenSCAD parser errors on BOSL2 and any script containing `use <...>`. Instead, `section` slices the compiled binary STL mesh(es) directly in pure Rust:

- **Plane & 2D axis conventions:**
  - `axis = "z"` (`Z = offset`) → 2D axes `(u = +X, v = +Y)`
  - `axis = "y"` (`Y = offset`) → 2D axes `(u = +X, v = +Z)` (Front cross-section)
  - `axis = "x"` (`X = offset`) → 2D axes `(u = +Y, v = +Z)` (Right cross-section)
- **Mesh caching:** Cache the most recent valid compiled mesh(es) keyed by source + local dependency (`include`/`use`/`import`/`surface`) content hash (bypassing cache if dependencies cannot be statically resolved) so `eval` followed by `section` executes in `< 1 ms` without re-running OpenSCAD.
- **Algorithm:** Intersect all non-zero-area triangles straddling the plane (using `f32`-aware magnitude-scaled boundary tolerances `max(1e-6, |bound| * 4 * f32::EPSILON)` with symmetric inward nudging, and perturbing exact vertex hits by `1e-6 mm` to avoid double-counting) to collect oriented 2D segments, chain segments into verified closed loops or unclosed open chains, and compute signed loop areas (outer contours vs. internal holes, omitting open chains from area) and exact 2D bounding boxes per part.
- **Outputs:**
  - If no triangles cross the plane or no finite-area contour survives, return `EMPTY_SLICE` (reporting a tangent/degenerate slice when `offset` lies within the valid `[min..max]` range, or `misses mesh` with the valid range when outside).
  - Rasterize filled/outlined per-part 2D contours with grid/axes/scale bar to PNG (`800×600`) for MCP and CLI `.png`.
  - Write clean 2D `<svg>` (with corrected `+v` orientation and `mm` units) when CLI `--out *.svg` is requested.

---

## 6. Pure-Rust 4-View Quad Renderer (`src/render.rs`)

- **Canvas:** `1024×768` total → four `512×384` viewports (sharp enough to read small M3 holes, chamfers, and clearances):
  - Top-Left **`FRONT`**: camera at `-Y` looking `+Y` (`+X` right, `+Z` up)
  - Top-Right **`RIGHT`**: camera at `+X` looking `-X` (`+Y` right, `+Z` up)
  - Bottom-Left **`TOP`**: camera at `+Z` looking `-Z` (`+X` right, `+Y` up)
  - Bottom-Right **`ISO`**: camera at `(+1, -1, +1)` looking toward center (`+Z` up)
- **Projection & buffers:** Orthographic projection auto-fitted to assembly bbox with 10% margin; per-pixel `(depth, normal, part_id, is_backface)` buffer, with edge rasterization into the g-buffer for sub-pixel/thin triangles (`< 1 px` span or `< 1 px²` area) so thin plates remain visible.
- **Shading & readability:**
  - Two-sided directional + ambient lighting with distinct muted categorical colors per `part()`.
  - Bright magenta/red interior tint on back-facing triangles so open or inverted shells stand out immediately.
  - Screen-space **silhouette + crease post-pass**: darken pixels where neighbor depth jumps beyond a slope-aware footprint threshold `(1.5 / px_per_mm) / max(0.15, |n · view|)` or neighbor normal angle exceeds `30°` (makes pockets, fillets, shallow notches, and holes pop cleanly).
  - Clean neutral light studio background, built-in 5×7 bitmap pixel font for viewport labels (`FRONT`, `RIGHT`, `TOP`, `ISO`), axis triad, and scale bar / bbox readout.
- **Encoding:** PNG via `png` crate (zero GPU/EGL/font dependencies).

---

## 7. Pure-Rust `.3mf` & Binary `.stl` Exporter (`src/export.rs`)

- **Validation:** Same `strict` / fatal-error contract as `eval` before writing the output file. Reject output paths ending in `.scad` or symlinks resolving to `.scad` (including dangling symlinks).
- **`--format stl`:** Export binary STL (`--export-format binstl`) directly from the validated mesh.
- **`--format 3mf`:** Pack the validated per-part mesh(es) (or single assembly mesh) directly in pure Rust into a standard 3MF package:
  - Entries: `[Content_Types].xml`, `_rels/.rels`, and `3D/3dmodel.model`.
  - `<model unit="millimeter" ...>` containing one `<object id="..." type="model" name="<part>">` per part with deduplicated `<vertices>` and `<triangles>`, referenced in `<build><item objectid="..."/></build>`.
  - Packaged using ZIP store mode + built-in CRC32 (~60 lines of Rust, zero additional crates). Preserves exact `part()` names in PrusaSlicer / OrcaSlicer / Bambu Studio without `--enable=lazy-union` semantic breakage, and guarantees exported geometry matches the validated triangles bit-for-bit.

---

## 8. Transactional Spatial Diff (`src/diff.rs`)

- Key stored `EvalSummary` entries by model identifier (canonical `file` path or `"<inline>"`), kept in memory for MCP or written atomically to the OS cache directory (`$XDG_CACHE_HOME/scad-mcp/diff-cache.json` / `~/.cache/scad-mcp/diff-cache.json` on Linux) for CLI.
- **Baseline hygiene:** Update the cached state **only on successful `eval`** so a transient syntax or `assert()` error never wipes the spatial diff baseline.
- Compute `Δvol`, `Δbbox` (`Δx`, `Δy`, `Δz`), and `Δcomponents` against the previous baseline.
