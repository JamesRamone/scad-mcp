# scad-mcp

**A ~1.4 MB pure-Rust MCP server & CLI that gives AI agents watertight topology checks, BVH inter-part clearance, DFM printability diagnostics, 2D cross-sections, and CPU 4-view renders on top of real OpenSCAD (`--backend=manifold`) + BOSL2.**

`scad-mcp` wraps OpenSCAD in a fast, high-signal verification and visualization loop built for 3D-printable parts and multi-part assemblies—with **zero** Python, `trimesh`, Node.js, GPU/OpenGL, or `Xvfb` dependencies.

<table>
  <tr>
    <td><img src="assets/hero_quad.png" alt="CPU-rendered 4-view quad PNG (Front / Right / Top / Iso)" width="100%" /></td>
    <td><img src="assets/hero_section.png" alt="Pure-Rust 2D cross-section slice showing 0.20 mm lid clearance" width="100%" /></td>
  </tr>
</table>

```text
STATUS: OK | WT=ok NM=0 | parts=2 | comp=2 | tris=4820 | 612ms
BBOX:   80.0 x 55.0 x 27.2 mm (vol=39969.0 mm³)
DFM:    bed=4182.4 mm² | overhang(>45°)=12.4% (4133.7 mm²) | min_wall=2.00mm | max_bridge=2.5 mm
PARTS:  base <-> lid: clearance=0.20 mm (collision=0)
```

## Features

- **Lean 4-tool MCP surface (<800 tokens total schema):** `spec`, `eval`, `section`, and `export` over standard newline-delimited JSON-RPC 2.0 stdio, accepting either on-disk `file` paths or inline `code`.
- **Strict geometry & topology verification:** Pure-Rust binary STL analysis checking watertightness (`WT=ok`), non-manifold edges and pinch vertices (`NM=0`), connected components, `f64` bounding box & signed volume, and OpenSCAD stderr `ERROR:` / `assert()` detection (even when OpenSCAD exits `0`).
- **DFM, printability & BVH inter-part clearance:** Per-part bed contact area, floating `z_min` alert, overhangs `>45°` (`%` and `mm²`), `min_wall` thin-wall check, `max_bridge` span, 6-orientation `HINT:`, kinematic `move` sweep, and BVH-accelerated pairwise `part()` checks distinguishing separation clearance, flush `0.00 mm` contact, volumetric collision, and nested containment.
- **CPU 4-view quad PNG renderer:** Pure-Rust `1024×768` software rasterizer producing **Front / Right / Top (or Bottom) / Isometric** views with per-part colors (`part(name, color=...)`), `exploded` and `xray` modes, `cut` 3D cutaway planes, silhouette/crease edges, backface warning tint, axis triad, and scale bar.
- **Pure-Rust 2D cross-section slicing:** Axis-aligned (`z`, `x`, `y`) mesh slicing with contour/hole/area metrics, per-loop centers & diameters (`LOOPS:`), per-part colored PNG output, and CLI SVG export—fully compatible with BOSL2 and `use <...>` files.
- **Named multi-part `.3mf` & binary `.stl` export:** Pure-Rust `.3mf` ZIP packer preserving `part()` names and `unit="millimeter"` for PrusaSlicer, OrcaSlicer, and Bambu Studio.
- **Portable prelude helpers:** Automatic wrapper-based injection of `eps`, `part(name)`, `through_hole`, and `pocket` (leaving `.scad` files untouched during modeling, with `scad-mcp sync <file.scad>` to write standalone GUI definitions on demand).

## Prerequisites

- **Rust toolchain** (`cargo`, Rust 2021 edition) to build from source.
- **OpenSCAD:** A recent [OpenSCAD development snapshot](https://openscad.org/downloads.html#snapshots) with `--backend=manifold` is strongly recommended for fast CSG evaluation. `scad-mcp` detects `--backend` and `--export-format` at startup via `openscad --help` and automatically falls back cleanly on older OpenSCAD releases.
- **BOSL2 (optional, recommended):** Everything in `scad-mcp` works out of the box with zero libraries—`spec()` automatically detects whether BOSL2 is installed and adapts its guidance accordingly. Install [BOSL2](https://github.com/BelfrySCAD/BOSL2) in one command whenever you want it:
  ```bash
  scad-mcp install-bosl2
  ```
  This installs `BelfrySCAD/BOSL2` into your OS's standard OpenSCAD libraries directory (`~/.local/share/OpenSCAD/libraries/BOSL2` on Linux, `~/Documents/OpenSCAD/libraries/BOSL2` on macOS, `%USERPROFILE%\Documents\OpenSCAD\libraries\BOSL2` on Windows).

## Quickstart & Installation

### Option 1 — Prebuilt Binary (No Rust Required)

Download the latest archive for Linux, macOS (Apple Silicon / Intel), or Windows from **GitHub Releases**, extract `scad-mcp` onto your `PATH`, and optionally install BOSL2:

```bash
scad-mcp install-bosl2
```

### Option 2 — Build from Source with Cargo

Install directly into Cargo's bin directory (`~/.cargo/bin/scad-mcp`):

```bash
cargo install --path .

# Optional: install BOSL2 into your OpenSCAD libraries directory
scad-mcp install-bosl2
```

Or build a standalone release binary at `target/release/scad-mcp`:

```bash
cargo build --release
```

### Locating OpenSCAD (`OPENSCAD_BIN`)

By default, `scad-mcp` invokes `openscad` from your `PATH`. If OpenSCAD is installed elsewhere, set `OPENSCAD_BIN`:

- **Linux:** `OPENSCAD_BIN=/usr/local/bin/openscad` (or path to an extracted AppImage)
- **macOS:** `OPENSCAD_BIN=/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD`
- **Windows:** `OPENSCAD_BIN="C:\Program Files\OpenSCAD\openscad.exe"`

## MCP Client Configuration

Add `scad-mcp` to your MCP client configuration (Claude Code, Claude Desktop, Cursor, VS Code, or any stdio MCP client):

```json
{
  "mcpServers": {
    "scad-mcp": {
      "command": "scad-mcp",
      "args": ["mcp"]
    }
  }
}
```

If `scad-mcp` or `openscad` is not on your client's default `PATH`, provide explicit paths:

```json
{
  "mcpServers": {
    "scad-mcp": {
      "command": "/path/to/scad-mcp",
      "args": ["mcp"],
      "env": {
        "OPENSCAD_BIN": "/path/to/openscad"
      }
    }
  }
}
```

<details>
<summary>Tip: Running OpenSCAD inside a container (Distrobox / Toolbox)</summary>

If `openscad` is installed inside a container rather than on the host, export the `openscad` binary once so the host-side `scad-mcp` binary can invoke it cleanly—avoid wrapping `scad-mcp mcp` itself in `distrobox enter`, which can print startup text to `stdout` and corrupt stdio JSON-RPC framing:

```bash
distrobox enter <container-name> -- distrobox-export --bin /usr/local/bin/openscad --export-path ~/.local/bin
```

Then set `"OPENSCAD_BIN": "/path/to/.local/bin/openscad"` in your MCP server `env`.

> **Container timeout note:** On Unix timeouts, `scad-mcp` sends `SIGTERM` to the child process group first (giving wrappers such as `distrobox-enter` / `podman exec` up to 2 s to forward `SIGTERM` into the container) before escalating to `SIGKILL`. If your container runtime does not forward `SIGTERM`, wrap the exported binary with `timeout` (e.g., `timeout -k 2 30s /usr/local/bin/openscad "$@"`).

</details>

## MCP Tools

| Tool | Purpose |
| --- | --- |
| `spec` | Returns a compact (~500-token) OpenSCAD modeling guide (adaptive to whether BOSL2 is installed), prelude API, and FDM clearance defaults. |
| `eval` | Compiles and validates a model (`file` or `code`), returning a ~100-token spatial/DFM/clearance summary (with `Δbbox`/`Δvol` diff) plus a `1024×768` 4-view quad PNG. |
| `section` | Slices the compiled mesh along `z`, `x`, or `y` at `offset` (mm), returning 2D area/contour/bbox metrics, per-loop centers & sizes (`LOOPS:`), and a per-part colored cross-section PNG. |
| `export` | Validates the model (when `strict: true`) and writes a named multi-part `.3mf` (default) or binary `.stl` file. |

Example `eval` and `section` text output:

```text
STATUS: OK | WT=ok NM=0 | parts=2 | comp=2 | tris=4820 | 142ms
BBOX:   60.0 x 40.0 x 24.2 mm (vol=18420.5 mm³, Δvol=+1240.0 mm³)
DFM:    bed=2310.0 mm² | overhang(>45°)=0.0% (0.0 mm²) | min_wall=2.00mm
PARTS:  base <-> lid: clearance=0.20 mm (collision=0)
```

```text
SECTION: Z=8.00 mm (axes X-Y) | contours=5 holes=5 | area=941.30 mm²
BBOX_2D: X=[-50.00..50.00] (100.00 mm) x Y=[-35.00..35.00] (70.00 mm)
LOOPS:   outer(0,0,100x70) | outer(-35,-22.5,Ø7) | outer(-35,22.5,Ø7) | ... | hole(-35,-22.5,Ø2.6)
```

## CLI Usage

```bash
# Print the built-in modeling cheatsheet (adapts to BOSL2 availability)
scad-mcp spec

# Optional: install BelfrySCAD/BOSL2 into the OS OpenSCAD libraries folder
scad-mcp install-bosl2

# Validate a model and render a 4-view quad PNG (with optional -D overrides and --part filters)
scad-mcp eval --out preview.png model.scad
scad-mcp eval -D width=40 --part lid --out lid.png model.scad

# Optionally write standalone prelude definitions into a .scad file for OpenSCAD GUI
scad-mcp sync model.scad

# Slice at Z = 5 mm and save a cross-section PNG or SVG
scad-mcp section --axis z --offset 5.0 --out slice.png model.scad
scad-mcp section --axis y --offset 0.0 --out slice.svg model.scad

# Export a validated named multi-part 3MF or binary STL
scad-mcp export --format 3mf --out assembly.3mf model.scad
scad-mcp export --format stl --out assembly.stl model.scad

# Run the stdio MCP server
scad-mcp mcp
```

## Documentation

- [`SPEC.md`](SPEC.md) — Full technical specification (MCP contract, STL/DFM/BVH algorithms, slicer, renderer, and 3MF packer).
- [`AGENTS.md`](AGENTS.md) — Architecture overview and contributor/agent verification checklist.

## License

Licensed under the [MIT License](LICENSE).
