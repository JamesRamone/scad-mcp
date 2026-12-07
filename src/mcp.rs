//! Newline-delimited stdio MCP JSON-RPC 2.0 server, built-in RFC 4648 base64
//! encoder, compact `spec` cheatsheet, and shared modeling engine (`eval`,
//! `section`, `export`) used by both MCP and CLI subcommands.

use std::collections::{BTreeMap, HashMap};
use std::io::{self, BufRead, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Instant;

use serde_json::{json, Value};

use crate::dfm::{
    analyze_all_part_pairs_with_bvhs, analyze_motion_sweep_with_bvhs, compute_part_dfm, Bvh,
    DfmMetrics, MoveSpec, PartPairReport,
};
use crate::diff::{DiffStore, EvalSummary};
use crate::export::{export_3mf, export_stl, validate_export_path, ExportFormat};
use crate::linter::{
    compute_source_hash_with_options, deduplicate_parts_filter, find_bosl2_dir,
    json_to_openscad_literal, validate_param_key, CompileOptions, SourceInput,
};
use crate::openscad::{compile_model_with_options, is_fatal_openscad_warning, CompileOutput};
use crate::render::{render_quad_png_with_options, CutPlane, RenderOptions, ViewMode};
use crate::section::{
    render_section_png, render_section_svg, slice_parts_with_colors, SectionAxis, SectionResult,
};
use crate::stl::Mesh;

const MCP_INSTRUCTIONS: &str = "scad-mcp builds and verifies 3D-printable OpenSCAD CAD. Call `spec` once before writing OpenSCAD code, iterate with `eval` and `section`, and finish with `export`.";

const SPEC_HEADER: &str = r##"# scad-mcp OpenSCAD Agent Reference

## Coordinates & Units
- Units: millimeters (mm). Right-handed Z-up (+Z up).
- Rest printable models on the build plate at Z = 0 (`z_min = 0`); `eval` flags `z_min` if `|z_min| > 0.05 mm`.

## Resolution ($fn / $fa / $fs)
- If none of `$fn`, `$fa`, or `$fs` is set, `scad-mcp` auto-injects `$fn = 48;` for fast iteration.
- Set `$fn = 64;` (or `96` / `$fa=5; $fs=0.4;`) explicitly for smooth final export.

## Auto-Included & Portable Prelude (`agent_prelude.scad`)
Available automatically in `eval`/`section`/`export` (on-disk `.scad` files are never modified by modeling tools); run `scad-mcp sync <file.scad>` when you want to write a minimal idempotent `// --- scad-mcp portable prelude ---` block into the file so it opens standalone in OpenSCAD GUI:
- `eps` (`0.02`): boolean overshoot epsilon to prevent coplanar z-fighting.
- `part("name", color=undef) { ... }`: tag top-level parts for pairwise clearance/collision checks, kinematic sweeps, distinct render colors (optional `"#RRGGBB"` or `[r,g,b]`), `parts` filtering, and named multi-part `.3mf` export. Keep `part()` calls as top-level siblings — never nest `part()` inside another `part()`.
- `through_hole(d, h, at=[0,0,0])`: Z-axis cylindrical through-hole spanning `Z=[at[2]-eps .. at[2]+h+eps]`, centered in X/Y.
- `pocket(size, at=[0,0,0], center_xy=true)`: top-open Z-axis rectangular pocket (`at` = pocket floor, extends `+eps` above top).

## Parameter Overrides & Part Filtering (`params`, `parts`)
- `params`: JSON object of OpenSCAD `-D` overrides (booleans, finite numbers, strings, nested arrays; `$fn`/`$fa`/`$fs` overrides suppress `$fn=48` defaulting; `_SCAD_MCP_*` is reserved). CLI: repeatable `-D key=val`.
- `parts`: array of `part()` names to isolate for compilation, analysis, rendering, slicing, and export (fails if any requested part is missing). CLI: repeatable `--part <name>`.
"##;

const SPEC_BOSL2_INSTALLED: &str = r#"
## BOSL2 Quick-Start (Installed)
```scad
include <BOSL2/std.scad>
// Bottom-anchored primitives rest cleanly on Z = 0:
cuboid([60, 40, 12], rounding=2, edges="Z", anchor=BOTTOM); // or edges="ALL", except=TOP (except is a separate arg, not edges())
cyl(d=20, h=10, chamfer1=0.6, anchor=BOTTOM);
// Named subtractions:
diff() cuboid([40, 40, 10], anchor=BOTTOM)
  tag("remove") position(BOTTOM) up(2) cuboid([34, 34, 10], anchor=BOTTOM);
```
"#;

const SPEC_BOSL2_MISSING: &str = r#"
## Standard OpenSCAD Primitives (BOSL2 Not Installed)
BOSL2 is not installed — use standard OpenSCAD primitives (`cube`, `cylinder`, `sphere`, `linear_extrude`, `hull`, `difference`) and `agent_prelude.scad` helpers instead (do **not** `include <BOSL2/...>`). Users can run `scad-mcp install-bosl2` anytime to install BOSL2.
"#;

const SPEC_FOOTER: &str = r#"
## FDM Clearance Defaults
- Press-fit / tight snap: `0.10 mm`
- Sliding / lid fit: `0.20 mm`
- Loose / easy assembly: `0.40 mm`
- Keep unsupported overhangs <= 45° and walls >= `2 * nozzle` (default `nozzle=0.4 mm`; `eval` reports `overhang(>45°)`, `min_wall`, `max_bridge`, and 6-orientation `HINT:`).
- Use `eval(..., move={part, translate, rotate, steps})` for pure-Rust kinematic clearance sweeps, `view="bottom"|"exploded"|"xray"`, and `cut={axis, offset}` for 3D cutaway renders.

## Validation & Cross-Sections
- Use `assert(cond, "msg");` to encode parametric invariants (`eval` and `export` always fail on any OpenSCAD `ERROR:` / failed `assert()` / timeout / non-zero exit; `strict=true` additionally enforces watertightness, `NM=0`, outward winding, no untagged geometry mixed with multiple `part()` calls, and fails on fatal OpenSCAD warnings such as unknown variables/modules/functions, missing `include`/`use`/`import` files, `undefined operation`, or `Unable to convert` parameters; `strict=false` relaxes those checks and keeps fatal warnings as `WARN:`).
- `section(axis, offset)` slices compiled meshes directly:
  - `axis="z"` (`Z = offset`) -> 2D `(X, Y)` top-down slice
  - `axis="y"` (`Y = offset`) -> 2D `(X, Z)` front slice
  - `axis="x"` (`X = offset`) -> 2D `(Y, Z)` right slice
"#;

pub fn build_spec_text(bosl2_installed: bool) -> String {
    let mid = if bosl2_installed {
        SPEC_BOSL2_INSTALLED
    } else {
        SPEC_BOSL2_MISSING
    };
    format!("{SPEC_HEADER}{mid}{SPEC_FOOTER}")
}

pub fn spec_text() -> String {
    build_spec_text(find_bosl2_dir().is_some())
}

pub struct EvalOutcome {
    pub ok: bool,
    pub text: String,
    pub png: Option<Vec<u8>>,
}

#[derive(Debug, Clone)]
pub struct EvalOptions {
    pub nozzle: f64,
    pub view: ViewMode,
    pub cut: Option<CutPlane>,
    pub move_spec: Option<MoveSpec>,
}

impl Default for EvalOptions {
    fn default() -> Self {
        Self {
            nozzle: 0.4,
            view: ViewMode::Quad,
            cut: None,
            move_spec: None,
        }
    }
}

pub struct SectionOutcome {
    pub ok: bool,
    pub text: String,
    pub png: Option<Vec<u8>>,
    pub result: Option<SectionResult>,
}

pub struct ExportOutcome {
    pub ok: bool,
    pub text: String,
}

const COMPILE_CACHE_CAP: usize = 16;

pub struct CachedCompile {
    pub hash: u64,
    pub output: CompileOutput,
    pub part_bvhs: OnceLock<Vec<Bvh>>,
    pub asm_bvh: OnceLock<Bvh>,
    pub static_dfm_parts: OnceLock<(Vec<DfmMetrics>, Vec<PartPairReport>)>,
    pub static_dfm_asm: OnceLock<DfmMetrics>,
}

impl CachedCompile {
    fn new(hash: u64, output: CompileOutput) -> Arc<Self> {
        Arc::new(Self {
            hash,
            output,
            part_bvhs: OnceLock::new(),
            asm_bvh: OnceLock::new(),
            static_dfm_parts: OnceLock::new(),
            static_dfm_asm: OnceLock::new(),
        })
    }
}

pub struct CompileCache {
    inner: Mutex<Vec<Arc<CachedCompile>>>,
}

impl Default for CompileCache {
    fn default() -> Self {
        Self::new()
    }
}

impl CompileCache {
    pub fn new() -> Self {
        Self {
            inner: Mutex::new(Vec::with_capacity(COMPILE_CACHE_CAP)),
        }
    }

    pub fn get(&self, hash: u64) -> Option<Arc<CachedCompile>> {
        let mut guard = self.inner.lock().ok()?;
        let pos = guard.iter().position(|c| c.hash == hash)?;
        let item = guard.remove(pos);
        guard.push(Arc::clone(&item));
        Some(item)
    }

    pub fn put(&self, entry: Arc<CachedCompile>) {
        if let Ok(mut guard) = self.inner.lock() {
            if let Some(pos) = guard.iter().position(|c| c.hash == entry.hash) {
                guard.remove(pos);
            } else if guard.len() >= COMPILE_CACHE_CAP {
                guard.remove(0);
            }
            guard.push(entry);
        }
    }
}

pub struct Engine {
    pub diffs: DiffStore,
    pub compile_cache: CompileCache,
}

impl Default for Engine {
    fn default() -> Self {
        Self::new()
    }
}

enum CompiledResult {
    Cached {
        entry: Arc<CachedCompile>,
        cache_hit: bool,
    },
    Uncached(Box<CompileOutput>),
}

impl CompiledResult {
    fn as_compile_output(&self) -> &CompileOutput {
        match self {
            Self::Cached { entry, .. } => &entry.output,
            Self::Uncached(out) => out,
        }
    }

    fn cached(&self) -> Option<&CachedCompile> {
        match self {
            Self::Cached { entry, .. } => Some(entry),
            Self::Uncached(_) => None,
        }
    }

    fn is_cache_hit(&self) -> bool {
        matches!(self, Self::Cached { cache_hit: true, .. })
    }
}

fn strip_diag_prefix<'a>(msg: &'a str, prefix: &str) -> &'a str {
    msg.strip_prefix(prefix).map(str::trim_start).unwrap_or(msg)
}

fn format_render_badge(
    eval_opts: &EvalOptions,
    motion_badge: Option<&str>,
) -> Option<String> {
    let mut tags = Vec::new();
    match eval_opts.view {
        ViewMode::Exploded => tags.push("EXPLODED".to_string()),
        ViewMode::Xray => tags.push("XRAY".to_string()),
        ViewMode::Quad | ViewMode::Bottom => {}
    }
    if let Some(cut) = eval_opts.cut {
        let ax = match cut.axis {
            0 => "X",
            1 => "Y",
            _ => "Z",
        };
        tags.push(format!("CUT {ax}={:.1}", cut.offset));
    }
    if let Some(mb) = motion_badge {
        tags.push(mb.to_string());
    }
    if tags.is_empty() {
        None
    } else {
        Some(tags.join(" | "))
    }
}

impl Engine {
    pub fn new() -> Self {
        Self {
            diffs: DiffStore::new(),
            compile_cache: CompileCache::new(),
        }
    }

    pub fn with_diff_store(diffs: DiffStore) -> Self {
        Self {
            diffs,
            compile_cache: CompileCache::new(),
        }
    }

    fn get_or_compile(&self, input: &SourceInput, opts: &CompileOptions) -> Result<CompiledResult, String> {
        if let Ok(Some(h)) = compute_source_hash_with_options(input, opts) {
            if let Some(cached) = self.compile_cache.get(h) {
                return Ok(CompiledResult::Cached {
                    entry: cached,
                    cache_hit: true,
                });
            }
        }
        let compiled = compile_model_with_options(input, opts)?;
        if !compiled.has_errors() && !compiled.timed_out && compiled.assembly.is_some() {
            if let Some(hash) = compiled.driver.source_hash {
                let arc = CachedCompile::new(hash, compiled);
                self.compile_cache.put(Arc::clone(&arc));
                return Ok(CompiledResult::Cached {
                    entry: arc,
                    cache_hit: false,
                });
            }
        }
        Ok(CompiledResult::Uncached(Box::new(compiled)))
    }

    #[cfg_attr(not(test), allow(dead_code))]
    pub fn eval(&mut self, input: &SourceInput, strict: bool, render: bool) -> EvalOutcome {
        self.eval_with_options(input, &CompileOptions::default(), strict, render)
    }

    pub fn eval_with_options(
        &mut self,
        input: &SourceInput,
        opts: &CompileOptions,
        strict: bool,
        render: bool,
    ) -> EvalOutcome {
        self.eval_with_all_options(input, opts, &EvalOptions::default(), strict, render)
    }

    pub fn eval_with_all_options(
        &mut self,
        input: &SourceInput,
        opts: &CompileOptions,
        eval_opts: &EvalOptions,
        strict: bool,
        render: bool,
    ) -> EvalOutcome {
        let eval_start = Instant::now();
        let compile_res = match self.get_or_compile(input, opts) {
            Ok(res) => res,
            Err(e) => {
                return EvalOutcome {
                    ok: false,
                    text: format!("STATUS: FAIL\nERROR:  {e}"),
                    png: None,
                };
            }
        };
        let cache_hit = compile_res.is_cache_hit();
        let cached_opt = compile_res.cached();
        let compiled = compile_res.as_compile_output();

        let Some(asm) = compiled.assembly.as_ref() else {
            let mut lines = vec![format!(
                "STATUS: FAIL | no geometry produced | {}ms",
                compiled.elapsed_ms
            )];
            let has_non_empty_err = compiled
                .errors
                .iter()
                .any(|e| !e.contains("Current top level object is empty"));
            for err in &compiled.errors {
                if has_non_empty_err && err.contains("Current top level object is empty") {
                    continue;
                }
                lines.push(format!("ERROR:  {}", strip_diag_prefix(err, "ERROR:")));
            }
            if compiled.errors.is_empty() {
                lines.push("ERROR:  OpenSCAD produced empty STL output".to_string());
            }
            for trace in &compiled.traces {
                lines.push(trace.clone());
            }
            for warn in compiled.warnings.iter().take(5) {
                lines.push(format!("WARN:   {}", strip_diag_prefix(warn, "WARNING:")));
            }
            if compiled.warnings.len() > 5 {
                lines.push(format!(
                    "WARN:   (+{} more warnings)",
                    compiled.warnings.len() - 5
                ));
            }
            return EvalOutcome {
                ok: false,
                text: lines.join("\n"),
                png: None,
            };
        };

        let topo = &asm.topology;
        let mut validation = validate_compiled(compiled, asm, strict, "Mesh", true);

        let prebuilt_bvhs: Option<&[Bvh]> =
            if compiled.parts.len() >= 2 && !compiled.untagged_geometry {
                cached_opt
                    .map(|c| c.part_bvhs.get_or_init(|| Bvh::build_parallel(&compiled.parts)).as_slice())
            } else {
                None
            };

        let motion_res = eval_opts
            .move_spec
            .as_ref()
            .map(|spec| analyze_motion_sweep_with_bvhs(&compiled.parts, prebuilt_bvhs, spec));
        let mut motion_line: Option<String> = None;
        let mut motion_badge: Option<String> = None;
        let mut render_parts_owned: Option<Vec<(String, Mesh)>> = None;

        match motion_res {
            Some(Ok(rep)) => {
                motion_line = Some(rep.format_summary());
                motion_badge = Some(if rep.collision {
                    format!("MOVE {}/{} HIT", rep.worst_step, rep.steps)
                } else {
                    format!("MOVE {}/{} OK", rep.steps, rep.steps)
                });
                let mut posed = compiled.parts.clone();
                if let Some((_, m)) = posed.iter_mut().find(|(n, _)| n == &rep.part) {
                    *m = rep.transformed_part_mesh;
                }
                render_parts_owned = Some(posed);
            }
            Some(Err(e)) => {
                validation.fail_reasons.push(e);
            }
            None => {}
        }

        let ok = validation.fail_reasons.is_empty();

        let display_vol = if topo.watertight {
            Some(asm.signed_volume)
        } else if validation.per_part_validated && validation.all_wt {
            Some(compiled.parts.iter().map(|(_, m)| m.signed_volume).sum())
        } else {
            None
        };
        let summary = EvalSummary {
            bbox_size: asm.bbox.size(),
            volume: if !validation.all_inverted {
                display_vol
            } else {
                None
            },
            components: topo.connected_components,
        };
        let diff_key = format!("{}{}", compiled.driver.model_key, opts.diff_key_suffix());
        let diff = self.diffs.diff_and_commit(&diff_key, &summary, ok);

        let nozzle = eval_opts.nozzle;
        let mut hints: Vec<String> = Vec::new();
        let mut per_part_dfm_line: Option<String> = None;

        let (dfm_line, pair_reports): (String, Vec<PartPairReport>) =
            if compiled.parts.len() >= 2 && !compiled.untagged_geometry {
                let compute_parts_static = |bvhs: &[Bvh]| {
                    let pairs = analyze_all_part_pairs_with_bvhs(&compiled.parts, bvhs);
                    let dfms: Vec<DfmMetrics> = compiled
                        .parts
                        .iter()
                        .enumerate()
                        .map(|(idx, (_, mesh))| compute_part_dfm(mesh, &bvhs[idx]))
                        .collect();
                    (dfms, pairs)
                };

                let owned_static;
                let (part_dfms, pair_reports_ref): (&[DfmMetrics], &[PartPairReport]) =
                    if let Some(c) = cached_opt {
                        let bvhs = c
                            .part_bvhs
                            .get_or_init(|| Bvh::build_parallel(&compiled.parts));
                        let (dfms, pairs) = c
                            .static_dfm_parts
                            .get_or_init(|| compute_parts_static(bvhs));
                        (dfms.as_slice(), pairs.as_slice())
                    } else {
                        let bvhs = Bvh::build_parallel(&compiled.parts);
                        owned_static = compute_parts_static(&bvhs);
                        (owned_static.0.as_slice(), owned_static.1.as_slice())
                    };

                let mut total_bed = 0.0f64;
                let mut total_oh = 0.0f64;
                let mut total_area = 0.0f64;
                let mut min_wall: Option<f64> = None;
                let mut max_bridge = 0.0f64;
                let mut part_summaries = Vec::new();

                for (idx, ((name, mesh), d)) in
                    compiled.parts.iter().zip(part_dfms.iter()).enumerate()
                {
                    let _ = idx;
                    total_bed += d.bed_contact_area;
                    total_oh += d.overhang_area;
                    total_area += mesh.surface_area;
                    if let Some(w) = d.min_wall {
                        min_wall = Some(min_wall.map_or(w, |cur| cur.min(w)));
                    }
                    if d.max_bridge > max_bridge {
                        max_bridge = d.max_bridge;
                    }
                    if let Some(ref h) = d.orientation_hint {
                        hints.push(format!(
                            "{name} prints with {:.1}% overhang {}",
                            h.overhang_pct, h.label
                        ));
                    }
                    if part_summaries.len() < 4 {
                        let wall_tag = d
                            .min_wall
                            .map(|w| format!(", wall={w:.2}mm"))
                            .unwrap_or_default();
                        part_summaries.push(format!(
                            "{name}(bed={:.1}, oh={:.1}%{wall_tag})",
                            d.bed_contact_area, d.overhang_pct
                        ));
                    }
                }
                if compiled.parts.len() > 4 {
                    part_summaries.push(format!("(+{} more)", compiled.parts.len() - 4));
                }
                per_part_dfm_line = Some(format!("DFM/PART: {}", part_summaries.join(" | ")));

                let total_pct = if total_area > 0.0 {
                    100.0 * total_oh / total_area
                } else {
                    0.0
                };
                let z_min = asm.bbox.min[2];
                let z_alert = if z_min.abs() > 0.05 {
                    format!(" | z_min={z_min:.2}mm")
                } else {
                    String::new()
                };
                let wall_str = format_min_wall(min_wall, nozzle);
                let bridge_str = if max_bridge > 0.05 {
                    format!(" | max_bridge={max_bridge:.1} mm")
                } else {
                    String::new()
                };
                let line = format!(
                    "DFM:    bed={total_bed:.1} mm² | overhang(>45°)={total_pct:.1}% ({total_oh:.1} mm²){z_alert}{wall_str}{bridge_str}"
                );
                (line, pair_reports_ref.to_vec())
            } else {
                let owned_dfm;
                let d: &DfmMetrics = if let Some(c) = cached_opt {
                    c.static_dfm_asm.get_or_init(|| {
                        let bvh = c.asm_bvh.get_or_init(|| Bvh::build(asm));
                        compute_part_dfm(asm, bvh)
                    })
                } else {
                    let bvh = Bvh::build(asm);
                    owned_dfm = compute_part_dfm(asm, &bvh);
                    &owned_dfm
                };
                if let Some(ref h) = d.orientation_hint {
                    let label = if compiled.parts.len() == 1 {
                        compiled.parts[0].0.as_str()
                    } else {
                        "model"
                    };
                    hints.push(format!(
                        "{label} prints with {:.1}% overhang {}",
                        h.overhang_pct, h.label
                    ));
                }
                let z_alert = if d.floating_alert {
                    format!(" | z_min={:.2}mm", d.z_min)
                } else {
                    String::new()
                };
                let wall_str = format_min_wall(d.min_wall, nozzle);
                let bridge_str = if d.max_bridge > 0.05 {
                    format!(" | max_bridge={:.1} mm", d.max_bridge)
                } else {
                    String::new()
                };
                let line = format!(
                    "DFM:    bed={:.1} mm² | overhang(>45°)={:.1}% ({:.1} mm²){z_alert}{wall_str}{bridge_str}",
                    d.bed_contact_area, d.overhang_pct, d.overhang_area
                );
                (line, Vec::new())
            };

        let png = if render {
            let parts_for_render = render_parts_owned.as_deref().unwrap_or(&compiled.parts);
            let render_opts = RenderOptions {
                view: eval_opts.view,
                cut: eval_opts.cut,
                part_colors: compiled.part_colors.clone(),
                badge: format_render_badge(eval_opts, motion_badge.as_deref()),
            };
            render_quad_png_with_options(parts_for_render, &render_opts).ok()
        } else {
            None
        };

        // Format compact ~100-token spatial report
        let status_lbl = if ok { "OK" } else { "FAIL" };
        let wt_lbl = if validation.all_wt { "ok" } else { "open" };
        let parts_num = compiled.declared_part_count.max(1);
        let comp_delta = diff
            .as_ref()
            .filter(|d| d.d_comp != 0)
            .map(|d| format!(" (Δcomp={:+})", d.d_comp))
            .unwrap_or_default();
        let reported_ms = if cache_hit {
            eval_start.elapsed().as_millis()
        } else {
            compiled.elapsed_ms
        };

        let tris_total: usize = if compiled.parts.len() > 1 && !compiled.untagged_geometry {
            compiled.parts.iter().map(|(_, m)| m.triangles.len()).sum()
        } else {
            asm.triangles.len()
        };
        let mut lines = Vec::new();
        lines.push(format!(
            "STATUS: {status_lbl} | WT={wt_lbl} NM={} | parts={parts_num} | comp={}{comp_delta} | tris={tris_total} | {}ms",
            validation.nm_total, topo.connected_components, reported_ms
        ));

        let sz = asm.bbox.size();
        let vol_str = if let Some(vol) = display_vol {
            let dv = diff
                .as_ref()
                .and_then(|d| d.d_vol)
                .filter(|v| v.abs() >= 0.05)
                .map(|v| format!(", Δvol={v:+.1} mm³"))
                .unwrap_or_default();
            format!("vol={vol:.1} mm³{dv}")
        } else {
            "vol=n/a (open)".to_string()
        };
        let dbbox_str = diff
            .as_ref()
            .filter(|d| d.bbox_changed())
            .map(|d| {
                format!(
                    ", Δbbox=({:+.1}, {:+.1}, {:+.1}) mm",
                    d.d_bbox[0], d.d_bbox[1], d.d_bbox[2]
                )
            })
            .unwrap_or_default();
        lines.push(format!(
            "BBOX:   {:.1} x {:.1} x {:.1} mm ({vol_str}{dbbox_str})",
            sz[0], sz[1], sz[2]
        ));

        lines.push(dfm_line);
        if let Some(pp) = per_part_dfm_line {
            lines.push(pp);
        }
        for hint in hints {
            lines.push(format!("HINT:   {hint}"));
        }

        if !pair_reports.is_empty() {
            lines.push(format!("PARTS:  {}", format_parts_summary(&pair_reports)));
        }
        if let Some(ml) = motion_line {
            lines.push(ml);
        }

        for note in &compiled.driver.lint_notes {
            lines.push(format!("NOTE:   {note}"));
        }
        let all_warnings: Vec<&str> = validation
            .extra_warnings
            .iter()
            .chain(
                compiled
                    .warnings
                    .iter()
                    .filter(|w| !(strict && is_fatal_openscad_warning(w))),
            )
            .map(String::as_str)
            .collect();
        for warn in all_warnings.iter().take(4) {
            lines.push(format!("WARN:   {}", strip_diag_prefix(warn, "WARNING:")));
        }
        if all_warnings.len() > 4 {
            lines.push(format!(
                "WARN:   (+{} more warnings)",
                all_warnings.len() - 4
            ));
        }
        for err in &validation.fail_reasons {
            lines.push(format!("ERROR:  {}", strip_diag_prefix(err, "ERROR:")));
        }
        if compiled.has_errors()
            || (strict
                && compiled
                    .warnings
                    .iter()
                    .any(|w| is_fatal_openscad_warning(w)))
        {
            for trace in &compiled.traces {
                lines.push(trace.clone());
            }
        }

        EvalOutcome {
            ok,
            text: lines.join("\n"),
            png,
        }
    }

    #[cfg_attr(not(test), allow(dead_code))]
    pub fn section(
        &mut self,
        input: &SourceInput,
        axis: SectionAxis,
        offset: f64,
        render_png: bool,
    ) -> SectionOutcome {
        self.section_with_options(
            input,
            &CompileOptions::default(),
            axis,
            offset,
            render_png,
        )
    }

    pub fn section_with_options(
        &mut self,
        input: &SourceInput,
        opts: &CompileOptions,
        axis: SectionAxis,
        offset: f64,
        render_png: bool,
    ) -> SectionOutcome {
        if !offset.is_finite() {
            return SectionOutcome {
                ok: false,
                text: format!("ERROR:  Section offset must be finite, got {offset}"),
                png: None,
                result: None,
            };
        }

        let compile_res = match self.get_or_compile(input, opts) {
            Ok(res) => res,
            Err(e) => {
                return SectionOutcome {
                    ok: false,
                    text: format!("ERROR:  {e}"),
                    png: None,
                    result: None,
                };
            }
        };
        let compiled = compile_res.as_compile_output();

        if compiled.assembly.is_none() || compiled.has_errors() {
            let mut lines = if compiled.assembly.is_none() {
                vec!["ERROR:  Cannot slice: OpenSCAD produced no geometry".to_string()]
            } else {
                Vec::new()
            };
            let has_non_empty_err = compiled
                .errors
                .iter()
                .any(|e| !e.contains("Current top level object is empty"));
            for e in &compiled.errors {
                if has_non_empty_err && e.contains("Current top level object is empty") {
                    continue;
                }
                lines.push(format!("ERROR:  {}", strip_diag_prefix(e, "ERROR:")));
            }
            if lines.is_empty() {
                lines.push(format!(
                    "ERROR:  OpenSCAD exited with status {:?}",
                    compiled.exit_code
                ));
            }
            for trace in &compiled.traces {
                lines.push(trace.clone());
            }
            return SectionOutcome {
                ok: false,
                text: lines.join("\n"),
                png: None,
                result: None,
            };
        }

        let mut extra_warnings = Vec::new();
        let empty_colors = HashMap::new();
        let fallback_parts;
        let parts_slice: &[(String, Mesh)] = if compiled.untagged_geometry {
            extra_warnings.push(
                "WARN:    Untagged top-level geometry detected outside part() calls; sliced combined assembly as a single mesh"
                    .to_string(),
            );
            fallback_parts = vec![(
                "model".to_string(),
                compiled.assembly.as_ref().unwrap().clone(),
            )];
            &fallback_parts
        } else {
            &compiled.parts
        };
        let part_colors_ref: &HashMap<String, [u8; 3]> = if compiled.untagged_geometry {
            &empty_colors
        } else {
            &compiled.part_colors
        };

        let res = slice_parts_with_colors(parts_slice, axis, offset, part_colors_ref);
        let mut text = res.format_summary();
        for w in extra_warnings {
            text.push('\n');
            text.push_str(&w);
        }
        let png = if render_png {
            render_section_png(&res).ok()
        } else {
            None
        };
        SectionOutcome {
            ok: true,
            text,
            png,
            result: Some(res),
        }
    }

    #[cfg_attr(not(test), allow(dead_code))]
    pub fn export(
        &mut self,
        input: &SourceInput,
        out_path: &Path,
        format: ExportFormat,
        strict: bool,
    ) -> ExportOutcome {
        self.export_with_options(input, &CompileOptions::default(), out_path, format, strict)
    }

    pub fn export_with_options(
        &mut self,
        input: &SourceInput,
        opts: &CompileOptions,
        out_path: &Path,
        format: ExportFormat,
        strict: bool,
    ) -> ExportOutcome {
        if let Err(e) = validate_export_path(out_path) {
            return ExportOutcome {
                ok: false,
                text: format!("ERROR: {e}"),
            };
        }

        let compile_res = match self.get_or_compile(input, opts) {
            Ok(res) => res,
            Err(e) => {
                return ExportOutcome {
                    ok: false,
                    text: format!("ERROR: {e}"),
                };
            }
        };
        let compiled = compile_res.as_compile_output();

        let Some(asm) = compiled.assembly.as_ref() else {
            let mut lines = vec!["ERROR: Export failed: no geometry produced".to_string()];
            let has_non_empty_err = compiled
                .errors
                .iter()
                .any(|e| !e.contains("Current top level object is empty"));
            for e in &compiled.errors {
                if has_non_empty_err && e.contains("Current top level object is empty") {
                    continue;
                }
                lines.push(format!("ERROR: {}", strip_diag_prefix(e, "ERROR:")));
            }
            for trace in &compiled.traces {
                lines.push(trace.clone());
            }
            return ExportOutcome {
                ok: false,
                text: lines.join("\n"),
            };
        };

        let validation = validate_compiled(
            compiled,
            asm,
            strict,
            "Strict export blocked",
            format == ExportFormat::ThreeMf,
        );
        if !validation.fail_reasons.is_empty() {
            let mut lines: Vec<String> = validation
                .fail_reasons
                .into_iter()
                .map(|e| format!("ERROR: {e}"))
                .collect();
            if compiled.has_errors()
                || (strict
                    && compiled
                        .warnings
                        .iter()
                        .any(|w| is_fatal_openscad_warning(w)))
            {
                for trace in &compiled.traces {
                    lines.push(trace.clone());
                }
            }
            return ExportOutcome {
                ok: false,
                text: lines.join("\n"),
            };
        }

        // Under strict=false with untagged top-level geometry mixed with >= 2 part() calls,
        // `compiled.parts` duplicates untagged geometry into every part. Fall back to the
        // single combined assembly mesh as `model` (consistent with `section` and STL export).
        let fallback_untagged_3mf = format == ExportFormat::ThreeMf && compiled.untagged_geometry;
        let fallback_parts_owned: Vec<(String, Mesh)>;
        let export_parts: &[(String, Mesh)] = if fallback_untagged_3mf {
            fallback_parts_owned = vec![("model".to_string(), asm.clone())];
            &fallback_parts_owned
        } else {
            &compiled.parts
        };

        let write_res = match format {
            ExportFormat::Stl => export_stl(asm, out_path),
            ExportFormat::ThreeMf => export_3mf(export_parts, out_path),
        };

        match write_res {
            Ok((canon, byte_len)) => {
                let part_names: Vec<&str> = if format == ExportFormat::Stl {
                    vec!["model"]
                } else {
                    export_parts.iter().map(|(n, _)| n.as_str()).collect()
                };
                let sz = asm.bbox.size();
                let wt_lbl = if validation.all_wt { "ok" } else { "open" };
                let mut text = format!(
                    "EXPORT: OK | path={} | bytes={} | parts=[{}] | WT={wt_lbl} NM={} | bbox={:.1}x{:.1}x{:.1} mm",
                    canon.display(),
                    byte_len,
                    part_names.join(", "),
                    validation.nm_total,
                    sz[0],
                    sz[1],
                    sz[2]
                );
                let mut warnings: Vec<&str> = validation
                    .extra_warnings
                    .iter()
                    .filter(|w| {
                        !(fallback_untagged_3mf && w.starts_with("Untagged top-level geometry"))
                    })
                    .chain(
                        compiled
                            .warnings
                            .iter()
                            .filter(|w| !(strict && is_fatal_openscad_warning(w))),
                    )
                    .map(String::as_str)
                    .collect();
                let fallback_note = "Untagged top-level geometry detected outside part() calls; exported combined assembly as single 'model' object instead of per-part objects";
                if fallback_untagged_3mf {
                    warnings.insert(0, fallback_note);
                }
                for warn in warnings.iter().take(4) {
                    text.push_str(&format!("\nWARN: {warn}"));
                }
                if warnings.len() > 4 {
                    text.push_str(&format!("\nWARN: (+{} more warnings)", warnings.len() - 4));
                }
                ExportOutcome { ok: true, text }
            }
            Err(e) => ExportOutcome {
                ok: false,
                text: format!("ERROR: {e}"),
            },
        }
    }
}

struct ValidationResult {
    per_part_validated: bool,
    all_wt: bool,
    all_inverted: bool,
    nm_total: usize,
    fail_reasons: Vec<String>,
    extra_warnings: Vec<String>,
}

fn validate_compiled(
    compiled: &CompileOutput,
    asm: &Mesh,
    strict: bool,
    prefix: &str,
    allow_per_part_validation: bool,
) -> ValidationResult {
    let topo = &asm.topology;
    let per_part_validated = allow_per_part_validation
        && compiled.declared_part_count >= 2
        && !compiled.untagged_geometry
        && compiled.parts.len() == compiled.declared_part_count;

    let (all_wt, all_inverted, nm_total) = if per_part_validated {
        let wt = compiled.parts.iter().all(|(_, m)| m.topology.watertight);
        let inv = compiled.parts.iter().any(|(_, m)| m.topology.inverted);
        let nm = compiled
            .parts
            .iter()
            .map(|(_, m)| m.topology.non_manifold_total)
            .sum();
        (wt, inv, nm)
    } else {
        let parts_topo_ok = compiled
            .parts
            .iter()
            .all(|(_, m)| m.topology.watertight && m.topology.non_manifold_total == 0);
        let wt = topo.watertight && (compiled.declared_part_count < 2 || parts_topo_ok);
        let inv = topo.inverted
            || (compiled.declared_part_count >= 2
                && compiled.parts.iter().any(|(_, m)| m.topology.inverted));
        let nm = if compiled.declared_part_count >= 2 {
            topo.non_manifold_total.max(
                compiled
                    .parts
                    .iter()
                    .map(|(_, m)| m.topology.non_manifold_total)
                    .sum(),
            )
        } else {
            topo.non_manifold_total
        };
        (wt, inv, nm)
    };

    let mut fail_reasons = Vec::new();
    let mut extra_warnings = Vec::new();

    // OpenSCAD execution failures (timeout, non-zero exit, ERROR:/assert()) always fail
    // regardless of `strict`.
    if compiled.has_errors() {
        fail_reasons.extend(compiled.errors.iter().cloned());
        if fail_reasons.is_empty() {
            fail_reasons.push(format!(
                "OpenSCAD exited with status {:?}",
                compiled.exit_code
            ));
        }
    }

    if compiled.untagged_geometry {
        let msg = "Untagged top-level geometry detected outside part() calls (wrap all top-level geometry in part(\"...\") blocks when using multiple parts)".to_string();
        if strict {
            fail_reasons.push(msg);
        } else {
            extra_warnings.push(msg);
        }
    }

    if strict {
        for warn in &compiled.warnings {
            if is_fatal_openscad_warning(warn) {
                fail_reasons.push(warn.clone());
            }
        }
        if per_part_validated {
            for (name, m) in &compiled.parts {
                let pt = &m.topology;
                if !pt.watertight {
                    fail_reasons.push(format!(
                        "{prefix}: part '{name}' WT=open NM={} (boundary_edges={}, orientation_mismatches={}, non_manifold_edges={}, pinch_vertices={})",
                        pt.non_manifold_total,
                        pt.boundary_edges,
                        pt.orientation_mismatches,
                        pt.non_manifold_edges,
                        pt.pinch_vertices
                    ));
                } else if pt.non_manifold_total > 0 {
                    fail_reasons.push(format!(
                        "{prefix}: part '{name}' non-manifold geometry detected (NM={})",
                        pt.non_manifold_total
                    ));
                }
                if pt.inverted {
                    fail_reasons.push(format!(
                        "{prefix}: part '{name}' inverted closed mesh winding detected (signed_volume={:.3} mm³, inverted_components={}; inside-out normals)",
                        m.signed_volume, pt.inverted_components
                    ));
                }
            }
        } else {
            if !all_wt {
                fail_reasons.push(format!(
                    "{prefix}: WT=open NM={nm_total} (boundary_edges={}, orientation_mismatches={}, non_manifold_edges={}, pinch_vertices={})",
                    topo.boundary_edges,
                    topo.orientation_mismatches,
                    topo.non_manifold_edges,
                    topo.pinch_vertices
                ));
            } else if nm_total > 0 {
                fail_reasons.push(format!(
                    "{prefix}: Non-manifold geometry detected (NM={nm_total})"
                ));
            }
            if all_inverted {
                fail_reasons.push(format!(
                    "{prefix}: Inverted closed mesh winding detected (signed_volume={:.3} mm³, inverted_components={}; inside-out normals)",
                    asm.signed_volume, topo.inverted_components
                ));
            }
        }
    }

    ValidationResult {
        per_part_validated,
        all_wt,
        all_inverted,
        nm_total,
        fail_reasons,
        extra_warnings,
    }
}

fn format_parts_summary(pair_reports: &[PartPairReport]) -> String {
    const MAX_SEPARATED: usize = 8;
    let mut important: Vec<&PartPairReport> = Vec::new();
    let mut separated: Vec<&PartPairReport> = Vec::new();

    for r in pair_reports {
        if r.collision || r.contained || r.contact {
            important.push(r);
        } else {
            separated.push(r);
        }
    }

    separated.sort_by(|a, b| a.clearance.total_cmp(&b.clearance));
    let omitted = separated.len().saturating_sub(MAX_SEPARATED);

    let mut items: Vec<String> = important
        .into_iter()
        .chain(separated.into_iter().take(MAX_SEPARATED))
        .map(PartPairReport::format_summary)
        .collect();

    if omitted > 0 {
        items.push(format!("(+{omitted} more separated pairs)"));
    }
    items.join(" | ")
}

fn format_min_wall(min_wall: Option<f64>, nozzle: f64) -> String {
    let Some(w) = min_wall else {
        return String::new();
    };
    let min_req = 2.0 * nozzle;
    if w < min_req {
        format!(" | min_wall={w:.2}mm (THIN <{min_req:.2}mm)")
    } else {
        format!(" | min_wall={w:.2}mm")
    }
}

pub fn render_section_svg_from_outcome(outcome: &SectionOutcome) -> Option<String> {
    outcome.result.as_ref().map(render_section_svg)
}

/// Returns the lean 4-tool MCP schema (<800 tokens total).
pub fn tools_list_value() -> Value {
    json!({
        "tools": [
            {
                "name": "spec",
                "description": "Return compact OpenSCAD+BOSL2 modeling guide, prelude helpers, and FDM defaults.",
                "inputSchema": {
                    "type": "object",
                    "properties": {},
                    "additionalProperties": false
                }
            },
            {
                "name": "eval",
                "description": "Compile and validate OpenSCAD model (topology, DFM, part clearance, motion sweep, diff, 4-view PNG).",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "file": { "type": "string", "description": "Path to .scad file (exclusive with code)." },
                        "code": { "type": "string", "description": "Inline OpenSCAD source (exclusive with file)." },
                        "params": { "type": "object", "description": "OpenSCAD -D parameter overrides." },
                        "parts": { "type": "array", "items": { "type": "string" }, "description": "Filter to named part()s." },
                        "strict": { "type": "boolean", "default": true },
                        "render": { "type": "boolean", "default": true },
                        "nozzle": { "type": "number", "default": 0.4, "description": "Nozzle mm for thin-wall check." },
                        "view": { "type": "string", "enum": ["quad", "bottom", "exploded", "xray"], "default": "quad" },
                        "cut": {
                            "type": "object",
                            "description": "3D cutaway plane.",
                            "properties": {
                                "axis": { "type": "string", "enum": ["x", "y", "z"] },
                                "offset": { "type": "number" }
                            },
                            "required": ["axis", "offset"]
                        },
                        "move": {
                            "type": "object",
                            "description": "Kinematic clearance sweep.",
                            "properties": {
                                "part": { "type": "string" },
                                "translate": { "type": "array", "items": { "type": "number" } },
                                "rotate": { "type": "array", "items": { "type": "number" } },
                                "origin": { "type": "array", "items": { "type": "number" } },
                                "steps": { "type": "integer", "minimum": 1, "maximum": 32 }
                            },
                            "required": ["part"]
                        }
                    },
                    "additionalProperties": false
                }
            },
            {
                "name": "section",
                "description": "Slice compiled mesh along an axis plane and return 2D area/bbox metrics plus cross-section PNG.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "file": { "type": "string", "description": "Path to .scad file (exclusive with code)." },
                        "code": { "type": "string", "description": "Inline OpenSCAD source (exclusive with file)." },
                        "offset": { "type": "number", "description": "Slice plane position in mm." },
                        "axis": { "type": "string", "enum": ["z", "x", "y"], "default": "z" },
                        "params": { "type": "object" },
                        "parts": { "type": "array", "items": { "type": "string" } }
                    },
                    "required": ["offset"],
                    "additionalProperties": false
                }
            },
            {
                "name": "export",
                "description": "Validate and export binary .stl or named multi-part .3mf (millimeters).",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "file": { "type": "string" },
                        "code": { "type": "string" },
                        "out": { "type": "string", "description": "Output path (not .scad)." },
                        "format": { "type": "string", "enum": ["3mf", "stl"], "default": "3mf" },
                        "params": { "type": "object" },
                        "parts": { "type": "array", "items": { "type": "string" } },
                        "strict": { "type": "boolean", "default": true }
                    },
                    "required": ["out"],
                    "additionalProperties": false
                }
            }
        ]
    })
}

/// Run the newline-delimited JSON-RPC 2.0 MCP stdio server loop.
pub fn run_stdio_server() -> Result<(), String> {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = io::BufWriter::new(stdout.lock());
    let mut engine = Engine::new();

    for line_res in stdin.lock().lines() {
        let line = line_res.map_err(|e| format!("stdin read error: {e}"))?;
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }

        let response = handle_jsonrpc_line(&mut engine, trimmed);
        if let Some(resp) = response {
            serde_json::to_writer(&mut out, &resp)
                .map_err(|e| format!("JSON serialize error: {e}"))?;
            out.write_all(b"\n")
                .map_err(|e| format!("stdout write error: {e}"))?;
            out.flush()
                .map_err(|e| format!("stdout flush error: {e}"))?;
        }
    }
    Ok(())
}

pub fn handle_jsonrpc_line(engine: &mut Engine, line: &str) -> Option<Value> {
    let req: Value = match serde_json::from_str(line) {
        Ok(v) => v,
        Err(e) => {
            return Some(json!({
                "jsonrpc": "2.0",
                "id": Value::Null,
                "error": { "code": -32700, "message": format!("Parse error: {e}") }
            }));
        }
    };

    let Some(obj) = req.as_object() else {
        return Some(json!({
            "jsonrpc": "2.0",
            "id": Value::Null,
            "error": { "code": -32600, "message": "Invalid Request: expected JSON object" }
        }));
    };

    let raw_id = obj.get("id").cloned();
    let valid_id = match &raw_id {
        None => None,
        Some(Value::String(_)) | Some(Value::Number(_)) | Some(Value::Null) => raw_id.clone(),
        Some(_) => {
            return Some(json!({
                "jsonrpc": "2.0",
                "id": Value::Null,
                "error": { "code": -32600, "message": "Invalid Request: 'id' must be string, number, or null" }
            }));
        }
    };

    if obj.get("jsonrpc").and_then(Value::as_str) != Some("2.0") {
        return Some(json!({
            "jsonrpc": "2.0",
            "id": valid_id.unwrap_or(Value::Null),
            "error": { "code": -32600, "message": "Invalid Request: 'jsonrpc' must be '2.0'" }
        }));
    }

    let Some(method) = obj.get("method").and_then(Value::as_str) else {
        return Some(json!({
            "jsonrpc": "2.0",
            "id": valid_id.unwrap_or(Value::Null),
            "error": { "code": -32600, "message": "Invalid Request: missing or non-string method" }
        }));
    };

    // Valid notification (has string method and no `id`) receives no response
    let req_id = valid_id?;
    let params = obj.get("params").cloned().unwrap_or_else(|| json!({}));

    let result = match method {
        "initialize" => {
            let client_ver = params
                .get("protocolVersion")
                .and_then(Value::as_str)
                .unwrap_or("2024-11-05");
            Ok(json!({
                "protocolVersion": client_ver,
                "capabilities": { "tools": {} },
                "serverInfo": {
                    "name": "scad-mcp",
                    "version": env!("CARGO_PKG_VERSION")
                },
                "instructions": MCP_INSTRUCTIONS
            }))
        }
        "ping" => Ok(json!({})),
        "tools/list" => Ok(tools_list_value()),
        "tools/call" => Ok(handle_tool_call(engine, &params)),
        other => Err((-32601, format!("Method not found: {other}"))),
    };

    Some(match result {
        Ok(val) => json!({
            "jsonrpc": "2.0",
            "id": req_id,
            "result": val
        }),
        Err((code, msg)) => json!({
            "jsonrpc": "2.0",
            "id": req_id,
            "error": { "code": code, "message": msg }
        }),
    })
}

fn opt_bool_arg(args: &Value, key: &str, default: bool) -> Result<bool, String> {
    match args.get(key) {
        None => Ok(default),
        Some(v) => v
            .as_bool()
            .ok_or_else(|| format!("Parameter '{key}' must be a boolean")),
    }
}

fn opt_str_arg<'a>(args: &'a Value, key: &str, default: &'a str) -> Result<&'a str, String> {
    match args.get(key) {
        None => Ok(default),
        Some(v) => v
            .as_str()
            .ok_or_else(|| format!("Parameter '{key}' must be a string")),
    }
}

fn req_finite_f64_arg(args: &Value, key: &str) -> Result<f64, String> {
    let v = args
        .get(key)
        .ok_or_else(|| format!("Missing required numeric parameter '{key}'"))?;
    let n = v
        .as_f64()
        .ok_or_else(|| format!("Parameter '{key}' must be a finite number"))?;
    if !n.is_finite() {
        return Err(format!("Parameter '{key}' must be finite"));
    }
    Ok(n)
}

fn req_nonempty_str_arg<'a>(args: &'a Value, key: &str) -> Result<&'a str, String> {
    let v = args
        .get(key)
        .ok_or_else(|| format!("Missing required string parameter '{key}'"))?;
    let s = v
        .as_str()
        .ok_or_else(|| format!("Parameter '{key}' must be a string"))?;
    if s.trim().is_empty() {
        return Err(format!("Parameter '{key}' must not be empty"));
    }
    Ok(s)
}

fn parse_vec3_opt(obj: &serde_json::Map<String, Value>, key: &str) -> Result<Option<[f64; 3]>, String> {
    let Some(val) = obj.get(key) else {
        return Ok(None);
    };
    let arr = val
        .as_array()
        .ok_or_else(|| format!("Parameter '{key}' must be a 3-element number array"))?;
    if arr.len() != 3 {
        return Err(format!("Parameter '{key}' must have exactly 3 numbers"));
    }
    let mut out = [0.0f64; 3];
    for (i, item) in arr.iter().enumerate() {
        let n = item
            .as_f64()
            .ok_or_else(|| format!("Parameter '{key}[{i}]' must be a finite number"))?;
        if !n.is_finite() {
            return Err(format!("Parameter '{key}[{i}]' must be finite"));
        }
        out[i] = n;
    }
    Ok(Some(out))
}

pub fn parse_view_mode(s: &str) -> Result<ViewMode, String> {
    match s {
        "quad" => Ok(ViewMode::Quad),
        "bottom" => Ok(ViewMode::Bottom),
        "exploded" => Ok(ViewMode::Exploded),
        "xray" => Ok(ViewMode::Xray),
        other => Err(format!(
            "Invalid view '{other}': expected 'quad', 'bottom', 'exploded', or 'xray'"
        )),
    }
}

fn parse_eval_options(args: &Value) -> Result<EvalOptions, String> {
    let mut opts = EvalOptions::default();

    if let Some(v) = args.get("nozzle") {
        let n = v
            .as_f64()
            .ok_or_else(|| "Parameter 'nozzle' must be a positive finite number".to_string())?;
        if !n.is_finite() || n <= 0.0 {
            return Err("Parameter 'nozzle' must be a positive finite number".to_string());
        }
        opts.nozzle = n;
    }

    if let Some(v) = args.get("view") {
        let s = v
            .as_str()
            .ok_or_else(|| "Parameter 'view' must be a string".to_string())?;
        opts.view = parse_view_mode(s)?;
    }

    if let Some(v) = args.get("cut") {
        let obj = v
            .as_object()
            .ok_or_else(|| "Parameter 'cut' must be an object".to_string())?;
        validate_allowed_keys(obj, &["axis", "offset"], "cut")?;
        let axis_str = obj
            .get("axis")
            .and_then(Value::as_str)
            .ok_or_else(|| "Parameter 'cut.axis' must be 'x', 'y', or 'z'".to_string())?;
        let axis = match axis_str {
            "x" => 0,
            "y" => 1,
            "z" => 2,
            other => return Err(format!("Invalid cut.axis '{other}': expected 'x', 'y', or 'z'")),
        };
        let offset = obj
            .get("offset")
            .and_then(Value::as_f64)
            .ok_or_else(|| "Parameter 'cut.offset' must be a finite number".to_string())?;
        if !offset.is_finite() {
            return Err("Parameter 'cut.offset' must be finite".to_string());
        }
        opts.cut = Some(CutPlane { axis, offset });
    }

    if let Some(v) = args.get("move") {
        let obj = v
            .as_object()
            .ok_or_else(|| "Parameter 'move' must be an object".to_string())?;
        validate_allowed_keys(obj, &["part", "translate", "rotate", "origin", "steps"], "move")?;
        let part = obj
            .get("part")
            .and_then(Value::as_str)
            .filter(|s| !s.trim().is_empty())
            .ok_or_else(|| "Parameter 'move.part' must be a non-empty string".to_string())?
            .to_string();
        let translate = parse_vec3_opt(obj, "translate")?.unwrap_or([0.0, 0.0, 0.0]);
        let rotate_deg = parse_vec3_opt(obj, "rotate")?.unwrap_or([0.0, 0.0, 0.0]);
        let origin = parse_vec3_opt(obj, "origin")?;
        let steps = match obj.get("steps") {
            None => 1usize,
            Some(sv) => {
                let n = sv
                    .as_u64()
                    .ok_or_else(|| "Parameter 'move.steps' must be an integer 1..=32".to_string())?;
                if !(1..=32).contains(&n) {
                    return Err("Parameter 'move.steps' must be in 1..=32".to_string());
                }
                n as usize
            }
        };
        opts.move_spec = Some(MoveSpec {
            part,
            translate,
            rotate_deg,
            origin,
            steps,
        });
    }

    Ok(opts)
}

fn validate_allowed_keys(
    obj: &serde_json::Map<String, Value>,
    allowed: &[&str],
    context: &str,
) -> Result<(), String> {
    for key in obj.keys() {
        if !allowed.contains(&key.as_str()) {
            return Err(format!("Unknown parameter '{key}' for '{context}'"));
        }
    }
    Ok(())
}

fn handle_tool_call(engine: &mut Engine, params: &Value) -> Value {
    let Some(name) = params.get("name").and_then(Value::as_str) else {
        return tool_error("Missing required tool name");
    };
    let args = match params.get("arguments") {
        None | Some(Value::Null) => json!({}),
        Some(v @ Value::Object(_)) => v.clone(),
        Some(_) => return tool_error("Tool 'arguments' must be an object"),
    };
    let args_obj = args.as_object().expect("arguments checked as object");

    match name {
        "spec" => {
            if let Err(e) = validate_allowed_keys(args_obj, &[], "spec") {
                return tool_error(&e);
            }
            json!({
                "content": [{ "type": "text", "text": spec_text() }],
                "isError": false
            })
        }
        "eval" => {
            if let Err(e) = validate_allowed_keys(
                args_obj,
                &[
                    "file", "code", "params", "parts", "strict", "render", "nozzle", "view", "cut",
                    "move",
                ],
                "eval",
            ) {
                return tool_error(&e);
            }
            let input = match parse_source_input(&args) {
                Ok(s) => s,
                Err(e) => return tool_error(&e),
            };
            let opts = match parse_compile_options(&args) {
                Ok(o) => o,
                Err(e) => return tool_error(&e),
            };
            let eval_opts = match parse_eval_options(&args) {
                Ok(e) => e,
                Err(e) => return tool_error(&e),
            };
            let strict = match opt_bool_arg(&args, "strict", true) {
                Ok(b) => b,
                Err(e) => return tool_error(&e),
            };
            let render = match opt_bool_arg(&args, "render", true) {
                Ok(b) => b,
                Err(e) => return tool_error(&e),
            };
            let outcome =
                engine.eval_with_all_options(&input, &opts, &eval_opts, strict, render);
            let mut content = vec![json!({ "type": "text", "text": outcome.text })];
            if let Some(png_bytes) = outcome.png {
                content.push(json!({
                    "type": "image",
                    "data": base64_encode(&png_bytes),
                    "mimeType": "image/png"
                }));
            }
            json!({
                "content": content,
                "isError": !outcome.ok
            })
        }
        "section" => {
            if let Err(e) = validate_allowed_keys(
                args_obj,
                &["file", "code", "offset", "axis", "params", "parts"],
                "section",
            ) {
                return tool_error(&e);
            }
            let input = match parse_source_input(&args) {
                Ok(s) => s,
                Err(e) => return tool_error(&e),
            };
            let opts = match parse_compile_options(&args) {
                Ok(o) => o,
                Err(e) => return tool_error(&e),
            };
            let offset = match req_finite_f64_arg(&args, "offset") {
                Ok(v) => v,
                Err(e) => return tool_error(&e),
            };
            let axis_str = match opt_str_arg(&args, "axis", "z") {
                Ok(s) => s,
                Err(e) => return tool_error(&e),
            };
            let axis = match SectionAxis::parse(axis_str) {
                Ok(a) => a,
                Err(e) => return tool_error(&e),
            };
            let outcome = engine.section_with_options(&input, &opts, axis, offset, true);
            let mut content = vec![json!({ "type": "text", "text": outcome.text })];
            if let Some(png_bytes) = outcome.png {
                content.push(json!({
                    "type": "image",
                    "data": base64_encode(&png_bytes),
                    "mimeType": "image/png"
                }));
            }
            json!({
                "content": content,
                "isError": !outcome.ok
            })
        }
        "export" => {
            if let Err(e) = validate_allowed_keys(
                args_obj,
                &["file", "code", "out", "format", "params", "parts", "strict"],
                "export",
            ) {
                return tool_error(&e);
            }
            let input = match parse_source_input(&args) {
                Ok(s) => s,
                Err(e) => return tool_error(&e),
            };
            let opts = match parse_compile_options(&args) {
                Ok(o) => o,
                Err(e) => return tool_error(&e),
            };
            let out_str = match req_nonempty_str_arg(&args, "out") {
                Ok(s) => s,
                Err(e) => return tool_error(&e),
            };
            let fmt_str = match opt_str_arg(&args, "format", "3mf") {
                Ok(s) => s,
                Err(e) => return tool_error(&e),
            };
            let format = match ExportFormat::parse(fmt_str) {
                Ok(f) => f,
                Err(e) => return tool_error(&e),
            };
            let strict = match opt_bool_arg(&args, "strict", true) {
                Ok(b) => b,
                Err(e) => return tool_error(&e),
            };
            let outcome =
                engine.export_with_options(&input, &opts, Path::new(out_str), format, strict);
            json!({
                "content": [{ "type": "text", "text": outcome.text }],
                "isError": !outcome.ok
            })
        }
        other => tool_error(&format!("Unknown tool '{other}'")),
    }
}

fn parse_compile_options(args: &Value) -> Result<CompileOptions, String> {
    let mut params = BTreeMap::new();
    if let Some(raw_params) = args.get("params") {
        let map = raw_params
            .as_object()
            .ok_or_else(|| "Parameter 'params' must be an object".to_string())?;
        for (k, v) in map {
            validate_param_key(k)?;
            let literal = json_to_openscad_literal(v)?;
            params.insert(k.clone(), literal);
        }
    }

    let mut raw_parts = Vec::new();
    if let Some(raw_p) = args.get("parts") {
        let arr = raw_p
            .as_array()
            .ok_or_else(|| "Parameter 'parts' must be an array of strings".to_string())?;
        for item in arr {
            let s = item
                .as_str()
                .ok_or_else(|| "Parameter 'parts' entries must be strings".to_string())?;
            raw_parts.push(s.to_string());
        }
    }
    let parts = deduplicate_parts_filter(raw_parts)?;

    Ok(CompileOptions { params, parts })
}

fn parse_source_input(args: &Value) -> Result<SourceInput, String> {
    let file = match args.get("file") {
        None => None,
        Some(v) => Some(
            v.as_str()
                .ok_or_else(|| "Parameter 'file' must be a string".to_string())?,
        ),
    };
    let code = match args.get("code") {
        None => None,
        Some(v) => Some(
            v.as_str()
                .ok_or_else(|| "Parameter 'code' must be a string".to_string())?,
        ),
    };
    match (file, code) {
        (Some(f), None) => {
            if f.trim().is_empty() {
                return Err("'file' must not be empty".to_string());
            }
            Ok(SourceInput::File(PathBuf::from(f)))
        }
        (None, Some(c)) => Ok(SourceInput::Code(c.to_string())),
        (Some(_), Some(_)) => Err("Provide either 'file' or 'code', not both".to_string()),
        (None, None) => Err("Provide either 'file' or 'code'".to_string()),
    }
}

fn tool_error(msg: &str) -> Value {
    json!({
        "content": [{ "type": "text", "text": format!("ERROR: {msg}") }],
        "isError": true
    })
}

/// Built-in RFC 4648 standard base64 encoder (zero extra crates).
pub fn base64_encode(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = Vec::with_capacity(input.len().div_ceil(3) * 4);
    let (chunks, rem) = input.as_chunks::<3>();
    for chunk in chunks {
        let triple = ((chunk[0] as u32) << 16) | ((chunk[1] as u32) << 8) | (chunk[2] as u32);
        out.push(TABLE[((triple >> 18) & 0x3F) as usize]);
        out.push(TABLE[((triple >> 12) & 0x3F) as usize]);
        out.push(TABLE[((triple >> 6) & 0x3F) as usize]);
        out.push(TABLE[(triple & 0x3F) as usize]);
    }
    if rem.len() == 1 {
        let triple = (rem[0] as u32) << 16;
        out.push(TABLE[((triple >> 18) & 0x3F) as usize]);
        out.push(TABLE[((triple >> 12) & 0x3F) as usize]);
        out.push(b'=');
        out.push(b'=');
    } else if rem.len() == 2 {
        let triple = ((rem[0] as u32) << 16) | ((rem[1] as u32) << 8);
        out.push(TABLE[((triple >> 18) & 0x3F) as usize]);
        out.push(TABLE[((triple >> 12) & 0x3F) as usize]);
        out.push(TABLE[((triple >> 6) & 0x3F) as usize]);
        out.push(b'=');
    }
    String::from_utf8(out).expect("valid ASCII base64")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_rfc4648_vectors() {
        assert_eq!(base64_encode(b""), "");
        assert_eq!(base64_encode(b"f"), "Zg==");
        assert_eq!(base64_encode(b"fo"), "Zm8=");
        assert_eq!(base64_encode(b"foo"), "Zm9v");
        assert_eq!(base64_encode(b"foob"), "Zm9vYg==");
        assert_eq!(base64_encode(b"fooba"), "Zm9vYmE=");
        assert_eq!(base64_encode(b"foobar"), "Zm9vYmFy");
    }

    #[test]
    fn mcp_lifecycle_and_lean_schema_budget() {
        let mut engine = Engine::new();

        // initialize
        let init_resp = handle_jsonrpc_line(
            &mut engine,
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05"}}"#,
        )
        .expect("init response");
        assert_eq!(init_resp["result"]["serverInfo"]["name"], "scad-mcp");
        assert!(init_resp["result"]["instructions"]
            .as_str()
            .unwrap()
            .contains("spec"));

        // notification produces no response
        assert!(handle_jsonrpc_line(
            &mut engine,
            r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#
        )
        .is_none());

        // ping
        let ping_resp =
            handle_jsonrpc_line(&mut engine, r#"{"jsonrpc":"2.0","id":2,"method":"ping"}"#)
                .expect("ping response");
        assert!(ping_resp.get("result").is_some());

        // tools/list has exactly 4 tools and <800 tokens (~3200 chars worst-case)
        let list_resp = handle_jsonrpc_line(
            &mut engine,
            r#"{"jsonrpc":"2.0","id":3,"method":"tools/list"}"#,
        )
        .expect("tools/list response");
        let tools = list_resp["result"]["tools"].as_array().unwrap();
        assert_eq!(tools.len(), 4);
        let schema_str = serde_json::to_string(&list_resp["result"]).unwrap();
        // Rough upper bound: 4 chars/token => <800 tokens is <3200 chars
        assert!(
            schema_str.len() < 3200,
            "MCP tool schema too large: {} bytes",
            schema_str.len()
        );

        // spec tool call
        let spec_resp = handle_jsonrpc_line(
            &mut engine,
            r#"{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"spec","arguments":{}}}"#,
        )
        .expect("spec response");
        assert_eq!(spec_resp["result"]["isError"], false);
        assert!(spec_resp["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("through_hole"));

        // invalid args return normal JSON-RPC result with isError: true
        let err_resp = handle_jsonrpc_line(
            &mut engine,
            r#"{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"eval","arguments":{}}}"#,
        )
        .expect("error response");
        assert!(err_resp.get("error").is_none());
        assert_eq!(err_resp["result"]["isError"], true);
    }

    #[test]
    fn spec_adapts_to_bosl2_availability() {
        let with_bosl2 = build_spec_text(true);
        assert!(with_bosl2.contains("include <BOSL2/std.scad>"));
        assert!(!with_bosl2.contains("BOSL2 is not installed"));

        let without_bosl2 = build_spec_text(false);
        assert!(without_bosl2.contains("BOSL2 is not installed"));
        assert!(without_bosl2.contains("cube"));
        assert!(without_bosl2.contains("linear_extrude"));
        assert!(without_bosl2.contains("scad-mcp install-bosl2"));
    }

    #[test]
    fn mcp_jsonrpc_non_object_and_strict_arg_typing() {
        let mut engine = Engine::new();

        for raw in [
            r#"[{"jsonrpc":"2.0","id":1,"method":"ping"}]"#,
            "123",
            "null",
            "{}",
            r#"{"id":1,"method":"ping"}"#,
        ] {
            let resp = handle_jsonrpc_line(&mut engine, raw).expect("expected -32600 response");
            assert_eq!(resp["error"]["code"], -32600, "raw={raw}: {resp}");
        }

        for bad_call in [
            r#"{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"eval","arguments":{"code":"cube(10);","strict":"false"}}}"#,
            r#"{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"eval","arguments":{"code":"cube(10);","render":"false"}}}"#,
            r#"{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"eval","arguments":{"file":123}}}"#,
            r#"{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"section","arguments":{"code":"cube(10);","offset":5,"axis":123}}}"#,
            r#"{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"eval","arguments":{"code":"cube(10);","params":{"_SCAD_MCP_PART":"x"}}}}"#,
            r#"{"jsonrpc":"2.0","id":6,"method":"tools/call","params":{"name":"eval","arguments":{"code":"cube(10);","params":{"1bad":10}}}}"#,
            r#"{"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"eval","arguments":{"code":"cube(10);","params":{"w":{"nested":1}}}}}"#,
            r#"{"jsonrpc":"2.0","id":8,"method":"tools/call","params":{"name":"eval","arguments":{"code":"cube(10);","parts":[""]}}}"#,
            r#"{"jsonrpc":"2.0","id":9,"method":"tools/call","params":{"name":"eval","arguments":{"code":"cube(10);","parts":[123]}}}"#,
            r#"{"jsonrpc":"2.0","id":10,"method":"tools/call","params":{"name":"eval","arguments":{"code":"cube(10);","strcit":false}}}"#,
            r#"{"jsonrpc":"2.0","id":11,"method":"tools/call","params":{"name":"spec","arguments":{"extra":1}}}"#,
        ] {
            let resp = handle_jsonrpc_line(&mut engine, bad_call).expect("error response");
            assert_eq!(resp["result"]["isError"], true, "call={bad_call}: {resp}");
        }
    }

    #[test]
    fn parts_summary_keeps_collisions_and_caps_separated_pairs() {
        let mut reports = Vec::new();
        for i in 0..20 {
            reports.push(PartPairReport {
                part_a: format!("p{i}"),
                part_b: format!("q{i}"),
                clearance: 20.0 - i as f64,
                collision: i == 3,
                contained: false,
                contact: i == 7,
            });
        }
        let line = format_parts_summary(&reports);
        assert!(line.contains("p3 <-> q3: clearance=0.00 mm (collision=1)"));
        assert!(line.contains("p7 <-> q7: clearance=0.00 mm, contact"));
        assert!(line.contains("(+10 more separated pairs)"), "{line}");
    }

    #[test]
    fn compile_cache_reused_across_eval_section_export() {
        let mut engine = Engine::new();
        let code = r#"
part("base") cube([20, 20, 5]);
part("lid") translate([0, 0, 5.2]) cube([20, 20, 3]);
"#;
        let input = SourceInput::Code(code.to_string());
        let opts = CompileOptions::default();

        // 1. First eval compiles and populates cache
        let ev1 = engine.eval_with_options(&input, &opts, true, false);
        assert!(ev1.ok, "{}", ev1.text);

        let hash = compute_source_hash_with_options(&input, &opts)
            .unwrap()
            .unwrap();
        let entry = engine.compile_cache.get(hash).expect("cache populated");
        assert!(entry.part_bvhs.get().is_some(), "BVHs populated on eval");
        assert!(
            entry.static_dfm_parts.get().is_some(),
            "static DFM populated on eval"
        );

        // 2. Follow-up eval(view="xray"), section, and export all hit the same Arc entry
        let ev2 = engine.eval_with_all_options(
            &input,
            &opts,
            &EvalOptions {
                view: ViewMode::Xray,
                ..Default::default()
            },
            true,
            true,
        );
        assert!(ev2.ok, "{}", ev2.text);
        assert!(ev2.png.is_some());

        let sec = engine.section_with_options(&input, &opts, SectionAxis::Z, 2.5, true);
        assert!(sec.ok, "{}", sec.text);
        assert!(sec.png.is_some());

        let tmp = std::env::temp_dir().join(format!("scad_mcp_cc_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let out_3mf = tmp.join("cached.3mf");
        let exp = engine.export_with_options(&input, &opts, &out_3mf, ExportFormat::ThreeMf, true);
        assert!(exp.ok, "{}", exp.text);
        assert!(out_3mf.is_file());
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
