//! OpenSCAD (`--backend=manifold --export-format binstl`) runner with startup
//! capability detection, RAII temp dirs, timeout enforcement, strict stderr
//! `ERROR:`/`assert()` parsing, `SCAD_MCP_PART` runtime discovery, and parallel
//! per-part `-D` compilation via `std::thread::scope`.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::io::Read;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{mpsc, Mutex, OnceLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

use crate::diff::cli_cache_path;
use crate::linter::{prepare_driver_with_options, CompileOptions, PreparedDriver, SourceInput};
use crate::stl::{merge_meshes, parse_binary_stl, Mesh};

const DEFAULT_TIMEOUT_SECS: u64 = 30;
const MAX_STDIO_BYTES: usize = 4 * 1024 * 1024;
const MAX_OVERFLOW_DIAG_BYTES: usize = 256 * 1024;
const MAX_TRACE_LINES: usize = 12;
static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

#[derive(Debug, Clone)]
pub struct OpenScadCaps {
    pub bin: String,
    pub has_backend: bool,
    pub has_export_format: bool,
    pub has_animate: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct CapsCacheEntry {
    bin_key: String,
    canon_path: String,
    file_size: u64,
    mtime_secs: u64,
    mtime_nanos: u32,
    has_backend: bool,
    has_export_format: bool,
    has_animate: bool,
}

#[derive(Debug, Default, Serialize, Deserialize)]
struct CapsCacheFile {
    version: u32,
    entries: Vec<CapsCacheEntry>,
}

static CAPS_CACHE: OnceLock<Mutex<HashMap<String, OpenScadCaps>>> = OnceLock::new();

fn caps_cache_path() -> PathBuf {
    cli_cache_path().with_file_name("caps-cache.json")
}

fn resolve_bin_on_path(bin: &str) -> Option<PathBuf> {
    let p = Path::new(bin);
    if p.components().count() > 1 || p.is_absolute() {
        return std::fs::canonicalize(p).ok().filter(|c| c.is_file());
    }
    let path_var = std::env::var_os("PATH")?;
    for dir in std::env::split_paths(&path_var) {
        let cand = dir.join(bin);
        if let Ok(canon) = std::fs::canonicalize(&cand) {
            if canon.is_file() {
                return Some(canon);
            }
        }
        #[cfg(windows)]
        {
            for ext in ["exe", "cmd", "bat"] {
                let cand_ext = dir.join(format!("{bin}.{ext}"));
                if let Ok(canon) = std::fs::canonicalize(&cand_ext) {
                    if canon.is_file() {
                        return Some(canon);
                    }
                }
            }
        }
    }
    None
}

fn bin_fingerprint(bin: &str) -> Option<(String, u64, u64, u32)> {
    let canon = resolve_bin_on_path(bin)?;
    let meta = std::fs::metadata(&canon).ok()?;
    let mtime = meta.modified().ok()?;
    let dur = mtime.duration_since(UNIX_EPOCH).ok()?;
    Some((
        canon.to_string_lossy().into_owned(),
        meta.len(),
        dur.as_secs(),
        dur.subsec_nanos(),
    ))
}

fn try_load_caps_from_disk(bin: &str, fp: &(String, u64, u64, u32)) -> Option<OpenScadCaps> {
    let bytes = std::fs::read(caps_cache_path()).ok()?;
    let cache: CapsCacheFile = serde_json::from_slice(&bytes).ok()?;
    if cache.version != 1 {
        return None;
    }
    cache
        .entries
        .into_iter()
        .find(|e| {
            e.bin_key == bin
                && e.canon_path == fp.0
                && e.file_size == fp.1
                && e.mtime_secs == fp.2
                && e.mtime_nanos == fp.3
        })
        .map(|e| OpenScadCaps {
            bin: bin.to_string(),
            has_backend: e.has_backend,
            has_export_format: e.has_export_format,
            has_animate: e.has_animate,
        })
}

fn save_caps_to_disk(bin: &str, fp: &(String, u64, u64, u32), caps: &OpenScadCaps) {
    let path = caps_cache_path();
    let mut cache = std::fs::read(&path)
        .ok()
        .and_then(|b| serde_json::from_slice::<CapsCacheFile>(&b).ok())
        .filter(|c| c.version == 1)
        .unwrap_or(CapsCacheFile {
            version: 1,
            entries: Vec::new(),
        });
    cache.entries.retain(|e| e.bin_key != bin);
    cache.entries.push(CapsCacheEntry {
        bin_key: bin.to_string(),
        canon_path: fp.0.clone(),
        file_size: fp.1,
        mtime_secs: fp.2,
        mtime_nanos: fp.3,
        has_backend: caps.has_backend,
        has_export_format: caps.has_export_format,
        has_animate: caps.has_animate,
    });
    if cache.entries.len() > 32 {
        let drop_n = cache.entries.len() - 32;
        cache.entries.drain(0..drop_n);
    }
    let Ok(json) = serde_json::to_vec(&cache) else {
        return;
    };
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        if std::fs::create_dir_all(parent).is_err() {
            return;
        }
        let seq = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let tmp = parent.join(format!(".caps-cache.{}.{seq}.tmp", std::process::id()));
        if std::fs::write(&tmp, &json).is_ok() && std::fs::rename(&tmp, &path).is_err() {
            let _ = std::fs::remove_file(&tmp);
        }
    }
}

pub fn detect_capabilities() -> Result<OpenScadCaps, String> {
    let bin = std::env::var("OPENSCAD_BIN")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "openscad".to_string());

    let cache = CAPS_CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    if let Ok(guard) = cache.lock() {
        if let Some(caps) = guard.get(&bin) {
            return Ok(caps.clone());
        }
    }

    let fp = bin_fingerprint(&bin);
    if let Some(ref fp_val) = fp {
        if let Some(disk_caps) = try_load_caps_from_disk(&bin, fp_val) {
            if let Ok(mut guard) = cache.lock() {
                guard.insert(bin, disk_caps.clone());
            }
            return Ok(disk_caps);
        }
    }

    let output = Command::new(&bin)
        .arg("--help")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .output()
        .map_err(|e| {
            format!(
                "Failed to execute OpenSCAD binary '{bin}': {e} (set OPENSCAD_BIN if installed elsewhere)"
            )
        })?;

    // OpenSCAD prints --help output to stderr on many builds; check both streams.
    let mut combined = String::from_utf8_lossy(&output.stdout).into_owned();
    combined.push('\n');
    combined.push_str(&String::from_utf8_lossy(&output.stderr));

    let caps = OpenScadCaps {
        bin: bin.clone(),
        has_backend: combined.contains("--backend"),
        has_export_format: combined.contains("--export-format"),
        has_animate: combined.contains("--animate"),
    };

    if let Some(ref fp_val) = fp {
        save_caps_to_disk(&bin, fp_val, &caps);
    }
    if let Ok(mut guard) = cache.lock() {
        guard.insert(bin, caps.clone());
    }
    Ok(caps)
}

fn mix_u64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

/// RAII temporary directory automatically deleted on drop.
pub struct TempDir {
    path: PathBuf,
}

impl TempDir {
    pub fn new(prefix: &str) -> Result<Self, String> {
        let base = std::env::temp_dir();
        let pid = std::process::id();
        for _ in 0..64 {
            let id = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
            let nanos = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_nanos())
                .unwrap_or(0);
            let stack_entropy = &id as *const u64 as usize as u64;
            let token = mix_u64(
                (nanos as u64) ^ ((nanos >> 64) as u64) ^ ((pid as u64) << 32) ^ id ^ stack_entropy,
            );
            let dir = base.join(format!("{prefix}_{pid}_{token:016x}_{id}"));
            match std::fs::create_dir(&dir) {
                Ok(()) => return Ok(Self { path: dir }),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => {
                    return Err(format!(
                        "Failed to create temp dir '{}': {e}",
                        dir.display()
                    ));
                }
            }
        }
        Err("Failed to create unique temp dir after 64 attempts".to_string())
    }

    pub fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

#[derive(Debug, Clone)]
pub struct SingleInvocation {
    pub exit_code: Option<i32>,
    pub timed_out: bool,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
    pub traces: Vec<String>,
    pub parts_discovered: Vec<String>,
    pub part_colors: HashMap<String, [u8; 3]>,
    pub stl_bytes: Option<Vec<u8>>,
}

#[derive(Debug, Clone)]
pub struct CompileOutput {
    pub driver: PreparedDriver,
    pub assembly: Option<Mesh>,
    pub parts: Vec<(String, Mesh)>,
    pub part_colors: HashMap<String, [u8; 3]>,
    pub declared_part_count: usize,
    pub untagged_geometry: bool,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
    pub traces: Vec<String>,
    pub timed_out: bool,
    pub exit_code: Option<i32>,
    pub elapsed_ms: u128,
}

impl CompileOutput {
    pub fn has_errors(&self) -> bool {
        self.timed_out || self.exit_code.map(|c| c != 0).unwrap_or(true) || !self.errors.is_empty()
    }
}

fn configured_timeout() -> Duration {
    let secs = std::env::var("SCAD_MCP_TIMEOUT_SECS")
        .ok()
        .and_then(|s| s.parse::<u64>().ok())
        .filter(|&s| s > 0)
        .unwrap_or(DEFAULT_TIMEOUT_SECS);
    Duration::from_secs(secs)
}

/// Compile a `.scad` file or inline code into an assembly mesh and (if >=2 `part()`
/// tags are discovered) parallel-compiled per-part meshes.
#[allow(dead_code)]
pub fn compile_model(input: &SourceInput) -> Result<CompileOutput, String> {
    compile_model_with_options(input, &CompileOptions::default())
}

pub fn compile_model_with_options(
    input: &SourceInput,
    opts: &CompileOptions,
) -> Result<CompileOutput, String> {
    let started = Instant::now();
    let caps = detect_capabilities()?;
    let temp = TempDir::new("scad_mcp")?;
    let driver = prepare_driver_with_options(input, temp.path(), opts)?;
    let timeout = configured_timeout();

    let assembly_stl = temp.path().join("assembly.stl");
    let first = run_openscad_once(
        &caps,
        &driver.driver_path,
        &assembly_stl,
        &opts.params,
        None,
        None,
        timeout,
        temp.path(),
        &driver.user_path,
        driver.is_inline,
    )?;

    let mut errors = first.errors;
    let mut warnings = first.warnings;
    let mut traces = first.traces;
    let discovered = first.parts_discovered;
    let part_colors = first.part_colors;

    let mut assembly = match first.stl_bytes {
        Some(bytes) if !bytes.is_empty() => match parse_binary_stl(&bytes) {
            Ok(mesh) => Some(mesh),
            Err(e) => {
                errors.push(e);
                None
            }
        },
        _ => None,
    };

    if !opts.parts.is_empty() && !first.timed_out && errors.is_empty() {
        let missing: Vec<&str> = opts
            .parts
            .iter()
            .filter(|req| !discovered.iter().any(|d| d == *req))
            .map(String::as_str)
            .collect();
        if !missing.is_empty() {
            let disc_desc = if discovered.is_empty() {
                "no part() calls discovered in model".to_string()
            } else {
                format!("discovered: [{}]", discovered.join(", "))
            };
            return Err(format!(
                "Requested part(s) not found: [{}] ({disc_desc})",
                missing.join(", ")
            ));
        }
    }

    let mut parts: Vec<(String, Mesh)> = Vec::new();
    let mut declared_part_count = discovered.len();
    let mut untagged_geometry = false;

    if let Some(ref asm) = assembly {
        let target_parts: Option<(&[String], bool)> = if !opts.parts.is_empty() {
            if opts.parts.len() == 1 && discovered.len() == 1 && opts.parts[0] == discovered[0] {
                declared_part_count = 1;
                parts.push((discovered[0].clone(), asm.clone()));
                None
            } else {
                declared_part_count = opts.parts.len();
                Some((opts.parts.as_slice(), discovered.len() >= 2))
            }
        } else if discovered.len() >= 2 {
            Some((discovered.as_slice(), true))
        } else if discovered.len() == 1 {
            parts.push((discovered[0].clone(), asm.clone()));
            None
        } else {
            parts.push(("model".to_string(), asm.clone()));
            None
        };

        if let Some((part_names, run_untagged_probe)) = target_parts {
            if !first.timed_out {
                let mut probe_sentinel = "__SCAD_MCP_NONE__".to_string();
                if run_untagged_probe {
                    // Unique sentinel that matches no discovered part() to detect untagged top-level geometry
                    while discovered.iter().any(|d| d == &probe_sentinel) {
                        probe_sentinel.push('_');
                    }
                }

                // Fast single-process multi-part compilation via OpenSCAD `--animate`
                let total_frames = part_names.len() + usize::from(run_untagged_probe);
                let animate_ok = if caps.has_animate && !driver.uses_dollar_t && total_frames >= 2 {
                    try_compile_parts_animate(
                        &caps,
                        &driver,
                        part_names,
                        run_untagged_probe.then_some(probe_sentinel.as_str()),
                        &opts.params,
                        timeout,
                        temp.path(),
                        &mut parts,
                        &mut untagged_geometry,
                        &mut warnings,
                        &mut traces,
                    )
                } else {
                    false
                };

                if !animate_ok {
                    struct Job {
                        part_idx: Option<usize>,
                        filter: String,
                        out_path: PathBuf,
                    }
                    let mut jobs = Vec::with_capacity(total_frames);
                    for (idx, name) in part_names.iter().enumerate() {
                        jobs.push(Job {
                            part_idx: Some(idx),
                            filter: name.clone(),
                            out_path: temp.path().join(format!("part_{idx}.stl")),
                        });
                    }
                    if run_untagged_probe {
                        jobs.push(Job {
                            part_idx: None,
                            filter: probe_sentinel,
                            out_path: temp.path().join("part_untagged_probe.stl"),
                        });
                    }

                    let max_workers = std::thread::available_parallelism()
                        .map(|n| n.get())
                        .unwrap_or(4)
                        .clamp(1, 8)
                        .min(jobs.len());
                    let next_job = AtomicUsize::new(0);

                    enum ParsedJobOut {
                        Part(Box<(SingleInvocation, Option<Result<Mesh, String>>)>),
                        Probe(bool),
                    }
                    type JobResult = (Option<usize>, String, Result<ParsedJobOut, String>);
                    let worker_batches: Vec<Vec<JobResult>> = std::thread::scope(|scope| {
                        let mut handles = Vec::with_capacity(max_workers);
                        for _ in 0..max_workers {
                            let caps_ref = &caps;
                            let driver_path = &driver.driver_path;
                            let params_ref = &opts.params;
                            let temp_path = temp.path();
                            let user_path = &driver.user_path;
                            let is_inline = driver.is_inline;
                            let jobs_ref = &jobs;
                            let cursor = &next_job;
                            handles.push(scope.spawn(move || {
                                let mut local = Vec::new();
                                loop {
                                    let idx = cursor.fetch_add(1, Ordering::Relaxed);
                                    if idx >= jobs_ref.len() {
                                        break;
                                    }
                                    let job = &jobs_ref[idx];
                                    let res = run_openscad_once(
                                        caps_ref,
                                        driver_path,
                                        &job.out_path,
                                        params_ref,
                                        Some(&job.filter),
                                        None,
                                        timeout,
                                        temp_path,
                                        user_path,
                                        is_inline,
                                    )
                                    .map(|mut inv| {
                                        if job.part_idx.is_none() {
                                            let has_geo = !inv.timed_out
                                                && inv.stl_bytes.as_deref().is_some_and(|b| {
                                                    parse_binary_stl(b).is_ok_and(|m| !m.is_empty())
                                                });
                                            ParsedJobOut::Probe(has_geo)
                                        } else {
                                            let mesh_res =
                                                inv.stl_bytes.take().map(|b| parse_binary_stl(&b));
                                            ParsedJobOut::Part(Box::new((inv, mesh_res)))
                                        }
                                    });
                                    local.push((job.part_idx, job.filter.clone(), res));
                                }
                                local
                            }));
                        }
                        handles
                            .into_iter()
                            .map(|h| h.join().unwrap_or_default())
                            .collect()
                    });

                    type PartSlotVal =
                        Result<(SingleInvocation, Option<Result<Mesh, String>>), String>;
                    let mut part_slots: Vec<Option<(String, PartSlotVal)>> =
                        vec![None; part_names.len()];
                    for batch in worker_batches {
                        for (part_idx, name, res) in batch {
                            match part_idx {
                                Some(idx) => match res {
                                    Ok(ParsedJobOut::Part(boxed)) => {
                                        part_slots[idx] = Some((name, Ok(*boxed)));
                                    }
                                    Err(e) => part_slots[idx] = Some((name, Err(e))),
                                    Ok(ParsedJobOut::Probe(_)) => {}
                                },
                                None => {
                                    if let Ok(ParsedJobOut::Probe(has_geo)) = res {
                                        if has_geo {
                                            untagged_geometry = true;
                                        }
                                    }
                                }
                            }
                        }
                    }

                    for (idx, slot) in part_slots.into_iter().enumerate() {
                        let (name, res) = slot.unwrap_or_else(|| {
                            (part_names[idx].clone(), Err("worker panicked".to_string()))
                        });
                        match res {
                            Ok((inv, mesh_opt)) => {
                                for e in inv.errors {
                                    if !errors.contains(&e) {
                                        errors.push(format!("[part:{name}] {e}"));
                                    }
                                }
                                for w in inv.warnings {
                                    if !warnings.contains(&w) {
                                        warnings.push(w);
                                    }
                                }
                                for t in inv.traces {
                                    if traces.len() < MAX_TRACE_LINES && !traces.contains(&t) {
                                        traces.push(t);
                                    }
                                }
                                if inv.timed_out {
                                    errors.push(format!(
                                        "OpenSCAD timed out compiling part '{name}'"
                                    ));
                                }
                                match mesh_opt {
                                    Some(Ok(mesh)) => parts.push((name, mesh)),
                                    Some(Err(e)) => errors.push(format!("[part:{name}] {e}")),
                                    None => warnings
                                        .push(format!("part('{name}') produced empty geometry")),
                                }
                            }
                            Err(e) => errors.push(format!("[part:{name}] {e}")),
                        }
                    }
                }

                // When filtering to a subset of parts, rebuild `assembly` from only the requested parts
                if !opts.parts.is_empty() {
                    assembly = if parts.is_empty() {
                        None
                    } else if parts.len() == 1 {
                        Some(parts[0].1.clone())
                    } else {
                        let refs: Vec<&Mesh> = parts.iter().map(|(_, m)| m).collect();
                        Some(merge_meshes(&refs))
                    };
                }
            }
        }
    }

    Ok(CompileOutput {
        driver,
        assembly,
        parts,
        part_colors,
        declared_part_count,
        untagged_geometry,
        errors,
        warnings,
        traces,
        timed_out: first.timed_out,
        exit_code: first.exit_code,
        elapsed_ms: started.elapsed().as_millis(),
    })
}

fn read_pipe_capped<R: Read>(pipe: Option<R>, max_bytes: usize) -> Vec<u8> {
    let Some(mut p) = pipe else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut chunk = [0u8; 8192];
    loop {
        match p.read(&mut chunk) {
            Ok(0) => break,
            Ok(n) => {
                if out.len() < max_bytes {
                    let take = (max_bytes - out.len()).min(n);
                    out.extend_from_slice(&chunk[..take]);
                }
            }
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(_) => break,
        }
    }
    out
}

fn read_stderr_capped<R: Read>(pipe: Option<R>, max_bytes: usize) -> Vec<u8> {
    let Some(mut p) = pipe else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut chunk = [0u8; 8192];
    let mut overflow_mode = false;
    let mut line_buf: Vec<u8> = Vec::new();
    let mut diag_saved = 0usize;

    let flush_overflow_line = |line: &[u8], out: &mut Vec<u8>, diag_saved: &mut usize| {
        if *diag_saved >= MAX_OVERFLOW_DIAG_BYTES {
            return;
        }
        let trimmed = line
            .iter()
            .position(|&b| !b.is_ascii_whitespace())
            .map(|s| &line[s..])
            .unwrap_or(&[]);
        let keep = trimmed.starts_with(b"ERROR:")
            || trimmed.starts_with(b"WARNING:")
            || trimmed.starts_with(b"TRACE:")
            || trimmed.starts_with(b"ECHO: \"SCAD_MCP_PART\"");
        if keep {
            let take = trimmed
                .len()
                .min(MAX_OVERFLOW_DIAG_BYTES.saturating_sub(*diag_saved));
            if !out.is_empty() && !out.ends_with(b"\n") {
                out.push(b'\n');
            }
            out.extend_from_slice(&trimmed[..take]);
            out.push(b'\n');
            *diag_saved += take + 1;
        }
    };

    loop {
        match p.read(&mut chunk) {
            Ok(0) => break,
            Ok(n) => {
                let mut slice = &chunk[..n];
                if !overflow_mode {
                    let rem = max_bytes.saturating_sub(out.len());
                    if slice.len() <= rem {
                        out.extend_from_slice(slice);
                        continue;
                    }
                    out.extend_from_slice(&slice[..rem]);
                    slice = &slice[rem..];
                    overflow_mode = true;
                    // Preserve any partial trailing line split across the max_bytes boundary
                    if let Some(last_nl) = out.iter().rposition(|&b| b == b'\n') {
                        let tail = &out[last_nl + 1..];
                        if tail.len() <= 4096 {
                            line_buf.extend_from_slice(tail);
                            out.truncate(last_nl + 1);
                        }
                    }
                }
                for &b in slice {
                    if b == b'\n' {
                        flush_overflow_line(&line_buf, &mut out, &mut diag_saved);
                        line_buf.clear();
                    } else if line_buf.len() < 8192 {
                        line_buf.push(b);
                    }
                }
            }
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(_) => break,
        }
    }
    if overflow_mode && !line_buf.is_empty() {
        flush_overflow_line(&line_buf, &mut out, &mut diag_saved);
    }
    out
}

fn escape_openscad_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c => out.push(c),
        }
    }
    out
}

const TERM_GRACE: Duration = Duration::from_millis(500);

#[allow(clippy::too_many_arguments)]
fn try_compile_parts_animate(
    caps: &OpenScadCaps,
    driver: &PreparedDriver,
    part_names: &[String],
    probe_sentinel: Option<&str>,
    params: &BTreeMap<String, String>,
    timeout: Duration,
    temp_dir: &Path,
    parts_out: &mut Vec<(String, Mesh)>,
    untagged_out: &mut bool,
    warnings: &mut Vec<String>,
    traces: &mut Vec<String>,
) -> bool {
    let total_frames = part_names.len() + usize::from(probe_sentinel.is_some());
    let mut parts_array = String::from("[");
    for (idx, name) in part_names.iter().enumerate() {
        if idx > 0 {
            parts_array.push_str(", ");
        }
        let escaped = escape_openscad_string(name);
        parts_array.push('"');
        parts_array.push_str(&escaped);
        parts_array.push('"');
    }
    if let Some(sentinel) = probe_sentinel {
        if !part_names.is_empty() {
            parts_array.push_str(", ");
        }
        let escaped = escape_openscad_string(sentinel);
        parts_array.push('"');
        parts_array.push_str(&escaped);
        parts_array.push('"');
    }
    parts_array.push(']');

    let mut anim_src = String::new();
    if driver.fn_defaulted {
        anim_src.push_str("$fn = 48;\n");
    }
    // Declare `_SCAD_MCP_PARTS` BEFORE `scad_mcp_prelude.scad` (which declares
    // `_SCAD_MCP_PART = "";`) so OpenSCAD evaluates `_SCAD_MCP_PARTS` before
    // resolving the overridden `_SCAD_MCP_PART` binding at its declaration site.
    anim_src.push_str(&format!("_SCAD_MCP_PARTS = {parts_array};\n"));
    anim_src.push_str(&format!("include <{}>\n", driver.prelude_inc));
    anim_src.push_str(&format!("include <{}>\n", driver.user_inc));
    anim_src.push_str(&format!("include <{}>\n", driver.override_inc));
    anim_src.push_str(
        "_SCAD_MCP_PART = _SCAD_MCP_PARTS[min(len(_SCAD_MCP_PARTS) - 1, floor($t * len(_SCAD_MCP_PARTS) + 0.5))];\n",
    );

    let anim_driver = temp_dir.join("driver_parts.scad");
    if std::fs::write(&anim_driver, &anim_src).is_err() {
        return false;
    }
    let anim_out_base = temp_dir.join("anim_part.stl");
    let Ok(anim_inv) = run_openscad_once(
        caps,
        &anim_driver,
        &anim_out_base,
        params,
        None,
        Some(total_frames),
        timeout,
        temp_dir,
        &driver.user_path,
        driver.is_inline,
    ) else {
        return false;
    };

    if anim_inv.timed_out {
        return false;
    }

    let has_real_error = anim_inv
        .errors
        .iter()
        .any(|e| !e.contains("Current top level object is empty"));
    if has_real_error {
        return false;
    }

    let part_paths: Vec<PathBuf> = (0..part_names.len())
        .map(|idx| temp_dir.join(format!("anim_part{idx:05}.stl")))
        .collect();
    for p in &part_paths {
        let Ok(meta) = std::fs::metadata(p) else {
            return false;
        };
        if meta.len() < 84 {
            return false;
        }
    }

    // Parse all part STLs in parallel
    let workers = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4)
        .clamp(1, 8)
        .min(part_paths.len());
    let next_idx = AtomicUsize::new(0);
    let paths_ref = &part_paths;
    let parsed_batches: Vec<Vec<(usize, Result<Mesh, String>)>> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(workers);
        for _ in 0..workers {
            let cursor = &next_idx;
            handles.push(scope.spawn(move || {
                let mut local = Vec::new();
                loop {
                    let idx = cursor.fetch_add(1, Ordering::Relaxed);
                    if idx >= paths_ref.len() {
                        break;
                    }
                    let res = std::fs::read(&paths_ref[idx])
                        .map_err(|e| format!("Failed to read part STL: {e}"))
                        .and_then(|bytes| parse_binary_stl(&bytes));
                    local.push((idx, res));
                }
                local
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().unwrap_or_default())
            .collect()
    });

    let mut parsed_slots: Vec<Option<Mesh>> = vec![None; part_names.len()];
    for batch in parsed_batches {
        for (idx, res) in batch {
            match res {
                Ok(mesh) => parsed_slots[idx] = Some(mesh),
                Err(_) => return false,
            }
        }
    }

    if probe_sentinel.is_some() {
        let probe_path = temp_dir.join(format!("anim_part{:05}.stl", part_names.len()));
        if let Ok(bytes) = std::fs::read(&probe_path) {
            if parse_binary_stl(&bytes).is_ok_and(|m| !m.is_empty()) {
                *untagged_out = true;
            }
        }
    }

    for (idx, slot) in parsed_slots.into_iter().enumerate() {
        let Some(mesh) = slot else {
            return false;
        };
        parts_out.push((part_names[idx].clone(), mesh));
    }

    for w in anim_inv.warnings {
        if !warnings.contains(&w) {
            warnings.push(w);
        }
    }
    for t in anim_inv.traces {
        if traces.len() < MAX_TRACE_LINES && !traces.contains(&t) {
            traces.push(t);
        }
    }

    true
}

#[cfg(unix)]
fn signal_process_group(pid: u32, sig: i32) {
    extern "C" {
        fn kill(pid: i32, sig: i32) -> i32;
    }
    if let Ok(pgid) = i32::try_from(pid) {
        if pgid > 0 {
            // SAFETY: pgid > 0 sends `sig` to the child's dedicated process group (-pgid)
            // before wait() reaps the leader.
            unsafe {
                kill(-pgid, sig);
            }
        }
    }
}

/// Gracefully terminate a timed-out or failed child process and its process group.
/// On Unix, sends `SIGTERM` first (allowing wrappers such as `podman exec` / `distrobox-enter`
/// to forward the signal into container PID namespaces), waits up to `TERM_GRACE` for clean
/// exit, and then escalates to `SIGKILL` on the process group to sweep any stubborn survivors.
fn terminate_child(child: &mut std::process::Child, child_pid: u32) {
    #[cfg(unix)]
    {
        const SIGTERM: i32 = 15;
        const SIGKILL: i32 = 9;

        signal_process_group(child_pid, SIGTERM);
        let deadline = Instant::now() + TERM_GRACE;
        let mut exited = false;
        while Instant::now() < deadline {
            match child.try_wait() {
                Ok(Some(_)) => {
                    exited = true;
                    break;
                }
                Ok(None) => std::thread::sleep(Duration::from_millis(5)),
                Err(_) => break,
            }
        }
        signal_process_group(child_pid, SIGKILL);
        if !exited {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
    #[cfg(not(unix))]
    {
        let _ = child_pid;
        let _ = child.kill();
        let _ = child.wait();
    }
}

#[allow(clippy::too_many_arguments)]
fn run_openscad_once(
    caps: &OpenScadCaps,
    driver_path: &Path,
    out_stl: &Path,
    params: &BTreeMap<String, String>,
    part_filter: Option<&str>,
    animate_frames: Option<usize>,
    timeout: Duration,
    temp_dir: &Path,
    user_path: &Path,
    is_inline: bool,
) -> Result<SingleInvocation, String> {
    let mut cmd = Command::new(&caps.bin);
    if caps.has_backend {
        cmd.arg("--backend=manifold");
    }
    if caps.has_export_format {
        cmd.arg("--export-format").arg("binstl");
    }
    if let Some(frames) = animate_frames {
        cmd.arg("--animate").arg(frames.to_string());
    }
    for (k, v) in params {
        cmd.arg("-D").arg(format!("{k}={v}"));
    }
    if let Some(part) = part_filter {
        let escaped = escape_openscad_string(part);
        cmd.arg("-D").arg(format!("_SCAD_MCP_PART=\"{escaped}\""));
    }
    cmd.arg("-o").arg(out_stl).arg(driver_path);
    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());

    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        cmd.process_group(0);
    }

    let mut child = cmd
        .spawn()
        .map_err(|e| format!("Failed to spawn '{}': {e}", caps.bin))?;
    let child_pid = child.id();

    let stdout_pipe = child.stdout.take();
    let stderr_pipe = child.stderr.take();

    // Drain stdout and stderr concurrently (capped in memory, draining excess to EOF)
    let (stdout_tx, stdout_rx) = mpsc::channel();
    let (stderr_tx, stderr_rx) = mpsc::channel();
    std::thread::spawn(move || {
        let _ = stdout_tx.send(read_pipe_capped(stdout_pipe, MAX_STDIO_BYTES));
    });
    std::thread::spawn(move || {
        let _ = stderr_tx.send(read_stderr_capped(stderr_pipe, MAX_STDIO_BYTES));
    });

    let start = Instant::now();
    let mut timed_out = false;
    let mut polls = 0u32;
    let exit_code = loop {
        match child.try_wait() {
            Ok(Some(status)) => break status.code(),
            Ok(None) => {
                if start.elapsed() >= timeout {
                    timed_out = true;
                    terminate_child(&mut child, child_pid);
                    break None;
                }
                let sleep_dur = if polls < 20 {
                    Duration::from_micros(500)
                } else if polls < 70 {
                    Duration::from_millis(1)
                } else {
                    Duration::from_millis(3)
                };
                polls = polls.saturating_add(1);
                std::thread::sleep(sleep_dur);
            }
            Err(e) => {
                terminate_child(&mut child, child_pid);
                return Err(format!("Error waiting for OpenSCAD: {e}"));
            }
        }
    };

    let _stdout = if timed_out {
        stdout_rx
            .recv_timeout(Duration::from_millis(250))
            .unwrap_or_default()
    } else {
        stdout_rx.recv().unwrap_or_default()
    };
    let stderr_bytes = if timed_out {
        stderr_rx
            .recv_timeout(Duration::from_millis(250))
            .unwrap_or_default()
    } else {
        stderr_rx.recv().unwrap_or_default()
    };
    let stderr_text = String::from_utf8_lossy(&stderr_bytes);

    let parsed =
        parse_openscad_stderr_with_user(&stderr_text, temp_dir, Some(user_path), is_inline);
    let mut errors = parsed.errors;

    if timed_out {
        errors.push(format!(
            "OpenSCAD execution timed out after {}s",
            timeout.as_secs()
        ));
    }

    let stl_bytes = if animate_frames.is_none() && !timed_out && out_stl.is_file() {
        std::fs::read(out_stl).ok().filter(|b| !b.is_empty())
    } else {
        None
    };

    Ok(SingleInvocation {
        exit_code,
        timed_out,
        errors,
        warnings: parsed.warnings,
        traces: parsed.traces,
        parts_discovered: parsed.parts_discovered,
        part_colors: parsed.part_colors,
        stl_bytes,
    })
}

#[derive(Debug, Clone)]
pub struct ParsedStderr {
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
    pub traces: Vec<String>,
    pub parts_discovered: Vec<String>,
    pub part_colors: HashMap<String, [u8; 3]>,
}

/// Returns true if an OpenSCAD `WARNING:` line represents a fatal typo, missing
/// file, undefined operation, or invalid parameter conversion that produces
/// silently broken geometry under `strict = true`.
pub fn is_fatal_openscad_warning(line: &str) -> bool {
    let body = line.strip_prefix("WARNING:").unwrap_or(line).trim_start();
    [
        "Ignoring unknown variable",
        "Ignoring unknown module",
        "Ignoring unknown function",
        "Can't find include file",
        "Can't open include file",
        "Can't open library",
        "Can't open import file",
        "Can't open file",
        "undefined operation",
        "Unable to convert",
    ]
    .iter()
    .any(|prefix| body.starts_with(prefix))
}

fn relative_path_fwd(from_dir: &Path, to_path: &Path) -> Option<String> {
    let from_comps: Vec<Component<'_>> = from_dir.components().collect();
    let to_comps: Vec<Component<'_>> = to_path.components().collect();
    let mut common = 0usize;
    while common < from_comps.len()
        && common < to_comps.len()
        && from_comps[common] == to_comps[common]
    {
        common += 1;
    }
    if common == 0 {
        return None;
    }
    let mut parts: Vec<String> = Vec::new();
    for comp in &from_comps[common..] {
        if matches!(comp, Component::Normal(_)) {
            parts.push("..".to_string());
        }
    }
    for comp in &to_comps[common..] {
        if let Component::Normal(s) = comp {
            parts.push(s.to_string_lossy().into_owned());
        }
    }
    if parts.is_empty() {
        None
    } else {
        Some(parts.join("/"))
    }
}

fn scrub_wrapper_paths(
    line: &str,
    temp_dir: &Path,
    user_path: Option<&Path>,
    is_inline: bool,
) -> String {
    let model_path = temp_dir.join("model.scad").to_string_lossy().into_owned();
    let driver_path = temp_dir.join("driver.scad").to_string_lossy().into_owned();
    let driver_parts_path = temp_dir
        .join("driver_parts.scad")
        .to_string_lossy()
        .into_owned();
    let prelude_path = temp_dir
        .join("scad_mcp_prelude.scad")
        .to_string_lossy()
        .into_owned();
    let part_override_path = temp_dir
        .join("scad_mcp_part_override.scad")
        .to_string_lossy()
        .into_owned();

    let mut cleaned = line.to_string();
    if is_inline {
        cleaned = cleaned.replace(&model_path, "<inline>");
    }
    cleaned = cleaned.replace(&driver_path, "<driver>");
    cleaned = cleaned.replace(&driver_parts_path, "<driver>");
    cleaned = cleaned.replace(&prelude_path, "<prelude>");
    cleaned = cleaned.replace(&part_override_path, "<prelude>");

    // Also scrub relative paths (e.g. `../scad_mcp_.../driver.scad`) and basenames
    if let Some(dir_name) = temp_dir.file_name().and_then(|s| s.to_str()) {
        for (fname, tag) in [
            ("driver.scad", "<driver>"),
            ("driver_parts.scad", "<driver>"),
            ("scad_mcp_prelude.scad", "<prelude>"),
            ("scad_mcp_part_override.scad", "<prelude>"),
        ] {
            let rel_prefix = format!("../{dir_name}/{fname}");
            cleaned = cleaned.replace(&rel_prefix, tag);
            let dir_prefix = format!("{dir_name}/{fname}");
            cleaned = cleaned.replace(&dir_prefix, tag);
        }
        if is_inline {
            let rel_model = format!("../{dir_name}/model.scad");
            cleaned = cleaned.replace(&rel_model, "<inline>");
            let dir_model = format!("{dir_name}/model.scad");
            cleaned = cleaned.replace(&dir_model, "<inline>");
        }
    }

    // Rewrite temp-relative paths for file inputs (e.g. `../../.../user.scad`) back
    // to the user's canonical file/directory path.
    if !is_inline {
        if let Some(upath) = user_path {
            let upath_str = upath.to_string_lossy().replace('\\', "/");
            let mut base_dirs = vec![temp_dir.to_path_buf()];
            if let Ok(canon_tmp) = std::fs::canonicalize(temp_dir) {
                if canon_tmp != temp_dir {
                    base_dirs.push(canon_tmp);
                }
            }
            for base in &base_dirs {
                if let Some(rel_file) = relative_path_fwd(base, upath) {
                    cleaned = cleaned.replace(&rel_file, &upath_str);
                }
                if let Some(udir) = upath.parent() {
                    let udir_str = udir.to_string_lossy().replace('\\', "/");
                    if let Some(rel_dir) = relative_path_fwd(base, udir) {
                        let rel_prefix = format!("{rel_dir}/");
                        let abs_prefix = format!("{udir_str}/");
                        cleaned = cleaned.replace(&rel_prefix, &abs_prefix);
                    }
                }
            }
        }
    }

    for (needle, repl) in [
        ("in file driver.scad", "in file <driver>"),
        ("in file driver_parts.scad", "in file <driver>"),
        ("in file scad_mcp_prelude.scad", "in file <prelude>"),
        ("in file scad_mcp_part_override.scad", "in file <prelude>"),
    ] {
        cleaned = cleaned.replace(needle, repl);
    }
    if is_inline {
        cleaned = cleaned.replace("in file model.scad", "in file <inline>");
    }

    cleaned
}

#[cfg(test)]
pub fn parse_openscad_stderr(stderr: &str, temp_dir: &Path, is_inline: bool) -> ParsedStderr {
    parse_openscad_stderr_with_user(stderr, temp_dir, None, is_inline)
}

pub fn parse_openscad_stderr_with_user(
    stderr: &str,
    temp_dir: &Path,
    user_path: Option<&Path>,
    is_inline: bool,
) -> ParsedStderr {
    let mut errors = Vec::new();
    let mut warnings = Vec::new();
    let mut traces = Vec::new();
    let mut parts_discovered = Vec::new();
    let mut part_colors = HashMap::new();
    let mut seen_parts = HashSet::new();
    let mut in_multiline_echo = false;

    // In OpenSCAD's `echo()` output, every completed string literal is terminated
    // by `"` followed only by EOL, `,`, or `]`. A line with `"` whose last `"` is
    // followed by any other character indicates an unclosed multi-line string literal.
    let has_unclosed_echo_quote = |s: &str| -> bool {
        let Some(last_q) = s.rfind('"') else {
            return false;
        };
        match s.as_bytes().get(last_q + 1) {
            None | Some(b',') | Some(b']') => false,
            Some(_) => true,
        }
    };

    // Count unescaped `"` characters on a line to track multi-line quoted assertion strings.
    let has_odd_unescaped_quotes = |s: &str| -> bool {
        let mut odd = false;
        let mut escaped = false;
        for b in s.bytes() {
            if escaped {
                escaped = false;
                continue;
            }
            if b == b'\\' {
                escaped = true;
            } else if b == b'"' {
                odd = !odd;
            }
        }
        odd
    };

    let mut in_multiline_error = false;
    for raw_line in stderr.lines() {
        let line = raw_line.trim();
        if in_multiline_echo {
            if line.contains('"') && !has_unclosed_echo_quote(line) {
                in_multiline_echo = false;
            }
            continue;
        }
        if line.is_empty() {
            continue;
        }
        if let Some((part_name, color)) = parse_part_echo_line(line) {
            in_multiline_error = false;
            if seen_parts.insert(part_name.clone()) {
                parts_discovered.push(part_name.clone());
            }
            if let Some(rgb) = color {
                part_colors.entry(part_name).or_insert(rgb);
            }
            continue;
        }
        // Skip user ECHO: lines (including multi-line echo strings) before matching diagnostics
        if line.starts_with("ECHO:") {
            in_multiline_error = false;
            if has_unclosed_echo_quote(line) {
                in_multiline_echo = true;
            }
            continue;
        }

        let cleaned = scrub_wrapper_paths(line, temp_dir, user_path, is_inline);

        if cleaned.starts_with("ERROR:") || cleaned.contains("ERROR: Assertion") {
            in_multiline_error = has_odd_unescaped_quotes(&cleaned);
            errors.push(cleaned);
        } else if cleaned.starts_with("WARNING:") {
            in_multiline_error = false;
            warnings.push(cleaned);
        } else if cleaned.starts_with("TRACE:") {
            in_multiline_error = false;
            let is_internal_frame = cleaned.contains("in file <prelude>");
            if !is_internal_frame
                && (!errors.is_empty() || warnings.iter().any(|w| is_fatal_openscad_warning(w)))
                && traces.len() < MAX_TRACE_LINES
            {
                traces.push(cleaned);
            }
        } else if in_multiline_error {
            if let Some(last_err) = errors.last_mut() {
                if last_err.len() < 240 {
                    if !last_err.ends_with('"') && !last_err.ends_with(' ') {
                        last_err.push(' ');
                    }
                    let remaining = 240usize.saturating_sub(last_err.len());
                    if cleaned.len() <= remaining {
                        last_err.push_str(&cleaned);
                    } else {
                        let mut end = remaining;
                        while end > 0 && !cleaned.is_char_boundary(end) {
                            end -= 1;
                        }
                        last_err.push_str(&cleaned[..end]);
                        last_err.push_str("...");
                    }
                }
            }
            if has_odd_unescaped_quotes(&cleaned) {
                in_multiline_error = false;
            }
        }
    }

    ParsedStderr {
        errors,
        warnings,
        traces,
        parts_discovered,
        part_colors,
    }
}

fn parse_part_color(raw: &str) -> Option<[u8; 3]> {
    let s = raw.trim();
    if s == "undef" || s.is_empty() {
        return None;
    }
    if let Some(hex) = s.strip_prefix('"').and_then(|x| x.strip_suffix('"')) {
        let h = hex.trim().strip_prefix('#')?;
        if h.len() == 6 {
            let r = u8::from_str_radix(&h[0..2], 16).ok()?;
            let g = u8::from_str_radix(&h[2..4], 16).ok()?;
            let b = u8::from_str_radix(&h[4..6], 16).ok()?;
            return Some([r, g, b]);
        } else if h.len() == 3 {
            let r = u8::from_str_radix(&h[0..1], 16).ok()? * 17;
            let g = u8::from_str_radix(&h[1..2], 16).ok()? * 17;
            let b = u8::from_str_radix(&h[2..3], 16).ok()? * 17;
            return Some([r, g, b]);
        }
        return None;
    }
    if let Some(inner) = s.strip_prefix('[').and_then(|x| x.strip_suffix(']')) {
        let parts: Vec<&str> = inner.split(',').collect();
        if parts.len() < 3 || parts.len() > 4 {
            return None;
        }
        let mut nums = Vec::with_capacity(parts.len());
        for p in parts {
            let v = p.trim().parse::<f64>().ok()?;
            if !v.is_finite() {
                return None;
            }
            nums.push(v);
        }
        let to_u8 = |v: f64| -> u8 { (v.clamp(0.0, 1.0) * 255.0).round() as u8 };
        return Some([to_u8(nums[0]), to_u8(nums[1]), to_u8(nums[2])]);
    }
    None
}

fn parse_part_echo_line(line: &str) -> Option<(String, Option<[u8; 3]>)> {
    let rest = line.strip_prefix("ECHO:")?.trim();
    let after_tag = rest.strip_prefix("\"SCAD_MCP_PART\"")?;
    let after_comma = after_tag.trim_start().strip_prefix(',')?.trim();

    // OpenSCAD `echo()` prints raw unescaped `"` and `\` inside quoted strings, so strip
    // the trailing optional `, <color>` argument from the right before unwrapping `"<name>"`.
    let (name_raw, color) = if let Some(prefix) = after_comma.strip_suffix(", undef") {
        (prefix.trim_end(), None)
    } else if after_comma.ends_with(']') {
        if let Some(pos) = after_comma.rfind(", [") {
            let cand_color = &after_comma[pos + 2..];
            if let Some(rgb) = parse_part_color(cand_color) {
                (after_comma[..pos].trim_end(), Some(rgb))
            } else {
                (after_comma, None)
            }
        } else {
            (after_comma, None)
        }
    } else if after_comma.ends_with('"') {
        if let Some(pos) = after_comma.rfind(", \"#") {
            let cand_color = &after_comma[pos + 2..];
            if let Some(rgb) = parse_part_color(cand_color) {
                (after_comma[..pos].trim_end(), Some(rgb))
            } else {
                (after_comma, None)
            }
        } else {
            (after_comma, None)
        }
    } else {
        (after_comma, None)
    };

    let name = name_raw.strip_prefix('"')?.strip_suffix('"')?;
    if name.is_empty() {
        return None;
    }
    Some((name.to_string(), color))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_part_echoes_and_strict_errors() {
        let stderr = r##"
ECHO: "SCAD_MCP_PART", "base"
ECHO: "SCAD_MCP_PART", "lid", undef
ECHO: "SCAD_MCP_PART", "inlay", "#d94e3b"
ECHO: "SCAD_MCP_PART", "accent", [0.85, 0.3, 0.2]
ECHO: "SCAD_MCP_PART", "lid"
ECHO: "SCAD_MCP_PART", "base"
WARNING: Ignoring unknown variable 'foo' in file /tmp/test/model.scad, line 3
ERROR: Assertion '(x > 0)' failed in file /tmp/test/model.scad, line 12
"##;
        let parsed = parse_openscad_stderr(stderr, Path::new("/tmp/test"), true);
        assert_eq!(
            parsed.parts_discovered,
            vec![
                "base".to_string(),
                "lid".to_string(),
                "inlay".to_string(),
                "accent".to_string()
            ]
        );
        assert_eq!(parsed.part_colors.get("lid"), None);
        assert_eq!(parsed.part_colors.get("inlay"), Some(&[0xd9, 0x4e, 0x3b]));
        assert_eq!(parsed.part_colors.get("accent"), Some(&[217, 77, 51]));
        assert_eq!(parsed.warnings.len(), 1);
        assert!(parsed.warnings[0].contains("<inline>, line 3"));
        assert_eq!(parsed.errors.len(), 1);
        assert!(parsed.errors[0].contains("Assertion"));
        assert!(parsed.errors[0].contains("<inline>, line 12"));
    }

    #[test]
    fn stderr_skips_echo_preserves_trace_and_scrubs_relative_paths() {
        let stderr = "\
ECHO: \"ERROR: Assertion spoofed!\"
ERROR: Assertion '(x > 0)' failed: \"bad x\" in file model.scad, line 1
TRACE: called by 'assert' in file model.scad, line 1
TRACE: call of 'outer()' in file ../scad_mcp_test_dir/driver.scad, line 3
";
        let parsed = parse_openscad_stderr(stderr, Path::new("/tmp/scad_mcp_test_dir"), true);
        assert_eq!(parsed.errors.len(), 1);
        assert!(parsed.errors[0].contains("Assertion"));
        assert!(parsed.errors[0].contains("<inline>"));
        assert_eq!(parsed.traces.len(), 2);
        assert!(parsed.traces[0].contains("<inline>"));
        assert!(parsed.traces[1].contains("<driver>"));

        // Multi-line BOSL2-style assertion message (with escaped quote) is joined onto one line
        // and <prelude> frames are filtered
        let multi = "\
ERROR: Assertion '(is_undef(rounding) || is_undef(chamfer))' failed: \"
Cannot specify both \\\"rounding\\\" and chamfer\" in file shapes3d.scad, line 896
TRACE: called by 'cuboid' in file model.scad, line 10
TRACE: called by 'children' in file scad_mcp_prelude.scad, line 3
TRACE: call of 'part(name = \"base\")' in file scad_mcp_part_override.scad, line 1
";
        let parsed_multi = parse_openscad_stderr(multi, Path::new("/tmp/scad_mcp_test_dir"), true);
        assert_eq!(parsed_multi.errors.len(), 1);
        assert!(
            parsed_multi.errors[0].contains("Cannot specify both \\\"rounding\\\" and chamfer"),
            "multiline assertion truncated: {}",
            parsed_multi.errors[0]
        );
        assert_eq!(parsed_multi.traces.len(), 1);
        assert!(parsed_multi.traces[0].contains("<inline>, line 10"));
    }

    #[test]
    fn temp_dirs_are_unique_and_cleaned_up() {
        let p1;
        let p2;
        {
            let d1 = TempDir::new("scad_mcp_uniq").unwrap();
            let d2 = TempDir::new("scad_mcp_uniq").unwrap();
            p1 = d1.path().to_path_buf();
            p2 = d2.path().to_path_buf();
            assert_ne!(p1, p2);
            assert!(p1.is_dir());
            assert!(p2.is_dir());
        }
        assert!(!p1.exists());
        assert!(!p2.exists());
    }

    #[test]
    fn classifies_fatal_warnings_and_scrubs_temp_relative_file_paths() {
        for fatal in [
            "WARNING: Ignoring unknown variable \"widht\" in file foo.scad, line 2",
            "WARNING: Ignoring unknown module 'bar' in file foo.scad, line 2",
            "WARNING: Ignoring unknown function 'baz' in file foo.scad, line 2",
            "WARNING: Can't find include file 'missing.scad'. in file foo.scad, line 1",
            "WARNING: Can't open include file 'missing.scad'. in file foo.scad, line 1",
            "WARNING: Can't open library 'missing.scad'. in file foo.scad, line 1",
            "WARNING: Can't open import file 'missing.stl', import() at line 1",
            "WARNING: undefined operation (number + string) in file foo.scad, line 3",
            "WARNING: Unable to convert cube(size=[undef, 10, 10]) parameter in file foo.scad, line 2",
        ] {
            assert!(is_fatal_openscad_warning(fatal), "expected fatal: {fatal}");
        }
        assert!(!is_fatal_openscad_warning(
            "WARNING: ViewAll requested on empty scene"
        ));

        let temp_dir = Path::new("/tmp/scad_mcp_1234_abc");
        let user_path = Path::new("/var/home/alice/cad/enclosure.scad");
        let stderr = "\
WARNING: Ignoring unknown variable \"widht\" in file ../../var/home/alice/cad/enclosure.scad, line 7
WARNING: Ignoring unknown module 'helper' in file ../../var/home/alice/cad/helper.scad, line 2
";
        let parsed = parse_openscad_stderr_with_user(stderr, temp_dir, Some(user_path), false);
        assert_eq!(parsed.warnings.len(), 2);
        assert!(
            parsed.warnings[0].contains("/var/home/alice/cad/enclosure.scad"),
            "{}",
            parsed.warnings[0]
        );
        assert!(
            !parsed.warnings[0].contains("../../"),
            "{}",
            parsed.warnings[0]
        );
        assert!(
            parsed.warnings[1].contains("/var/home/alice/cad/helper.scad"),
            "{}",
            parsed.warnings[1]
        );
    }

    #[cfg(unix)]
    #[test]
    fn timeout_kills_entire_process_group() {
        let tmp = TempDir::new("scad_mcp_pgid_kill").unwrap();
        let pid_file = tmp.path().join("grandchild.pid");
        let wrapper = tmp.path().join("wrapper.sh");
        std::fs::write(
            &wrapper,
            format!(
                "#!/bin/sh\nsleep 30 &\necho $! > \"{}\"\nwait\n",
                pid_file.display()
            ),
        )
        .unwrap();
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&wrapper, std::fs::Permissions::from_mode(0o755)).unwrap();

        let caps = OpenScadCaps {
            bin: wrapper.to_string_lossy().into_owned(),
            has_backend: false,
            has_export_format: false,
            has_animate: false,
        };
        let driver = tmp.path().join("driver.scad");
        let out_stl = tmp.path().join("out.stl");
        std::fs::write(&driver, "cube(10);\n").unwrap();

        let no_params = BTreeMap::new();
        let inv = run_openscad_once(
            &caps,
            &driver,
            &out_stl,
            &no_params,
            None,
            None,
            Duration::from_millis(300),
            tmp.path(),
            &driver,
            true,
        )
        .expect("run wrapper");
        assert!(inv.timed_out);

        std::thread::sleep(Duration::from_millis(100));
        let gc_pid: i32 = std::fs::read_to_string(&pid_file)
            .expect("grandchild pid file")
            .trim()
            .parse()
            .expect("valid pid");
        extern "C" {
            fn kill(pid: i32, sig: i32) -> i32;
        }
        let alive = unsafe { kill(gc_pid, 0) } == 0;
        if alive {
            unsafe {
                kill(gc_pid, 9);
            }
        }
        assert!(!alive, "grandchild pid {gc_pid} survived timeout kill");
    }

    #[cfg(unix)]
    #[test]
    fn timeout_sends_sigterm_before_sigkill_for_forwarding_wrappers() {
        let tmp = TempDir::new("scad_mcp_sigterm_grace").unwrap();
        let marker = tmp.path().join("got_sigterm");
        let wrapper = tmp.path().join("term_wrapper.sh");
        std::fs::write(
            &wrapper,
            format!(
                "#!/bin/sh\ntrap 'echo term > \"{}\"; exit 0' TERM\nwhile true; do sleep 0.05; done\n",
                marker.display()
            ),
        )
        .unwrap();
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&wrapper, std::fs::Permissions::from_mode(0o755)).unwrap();

        let caps = OpenScadCaps {
            bin: wrapper.to_string_lossy().into_owned(),
            has_backend: false,
            has_export_format: false,
            has_animate: false,
        };
        let driver = tmp.path().join("driver.scad");
        let out_stl = tmp.path().join("out.stl");
        std::fs::write(&driver, "cube(10);\n").unwrap();

        let no_params = BTreeMap::new();
        let inv = run_openscad_once(
            &caps,
            &driver,
            &out_stl,
            &no_params,
            None,
            None,
            Duration::from_millis(250),
            tmp.path(),
            &driver,
            true,
        )
        .expect("run term wrapper");
        assert!(inv.timed_out);
        assert!(
            marker.is_file(),
            "wrapper should receive SIGTERM before SIGKILL so container wrappers can forward signals"
        );
    }

    #[test]
    fn animate_multipart_compile_matches_parts() {
        let Ok(caps) = detect_capabilities() else {
            return;
        };
        if !caps.has_animate {
            return;
        }
        let code = r#"
$fn = 32;
part("base") cube([20, 20, 5]);
part("lid") translate([0, 0, 5.2]) cube([20, 20, 3]);
part("pin") translate([30, 0, 0]) cylinder(d=4, h=10);
"#;
        let temp = TempDir::new("scad_mcp_anim_test").unwrap();
        let input = SourceInput::Code(code.to_string());
        let opts = CompileOptions::default();
        let driver = prepare_driver_with_options(&input, temp.path(), &opts).unwrap();
        let part_names = vec!["base".to_string(), "lid".to_string(), "pin".to_string()];
        let mut parts_out = Vec::new();
        let mut untagged_out = false;
        let mut warnings = Vec::new();
        let mut traces = Vec::new();
        let anim_used = try_compile_parts_animate(
            &caps,
            &driver,
            &part_names,
            Some("__SCAD_MCP_NONE__"),
            &opts.params,
            Duration::from_secs(10),
            temp.path(),
            &mut parts_out,
            &mut untagged_out,
            &mut warnings,
            &mut traces,
        );
        assert!(
            anim_used,
            "expected --animate fast path to succeed: warnings={warnings:?}"
        );
        assert!(!untagged_out);
        assert_eq!(parts_out.len(), 3);
        assert_eq!(parts_out[0].0, "base");
        assert_eq!(parts_out[1].0, "lid");
        assert_eq!(parts_out[2].0, "pin");
        assert!(parts_out.iter().all(|(_, m)| m.topology.watertight));
        assert!(warnings.is_empty(), "unexpected warnings: {warnings:?}");
    }

    #[test]
    fn parses_quoted_backslash_parts_multiline_echo_and_overflow_errors() {
        // C4: Raw unescaped `"` and `\` in OpenSCAD echo output must round-trip intact
        let stderr_special = "\
ECHO: \"SCAD_MCP_PART\", \"a\"b\", undef
ECHO: \"SCAD_MCP_PART\", \"c\\d\", \"#ff0000\"
ECHO: \"SCAD_MCP_PART\", \"e\"f\", [1, 0, 0]
";
        let parsed = parse_openscad_stderr(stderr_special, Path::new("/tmp/t"), true);
        assert_eq!(
            parsed.parts_discovered,
            vec!["a\"b".to_string(), "c\\d".to_string(), "e\"f".to_string()]
        );
        assert_eq!(parsed.part_colors.get("c\\d"), Some(&[255, 0, 0]));
        assert_eq!(parsed.part_colors.get("e\"f"), Some(&[255, 0, 0]));

        // C2a: Multi-line user echo containing `\nERROR:` must not forge an error,
        // while a real ERROR after a single-line echo with embedded `"` MUST still be detected.
        let stderr_multi = "\
ECHO: \"hello
ERROR: forged by user echo\"
ECHO: \"a\"b\", 1
ERROR: Assertion '(x > 0)' failed
";
        let p_multi = parse_openscad_stderr(stderr_multi, Path::new("/tmp/t"), true);
        assert_eq!(p_multi.errors.len(), 1, "{:?}", p_multi.errors);
        assert!(
            p_multi.errors[0].contains("Assertion"),
            "{:?}",
            p_multi.errors
        );

        // C2b: Overflow diagnostics after `max_bytes` of ECHO flood are still preserved
        let mut flood = vec![b'E'; 256];
        flood.extend_from_slice(b"\nERROR: Assertion 'after flood' failed\n");
        let captured = read_stderr_capped(Some(&flood[..]), 64);
        let text = String::from_utf8_lossy(&captured);
        assert!(
            text.contains("ERROR: Assertion 'after flood' failed"),
            "overflow error lost: {text}"
        );
    }
}
