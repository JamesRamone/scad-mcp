//! scad-mcp — Single-binary Rust MCP server and CLI for OpenSCAD + Manifold.

mod dfm;
mod diff;
mod export;
mod linter;
mod mcp;
mod openscad;
mod render;
mod section;
mod stl;

use std::path::{Path, PathBuf};

use crate::dfm::MoveSpec;
use crate::diff::{cli_cache_path, DiffStore};
use crate::export::{validate_export_path, ExportFormat};
use crate::linter::{
    deduplicate_parts_filter, install_bosl2, parse_cli_define, sync_file_portable_prelude,
    Bosl2InstallStatus, CompileOptions, SourceInput,
};
use crate::mcp::{
    parse_view_mode, render_section_svg_from_outcome, run_stdio_server, spec_text, Engine,
    EvalOptions,
};
use crate::render::CutPlane;
use crate::section::SectionAxis;

const USAGE: &str = "\
scad-mcp — Single-binary Rust MCP server & CLI for OpenSCAD + Manifold

Usage:
  scad-mcp mcp
  scad-mcp spec
  scad-mcp install-bosl2 [--dir <path>] [--force]
  scad-mcp sync <file.scad>
  scad-mcp eval [--strict|--no-strict] [-D key=val]... [--part <name>]... [--view quad|bottom|exploded|xray] [--cut x|y|z=<mm>] [--nozzle <mm>] [--move part:dx,dy,dz[:steps]] [--out <quad.png>] <file.scad>
  scad-mcp section [--offset <mm> | --z <mm>] [--axis z|x|y] [-D key=val]... [--part <name>]... [--out <slice.png|slice.svg>] <file.scad>
  scad-mcp export [--format 3mf|stl] --out <path> [--strict|--no-strict] [-D key=val]... [--part <name>]... <file.scad>
";

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let exit_code = run_cli(&args);
    if exit_code != 0 {
        std::process::exit(exit_code);
    }
}

fn run_cli(args: &[String]) -> i32 {
    let Some(cmd) = args.first().map(String::as_str) else {
        eprint!("{USAGE}");
        return 2;
    };

    match cmd {
        "-h" | "--help" | "help" => {
            print!("{USAGE}");
            0
        }
        "-V" | "--version" => {
            println!("scad-mcp {}", env!("CARGO_PKG_VERSION"));
            0
        }
        "spec" => {
            print!("{}", spec_text());
            0
        }
        "install-bosl2" => cmd_install_bosl2(&args[1..]),
        "sync" => cmd_sync(&args[1..]),
        "mcp" => {
            if let Err(e) = run_stdio_server() {
                eprintln!("scad-mcp mcp error: {e}");
                1
            } else {
                0
            }
        }
        "eval" => cmd_eval(&args[1..]),
        "section" => cmd_section(&args[1..]),
        "export" => cmd_export(&args[1..]),
        other => {
            eprintln!("Unknown subcommand '{other}'.\n\n{USAGE}");
            2
        }
    }
}

fn split_flag(arg: &str) -> (&str, Option<&str>) {
    match arg.split_once('=') {
        Some((k, v)) => (k, Some(v)),
        None => (arg, None),
    }
}

fn next_val<'a>(
    flag: &str,
    inline: Option<&'a str>,
    args: &'a [String],
    idx: &mut usize,
) -> Result<&'a str, String> {
    if let Some(v) = inline {
        return Ok(v);
    }
    *idx += 1;
    args.get(*idx)
        .map(String::as_str)
        .ok_or_else(|| format!("Flag '{flag}' requires a value"))
}

fn parse_bool_flag(flag: &str, inline: Option<&str>, bare_val: bool) -> Result<bool, String> {
    match inline {
        None => Ok(bare_val),
        Some(v) => match v.trim().to_ascii_lowercase().as_str() {
            "true" | "1" | "yes" => Ok(true),
            "false" | "0" | "no" => Ok(false),
            _ => Err(format!(
                "Invalid boolean value '{v}' for '{flag}' (expected true/false)"
            )),
        },
    }
}

fn try_parse_compile_flag(
    args: &[String],
    idx: &mut usize,
    opts: &mut CompileOptions,
    raw_parts: &mut Vec<String>,
) -> Option<Result<(), String>> {
    let arg = &args[*idx];
    if arg == "-D" {
        *idx += 1;
        let Some(raw) = args.get(*idx) else {
            return Some(Err(
                "Flag '-D' requires a <key>=<value> argument".to_string()
            ));
        };
        return Some(parse_cli_define(raw).map(|(k, v)| {
            opts.params.insert(k, v);
        }));
    }
    if let Some(rest) = arg.strip_prefix("-D") {
        return Some(parse_cli_define(rest).map(|(k, v)| {
            opts.params.insert(k, v);
        }));
    }
    let (flag, inline) = split_flag(arg);
    if flag == "--part" {
        return Some(next_val(flag, inline, args, idx).and_then(|v| {
            if v.trim().is_empty() {
                Err("Flag '--part' requires a non-empty part name".to_string())
            } else {
                raw_parts.push(v.to_string());
                Ok(())
            }
        }));
    }
    None
}

fn parse_finite_f64(flag: &str, raw: &str) -> Result<f64, String> {
    let val = raw
        .parse::<f64>()
        .map_err(|_| format!("Invalid number '{raw}' for {flag}"))?;
    if !val.is_finite() {
        return Err(format!("Value for {flag} must be finite, got '{raw}'"));
    }
    Ok(val)
}

fn cmd_install_bosl2(args: &[String]) -> i32 {
    let mut dir: Option<PathBuf> = None;
    let mut force = false;
    let mut after_double_dash = false;

    let mut i = 0;
    while i < args.len() {
        if !after_double_dash && args[i] == "--" {
            after_double_dash = true;
            i += 1;
            continue;
        }
        if after_double_dash {
            eprintln!(
                "Unexpected positional argument '{}' for install-bosl2",
                args[i]
            );
            return 2;
        }
        let (flag, inline) = split_flag(&args[i]);
        match flag {
            "--force" => match parse_bool_flag(flag, inline, true) {
                Ok(v) => force = v,
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "--dir" => match next_val(flag, inline, args, &mut i) {
                Ok(v) => dir = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "-h" | "--help" => {
                println!(
                    "Usage: scad-mcp install-bosl2 [--dir <path>] [--force]\n\n\
                     Installs BelfrySCAD/BOSL2 into the OS-appropriate OpenSCAD libraries directory.\n\
                     If --dir does not end in BOSL2 and does not already contain std.scad, it is treated\n\
                     as an OpenSCAD libraries directory and BOSL2 is installed into <dir>/BOSL2."
                );
                return 0;
            }
            other => {
                eprintln!("Unknown argument '{other}' for install-bosl2");
                return 2;
            }
        }
        i += 1;
    }

    match install_bosl2(dir.as_deref(), force) {
        Ok(Bosl2InstallStatus::AlreadyInstalled(path)) => {
            println!(
                "BOSL2 is already installed at {} (pass --force to reinstall).",
                path.display()
            );
            0
        }
        Ok(Bosl2InstallStatus::Installed(path)) => {
            println!("Installed BOSL2 to {}", path.display());
            0
        }
        Err(e) => {
            eprintln!("Error installing BOSL2: {e}");
            1
        }
    }
}

fn cmd_sync(args: &[String]) -> i32 {
    let mut file: Option<PathBuf> = None;
    let mut after_double_dash = false;

    for arg in args {
        if !after_double_dash && arg == "--" {
            after_double_dash = true;
            continue;
        }
        if after_double_dash {
            if file.is_some() {
                eprintln!("Unexpected extra argument '{arg}' for sync");
                return 2;
            }
            file = Some(PathBuf::from(arg));
            continue;
        }
        match arg.as_str() {
            "-h" | "--help" => {
                println!(
                    "Usage: scad-mcp sync <file.scad>\n\n\
                     Idempotently writes standalone OpenSCAD GUI definitions for used\n\
                     agent_prelude.scad symbols (eps, part, through_hole, pocket) into <file.scad>."
                );
                return 0;
            }
            s if s.starts_with('-') => {
                eprintln!("Unknown flag '{s}' for sync");
                return 2;
            }
            path => {
                if file.is_some() {
                    eprintln!("Unexpected extra argument '{path}' for sync");
                    return 2;
                }
                file = Some(PathBuf::from(path));
            }
        }
    }

    let Some(file_path) = file else {
        eprintln!("Error: missing <file.scad>\nUsage: scad-mcp sync <file.scad>");
        return 2;
    };

    match sync_file_portable_prelude(&file_path) {
        Ok((canon, true)) => {
            println!("SYNC: OK | path={} | status=updated", canon.display());
            0
        }
        Ok((canon, false)) => {
            println!("SYNC: OK | path={} | status=up_to_date", canon.display());
            0
        }
        Err(e) => {
            eprintln!("Error: {e}");
            1
        }
    }
}

fn cmd_eval(args: &[String]) -> i32 {
    cmd_eval_with_cache(args, &cli_cache_path())
}

fn parse_cli_move(raw: &str) -> Result<MoveSpec, String> {
    let parts: Vec<&str> = raw.split(':').collect();
    if parts.len() != 2 && parts.len() != 3 {
        return Err(format!(
            "Invalid --move '{raw}': expected part:dx,dy,dz[:steps]"
        ));
    }
    let part = parts[0].trim();
    if part.is_empty() {
        return Err("Invalid --move: part name must not be empty".to_string());
    }
    let coords: Vec<f64> = parts[1]
        .split(',')
        .map(|s| {
            s.trim()
                .parse::<f64>()
                .map_err(|_| format!("Invalid coordinate '{s}' in --move '{raw}'"))
        })
        .collect::<Result<Vec<_>, _>>()?;
    if coords.len() != 3 || coords.iter().any(|v| !v.is_finite()) {
        return Err(format!(
            "Invalid --move '{raw}': expected 3 finite numbers dx,dy,dz"
        ));
    }
    let steps = if parts.len() == 3 {
        let s: usize = parts[2]
            .trim()
            .parse()
            .map_err(|_| format!("Invalid steps '{}' in --move '{raw}'", parts[2]))?;
        if !(1..=32).contains(&s) {
            return Err("Invalid --move steps: must be 1..=32".to_string());
        }
        s
    } else {
        1
    };
    Ok(MoveSpec {
        part: part.to_string(),
        translate: [coords[0], coords[1], coords[2]],
        rotate_deg: [0.0, 0.0, 0.0],
        origin: None,
        steps,
    })
}

fn parse_cli_cut(raw: &str) -> Result<CutPlane, String> {
    let (ax_s, off_s) = raw
        .split_once('=')
        .ok_or_else(|| format!("Invalid --cut '{raw}': expected x|y|z=<offset>"))?;
    let axis = match ax_s.trim() {
        "x" => 0,
        "y" => 1,
        "z" => 2,
        other => return Err(format!("Invalid --cut axis '{other}': expected x, y, or z")),
    };
    let offset: f64 = off_s
        .trim()
        .parse()
        .map_err(|_| format!("Invalid --cut offset '{off_s}'"))?;
    if !offset.is_finite() {
        return Err("Invalid --cut offset: must be finite".to_string());
    }
    Ok(CutPlane { axis, offset })
}

fn cmd_eval_with_cache(args: &[String], cache_path: &Path) -> i32 {
    let mut strict = true;
    let mut out_png: Option<PathBuf> = None;
    let mut file: Option<PathBuf> = None;
    let mut opts = CompileOptions::default();
    let mut eval_opts = EvalOptions::default();
    let mut raw_parts = Vec::new();
    let mut after_double_dash = false;

    let mut i = 0;
    while i < args.len() {
        if !after_double_dash && args[i] == "--" {
            after_double_dash = true;
            i += 1;
            continue;
        }
        if after_double_dash {
            if file.is_some() {
                eprintln!("Unexpected extra argument '{}'", args[i]);
                return 2;
            }
            file = Some(PathBuf::from(&args[i]));
            i += 1;
            continue;
        }
        if let Some(res) = try_parse_compile_flag(args, &mut i, &mut opts, &mut raw_parts) {
            if let Err(e) = res {
                eprintln!("Error: {e}");
                return 2;
            }
            i += 1;
            continue;
        }
        let (flag, inline) = split_flag(&args[i]);
        match flag {
            "--strict" => match parse_bool_flag(flag, inline, true) {
                Ok(v) => strict = v,
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "--no-strict" => {
                if inline.is_some() {
                    eprintln!("Error: Flag '--no-strict' does not take a value");
                    return 2;
                }
                strict = false;
            }
            "--view" => match next_val(flag, inline, args, &mut i).and_then(parse_view_mode) {
                Ok(v) => eval_opts.view = v,
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "--cut" => match next_val(flag, inline, args, &mut i).and_then(parse_cli_cut) {
                Ok(c) => eval_opts.cut = Some(c),
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "--nozzle" => match next_val(flag, inline, args, &mut i).and_then(|s| {
                let n: f64 = s.parse().map_err(|_| format!("Invalid --nozzle '{s}'"))?;
                if !n.is_finite() || n <= 0.0 {
                    return Err("Invalid --nozzle: must be > 0".to_string());
                }
                Ok(n)
            }) {
                Ok(n) => eval_opts.nozzle = n,
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "--move" => match next_val(flag, inline, args, &mut i).and_then(parse_cli_move) {
                Ok(m) => eval_opts.move_spec = Some(m),
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "--out" => match next_val(flag, inline, args, &mut i) {
                Ok(v) => out_png = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "-h" | "--help" => {
                println!(
                    "Usage: scad-mcp eval [--strict|--no-strict] [-D key=val]... [--part <name>]... [--view quad|bottom|exploded|xray] [--cut x|y|z=<mm>] [--nozzle <mm>] [--move part:dx,dy,dz[:steps]] [--out <quad.png>] <file.scad>"
                );
                return 0;
            }
            s if s.starts_with('-') => {
                eprintln!("Unknown flag '{s}' for eval");
                return 2;
            }
            path => {
                if file.is_some() {
                    eprintln!("Unexpected extra argument '{path}'");
                    return 2;
                }
                file = Some(PathBuf::from(path));
            }
        }
        i += 1;
    }

    match deduplicate_parts_filter(raw_parts) {
        Ok(p) => opts.parts = p,
        Err(e) => {
            eprintln!("Error: {e}");
            return 2;
        }
    }

    if let Some(ref dest) = out_png {
        if let Err(e) = validate_export_path(dest) {
            eprintln!("Error: {e}");
            return 2;
        }
    }

    let Some(file_path) = file else {
        eprintln!("Error: missing <file.scad>\nUsage: scad-mcp eval [--strict] [--out <quad.png>] <file.scad>");
        return 2;
    };

    let mut engine = Engine::with_diff_store(DiffStore::load_from_file(cache_path));
    let outcome = engine.eval_with_all_options(
        &SourceInput::File(file_path),
        &opts,
        &eval_opts,
        strict,
        out_png.is_some(),
    );
    println!("{}", outcome.text);

    if let (Some(dest), Some(png_bytes)) = (out_png, outcome.png) {
        if let Err(e) = write_file_with_dirs(&dest, &png_bytes) {
            eprintln!("Error writing PNG '{}': {e}", dest.display());
            return 1;
        }
    }

    if outcome.ok {
        engine.diffs.save_to_file(cache_path);
        0
    } else {
        1
    }
}

fn cmd_section(args: &[String]) -> i32 {
    let mut axis = SectionAxis::Z;
    let mut offset: Option<f64> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut file: Option<PathBuf> = None;
    let mut opts = CompileOptions::default();
    let mut raw_parts = Vec::new();
    let mut after_double_dash = false;

    let mut i = 0;
    while i < args.len() {
        if !after_double_dash && args[i] == "--" {
            after_double_dash = true;
            i += 1;
            continue;
        }
        if after_double_dash {
            if file.is_some() {
                eprintln!("Unexpected extra argument '{}'", args[i]);
                return 2;
            }
            file = Some(PathBuf::from(&args[i]));
            i += 1;
            continue;
        }
        if let Some(res) = try_parse_compile_flag(args, &mut i, &mut opts, &mut raw_parts) {
            if let Err(e) = res {
                eprintln!("Error: {e}");
                return 2;
            }
            i += 1;
            continue;
        }
        let (flag, inline) = split_flag(&args[i]);
        match flag {
            "--offset" => {
                match next_val(flag, inline, args, &mut i).and_then(|v| parse_finite_f64(flag, v)) {
                    Ok(v) => offset = Some(v),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return 2;
                    }
                }
            }
            "--z" => {
                match next_val(flag, inline, args, &mut i).and_then(|v| parse_finite_f64(flag, v)) {
                    Ok(v) => {
                        axis = SectionAxis::Z;
                        offset = Some(v);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return 2;
                    }
                }
            }
            "--axis" => match next_val(flag, inline, args, &mut i).and_then(SectionAxis::parse) {
                Ok(a) => axis = a,
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "--out" => match next_val(flag, inline, args, &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "-h" | "--help" => {
                println!(
                    "Usage: scad-mcp section --offset <mm> [--z <mm>] [--axis z|x|y] [-D key=val]... [--part <name>]... [--out slice.png|slice.svg] <file.scad>"
                );
                return 0;
            }
            s if s.starts_with('-') => {
                eprintln!("Unknown flag '{s}' for section");
                return 2;
            }
            path => {
                if file.is_some() {
                    eprintln!("Unexpected extra argument '{path}'");
                    return 2;
                }
                file = Some(PathBuf::from(path));
            }
        }
        i += 1;
    }

    match deduplicate_parts_filter(raw_parts) {
        Ok(p) => opts.parts = p,
        Err(e) => {
            eprintln!("Error: {e}");
            return 2;
        }
    }

    if let Some(ref dest) = out_path {
        if let Err(e) = validate_export_path(dest) {
            eprintln!("Error: {e}");
            return 2;
        }
    }

    let Some(off) = offset else {
        eprintln!("Error: --offset <mm> (or --z <mm>) is required for section");
        return 2;
    };
    let Some(file_path) = file else {
        eprintln!("Error: missing <file.scad> for section");
        return 2;
    };

    let want_svg = out_path
        .as_ref()
        .and_then(|p| p.extension())
        .and_then(|e| e.to_str())
        .map(|e| e.eq_ignore_ascii_case("svg"))
        .unwrap_or(false);
    let want_png = out_path.is_some() && !want_svg;

    let mut engine = Engine::new();
    let outcome =
        engine.section_with_options(&SourceInput::File(file_path), &opts, axis, off, want_png);
    println!("{}", outcome.text);

    if !outcome.ok {
        return 1;
    }

    if let Some(dest) = out_path {
        if want_svg {
            if let Some(svg) = render_section_svg_from_outcome(&outcome) {
                if let Err(e) = write_file_with_dirs(&dest, svg.as_bytes()) {
                    eprintln!("Error writing SVG '{}': {e}", dest.display());
                    return 1;
                }
            }
        } else if let Some(png_bytes) = outcome.png {
            if let Err(e) = write_file_with_dirs(&dest, &png_bytes) {
                eprintln!("Error writing PNG '{}': {e}", dest.display());
                return 1;
            }
        }
    }

    0
}

fn cmd_export(args: &[String]) -> i32 {
    let mut format = ExportFormat::ThreeMf;
    let mut out_path: Option<PathBuf> = None;
    let mut strict = true;
    let mut file: Option<PathBuf> = None;
    let mut opts = CompileOptions::default();
    let mut raw_parts = Vec::new();
    let mut after_double_dash = false;

    let mut i = 0;
    while i < args.len() {
        if !after_double_dash && args[i] == "--" {
            after_double_dash = true;
            i += 1;
            continue;
        }
        if after_double_dash {
            if file.is_some() {
                eprintln!("Unexpected extra argument '{}'", args[i]);
                return 2;
            }
            file = Some(PathBuf::from(&args[i]));
            i += 1;
            continue;
        }
        if let Some(res) = try_parse_compile_flag(args, &mut i, &mut opts, &mut raw_parts) {
            if let Err(e) = res {
                eprintln!("Error: {e}");
                return 2;
            }
            i += 1;
            continue;
        }
        let (flag, inline) = split_flag(&args[i]);
        match flag {
            "--format" => {
                match next_val(flag, inline, args, &mut i).and_then(ExportFormat::parse) {
                    Ok(f) => format = f,
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return 2;
                    }
                }
            }
            "--out" => match next_val(flag, inline, args, &mut i) {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "--strict" => match parse_bool_flag(flag, inline, true) {
                Ok(v) => strict = v,
                Err(e) => {
                    eprintln!("Error: {e}");
                    return 2;
                }
            },
            "--no-strict" => {
                if inline.is_some() {
                    eprintln!("Error: Flag '--no-strict' does not take a value");
                    return 2;
                }
                strict = false;
            }
            "-h" | "--help" => {
                println!(
                    "Usage: scad-mcp export --format 3mf|stl --out <path> [--strict|--no-strict] [-D key=val]... [--part <name>]... <file.scad>"
                );
                return 0;
            }
            s if s.starts_with('-') => {
                eprintln!("Unknown flag '{s}' for export");
                return 2;
            }
            path => {
                if file.is_some() {
                    eprintln!("Unexpected extra argument '{path}'");
                    return 2;
                }
                file = Some(PathBuf::from(path));
            }
        }
        i += 1;
    }

    match deduplicate_parts_filter(raw_parts) {
        Ok(p) => opts.parts = p,
        Err(e) => {
            eprintln!("Error: {e}");
            return 2;
        }
    }

    let Some(dest) = out_path else {
        eprintln!("Error: --out <path> is required for export");
        return 2;
    };
    let Some(file_path) = file else {
        eprintln!("Error: missing <file.scad> for export");
        return 2;
    };

    let mut engine = Engine::new();
    let outcome =
        engine.export_with_options(&SourceInput::File(file_path), &opts, &dest, format, strict);
    println!("{}", outcome.text);
    if outcome.ok {
        0
    } else {
        1
    }
}

fn write_file_with_dirs(path: &Path, bytes: &[u8]) -> Result<(), String> {
    validate_export_path(path)?;
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
        }
    }
    std::fs::write(path, bytes).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::linter::AGENT_PRELUDE;
    use crate::openscad::TempDir;

    #[test]
    fn prelude_is_embedded() {
        assert!(AGENT_PRELUDE.contains("through_hole"));
        assert!(AGENT_PRELUDE.contains("SCAD_MCP_PART"));
    }

    const BOSL2_MULTIPART_FIXTURE: &str = r#"
include <BOSL2/std.scad>

base_h = 12;
gap = 0.2;
lid_h = 4;

part("base") {
    diff()
        cuboid([40, 30, base_h], rounding=2, edges="Z", anchor=BOTTOM)
            tag("remove") position(BOTTOM) up(2) cuboid([34, 24, base_h], anchor=BOTTOM);
}

part("lid") {
    up(base_h + gap)
        cuboid([40, 30, lid_h], rounding=2, edges="Z", anchor=BOTTOM);
}
"#;

    #[test]
    fn e2e_bosl2_multipart_eval_section_and_3mf_export() {
        let tmp = TempDir::new("scad_mcp_e2e").unwrap();
        let scad_file = tmp.path().join("enclosure.scad");
        std::fs::write(&scad_file, BOSL2_MULTIPART_FIXTURE).unwrap();

        let mut engine = Engine::new();
        let input = SourceInput::File(scad_file.clone());

        // 1. Multi-part BOSL2 eval: WT=ok NM=0, clearance=0.20 mm, valid 1024x768 4-view PNG
        let eval_res = engine.eval(&input, true, true);
        assert!(eval_res.ok, "eval failed:\n{}", eval_res.text);
        assert!(eval_res.text.contains("STATUS: OK"), "{}", eval_res.text);
        assert!(eval_res.text.contains("WT=ok NM=0"), "{}", eval_res.text);
        assert!(eval_res.text.contains("parts=2"), "{}", eval_res.text);
        assert!(
            eval_res
                .text
                .contains("base <-> lid: clearance=0.20 mm (collision=0)"),
            "unexpected clearance line:\n{}",
            eval_res.text
        );

        let png = eval_res.png.expect("expected 4-view quad PNG");
        let decoder = png::Decoder::new(&png[..]);
        let reader = decoder.read_info().expect("valid PNG header");
        assert_eq!(reader.info().width, 1024);
        assert_eq!(reader.info().height, 768);

        // 2. Section on BOSL2 fixture (should hit mesh cache and produce valid PNG & SVG)
        let sec_res = engine.section(&input, SectionAxis::Z, 6.0, true);
        assert!(sec_res.ok, "section failed:\n{}", sec_res.text);
        assert!(!sec_res.text.contains("EMPTY_SLICE"), "{}", sec_res.text);
        let sec_png = sec_res.png.as_ref().expect("section PNG");
        assert_eq!(&sec_png[..8], b"\x89PNG\r\n\x1a\n");
        let svg = render_section_svg_from_outcome(&sec_res).expect("section SVG");
        assert!(svg.contains("<svg") && svg.contains("fill-rule=\"evenodd\""));
        // Hollow base wall at Z=6 should have 1 outer contour and 1 internal hole
        let slice_data = sec_res.result.as_ref().unwrap();
        assert_eq!(slice_data.total_outer, 1);
        assert_eq!(slice_data.total_holes, 1);

        // 3. Named multi-part .3mf export
        let out_3mf = tmp.path().join("enclosure.3mf");
        let exp_res = engine.export(&input, &out_3mf, ExportFormat::ThreeMf, true);
        assert!(exp_res.ok, "3mf export failed:\n{}", exp_res.text);
        assert!(exp_res.text.contains("EXPORT: OK"), "{}", exp_res.text);
        let zip_bytes = std::fs::read(&out_3mf).expect("read exported 3mf");
        assert_eq!(&zip_bytes[0..4], b"PK\x03\x04");
        let zip_text = String::from_utf8_lossy(&zip_bytes);
        assert!(zip_text.contains("unit=\"millimeter\""));
        assert!(zip_text.contains("name=\"base\""));
        assert!(zip_text.contains("name=\"lid\""));

        // 4. Binary .stl export also succeeds and parses cleanly
        let out_stl = tmp.path().join("enclosure.stl");
        let stl_res = engine.export(&input, &out_stl, ExportFormat::Stl, true);
        assert!(stl_res.ok, "stl export failed:\n{}", stl_res.text);
        let parsed_stl = stl::parse_binary_stl_file(&out_stl).expect("parse exported binary stl");
        assert!(parsed_stl.topology.watertight);
    }

    #[test]
    fn e2e_trailing_assert_false_fails_strict_despite_exit_zero() {
        let code = r#"
cube([10, 10, 10]);
assert(false, "parametric invariant violated");
"#;
        let mut engine = Engine::new();
        let res = engine.eval(&SourceInput::Code(code.to_string()), true, false);
        assert!(
            !res.ok,
            "trailing assert(false) must fail strict eval even if OpenSCAD exits 0:\n{}",
            res.text
        );
        assert!(res.text.contains("STATUS: FAIL"), "{}", res.text);
        assert!(
            res.text.contains("parametric invariant violated") || res.text.contains("Assertion"),
            "{}",
            res.text
        );
    }

    #[test]
    fn e2e_mcp_eval_diff_cached_section_and_prelude_helpers() {
        let tmp = TempDir::new("scad_mcp_e2e_mcp").unwrap();
        let out_3mf = tmp.path().join("plate.3mf");
        let mut engine = Engine::new();

        // First inline eval using prelude helpers `through_hole` and `pocket`
        let v1 = r#"
difference() {
    cube([30, 20, 10]);
    through_hole(d=5, h=10, at=[8, 10, 0]);
    pocket([10, 10, 4], at=[20, 10, 6]);
}
"#;
        let req1 = serde_json::json!({
            "jsonrpc": "2.0",
            "id": 10,
            "method": "tools/call",
            "params": {
                "name": "eval",
                "arguments": { "code": v1, "strict": true, "render": true }
            }
        });
        let resp1 = mcp::handle_jsonrpc_line(&mut engine, &req1.to_string()).unwrap();
        assert_eq!(resp1["result"]["isError"], false, "{resp1}");
        let text1 = resp1["result"]["content"][0]["text"].as_str().unwrap();
        assert!(text1.contains("WT=ok NM=0"), "{text1}");
        assert_eq!(resp1["result"]["content"][1]["type"], "image");
        assert_eq!(resp1["result"]["content"][1]["mimeType"], "image/png");

        // Second inline eval (slightly taller) -> reports Δvol and Δbbox
        let v2 = r#"
difference() {
    cube([30, 20, 12]);
    through_hole(d=5, h=12, at=[8, 10, 0]);
    pocket([10, 10, 4], at=[20, 10, 8]);
}
"#;
        let req2 = serde_json::json!({
            "jsonrpc": "2.0",
            "id": 11,
            "method": "tools/call",
            "params": {
                "name": "eval",
                "arguments": { "code": v2, "strict": true, "render": false }
            }
        });
        let resp2 = mcp::handle_jsonrpc_line(&mut engine, &req2.to_string()).unwrap();
        assert_eq!(resp2["result"]["isError"], false, "{resp2}");
        let text2 = resp2["result"]["content"][0]["text"].as_str().unwrap();
        assert!(text2.contains("Δvol=+"), "{text2}");
        assert!(text2.contains("Δbbox="), "{text2}");

        // Follow-up section on same code hits mesh cache and returns PNG image
        let req_sec = serde_json::json!({
            "jsonrpc": "2.0",
            "id": 12,
            "method": "tools/call",
            "params": {
                "name": "section",
                "arguments": { "code": v2, "axis": "z", "offset": 5.0 }
            }
        });
        let resp_sec = mcp::handle_jsonrpc_line(&mut engine, &req_sec.to_string()).unwrap();
        assert_eq!(resp_sec["result"]["isError"], false, "{resp_sec}");
        let sec_text = resp_sec["result"]["content"][0]["text"].as_str().unwrap();
        assert!(sec_text.contains("holes=1"), "{sec_text}");
        assert_eq!(resp_sec["result"]["content"][1]["type"], "image");

        // Export to 3MF via MCP
        let req_exp = serde_json::json!({
            "jsonrpc": "2.0",
            "id": 13,
            "method": "tools/call",
            "params": {
                "name": "export",
                "arguments": {
                    "code": v2,
                    "out": out_3mf.to_string_lossy(),
                    "format": "3mf",
                    "strict": true
                }
            }
        });
        let resp_exp = mcp::handle_jsonrpc_line(&mut engine, &req_exp.to_string()).unwrap();
        assert_eq!(resp_exp["result"]["isError"], false, "{resp_exp}");
        assert!(out_3mf.is_file());
    }

    #[test]
    fn e2e_manual_part_stub_still_discovers_parts() {
        let tmp = TempDir::new("scad_mcp_e2e_manual_part").unwrap();
        let scad_file = tmp.path().join("manual_stub.scad");
        let src = r#"
module part(n) { children(); }
eps = 0.02;

part("base") cube([20, 20, 10]);
part("lid") translate([0, 0, 10.20]) cube([20, 20, 3 + eps]);
"#;
        std::fs::write(&scad_file, src).unwrap();

        let mut engine = Engine::new();
        let res = engine.eval(&SourceInput::File(scad_file.clone()), true, false);
        assert!(res.ok, "eval failed:\n{}", res.text);
        assert!(res.text.contains("WT=ok NM=0"), "{}", res.text);
        assert!(res.text.contains("parts=2"), "{}", res.text);
        assert!(
            res.text
                .contains("base <-> lid: clearance=0.20 mm (collision=0)"),
            "expected per-part clearance despite manual stub:\n{}",
            res.text
        );

        // File already defined `part` and `eps`, so no portable block was inserted
        let after = std::fs::read_to_string(&scad_file).unwrap();
        assert_eq!(after, src);
    }

    #[test]
    fn e2e_file_syncs_portable_prelude_and_compiles_standalone() {
        let tmp = TempDir::new("scad_mcp_e2e_portable").unwrap();
        let scad_file = tmp.path().join("portable.scad");
        let src = r#"
part("base") {
    difference() {
        cube([30, 20, 10]);
        through_hole(d=5, h=10, at=[8, 10, 0]);
        pocket([10, 10, 4], at=[20, 10, 6]);
    }
}
part("lid") {
    translate([0, 0, 10.20])
        cube([30, 20, 2 + eps]);
}
"#;
        std::fs::write(&scad_file, src).unwrap();

        let mut engine = Engine::new();
        let input = SourceInput::File(scad_file.clone());

        // First eval leaves file untouched on disk, discovers both parts, and emits sync NOTE
        let r1 = engine.eval(&input, true, false);
        assert!(r1.ok, "first eval failed:\n{}", r1.text);
        assert!(r1.text.contains("parts=2"), "{}", r1.text);
        assert!(
            r1.text
                .contains("base <-> lid: clearance=0.20 mm (collision=0)"),
            "{}",
            r1.text
        );
        assert!(
            r1.text.contains("NOTE:") && r1.text.contains("scad-mcp sync"),
            "{}",
            r1.text
        );
        assert_eq!(std::fs::read_to_string(&scad_file).unwrap(), src);

        // Explicit `scad-mcp sync` writes portable prelude idempotently
        assert_eq!(
            run_cli(&["sync".to_string(), scad_file.to_string_lossy().into_owned()]),
            0
        );
        let synced1 = std::fs::read_to_string(&scad_file).unwrap();
        assert!(synced1.contains(linter::PORTABLE_PRELUDE_START));
        assert!(synced1.contains("module part(name, color=undef) { children(); }"));
        assert!(synced1.contains("eps = 0.02;"));
        assert!(synced1.contains("module through_hole("));
        assert!(synced1.contains("module pocket("));

        // Second sync & eval are idempotent and still discover both parts
        assert_eq!(
            run_cli(&["sync".to_string(), scad_file.to_string_lossy().into_owned()]),
            0
        );
        let r2 = engine.eval(&input, true, false);
        assert!(r2.ok, "second eval failed:\n{}", r2.text);
        assert!(r2.text.contains("parts=2"), "{}", r2.text);
        let synced2 = std::fs::read_to_string(&scad_file).unwrap();
        assert_eq!(synced1, synced2);

        // Compile the .scad file directly with openscad (outside scad-mcp)
        let caps = openscad::detect_capabilities().unwrap();
        let direct_stl = tmp.path().join("direct.stl");
        let mut cmd = std::process::Command::new(&caps.bin);
        if caps.has_backend {
            cmd.arg("--backend=manifold");
        }
        if caps.has_export_format {
            cmd.arg("--export-format").arg("binstl");
        }
        let output = cmd
            .arg("-o")
            .arg(&direct_stl)
            .arg(&scad_file)
            .output()
            .expect("run openscad directly");
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(
            output.status.success(),
            "direct openscad failed ({:?}):\n{stderr}",
            output.status
        );
        assert!(
            !stderr.contains("unknown module") && !stderr.contains("unknown variable"),
            "direct openscad emitted unknown symbol warning:\n{stderr}"
        );
        let parsed = stl::parse_binary_stl_file(&direct_stl).expect("parse direct STL");
        assert!(parsed.topology.watertight);
        assert_eq!(parsed.topology.connected_components, 2);
    }

    #[test]
    fn install_bosl2_clones_local_repo_and_handles_reinstall() {
        let tmp = TempDir::new("scad_mcp_bosl2_inst").unwrap();
        let fake_repo = tmp.path().join("fake-bosl2-repo");
        std::fs::create_dir_all(&fake_repo).unwrap();
        std::fs::write(fake_repo.join("std.scad"), "// fake BOSL2 std.scad\n").unwrap();

        // Initialize a tiny local git repository so the test needs zero network access
        let run_git = |args: &[&str]| {
            let status = std::process::Command::new("git")
                .args(args)
                .current_dir(&fake_repo)
                .env("GIT_AUTHOR_NAME", "test")
                .env("GIT_AUTHOR_EMAIL", "test@example.com")
                .env("GIT_COMMITTER_NAME", "test")
                .env("GIT_COMMITTER_EMAIL", "test@example.com")
                .status()
                .expect("git command");
            assert!(status.success(), "git {:?} failed", args);
        };
        run_git(&["init", "-q"]);
        run_git(&["add", "std.scad"]);
        run_git(&["commit", "-q", "-m", "init"]);

        let target = tmp.path().join("libraries").join("BOSL2");
        let repo_url = format!("file://{}", fake_repo.display());

        let first = linter::install_bosl2_from(Some(&target), Some(&repo_url), false)
            .expect("first install");
        assert_eq!(first, Bosl2InstallStatus::Installed(target.clone()));
        assert!(target.join("std.scad").is_file());

        let second = linter::install_bosl2_from(Some(&target), Some(&repo_url), false)
            .expect("second install");
        assert_eq!(second, Bosl2InstallStatus::AlreadyInstalled(target.clone()));

        let forced = linter::install_bosl2_from(Some(&target), Some(&repo_url), true)
            .expect("forced reinstall");
        assert_eq!(forced, Bosl2InstallStatus::Installed(target.clone()));
        assert!(target.join("std.scad").is_file());

        // Verify missing BOSL2 error hint is actionable and mentions install-bosl2
        let hint = linter::missing_bosl2_error();
        assert!(hint.contains("scad-mcp install-bosl2"));
        assert!(hint.contains("standard OpenSCAD primitives"));
    }

    #[test]
    fn e2e_inverted_untagged_cache_invalidation_section_assert_and_cli_flags() {
        let tmp = TempDir::new("scad_mcp_e2e_adv").unwrap();
        let mut engine = Engine::new();

        // 1. Inverted closed polyhedron fails strict=true on both eval and export,
        //    and succeeds on strict=false
        let inv_poly = r#"
polyhedron(
    points=[[0,0,0],[10,0,0],[10,10,0],[0,10,0],[0,0,10],[10,0,10],[10,10,10],[0,10,10]],
    faces=[[0,3,2,1],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]]
);
"#;
        let inv_ev = engine.eval(&SourceInput::Code(inv_poly.to_string()), true, false);
        assert!(!inv_ev.ok, "inverted mesh must fail strict eval");
        assert!(inv_ev.text.contains("Inverted"), "{}", inv_ev.text);

        let inv_stl = tmp.path().join("inv.stl");
        let inv_exp = engine.export(
            &SourceInput::Code(inv_poly.to_string()),
            &inv_stl,
            ExportFormat::Stl,
            true,
        );
        assert!(!inv_exp.ok, "inverted mesh must fail strict export");

        let inv_ev_ns = engine.eval(&SourceInput::Code(inv_poly.to_string()), false, false);
        assert!(
            inv_ev_ns.ok,
            "non-strict eval allows inverted mesh:\n{}",
            inv_ev_ns.text
        );

        // Consistency: strict=false on export still fails when assert(false) fails
        let assert_exp = engine.export(
            &SourceInput::Code("cube(10); assert(false, \"nope\");".to_string()),
            &inv_stl,
            ExportFormat::Stl,
            false,
        );
        assert!(
            !assert_exp.ok,
            "strict=false export must still fail on assert(false)"
        );

        // 2. Untagged geometry mixed with >=2 part() calls is flagged and does NOT
        //    poison MeshCache or double-count section area
        let untagged = r#"
cube([10, 10, 10]);
part("left") translate([20, 0, 0]) cube([5, 5, 5]);
part("right") translate([40, 0, 0]) cube([5, 5, 5]);
"#;
        let unt_ev = engine.eval(&SourceInput::Code(untagged.to_string()), true, false);
        assert!(!unt_ev.ok);
        assert!(
            unt_ev.text.to_lowercase().contains("untagged"),
            "{}",
            unt_ev.text
        );
        let unt_sec = engine.section(
            &SourceInput::Code(untagged.to_string()),
            SectionAxis::Z,
            2.5,
            false,
        );
        assert!(unt_sec.ok, "{}", unt_sec.text);
        assert!(unt_sec.text.contains("area=150.00"), "{}", unt_sec.text);
        assert!(!unt_sec.text.contains("area=250.00"), "{}", unt_sec.text);

        // 2b. Top-level variable using `eps` compiles cleanly standalone in OpenSCAD
        let top_eps_file = tmp.path().join("top_eps.scad");
        let top_orig = "/* [Parameters] */\nbase = 10;\nx = base + eps;\ncube([x, 10, 10]);\n";
        std::fs::write(&top_eps_file, top_orig).unwrap();
        let top_ev = engine.eval(&SourceInput::File(top_eps_file.clone()), true, false);
        assert!(top_ev.ok, "{}", top_ev.text);
        assert_eq!(std::fs::read_to_string(&top_eps_file).unwrap(), top_orig);
        assert_eq!(
            run_cli(&[
                "sync".to_string(),
                top_eps_file.to_string_lossy().into_owned()
            ]),
            0
        );
        let caps = openscad::detect_capabilities().unwrap();
        let top_stl = tmp.path().join("top_eps.stl");
        let mut cmd = std::process::Command::new(&caps.bin);
        if caps.has_backend {
            cmd.arg("--backend=manifold");
        }
        if caps.has_export_format {
            cmd.arg("--export-format").arg("binstl");
        }
        let direct_out = cmd
            .arg("-o")
            .arg(&top_stl)
            .arg(&top_eps_file)
            .output()
            .unwrap();
        assert!(direct_out.status.success());
        let direct_stderr = String::from_utf8_lossy(&direct_out.stderr);
        assert!(
            !direct_stderr.contains("unknown variable") && !direct_stderr.contains("undefined"),
            "standalone openscad warned on synced top-level eps:\n{direct_stderr}"
        );

        // 3. MeshCache invalidates when an included file changes
        let inc_params = tmp.path().join("params.scad");
        let inc_main = tmp.path().join("main.scad");
        std::fs::write(&inc_params, "W = 10;\n").unwrap();
        std::fs::write(&inc_main, "include <params.scad>\ncube([W, W, 10]);\n").unwrap();
        let s1 = engine.section(
            &SourceInput::File(inc_main.clone()),
            SectionAxis::Z,
            5.0,
            false,
        );
        assert!(s1.ok && s1.text.contains("area=100.00"), "{}", s1.text);
        std::fs::write(&inc_params, "W = 40;\n").unwrap();
        let s2 = engine.section(&SourceInput::File(inc_main), SectionAxis::Z, 5.0, false);
        assert!(s2.ok && s2.text.contains("area=1600.00"), "{}", s2.text);

        // 4. Section propagates OpenSCAD assert(false) failure
        let sec_err = engine.section(
            &SourceInput::Code("cube(10); assert(false, \"FAIL!\");".to_string()),
            SectionAxis::Z,
            5.0,
            false,
        );
        assert!(!sec_err.ok, "section must propagate assert failure");

        // 5. CLI flag helpers & `--` / `.scad` protection
        assert!(!parse_bool_flag("--strict", Some("false"), true).unwrap());
        assert!(parse_bool_flag("--strict", Some("true"), true).unwrap());
        assert!(parse_bool_flag("--strict", Some("maybe"), true).is_err());
        assert!(parse_finite_f64("--offset", "NaN").is_err());
        assert!(parse_finite_f64("--offset", "inf").is_err());
        assert_eq!(parse_finite_f64("--offset", "5.5").unwrap(), 5.5);

        let dash_file = tmp.path().join("-leading-dash.scad");
        let test_cache = tmp.path().join("diff-cache.json");
        std::fs::write(&dash_file, "cube([5, 5, 5]);\n").unwrap();
        assert_eq!(
            cmd_eval_with_cache(
                &[
                    "--strict=false".to_string(),
                    "--".to_string(),
                    dash_file.to_string_lossy().into_owned(),
                ],
                &test_cache,
            ),
            0
        );
        assert_eq!(
            cmd_eval_with_cache(
                &[
                    "--out".to_string(),
                    dash_file.to_string_lossy().into_owned(),
                    dash_file.to_string_lossy().into_owned(),
                ],
                &test_cache,
            ),
            2
        );
    }

    #[test]
    fn e2e_h1_bosl2_seam_h2_fatal_warnings_h3_install_m2_3mf_and_m3_sync_note() {
        let tmp = TempDir::new("scad_mcp_e2e_fixes").unwrap();
        let mut engine = Engine::new();

        // H1: BOSL2 rounded cuboid + flush cylinder emits zero-area seam triangles
        // that must remain watertight under strict=true.
        let h1_code = r#"
include <BOSL2/std.scad>
cuboid([40, 30, 12.2], rounding=2, edges="Z", anchor=BOTTOM);
up(12.2) cyl(d=14, h=4, anchor=BOTTOM);
"#;
        let h1_res = engine.eval(&SourceInput::Code(h1_code.to_string()), true, true);
        assert!(h1_res.ok, "H1 eval failed:\n{}", h1_res.text);
        assert!(h1_res.text.contains("WT=ok NM=0"), "{}", h1_res.text);
        assert!(h1_res.png.is_some());

        // H2: Typos and missing includes fail strict=true and warn under strict=false
        for typo_code in [
            "w = 20;\ncube([10,10,10]);\ntranslate([20,0,0]) cube([widht,10,10]);\n",
            "cube([10,10,10]);\nunknown_mod_xyz();\n",
            "include <nonexistent_file_xyz.scad>\ncube([10,10,10]);\n",
        ] {
            let strict_res = engine.eval(&SourceInput::Code(typo_code.to_string()), true, false);
            assert!(!strict_res.ok, "expected strict fail for:\n{typo_code}");
            assert!(strict_res.text.contains("ERROR:"), "{}", strict_res.text);

            let lax_res = engine.eval(&SourceInput::Code(typo_code.to_string()), false, false);
            assert!(lax_res.ok, "expected strict=false pass:\n{}", lax_res.text);
            assert!(lax_res.text.contains("WARN:"), "{}", lax_res.text);

            let exp_out = tmp.path().join("h2_test.3mf");
            let exp_strict = engine.export(
                &SourceInput::Code(typo_code.to_string()),
                &exp_out,
                ExportFormat::ThreeMf,
                true,
            );
            assert!(
                !exp_strict.ok,
                "expected strict export fail for:\n{typo_code}"
            );
        }

        // H2 warning truncation appends (+N more warnings)
        let many_warns =
            "cube([u1, 10, 10]);\ncube([u2, 10, 10]);\ncube([u3, 10, 10]);\ncube([10, 10, 10]);\n";
        let trunc_res = engine.eval(&SourceInput::Code(many_warns.to_string()), false, false);
        assert!(trunc_res.ok, "{}", trunc_res.text);
        assert!(
            trunc_res.text.contains("more warnings)"),
            "expected truncation indicator:\n{}",
            trunc_res.text
        );

        // H3: install-bosl2 --force on libraries dir preserves sibling MCAD/
        let fake_repo = tmp.path().join("fake-bosl2");
        std::fs::create_dir_all(&fake_repo).unwrap();
        std::fs::write(fake_repo.join("std.scad"), "// fake\n").unwrap();
        let run_git = |args: &[&str]| {
            let status = std::process::Command::new("git")
                .args(args)
                .current_dir(&fake_repo)
                .env("GIT_AUTHOR_NAME", "test")
                .env("GIT_AUTHOR_EMAIL", "test@example.com")
                .env("GIT_COMMITTER_NAME", "test")
                .env("GIT_COMMITTER_EMAIL", "test@example.com")
                .status()
                .expect("git");
            assert!(status.success());
        };
        run_git(&["init", "-q"]);
        run_git(&["add", "std.scad"]);
        run_git(&["commit", "-q", "-m", "init"]);

        let libs_force = tmp.path().join("libs_force");
        let mcad_dir = libs_force.join("MCAD");
        std::fs::create_dir_all(&mcad_dir).unwrap();
        std::fs::write(mcad_dir.join("gears.scad"), "// keep\n").unwrap();
        let repo_url = format!("file://{}", fake_repo.display());
        let inst = linter::install_bosl2_from(Some(&libs_force), Some(&repo_url), true)
            .expect("install into libs/BOSL2 with --force");
        assert_eq!(
            inst,
            Bosl2InstallStatus::Installed(libs_force.join("BOSL2"))
        );
        assert!(mcad_dir.join("gears.scad").is_file());
        assert!(libs_force.join("BOSL2").join("std.scad").is_file());

        // Even with --force, refuse to remove_dir_all an existing non-empty non-BOSL2 dir named BOSL2-less?
        // Test targeting a dir whose name is `BOSL2_bad`? Wait: if it doesn't end in BOSL2, it targets <dir>/BOSL2;
        // if it DOES end in BOSL2, it's named BOSL2. So verify non-empty non-BOSL2 without --force still errors:
        let libs_noforce = tmp.path().join("libs_noforce");
        std::fs::create_dir_all(libs_noforce.join("MCAD")).unwrap();
        let noforce_err =
            linter::install_bosl2_from(Some(&libs_noforce), Some(&repo_url), false).unwrap_err();
        assert!(noforce_err.contains("--force"), "{noforce_err}");

        // M2: Non-strict 3MF export with untagged geometry falls back to single combined
        // `model` object (not duplicating untagged geometry into every part).
        let untagged = r#"
cube([10, 10, 10]);
part("left") translate([20, 0, 0]) cube([5, 5, 5]);
part("right") translate([40, 0, 0]) cube([5, 5, 5]);
"#;
        let out_m2 = tmp.path().join("m2.3mf");
        let m2_res = engine.export(
            &SourceInput::Code(untagged.to_string()),
            &out_m2,
            ExportFormat::ThreeMf,
            false,
        );
        assert!(m2_res.ok, "M2 export failed:\n{}", m2_res.text);
        assert!(m2_res.text.contains("parts=[model]"), "{}", m2_res.text);
        assert!(m2_res.text.contains("WARN:"), "{}", m2_res.text);
        let zip_bytes = std::fs::read(&out_m2).unwrap();
        let zip_str = String::from_utf8_lossy(&zip_bytes);
        assert_eq!(zip_str.matches("<object ").count(), 1);
        assert_eq!(zip_str.matches("<triangle ").count(), 36);

        // M3: eval leaves file untouched and emits NOTE suggesting `scad-mcp sync`;
        // after running `sync`, eval omits that NOTE.
        let m3_file = tmp.path().join("m3_sync.scad");
        let m3_orig = "x = 10 + eps;\ncube([x, 10, 10]);\n";
        std::fs::write(&m3_file, m3_orig).unwrap();
        let m3_first = engine.eval(&SourceInput::File(m3_file.clone()), true, false);
        assert!(m3_first.ok, "{}", m3_first.text);
        assert_eq!(std::fs::read_to_string(&m3_file).unwrap(), m3_orig);
        assert!(
            m3_first.text.contains("NOTE:") && m3_first.text.contains("scad-mcp sync"),
            "expected sync NOTE:\n{}",
            m3_first.text
        );
        assert_eq!(
            run_cli(&["sync".to_string(), m3_file.to_string_lossy().into_owned()]),
            0
        );
        let m3_second = engine.eval(&SourceInput::File(m3_file), true, false);
        assert!(m3_second.ok, "{}", m3_second.text);
        assert!(
            !m3_second.text.contains("scad-mcp sync"),
            "expected no sync note after sync:\n{}",
            m3_second.text
        );
    }

    #[test]
    fn e2e_batch_a_flush_contact_sync_params_and_parts_filter() {
        let tmp = TempDir::new("scad_mcp_batch_a").unwrap();
        let mut engine = Engine::new();

        // A1: Flush-contact multi-part assembly (two cubes sharing an edge/kissing seam)
        // Unioned STL has a non-manifold edge along the kissing seam, but each part is WT=ok NM=0.
        let flush_scad = r#"
part("body") {
    cube([10, 10, 10]);
}
part("inlay") {
    translate([10, 10, 0]) cube([10, 10, 10]);
}
"#;
        let a1_eval = engine.eval(&SourceInput::Code(flush_scad.to_string()), true, false);
        assert!(
            a1_eval.ok,
            "A1 flush-contact eval should pass:\n{}",
            a1_eval.text
        );
        assert!(a1_eval.text.contains("WT=ok NM=0"), "{}", a1_eval.text);
        assert!(a1_eval.text.contains("vol=2000.0 mm³"), "{}", a1_eval.text);
        assert!(
            a1_eval
                .text
                .contains("body <-> inlay: clearance=0.00 mm, contact (collision=0)"),
            "{}",
            a1_eval.text
        );

        let a1_3mf = tmp.path().join("flush.3mf");
        let a1_exp = engine.export(
            &SourceInput::Code(flush_scad.to_string()),
            &a1_3mf,
            ExportFormat::ThreeMf,
            true,
        );
        assert!(a1_exp.ok, "A1 3mf export should pass:\n{}", a1_exp.text);

        // A1: Single-mesh STL export still blocks non-manifold union
        let a1_stl = tmp.path().join("flush.stl");
        let a1_stl_exp = engine.export(
            &SourceInput::Code(flush_scad.to_string()),
            &a1_stl,
            ExportFormat::Stl,
            true,
        );
        assert!(
            !a1_stl_exp.ok,
            "STL export should reject non-manifold union"
        );

        // A2: `scad-mcp sync` rejects missing path
        assert_ne!(
            run_cli(&[
                "sync".to_string(),
                tmp.path()
                    .join("does_not_exist.scad")
                    .to_string_lossy()
                    .into_owned()
            ]),
            0
        );

        // A3: `params` overrides + MeshCache isolation + `$fn` suppression + `parts` filtering
        let param_scad = tmp.path().join("param_model.scad");
        std::fs::write(
            &param_scad,
            r#"
w = 10;
part("base") {
    cube([w, 10, 5]);
}
part("lid") {
    translate([0, 0, 6]) cube([w, 10, 3]);
}
"#,
        )
        .unwrap();

        let p1 = serde_json::json!({
            "jsonrpc": "2.0", "id": 10, "method": "tools/call",
            "params": {
                "name": "eval",
                "arguments": {
                    "file": param_scad.to_string_lossy(),
                    "params": { "w": 20, "$fn": 32 },
                    "render": false
                }
            }
        });
        let r_p1 = mcp::handle_jsonrpc_line(&mut engine, &p1.to_string()).unwrap();
        let t_p1 = r_p1["result"]["content"][0]["text"].as_str().unwrap();
        assert_eq!(r_p1["result"]["isError"], false, "{t_p1}");
        assert!(t_p1.contains("20.0 x 10.0 x 9.0 mm"), "{t_p1}");
        assert!(!t_p1.contains("defaulted $fn=48"), "{t_p1}");

        // Section with w=20 -> area = 20*10 = 200 mm²
        let s_p1 = serde_json::json!({
            "jsonrpc": "2.0", "id": 11, "method": "tools/call",
            "params": {
                "name": "section",
                "arguments": {
                    "file": param_scad.to_string_lossy(),
                    "offset": 2.5,
                    "params": { "w": 20 }
                }
            }
        });
        let rs_p1 = mcp::handle_jsonrpc_line(&mut engine, &s_p1.to_string()).unwrap();
        let ts_p1 = rs_p1["result"]["content"][0]["text"].as_str().unwrap();
        assert_eq!(rs_p1["result"]["isError"], false, "{ts_p1}");
        assert!(ts_p1.contains("200.0 mm²"), "{ts_p1}");

        // Section with w=30 must NOT hit the w=20 MeshCache entry! Area = 30*10 = 300 mm²
        let s_p2 = serde_json::json!({
            "jsonrpc": "2.0", "id": 12, "method": "tools/call",
            "params": {
                "name": "section",
                "arguments": {
                    "file": param_scad.to_string_lossy(),
                    "offset": 2.5,
                    "params": { "w": 30 }
                }
            }
        });
        let rs_p2 = mcp::handle_jsonrpc_line(&mut engine, &s_p2.to_string()).unwrap();
        let ts_p2 = rs_p2["result"]["content"][0]["text"].as_str().unwrap();
        assert_eq!(rs_p2["result"]["isError"], false, "{ts_p2}");
        assert!(ts_p2.contains("300.0 mm²"), "{ts_p2}");

        // `parts` filtering on eval, export, and CLI
        let f_eval = serde_json::json!({
            "jsonrpc": "2.0", "id": 13, "method": "tools/call",
            "params": {
                "name": "eval",
                "arguments": {
                    "file": param_scad.to_string_lossy(),
                    "params": { "w": 20 },
                    "parts": ["lid"],
                    "render": false
                }
            }
        });
        let rf_eval = mcp::handle_jsonrpc_line(&mut engine, &f_eval.to_string()).unwrap();
        let tf_eval = rf_eval["result"]["content"][0]["text"].as_str().unwrap();
        assert_eq!(rf_eval["result"]["isError"], false, "{tf_eval}");
        assert!(tf_eval.contains("parts=1"), "{tf_eval}");
        assert!(tf_eval.contains("20.0 x 10.0 x 3.0 mm"), "{tf_eval}");

        // Unknown part name fails clearly
        let bad_part = serde_json::json!({
            "jsonrpc": "2.0", "id": 14, "method": "tools/call",
            "params": {
                "name": "eval",
                "arguments": {
                    "file": param_scad.to_string_lossy(),
                    "parts": ["nonexistent"],
                    "render": false
                }
            }
        });
        let r_bad = mcp::handle_jsonrpc_line(&mut engine, &bad_part.to_string()).unwrap();
        assert_eq!(r_bad["result"]["isError"], true);
        assert!(r_bad["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("nonexistent"));

        // CLI -D and --part on export
        let cli_3mf = tmp.path().join("cli_lid.3mf");
        assert_eq!(
            run_cli(&[
                "export".to_string(),
                "-D".to_string(),
                "w=25".to_string(),
                "--part".to_string(),
                "lid".to_string(),
                "--out".to_string(),
                cli_3mf.to_string_lossy().into_owned(),
                param_scad.to_string_lossy().into_owned(),
            ]),
            0
        );
        let cli_zip = std::fs::read(&cli_3mf).unwrap();
        let cli_zip_str = String::from_utf8_lossy(&cli_zip);
        assert_eq!(cli_zip_str.matches("<object ").count(), 1);
        assert!(cli_zip_str.contains("name=\"lid\""));
    }

    #[test]
    fn e2e_batch_b_motion_dfm_views_and_colors() {
        let mut engine = Engine::new();

        // 1. B1: Keycap translating [0,0,-4] over recess (clear vs shallow mid-stroke collision)
        let motion_code = r#"
recess_h = 5.5;
part("recess") cube([20, 20, recess_h]);
part("keycap") translate([4, 4, 10]) cube([12, 12, 6]);
"#;
        let req_clear = serde_json::json!({
            "jsonrpc": "2.0",
            "id": 100,
            "method": "tools/call",
            "params": {
                "name": "eval",
                "arguments": {
                    "code": motion_code,
                    "render": false,
                    "move": { "part": "keycap", "translate": [0, 0, -4], "steps": 4 }
                }
            }
        });
        let r_clear = mcp::handle_jsonrpc_line(&mut engine, &req_clear.to_string()).unwrap();
        assert_eq!(r_clear["result"]["isError"], false);
        let t_clear = r_clear["result"]["content"][0]["text"].as_str().unwrap();
        assert!(
            t_clear.contains("MOTION: keycap translate=[0,0,-4] (4 steps) -> min_clearance=0.50 mm vs recess (step 4/4, collision=0)"),
            "unexpected motion clear text:\n{t_clear}"
        );

        let req_hit = serde_json::json!({
            "jsonrpc": "2.0",
            "id": 101,
            "method": "tools/call",
            "params": {
                "name": "eval",
                "arguments": {
                    "code": motion_code,
                    "params": { "recess_h": 7.5 },
                    "render": true,
                    "move": { "part": "keycap", "translate": [0, 0, -4], "steps": 4 }
                }
            }
        });
        let r_hit = mcp::handle_jsonrpc_line(&mut engine, &req_hit.to_string()).unwrap();
        assert_eq!(r_hit["result"]["isError"], false);
        let t_hit = r_hit["result"]["content"][0]["text"].as_str().unwrap();
        assert!(
            t_hit.contains(
                "MOTION: keycap translate=[0,0,-4] (4 steps) -> collision=1 vs recess at step 3/4"
            ),
            "unexpected motion collision text:\n{t_hit}"
        );

        // 2. B2: min_wall (1.0mm vs 0.5mm thin), max_bridge (12mm), orientation HINT (upside-down cap)
        let hollow_1mm = r#"
difference() {
    cube([20, 20, 10]);
    translate([1, 1, 1]) cube([18, 18, 10]);
}
"#;
        let r_w1 = engine.eval_with_all_options(
            &SourceInput::Code(hollow_1mm.to_string()),
            &CompileOptions::default(),
            &EvalOptions::default(),
            true,
            false,
        );
        assert!(r_w1.ok, "{}", r_w1.text);
        assert!(r_w1.text.contains("min_wall=1.00mm"), "{}", r_w1.text);
        assert!(!r_w1.text.contains("THIN"), "{}", r_w1.text);

        let hollow_05mm = r#"
difference() {
    cube([20, 20, 10]);
    translate([0.5, 0.5, 0.5]) cube([19, 19, 10]);
}
"#;
        let r_w05 = engine.eval_with_all_options(
            &SourceInput::Code(hollow_05mm.to_string()),
            &CompileOptions::default(),
            &EvalOptions::default(),
            true,
            false,
        );
        assert!(r_w05.ok, "{}", r_w05.text);
        assert!(
            r_w05.text.contains("min_wall=0.50mm (THIN <0.80mm)"),
            "{}",
            r_w05.text
        );

        let bridge_code = r#"
cube([4, 20, 10]);
translate([16, 0, 0]) cube([4, 20, 10]);
translate([4, 0, 8]) cube([12, 20, 2]);
"#;
        let r_bridge = engine.eval(&SourceInput::Code(bridge_code.to_string()), true, false);
        assert!(r_bridge.ok, "{}", r_bridge.text);
        assert!(
            r_bridge.text.contains("max_bridge=12.0 mm"),
            "{}",
            r_bridge.text
        );

        let cap_code = r#"
part("keycap") {
    translate([8, 8, 0]) cube([4, 4, 5]);
    translate([0, 0, 5]) cube([20, 20, 3]);
}
"#;
        let r_cap = engine.eval(&SourceInput::Code(cap_code.to_string()), true, false);
        assert!(r_cap.ok, "{}", r_cap.text);
        assert!(
            r_cap
                .text
                .contains("HINT:   keycap prints with 0.0% overhang flipped 180° (+Z down)"),
            "{}",
            r_cap.text
        );

        // 3. B3: bottom, exploded, xray, cut, and custom part color "#ff0000"
        let color_code = r##"
part("base") cube([20, 20, 10]);
part("inlay", color="#ff0000") translate([4, 4, 8]) cube([12, 12, 4]);
"##;
        for view in ["bottom", "exploded", "xray"] {
            let req_v = serde_json::json!({
                "jsonrpc": "2.0",
                "id": 102,
                "method": "tools/call",
                "params": {
                    "name": "eval",
                    "arguments": {
                        "code": color_code,
                        "view": view,
                        "cut": { "axis": "z", "offset": 11.0 },
                        "render": true
                    }
                }
            });
            let rv = mcp::handle_jsonrpc_line(&mut engine, &req_v.to_string()).unwrap();
            assert_eq!(rv["result"]["isError"], false, "view={view} failed");
            let b64 = rv["result"]["content"][1]["data"].as_str().unwrap();
            assert!(!b64.is_empty());
        }
    }

    #[test]
    fn e2e_formal_invariant_counterexample_regressions() {
        let tmp = TempDir::new("scad_mcp_inv_reg").unwrap();
        let mut engine = Engine::new();

        // C1: Inverted exterior cube inside concave L-prism AABB bay must fail strict eval
        let ce1 = r#"
polyhedron(
    points=[
        [0,0,0],[20,0,0],[20,10,0],[10,10,0],[10,20,0],[0,20,0],
        [0,0,20],[20,0,20],[20,10,20],[10,10,20],[10,20,20],[0,20,20],
        [12,12,2],[18,12,2],[18,18,2],[12,18,2],
        [12,12,8],[18,12,8],[18,18,8],[12,18,8]
    ],
    faces=[
        [0,1,2,3],[0,3,4,5],[6,9,8,7],[6,11,10,9],
        [0,6,7,1],[1,7,8,2],[2,8,9,3],[3,9,10,4],[4,10,11,5],[5,11,6,0],
        [12,15,14,13],[16,17,18,19],[12,13,17,16],[13,14,18,17],[14,15,19,18],[15,12,16,19]
    ]
);
"#;
        let r1 = engine.eval(&SourceInput::Code(ce1.to_string()), true, false);
        assert!(
            !r1.ok,
            "C1 inverted exterior in concave bay must fail:\n{}",
            r1.text
        );
        assert!(r1.text.contains("Inverted"), "{}", r1.text);

        // C2a: Multi-line echo containing `\nERROR:` must not forge a build error
        let r2a = engine.eval(
            &SourceInput::Code("echo(\"hello\\nERROR: forged\"); cube(10);".to_string()),
            true,
            false,
        );
        assert!(r2a.ok, "C2a multi-line echo should not fail:\n{}", r2a.text);

        // C2b: >4 MiB echo flood before assert(false) must STILL fail strict eval
        let ce2b = r#"
cube(10);
s = "XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX";
for (i = [0 : 45000]) echo(s, i);
assert(false, "MUST_NOT_BE_TRUNCATED");
"#;
        let r2b = engine.eval(&SourceInput::Code(ce2b.to_string()), true, false);
        assert!(
            !r2b.ok,
            "C2b trailing assert after >4MiB echo must fail:\n{}",
            r2b.text
        );
        assert!(
            r2b.text.contains("MUST_NOT_BE_TRUNCATED") || r2b.text.contains("Assertion"),
            "{}",
            r2b.text
        );

        // C3: Included file using `$t` must not shift parts under `--animate`
        let inc_t = tmp.path().join("anim_helper.scad");
        let main_t = tmp.path().join("main_anim.scad");
        std::fs::write(
            &inc_t,
            "module box_t(x) { translate([x + 30 * $t, 0, 0]) cube([5, 5, 5]); }\n",
        )
        .unwrap();
        std::fs::write(
            &main_t,
            "include <anim_helper.scad>\npart(\"a\") box_t(0);\npart(\"b\") box_t(20);\n",
        )
        .unwrap();
        let r3 = engine.eval(&SourceInput::File(main_t), true, false);
        assert!(r3.ok, "C3 failed:\n{}", r3.text);
        assert!(
            r3.text
                .contains("a <-> b: clearance=15.00 mm (collision=0)"),
            "C3 expected clearance=15.00 mm at $t=0:\n{}",
            r3.text
        );

        // C4a: `part("")` must fail loudly via assertion instead of silently vanishing
        let ce4a = "part(\"\") cube(10);\npart(\"a\") translate([20,0,0]) cube(5);\npart(\"b\") translate([40,0,0]) cube(5);\n";
        let r4a = engine.eval(&SourceInput::Code(ce4a.to_string()), true, false);
        assert!(!r4a.ok, "C4a part(\"\") must fail:\n{}", r4a.text);

        // C4b: `part()` names containing escaped quotes and backslashes must compile cleanly
        let ce4b = "part(\"a\\\"b\") cube(5);\npart(\"c\\\\d\") translate([20,0,0]) cube(5);\n";
        let r4b = engine.eval(&SourceInput::Code(ce4b.to_string()), true, false);
        assert!(r4b.ok, "C4b special part names must pass:\n{}", r4b.text);
        assert!(
            r4b.text
                .contains("a\"b <-> c\\d: clearance=15.00 mm (collision=0)"),
            "C4b unexpected output:\n{}",
            r4b.text
        );

        // C5: `parts` filter on model with untagged geometry must still detect untagged geometry
        let ce5 = "cube(10);\npart(\"a\") translate([20,0,0]) cube(5);\npart(\"b\") translate([40,0,0]) cube(5);\n";
        let opts5 = CompileOptions {
            params: std::collections::BTreeMap::new(),
            parts: vec!["a".to_string(), "b".to_string()],
        };
        let r5 = engine.eval_with_options(&SourceInput::Code(ce5.to_string()), &opts5, true, false);
        assert!(
            !r5.ok,
            "C5 parts filter must catch untagged geometry:\n{}",
            r5.text
        );
        assert!(r5.text.to_lowercase().contains("untagged"), "{}", r5.text);

        // C8: Included `$fa`/`$fs` must not be overridden by injected `$fn = 48;`
        let cfg_res = tmp.path().join("cfg_res.scad");
        let main_res = tmp.path().join("main_res.scad");
        std::fs::write(&cfg_res, "$fa = 1; $fs = 0.2;\n").unwrap();
        std::fs::write(&main_res, "include <cfg_res.scad>\ncylinder(r=10, h=5);\n").unwrap();
        let r8 = engine.eval(&SourceInput::File(main_res), true, false);
        assert!(r8.ok, "C8 failed:\n{}", r8.text);
        assert!(
            !r8.text.contains("defaulted $fn=48"),
            "C8 must not default $fn=48 when included file sets $fa/$fs:\n{}",
            r8.text
        );
        assert!(
            r8.text.contains("vol=1570."),
            "C8 expected high-res cylinder volume ~1570.7, got:\n{}",
            r8.text
        );
    }
}
