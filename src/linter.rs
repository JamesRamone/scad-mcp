//! Pre-flight linter, idempotent portable prelude syncing for standalone `.scad`
//! files, wrapper-based `include` injection of `agent_prelude.scad` (with
//! trailing `part()` override so `scad-mcp` discovery works even when the file
//! defines a portable `part()` stub), conditional `$fn = 48` injection, and
//! BOSL2 library path verification.

use std::collections::{BTreeMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use serde_json::Value;

use crate::section::content_hash;

static STAGING_COUNTER: AtomicU64 = AtomicU64::new(0);

pub const AGENT_PRELUDE: &str = include_str!("../prelude/agent_prelude.scad");

pub const PORTABLE_PRELUDE_START: &str = "// --- scad-mcp portable prelude ---";
pub const PORTABLE_PRELUDE_END: &str = "// --- end scad-mcp portable prelude ---";
pub const PORTABLE_EPS_START: &str = "// --- scad-mcp portable eps ---";
pub const PORTABLE_EPS_END: &str = "// --- end scad-mcp portable eps ---";
pub const PORTABLE_EPS_LINE: &str = "/* [Hidden] */ eps = 0.02; /* [Global] */ // scad-mcp";

const PART_OVERRIDE_SCAD: &str = "\
module part(name, color=undef) {
    assert(is_string(name) && len(name) > 0, \"part() name must be a non-empty string\");
    if (_SCAD_MCP_PART == \"\") echo(\"SCAD_MCP_PART\", name, color);
    if (_SCAD_MCP_PART == \"\" || _SCAD_MCP_PART == name) children();
}
";

#[derive(Debug, Clone)]
pub enum SourceInput {
    File(PathBuf),
    Code(String),
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CompileOptions {
    /// Canonicalized OpenSCAD `-D` parameter overrides: identifier -> OpenSCAD literal.
    pub params: BTreeMap<String, String>,
    /// Optional subset of `part()` names to filter to.
    pub parts: Vec<String>,
}

impl CompileOptions {
    pub fn diff_key_suffix(&self) -> String {
        if self.params.is_empty() && self.parts.is_empty() {
            return String::new();
        }
        let mut s = String::from("?");
        for (idx, (k, v)) in self.params.iter().enumerate() {
            if idx > 0 {
                s.push('&');
            }
            s.push_str(k);
            s.push('=');
            s.push_str(v);
        }
        if !self.parts.is_empty() {
            if !self.params.is_empty() {
                s.push('&');
            }
            s.push_str("__parts=");
            s.push_str(&serde_json::to_string(&self.parts).unwrap_or_default());
        }
        s
    }

    pub fn sets_resolution(&self) -> bool {
        self.params.contains_key("$fn")
            || self.params.contains_key("$fa")
            || self.params.contains_key("$fs")
    }

    fn write_hash_bytes(&self, buf: &mut Vec<u8>) {
        buf.push(0x1e);
        for (k, v) in &self.params {
            buf.extend_from_slice(k.as_bytes());
            buf.push(b'=');
            buf.extend_from_slice(v.as_bytes());
            buf.push(0);
        }
        buf.push(0x1f);
        for p in &self.parts {
            buf.extend_from_slice(p.as_bytes());
            buf.push(0);
        }
    }
}

pub fn validate_param_key(key: &str) -> Result<(), String> {
    if key.is_empty() {
        return Err("Parameter override key must not be empty".to_string());
    }
    if key.starts_with("_SCAD_MCP_") || key.starts_with("$_SCAD_MCP_") {
        return Err(format!(
            "Parameter override key '{key}' cannot use reserved '_SCAD_MCP_' prefix"
        ));
    }
    let ident = key.strip_prefix('$').unwrap_or(key);
    let mut chars = ident.bytes();
    let Some(first) = chars.next() else {
        return Err(format!("Invalid OpenSCAD parameter identifier '{key}'"));
    };
    if !(first.is_ascii_alphabetic() || first == b'_')
        || !chars.all(|b| b.is_ascii_alphanumeric() || b == b'_')
    {
        return Err(format!("Invalid OpenSCAD parameter identifier '{key}'"));
    }
    Ok(())
}

pub fn json_to_openscad_literal(val: &Value) -> Result<String, String> {
    match val {
        Value::Bool(b) => Ok(if *b { "true" } else { "false" }.to_string()),
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                Ok(i.to_string())
            } else if let Some(u) = n.as_u64() {
                Ok(u.to_string())
            } else if let Some(f) = n.as_f64() {
                if f.is_finite() {
                    Ok(n.to_string())
                } else {
                    Err("Parameter numeric value must be finite".to_string())
                }
            } else {
                Err("Parameter numeric value must be finite".to_string())
            }
        }
        Value::String(s) => {
            let mut out = String::with_capacity(s.len() + 2);
            out.push('"');
            for ch in s.chars() {
                match ch {
                    '\\' => out.push_str("\\\\"),
                    '"' => out.push_str("\\\""),
                    '\n' => out.push_str("\\n"),
                    '\r' => out.push_str("\\r"),
                    '\t' => out.push_str("\\t"),
                    c if c.is_control() => {
                        return Err(
                            "Parameter string contains unsupported control character".to_string()
                        );
                    }
                    c => out.push(c),
                }
            }
            out.push('"');
            Ok(out)
        }
        Value::Array(arr) => {
            let mut items = Vec::with_capacity(arr.len());
            for elem in arr {
                items.push(json_to_openscad_literal(elem)?);
            }
            Ok(format!("[{}]", items.join(", ")))
        }
        Value::Null | Value::Object(_) => Err(
            "Unsupported parameter value type (expected boolean, finite number, string, or array)"
                .to_string(),
        ),
    }
}

pub fn parse_cli_define(raw: &str) -> Result<(String, String), String> {
    let Some((key, val_raw)) = raw.split_once('=') else {
        return Err(format!(
            "Invalid -D override '{raw}': expected <key>=<value>"
        ));
    };
    let key = key.trim();
    validate_param_key(key)?;
    let val: Value = serde_json::from_str(val_raw.trim()).map_err(|_| {
        format!(
            "Invalid -D value for '{key}': '{val_raw}' (expected JSON literal: number, true/false, \"string\", or array)"
        )
    })?;
    let literal = json_to_openscad_literal(&val)?;
    Ok((key.to_string(), literal))
}

pub fn deduplicate_parts_filter(raw_parts: Vec<String>) -> Result<Vec<String>, String> {
    let mut seen = HashSet::new();
    let mut out = Vec::with_capacity(raw_parts.len());
    for p in raw_parts {
        if p.trim().is_empty() {
            return Err("Part filter name must not be empty".to_string());
        }
        if seen.insert(p.clone()) {
            out.push(p);
        }
    }
    Ok(out)
}

#[derive(Debug, Clone)]
pub struct PreparedDriver {
    pub driver_path: PathBuf,
    #[cfg_attr(not(test), allow(dead_code))]
    pub user_path: PathBuf,
    pub model_key: String,
    pub is_inline: bool,
    pub fn_defaulted: bool,
    pub uses_dollar_t: bool,
    pub prelude_inc: String,
    pub user_inc: String,
    pub override_inc: String,
    pub source_hash: Option<u64>,
    pub lint_notes: Vec<String>,
}

/// Strip `//` line comments and `/* ... */` block comments while preserving
/// string literals (optionally replacing string contents when `blank_strings` is true).
pub fn strip_comments(src: &str, blank_strings: bool) -> String {
    let bytes = src.as_bytes();
    let n = bytes.len();
    let mut out = String::with_capacity(n);
    let mut i = 0;

    while i < n {
        // Line comment
        if bytes[i] == b'/' && i + 1 < n && bytes[i + 1] == b'/' {
            i += 2;
            while i < n && bytes[i] != b'\n' {
                i += 1;
            }
            if i < n {
                out.push('\n');
                i += 1;
            }
            continue;
        }
        // Block comment
        if bytes[i] == b'/' && i + 1 < n && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < n && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                if bytes[i] == b'\n' {
                    out.push('\n');
                }
                i += 1;
            }
            if i + 1 < n {
                i += 2;
            } else {
                i = n;
            }
            continue;
        }
        // String literal
        if bytes[i] == b'"' {
            out.push('"');
            i += 1;
            while i < n && bytes[i] != b'"' {
                if bytes[i] == b'\\' && i + 1 < n {
                    if !blank_strings {
                        out.push('\\');
                    }
                    i += 1;
                    let esc_ch = src[i..].chars().next().unwrap();
                    if !blank_strings {
                        out.push(esc_ch);
                    }
                    i += esc_ch.len_utf8();
                    continue;
                }
                let ch = src[i..].chars().next().unwrap();
                if !blank_strings {
                    out.push(ch);
                }
                i += ch.len_utf8();
            }
            if i < n {
                out.push('"');
                i += 1;
            }
            continue;
        }
        let ch = src[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn strip_delimited_block(src: &str, start_marker: &str, end_marker: &str) -> String {
    let lines: Vec<&str> = src.split_inclusive('\n').collect();
    let Some(mut start_idx) = lines.iter().position(|l| l.trim() == start_marker) else {
        return src.to_string();
    };
    let Some(rel_end) = lines[start_idx + 1..]
        .iter()
        .position(|l| l.trim() == end_marker)
    else {
        return src.to_string();
    };
    let mut after = start_idx + 1 + rel_end + 1;
    // Strip a single separator blank line (trailing for top-placed blocks,
    // or preceding for bottom-placed blocks).
    if after < lines.len() && lines[after].trim().is_empty() {
        after += 1;
    } else if after == lines.len() && start_idx > 0 && lines[start_idx - 1].trim().is_empty() {
        start_idx -= 1;
    }

    let mut out = String::with_capacity(src.len());
    for l in &lines[..start_idx] {
        out.push_str(l);
    }
    for l in &lines[after..] {
        out.push_str(l);
    }
    out
}

/// Strip any existing managed portable prelude / eps blocks from `src`.
fn strip_portable_prelude_block(src: &str) -> String {
    let without_legacy_eps = strip_delimited_block(src, PORTABLE_EPS_START, PORTABLE_EPS_END);
    let without_eps = if let Some(rest) = without_legacy_eps.strip_prefix(PORTABLE_EPS_LINE) {
        let rest = rest
            .strip_prefix("\r\n")
            .or_else(|| rest.strip_prefix('\n'))
            .unwrap_or(rest);
        rest.to_string()
    } else {
        without_legacy_eps
    };
    strip_delimited_block(&without_eps, PORTABLE_PRELUDE_START, PORTABLE_PRELUDE_END)
}

#[inline]
fn is_ident_char(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_'
}

/// Returns true if `module <name>(` appears in comment/string-stripped OpenSCAD code.
fn is_module_defined(clean: &str, name: &str) -> bool {
    let bytes = clean.as_bytes();
    let n = bytes.len();
    let kw = b"module";
    let target = name.as_bytes();
    let mut i = 0;
    while i + kw.len() < n {
        if bytes[i..].starts_with(kw)
            && (i == 0 || !is_ident_char(bytes[i - 1]))
            && bytes[i + kw.len()].is_ascii_whitespace()
        {
            let mut j = i + kw.len();
            while j < n && bytes[j].is_ascii_whitespace() {
                j += 1;
            }
            if bytes[j..].starts_with(target) {
                let mut k = j + target.len();
                if k >= n || !is_ident_char(bytes[k]) {
                    while k < n && bytes[k].is_ascii_whitespace() {
                        k += 1;
                    }
                    if k < n && bytes[k] == b'(' {
                        return true;
                    }
                }
            }
        }
        i += 1;
    }
    false
}

/// Returns true if `<name>(` is called in comment/string-stripped OpenSCAD code
/// (excluding `module <name>(` and `function <name>(` definitions).
fn is_module_called(clean: &str, name: &str) -> bool {
    let bytes = clean.as_bytes();
    let n = bytes.len();
    let target = name.as_bytes();
    let mut i = 0;
    while i + target.len() <= n {
        if bytes[i..].starts_with(target)
            && (i == 0
                || (!is_ident_char(bytes[i - 1]) && bytes[i - 1] != b'$' && bytes[i - 1] != b'.'))
            && (i + target.len() == n || !is_ident_char(bytes[i + target.len()]))
        {
            let mut j = i + target.len();
            while j < n && bytes[j].is_ascii_whitespace() {
                j += 1;
            }
            if j < n && bytes[j] == b'(' && !preceded_by_def_keyword(bytes, i) {
                return true;
            }
        }
        i += 1;
    }
    false
}

fn preceded_by_def_keyword(bytes: &[u8], pos: usize) -> bool {
    let mut end = pos;
    while end > 0 && bytes[end - 1].is_ascii_whitespace() {
        end -= 1;
    }
    let mut start = end;
    while start > 0 && is_ident_char(bytes[start - 1]) {
        start -= 1;
    }
    let word = &bytes[start..end];
    word == b"module" || word == b"function"
}

/// Returns true if top-level `<name> = ...` (at paren/bracket/brace depth 0)
/// is assigned in comment/string-stripped OpenSCAD code.
fn is_var_defined_top_level(clean: &str, name: &str) -> bool {
    let bytes = clean.as_bytes();
    let n = bytes.len();
    let target = name.as_bytes();
    let mut paren = 0usize;
    let mut bracket = 0usize;
    let mut brace = 0usize;
    let mut i = 0;

    while i < n {
        match bytes[i] {
            b'(' => paren += 1,
            b')' => paren = paren.saturating_sub(1),
            b'[' => bracket += 1,
            b']' => bracket = bracket.saturating_sub(1),
            b'{' => brace += 1,
            b'}' => brace = brace.saturating_sub(1),
            _ if paren == 0
                && bracket == 0
                && brace == 0
                && bytes[i..].starts_with(target)
                && (i == 0
                    || (!is_ident_char(bytes[i - 1])
                        && bytes[i - 1] != b'$'
                        && bytes[i - 1] != b'.'))
                && (i + target.len() == n || !is_ident_char(bytes[i + target.len()])) =>
            {
                let mut j = i + target.len();
                while j < n && bytes[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j < n && bytes[j] == b'=' && (j + 1 >= n || bytes[j + 1] != b'=') {
                    return true;
                }
            }
            _ => {}
        }
        i += 1;
    }
    false
}

#[inline]
fn skip_ws(bytes: &[u8], mut i: usize) -> usize {
    while i < bytes.len() && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    i
}

fn find_matching_delim(bytes: &[u8], open_idx: usize, open_ch: u8, close_ch: u8) -> usize {
    let mut depth = 0usize;
    let mut i = open_idx;
    while i < bytes.len() {
        if bytes[i] == open_ch {
            depth += 1;
        } else if bytes[i] == close_ch {
            depth = depth.saturating_sub(1);
            if depth == 0 {
                return i;
            }
        }
        i += 1;
    }
    bytes.len().saturating_sub(1)
}

fn next_word_is(bytes: &[u8], start: usize, kw: &[u8]) -> bool {
    let p = skip_ws(bytes, start);
    let n = bytes.len();
    p + kw.len() <= n
        && &bytes[p..p + kw.len()] == kw
        && (p + kw.len() == n || !is_ident_char(bytes[p + kw.len()]))
}

fn skip_statement_or_block(bytes: &[u8], start: usize, stop_at_comma: bool) -> usize {
    let n = bytes.len();
    let p = skip_ws(bytes, start);
    if p >= n {
        return n;
    }
    if bytes[p] == b'{' {
        return find_matching_delim(bytes, p, b'{', b'}')
            .saturating_add(1)
            .min(n);
    }
    let mut dp = 0usize;
    let mut db = 0usize;
    let mut dc = 0usize;
    let mut i = p;
    while i < n {
        match bytes[i] {
            b'(' => dp += 1,
            b')' => {
                if dp == 0 {
                    return i;
                }
                dp -= 1;
            }
            b'[' => db += 1,
            b']' => {
                if db == 0 {
                    return i;
                }
                db -= 1;
            }
            b'{' => dc += 1,
            b'}' => {
                if dc == 0 {
                    return i;
                }
                dc -= 1;
                if dc == 0 && dp == 0 && db == 0 && !next_word_is(bytes, i + 1, b"else") {
                    return i + 1;
                }
            }
            b';' if dp == 0 && db == 0 && dc == 0 => {
                if !next_word_is(bytes, i + 1, b"else") {
                    return i + 1;
                }
            }
            b',' if stop_at_comma && dp == 0 && db == 0 && dc == 0 => return i,
            _ => {}
        }
        i += 1;
    }
    n
}

/// Returns `Some((bind_offset, rhs_range))` if a parameter or `let`/`for` binding list
/// binds `target` at top level of the list, giving the byte offset of that binding and
/// (when `target = <rhs>` is present) the byte range of its RHS initializer expression
/// evaluated in the outer scope.
fn find_binding_in_list(
    list_bytes: &[u8],
    target: &[u8],
    require_eq: bool,
) -> Option<(usize, Option<(usize, usize)>)> {
    let n = list_bytes.len();
    let mut dp = 0usize;
    let mut db = 0usize;
    let mut dc = 0usize;
    let mut i = 0usize;
    let mut at_item_start = true;

    while i < n {
        if dp == 0 && db == 0 && dc == 0 && at_item_start {
            i = skip_ws(list_bytes, i);
            if i >= n {
                break;
            }
            if is_ident_char(list_bytes[i]) && !list_bytes[i].is_ascii_digit() {
                let start = i;
                while i < n && is_ident_char(list_bytes[i]) {
                    i += 1;
                }
                let word = &list_bytes[start..i];
                let after_ws = skip_ws(list_bytes, i);
                let has_eq = after_ws < n
                    && list_bytes[after_ws] == b'='
                    && (after_ws + 1 >= n || list_bytes[after_ws + 1] != b'=');
                if word == target && (!require_eq || has_eq) {
                    let rhs_range = if has_eq {
                        let rhs_start = after_ws + 1;
                        let mut r = rhs_start;
                        let (mut rdp, mut rdb, mut rdc) = (0usize, 0usize, 0usize);
                        while r < n {
                            match list_bytes[r] {
                                b'(' => rdp += 1,
                                b')' => rdp = rdp.saturating_sub(1),
                                b'[' => rdb += 1,
                                b']' => rdb = rdb.saturating_sub(1),
                                b'{' => rdc += 1,
                                b'}' => rdc = rdc.saturating_sub(1),
                                b',' | b';' if rdp == 0 && rdb == 0 && rdc == 0 => break,
                                _ => {}
                            }
                            r += 1;
                        }
                        Some((rhs_start, r))
                    } else {
                        None
                    };
                    return Some((start, rhs_range));
                }
                at_item_start = false;
                continue;
            }
            at_item_start = false;
        }

        match list_bytes[i] {
            b'(' => dp += 1,
            b')' => dp = dp.saturating_sub(1),
            b'[' => db += 1,
            b']' => db = db.saturating_sub(1),
            b'{' => dc += 1,
            b'}' => dc = dc.saturating_sub(1),
            b',' | b';' if dp == 0 && db == 0 && dc == 0 => {
                at_item_start = true;
            }
            _ => {}
        }
        i += 1;
    }
    None
}

/// Returns true if `<name>` is referenced as a free expression (not LHS of `=`,
/// not a module/function definition or named argument, and not shadowed by
/// module/function parameters, `let()`/`for()` bindings, or local block assignments)
/// in comment/string-stripped code.
fn is_var_used(clean: &str, name: &str) -> bool {
    let bytes = clean.as_bytes();
    let n = bytes.len();
    let target = name.as_bytes();
    let mut brace_depth = 0usize;
    let mut paren_depth = 0usize;
    let mut bracket_depth = 0usize;
    let mut local_var_depths: Vec<usize> = Vec::new();
    let mut i = 0usize;

    while i < n {
        match bytes[i] {
            b'{' => {
                brace_depth += 1;
                i += 1;
                continue;
            }
            b'}' => {
                brace_depth = brace_depth.saturating_sub(1);
                while local_var_depths.last().is_some_and(|&d| d > brace_depth) {
                    local_var_depths.pop();
                }
                i += 1;
                continue;
            }
            b'(' => {
                paren_depth += 1;
                i += 1;
                continue;
            }
            b')' => {
                paren_depth = paren_depth.saturating_sub(1);
                i += 1;
                continue;
            }
            b'[' => {
                bracket_depth += 1;
                i += 1;
                continue;
            }
            b']' => {
                bracket_depth = bracket_depth.saturating_sub(1);
                i += 1;
                continue;
            }
            _ => {}
        }

        let valid_start = is_ident_char(bytes[i])
            && !bytes[i].is_ascii_digit()
            && (i == 0
                || (!is_ident_char(bytes[i - 1]) && bytes[i - 1] != b'$' && bytes[i - 1] != b'.'));

        if !valid_start {
            i += 1;
            continue;
        }

        let mut end = i + 1;
        while end < n && is_ident_char(bytes[end]) {
            end += 1;
        }
        let word = &bytes[i..end];

        if word == b"module" || word == b"function" {
            let p_name = skip_ws(bytes, end);
            let mut p_after_name = p_name;
            while p_after_name < n && is_ident_char(bytes[p_after_name]) {
                p_after_name += 1;
            }
            let p_open = skip_ws(bytes, p_after_name);
            if p_open < n && bytes[p_open] == b'(' {
                let p_close = find_matching_delim(bytes, p_open, b'(', b')');
                let param_slice = &bytes[p_open + 1..p_close];
                if let Some((bind_off, rhs_range)) =
                    find_binding_in_list(param_slice, target, false)
                {
                    if local_var_depths.is_empty() {
                        let prefix = std::str::from_utf8(&param_slice[..bind_off]).unwrap_or("");
                        if is_var_used(prefix, name) {
                            return true;
                        }
                        if let Some((rs, re)) = rhs_range {
                            let rhs = std::str::from_utf8(&param_slice[rs..re]).unwrap_or("");
                            if is_var_used(rhs, name) {
                                return true;
                            }
                        }
                    }
                    let after_body = skip_statement_or_block(bytes, p_close + 1, false);
                    i = after_body.max(end);
                    continue;
                }
            }
            i = end;
            continue;
        }

        if word == b"let" || word == b"for" {
            let p_open = skip_ws(bytes, end);
            if p_open < n && bytes[p_open] == b'(' {
                let p_close = find_matching_delim(bytes, p_open, b'(', b')');
                let bind_slice = &bytes[p_open + 1..p_close];
                if let Some((bind_off, rhs_range)) = find_binding_in_list(bind_slice, target, true)
                {
                    if local_var_depths.is_empty() {
                        let prefix = std::str::from_utf8(&bind_slice[..bind_off]).unwrap_or("");
                        if is_var_used(prefix, name) {
                            return true;
                        }
                        if let Some((rs, re)) = rhs_range {
                            let rhs = std::str::from_utf8(&bind_slice[rs..re]).unwrap_or("");
                            if is_var_used(rhs, name) {
                                return true;
                            }
                        }
                    }
                    let after_body = skip_statement_or_block(bytes, p_close + 1, true);
                    i = after_body.max(end);
                    continue;
                }
            }
            i = end;
            continue;
        }

        if word == target {
            let j = skip_ws(bytes, end);
            let is_assign = j < n && bytes[j] == b'=' && (j + 1 >= n || bytes[j + 1] != b'=');
            if is_assign {
                if brace_depth > 0 && paren_depth == 0 && bracket_depth == 0 {
                    local_var_depths.push(brace_depth);
                }
            } else if !preceded_by_def_keyword(bytes, i) && local_var_depths.is_empty() {
                return true;
            }
        }

        i = end;
    }
    false
}

/// Return the list of `agent_prelude.scad` symbols (`eps`, `part`, `through_hole`, `pocket`)
/// that are used as free symbols in `src` without a local/file definition.
#[allow(dead_code)]
pub fn missing_portable_prelude_symbols(src: &str) -> Vec<&'static str> {
    let clean = strip_comments(src, true);
    missing_portable_prelude_symbols_in_clean(&clean)
}

fn missing_portable_prelude_symbols_in_clean(clean: &str) -> Vec<&'static str> {
    let mut missing = Vec::new();
    if is_var_used(clean, "eps") && !is_var_defined_top_level(clean, "eps") {
        missing.push("eps");
    }
    if is_module_called(clean, "part") && !is_module_defined(clean, "part") {
        missing.push("part");
    }
    if is_module_called(clean, "through_hole") && !is_module_defined(clean, "through_hole") {
        missing.push("through_hole");
    }
    if is_module_called(clean, "pocket") && !is_module_defined(clean, "pocket") {
        missing.push("pocket");
    }
    missing
}

/// Idempotently sync standalone portable prelude definitions (`/* [Hidden] */ eps`
/// and bottom `module` stubs) into an on-disk `.scad` file so it opens directly
/// in OpenSCAD GUI. Returns `(canonical_path, updated)`.
pub fn sync_file_portable_prelude(path: &Path) -> Result<(PathBuf, bool), String> {
    let canon = std::fs::canonicalize(path)
        .map_err(|e| format!("OpenSCAD source file '{}' not found: {e}", path.display()))?;
    let _ = validate_openscad_include_path(&canon)?;
    let raw_src = std::fs::read_to_string(&canon)
        .map_err(|e| format!("Failed to read OpenSCAD source '{}': {e}", canon.display()))?;
    let synced = sync_portable_prelude_in_source(&raw_src);
    if synced != raw_src {
        std::fs::write(&canon, &synced)
            .map_err(|e| format!("Failed to write OpenSCAD source '{}': {e}", canon.display()))?;
        Ok((canon, true))
    } else {
        Ok((canon, false))
    }
}

/// Idempotently sync standalone portable prelude definitions for `agent_prelude.scad`
/// symbols (`eps`, `part`, `through_hole`, `pocket`) that `src` actually uses and
/// does not already define.
/// - `eps = 0.02;` is placed at the top inside `/* [Hidden] */ ... /* [Global] */`
///   when needed so top-level variable assignments (`x = base + eps;`) see it in
///   declaration order without hiding user Customizer tabs below.
/// - Module stubs (`part`, `through_hole`, `pocket`) are placed at the bottom so
///   Customizer parameters at the top remain uninterrupted.
pub fn sync_portable_prelude_in_source(src: &str) -> String {
    let body = strip_portable_prelude_block(src);
    let clean = strip_comments(&body, true);

    let need_eps = is_var_used(&clean, "eps") && !is_var_defined_top_level(&clean, "eps");
    let mut module_defs: Vec<&'static str> = Vec::new();
    if is_module_called(&clean, "part") && !is_module_defined(&clean, "part") {
        module_defs.push("module part(name, color=undef) { children(); }");
    }
    if is_module_called(&clean, "through_hole") && !is_module_defined(&clean, "through_hole") {
        module_defs.push(
            "module through_hole(d, h, at = [0, 0, 0]) { translate([at[0], at[1], at[2] - 0.02]) cylinder(d = d, h = h + 0.04, center = false); }",
        );
    }
    if is_module_called(&clean, "pocket") && !is_module_defined(&clean, "pocket") {
        module_defs.push(
            "module pocket(size, at = [0, 0, 0], center_xy = true) { translate(at) translate([center_xy ? -size[0]/2 : 0, center_xy ? -size[1]/2 : 0, 0]) cube([size[0], size[1], size[2] + 0.02], center = false); }",
        );
    }

    if !need_eps && module_defs.is_empty() {
        return body;
    }

    let mut out = String::with_capacity(body.len() + 256);
    if need_eps {
        out.push_str(PORTABLE_EPS_LINE);
        out.push('\n');
    }
    if !body.is_empty() {
        out.push_str(&body);
    }
    if !module_defs.is_empty() {
        if !out.is_empty() {
            if !out.ends_with('\n') {
                out.push('\n');
            }
            // Always emit exactly one separator blank line so `strip_delimited_block`
            // (which removes one preceding blank line) makes `sync` strictly idempotent
            // even when user code ends with multiple trailing blank lines.
            out.push('\n');
        }
        out.push_str(PORTABLE_PRELUDE_START);
        out.push('\n');
        for def in module_defs {
            out.push_str(def);
            out.push('\n');
        }
        out.push_str(PORTABLE_PRELUDE_END);
        out.push('\n');
    }
    out
}

/// Returns true if any of `$fn`, `$fa`, or `$fs` is assigned at top-level
/// (depth 0) outside comments/strings. Call-site kwargs like `cylinder(..., $fn=6)`
/// or block-local overrides do not suppress global `$fn=48` defaulting.
#[cfg_attr(not(test), allow(dead_code))]
pub fn has_resolution_setting(src: &str) -> bool {
    let clean = strip_comments(src, true);
    has_resolution_setting_in_clean(&clean)
}

pub fn has_resolution_setting_in_clean(clean: &str) -> bool {
    let bytes = clean.as_bytes();
    let n = bytes.len();
    let mut paren = 0usize;
    let mut bracket = 0usize;
    let mut brace = 0usize;
    let mut i = 0;
    while i < n {
        match bytes[i] {
            b'(' => paren += 1,
            b')' => paren = paren.saturating_sub(1),
            b'[' => bracket += 1,
            b']' => bracket = bracket.saturating_sub(1),
            b'{' => brace += 1,
            b'}' => brace = brace.saturating_sub(1),
            b'$' if paren == 0 && bracket == 0 && brace == 0 && i + 3 <= n => {
                let tag = &bytes[i + 1..i + 3];
                if tag == b"fn" || tag == b"fa" || tag == b"fs" {
                    let mut j = i + 3;
                    // Ensure not part of a longer identifier like `$fn_override`
                    if j < n && (bytes[j].is_ascii_alphanumeric() || bytes[j] == b'_') {
                        i += 1;
                        continue;
                    }
                    while j < n && bytes[j].is_ascii_whitespace() {
                        j += 1;
                    }
                    if j < n && bytes[j] == b'=' && (j + 1 >= n || bytes[j + 1] != b'=') {
                        return true;
                    }
                }
            }
            _ => {}
        }
        i += 1;
    }
    false
}

/// Returns true if `$t` (OpenSCAD animation parameter) appears outside comments/strings.
pub fn uses_dollar_t_in_clean(clean: &str) -> bool {
    let bytes = clean.as_bytes();
    let n = bytes.len();
    let mut i = 0;
    while i + 1 < n {
        if bytes[i] == b'$' && bytes[i + 1] == b't' {
            let prev_ok = i == 0 || (!is_ident_char(bytes[i - 1]) && bytes[i - 1] != b'$');
            let next_ok = i + 2 == n || !is_ident_char(bytes[i + 2]);
            if prev_ok && next_ok {
                return true;
            }
        }
        i += 1;
    }
    false
}

/// Returns true if source references `BOSL2/` outside comments and string literals.
pub fn references_bosl2(src: &str) -> bool {
    if !src.contains("BOSL2/") {
        return false;
    }
    let clean = strip_comments(src, true);
    clean.contains("BOSL2/")
}

/// Search OpenSCAD library paths for a `BOSL2` directory.
pub fn find_bosl2_dir() -> Option<PathBuf> {
    let mut candidates = Vec::new();
    if let Ok(env_paths) = std::env::var("OPENSCADPATH") {
        let sep = if cfg!(windows) { ';' } else { ':' };
        for dir in env_paths.split(sep).filter(|s| !s.is_empty()) {
            candidates.push(PathBuf::from(dir).join("BOSL2"));
        }
    }
    if let Ok(home) = std::env::var("HOME") {
        candidates.push(
            PathBuf::from(&home)
                .join(".local")
                .join("share")
                .join("OpenSCAD")
                .join("libraries")
                .join("BOSL2"),
        );
        candidates.push(
            PathBuf::from(&home)
                .join("Documents")
                .join("OpenSCAD")
                .join("libraries")
                .join("BOSL2"),
        );
    }
    if let Ok(profile) = std::env::var("USERPROFILE") {
        candidates.push(
            PathBuf::from(&profile)
                .join("Documents")
                .join("OpenSCAD")
                .join("libraries")
                .join("BOSL2"),
        );
    }
    candidates.push(PathBuf::from("/usr/share/openscad/libraries/BOSL2"));
    candidates.push(PathBuf::from("/usr/local/share/openscad/libraries/BOSL2"));

    candidates
        .into_iter()
        .find(|p| p.join("std.scad").is_file())
}

/// Return the default OS-appropriate OpenSCAD library path for BOSL2:
/// - Linux:   `~/.local/share/OpenSCAD/libraries/BOSL2`
/// - macOS:   `~/Documents/OpenSCAD/libraries/BOSL2`
/// - Windows: `%USERPROFILE%\Documents\OpenSCAD\libraries\BOSL2`
pub fn default_bosl2_install_dir() -> Result<PathBuf, String> {
    if cfg!(target_os = "windows") {
        let profile = std::env::var("USERPROFILE")
            .or_else(|_| std::env::var("HOME"))
            .map_err(|_| "Cannot determine home directory (%USERPROFILE% not set)".to_string())?;
        Ok(PathBuf::from(profile)
            .join("Documents")
            .join("OpenSCAD")
            .join("libraries")
            .join("BOSL2"))
    } else if cfg!(target_os = "macos") {
        let home = std::env::var("HOME")
            .map_err(|_| "Cannot determine home directory ($HOME not set)".to_string())?;
        Ok(PathBuf::from(home)
            .join("Documents")
            .join("OpenSCAD")
            .join("libraries")
            .join("BOSL2"))
    } else {
        let home = std::env::var("HOME")
            .map_err(|_| "Cannot determine home directory ($HOME not set)".to_string())?;
        Ok(PathBuf::from(home)
            .join(".local")
            .join("share")
            .join("OpenSCAD")
            .join("libraries")
            .join("BOSL2"))
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Bosl2InstallStatus {
    AlreadyInstalled(PathBuf),
    Installed(PathBuf),
}

const DEFAULT_BOSL2_GIT_URL: &str = "https://github.com/BelfrySCAD/BOSL2.git";
const DEFAULT_BOSL2_TARBALL_URL: &str =
    "https://github.com/BelfrySCAD/BOSL2/archive/refs/heads/master.tar.gz";

/// Actionable 1-line error returned when a model includes `BOSL2/` without BOSL2 installed.
pub fn missing_bosl2_error() -> String {
    "BOSL2 is not installed — run `scad-mcp install-bosl2` to install it, or remove `include <BOSL2/...>` and use standard OpenSCAD primitives.".to_string()
}

/// Clone or unpack `BelfrySCAD/BOSL2` into the OS-appropriate OpenSCAD libraries directory
/// (or an explicit `target_override`). Uses a staging directory so failed downloads never
/// leave behind a broken installation.
pub fn install_bosl2(
    target_override: Option<&Path>,
    force: bool,
) -> Result<Bosl2InstallStatus, String> {
    install_bosl2_from(target_override, None, force)
}

struct StagingDirGuard(PathBuf);

impl Drop for StagingDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn create_exclusive_staging_root(parent: &Path) -> Result<StagingDirGuard, String> {
    let pid = std::process::id();
    for _ in 0..64 {
        let seq = STAGING_COUNTER.fetch_add(1, Ordering::Relaxed);
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let dir = parent.join(format!(".bosl2-stage-{pid}-{nanos:x}-{seq}"));
        match std::fs::create_dir(&dir) {
            Ok(()) => return Ok(StagingDirGuard(dir)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => {
                return Err(format!(
                    "Failed to create staging directory '{}': {e}",
                    dir.display()
                ));
            }
        }
    }
    Err("Failed to create unique staging directory after 64 attempts".to_string())
}

fn dir_is_non_empty(dir: &Path) -> bool {
    std::fs::read_dir(dir)
        .map(|mut it| it.next().is_some())
        .unwrap_or(false)
}

fn resolve_bosl2_target(raw_override: Option<&Path>, force: bool) -> Result<PathBuf, String> {
    let Some(raw) = raw_override else {
        return default_bosl2_install_dir();
    };
    if raw.as_os_str().is_empty() {
        return Err("Target directory path must not be empty".to_string());
    }
    let abs = if raw.is_relative() {
        let cwd = std::env::current_dir()
            .map_err(|e| format!("Failed to determine current working directory: {e}"))?;
        cwd.join(raw)
    } else {
        raw.to_path_buf()
    };

    let ends_in_bosl2 = abs
        .file_name()
        .and_then(|n| n.to_str())
        .is_some_and(|n| n.eq_ignore_ascii_case("BOSL2"));
    let has_std_scad = abs.join("std.scad").is_file();

    if ends_in_bosl2 || has_std_scad {
        return Ok(abs);
    }

    if let Ok(meta) = std::fs::symlink_metadata(&abs) {
        if !meta.is_dir() {
            return Err(format!(
                "Invalid BOSL2 target path '{}': exists and is not a directory",
                abs.display()
            ));
        }
        let sub_bosl2 = abs.join("BOSL2");
        if !force && !sub_bosl2.join("std.scad").is_file() && dir_is_non_empty(&abs) {
            return Err(format!(
                "Refusing to modify existing non-empty directory '{}' without --force (pass --force to install into '{}', or target '{}/BOSL2' directly)",
                abs.display(),
                sub_bosl2.display(),
                abs.display()
            ));
        }
        return Ok(sub_bosl2);
    }

    Ok(abs.join("BOSL2"))
}

pub fn install_bosl2_from(
    target_override: Option<&Path>,
    repo_override: Option<&str>,
    force: bool,
) -> Result<Bosl2InstallStatus, String> {
    let target = resolve_bosl2_target(target_override, force)?;

    if target.join("std.scad").is_file() && !force {
        return Ok(Bosl2InstallStatus::AlreadyInstalled(target));
    }

    if !force && std::fs::symlink_metadata(&target).is_ok() {
        return Err(format!(
            "Refusing to overwrite existing '{}' without --force (does not appear to be a BOSL2 installation: missing std.scad)",
            target.display()
        ));
    }

    // Even with --force, refuse to delete an existing non-empty directory that does not
    // look like BOSL2 (missing std.scad and not named BOSL2).
    if let Ok(meta) = std::fs::symlink_metadata(&target) {
        if meta.is_dir() {
            let is_bosl2_name = target
                .file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.eq_ignore_ascii_case("BOSL2"));
            if !target.join("std.scad").is_file() && !is_bosl2_name && dir_is_non_empty(&target) {
                return Err(format!(
                    "Refusing to delete existing non-empty directory '{}': missing std.scad and not named BOSL2",
                    target.display()
                ));
            }
        }
    }

    let parent = target
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .ok_or_else(|| format!("Invalid BOSL2 target path '{}'", target.display()))?;
    std::fs::create_dir_all(parent)
        .map_err(|e| format!("Failed to create directory '{}': {e}", parent.display()))?;

    let stage_guard = create_exclusive_staging_root(parent)?;
    let staging = stage_guard.0.join("BOSL2");

    let repo_url = repo_override
        .map(str::to_string)
        .or_else(|| {
            std::env::var("SCAD_MCP_BOSL2_REPO")
                .ok()
                .filter(|s| !s.trim().is_empty())
        })
        .unwrap_or_else(|| DEFAULT_BOSL2_GIT_URL.to_string());

    fetch_bosl2_into(&repo_url, &staging)?;

    if !staging.join("std.scad").is_file() {
        return Err(format!(
            "Downloaded BOSL2 from '{repo_url}' is missing std.scad"
        ));
    }

    if let Ok(meta) = std::fs::symlink_metadata(&target) {
        if meta.is_dir() {
            std::fs::remove_dir_all(&target)
                .map_err(|e| format!("Failed to replace existing '{}': {e}", target.display()))?;
        } else {
            std::fs::remove_file(&target)
                .map_err(|e| format!("Failed to replace existing '{}': {e}", target.display()))?;
        }
    }
    std::fs::rename(&staging, &target)
        .map_err(|e| format!("Failed to move BOSL2 into '{}': {e}", target.display()))?;

    Ok(Bosl2InstallStatus::Installed(target))
}

fn fetch_bosl2_into(repo_url: &str, staging: &Path) -> Result<(), String> {
    use std::process::Command;

    match Command::new("git")
        .arg("clone")
        .arg("--depth")
        .arg("1")
        .arg(repo_url)
        .arg(staging)
        .output()
    {
        Ok(out) if out.status.success() => return Ok(()),
        Ok(out) => {
            let stderr = String::from_utf8_lossy(&out.stderr);
            return Err(format!("git clone BOSL2 failed: {}", stderr.trim()));
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            // Fall through to tarball download when git is not installed
        }
        Err(e) => return Err(format!("Failed to invoke git: {e}")),
    }

    if cfg!(windows) {
        return Err(
            "git was not found on PATH. Install git (or unpack BelfrySCAD/BOSL2 into Documents\\OpenSCAD\\libraries\\BOSL2)."
                .to_string(),
        );
    }

    std::fs::create_dir_all(staging)
        .map_err(|e| format!("Failed to create staging dir '{}': {e}", staging.display()))?;
    let out = Command::new("sh")
        .arg("-c")
        .arg("curl -fsSL \"$1\" | tar -xz --strip-components=1 -C \"$2\"")
        .arg("_")
        .arg(DEFAULT_BOSL2_TARBALL_URL)
        .arg(staging)
        .output()
        .map_err(|e| format!("git not found and curl/tar fallback failed to start: {e}"))?;
    if !out.status.success() {
        let stderr = String::from_utf8_lossy(&out.stderr);
        return Err(format!(
            "git not found and curl/tar BOSL2 download failed: {}",
            stderr.trim()
        ));
    }
    Ok(())
}

fn validate_openscad_include_path(p: &Path) -> Result<String, String> {
    let s = openscad_include_path(p);
    if s.contains('>') || s.contains('\n') || s.contains('\r') {
        return Err(format!(
            "Unsupported OpenSCAD source path '{}': path cannot contain '>', newline, or carriage return",
            p.display()
        ));
    }
    Ok(s)
}

#[cfg_attr(not(test), allow(dead_code))]
pub fn prepare_driver(input: &SourceInput, temp_dir: &Path) -> Result<PreparedDriver, String> {
    prepare_driver_with_options(input, temp_dir, &CompileOptions::default())
}

pub fn prepare_driver_with_options(
    input: &SourceInput,
    temp_dir: &Path,
    opts: &CompileOptions,
) -> Result<PreparedDriver, String> {
    let mut lint_notes = Vec::new();
    let mut cached_clean_blank: Option<String> = None;

    let (user_source, user_path, model_key, is_inline, base_dir) = match input {
        SourceInput::Code(code) => {
            let model_path = temp_dir.join("model.scad");
            std::fs::write(&model_path, code)
                .map_err(|e| format!("Failed to write inline model: {e}"))?;
            (code.clone(), model_path, "<inline>".to_string(), true, None)
        }
        SourceInput::File(path) => {
            let canon = std::fs::canonicalize(path)
                .map_err(|e| format!("OpenSCAD source file '{}' not found: {e}", path.display()))?;
            let _ = validate_openscad_include_path(&canon)?;
            let raw_src = std::fs::read_to_string(&canon).map_err(|e| {
                format!("Failed to read OpenSCAD source '{}': {e}", canon.display())
            })?;
            // Keep source files strictly read-only during eval/section/export.
            // If the file uses undefined prelude symbols, emit a 1-line NOTE suggesting `scad-mcp sync`.
            let clean_orig = strip_comments(&raw_src, true);
            let synced = sync_portable_prelude_in_source(&raw_src);
            if synced != raw_src {
                let fname = canon
                    .file_name()
                    .and_then(|n| n.to_str())
                    .unwrap_or("file.scad");
                let missing = missing_portable_prelude_symbols_in_clean(&clean_orig);
                if missing.is_empty() {
                    lint_notes.push(format!(
                        "portable prelude block in {fname} is out of date; run `scad-mcp sync {fname}` to update standalone OpenSCAD GUI definitions"
                    ));
                } else {
                    lint_notes.push(format!(
                        "GUI sync: run `scad-mcp sync {fname}` (uses {})",
                        missing.join(", ")
                    ));
                }
            }
            cached_clean_blank = Some(clean_orig);
            let key = canon.to_string_lossy().into_owned();
            let parent = canon.parent().map(Path::to_path_buf);
            (raw_src, canon, key, false, parent)
        }
    };

    // Verify BOSL2 availability if referenced
    if references_bosl2(&user_source) && find_bosl2_dir().is_none() {
        return Err(missing_bosl2_error());
    }

    // Scan and hash model key + source contents + local dependencies + compile options
    // in a single pass so included `$fn`/`$fa`/`$fs` settings and transitive `$t` usage
    // are both respected before generating `driver.scad`.
    let dep_scan = scan_and_hash_model_source(&model_key, &user_source, base_dir.as_deref(), opts);

    let clean_blank = cached_clean_blank.unwrap_or_else(|| strip_comments(&user_source, true));
    let fn_defaulted = !has_resolution_setting_in_clean(&clean_blank)
        && !dep_scan.dep_has_resolution
        && !opts.sets_resolution();
    if fn_defaulted {
        lint_notes.push("defaulted $fn=48 (none of $fn/$fa/$fs set)".to_string());
    }
    let uses_dollar_t = uses_dollar_t_in_clean(&clean_blank) || dep_scan.dep_uses_dollar_t;

    // Write embedded prelude & trailing part() override into the temp dir.
    // Including `scad_mcp_prelude.scad` BEFORE user code provides defaults while letting
    // custom user assignments (like `eps`) win; including `scad_mcp_part_override.scad`
    // AFTER user code ensures `part()` discovery/filtering overrides any portable
    // `module part(name) { children(); }` stub in the user file (OpenSCAD: last module wins).
    let prelude_path = temp_dir.join("scad_mcp_prelude.scad");
    std::fs::write(&prelude_path, AGENT_PRELUDE)
        .map_err(|e| format!("Failed to write prelude: {e}"))?;

    let part_override_path = temp_dir.join("scad_mcp_part_override.scad");
    std::fs::write(&part_override_path, PART_OVERRIDE_SCAD)
        .map_err(|e| format!("Failed to write part override: {e}"))?;

    let prelude_inc = validate_openscad_include_path(&prelude_path)?;
    let user_inc = validate_openscad_include_path(&user_path)?;
    let override_inc = validate_openscad_include_path(&part_override_path)?;

    let mut driver_src = String::new();
    if fn_defaulted {
        driver_src.push_str("$fn = 48;\n");
    }
    driver_src.push_str(&format!("include <{prelude_inc}>\n"));
    driver_src.push_str(&format!("include <{user_inc}>\n"));
    driver_src.push_str(&format!("include <{override_inc}>\n"));

    let driver_path = temp_dir.join("driver.scad");
    std::fs::write(&driver_path, &driver_src)
        .map_err(|e| format!("Failed to write driver wrapper: {e}"))?;

    let source_hash = dep_scan.hash;

    Ok(PreparedDriver {
        driver_path,
        user_path,
        model_key,
        is_inline,
        fn_defaulted,
        uses_dollar_t,
        prelude_inc,
        user_inc,
        override_inc,
        source_hash,
        lint_notes,
    })
}

/// Compute a fast content hash for `SourceInput` (including local `include`/`use`/`import`
/// dependencies) without spawning OpenSCAD, enabling `< 1 ms` cache hits when `section`
/// follows `eval`. Returns `Ok(None)` if dependencies cannot be statically resolved.
#[allow(dead_code)]
pub fn compute_source_hash(input: &SourceInput) -> Result<Option<u64>, String> {
    compute_source_hash_with_options(input, &CompileOptions::default())
}

pub fn compute_source_hash_with_options(
    input: &SourceInput,
    opts: &CompileOptions,
) -> Result<Option<u64>, String> {
    match input {
        SourceInput::Code(code) => Ok(hash_model_source_with_options("<inline>", code, None, opts)),
        SourceInput::File(path) => {
            let canon = std::fs::canonicalize(path)
                .map_err(|e| format!("OpenSCAD source file '{}' not found: {e}", path.display()))?;
            let src = std::fs::read_to_string(&canon).map_err(|e| {
                format!("Failed to read OpenSCAD source '{}': {e}", canon.display())
            })?;
            let key = canon.to_string_lossy();
            Ok(hash_model_source_with_options(
                &key,
                &src,
                canon.parent(),
                opts,
            ))
        }
    }
}

struct DepScan {
    hash: Option<u64>,
    dep_has_resolution: bool,
    dep_uses_dollar_t: bool,
}

fn hash_model_source_with_options(
    model_key: &str,
    user_source: &str,
    base_dir: Option<&Path>,
    opts: &CompileOptions,
) -> Option<u64> {
    scan_and_hash_model_source(model_key, user_source, base_dir, opts).hash
}

fn scan_and_hash_model_source(
    model_key: &str,
    user_source: &str,
    base_dir: Option<&Path>,
    opts: &CompileOptions,
) -> DepScan {
    let mut hash_input = Vec::with_capacity(model_key.len() + 1 + user_source.len() + 64);
    hash_input.extend_from_slice(model_key.as_bytes());
    hash_input.push(0);
    hash_input.extend_from_slice(user_source.as_bytes());
    opts.write_hash_bytes(&mut hash_input);
    let bin = std::env::var("OPENSCAD_BIN")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "openscad".to_string());
    hash_input.push(0x1c);
    hash_input.extend_from_slice(bin.as_bytes());
    if let Ok(oscad_path) = std::env::var("OPENSCADPATH") {
        hash_input.push(0x1d);
        hash_input.extend_from_slice(oscad_path.as_bytes());
    }
    let mut visited = HashSet::new();
    let mut dep_has_resolution = false;
    let mut dep_uses_dollar_t = false;
    let all_resolved = hash_scad_dependencies(
        user_source,
        base_dir,
        &mut visited,
        0,
        true,
        &mut hash_input,
        &mut dep_has_resolution,
        &mut dep_uses_dollar_t,
    );
    DepScan {
        hash: all_resolved.then(|| content_hash(&hash_input)),
        dep_has_resolution,
        dep_uses_dollar_t,
    }
}

#[allow(clippy::too_many_arguments)]
fn hash_scad_dependencies(
    src: &str,
    base_dir: Option<&Path>,
    visited: &mut HashSet<PathBuf>,
    depth: usize,
    inherit_vars: bool,
    hash_buf: &mut Vec<u8>,
    dep_has_resolution: &mut bool,
    dep_uses_dollar_t: &mut bool,
) -> bool {
    if depth > 16 {
        return false;
    }
    let clean = strip_comments(src, false);
    let bytes = clean.as_bytes();
    let n = bytes.len();
    let mut i = 0usize;
    let mut all_resolved = true;

    while i < n {
        if bytes[i] == b'"' {
            i += 1;
            while i < n && bytes[i] != b'"' {
                if bytes[i] == b'\\' && i + 1 < n {
                    i += 2;
                } else {
                    i += 1;
                }
            }
            if i < n {
                i += 1;
            }
            continue;
        }

        let valid_start = is_ident_char(bytes[i])
            && !bytes[i].is_ascii_digit()
            && (i == 0 || (!is_ident_char(bytes[i - 1]) && bytes[i - 1] != b'$'));
        if !valid_start {
            i += 1;
            continue;
        }

        let mut end = i + 1;
        while end < n && is_ident_char(bytes[end]) {
            end += 1;
        }
        let word = &bytes[i..end];

        if word == b"include" || word == b"use" {
            let is_include = word == b"include";
            let p = skip_ws(bytes, end);
            if p < n && bytes[p] == b'<' {
                if let Some(rel_close) = bytes[p + 1..].iter().position(|&b| b == b'>') {
                    let close = p + 1 + rel_close;
                    let rel_path = std::str::from_utf8(&bytes[p + 1..close])
                        .unwrap_or("")
                        .trim();
                    i = close + 1;
                    if rel_path.starts_with("BOSL2/") {
                        continue;
                    }
                    let Some(resolved) = resolve_scad_dep_path(rel_path, base_dir) else {
                        all_resolved = false;
                        continue;
                    };
                    let child_inherit = inherit_vars && is_include;
                    if visited.insert(resolved.clone()) {
                        let Ok(dep_src) = std::fs::read_to_string(&resolved) else {
                            all_resolved = false;
                            continue;
                        };
                        let dep_clean = strip_comments(&dep_src, true);
                        if child_inherit && has_resolution_setting_in_clean(&dep_clean) {
                            *dep_has_resolution = true;
                        }
                        if uses_dollar_t_in_clean(&dep_clean) {
                            *dep_uses_dollar_t = true;
                        }
                        hash_buf.push(0xFE);
                        hash_buf.extend_from_slice(resolved.to_string_lossy().as_bytes());
                        hash_buf.push(0);
                        hash_buf.extend_from_slice(dep_src.as_bytes());
                        if !hash_scad_dependencies(
                            &dep_src,
                            resolved.parent(),
                            visited,
                            depth + 1,
                            child_inherit,
                            hash_buf,
                            dep_has_resolution,
                            dep_uses_dollar_t,
                        ) {
                            all_resolved = false;
                        }
                    } else if child_inherit && !*dep_has_resolution {
                        if let Ok(dep_src) = std::fs::read_to_string(&resolved) {
                            let dep_clean = strip_comments(&dep_src, true);
                            if has_resolution_setting_in_clean(&dep_clean) {
                                *dep_has_resolution = true;
                            }
                        }
                    }
                    continue;
                }
            }
        } else if word == b"import" || word == b"surface" {
            let p = skip_ws(bytes, end);
            if p < n && bytes[p] == b'(' {
                let close = find_matching_delim(bytes, p, b'(', b')');
                let args_str = std::str::from_utf8(&bytes[p + 1..close]).unwrap_or("");
                let Some(rel_path) = extract_import_literal_path(args_str) else {
                    all_resolved = false;
                    i = close + 1;
                    continue;
                };
                let Some(resolved) = resolve_scad_dep_path(&rel_path, base_dir) else {
                    all_resolved = false;
                    i = close + 1;
                    continue;
                };
                let Ok(meta) = std::fs::metadata(&resolved) else {
                    all_resolved = false;
                    i = close + 1;
                    continue;
                };
                hash_buf.push(0xFD);
                hash_buf.extend_from_slice(resolved.to_string_lossy().as_bytes());
                hash_buf.extend_from_slice(&meta.len().to_le_bytes());
                if let Ok(mtime) = meta.modified() {
                    if let Ok(dur) = mtime.duration_since(std::time::UNIX_EPOCH) {
                        hash_buf.extend_from_slice(&dur.as_nanos().to_le_bytes());
                    }
                }
                if meta.len() <= 4 * 1024 * 1024 {
                    if let Ok(data) = std::fs::read(&resolved) {
                        hash_buf.extend_from_slice(&data);
                    }
                }
                i = close + 1;
                continue;
            }
        }

        i = end;
    }
    all_resolved
}

fn resolve_scad_dep_path(rel_path: &str, base_dir: Option<&Path>) -> Option<PathBuf> {
    let p = Path::new(rel_path);
    if p.is_absolute() {
        return std::fs::canonicalize(p).ok().filter(|c| c.is_file());
    }
    if let Some(dir) = base_dir {
        let candidate = dir.join(p);
        if let Ok(canon) = std::fs::canonicalize(&candidate) {
            if canon.is_file() {
                return Some(canon);
            }
        }
    }
    if let Ok(env_paths) = std::env::var("OPENSCADPATH") {
        let sep = if cfg!(windows) { ';' } else { ':' };
        for dir in env_paths.split(sep).filter(|s| !s.is_empty()) {
            let candidate = Path::new(dir).join(p);
            if let Ok(canon) = std::fs::canonicalize(&candidate) {
                if canon.is_file() {
                    return Some(canon);
                }
            }
        }
    }
    None
}

fn extract_import_literal_path(args_str: &str) -> Option<String> {
    let trimmed = args_str.trim();
    let rest = if let Some(after_file) = trimmed.strip_prefix("file") {
        let after_ws = after_file.trim_start();
        after_ws.strip_prefix('=')?.trim_start()
    } else {
        trimmed
    };
    let after_quote = rest.strip_prefix('"')?;
    let mut out = String::new();
    let mut chars = after_quote.chars();
    while let Some(ch) = chars.next() {
        if ch == '"' {
            let trailing = chars.as_str().trim_start();
            if trailing.is_empty() || trailing.starts_with(',') {
                return Some(out);
            }
            return None;
        }
        if ch == '\\' {
            let esc = chars.next()?;
            out.push(esc);
        } else {
            out.push(ch);
        }
    }
    None
}

fn openscad_include_path(p: &Path) -> String {
    let s = p.to_string_lossy();
    if cfg!(windows) {
        s.replace('\\', "/")
    } else {
        s.into_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fn_detection_respects_comments_and_fa_fs() {
        assert!(!has_resolution_setting("cube([10, 10, 10]);"));
        assert!(!has_resolution_setting("// $fn = 64;\ncube(10);"));
        assert!(!has_resolution_setting("/* $fa = 5; */\ncube(10);"));
        assert!(!has_resolution_setting("echo(\"$fn = 64\");\ncube(10);"));
        assert!(!has_resolution_setting("$fn_custom = 64;\ncube(10);"));
        assert!(!has_resolution_setting("if ($fn == 0) cube(10);"));

        assert!(has_resolution_setting("$fn = 64;\ncylinder(r=5, h=10);"));
        assert!(has_resolution_setting("$fa = 5;\nsphere(10);"));
        assert!(has_resolution_setting("$fs = 0.5;\nsphere(10);"));
        assert!(!has_resolution_setting("cylinder(d=5, h=10, $fn=32);"));
        assert!(!has_resolution_setting(
            "if (true) { $fn = 12; cylinder(r=5, h=10); }"
        ));
    }

    #[test]
    fn portable_prelude_inserts_only_used_undefined_symbols_idempotently() {
        // 1. Plain file using no prelude symbols -> untouched
        let plain = "cube([10, 10, 10]);\n";
        assert_eq!(sync_portable_prelude_in_source(plain), plain);

        // 2. File using only `part()` and `eps` -> inserts only those two
        let used = "part(\"base\") cube([10, 10, 10 + eps]);\n";
        let once = sync_portable_prelude_in_source(used);
        assert!(once.contains(PORTABLE_PRELUDE_START));
        assert!(once.contains("eps = 0.02;"));
        assert!(once.contains("module part(name, color=undef) { children(); }"));
        assert!(!once.contains("through_hole"));
        assert!(!once.contains("pocket"));
        // Idempotent on second pass
        assert_eq!(sync_portable_prelude_in_source(&once), once);

        // 3. File already defining `module part` and `eps` manually -> untouched
        let manual = "eps = 0.05;\nmodule part(n) { children(); }\npart(\"a\") cube(10 + eps);\n";
        assert_eq!(sync_portable_prelude_in_source(manual), manual);

        // 4. Removing usage cleans up stale entries in managed block
        let trimmed = once.replace("10 + eps", "10");
        let updated = sync_portable_prelude_in_source(&trimmed);
        assert!(!updated.contains("eps = 0.02;"));
        assert!(updated.contains("module part(name, color=undef) { children(); }"));
        assert_eq!(sync_portable_prelude_in_source(&updated), updated);

        // 5. Named kwarg `approx(a, b, eps=1e-6)` does NOT trigger `eps` injection
        let kwarg_only = "x = approx(1, 1, eps=1e-6);\ncube(10);\n";
        assert_eq!(sync_portable_prelude_in_source(kwarg_only), kwarg_only);

        // 6. Comments and string literals mentioning prelude symbols do NOT trigger injection
        let commented =
            "// part(\"x\") through_hole(3, 5) eps\necho(\"pocket([1,1,1])\");\ncube(5);\n";
        assert_eq!(sync_portable_prelude_in_source(commented), commented);
    }

    #[test]
    fn wrapper_preserves_unmodified_user_source_and_line_numbers() {
        let tmp = std::env::temp_dir().join(format!("scad_mcp_lint_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();

        let src = "line1 = 10;\n// comment\ncube([line1, 10, 10]);\n";
        let prep = prepare_driver(&SourceInput::Code(src.to_string()), &tmp).unwrap();
        assert!(prep.fn_defaulted);

        // User source file is byte-for-byte identical (exact 1-based line numbers preserved)
        let written_user = std::fs::read_to_string(&prep.user_path).unwrap();
        assert_eq!(written_user, src);

        let driver = std::fs::read_to_string(&prep.driver_path).unwrap();
        assert!(driver.contains("$fn = 48;"));
        assert!(driver.contains("include <"));
        assert!(driver.contains("scad_mcp_prelude.scad"));
        assert!(driver.contains("scad_mcp_part_override.scad"));
        // Verify trailing override comes AFTER user include
        let user_pos = driver.find("model.scad").unwrap();
        let override_pos = driver.find("scad_mcp_part_override.scad").unwrap();
        assert!(override_pos > user_pos);

        // When $fa is set, $fn = 48 must NOT be injected
        let src2 = "$fa = 6;\nsphere(5);\n";
        let prep2 = prepare_driver(&SourceInput::Code(src2.to_string()), &tmp).unwrap();
        assert!(!prep2.fn_defaulted);
        let driver2 = std::fs::read_to_string(&prep2.driver_path).unwrap();
        assert!(!driver2.contains("$fn = 48;"));

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn portable_prelude_bottom_scoping_utf8_and_path_validation() {
        // Customizer params stay at top; portable prelude goes at bottom
        let cust = "/* [Parameters] */\nwidth = 20;\npart(\"body\") cube([width, 10, 10]);\n";
        let synced = sync_portable_prelude_in_source(cust);
        let p_pos = synced.find("width = 20;").unwrap();
        let m_pos = synced.find("module part").unwrap();
        assert!(p_pos < m_pos, "expected params above module:\n{synced}");
        assert_eq!(sync_portable_prelude_in_source(&synced), synced);

        // Local parameter, function param, let(), for(), and block-local `eps` do NOT inject global `eps`
        for src in [
            "module mybox(eps=0.1) { cube([10, 10, 10 + eps]); }\nmybox();\n",
            "function f(eps=0.2) = eps * 2;\ncube(f());\n",
            "x = let(eps = 0.05) eps + 10;\ncube(x);\n",
            "for (eps = [1:3]) translate([eps * 10, 0, 0]) cube(2);\n",
            "module m() { eps = 0.2; cube(10 + eps); }\nm();\n",
            "module foo(eps) if (true) { cube(10 + eps); } else { cube(20 + eps); }\nfoo(1);\n",
        ] {
            assert_eq!(
                sync_portable_prelude_in_source(src),
                src,
                "unexpected mutation for:\n{src}"
            );
        }

        // Braceless compound module body followed by free `eps` still injects `eps`
        let braceless_cmp =
            "module foo(eps) if (true) { cube(10 + eps); }\ncube([10, 10, 10 + eps]);\n";
        let synced_cmp = sync_portable_prelude_in_source(braceless_cmp);
        assert!(synced_cmp.contains("eps = 0.02;"), "{synced_cmp}");
        assert_eq!(sync_portable_prelude_in_source(&synced_cmp), synced_cmp);

        // Top-level var using `eps` places compact 1-line `eps` header before the var
        let top_eps = "/* [Parameters] */\nbase = 10;\nx = base + eps;\ncube([x, 10, 10]);\n";
        let synced_top = sync_portable_prelude_in_source(top_eps);
        assert_eq!(synced_top.lines().count(), top_eps.lines().count() + 1);
        let first_line = synced_top.lines().next().unwrap();
        assert!(
            first_line.contains("/* [Hidden] */")
                && first_line.contains("eps = 0.02;")
                && first_line.contains("/* [Global] */")
        );
        let eps_pos = synced_top.find("eps = 0.02;").unwrap();
        let x_pos = synced_top.find("x = base + eps;").unwrap();
        assert!(eps_pos < x_pos, "{synced_top}");
        assert_eq!(sync_portable_prelude_in_source(&synced_top), synced_top);

        // Legacy multi-line portable eps block is cleanly migrated to the 1-line header
        let legacy = "// --- scad-mcp portable eps ---\n/* [Hidden] */\neps = 0.02;\n/* [Global] */\n// --- end scad-mcp portable eps ---\n\nx = 10 + eps;\ncube(x);\n";
        let migrated = sync_portable_prelude_in_source(legacy);
        assert_eq!(migrated.lines().count(), 3);
        assert_eq!(sync_portable_prelude_in_source(&migrated), migrated);

        // UTF-8 multi-byte chars inside strings are preserved intact
        let utf8_src = "echo(\"café 10 mm² π\");\ncube(10);\n";
        assert_eq!(strip_comments(utf8_src, false), utf8_src);

        // Path containing '>' is rejected before writing driver.scad
        let tmp = std::env::temp_dir().join(format!("scad_mcp_gt_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let bad_file = tmp.join("bad>name.scad");
        std::fs::write(&bad_file, "cube(10);\n").unwrap();
        let err = prepare_driver(&SourceInput::File(bad_file), &tmp).unwrap_err();
        assert!(err.contains("Unsupported OpenSCAD source path"), "{err}");

        // prepare_driver leaves file untouched, emits NOTE suggesting `scad-mcp sync`,
        // and omits that NOTE after `sync_file_portable_prelude` runs.
        let sync_scad = tmp.join("sync_note.scad");
        let sync_orig = "x = 10 + eps;\ncube([x, 10, 10]);\n";
        std::fs::write(&sync_scad, sync_orig).unwrap();
        let prep1 = prepare_driver(&SourceInput::File(sync_scad.clone()), &tmp).unwrap();
        assert_eq!(std::fs::read_to_string(&sync_scad).unwrap(), sync_orig);
        assert!(
            prep1
                .lint_notes
                .iter()
                .any(|n| n.contains("scad-mcp sync") && n.contains("eps")),
            "{:?}",
            prep1.lint_notes
        );
        let (_, updated) = sync_file_portable_prelude(&sync_scad).unwrap();
        assert!(updated);
        let prep2 = prepare_driver(&SourceInput::File(sync_scad), &tmp).unwrap();
        assert!(
            !prep2.lint_notes.iter().any(|n| n.contains("scad-mcp sync")),
            "{:?}",
            prep2.lint_notes
        );

        // Non-BOSL2 directory is not wiped by install_bosl2_from without --force
        let non_bosl2 = tmp.join("libs").join("custom");
        std::fs::create_dir_all(non_bosl2.join("MCAD")).unwrap();
        std::fs::write(non_bosl2.join("MCAD").join("gears.scad"), "// precious\n").unwrap();
        let inst_err =
            install_bosl2_from(Some(&non_bosl2), Some("file:///nonexistent"), false).unwrap_err();
        assert!(inst_err.contains("--force"), "{inst_err}");
        assert!(non_bosl2.join("MCAD").join("gears.scad").is_file());

        // Single-component relative path resolves against cwd and targets <dir>/BOSL2
        let rel_target = resolve_bosl2_target(Some(Path::new("libs")), false).unwrap();
        assert!(rel_target.is_absolute(), "{rel_target:?}");
        assert_eq!(
            rel_target.file_name().and_then(|n| n.to_str()),
            Some("BOSL2")
        );
        assert_eq!(
            rel_target
                .parent()
                .and_then(|p| p.file_name())
                .and_then(|n| n.to_str()),
            Some("libs")
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn sync_idempotence_trailing_blanks_self_shadowing_eps_bosl2_strings_and_diff_keys() {
        // C9: sync must be strictly idempotent even with multiple trailing blank lines or CRLF
        for raw in [
            "part(\"a\") cube(10);\n\n\n",
            "part(\"a\") cube(10);\n\n",
            "part(\"a\") cube(10);\r\n\r\n",
            "part(\"a\") cube(10);",
        ] {
            let s1 = sync_portable_prelude_in_source(raw);
            let s2 = sync_portable_prelude_in_source(&s1);
            assert_eq!(s1, s2, "non-idempotent sync for {raw:?}");
        }

        // C10: Self-shadowing `let(eps = eps + 10)`, `for (eps = [0:eps])`, `module m(eps = eps)`
        // all reference outer free `eps` and must inject `eps = 0.02;`.
        for src in [
            "w = let(eps = eps + 10) eps;\ncube([w, 10, 10]);\n",
            "for (eps = [0 : eps]) cube(1);\n",
            "module m(eps = eps) { cube(eps); }\nm();\n",
        ] {
            let synced = sync_portable_prelude_in_source(src);
            assert!(
                synced.contains("eps = 0.02;"),
                "expected eps injection for:\n{src}\ngot:\n{synced}"
            );
            assert_eq!(sync_portable_prelude_in_source(&synced), synced);
        }

        // C19: `BOSL2/` inside string literals must not trigger BOSL2 detection
        assert!(!references_bosl2("echo(\"See BOSL2/std.scad\"); cube(10);"));
        assert!(references_bosl2("include <BOSL2/std.scad>\ncuboid(10);"));

        // C22a: `diff_key_suffix` must not collide between parts=["a,b"] and parts=["a","b"]
        let o1 = CompileOptions {
            params: BTreeMap::new(),
            parts: vec!["a,b".to_string()],
        };
        let o2 = CompileOptions {
            params: BTreeMap::new(),
            parts: vec!["a".to_string(), "b".to_string()],
        };
        assert_ne!(o1.diff_key_suffix(), o2.diff_key_suffix());

        // C22b: `extract_import_literal_path` rejects dynamic expressions starting with a string
        assert_eq!(
            extract_import_literal_path("\"a.stl\", convexity=10").as_deref(),
            Some("a.stl")
        );
        assert_eq!(
            extract_import_literal_path("file = \"a.stl\"").as_deref(),
            Some("a.stl")
        );
        assert_eq!(
            extract_import_literal_path("\"a.stl\" == \"\" ? \"b.stl\" : \"c.stl\""),
            None
        );
    }
}
