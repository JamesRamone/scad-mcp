//! Transactional spatial diff cache (`Δbbox`, `Δvol`, `Δcomp`) keyed per model
//! (canonical file path or `"<inline>"`), updated strictly on successful `eval`.

use std::collections::HashMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use serde::{Deserialize, Serialize};

static CACHE_TMP_COUNTER: AtomicU64 = AtomicU64::new(0);
const MAX_CACHE_ENTRIES: usize = 512;

/// Return the OS-appropriate user cache file path for CLI spatial diffs:
/// `$XDG_CACHE_HOME/scad-mcp/diff-cache.json` (or `~/.cache/scad-mcp/diff-cache.json`
/// on Linux, `~/Library/Caches/scad-mcp/diff-cache.json` on macOS,
/// `%LOCALAPPDATA%\scad-mcp\diff-cache.json` on Windows).
pub fn cli_cache_path() -> PathBuf {
    if cfg!(target_os = "windows") {
        if let Some(local) = std::env::var_os("LOCALAPPDATA").filter(|s| !s.is_empty()) {
            return PathBuf::from(local)
                .join("scad-mcp")
                .join("diff-cache.json");
        }
        if let Some(profile) = std::env::var_os("USERPROFILE").filter(|s| !s.is_empty()) {
            return PathBuf::from(profile)
                .join(".cache")
                .join("scad-mcp")
                .join("diff-cache.json");
        }
    } else if cfg!(target_os = "macos") {
        if let Some(xdg) = std::env::var_os("XDG_CACHE_HOME").filter(|s| !s.is_empty()) {
            return PathBuf::from(xdg).join("scad-mcp").join("diff-cache.json");
        }
        if let Some(home) = std::env::var_os("HOME").filter(|s| !s.is_empty()) {
            return PathBuf::from(home)
                .join("Library")
                .join("Caches")
                .join("scad-mcp")
                .join("diff-cache.json");
        }
    } else {
        if let Some(xdg) = std::env::var_os("XDG_CACHE_HOME").filter(|s| !s.is_empty()) {
            return PathBuf::from(xdg).join("scad-mcp").join("diff-cache.json");
        }
        if let Some(home) = std::env::var_os("HOME").filter(|s| !s.is_empty()) {
            return PathBuf::from(home)
                .join(".cache")
                .join("scad-mcp")
                .join("diff-cache.json");
        }
    }
    std::env::temp_dir().join("scad-mcp-diff-cache.json")
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct EvalSummary {
    pub bbox_size: [f64; 3],
    pub volume: Option<f64>,
    pub components: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SpatialDiff {
    pub d_bbox: [f64; 3],
    pub d_vol: Option<f64>,
    pub d_comp: isize,
}

impl SpatialDiff {
    pub fn bbox_changed(&self) -> bool {
        self.d_bbox.iter().any(|d| d.abs() >= 0.05)
    }
}

#[derive(Debug, Default, Serialize, Deserialize)]
pub struct DiffStore {
    entries: HashMap<String, EvalSummary>,
    #[serde(default)]
    order: Vec<String>,
}

impl DiffStore {
    pub fn new() -> Self {
        Self {
            entries: HashMap::new(),
            order: Vec::new(),
        }
    }

    pub fn load_from_file(path: &Path) -> Self {
        let Ok(bytes) = std::fs::read(path) else {
            return Self::new();
        };
        let mut store: Self = serde_json::from_slice(&bytes).unwrap_or_else(|_| Self::new());
        store.sanitize_order();
        store.enforce_cap(MAX_CACHE_ENTRIES);
        store
    }

    fn sanitize_order(&mut self) {
        let mut seen = std::collections::HashSet::with_capacity(self.entries.len());
        let mut clean = Vec::with_capacity(self.entries.len());
        for k in self.order.drain(..) {
            if self.entries.contains_key(&k) && seen.insert(k.clone()) {
                clean.push(k);
            }
        }
        self.order = clean;
    }

    fn enforce_cap(&mut self, max_entries: usize) {
        while self.entries.len() > max_entries {
            if let Some(evict) = (!self.order.is_empty()).then(|| self.order.remove(0)) {
                self.entries.remove(&evict);
            } else if let Some(any_key) = self.entries.keys().next().cloned() {
                self.entries.remove(&any_key);
            } else {
                break;
            }
        }
    }

    pub fn save_to_file(&self, path: &Path) {
        let Ok(json) = serde_json::to_vec_pretty(self) else {
            return;
        };
        let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) else {
            let _ = std::fs::write(path, json);
            return;
        };
        if std::fs::create_dir_all(parent).is_err() {
            return;
        }
        let seq = CACHE_TMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let tmp_path = parent.join(format!(".diff-cache.{}.{seq}.tmp", std::process::id()));
        let write_ok = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&tmp_path)
            .and_then(|mut f| {
                f.write_all(&json)?;
                f.sync_all()
            });
        if write_ok.is_ok() {
            if std::fs::rename(&tmp_path, path).is_err() {
                let _ = std::fs::remove_file(&tmp_path);
            }
        } else {
            let _ = std::fs::remove_file(&tmp_path);
        }
    }

    /// Compute diff against previous baseline for `key`, and commit `current`
    /// ONLY when `success` is true so failed builds never corrupt the baseline.
    pub fn diff_and_commit(
        &mut self,
        key: &str,
        current: &EvalSummary,
        success: bool,
    ) -> Option<SpatialDiff> {
        let diff = self.entries.get(key).map(|prev| {
            let d_bbox = [
                current.bbox_size[0] - prev.bbox_size[0],
                current.bbox_size[1] - prev.bbox_size[1],
                current.bbox_size[2] - prev.bbox_size[2],
            ];
            let d_vol = match (current.volume, prev.volume) {
                (Some(c), Some(p)) => Some(c - p),
                _ => None,
            };
            let d_comp = current.components as isize - prev.components as isize;
            SpatialDiff {
                d_bbox,
                d_vol,
                d_comp,
            }
        });

        if success {
            if let Some(pos) = self.order.iter().position(|k| k == key) {
                self.order.remove(pos);
            }
            self.order.push(key.to_string());
            self.entries.insert(key.to_string(), current.clone());
            self.enforce_cap(MAX_CACHE_ENTRIES);
        }
        diff
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transactional_baseline_updates_only_on_success() {
        let mut store = DiffStore::new();
        let s1 = EvalSummary {
            bbox_size: [10.0, 10.0, 10.0],
            volume: Some(1000.0),
            components: 1,
        };
        assert!(store.diff_and_commit("a.scad", &s1, true).is_none());

        // Failed eval should not overwrite baseline
        let s_bad = EvalSummary {
            bbox_size: [99.0, 99.0, 99.0],
            volume: None,
            components: 3,
        };
        let d_bad = store.diff_and_commit("a.scad", &s_bad, false).unwrap();
        assert_eq!(d_bad.d_comp, 2);

        // Next successful eval still diffs against s1, not s_bad
        let s2 = EvalSummary {
            bbox_size: [12.0, 10.0, 10.0],
            volume: Some(1200.0),
            components: 2,
        };
        let d2 = store.diff_and_commit("a.scad", &s2, true).unwrap();
        assert!((d2.d_bbox[0] - 2.0).abs() < 1e-9);
        assert!((d2.d_vol.unwrap() - 200.0).abs() < 1e-9);
        assert_eq!(d2.d_comp, 1);

        // Separate key has independent baseline
        assert!(store.diff_and_commit("<inline>", &s1, true).is_none());
    }

    #[test]
    fn atomic_save_leaves_no_temp_files() {
        let dir = std::env::temp_dir().join(format!("scad_mcp_diff_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("cache.json");

        let mut store = DiffStore::new();
        let s1 = EvalSummary {
            bbox_size: [10.0, 20.0, 30.0],
            volume: Some(6000.0),
            components: 1,
        };
        store.diff_and_commit("a.scad", &s1, true);
        store.save_to_file(&path);

        let reloaded = DiffStore::load_from_file(&path);
        assert_eq!(reloaded.entries.get("a.scad"), Some(&s1));
        let entries: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .collect();
        assert_eq!(entries.len(), 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn diff_store_caps_entries_at_max() {
        let mut store = DiffStore::new();
        let s = EvalSummary {
            bbox_size: [10.0, 10.0, 10.0],
            volume: Some(1000.0),
            components: 1,
        };
        for i in 0..(MAX_CACHE_ENTRIES + 40) {
            store.diff_and_commit(&format!("model_{i}.scad"), &s, true);
        }
        assert_eq!(store.entries.len(), MAX_CACHE_ENTRIES);
        assert!(!store.entries.contains_key("model_0.scad"));
        assert!(store
            .entries
            .contains_key(&format!("model_{}.scad", MAX_CACHE_ENTRIES + 39)));
    }

    #[test]
    fn load_sanitizes_stale_and_duplicate_order_keys() {
        let dir = std::env::temp_dir().join(format!("scad_mcp_diff_san_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("cache.json");
        let json = r#"{
            "entries": {
                "a.scad": { "bbox_size": [1.0, 1.0, 1.0], "volume": 1.0, "components": 1 }
            },
            "order": ["stale1", "a.scad", "stale2", "a.scad", "stale3"]
        }"#;
        std::fs::write(&path, json).unwrap();
        let loaded = DiffStore::load_from_file(&path);
        assert_eq!(loaded.entries.len(), 1);
        assert_eq!(loaded.order, vec!["a.scad".to_string()]);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
