//! Validated binary STL export and pure-Rust named multi-part 3MF ZIP packer
//! (store mode + IEEE CRC32, unit="millimeter", preserving `part()` names).

use std::io::Write as _;
use std::path::{Path, PathBuf};

use crate::stl::{write_binary_stl, Mesh};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportFormat {
    ThreeMf,
    Stl,
}

impl ExportFormat {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "3mf" => Ok(Self::ThreeMf),
            "stl" => Ok(Self::Stl),
            other => Err(format!(
                "Invalid export format '{other}': expected '3mf' or 'stl'"
            )),
        }
    }
}

fn has_scad_extension(p: &Path) -> bool {
    // Strip trailing dots/spaces (which Windows NTFS silently ignores on file creation)
    // before checking the `.scad` extension case-insensitively.
    let Some(name) = p.file_name().and_then(|n| n.to_str()) else {
        return false;
    };
    let trimmed = name.trim_end_matches(['.', ' ']);
    Path::new(trimmed)
        .extension()
        .and_then(|e| e.to_str())
        .map(|e| e.eq_ignore_ascii_case("scad"))
        .unwrap_or(false)
}

fn check_symlink_chain_not_scad(start: &Path, original_display: &Path) -> Result<(), String> {
    let mut cur = start.to_path_buf();
    for _ in 0..40 {
        if has_scad_extension(&cur) {
            return Err(format!(
                "Refusing to overwrite OpenSCAD source file '{}': output path resolves to .scad target '{}'",
                original_display.display(),
                cur.display()
            ));
        }
        if let Ok(canon) = std::fs::canonicalize(&cur) {
            if has_scad_extension(&canon) {
                return Err(format!(
                    "Refusing to overwrite OpenSCAD source file '{}': output path resolves to .scad target '{}'",
                    original_display.display(),
                    canon.display()
                ));
            }
        }
        match std::fs::read_link(&cur) {
            Ok(target) => {
                cur = if target.is_relative() {
                    cur.parent()
                        .filter(|p| !p.as_os_str().is_empty())
                        .map(|p| p.join(&target))
                        .unwrap_or(target)
                } else {
                    target
                };
            }
            Err(_) => break,
        }
    }
    Ok(())
}

pub fn validate_export_path(out: &Path) -> Result<(), String> {
    if out.as_os_str().is_empty() {
        return Err("Output path must not be empty".to_string());
    }
    if has_scad_extension(out) {
        return Err(format!(
            "Refusing to overwrite OpenSCAD source file '{}': output path must not end in .scad",
            out.display()
        ));
    }
    check_symlink_chain_not_scad(out, out)?;

    // Also resolve parent directory symlinks in case `out` goes through a symlinked parent dir
    if let (Some(parent), Some(fname)) = (
        out.parent().filter(|p| !p.as_os_str().is_empty()),
        out.file_name(),
    ) {
        if let Ok(canon_parent) = std::fs::canonicalize(parent) {
            let resolved = canon_parent.join(fname);
            check_symlink_chain_not_scad(&resolved, out)?;
        }
    }
    Ok(())
}

pub fn export_stl(mesh: &Mesh, out_path: &Path) -> Result<(PathBuf, usize), String> {
    validate_export_path(out_path)?;
    let bytes = write_binary_stl(mesh);
    write_output_file(out_path, &bytes)
}

pub fn export_3mf(parts: &[(String, Mesh)], out_path: &Path) -> Result<(PathBuf, usize), String> {
    validate_export_path(out_path)?;
    let bytes = build_3mf_bytes(parts)?;
    write_output_file(out_path, &bytes)
}

fn write_output_file(out_path: &Path, bytes: &[u8]) -> Result<(PathBuf, usize), String> {
    if let Some(parent) = out_path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| {
                format!(
                    "Failed to create output directory '{}': {e}",
                    parent.display()
                )
            })?;
        }
    }
    std::fs::write(out_path, bytes)
        .map_err(|e| format!("Failed to write '{}': {e}", out_path.display()))?;
    let canon = std::fs::canonicalize(out_path).unwrap_or_else(|_| out_path.to_path_buf());
    Ok((canon, bytes.len()))
}

pub fn build_3mf_bytes(parts: &[(String, Mesh)]) -> Result<Vec<u8>, String> {
    if parts.is_empty() || parts.iter().all(|(_, m)| m.is_empty()) {
        return Err("Cannot export 3MF: model contains no triangles".to_string());
    }

    let content_types = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">\n\
  <Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>\n\
  <Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>\n\
</Types>\n";

    let rels = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n\
  <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n\
</Relationships>\n";

    let model_xml = build_3dmodel_xml_bytes(parts);

    let entries: [(&str, &[u8]); 3] = [
        ("[Content_Types].xml", content_types.as_bytes()),
        ("_rels/.rels", rels.as_bytes()),
        ("3D/3dmodel.model", &model_xml),
    ];
    pack_zip_store(&entries)
}

#[inline]
fn push_u32_ascii(buf: &mut Vec<u8>, mut n: u32) {
    if n == 0 {
        buf.push(b'0');
        return;
    }
    let mut tmp = [0u8; 10];
    let mut i = 10;
    while n > 0 {
        i -= 1;
        tmp[i] = b'0' + (n % 10) as u8;
        n /= 10;
    }
    buf.extend_from_slice(&tmp[i..]);
}

#[cfg(test)]
fn build_3dmodel_xml(parts: &[(String, Mesh)]) -> String {
    String::from_utf8(build_3dmodel_xml_bytes(parts)).expect("valid UTF-8 3MF XML")
}

fn build_3dmodel_xml_bytes(parts: &[(String, Mesh)]) -> Vec<u8> {
    let total_verts: usize = parts.iter().map(|(_, m)| m.vertices.len()).sum();
    let total_tris: usize = parts.iter().map(|(_, m)| m.triangles.len()).sum();
    let mut xml = Vec::with_capacity(total_verts * 56 + total_tris * 48 + 2048);
    xml.extend_from_slice(b"<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    xml.extend_from_slice(b"<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n");
    xml.extend_from_slice(b"  <resources>\n");

    let mut build_ids = Vec::with_capacity(parts.len());
    for (idx, (name, mesh)) in parts.iter().enumerate() {
        if mesh.is_empty() {
            continue;
        }
        let id = (idx + 1) as u32;
        build_ids.push(id);
        xml.extend_from_slice(b"    <object id=\"");
        push_u32_ascii(&mut xml, id);
        xml.extend_from_slice(b"\" type=\"model\" name=\"");
        xml.extend_from_slice(escape_xml(name).as_bytes());
        xml.extend_from_slice(b"\">\n");
        xml.extend_from_slice(b"      <mesh>\n");
        xml.extend_from_slice(b"        <vertices>\n");
        for v in &mesh.vertices {
            let _ = writeln!(
                xml,
                "          <vertex x=\"{}\" y=\"{}\" z=\"{}\"/>",
                v[0], v[1], v[2]
            );
        }
        xml.extend_from_slice(b"        </vertices>\n");
        xml.extend_from_slice(b"        <triangles>\n");
        for tri in &mesh.triangles {
            xml.extend_from_slice(b"          <triangle v1=\"");
            push_u32_ascii(&mut xml, tri.v_idx[0]);
            xml.extend_from_slice(b"\" v2=\"");
            push_u32_ascii(&mut xml, tri.v_idx[1]);
            xml.extend_from_slice(b"\" v3=\"");
            push_u32_ascii(&mut xml, tri.v_idx[2]);
            xml.extend_from_slice(b"\"/>\n");
        }
        xml.extend_from_slice(b"        </triangles>\n");
        xml.extend_from_slice(b"      </mesh>\n");
        xml.extend_from_slice(b"    </object>\n");
    }

    xml.extend_from_slice(b"  </resources>\n");
    xml.extend_from_slice(b"  <build>\n");
    for id in build_ids {
        xml.extend_from_slice(b"    <item objectid=\"");
        push_u32_ascii(&mut xml, id);
        xml.extend_from_slice(b"\"/>\n");
    }
    xml.extend_from_slice(b"  </build>\n");
    xml.extend_from_slice(b"</model>\n");
    xml
}

pub fn escape_xml(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        // XML 1.0 forbids C0 control characters (< 0x20) except \t, \n, \r,
        // as well as noncharacters U+FFFE and U+FFFF.
        if (ch < '\x20' && ch != '\t' && ch != '\n' && ch != '\r')
            || ch == '\u{FFFE}'
            || ch == '\u{FFFF}'
        {
            continue;
        }
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

/// Pure-Rust store-mode ZIP archive packer with IEEE 802.3 CRC32.
pub fn pack_zip_store(entries: &[(&str, &[u8])]) -> Result<Vec<u8>, String> {
    let count = u16::try_from(entries.len())
        .map_err(|_| format!("ZIP entry count {} exceeds u16::MAX", entries.len()))?;
    let total_bytes: usize = entries
        .iter()
        .map(|(n, d)| 30 + n.len() + 46 + n.len() + d.len())
        .sum::<usize>()
        + 22;
    let mut out = Vec::with_capacity(total_bytes);
    let mut central_dir = Vec::with_capacity(entries.iter().map(|(n, _)| 46 + n.len()).sum());

    for &(name, data) in entries {
        let local_offset = u32::try_from(out.len())
            .map_err(|_| "ZIP archive offset exceeds 4 GiB 32-bit ZIP limit".to_string())?;
        let name_bytes = name.as_bytes();
        let name_len = u16::try_from(name_bytes.len())
            .map_err(|_| format!("ZIP entry name '{name}' exceeds u16::MAX bytes"))?;
        let crc = crc32(data);
        let size = u32::try_from(data.len()).map_err(|_| {
            format!(
                "ZIP entry '{name}' ({} bytes) exceeds 4 GiB 32-bit ZIP limit",
                data.len()
            )
        })?;
        let _ = out
            .len()
            .checked_add(30)
            .and_then(|n| n.checked_add(name_bytes.len()))
            .and_then(|n| n.checked_add(data.len()))
            .and_then(|n| u32::try_from(n).ok())
            .ok_or_else(|| "ZIP archive exceeds 4 GiB 32-bit ZIP limit".to_string())?;

        // Local file header
        out.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed
        out.extend_from_slice(&0u16.to_le_bytes()); // flags
        out.extend_from_slice(&0u16.to_le_bytes()); // method: store
        out.extend_from_slice(&0u16.to_le_bytes()); // mod time
        out.extend_from_slice(&0u16.to_le_bytes()); // mod date
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&size.to_le_bytes());
        out.extend_from_slice(&size.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_bytes);
        out.extend_from_slice(data);

        // Central directory file header
        central_dir.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
        central_dir.extend_from_slice(&20u16.to_le_bytes()); // version made by
        central_dir.extend_from_slice(&20u16.to_le_bytes()); // version needed
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // flags
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // method: store
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // mod time
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // mod date
        central_dir.extend_from_slice(&crc.to_le_bytes());
        central_dir.extend_from_slice(&size.to_le_bytes());
        central_dir.extend_from_slice(&size.to_le_bytes());
        central_dir.extend_from_slice(&name_len.to_le_bytes());
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // extra len
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // comment len
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // disk number start
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
        central_dir.extend_from_slice(&0u32.to_le_bytes()); // external attrs
        central_dir.extend_from_slice(&local_offset.to_le_bytes());
        central_dir.extend_from_slice(name_bytes);
    }

    let cd_offset = u32::try_from(out.len())
        .map_err(|_| "ZIP central directory offset exceeds 4 GiB 32-bit ZIP limit".to_string())?;
    let cd_size = u32::try_from(central_dir.len())
        .map_err(|_| "ZIP central directory exceeds 4 GiB 32-bit ZIP limit".to_string())?;
    out.extend_from_slice(&central_dir);

    // End of central directory record
    out.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // disk number
    out.extend_from_slice(&0u16.to_le_bytes()); // cd start disk
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // comment len

    Ok(out)
}

const CRC32_TABLES: [[u32; 256]; 4] = make_crc32_tables();

const fn make_crc32_tables() -> [[u32; 256]; 4] {
    let mut tables = [[0u32; 256]; 4];
    let mut i = 0usize;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if (c & 1) != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
            k += 1;
        }
        tables[0][i] = c;
        i += 1;
    }
    let mut t = 1usize;
    while t < 4 {
        let mut j = 0usize;
        while j < 256 {
            let prev = tables[t - 1][j];
            tables[t][j] = (prev >> 8) ^ tables[0][(prev & 0xFF) as usize];
            j += 1;
        }
        t += 1;
    }
    tables
}

fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    let (chunks, rem) = data.as_chunks::<4>();
    for chunk in chunks {
        crc ^= u32::from_le_bytes(*chunk);
        crc = CRC32_TABLES[3][(crc & 0xFF) as usize]
            ^ CRC32_TABLES[2][((crc >> 8) & 0xFF) as usize]
            ^ CRC32_TABLES[1][((crc >> 16) & 0xFF) as usize]
            ^ CRC32_TABLES[0][((crc >> 24) & 0xFF) as usize];
    }
    for &b in rem {
        crc = (crc >> 8) ^ CRC32_TABLES[0][((crc ^ b as u32) & 0xFF) as usize];
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stl::{build_mesh_from_f32_triangles, make_box_triangles};

    #[test]
    fn crc32_standard_check_vector() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(b""), 0x0000_0000);
        assert_eq!(crc32(b"a"), 0xE8B7_BE43);
        assert_eq!(crc32(b"12345678"), 0x9AE0_DAAF);
    }

    #[test]
    fn reject_scad_export_path() {
        assert!(validate_export_path(Path::new("model.scad")).is_err());
        assert!(validate_export_path(Path::new("model.SCAD")).is_err());
        // C23: trailing dot/space Windows NTFS bypass
        assert!(validate_export_path(Path::new("model.scad.")).is_err());
        assert!(validate_export_path(Path::new("model.scad .")).is_err());
        assert!(validate_export_path(Path::new("model.3mf")).is_ok());
    }

    #[test]
    fn valid_multipart_3mf_archive() {
        let base =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [20.0, 20.0, 10.0]));
        let lid = build_mesh_from_f32_triangles(&make_box_triangles(
            [0.0, 0.0, 10.2],
            [20.0, 20.0, 13.0],
        ));
        let zip =
            build_3mf_bytes(&[("base".into(), base), ("lid".into(), lid)]).expect("build 3mf");

        // Verify PKZIP signatures (local header, central dir, EOCD)
        assert_eq!(&zip[0..4], b"PK\x03\x04");
        let text = String::from_utf8_lossy(&zip);
        assert!(text.contains("[Content_Types].xml"));
        assert!(text.contains("_rels/.rels"));
        assert!(text.contains("3D/3dmodel.model"));
        assert!(text.contains("unit=\"millimeter\""));
        assert!(text.contains("<object id=\"1\" type=\"model\" name=\"base\">"));
        assert!(text.contains("<object id=\"2\" type=\"model\" name=\"lid\">"));
        assert!(text.contains("<item objectid=\"1\"/>"));
        assert!(text.contains("<item objectid=\"2\"/>"));
    }

    #[test]
    fn control_chars_stripped_in_3mf_xml_and_symlink_scad_rejected() {
        let base =
            build_mesh_from_f32_triangles(&make_box_triangles([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]));
        let parts = vec![("bad\x07part\x01".into(), base)];
        let xml = build_3dmodel_xml(&parts);
        assert!(
            xml.contains("name=\"badpart\""),
            "expected stripped name in:\n{xml}"
        );
        assert!(!xml.contains('\x07'));
        assert!(!xml.contains('\x01'));
        let zip = build_3mf_bytes(&parts).expect("3mf with ctrl chars");
        assert_eq!(&zip[0..4], b"PK\x03\x04");

        #[cfg(unix)]
        {
            let tmp = std::env::temp_dir().join(format!("scad_mcp_exp_sym_{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&tmp);
            std::fs::create_dir_all(&tmp).unwrap();
            let target_scad = tmp.join("victim.scad");
            let link_stl = tmp.join("innocent.stl");
            // Even when dangling, symlink to .scad must be rejected
            std::os::unix::fs::symlink(&target_scad, &link_stl).unwrap();
            assert!(validate_export_path(&link_stl).is_err());

            // Transitive symlink chain: a.stl -> mid -> victim.scad
            let mid = tmp.join("mid");
            let chain_stl = tmp.join("chain.stl");
            std::os::unix::fs::symlink("victim.scad", &mid).unwrap();
            std::os::unix::fs::symlink(&mid, &chain_stl).unwrap();
            assert!(validate_export_path(&chain_stl).is_err());
            let _ = std::fs::remove_dir_all(&tmp);
        }
    }
}
