//! Host `build.rs` / `xtask` manifest generator for `RustTooner`.
//!
//! Firmware projects using `stm32-ecu-bsw` call [`emit_from_build_rs`] in their `build.rs`
//! with their `ToonerEcuSpec` so `rust_tooner.json` (and an optional zero-Flash
//! `.rust_tooner (INFO)` ELF section) is always generated directly from the firmware's
//! single source of truth.

use std::fs;
use std::path::{Path, PathBuf};

use ecu_core::crc::crc32_ieee;
use ecu_core::tooner::{CalAxisSpec, CalScalarKind, ToonerBlackboxSpec, ToonerCalSpec, ToonerEcuSpec};
use serde_json::{json, Value};

/// Validates a [`ToonerEcuSpec`] for internal consistency, bounds, offsets, and CRC-32.
pub fn validate_ecu_spec(spec: &ToonerEcuSpec) -> Result<(), String> {
    if spec.ecu_id.trim().is_empty() {
        return Err("ecu_id must not be empty".into());
    }
    if spec.ecu_name.trim().is_empty() {
        return Err("ecu_name must not be empty".into());
    }
    if spec.bsp.chip.trim().is_empty() {
        return Err("bsp.chip must not be empty".into());
    }
    if spec.binary_name.trim().is_empty() {
        return Err("binary_name must not be empty".into());
    }
    if let Some(ref cal) = spec.calibration {
        validate_cal_spec(cal)?;
    }
    if let Some(ref bb) = spec.blackbox {
        validate_blackbox_spec(bb)?;
    }
    Ok(())
}


fn validate_blackbox_spec(bb: &ToonerBlackboxSpec) -> Result<(), String> {
    if bb.ctrl_symbol.trim().is_empty() {
        return Err("blackbox.ctrl_symbol must not be empty".into());
    }
    if bb.buf_symbol.trim().is_empty() {
        return Err("blackbox.buf_symbol must not be empty".into());
    }
    if bb.chunk_capacity < 64 || (bb.chunk_capacity % 4) != 0 {
        return Err(format!(
            "blackbox.chunk_capacity {} must be >= 64 and 4-byte aligned",
            bb.chunk_capacity
        ));
    }
    for ft in bb.file_types {
        if ft.ext.trim().is_empty() {
            return Err("blackbox.file_types[].ext must not be empty".into());
        }
        if ft.decoder.trim().is_empty() {
            return Err(format!("blackbox.file_types['{}'].decoder must not be empty", ft.ext));
        }
    }
    Ok(())
}

fn validate_cal_spec(cal: &ToonerCalSpec) -> Result<(), String> {
    if cal.block_size < 8 {
        return Err(format!("block_size {} is too small (< 8)", cal.block_size));
    }
    if cal.trailing_crc32 && cal.block_size < 12 {
        return Err(format!(
            "block_size {} too small for header + trailing CRC-32",
            cal.block_size
        ));
    }
    if cal.default_bytes.len() != cal.block_size {
        return Err(format!(
            "default_bytes.len() ({}) != block_size ({})",
            cal.default_bytes.len(),
            cal.block_size
        ));
    }

    let b = cal.default_bytes;
    if cal.magic_offset + 4 > cal.block_size {
        return Err("magic_offset out of bounds".into());
    }
    let got_magic = u32::from_le_bytes([
        b[cal.magic_offset],
        b[cal.magic_offset + 1],
        b[cal.magic_offset + 2],
        b[cal.magic_offset + 3],
    ]);
    if got_magic != cal.magic {
        return Err(format!(
            "default_bytes magic mismatch: expected 0x{:08X}, got 0x{:08X}",
            cal.magic, got_magic
        ));
    }

    if cal.schema_version_offset + 2 > cal.block_size {
        return Err("schema_version_offset out of bounds".into());
    }
    let got_ver = u16::from_le_bytes([b[cal.schema_version_offset], b[cal.schema_version_offset + 1]]);
    if got_ver != cal.schema_version {
        return Err(format!(
            "default_bytes schema_version mismatch: expected {}, got {}",
            cal.schema_version, got_ver
        ));
    }

    if cal.block_size_offset + 2 > cal.block_size {
        return Err("block_size_offset out of bounds".into());
    }
    let got_sz = u16::from_le_bytes([b[cal.block_size_offset], b[cal.block_size_offset + 1]]) as usize;
    if got_sz != cal.block_size {
        return Err(format!(
            "default_bytes block_size mismatch: expected {}, got {}",
            cal.block_size, got_sz
        ));
    }

    let payload_end = if cal.trailing_crc32 {
        let crc_off = cal.block_size - 4;
        let expected_crc = crc32_ieee(&b[..crc_off]);
        let got_crc = u32::from_le_bytes([b[crc_off], b[crc_off + 1], b[crc_off + 2], b[crc_off + 3]]);
        if got_crc != expected_crc {
            return Err(format!(
                "default_bytes trailing CRC-32 mismatch: expected 0x{expected_crc:08X}, got 0x{got_crc:08X}"
            ));
        }
        crc_off
    } else {
        cal.block_size
    };

    for f in cal.fields {
        let end = f.offset.saturating_add(f.scalar.byte_size());
        if end > payload_end {
            return Err(format!(
                "field '{}' ({}..{}) exceeds payload_end ({})",
                f.key, f.offset, end, payload_end
            ));
        }
        if f.min > f.max {
            return Err(format!("field '{}' has min ({}) > max ({})", f.key, f.min, f.max));
        }
    }

    for t in cal.tables_2d {
        let cells = t.rows.saturating_mul(t.cols);
        let end = t.offset.saturating_add(cells.saturating_mul(t.scalar.byte_size()));
        if end > payload_end {
            return Err(format!("table_2d '{}' exceeds payload_end ({})", t.key, payload_end));
        }
        if t.min > t.max {
            return Err(format!("table_2d '{}' has min > max", t.key));
        }
        validate_axis(&t.row_axis, payload_end)?;
        validate_axis(&t.col_axis, payload_end)?;
    }

    for c in cal.curves_1d {
        let end = c.offset.saturating_add(c.len.saturating_mul(c.scalar.byte_size()));
        if end > payload_end {
            return Err(format!("curve_1d '{}' exceeds payload_end ({})", c.key, payload_end));
        }
        if c.min > c.max {
            return Err(format!("curve_1d '{}' has min > max", c.key));
        }
        validate_axis(&c.axis, payload_end)?;
    }

    Ok(())
}

fn validate_axis(ax: &CalAxisSpec, payload_end: usize) -> Result<(), String> {
    let end = ax.offset.saturating_add(ax.len.saturating_mul(ax.scalar.byte_size()));
    if end > payload_end {
        return Err(format!("axis '{}' exceeds payload_end ({})", ax.key, payload_end));
    }
    if ax.min > ax.max {
        return Err(format!("axis '{}' has min > max", ax.key));
    }
    Ok(())
}

fn axis_to_json(ax: &CalAxisSpec) -> Value {
    json!({
        "key": ax.key,
        "label": ax.label,
        "unit": ax.unit,
        "len": ax.len,
        "offset": ax.offset,
        "scalar_type": ax.scalar.as_str(),
        "min": ax.min,
        "max": ax.max,
        "step": ax.step,
        "precision": ax.precision,
        "strictly_ascending": ax.strictly_ascending
    })
}

fn encode_hex(bytes: &[u8]) -> String {
    let mut s = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        use std::fmt::Write;
        let _ = write!(s, "{b:02x}");
    }
    s
}

/// Serializes a validated [`ToonerEcuSpec`] into canonical `rust_tooner.json` (`manifest_version: 1`).
pub fn to_manifest_json(spec: &ToonerEcuSpec) -> Result<String, String> {
    validate_ecu_spec(spec)?;

    let elf_candidates: Vec<String> = if spec.elf_candidates.is_empty() {
        vec![
            format!("target/{}/release/{}", spec.bsp.target_triple, spec.binary_name),
            format!("target/{}/debug/{}", spec.bsp.target_triple, spec.binary_name),
        ]
    } else {
        spec.elf_candidates.iter().map(|s| (*s).to_string()).collect()
    };

    let rtm_json = spec.rtm_symbol.map(|sym| {
        let tasks: Vec<Value> = spec
            .rtm_tasks
            .iter()
            .enumerate()
            .map(|(index, t)| {
                json!({
                    "index": index,
                    "name": t.name,
                    "budget_us": t.budget_us,
                    "expected_100ms_min": t.expected_100ms_bounds.map(|b| b.0),
                    "expected_100ms_max": t.expected_100ms_bounds.map(|b| b.1),
                    "fault_debounce_windows": t.fault_debounce_windows,
                    "hard_stall_windows": t.hard_stall_windows
                })
            })
            .collect();
        json!({
            "symbol": sym,
            "tasks": tasks
        })
    });

    let cal_json = spec.calibration.as_ref().map(|cal| {
        let fields: Vec<Value> = cal
            .fields
            .iter()
            .map(|f| {
                let variants: Vec<Value> = f
                    .enum_variants
                    .iter()
                    .map(|v| json!({ "value": v.value, "name": v.name }))
                    .collect();
                json!({
                    "key": f.key,
                    "label": f.label,
                    "group": f.group,
                    "unit": f.unit,
                    "offset": f.offset,
                    "scalar_type": f.scalar.as_str(),
                    "min": f.min,
                    "max": f.max,
                    "step": f.step,
                    "precision": f.precision,
                    "quick_poke": f.quick_poke,
                    "enum_variants": variants
                })
            })
            .collect();

        let tables_2d: Vec<Value> = cal
            .tables_2d
            .iter()
            .map(|t| {
                json!({
                    "key": t.key,
                    "label": t.label,
                    "group": t.group,
                    "unit": t.unit,
                    "rows": t.rows,
                    "cols": t.cols,
                    "offset": t.offset,
                    "scalar_type": t.scalar.as_str(),
                    "min": t.min,
                    "max": t.max,
                    "step": t.step,
                    "precision": t.precision,
                    "row_axis": axis_to_json(&t.row_axis),
                    "col_axis": axis_to_json(&t.col_axis),
                    "scale_by_field": t.scale_by_field,
                    "scale_unit": t.scale_unit
                })
            })
            .collect();

        let curves_1d: Vec<Value> = cal
            .curves_1d
            .iter()
            .map(|c| {
                json!({
                    "key": c.key,
                    "label": c.label,
                    "group": c.group,
                    "unit": c.unit,
                    "len": c.len,
                    "offset": c.offset,
                    "scalar_type": c.scalar.as_str(),
                    "min": c.min,
                    "max": c.max,
                    "step": c.step,
                    "precision": c.precision,
                    "axis": axis_to_json(&c.axis)
                })
            })
            .collect();

        let transfer_windows: Vec<Value> = cal
            .transfer_windows
            .iter()
            .map(|w| {
                let tracks: Vec<Value> = w
                    .tracks
                    .iter()
                    .map(|tr| {
                        json!({
                            "name": tr.name,
                            "min_field": tr.min_field,
                            "max_field": tr.max_field,
                            "fault_low_field": tr.fault_low_field,
                            "fault_high_field": tr.fault_high_field
                        })
                    })
                    .collect();
                json!({
                    "label": w.label,
                    "group": w.group,
                    "x_label": w.x_label,
                    "y_label": w.y_label,
                    "tracks": tracks
                })
            })
            .collect();

        let xcp_json = cal.xcp.map(|x| {
            json!({
                "rx_can_id": format!("0x{:03X}", x.rx_can_id),
                "tx_can_id": format!("0x{:03X}", x.tx_can_id),
                "baudrate": x.baudrate
            })
        });

        json!({
            "working_ram_symbol": cal.working_ram_symbol,
            "flash_symbol": cal.flash_symbol,
            "flash_addr": format!("0x{:08X}", spec.bsp.cal_flash_addr),
            "flash_region_size": spec.bsp.cal_flash_region_size,
            "flash_write_align": spec.bsp.cal_flash_write_align,
            "flash_section": spec.bsp.cal_flash_section,
            "flash_label": spec.bsp.cal_flash_label,
            "magic": format!("0x{:08X}", cal.magic),
            "magic_offset": cal.magic_offset,
            "schema_version": cal.schema_version,
            "schema_version_offset": cal.schema_version_offset,
            "block_size": cal.block_size,
            "block_size_offset": cal.block_size_offset,
            "trailing_crc32": cal.trailing_crc32,
            "default_bytes_hex": encode_hex(cal.default_bytes),
            "cfg_dir": cal.cfg_dir,
            "default_cfg": cal.default_cfg,
            "xcp": xcp_json,
            "fields": fields,
            "tables_2d": tables_2d,
            "curves_1d": curves_1d,
            "transfer_windows": transfer_windows
        })
    });

    let blackbox_json = spec.blackbox.as_ref().map(|bb| {
        let file_types: Vec<Value> = bb
            .file_types
            .iter()
            .map(|ft| {
                json!({
                    "ext": ft.ext,
                    "label": ft.label,
                    "decoder": ft.decoder
                })
            })
            .collect();
        json!({
            "ctrl_symbol": bb.ctrl_symbol,
            "buf_symbol": bb.buf_symbol,
            "chunk_capacity": bb.chunk_capacity,
            "backend": bb.backend.as_str(),
            "default_download_dir": bb.default_download_dir,
            "file_types": file_types
        })
    });

    let watches: Vec<Value> = spec
        .visualization
        .watches
        .iter()
        .map(|w| json!({ "pattern": w.pattern, "plot": w.plot }))
        .collect();

    let root = json!({
        "manifest_version": 1,
        "ecu": {
            "id": spec.ecu_id,
            "name": spec.ecu_name,
            "description": spec.description
        },
        "target": {
            "chip": spec.bsp.chip,
            "target_triple": spec.bsp.target_triple,
            "swd_speed_khz": spec.bsp.default_swd_speed_khz,
            "connect_under_reset": spec.bsp.connect_under_reset,
            "rtt_enabled": spec.rtt_enabled,
            "rtt_channel": spec.rtt_channel
        },
        "firmware": {
            "binary_name": spec.binary_name,
            "elf_candidates": elf_candidates,
            "preserve_cal_on_flash": spec.preserve_cal_on_flash
        },
        "rtm": rtm_json,
        "calibration": cal_json,
        "blackbox": blackbox_json,
        "visualization": {
            "default_tab": spec.visualization.default_tab.as_str(),
            "rate_hz": spec.visualization.rate_hz,
            "plot_layout": spec.visualization.plot_layout.as_str(),
            "time_window_s": spec.visualization.time_window_s,
            "rtt_default_filter": spec.visualization.rtt_default_filter,
            "watches": watches
        }
    });

    serde_json::to_string_pretty(&root).map_err(|e| format!("JSON serialize error: {e}"))
}

/// Writes `rust_tooner.json` to an explicit file path.
pub fn emit_manifest_to_path(spec: &ToonerEcuSpec, out_path: &Path) -> Result<(), String> {
    let json = to_manifest_json(spec)?;
    if let Some(parent) = out_path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("create_dir_all {}: {e}", parent.display()))?;
        }
    }
    fs::write(out_path, json).map_err(|e| format!("write {}: {e}", out_path.display()))
}

/// Intended to be called from an ECU firmware crate's `build.rs`.
///
/// Writes `<CARGO_MANIFEST_DIR>/rust_tooner.json` AND `<OUT_DIR>/tooner_section.rs`
/// (a non-alloc `#[link_section = ".rust_tooner"]` static byte array that embeds the
/// manifest into the ELF with 0 bytes of target Flash/RAM usage).
pub fn emit_from_build_rs(spec: &ToonerEcuSpec) -> Result<PathBuf, String> {
    println!("cargo:rerun-if-changed=build.rs");
    let manifest_dir = std::env::var("CARGO_MANIFEST_DIR")
        .map_err(|e| format!("CARGO_MANIFEST_DIR not set: {e}"))?;
    let json = to_manifest_json(spec)?;
    let out_json = PathBuf::from(manifest_dir).join("rust_tooner.json");
    fs::write(&out_json, json.as_bytes())
        .map_err(|e| format!("write {}: {e}", out_json.display()))?;

    if let Ok(out_dir) = std::env::var("OUT_DIR") {
        let bytes = json.as_bytes();
        let mut rs = String::with_capacity(bytes.len() * 5 + 256);
        rs.push_str("#[used]\n#[link_section = \".rust_tooner\"]\npub static RUST_TOONER_MANIFEST_BYTES: [u8; ");
        rs.push_str(&bytes.len().to_string());
        rs.push_str("] = [");
        for (i, b) in bytes.iter().enumerate() {
            if i % 16 == 0 {
                rs.push_str("\n    ");
            }
            use std::fmt::Write;
            let _ = write!(rs, "0x{b:02X}, ");
        }
        rs.push_str("\n];\n");
        let section_rs = PathBuf::from(out_dir).join("tooner_section.rs");
        fs::write(&section_rs, rs).map_err(|e| format!("write {}: {e}", section_rs.display()))?;
    }

    Ok(out_json)
}

#[allow(dead_code)]
fn _keep_scalar_kind_imported(_: CalScalarKind) {}

#[cfg(test)]
mod tests {
    use super::*;
    use ecu_core::rtm::RtmTaskSpec;
    use ecu_core::blackbox::BlackboxBackendKind;
    use ecu_core::tooner::*;

    const fn make_valid_16b_cal(magic: u32, ver: u16, led_ms: u16) -> [u8; 16] {
        let m = magic.to_le_bytes();
        let v = ver.to_le_bytes();
        let s = 16u16.to_le_bytes();
        let l = led_ms.to_le_bytes();
        let mut b = [
            m[0], m[1], m[2], m[3], v[0], v[1], s[0], s[1], l[0], l[1], 0, 0, 0, 0, 0, 0,
        ];
        // Compute CRC-32 IEEE at compile time
        let mut crc = 0xFFFF_FFFFu32;
        let mut i = 0;
        while i < 12 {
            crc ^= b[i] as u32;
            let mut k = 0;
            while k < 8 {
                let mask = if (crc & 1) != 0 { 0xEDB8_8320u32 } else { 0 };
                crc = (crc >> 1) ^ mask;
                k += 1;
            }
            i += 1;
        }
        let c = (!crc).to_le_bytes();
        b[12] = c[0];
        b[13] = c[1];
        b[14] = c[2];
        b[15] = c[3];
        b
    }

    #[test]
    fn generates_valid_manifests_for_h723_f103_and_f042() {
        static F103_BYTES: [u8; 16] = make_valid_16b_cal(0x4544_4731, 1, 250);
        static TASKS: [RtmTaskSpec; 2] = [
            RtmTaskSpec {
                name: "fast_1khz",
                budget_us: 300,
                expected_100ms_bounds: Some((90, 110)),
                fault_debounce_windows: 2,
                hard_stall_windows: 3,
            },
            RtmTaskSpec::unsupervised("can_rx", 200),
        ];
        static FIELDS: [CalFieldSpec; 1] = [CalFieldSpec::new(
            "led_blink_period_ms",
            "LED Blink Half-Period",
            "System",
            "ms",
            8,
            CalScalarKind::U16,
            20.0,
            5000.0,
        )
        .with_quick_poke(true)];
        static WATCHES: [ToonerWatchSpec; 2] = [
            ToonerWatchSpec::new("RTM_LIVE_RAM.cpu_load_pct_x10", true),
            ToonerWatchSpec::new("WORKING_CAL_RAM.*", false),
        ];

        let f103_spec = ToonerEcuSpec {
            ecu_id: "f103-node",
            ecu_name: "Blue Pill Edge Node",
            description: "STM32F103 CAN sensor node",
            binary_name: "f103-node-fw",
            elf_candidates: &[],
            preserve_cal_on_flash: true,
            rtt_enabled: true,
            rtt_channel: 0,
            bsp: TOONER_BSP_F103C8,
            rtm_symbol: Some("RTM_LIVE_RAM"),
            rtm_tasks: &TASKS,
            calibration: Some(ToonerCalSpec {
                working_ram_symbol: "WORKING_CAL_RAM",
                flash_symbol: "REF_CAL_FLASH_BYTES",
                magic: 0x4544_4731,
                magic_offset: 0,
                schema_version: 1,
                schema_version_offset: 4,
                block_size: 16,
                block_size_offset: 6,
                trailing_crc32: true,
                default_bytes: &F103_BYTES,
                cfg_dir: "calibrations",
                default_cfg: None,
                xcp: Some(XcpCanSpec {
                    rx_can_id: 0x700,
                    tx_can_id: 0x701,
                    baudrate: 500_000,
                }),
                fields: &FIELDS,
                tables_2d: &[],
                curves_1d: &[],
                transfer_windows: &[],
            }),
            blackbox: Some(ToonerBlackboxSpec {
                ctrl_symbol: "BLACKBOX_SWD_CTRL",
                buf_symbol: "BLACKBOX_SWD_BUF",
                chunk_capacity: 4096,
                backend: BlackboxBackendKind::Fat32Sd,
                default_download_dir: "logs",
                file_types: {
                    static FT: [BlackboxFileTypeSpec; 2] = [
                        BlackboxFileTypeSpec::new("clg", "CAN Binary Log (.clg)", "raw"),
                        BlackboxFileTypeSpec::new("defmt", "defmt Log (.defmt)", "defmt"),
                    ];
                    &FT
                },
            }),
            visualization: ToonerVizSpec::default_for(&WATCHES),
        };
        let json_f103 = to_manifest_json(&f103_spec).expect("valid f103 manifest");
        let parsed: Value = serde_json::from_str(&json_f103).unwrap();
        assert_eq!(parsed["manifest_version"], 1);
        assert_eq!(parsed["target"]["chip"], "STM32F103C8Tx");
        assert_eq!(parsed["calibration"]["flash_addr"], "0x0800FC00");
        assert_eq!(parsed["blackbox"]["backend"], "fat32_sd");
        assert_eq!(parsed["blackbox"]["chunk_capacity"], 4096);
        assert_eq!(parsed["blackbox"]["file_types"][0]["ext"], "clg");

        // Telemetry-only F042 node (calibration = None)
        let f042_spec = ToonerEcuSpec {
            ecu_id: "f042-telem",
            ecu_name: "F042 Telemetry Node",
            description: "Lightweight edge sensor",
            binary_name: "f042-telem-fw",
            elf_candidates: &[],
            preserve_cal_on_flash: false,
            rtt_enabled: true,
            rtt_channel: 0,
            bsp: TOONER_BSP_F042K6,
            rtm_symbol: Some("RTM_LIVE_RAM"),
            rtm_tasks: &TASKS,
            calibration: None,
            blackbox: None,
            visualization: ToonerVizSpec::default_for(&WATCHES),
        };
        let json_f042 = to_manifest_json(&f042_spec).expect("valid f042 manifest");
        let parsed_f042: Value = serde_json::from_str(&json_f042).unwrap();
        assert_eq!(parsed_f042["target"]["target_triple"], "thumbv6m-none-eabi");
        assert!(parsed_f042["calibration"].is_null());

        // H723 check
        let mut h7_spec = f103_spec;
        h7_spec.bsp = TOONER_BSP_H723;
        h7_spec.ecu_id = "h723-sup";
        let json_h7 = to_manifest_json(&h7_spec).expect("valid h723 manifest");
        let parsed_h7: Value = serde_json::from_str(&json_h7).unwrap();
        assert_eq!(parsed_h7["calibration"]["flash_write_align"], 32);
    }

    #[test]
    fn rejects_bad_crc_and_out_of_bounds_field_offset() {
        static BAD_CRC: [u8; 16] = {
            let mut b = make_valid_16b_cal(0x4544_4731, 1, 100);
            b[15] ^= 0xFF;
            b
        };
        static GOOD_BYTES: [u8; 16] = make_valid_16b_cal(0x4544_4731, 1, 100);
        static FIELDS_OOB: [CalFieldSpec; 1] = [CalFieldSpec::new(
            "bad",
            "Bad",
            "Sys",
            "ms",
            12,
            CalScalarKind::U16,
            0.0,
            10.0,
        )];
        let spec = ToonerEcuSpec {
            ecu_id: "bad",
            ecu_name: "Bad",
            description: "",
            binary_name: "bad",
            elf_candidates: &[],
            preserve_cal_on_flash: true,
            rtt_enabled: true,
            rtt_channel: 0,
            bsp: TOONER_BSP_F042K6,
            rtm_symbol: None,
            rtm_tasks: &[],
            calibration: Some(ToonerCalSpec {
                working_ram_symbol: "WORKING_CAL_RAM",
                flash_symbol: "REF_CAL_FLASH_BYTES",
                magic: 0x4544_4731,
                magic_offset: 0,
                schema_version: 1,
                schema_version_offset: 4,
                block_size: 16,
                block_size_offset: 6,
                trailing_crc32: true,
                default_bytes: &BAD_CRC,
                cfg_dir: "calibrations",
                default_cfg: None,
                xcp: None,
                fields: &FIELDS_OOB,
                tables_2d: &[],
                curves_1d: &[],
                transfer_windows: &[],
            }),
            blackbox: None,
            visualization: ToonerVizSpec::default_for(&[]),
        };
        assert!(validate_ecu_spec(&spec).is_err());

        let mut spec2 = spec;
        if let Some(ref mut c) = spec2.calibration {
            c.default_bytes = &GOOD_BYTES;
        }
        let err = validate_ecu_spec(&spec2).unwrap_err();
        assert!(err.contains("exceeds payload_end"));
    }
}
