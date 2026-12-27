//! Pure `#![no_std]` `const`-constructible `RustTooner` project/ECU descriptor types
//! and canonical STM32 BSP target constants.
//!
//! Firmware `*-core` crates construct [`ToonerEcuSpec`] at compile time (using
//! `core::mem::offset_of!`, `&SPECS`, and the host-safe `TOONER_BSP_*` constants
//! defined here) and pass it to `ecu_tooner_gen::emit_from_build_rs` in `build.rs`
//! to generate `rust_tooner.json` and an optional zero-Flash `.rust_tooner (INFO)`
//! ELF section without pulling any Cortex-M HAL / `ecu-bsp-*` crate into host builds.

use crate::blackbox::BlackboxBackendKind;
use crate::rtm::RtmTaskSpec;

/// Hardware target & calibration Flash geometry descriptor for an STM32 BSP.
///
/// Canonical constants (`TOONER_BSP_H723`, `TOONER_BSP_F103C8`, `TOONER_BSP_F103CB`,
/// `TOONER_BSP_F042K6`, `TOONER_BSP_F042F6`, `TOONER_BSP_F042C6`, `TOONER_BSP_F042F4`)
/// live in `ecu-core` so host `build.rs` scripts and `*-core` crates can use them on
/// Windows/Linux/macOS with zero HAL dependencies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BspToonerSpec {
    pub chip: &'static str,
    pub target_triple: &'static str,
    pub cal_flash_addr: u32,
    pub cal_flash_region_size: u32,
    pub cal_flash_write_align: u32,
    pub cal_flash_section: &'static str,
    pub cal_flash_label: &'static str,
    pub default_swd_speed_khz: u32,
    pub connect_under_reset: bool,
}

/// `RustTooner` hardware target & calibration Flash descriptor for STM32H723ZGT6 / FK723M1-ZGT6.
pub const TOONER_BSP_H723: BspToonerSpec = BspToonerSpec {
    chip: "STM32H723ZGTx",
    target_triple: "thumbv7em-none-eabihf",
    cal_flash_addr: 0x080E_0000,
    cal_flash_region_size: 128 * 1024,
    cal_flash_write_align: 32,
    cal_flash_section: ".cal_flash",
    cal_flash_label: "Sector 7 CAL_FLASH",
    default_swd_speed_khz: 8000,
    connect_under_reset: false,
};

/// `RustTooner` hardware target & calibration Flash descriptor for STM32F103C8T6 (64 KiB Flash).
pub const TOONER_BSP_F103C8: BspToonerSpec = BspToonerSpec {
    chip: "STM32F103C8Tx",
    target_triple: "thumbv7m-none-eabi",
    cal_flash_addr: 0x0800_FC00,
    cal_flash_region_size: 1024,
    cal_flash_write_align: 4,
    cal_flash_section: ".cal_flash",
    cal_flash_label: "Page 63 CAL_FLASH",
    default_swd_speed_khz: 1000,
    connect_under_reset: false,
};

/// `RustTooner` hardware target & calibration Flash descriptor for STM32F103CBT6 (128 KiB Flash).
pub const TOONER_BSP_F103CB: BspToonerSpec = BspToonerSpec {
    chip: "STM32F103CBTx",
    target_triple: "thumbv7m-none-eabi",
    cal_flash_addr: 0x0801_FC00,
    cal_flash_region_size: 1024,
    cal_flash_write_align: 4,
    cal_flash_section: ".cal_flash",
    cal_flash_label: "Page 127 CAL_FLASH",
    default_swd_speed_khz: 1000,
    connect_under_reset: false,
};

const fn make_f042_bsp(chip: &'static str, cal_flash_addr: u32, label: &'static str) -> BspToonerSpec {
    BspToonerSpec {
        chip,
        target_triple: "thumbv6m-none-eabi",
        cal_flash_addr,
        cal_flash_region_size: 1024,
        cal_flash_write_align: 4,
        cal_flash_section: ".cal_flash",
        cal_flash_label: label,
        default_swd_speed_khz: 1000,
        connect_under_reset: false,
    }
}

/// `RustTooner` BSP descriptor for STM32F042K6T6 (32 KiB Flash, 6 KiB RAM).
pub const TOONER_BSP_F042K6: BspToonerSpec =
    make_f042_bsp("STM32F042K6Tx", 0x0800_7C00, "Page 31 CAL_FLASH");
/// `RustTooner` BSP descriptor for STM32F042F6P6 (32 KiB Flash, 6 KiB RAM).
pub const TOONER_BSP_F042F6: BspToonerSpec =
    make_f042_bsp("STM32F042F6Px", 0x0800_7C00, "Page 31 CAL_FLASH");
/// `RustTooner` BSP descriptor for STM32F042C6T6 (32 KiB Flash, 6 KiB RAM).
pub const TOONER_BSP_F042C6: BspToonerSpec =
    make_f042_bsp("STM32F042C6Tx", 0x0800_7C00, "Page 31 CAL_FLASH");
/// `RustTooner` BSP descriptor for STM32F042F4P6 (16 KiB Flash, 6 KiB RAM).
pub const TOONER_BSP_F042F4: BspToonerSpec =
    make_f042_bsp("STM32F042F4Px", 0x0800_3C00, "Page 15 CAL_FLASH");

/// Supported scalar types for calibration fields, axes, curves, and 2D tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalScalarKind {
    Bool,
    U8,
    I8,
    U16,
    I16,
    U32,
    I32,
    F32,
}

impl CalScalarKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Bool => "bool",
            Self::U8 => "u8",
            Self::I8 => "i8",
            Self::U16 => "u16",
            Self::I16 => "i16",
            Self::U32 => "u32",
            Self::I32 => "i32",
            Self::F32 => "f32",
        }
    }

    pub const fn byte_size(self) -> usize {
        match self {
            Self::Bool | Self::U8 | Self::I8 => 1,
            Self::U16 | Self::I16 => 2,
            Self::U32 | Self::I32 | Self::F32 => 4,
        }
    }
}

/// Optional enum label mapping for integer calibration fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CalEnumVariantSpec {
    pub value: i64,
    pub name: &'static str,
}

/// One scalar calibration field inside a `#[repr(C)]` `CalibrationImage<SIZE>` struct.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalFieldSpec {
    pub key: &'static str,
    pub label: &'static str,
    pub group: &'static str,
    pub unit: &'static str,
    pub offset: usize,
    pub scalar: CalScalarKind,
    pub min: f64,
    pub max: f64,
    pub step: f64,
    pub precision: u8,
    pub quick_poke: bool,
    pub enum_variants: &'static [CalEnumVariantSpec],
}

impl CalFieldSpec {
    pub const fn new(
        key: &'static str,
        label: &'static str,
        group: &'static str,
        unit: &'static str,
        offset: usize,
        scalar: CalScalarKind,
        min: f64,
        max: f64,
    ) -> Self {
        Self {
            key,
            label,
            group,
            unit,
            offset,
            scalar,
            min,
            max,
            step: 1.0,
            precision: 0,
            quick_poke: false,
            enum_variants: &[],
        }
    }

    pub const fn with_step(mut self, step: f64, precision: u8) -> Self {
        self.step = step;
        self.precision = precision;
        self
    }

    pub const fn with_quick_poke(mut self, quick_poke: bool) -> Self {
        self.quick_poke = quick_poke;
        self
    }

    pub const fn with_enums(mut self, variants: &'static [CalEnumVariantSpec]) -> Self {
        self.enum_variants = variants;
        self
    }
}

/// Breakpoint axis descriptor for 1D curves and 2D LUTs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalAxisSpec {
    pub key: &'static str,
    pub label: &'static str,
    pub unit: &'static str,
    pub len: usize,
    pub offset: usize,
    pub scalar: CalScalarKind,
    pub min: f64,
    pub max: f64,
    pub step: f64,
    pub precision: u8,
    pub strictly_ascending: bool,
}

/// 2D lookup table descriptor (`rows * cols` row-major elements).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalTable2dSpec {
    pub key: &'static str,
    pub label: &'static str,
    pub group: &'static str,
    pub unit: &'static str,
    pub rows: usize,
    pub cols: usize,
    pub offset: usize,
    pub scalar: CalScalarKind,
    pub min: f64,
    pub max: f64,
    pub step: f64,
    pub precision: u8,
    pub row_axis: CalAxisSpec,
    pub col_axis: CalAxisSpec,
    pub scale_by_field: Option<&'static str>,
    pub scale_unit: Option<&'static str>,
}

/// 1D lookup curve descriptor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalCurve1dSpec {
    pub key: &'static str,
    pub label: &'static str,
    pub group: &'static str,
    pub unit: &'static str,
    pub len: usize,
    pub offset: usize,
    pub scalar: CalScalarKind,
    pub min: f64,
    pub max: f64,
    pub step: f64,
    pub precision: u8,
    pub axis: CalAxisSpec,
}

/// One sensor track inside a [`CalTransferWindowSpec`] plot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CalTrackWindowSpec {
    pub name: &'static str,
    pub min_field: &'static str,
    pub max_field: &'static str,
    pub fault_low_field: Option<&'static str>,
    pub fault_high_field: Option<&'static str>,
}

/// Linear transfer / fault-window visualization card (e.g. dual-track pedal or pressure sensors).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CalTransferWindowSpec {
    pub label: &'static str,
    pub group: &'static str,
    pub x_label: &'static str,
    pub y_label: &'static str,
    pub tracks: &'static [CalTrackWindowSpec],
}

/// Optional XCP-on-CAN metadata for A2L export.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct XcpCanSpec {
    pub rx_can_id: u32,
    pub tx_can_id: u32,
    pub baudrate: u32,
}

/// Complete calibration block descriptor for an ECU.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToonerCalSpec {
    pub working_ram_symbol: &'static str,
    pub flash_symbol: &'static str,
    pub magic: u32,
    pub magic_offset: usize,
    pub schema_version: u16,
    pub schema_version_offset: usize,
    pub block_size: usize,
    pub block_size_offset: usize,
    pub trailing_crc32: bool,
    pub default_bytes: &'static [u8],
    pub cfg_dir: &'static str,
    pub default_cfg: Option<&'static str>,
    pub xcp: Option<XcpCanSpec>,
    pub fields: &'static [CalFieldSpec],
    pub tables_2d: &'static [CalTable2dSpec],
    pub curves_1d: &'static [CalCurve1dSpec],
    pub transfer_windows: &'static [CalTransferWindowSpec],
}

/// Default plot layout for the Live RAM scope.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToonerPlotLayout {
    Stacked,
    Combined,
}

impl ToonerPlotLayout {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Stacked => "stacked",
            Self::Combined => "combined",
        }
    }
}

/// Default tab to focus when opening an ECU project in RustTooner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToonerTab {
    Parameters,
    Tables,
    RamWatch,
    Rtm,
    BenchDiff,
    Blackbox,
    SwdConsole,
}

impl ToonerTab {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Parameters => "parameters",
            Self::Tables => "tables",
            Self::RamWatch => "ram_watch",
            Self::Rtm => "rtm",
            Self::BenchDiff => "bench_diff",
            Self::Blackbox => "blackbox",
            Self::SwdConsole => "swd_console",
        }
    }
}

/// Preloaded DWARF RAM watch rule (exact symbol path or `*` glob pattern).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ToonerWatchSpec {
    pub pattern: &'static str,
    pub plot: bool,
}

impl ToonerWatchSpec {
    pub const fn new(pattern: &'static str, plot: bool) -> Self {
        Self { pattern, plot }
    }
}

/// Default visualization & RTT preloading configuration for an ECU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ToonerVizSpec {
    pub default_tab: ToonerTab,
    pub rate_hz: u32,
    pub plot_layout: ToonerPlotLayout,
    pub time_window_s: u32,
    pub rtt_default_filter: &'static str,
    pub watches: &'static [ToonerWatchSpec],
}

impl ToonerVizSpec {
    pub const fn default_for(watches: &'static [ToonerWatchSpec]) -> Self {
        Self {
            default_tab: ToonerTab::RamWatch,
            rate_hz: 25,
            plot_layout: ToonerPlotLayout::Stacked,
            time_window_s: 30,
            rtt_default_filter: "",
            watches,
        }
    }
}


/// Known log file extension / decoder mapping emitted into `rust_tooner.json`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BlackboxFileTypeSpec {
    /// File extension without leading dot (e.g. `"clg"`, `"defmt"`, `"bin"`).
    pub ext: &'static str,
    /// Human-readable label shown in `RustTooner`.
    pub label: &'static str,
    /// Decoder name understood by `RustTooner` (`"raw"`, `"defmt"`, etc.).
    pub decoder: &'static str,
}

impl BlackboxFileTypeSpec {
    pub const fn new(ext: &'static str, label: &'static str, decoder: &'static str) -> Self {
        Self { ext, label, decoder }
    }
}

/// Optional black-box log SWD mailbox descriptor emitted into `rust_tooner.json`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ToonerBlackboxSpec {
    pub ctrl_symbol: &'static str,
    pub buf_symbol: &'static str,
    pub chunk_capacity: u32,
    pub backend: BlackboxBackendKind,
    pub default_download_dir: &'static str,
    pub file_types: &'static [BlackboxFileTypeSpec],
}

/// Top-level ECU project specification emitted by `ecu-tooner-gen` into `rust_tooner.json`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToonerEcuSpec {
    pub ecu_id: &'static str,
    pub ecu_name: &'static str,
    pub description: &'static str,
    pub binary_name: &'static str,
    pub elf_candidates: &'static [&'static str],
    pub preserve_cal_on_flash: bool,
    pub rtt_enabled: bool,
    pub rtt_channel: u8,
    pub bsp: BspToonerSpec,
    pub rtm_symbol: Option<&'static str>,
    pub rtm_tasks: &'static [RtmTaskSpec],
    pub calibration: Option<ToonerCalSpec>,
    pub blackbox: Option<ToonerBlackboxSpec>,
    pub visualization: ToonerVizSpec,
}
