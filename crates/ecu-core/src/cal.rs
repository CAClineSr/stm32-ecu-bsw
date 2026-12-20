//! Generic Flash/RAM calibration image contract shared across XCP-on-CAN, SWD RAM
//! Working Page polling, and internal Flash commit writers.

/// Validation errors returned when loading a binary calibration block from Flash, SWD, or XCP.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalError {
    /// Input byte slice is smaller than the calibration block size.
    InvalidLength,
    /// `magic` header did not match (e.g., erased Flash `0xFFFF_FFFF`).
    InvalidMagic(u32),
    /// `schema_version` or `block_size` does not match this firmware build.
    SchemaMismatch { version: u16, size: u16 },
    /// IEEE CRC-32 mismatch (corrupt Flash write or partial transfer).
    CrcMismatch { expected: u32, actual: u32 },
    /// Calibration values failed physical/safety range checks.
    OutOfRange,
}

/// Trait implemented by ECU-specific `#[repr(C)]` calibration blocks with a trailing
/// 4-byte little-endian IEEE CRC-32 checksum.
pub trait CalibrationImage<const SIZE: usize>: Copy + PartialEq {
    /// Serializes this calibration block into its exact little-endian byte image.
    fn to_bytes(&self) -> [u8; SIZE];

    /// Parses and validates a binary image (magic, schema, CRC-32, and physical bounds).
    fn from_bytes(bytes: &[u8]) -> Result<Self, CalError>;

    /// Validates physical and safety bounds without requiring a valid CRC.
    fn validate_bounds(&self) -> Result<(), CalError>;

    /// Stamps header metadata (magic/schema/size) and recomputes the trailing IEEE CRC-32.
    fn refresh_crc(&mut self);
}
