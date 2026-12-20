//! Checksum utilities (`const fn` IEEE 802.3 CRC-32 and CRC-16/CCITT-FALSE).

/// Computes standard IEEE 802.3 CRC-32 (`0xEDB8_8320` reflected polynomial).
#[inline]
pub fn crc32_ieee(bytes: &[u8]) -> u32 {
    crc32_ieee_slice(bytes, bytes.len())
}

/// `const fn` IEEE 802.3 CRC-32 over `bytes[..len]` so Flash calibration tables
/// can embed compile-time checksums.
pub const fn crc32_ieee_slice(bytes: &[u8], len: usize) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    let mut i = 0;
    while i < len {
        crc ^= bytes[i] as u32;
        let mut bit = 0;
        while bit < 8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
            bit += 1;
        }
        i += 1;
    }
    !crc
}

/// Computes CRC-16/CCITT-FALSE (poly `0x1021`, init `0xFFFF`).
#[inline]
pub const fn crc16_ccitt(bytes: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    let mut i = 0;
    while i < bytes.len() {
        crc ^= (bytes[i] as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
            bit += 1;
        }
        i += 1;
    }
    crc
}
