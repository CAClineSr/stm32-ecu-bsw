//! Zero-allocation wire framing (`[ COBS( postcard(msg) || crc16_ccitt_le ) ] [ 0x00 ]`).

use serde::{Deserialize, Serialize};

use crate::crc::crc16_ccitt;

/// Codec and framing errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireError {
    /// Postcard serialization or deserialization failed.
    Postcard,
    /// Provided output buffer is too small.
    BufferTooSmall,
    /// COBS decoding failed (corrupt framing).
    InvalidCobs,
    /// Frame is shorter than minimum 2-byte CRC trailer.
    FrameTooShort,
    /// CRC-16/CCITT-FALSE checksum mismatch.
    CrcMismatch { expected: u16, actual: u16 },
    /// Streaming RX buffer overflowed before receiving `0x00` delimiter.
    RxOverflow,
}

/// Serializes any `Serialize` message into `out` as:
/// `[ COBS( postcard(msg) || crc16_le ) ] [ 0x00 ]`, using a stack scratch buffer of `MAX_RAW` bytes.
pub fn encode_frame_capped<'a, T: Serialize, const MAX_RAW: usize>(
    msg: &T,
    out: &'a mut [u8],
) -> Result<&'a [u8], WireError> {
    const { assert!(MAX_RAW >= 3) };
    let mut raw = [0u8; MAX_RAW];
    let used = postcard::to_slice(msg, &mut raw[..MAX_RAW - 2])
        .map_err(|_| WireError::Postcard)?
        .len();

    let crc = crc16_ccitt(&raw[..used]);
    raw[used..used + 2].copy_from_slice(&crc.to_le_bytes());
    let total_raw = used + 2;

    let max_cobs = cobs::max_encoding_length(total_raw) + 1;
    if out.len() < max_cobs {
        return Err(WireError::BufferTooSmall);
    }

    let cobs_len = cobs::encode(&raw[..total_raw], out);
    out[cobs_len] = 0x00;
    Ok(&out[..=cobs_len])
}

/// Decodes a single COBS-framed payload (with or without trailing `0x00`) and verifies
/// its CRC-16/CCITT-FALSE checksum before deserializing with `postcard`.
pub fn decode_frame_capped<T, const MAX_RAW: usize>(wire: &[u8]) -> Result<T, WireError>
where
    T: for<'de> Deserialize<'de>,
{
    const { assert!(MAX_RAW >= 3) };
    let trimmed = match wire.last() {
        Some(&0x00) => &wire[..wire.len() - 1],
        _ => wire,
    };
    if trimmed.is_empty() {
        return Err(WireError::FrameTooShort);
    }

    let mut raw = [0u8; MAX_RAW];
    let dec_len = cobs::decode(trimmed, &mut raw).map_err(|_| WireError::InvalidCobs)?;
    if dec_len < 3 {
        return Err(WireError::FrameTooShort);
    }

    let payload_len = dec_len - 2;
    let expected = u16::from_le_bytes([raw[payload_len], raw[payload_len + 1]]);
    let actual = crc16_ccitt(&raw[..payload_len]);
    if expected != actual {
        return Err(WireError::CrcMismatch { expected, actual });
    }

    postcard::from_bytes(&raw[..payload_len]).map_err(|_| WireError::Postcard)
}

/// Zero-allocation streaming COBS frame accumulator for DMA/FIFO UART RX byte chunks.
pub struct CobsStreamDecoder<const WIRE_CAP: usize, const RAW_CAP: usize = WIRE_CAP> {
    buf: heapless::Vec<u8, WIRE_CAP>,
}

impl<const WIRE_CAP: usize, const RAW_CAP: usize> Default for CobsStreamDecoder<WIRE_CAP, RAW_CAP> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const WIRE_CAP: usize, const RAW_CAP: usize> CobsStreamDecoder<WIRE_CAP, RAW_CAP> {
    pub const fn new() -> Self {
        Self {
            buf: heapless::Vec::new(),
        }
    }

    /// Feeds one byte from UART RX. Returns:
    /// - `Ok(None)` when accumulating mid-frame bytes
    /// - `Ok(Some(msg))` when a complete, CRC-valid packet is decoded
    /// - `Err(e)` when a corrupt or overflowing frame is discarded (auto-resets)
    pub fn push_byte<T>(&mut self, byte: u8) -> Result<Option<T>, WireError>
    where
        T: for<'de> Deserialize<'de>,
    {
        if byte == 0x00 {
            if self.buf.is_empty() {
                return Ok(None);
            }
            let res = decode_frame_capped::<T, RAW_CAP>(&self.buf);
            self.buf.clear();
            res.map(Some)
        } else {
            if self.buf.push(byte).is_err() {
                self.buf.clear();
                return Err(WireError::RxOverflow);
            }
            Ok(None)
        }
    }

    /// Discards any partially accumulated frame bytes.
    pub fn clear(&mut self) {
        self.buf.clear();
    }
}
