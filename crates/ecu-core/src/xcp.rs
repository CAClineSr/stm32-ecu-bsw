//! Pure `#![no_std]` generic **ASAM XCP-on-CAN (v1.0)** calibration slave for live RAM
//! tuning and Reference/Working Page switching (compatible with Vector CANape, ETAS INCA,
//! HANtune, open-source `pyxcp`, and RustTooner).
//!
//! ## Safety Boundaries
//! - Memory reads (`UPLOAD`/`SHORT_UPLOAD`) and writes (`DOWNLOAD`) are strictly sandboxed
//!   to `[cal_base_addr .. cal_base_addr + SIZE]`. Arbitrary MCU memory access is rejected
//!   with `ERR_ACCESS_DENIED (0x25)`.
//! - **Page `0` = Working Page (RAM)** (read/write, live tunable while running).
//! - **Page `1` = Reference Page (Flash)** (read-only baseline).
//! - Every `DOWNLOAD` write validates via `T::from_bytes` (after re-stamping CRC on a scratch
//!   copy); partial or out-of-bounds multi-byte writes leave `active_cal` untouched!

use crate::cal::CalibrationImage;
use crate::crc::crc32_ieee;

/// Default XCP-on-CAN standard 11-bit Command Receive Object (Master -> ECU).
pub const XCP_DEFAULT_RX_ID: u32 = 0x700;
/// Default XCP-on-CAN standard 11-bit Data Transmission Object (ECU -> Master).
pub const XCP_DEFAULT_TX_ID: u32 = 0x701;

// --- ASAM XCP Standard Command Codes (CMD) ---
const CMD_CONNECT: u8 = 0xFF;
const CMD_DISCONNECT: u8 = 0xFE;
const CMD_GET_STATUS: u8 = 0xFD;
const CMD_SET_MTA: u8 = 0xF6;
const CMD_UPLOAD: u8 = 0xF5;
const CMD_SHORT_UPLOAD: u8 = 0xF4;
const CMD_BUILD_CHECKSUM: u8 = 0xF3;
const CMD_DOWNLOAD: u8 = 0xF0;
const CMD_SET_CAL_PAGE: u8 = 0xEB;
const CMD_GET_CAL_PAGE: u8 = 0xEA;
const CMD_COPY_CAL_PAGE: u8 = 0xE9;

// --- XCP Response Packet Identifiers ---
const PID_RES: u8 = 0xFF;
const PID_ERR: u8 = 0xFE;

// --- XCP Standard Error Codes ---
const ERR_CMD_UNKNOWN: u8 = 0x20;
const ERR_OUT_OF_RANGE: u8 = 0x22;
const ERR_WRITE_PROTECTED: u8 = 0x23;
const ERR_ACCESS_DENIED: u8 = 0x25;
const ERR_PAGE_NOT_VALID: u8 = 0x26;

/// Calibration page identifiers (ASAM XCP Segment 0).
pub const PAGE_WORKING_RAM: u8 = 0;
pub const PAGE_REFERENCE_FLASH: u8 = 1;

/// Fixed 8-byte XCP-on-CAN response frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct XcpResponse {
    pub len: u8,
    pub data: [u8; 8],
}

impl XcpResponse {
    fn ok(bytes: &[u8]) -> Self {
        let mut data = [0u8; 8];
        let n = bytes.len().min(7);
        data[0] = PID_RES;
        data[1..1 + n].copy_from_slice(&bytes[..n]);
        Self {
            len: (1 + n) as u8,
            data,
        }
    }

    fn err(code: u8) -> Self {
        let mut data = [0u8; 8];
        data[0] = PID_ERR;
        data[1] = code;
        Self { len: 2, data }
    }
}

/// Pure `#![no_std]` XCP-on-CAN calibration slave holding Reference (Flash snapshot)
/// and Working (RAM tunable) pages for any [`CalibrationImage<SIZE>`].
#[derive(Debug, Clone)]
pub struct XcpCalibrationSlave<T: CalibrationImage<SIZE>, const SIZE: usize> {
    connected: bool,
    cal_base_addr: u32,
    mta: u32,
    ecu_page: u8,
    xcp_page: u8,
    reference_bytes: [u8; SIZE],
    working_bytes: [u8; SIZE],
    active_cal: T,
}

impl<T: CalibrationImage<SIZE>, const SIZE: usize> XcpCalibrationSlave<T, SIZE> {
    /// Creates a new XCP slave initialized from `reference_cal` at `cal_base_addr`.
    pub fn new(reference_cal: T, cal_base_addr: u32) -> Self {
        assert!(SIZE >= 4, "calibration image must include trailing CRC-32");
        let raw = reference_cal.to_bytes();
        Self {
            connected: false,
            cal_base_addr,
            mta: cal_base_addr,
            ecu_page: PAGE_WORKING_RAM,
            xcp_page: PAGE_WORKING_RAM,
            reference_bytes: raw,
            working_bytes: raw,
            active_cal: reference_cal,
        }
    }

    /// Returns the currently active, bounds-checked calibration image for the control loop.
    #[inline]
    pub const fn active_calibration(&self) -> &T {
        &self.active_cal
    }

    /// Returns the raw working RAM byte image with a freshly stamped CRC-32.
    #[inline]
    pub fn working_bytes_with_crc(&mut self) -> Result<[u8; SIZE], ()> {
        let mut cal = self.try_decode_working()?;
        cal.refresh_crc();
        self.working_bytes = cal.to_bytes();
        Ok(self.working_bytes)
    }

    /// Processes one incoming 8-byte XCP CRO CAN frame and returns
    /// `(response_frame, cal_updated)` where `cal_updated == true` means the caller
    /// should push `self.active_calibration()` into its controller.
    pub fn handle_cro(&mut self, cro: &[u8]) -> (Option<XcpResponse>, bool) {
        if cro.is_empty() {
            return (None, false);
        }
        let cmd = cro[0];

        if !self.connected && cmd != CMD_CONNECT {
            return (None, false);
        }

        match cmd {
            CMD_CONNECT => {
                self.connected = true;
                // Resource = 0x01 (CAL/PAG), CommModeBasic = 0x00 (Intel LE, byte granularity),
                // MAX_CTO = 8, MAX_DTO = 8 (u16 LE), Protocol v1, Transport v1.
                (
                    Some(XcpResponse::ok(&[0x01, 0x00, 0x08, 0x08, 0x00, 0x01, 0x01])),
                    false,
                )
            }
            CMD_DISCONNECT => {
                self.connected = false;
                (Some(XcpResponse::ok(&[])), false)
            }
            CMD_GET_STATUS => (Some(XcpResponse::ok(&[0x00, 0x00, 0x00, 0x00, 0x00])), false),
            CMD_SET_MTA => {
                if cro.len() < 8 {
                    return (Some(XcpResponse::err(ERR_OUT_OF_RANGE)), false);
                }
                let addr = u32::from_le_bytes([cro[4], cro[5], cro[6], cro[7]]);
                self.mta = addr;
                (Some(XcpResponse::ok(&[])), false)
            }
            CMD_UPLOAD => {
                if cro.len() < 2 {
                    return (Some(XcpResponse::err(ERR_OUT_OF_RANGE)), false);
                }
                let count = cro[1] as usize;
                (Some(self.do_upload(count)), false)
            }
            CMD_SHORT_UPLOAD => {
                if cro.len() < 8 {
                    return (Some(XcpResponse::err(ERR_OUT_OF_RANGE)), false);
                }
                let count = cro[1] as usize;
                self.mta = u32::from_le_bytes([cro[4], cro[5], cro[6], cro[7]]);
                (Some(self.do_upload(count)), false)
            }
            CMD_DOWNLOAD => {
                if cro.len() < 2 {
                    return (Some(XcpResponse::err(ERR_OUT_OF_RANGE)), false);
                }
                let count = cro[1] as usize;
                if count == 0 || count > 6 || cro.len() < 2 + count {
                    return (Some(XcpResponse::err(ERR_OUT_OF_RANGE)), false);
                }
                if self.xcp_page != PAGE_WORKING_RAM {
                    return (Some(XcpResponse::err(ERR_WRITE_PROTECTED)), false);
                }
                let Some(offset) = self.mta_to_offset(count) else {
                    return (Some(XcpResponse::err(ERR_ACCESS_DENIED)), false);
                };
                self.working_bytes[offset..offset + count].copy_from_slice(&cro[2..2 + count]);
                self.mta = self.mta.wrapping_add(count as u32);

                let updated = self.try_refresh_active();
                (Some(XcpResponse::ok(&[])), updated)
            }
            CMD_BUILD_CHECKSUM => {
                if cro.len() < 8 {
                    return (Some(XcpResponse::err(ERR_OUT_OF_RANGE)), false);
                }
                let block_len = u32::from_le_bytes([cro[4], cro[5], cro[6], cro[7]]) as usize;
                let Some(offset) = self.mta_to_offset(block_len) else {
                    return (Some(XcpResponse::err(ERR_ACCESS_DENIED)), false);
                };
                let src = self.page_slice(self.xcp_page);
                let crc = crc32_ieee(&src[offset..offset + block_len]);
                let cb = crc.to_le_bytes();
                // Checksum type 0x09 = XCP_CRC_32, reserved 2 bytes, then 32-bit CRC LE.
                (
                    Some(XcpResponse::ok(&[0x09, 0x00, 0x00, cb[0], cb[1], cb[2], cb[3]])),
                    false,
                )
            }
            CMD_SET_CAL_PAGE => {
                if cro.len() < 4 {
                    return (Some(XcpResponse::err(ERR_OUT_OF_RANGE)), false);
                }
                let mode = cro[1];
                let segment = cro[2];
                let page = cro[3];
                if segment != 0 || (page != PAGE_WORKING_RAM && page != PAGE_REFERENCE_FLASH) {
                    return (Some(XcpResponse::err(ERR_PAGE_NOT_VALID)), false);
                }
                if (mode & 0x01) != 0 {
                    self.ecu_page = page;
                }
                if (mode & 0x02) != 0 {
                    self.xcp_page = page;
                }
                let updated = self.try_refresh_active();
                (Some(XcpResponse::ok(&[])), updated)
            }
            CMD_GET_CAL_PAGE => {
                if cro.len() < 3 {
                    return (Some(XcpResponse::err(ERR_OUT_OF_RANGE)), false);
                }
                let mode = cro[1];
                let page = if (mode & 0x01) != 0 {
                    self.ecu_page
                } else {
                    self.xcp_page
                };
                (Some(XcpResponse::ok(&[0x00, 0x00, page])), false)
            }
            CMD_COPY_CAL_PAGE => {
                if cro.len() < 5 {
                    return (Some(XcpResponse::err(ERR_OUT_OF_RANGE)), false);
                }
                let src_seg = cro[1];
                let src_page = cro[2];
                let dst_seg = cro[3];
                let dst_page = cro[4];
                if src_seg != 0 || dst_seg != 0 {
                    return (Some(XcpResponse::err(ERR_PAGE_NOT_VALID)), false);
                }
                if src_page == PAGE_REFERENCE_FLASH && dst_page == PAGE_WORKING_RAM {
                    self.working_bytes = self.reference_bytes;
                    let updated = self.try_refresh_active();
                    (Some(XcpResponse::ok(&[])), updated)
                } else {
                    (Some(XcpResponse::err(ERR_WRITE_PROTECTED)), false)
                }
            }
            _ => (Some(XcpResponse::err(ERR_CMD_UNKNOWN)), false),
        }
    }

    fn do_upload(&mut self, count: usize) -> XcpResponse {
        if count == 0 || count > 7 {
            return XcpResponse::err(ERR_OUT_OF_RANGE);
        }
        let Some(offset) = self.mta_to_offset(count) else {
            return XcpResponse::err(ERR_ACCESS_DENIED);
        };
        let src = self.page_slice(self.xcp_page);
        let mut out = [0u8; 7];
        out[..count].copy_from_slice(&src[offset..offset + count]);
        self.mta = self.mta.wrapping_add(count as u32);
        XcpResponse::ok(&out[..count])
    }

    fn page_slice(&self, page: u8) -> &[u8; SIZE] {
        if page == PAGE_REFERENCE_FLASH {
            &self.reference_bytes
        } else {
            &self.working_bytes
        }
    }

    fn mta_to_offset(&self, len: usize) -> Option<usize> {
        let rel = self.mta.checked_sub(self.cal_base_addr)? as usize;
        if rel.checked_add(len)? <= SIZE {
            Some(rel)
        } else {
            None
        }
    }

    fn try_decode_working(&self) -> Result<T, ()> {
        let mut tmp = self.working_bytes;
        let crc = crc32_ieee(&tmp[..SIZE - 4]);
        tmp[SIZE - 4..].copy_from_slice(&crc.to_le_bytes());
        T::from_bytes(&tmp).map_err(|_| ())
    }

    fn try_refresh_active(&mut self) -> bool {
        let candidate = if self.ecu_page == PAGE_REFERENCE_FLASH {
            T::from_bytes(&self.reference_bytes).ok()
        } else {
            self.try_decode_working().ok()
        };
        if let Some(cal) = candidate {
            if cal != self.active_cal {
                self.active_cal = cal;
                return true;
            }
        }
        false
    }
}
