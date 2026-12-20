//! Hardware-independent automotive LIN 2.x (ISO 17987-3) protocol helpers
//! and streaming break/sync/PID/checksum RX state machine.

/// Standard automotive LIN 2.x baud rate (GM / ISO 17987-3).
pub const LIN_BAUD_BPS: u32 = 19_200;

/// Decoded LIN 2.x frame captured from the bus.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LinFrame {
    /// 6-bit unprotected frame ID (`0x00..=0x3F`).
    pub id: u8,
    /// 8-bit Protected ID (with P0/P1 parity bits).
    pub pid: u8,
    /// Number of payload bytes (`0..=8`, excluding checksum).
    pub len: u8,
    /// Payload bytes (`data[..len]`).
    pub data: [u8; 8],
    /// Received checksum byte.
    pub checksum: u8,
    /// `true` if either LIN 2.x Enhanced or LIN 1.3 Classic checksum matched.
    pub checksum_ok: bool,
}

/// Live LIN bus counters and last frame diagnostics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LinDiagnostics {
    pub breaks_rx: u32,
    pub bytes_rx: u32,
    pub frames_rx: u32,
    pub frames_tx: u32,
    pub last_id: u8,
    pub last_byte: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RxStage {
    WaitBreak,
    WaitSync,
    WaitPid,
    CollectData,
}

/// Stateful hardware-independent LIN 2.x frame decoder fed from a USART break detector and RX FIFO.
#[derive(Debug, Clone)]
pub struct LinRxParser {
    rx_stage: RxStage,
    cur_pid: u8,
    cur_id: u8,
    cur_buf: [u8; 9],
    cur_len: usize,
    pub diag: LinDiagnostics,
}

impl Default for LinRxParser {
    fn default() -> Self {
        Self::new()
    }
}

impl LinRxParser {
    pub const fn new() -> Self {
        Self {
            rx_stage: RxStage::WaitBreak,
            cur_pid: 0,
            cur_id: 0,
            cur_buf: [0u8; 9],
            cur_len: 0,
            diag: LinDiagnostics {
                breaks_rx: 0,
                bytes_rx: 0,
                frames_rx: 0,
                frames_tx: 0,
                last_id: 0,
                last_byte: 0,
            },
        }
    }

    /// Notifies the parser that a hardware 11-bit LIN Sync Break (`LBDF`) was detected.
    /// Finalizes any previous variable-length frame that collected at least 1 data byte + checksum.
    pub fn on_break(&mut self) -> Option<LinFrame> {
        self.diag.breaks_rx = self.diag.breaks_rx.wrapping_add(1);
        let completed = if self.rx_stage == RxStage::CollectData && self.cur_len >= 2 {
            Some(self.finalize_frame())
        } else {
            None
        };
        self.rx_stage = RxStage::WaitSync;
        self.cur_len = 0;
        completed
    }

    /// Feeds one received UART byte into the LIN state machine.
    /// Returns `Some(LinFrame)` as soon as a valid checksum closes the frame.
    pub fn push_byte(&mut self, b: u8) -> Option<LinFrame> {
        self.diag.bytes_rx = self.diag.bytes_rx.wrapping_add(1);
        self.diag.last_byte = b;

        match self.rx_stage {
            RxStage::WaitBreak => None,
            RxStage::WaitSync => {
                if b == 0x00 {
                    // Break character itself often clocks in 0x00 alongside LBDF.
                    return None;
                }
                if b == 0x55 {
                    self.rx_stage = RxStage::WaitPid;
                } else {
                    self.rx_stage = RxStage::WaitBreak;
                }
                None
            }
            RxStage::WaitPid => {
                let id = b & 0x3F;
                if lin_protected_id(id) == b {
                    self.cur_pid = b;
                    self.cur_id = id;
                    self.cur_len = 0;
                    self.rx_stage = RxStage::CollectData;
                } else {
                    self.rx_stage = RxStage::WaitBreak;
                }
                None
            }
            RxStage::CollectData => {
                if self.cur_len < self.cur_buf.len() {
                    self.cur_buf[self.cur_len] = b;
                    self.cur_len += 1;
                }
                if self.cur_len >= 2 {
                    let dlen = self.cur_len - 1;
                    let rx_csum = self.cur_buf[dlen];
                    let enh = lin_checksum(self.cur_pid, &self.cur_buf[..dlen], true);
                    let cls = lin_checksum(self.cur_pid, &self.cur_buf[..dlen], false);
                    if rx_csum == enh || rx_csum == cls || self.cur_len == 9 {
                        let f = self.finalize_frame();
                        if f.checksum_ok {
                            self.rx_stage = RxStage::WaitBreak;
                            self.cur_len = 0;
                            return Some(f);
                        }
                    }
                }
                None
            }
        }
    }

    /// Records a transmitted LIN frame in diagnostics.
    #[inline]
    pub fn record_tx(&mut self) {
        self.diag.frames_tx = self.diag.frames_tx.wrapping_add(1);
    }

    fn finalize_frame(&mut self) -> LinFrame {
        let dlen = self.cur_len.saturating_sub(1).min(8);
        let mut data = [0u8; 8];
        data[..dlen].copy_from_slice(&self.cur_buf[..dlen]);
        let checksum = self.cur_buf[dlen];
        let enh = lin_checksum(self.cur_pid, &data[..dlen], true);
        let cls = lin_checksum(self.cur_pid, &data[..dlen], false);
        let checksum_ok = checksum == enh || checksum == cls;

        if checksum_ok {
            self.diag.frames_rx = self.diag.frames_rx.wrapping_add(1);
            self.diag.last_id = self.cur_id;
        }

        LinFrame {
            id: self.cur_id,
            pid: self.cur_pid,
            len: dlen as u8,
            data,
            checksum,
            checksum_ok,
        }
    }
}

/// Computes the 8-bit LIN 2.x Protected Identifier (`PID`) with P0/P1 parity bits (ISO 17987-3).
#[inline]
pub const fn lin_protected_id(id: u8) -> u8 {
    let id = id & 0x3F;
    let p0 = (id & 1) ^ ((id >> 1) & 1) ^ ((id >> 2) & 1) ^ ((id >> 4) & 1);
    let p1 = !(((id >> 1) & 1) ^ ((id >> 3) & 1) ^ ((id >> 4) & 1) ^ ((id >> 5) & 1)) & 1;
    id | (p0 << 6) | (p1 << 7)
}

/// Computes the LIN 8-bit inverted carry-folded checksum.
/// - `enhanced = true`: LIN 2.x (includes `pid`; use for IDs `0x00..=0x3B`).
/// - `enhanced = false`: LIN 1.3 / diagnostic (`0x3C`, `0x3D`; payload bytes only).
#[inline]
pub fn lin_checksum(pid: u8, data: &[u8], enhanced: bool) -> u8 {
    let mut sum: u16 = if enhanced { pid as u16 } else { 0 };
    for &b in data {
        sum += b as u16;
        if sum >= 256 {
            sum -= 255;
        }
    }
    !(sum as u8)
}
