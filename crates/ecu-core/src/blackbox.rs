//! Pure `#![no_std]` file-oriented black-box log SWD mailbox protocol.
//!
//! Works identically over FAT32 SD cards (exposing real filenames such as
//! `LOG_0001.CLG`) and internal/external NVM rings (exposing virtual files
//! such as `nvm_0.defmt`). Both sides coordinate through a lock-free
//! sequence-numbered RAM mailbox (`BLACKBOX_SWD_CTRL` + `BLACKBOX_SWD_BUF`)
//! so `probe-rs` can list and pull logs without halting the CPU.

use core::mem::size_of;
use core::sync::atomic::{compiler_fence, Ordering};

use crate::crc::crc32_ieee;

/// Magic signature in [`BlackboxSwdCtrl::magic`] (`"BBLG"` little-endian).
pub const BLACKBOX_MAGIC: u32 = 0x4242_4C47;
/// Wire protocol version for [`BlackboxSwdCtrl`] and [`BlackboxEntryHeader`].
pub const BLACKBOX_PROTO_VERSION: u16 = 1;
/// Maximum UTF-8 filename length stored in [`BlackboxEntryHeader::name`].
pub const BLACKBOX_MAX_NAME_LEN: usize = 32;
/// Fixed wire size of [`BlackboxSwdCtrl`] in bytes.
pub const BLACKBOX_CTRL_SIZE: usize = 80;
/// Fixed wire size of [`BlackboxEntryHeader`] in bytes.
pub const BLACKBOX_ENTRY_SIZE: usize = 56;

// State flags (`BlackboxSwdCtrl::state_flags`)
pub const BB_STATE_RECORDING: u8 = 1 << 0;
pub const BB_STATE_PAUSED: u8 = 1 << 1;
pub const BB_STATE_MEDIA_PRESENT: u8 = 1 << 2;

// Response flags (`BlackboxSwdCtrl::resp_flags`)
pub const BB_RESP_EOF: u16 = 1 << 0;
pub const BB_RESP_ACTIVE_FILE: u16 = 1 << 1;

// Entry flags (`BlackboxEntryHeader::flags`)
pub const BB_ENTRY_ACTIVE: u16 = 1 << 0;
pub const BB_ENTRY_READ_ONLY: u16 = 1 << 1;
pub const BB_ENTRY_WRAPPED: u16 = 1 << 2;

/// Storage backend reported by the firmware mailbox.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum BlackboxBackendKind {
    Nvm = 1,
    Fat32Sd = 2,
    Custom = 3,
}

impl BlackboxBackendKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Nvm => "nvm",
            Self::Fat32Sd => "fat32_sd",
            Self::Custom => "custom",
        }
    }

    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::Nvm),
            2 => Some(Self::Fat32Sd),
            3 => Some(Self::Custom),
            _ => None,
        }
    }
}

/// Optional payload format hint attached to each directory entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum BlackboxFormatHint {
    Raw = 0,
    Clg = 1,
    Defmt = 2,
    Custom = 3,
}

impl BlackboxFormatHint {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Raw => "raw",
            Self::Clg => "clg",
            Self::Defmt => "defmt",
            Self::Custom => "custom",
        }
    }

    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Clg,
            2 => Self::Defmt,
            3 => Self::Custom,
            _ => Self::Raw,
        }
    }
}

/// Host -> MCU mailbox command opcodes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum BlackboxCmd {
    Ping = 0,
    GetInfo = 1,
    ListEntries = 2,
    ReadChunk = 3,
    Pause = 4,
    Resume = 5,
    DeleteEntry = 6,
    ClearAll = 7,
}

impl BlackboxCmd {
    pub const fn from_u16(v: u16) -> Option<Self> {
        match v {
            0 => Some(Self::Ping),
            1 => Some(Self::GetInfo),
            2 => Some(Self::ListEntries),
            3 => Some(Self::ReadChunk),
            4 => Some(Self::Pause),
            5 => Some(Self::Resume),
            6 => Some(Self::DeleteEntry),
            7 => Some(Self::ClearAll),
            _ => None,
        }
    }
}

/// MCU -> Host mailbox response status codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum BlackboxStatus {
    Ok = 0,
    Busy = 1,
    NotFound = 2,
    OutOfRange = 3,
    IoError = 4,
    ReadOnly = 5,
    BadCmd = 6,
    Disabled = 7,
}

/// Lock-free SWD mailbox control block (`BLACKBOX_SWD_CTRL`, 80 bytes).
///
/// Protocol:
/// 1. Host writes `cmd`, `arg_entry_id`, `arg_len`, `arg_offset`, then writes `req_seq`.
/// 2. MCU polls `req_seq != ack_seq`, executes one bounded operation into `BLACKBOX_SWD_BUF`,
///    fills `status`, `resp_flags`, `bytes_ready`, `resp_crc32`, then writes `ack_seq = req_seq`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct BlackboxSwdCtrl {
    pub magic: u32,
    pub proto_version: u16,
    pub backend_kind: u8,
    pub state_flags: u8,
    pub chunk_capacity: u32,
    pub entry_count: u32,
    pub total_bytes: u64,
    pub used_bytes: u64,
    pub dropped_count: u32,

    // Command slot (Host -> MCU; write `req_seq` last)
    pub cmd: u16,
    pub reserved: u16,
    pub arg_entry_id: u32,
    pub arg_len: u32,
    pub arg_offset: u64,
    pub req_seq: u32,

    // Response slot (MCU -> Host; write `ack_seq` last)
    pub status: u16,
    pub resp_flags: u16,
    pub bytes_ready: u32,
    pub resp_crc32: u32,
    pub ack_seq: u32,
    pub _pad: u32,
}

const _: () = assert!(size_of::<BlackboxSwdCtrl>() == BLACKBOX_CTRL_SIZE);

impl BlackboxSwdCtrl {
    /// Creates a zeroed, ready-to-advertise control block for a backend and buffer size.
    pub const fn new(backend: BlackboxBackendKind, chunk_capacity: u32) -> Self {
        Self {
            magic: BLACKBOX_MAGIC,
            proto_version: BLACKBOX_PROTO_VERSION,
            backend_kind: backend as u8,
            state_flags: 0,
            chunk_capacity,
            entry_count: 0,
            total_bytes: 0,
            used_bytes: 0,
            dropped_count: 0,
            cmd: 0,
            reserved: 0,
            arg_entry_id: 0,
            arg_len: 0,
            arg_offset: 0,
            req_seq: 0,
            status: BlackboxStatus::Ok as u16,
            resp_flags: 0,
            bytes_ready: 0,
            resp_crc32: 0,
            ack_seq: 0,
            _pad: 0,
        }
    }
}

/// Directory entry returned inside `BLACKBOX_SWD_BUF` by [`BlackboxCmd::ListEntries`].
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BlackboxEntryHeader {
    pub size_bytes: u64,
    pub entry_id: u32,
    pub mtime_or_tick: u32,
    pub flags: u16,
    pub format_hint: u8,
    pub name_len: u8,
    pub name: [u8; BLACKBOX_MAX_NAME_LEN],
    pub reserved: u32,
}

const _: () = assert!(size_of::<BlackboxEntryHeader>() == BLACKBOX_ENTRY_SIZE);

impl BlackboxEntryHeader {
    /// Constructs a new directory entry header, truncating `name` to [`BLACKBOX_MAX_NAME_LEN`].
    pub const fn new(
        entry_id: u32,
        name_bytes: &[u8],
        size_bytes: u64,
        mtime_or_tick: u32,
        format_hint: BlackboxFormatHint,
        flags: u16,
    ) -> Self {
        let mut name = [0u8; BLACKBOX_MAX_NAME_LEN];
        let n = if name_bytes.len() < BLACKBOX_MAX_NAME_LEN {
            name_bytes.len()
        } else {
            BLACKBOX_MAX_NAME_LEN
        };
        let mut i = 0;
        while i < n {
            name[i] = name_bytes[i];
            i += 1;
        }
        Self {
            size_bytes,
            entry_id,
            mtime_or_tick,
            flags,
            format_hint: format_hint as u8,
            name_len: n as u8,
            name,
            reserved: 0,
        }
    }

    /// Serializes this entry header into little-endian wire bytes.
    pub fn to_le_bytes(&self) -> [u8; BLACKBOX_ENTRY_SIZE] {
        let mut out = [0u8; BLACKBOX_ENTRY_SIZE];
        out[0..8].copy_from_slice(&self.size_bytes.to_le_bytes());
        out[8..12].copy_from_slice(&self.entry_id.to_le_bytes());
        out[12..16].copy_from_slice(&self.mtime_or_tick.to_le_bytes());
        out[16..18].copy_from_slice(&self.flags.to_le_bytes());
        out[18] = self.format_hint;
        out[19] = self.name_len;
        out[20..52].copy_from_slice(&self.name);
        out[52..56].copy_from_slice(&self.reserved.to_le_bytes());
        out
    }

    /// Parses a directory entry header from little-endian wire bytes.
    pub fn from_le_bytes(b: &[u8]) -> Option<Self> {
        if b.len() < BLACKBOX_ENTRY_SIZE {
            return None;
        }
        let mut name = [0u8; BLACKBOX_MAX_NAME_LEN];
        name.copy_from_slice(&b[20..52]);
        Some(Self {
            size_bytes: u64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]),
            entry_id: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
            mtime_or_tick: u32::from_le_bytes([b[12], b[13], b[14], b[15]]),
            flags: u16::from_le_bytes([b[16], b[17]]),
            format_hint: b[18],
            name_len: b[19].min(BLACKBOX_MAX_NAME_LEN as u8),
            name,
            reserved: u32::from_le_bytes([b[52], b[53], b[54], b[55]]),
        })
    }
}

/// Snapshot of overall storage utilization and state.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BlackboxStorageInfo {
    pub total_bytes: u64,
    pub used_bytes: u64,
    pub entry_count: u32,
    pub dropped_count: u32,
    pub state_flags: u8,
}

/// Result of reading one chunk from a log entry.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BlackboxChunkResult {
    pub bytes_ready: usize,
    pub eof: bool,
    pub active_file: bool,
}

/// Storage backend trait implemented by FAT32 SD card and NVM ring loggers.
pub trait BlackboxStorage {
    fn info(&mut self) -> BlackboxStorageInfo;

    /// Writes up to `out.len()` entries starting at `start_index` and returns the count written.
    fn list_entries(
        &mut self,
        start_index: u32,
        out: &mut [BlackboxEntryHeader],
    ) -> Result<usize, BlackboxStatus>;

    /// Copies up to `buf.len()` bytes starting at `offset` from `entry_id`.
    fn read_chunk(
        &mut self,
        entry_id: u32,
        offset: u64,
        buf: &mut [u8],
    ) -> Result<BlackboxChunkResult, BlackboxStatus>;

    fn set_paused(&mut self, paused: bool) -> Result<(), BlackboxStatus>;

    fn delete_entry(&mut self, entry_id: u32) -> Result<(), BlackboxStatus>;

    fn clear_all(&mut self) -> Result<(), BlackboxStatus>;
}

/// Non-blocking SWD mailbox server polled from a low-priority RTM task.
#[derive(Debug, Default, Clone, Copy)]
pub struct BlackboxSwdServer;

impl BlackboxSwdServer {
    pub const fn new() -> Self {
        Self
    }

    /// Updates the summary header fields in `ctrl` from `storage` without servicing a command.
    pub fn refresh_info(ctrl: &mut BlackboxSwdCtrl, storage: &mut impl BlackboxStorage) {
        let info = storage.info();
        ctrl.total_bytes = info.total_bytes;
        ctrl.used_bytes = info.used_bytes;
        ctrl.entry_count = info.entry_count;
        ctrl.dropped_count = info.dropped_count;
        ctrl.state_flags = info.state_flags;
    }

    /// Polls `ctrl` once and handles at most one pending host request.
    ///
    /// Returns `true` if a request was processed this poll.
    pub fn poll(
        &mut self,
        ctrl: &mut BlackboxSwdCtrl,
        buf: &mut [u8],
        storage: &mut impl BlackboxStorage,
    ) -> bool {
        // Safety: `ctrl` lives in static RAM shared with the SWD host; volatile reads prevent
        // caching `req_seq` across polls.
        let req_seq = unsafe { core::ptr::read_volatile(&ctrl.req_seq) };
        let ack_seq = unsafe { core::ptr::read_volatile(&ctrl.ack_seq) };
        if req_seq == ack_seq {
            return false;
        }
        compiler_fence(Ordering::Acquire);

        let cmd_raw = unsafe { core::ptr::read_volatile(&ctrl.cmd) };
        let arg_entry_id = unsafe { core::ptr::read_volatile(&ctrl.arg_entry_id) };
        let arg_len = unsafe { core::ptr::read_volatile(&ctrl.arg_len) } as usize;
        let arg_offset = unsafe { core::ptr::read_volatile(&ctrl.arg_offset) };

        let mut resp_flags = 0u16;
        let mut bytes_ready = 0usize;
        let mut resp_crc32 = 0u32;

        let status = match BlackboxCmd::from_u16(cmd_raw) {
            Some(BlackboxCmd::Ping) | Some(BlackboxCmd::GetInfo) => {
                Self::refresh_info(ctrl, storage);
                BlackboxStatus::Ok
            }
            Some(BlackboxCmd::ListEntries) => {
                let max_entries_by_buf = buf.len() / BLACKBOX_ENTRY_SIZE;
                let requested = if arg_len == 0 {
                    max_entries_by_buf
                } else {
                    arg_len.min(max_entries_by_buf)
                };
                if requested == 0 {
                    BlackboxStatus::OutOfRange
                } else {
                    // Stack-bounded scratch batch (fits tiny F042/F103 stacks too).
                    const BATCH: usize = 8;
                    let mut remaining = requested;
                    let mut cursor = arg_entry_id;
                    let mut write_off = 0usize;
                    let mut err_status = None;

                    while remaining > 0 {
                        let take = remaining.min(BATCH);
                        let mut scratch = [BlackboxEntryHeader::new(
                            0,
                            b"",
                            0,
                            0,
                            BlackboxFormatHint::Raw,
                            0,
                        ); BATCH];
                        match storage.list_entries(cursor, &mut scratch[..take]) {
                            Ok(n) => {
                                for entry in &scratch[..n] {
                                    let wire = entry.to_le_bytes();
                                    buf[write_off..write_off + BLACKBOX_ENTRY_SIZE]
                                        .copy_from_slice(&wire);
                                    write_off += BLACKBOX_ENTRY_SIZE;
                                }
                                cursor = cursor.saturating_add(n as u32);
                                remaining -= n;
                                if n < take {
                                    resp_flags |= BB_RESP_EOF;
                                    break;
                                }
                            }
                            Err(e) => {
                                err_status = Some(e);
                                break;
                            }
                        }
                    }

                    if let Some(e) = err_status {
                        e
                    } else {
                        bytes_ready = write_off;
                        resp_crc32 = crc32_ieee(&buf[..bytes_ready]);
                        Self::refresh_info(ctrl, storage);
                        BlackboxStatus::Ok
                    }
                }
            }
            Some(BlackboxCmd::ReadChunk) => {
                let max_len = arg_len.min(buf.len());
                match storage.read_chunk(arg_entry_id, arg_offset, &mut buf[..max_len]) {
                    Ok(res) => {
                        bytes_ready = res.bytes_ready.min(max_len);
                        if res.eof {
                            resp_flags |= BB_RESP_EOF;
                        }
                        if res.active_file {
                            resp_flags |= BB_RESP_ACTIVE_FILE;
                        }
                        resp_crc32 = crc32_ieee(&buf[..bytes_ready]);
                        BlackboxStatus::Ok
                    }
                    Err(e) => e,
                }
            }
            Some(BlackboxCmd::Pause) => {
                let st = match storage.set_paused(true) {
                    Ok(()) => BlackboxStatus::Ok,
                    Err(e) => e,
                };
                Self::refresh_info(ctrl, storage);
                st
            }
            Some(BlackboxCmd::Resume) => {
                let st = match storage.set_paused(false) {
                    Ok(()) => BlackboxStatus::Ok,
                    Err(e) => e,
                };
                Self::refresh_info(ctrl, storage);
                st
            }
            Some(BlackboxCmd::DeleteEntry) => {
                let st = match storage.delete_entry(arg_entry_id) {
                    Ok(()) => BlackboxStatus::Ok,
                    Err(e) => e,
                };
                Self::refresh_info(ctrl, storage);
                st
            }
            Some(BlackboxCmd::ClearAll) => {
                let st = match storage.clear_all() {
                    Ok(()) => BlackboxStatus::Ok,
                    Err(e) => e,
                };
                Self::refresh_info(ctrl, storage);
                st
            }
            None => BlackboxStatus::BadCmd,
        };

        unsafe {
            core::ptr::write_volatile(&mut ctrl.status, status as u16);
            core::ptr::write_volatile(&mut ctrl.resp_flags, resp_flags);
            core::ptr::write_volatile(&mut ctrl.bytes_ready, bytes_ready as u32);
            core::ptr::write_volatile(&mut ctrl.resp_crc32, resp_crc32);
            compiler_fence(Ordering::Release);
            core::ptr::write_volatile(&mut ctrl.ack_seq, req_seq);
        }
        true
    }
}
