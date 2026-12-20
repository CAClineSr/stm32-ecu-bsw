//! Generic wear-leveled append-only NOR Flash ring tracker.
//!
//! Parameterized over sector size, sector count, and fixed record size so the exact same
//! torn-write-safe logic serves both external 4 KiB SPI/QSPI NOR (`W25Q64`) and internal
//! 1 KiB STM32F103 Flash pages.

/// Standard 4 KiB erase sector size for Winbond W25Qxx external NOR Flash.
pub const NOR_SECTOR_4K: usize = 4096;
/// Standard 1 KiB erase page size for STM32F103 medium-density internal Flash.
pub const STM32F1_PAGE_1K: usize = 1024;

/// Validation errors for an individual fixed-size NVM slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NvmRecordError {
    InvalidLength,
    ErasedSlot,
    InvalidMagic(u32),
    SchemaMismatch,
    CrcMismatch,
}

/// Action returned by [`NorRingTracker::plan_next_write`] instructing the flash driver
/// where to program and whether an erase must precede the write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NvmWritePlan {
    pub slot_index: usize,
    pub write_addr: u32,
    pub next_seq: u32,
    /// If `Some(sector_addr)`, erase this sector/page before programming `write_addr`.
    pub erase_sector_addr: Option<u32>,
}

/// Pure `#![no_std]` append-only wear-leveling ring slot tracker.
///
/// Always appends to the next slot and only erases a new sector/page upon crossing its
/// boundary, so the previous valid record stays intact even if power cuts mid-erase.
#[derive(Debug, Clone, Copy)]
pub struct NorRingTracker<
    const SECTOR_SIZE: usize,
    const SECTORS: usize,
    const RECORD_SIZE: usize,
> {
    base_offset: u32,
    latest_slot: Option<usize>,
    latest_seq: u32,
}

impl<const SECTOR_SIZE: usize, const SECTORS: usize, const RECORD_SIZE: usize>
    NorRingTracker<SECTOR_SIZE, SECTORS, RECORD_SIZE>
{
    pub const SLOTS_PER_SECTOR: usize = SECTOR_SIZE / RECORD_SIZE;
    pub const TOTAL_SLOTS: usize = SECTORS * Self::SLOTS_PER_SECTOR;

    /// Creates a new tracker rooted at `base_offset` within the flash address space.
    pub const fn new(base_offset: u32) -> Self {
        const {
            assert!(RECORD_SIZE > 0);
            assert!(SECTOR_SIZE >= RECORD_SIZE);
            assert!(SECTORS >= 2);
        }
        Self {
            base_offset,
            latest_slot: None,
            latest_seq: 0,
        }
    }

    /// Returns the flash byte offset for slot index `idx` (`0..TOTAL_SLOTS`),
    /// always keeping every slot strictly within a single erase sector/page.
    #[inline]
    pub const fn slot_addr(&self, idx: usize) -> u32 {
        let sector = idx / Self::SLOTS_PER_SECTOR;
        let in_sec = idx % Self::SLOTS_PER_SECTOR;
        self.base_offset + (sector * SECTOR_SIZE + in_sec * RECORD_SIZE) as u32
    }

    /// Feeds a CRC-valid record's `(slot_index, seq)` during boot recovery; retains the highest `seq`.
    pub fn observe_boot_slot(&mut self, slot_index: usize, seq: u32) {
        if self.latest_slot.is_none() || seq > self.latest_seq {
            self.latest_slot = Some(slot_index);
            self.latest_seq = seq;
        }
    }

    /// Computes the next append slot, monotonic sequence number, and optional erase address.
    pub fn plan_next_write(&self) -> NvmWritePlan {
        let next_slot = match self.latest_slot {
            Some(cur) => (cur + 1) % Self::TOTAL_SLOTS,
            None => 0,
        };
        let write_addr = self.slot_addr(next_slot);
        let at_sector_start = (next_slot % Self::SLOTS_PER_SECTOR) == 0;
        let erase_sector_addr = if at_sector_start {
            Some(write_addr)
        } else {
            None
        };
        NvmWritePlan {
            slot_index: next_slot,
            write_addr,
            next_seq: self.latest_seq.wrapping_add(1).max(1),
            erase_sector_addr,
        }
    }

    /// Advances internal state after a write and read-back verification succeed.
    pub fn commit_write(&mut self, plan: &NvmWritePlan) {
        self.latest_slot = Some(plan.slot_index);
        self.latest_seq = plan.next_seq;
    }

    /// Returns the highest committed sequence number (`0` if flash was blank).
    #[inline]
    pub const fn latest_seq(&self) -> u32 {
        self.latest_seq
    }

    /// Returns the slot index of the latest committed record, if any.
    #[inline]
    pub const fn latest_slot(&self) -> Option<usize> {
        self.latest_slot
    }
}
