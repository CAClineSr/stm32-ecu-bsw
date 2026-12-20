//! Universal Winbond W25Qxx (W25Q16/32/64/128) SPI NOR Flash command & geometry constants.

pub const CMD_WRITE_ENABLE: u8 = 0x06;
pub const CMD_READ_STATUS_1: u8 = 0x05;
pub const CMD_READ_DATA: u8 = 0x03;
pub const CMD_PAGE_PROGRAM: u8 = 0x02;
pub const CMD_SECTOR_ERASE_4K: u8 = 0x20;
pub const CMD_READ_JEDEC_ID: u8 = 0x9F;

/// Status Register 1 Bit 0 (`BUSY` / Write-In-Progress).
pub const SR1_BUSY: u8 = 0x01;
/// Standard W25Qxx page program boundary (bytes).
pub const W25Q_PAGE_SIZE: usize = 256;
/// Standard W25Qxx minimum erase sector size (bytes).
pub const W25Q_SECTOR_SIZE: usize = 4096;
