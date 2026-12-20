//! FK723M1-ZGT6 onboard **Winbond W25Q64JV (8 MiB NOR Flash)** on `OCTOSPI1`
//! implementing both direct helpers and `embedded_storage::nor_flash::{ReadNorFlash, NorFlash}`.

use ecu_drivers::w25qxx::{
    CMD_PAGE_PROGRAM, CMD_READ_DATA, CMD_READ_JEDEC_ID, CMD_READ_STATUS_1, CMD_SECTOR_ERASE_4K,
    CMD_WRITE_ENABLE, SR1_BUSY, W25Q_PAGE_SIZE, W25Q_SECTOR_SIZE,
};
use embedded_storage::nor_flash::{ErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash};
use stm32h7xx_hal::{
    gpio::{
        gpiof::{PF10, PF6, PF7, PF8, PF9},
        gpiog::PG6,
        Alternate, Speed,
    },
    pac::OCTOSPI1,
    prelude::*,
    rcc::{rec, CoreClocks},
    xspi::{Octospi, OctospiMode, OctospiWord as XW},
};

/// STM32H7 `OCTOSPI` hardware FIFO limit enforced by `stm32h7xx-hal 0.16`.
const XSPI_MAX_CHUNK: usize = 32;
/// W25Q64JV total capacity (8 MiB).
pub const W25Q64_CAPACITY_BYTES: usize = 8 * 1024 * 1024;

/// Errors returned by H723 external/internal Flash drivers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashError {
    XspiBusError,
    BusyTimeout,
    NotAligned,
    OutOfBounds,
    InternalFlashError,
    VerifyFailed,
}

impl NorFlashError for FlashError {
    fn kind(&self) -> NorFlashErrorKind {
        match self {
            Self::NotAligned => NorFlashErrorKind::NotAligned,
            Self::OutOfBounds => NorFlashErrorKind::OutOfBounds,
            _ => NorFlashErrorKind::Other,
        }
    }
}

/// Owned pin tuple for FK723M1-ZGT6 onboard W25Q64 on `OCTOSPI1`.
pub struct W25q64Pins {
    pub ncs: PG6<Alternate<10>>,
    pub clk: PF10<Alternate<9>>,
    pub io0: PF8<Alternate<10>>,
    pub io1: PF9<Alternate<10>>,
    pub io2: PF7<Alternate<10>>,
    pub io3: PF6<Alternate<10>>,
}

/// Low-level `OCTOSPI1` driver for the FK723M1-ZGT6 onboard Winbond W25Q64JV.
pub struct W25q64Flash {
    ospi: Octospi<OCTOSPI1>,
    _pins: W25q64Pins,
    jedec_id: [u8; 3],
}

impl W25q64Flash {
    /// Initializes `OCTOSPI1` at 12 MHz in 1-bit SPI mode and probes the JEDEC ID.
    pub fn init(
        octospi1: OCTOSPI1,
        pins: W25q64Pins,
        clocks: &CoreClocks,
        prec: rec::Octospi1,
    ) -> Self {
        let pins = W25q64Pins {
            ncs: pins.ncs.speed(Speed::VeryHigh),
            clk: pins.clk.speed(Speed::VeryHigh),
            io0: pins.io0.speed(Speed::VeryHigh),
            io1: pins.io1.speed(Speed::VeryHigh),
            io2: pins.io2.speed(Speed::VeryHigh),
            io3: pins.io3.speed(Speed::VeryHigh),
        };

        let mut ospi = octospi1.octospi_unchecked(12.MHz(), clocks, prec);
        let _ = ospi.configure_mode(OctospiMode::OneBit);

        let mut flash = Self {
            ospi,
            _pins: pins,
            jedec_id: [0; 3],
        };
        if let Ok(id) = flash.read_jedec_id() {
            flash.jedec_id = id;
        }
        flash
    }

    pub fn read_jedec_id(&mut self) -> Result<[u8; 3], FlashError> {
        let mut id = [0u8; 3];
        self.ospi
            .read_extended(XW::U8(CMD_READ_JEDEC_ID), XW::None, XW::None, 0, &mut id)
            .map_err(|_| FlashError::XspiBusError)?;
        Ok(id)
    }

    #[inline]
    pub fn is_present(&self) -> bool {
        self.jedec_id[0] != 0x00 && self.jedec_id[0] != 0xFF
    }

    #[inline]
    pub fn jedec_id(&self) -> [u8; 3] {
        self.jedec_id
    }

    pub fn read_bytes(&mut self, mut addr: u32, mut dest: &mut [u8]) -> Result<(), FlashError> {
        while !dest.is_empty() {
            let chunk_len = dest.len().min(XSPI_MAX_CHUNK);
            self.ospi
                .read_extended(
                    XW::U8(CMD_READ_DATA),
                    XW::U24(addr),
                    XW::None,
                    0,
                    &mut dest[..chunk_len],
                )
                .map_err(|_| FlashError::XspiBusError)?;
            addr = addr.wrapping_add(chunk_len as u32);
            dest = &mut dest[chunk_len..];
        }
        Ok(())
    }

    pub fn erase_sector_4k(&mut self, sector_addr: u32) -> Result<(), FlashError> {
        self.write_enable()?;
        self.ospi
            .write_extended(
                XW::U8(CMD_SECTOR_ERASE_4K),
                XW::U24(sector_addr & !0xFFF),
                XW::None,
                &[],
            )
            .map_err(|_| FlashError::XspiBusError)?;
        self.wait_ready(500_000)
    }

    pub fn program_bytes(&mut self, mut addr: u32, mut data: &[u8]) -> Result<(), FlashError> {
        while !data.is_empty() {
            let page_rem = W25Q_PAGE_SIZE - ((addr as usize) % W25Q_PAGE_SIZE);
            let chunk_len = data.len().min(XSPI_MAX_CHUNK).min(page_rem);
            self.write_enable()?;
            self.ospi
                .write_extended(
                    XW::U8(CMD_PAGE_PROGRAM),
                    XW::U24(addr),
                    XW::None,
                    &data[..chunk_len],
                )
                .map_err(|_| FlashError::XspiBusError)?;
            self.wait_ready(50_000)?;
            addr = addr.wrapping_add(chunk_len as u32);
            data = &data[chunk_len..];
        }
        Ok(())
    }

    fn write_enable(&mut self) -> Result<(), FlashError> {
        self.ospi
            .write_extended(XW::U8(CMD_WRITE_ENABLE), XW::None, XW::None, &[])
            .map_err(|_| FlashError::XspiBusError)
    }

    fn wait_ready(&mut self, max_polls: u32) -> Result<(), FlashError> {
        let mut sr = [0u8; 1];
        for _ in 0..max_polls {
            self.ospi
                .read_extended(XW::U8(CMD_READ_STATUS_1), XW::None, XW::None, 0, &mut sr)
                .map_err(|_| FlashError::XspiBusError)?;
            if (sr[0] & SR1_BUSY) == 0 {
                return Ok(());
            }
        }
        Err(FlashError::BusyTimeout)
    }
}

impl ErrorType for W25q64Flash {
    type Error = FlashError;
}

impl ReadNorFlash for W25q64Flash {
    const READ_SIZE: usize = 1;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        if (offset as usize).saturating_add(bytes.len()) > W25Q64_CAPACITY_BYTES {
            return Err(FlashError::OutOfBounds);
        }
        self.read_bytes(offset, bytes)
    }

    fn capacity(&self) -> usize {
        W25Q64_CAPACITY_BYTES
    }
}

impl NorFlash for W25q64Flash {
    const WRITE_SIZE: usize = 1;
    const ERASE_SIZE: usize = W25Q_SECTOR_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        if from > to || to as usize > W25Q64_CAPACITY_BYTES {
            return Err(FlashError::OutOfBounds);
        }
        if (from as usize) % W25Q_SECTOR_SIZE != 0 || (to as usize) % W25Q_SECTOR_SIZE != 0 {
            return Err(FlashError::NotAligned);
        }
        let mut addr = from;
        while addr < to {
            self.erase_sector_4k(addr)?;
            addr += W25Q_SECTOR_SIZE as u32;
        }
        Ok(())
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        if (offset as usize).saturating_add(bytes.len()) > W25Q64_CAPACITY_BYTES {
            return Err(FlashError::OutOfBounds);
        }
        self.program_bytes(offset, bytes)
    }
}
