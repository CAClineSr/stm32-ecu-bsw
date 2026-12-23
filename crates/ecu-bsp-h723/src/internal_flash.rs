//! Internal STM32H723 Bank 1 Sector 7 (`CAL_FLASH @ 0x080E_0000`) calibration writer.

use ecu_core::cal::CalibrationImage;
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use stm32h7xx_hal::{
    flash::{FlashExt, LockedFlashBank},
    pac::FLASH,
};

use crate::w25q64_ospi::FlashError;

/// Fixed physical Flash address of STM32H723 Sector 7 (`128 KiB`).
pub const CAL_FLASH_SECTOR7_ADDR: u32 = ecu_core::tooner::TOONER_BSP_H723.cal_flash_addr;
const SECTOR7_OFFSET: u32 = 0x000E_0000;
const SECTOR7_END: u32 = 0x0010_0000;
const SECTOR7_SIZE: usize = (SECTOR7_END - SECTOR7_OFFSET) as usize;

/// Generic Sector 7 erase/program/verify writer for STM32H723 single-bank internal Flash.
///
/// **Note:** Erasing Sector 7 stalls Flash instruction fetches for ~1–2 s. Callers must
/// gate commits to safe standstill conditions and enter a `CalFlashStallGuard` before calling.
pub struct InternalSector7Writer {
    bank1: LockedFlashBank,
}

impl InternalSector7Writer {
    pub fn new(flash_periph: FLASH) -> Self {
        let (bank1, _bank2_none_on_h723) = flash_periph.split();
        Self { bank1 }
    }

    /// Validates `cal`, erases Sector 7, writes 32-byte-aligned Flash words, and verifies read-back.
    pub fn commit_calibration<T: CalibrationImage<SIZE>, const SIZE: usize>(
        &mut self,
        cal: &T,
    ) -> Result<(), FlashError> {
        let padded_len = SIZE.div_ceil(32) * 32;
        if padded_len > SECTOR7_SIZE {
            return Err(FlashError::OutOfBounds);
        }

        let mut cal_copy = *cal;
        cal_copy.refresh_crc();
        cal_copy
            .validate_bounds()
            .map_err(|_| FlashError::VerifyFailed)?;

        let raw = cal_copy.to_bytes();

        {
            let mut unlocked = self.bank1.unlocked();
            unlocked
                .erase(SECTOR7_OFFSET, SECTOR7_END)
                .map_err(|_| FlashError::InternalFlashError)?;

            // Program in 32-byte STM32H7 flash-word chunks without heap or oversized stack buffers.
            let mut off = 0usize;
            while off < padded_len {
                let mut word = [0xFFu8; 32];
                let copy_len = SIZE.saturating_sub(off).min(32);
                if copy_len > 0 {
                    word[..copy_len].copy_from_slice(&raw[off..off + copy_len]);
                }
                unlocked
                    .write(SECTOR7_OFFSET + off as u32, &word)
                    .map_err(|_| FlashError::InternalFlashError)?;
                off += 32;
            }
        }

        let mut verify = [0u8; SIZE];
        self.bank1
            .read(SECTOR7_OFFSET, &mut verify)
            .map_err(|_| FlashError::InternalFlashError)?;
        if verify != raw {
            return Err(FlashError::VerifyFailed);
        }

        Ok(())
    }
}
