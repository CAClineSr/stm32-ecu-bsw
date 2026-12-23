//! STM32F103C8T6 internal Flash Page 63 (`CAL_FLASH @ 0x0800_FC00`, 1 KiB) calibration writer.

use ecu_core::cal::CalibrationImage;
use stm32f1xx_hal::flash::{self, FlashSize, SectorSize};

/// Fixed physical Flash address of the last 1 KiB page on a 64 KiB STM32F103C8T6.
pub const CAL_FLASH_PAGE63_ADDR: u32 = ecu_core::tooner::TOONER_BSP_F103C8.cal_flash_addr;
const PAGE63_OFFSET: u32 = 0x0000_FC00;
const PAGE63_SIZE: usize = 1024;

/// Errors returned by [`commit_calibration_page63`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum F103FlashError {
    OutOfBounds,
    FlashError,
    VerifyFailed,
}

/// Validates `cal`, erases STM32F103 Page 63 (`0x0800_FC00`, 1 KiB), writes, and verifies read-back.
pub fn commit_calibration_page63<T: CalibrationImage<SIZE>, const SIZE: usize>(
    flash_parts: &mut flash::Parts,
    cal: &T,
) -> Result<(), F103FlashError> {
    if SIZE > PAGE63_SIZE {
        return Err(F103FlashError::OutOfBounds);
    }

    let mut cal_copy = *cal;
    cal_copy.refresh_crc();
    cal_copy
        .validate_bounds()
        .map_err(|_| F103FlashError::VerifyFailed)?;

    let raw = cal_copy.to_bytes();

    {
        let mut writer = flash_parts.writer(SectorSize::Sz1K, FlashSize::Sz64K);
        writer
            .erase(PAGE63_OFFSET, PAGE63_SIZE)
            .map_err(|_| F103FlashError::FlashError)?;
        writer
            .write(PAGE63_OFFSET, &raw)
            .map_err(|_| F103FlashError::FlashError)?;
    }

    let ptr = CAL_FLASH_PAGE63_ADDR as *const u8;
    for (i, &expected) in raw.iter().enumerate() {
        // SAFETY: `CAL_FLASH_PAGE63_ADDR .. +SIZE` lies strictly within Page 63 (1 KiB).
        let actual = unsafe { core::ptr::read_volatile(ptr.add(i)) };
        if actual != expected {
            return Err(F103FlashError::VerifyFailed);
        }
    }

    Ok(())
}
