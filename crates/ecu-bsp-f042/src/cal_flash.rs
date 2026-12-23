//! STM32F042 internal Flash 1 KiB calibration page writer
//! (`Page 31 @ 0x0800_7C00` for 32 KiB F042x6, `Page 15 @ 0x0800_3C00` for 16 KiB F042x4).

use ecu_core::cal::CalibrationImage;
use stm32f0::stm32f0x2 as pac;

/// Last 1 KiB Flash page on a 32 KiB STM32F042x6.
pub const CAL_FLASH_PAGE31_ADDR: u32 = ecu_core::tooner::TOONER_BSP_F042K6.cal_flash_addr;
/// Last 1 KiB Flash page on a 16 KiB STM32F042x4.
pub const CAL_FLASH_PAGE15_ADDR: u32 = ecu_core::tooner::TOONER_BSP_F042F4.cal_flash_addr;
const PAGE_SIZE: usize = 1024;
const FLASH_KEY1: u32 = 0x4567_0123;
const FLASH_KEY2: u32 = 0xCDEF_89AB;

/// Errors returned by [`commit_calibration_page`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum F042FlashError {
    OutOfBounds,
    FlashError,
    VerifyFailed,
}

/// Validates `cal`, erases the 1 KiB page at `page_addr`, writes 16-bit halfwords, and verifies.
pub fn commit_calibration_page<T: CalibrationImage<SIZE>, const SIZE: usize>(
    flash: &mut pac::FLASH,
    page_addr: u32,
    cal: &T,
) -> Result<(), F042FlashError> {
    if SIZE > PAGE_SIZE || (page_addr & 0x3FF) != 0 {
        return Err(F042FlashError::OutOfBounds);
    }

    let mut cal_copy = *cal;
    cal_copy.refresh_crc();
    cal_copy
        .validate_bounds()
        .map_err(|_| F042FlashError::VerifyFailed)?;

    let raw = cal_copy.to_bytes();

    // Unlock Flash CR.
    if flash.cr.read().lock().is_locked() {
        flash.keyr.write(|w| w.bits(FLASH_KEY1));
        flash.keyr.write(|w| w.bits(FLASH_KEY2));
    }
    while flash.sr.read().bsy().bit_is_set() {}

    // Clear sticky error flags.
    flash
        .sr
        .write(|w| w.eop().set_bit().wrprt().set_bit().pgerr().set_bit());

    // Erase 1 KiB page.
    flash.cr.modify(|_, w| w.per().set_bit());
    flash.ar.write(|w| w.bits(page_addr));
    flash.cr.modify(|_, w| w.strt().set_bit());
    while flash.sr.read().bsy().bit_is_set() {}
    flash.cr.modify(|_, w| w.per().clear_bit());

    if flash.sr.read().wrprt().bit_is_set() || flash.sr.read().pgerr().bit_is_set() {
        flash.cr.modify(|_, w| w.lock().set_bit());
        return Err(F042FlashError::FlashError);
    }

    // Program halfwords (STM32F0 requires 16-bit writes with CR.PG = 1).
    flash.cr.modify(|_, w| w.pg().set_bit());
    let mut off = 0usize;
    while off < SIZE {
        let lo = raw[off];
        let hi = if off + 1 < SIZE { raw[off + 1] } else { 0xFF };
        let hw = u16::from_le_bytes([lo, hi]);
        let dst = (page_addr + off as u32) as *mut u16;
        // SAFETY: `dst` lies within the unlocked, freshly erased 1 KiB calibration page.
        unsafe { core::ptr::write_volatile(dst, hw) };
        while flash.sr.read().bsy().bit_is_set() {}
        off += 2;
    }
    flash.cr.modify(|_, w| w.pg().clear_bit());
    flash.cr.modify(|_, w| w.lock().set_bit());

    let ptr = page_addr as *const u8;
    for (i, &expected) in raw.iter().enumerate() {
        // SAFETY: `page_addr .. +SIZE` lies strictly within the 1 KiB page.
        let actual = unsafe { core::ptr::read_volatile(ptr.add(i)) };
        if actual != expected {
            return Err(F042FlashError::VerifyFailed);
        }
    }

    Ok(())
}
