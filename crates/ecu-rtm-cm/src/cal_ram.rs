//! Two-page Flash Reference / live RAM Working Page calibration helpers for SWD tuning.

use ecu_core::cal::CalibrationImage;

/// Reads and validates a [`CalibrationImage<SIZE>`] from `flash_base_addr` using volatile
/// reads so the compiler cannot constant-fold an in-place SWD-patched Flash sector/page.
/// Returns `(cal, loaded_from_flash)`.
pub fn load_calibration_from_flash<T: CalibrationImage<SIZE>, const SIZE: usize>(
    flash_base_addr: u32,
    fallback: T,
) -> (T, bool) {
    let mut buf = [0u8; SIZE];
    let flash_ptr = flash_base_addr as *const u8;
    for (i, slot) in buf.iter_mut().enumerate() {
        // SAFETY: caller must pass the valid mapped Flash address spanning at least `SIZE` bytes.
        *slot = unsafe { core::ptr::read_volatile(flash_ptr.add(i)) };
    }
    match T::from_bytes(&buf) {
        Ok(cal) => (cal, true),
        Err(_) => (fallback, false),
    }
}

/// Copies `cal` into the live mutable Working Page RAM symbol using `write_volatile`.
///
/// # Safety
/// `working_ram_ptr` must be a valid, aligned, writable pointer to a static `T` symbol.
pub unsafe fn write_working_cal_ram<T: Copy>(working_ram_ptr: *mut T, cal: &T) {
    core::ptr::write_volatile(working_ram_ptr, *cal);
}

/// Polls a live Working Page RAM symbol via volatile reads to detect SWD debugger pokes
/// (`probe-rs write`). Compares payload bytes **excluding** the trailing 4-byte CRC-32 so
/// poking a single scalar takes effect immediately without recomputing CRC manually.
///
/// Returns `Some(updated_cal)` (with refreshed CRC-32) only when bytes changed AND
/// `validate_bounds()` succeeds.
///
/// # Safety
/// `working_ram_ptr` must point to a valid, readable `T` static symbol of size `SIZE`.
pub unsafe fn poll_working_cal_ram_if_changed<T: CalibrationImage<SIZE>, const SIZE: usize>(
    working_ram_ptr: *const T,
    current: &T,
) -> Option<T> {
    if SIZE < 4 {
        return None;
    }
    let mut raw = [0u8; SIZE];
    let base = working_ram_ptr.cast::<u8>();
    for (i, slot) in raw.iter_mut().enumerate() {
        *slot = core::ptr::read_volatile(base.add(i));
    }

    let cur_bytes = current.to_bytes();
    if raw[..SIZE - 4] == cur_bytes[..SIZE - 4] {
        return None;
    }

    let crc = ecu_core::crc::crc32_ieee(&raw[..SIZE - 4]);
    raw[SIZE - 4..].copy_from_slice(&crc.to_le_bytes());
    let mut candidate = T::from_bytes(&raw).ok()?;
    candidate.refresh_crc();
    Some(candidate)
}
