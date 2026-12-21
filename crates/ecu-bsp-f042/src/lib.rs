//! `ecu-bsp-f042` — STM32F042 (Cortex-M0) Board Support Package & MCAL.

#![no_std]

pub mod cal_flash;
pub mod can;
pub mod clocks;
pub mod rtm_hw;

pub use cal_flash::{
    commit_calibration_page, F042FlashError, CAL_FLASH_PAGE15_ADDR, CAL_FLASH_PAGE31_ADDR,
};
pub use can::{
    init_f042_can_raw, service_f042_can_health, BTR_125K_AT_48MHZ, BTR_250K_AT_48MHZ,
    BTR_500K_AT_48MHZ,
};
pub use clocks::{init_f042_hse_8mhz_clocks, init_f042_hsi48_clocks, PCLK_HZ, SYSCLK_HZ};
pub use rtm_hw::{
    capture_reset_reason, configure_dbgmcu_freeze, init_micros_timer, now_us, F042RtmSupervisor,
};

const fn make_bsp(chip: &'static str, cal_flash_addr: u32, label: &'static str) -> ecu_core::tooner::BspToonerSpec {
    ecu_core::tooner::BspToonerSpec {
        chip,
        target_triple: "thumbv6m-none-eabi",
        cal_flash_addr,
        cal_flash_region_size: 1024,
        cal_flash_write_align: 4,
        cal_flash_section: ".cal_flash",
        cal_flash_label: label,
        default_swd_speed_khz: 1000,
        connect_under_reset: false,
    }
}

/// `RustTooner` BSP descriptor for STM32F042K6T6 (32 KiB Flash, 6 KiB RAM).
pub const TOONER_BSP_F042K6: ecu_core::tooner::BspToonerSpec =
    make_bsp("STM32F042K6Tx", CAL_FLASH_PAGE31_ADDR, "Page 31 CAL_FLASH");
/// `RustTooner` BSP descriptor for STM32F042F6P6 (32 KiB Flash, 6 KiB RAM).
pub const TOONER_BSP_F042F6: ecu_core::tooner::BspToonerSpec =
    make_bsp("STM32F042F6Px", CAL_FLASH_PAGE31_ADDR, "Page 31 CAL_FLASH");
/// `RustTooner` BSP descriptor for STM32F042C6T6 (32 KiB Flash, 6 KiB RAM).
pub const TOONER_BSP_F042C6: ecu_core::tooner::BspToonerSpec =
    make_bsp("STM32F042C6Tx", CAL_FLASH_PAGE31_ADDR, "Page 31 CAL_FLASH");
/// `RustTooner` BSP descriptor for STM32F042F4P6 (16 KiB Flash, 6 KiB RAM).
pub const TOONER_BSP_F042F4: ecu_core::tooner::BspToonerSpec =
    make_bsp("STM32F042F4Px", CAL_FLASH_PAGE15_ADDR, "Page 15 CAL_FLASH");
