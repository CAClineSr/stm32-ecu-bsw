//! `ecu-bsp-f103` — STM32F103C8T6 ("Blue Pill") Board Support Package & MCAL.

#![no_std]

pub mod cal_flash;
pub mod can;
pub mod clocks;
pub mod rtm_hw;

pub use cal_flash::{commit_calibration_page63, F103FlashError, CAL_FLASH_PAGE63_ADDR};
pub use can::{
    configure_bxcan, service_bxcan_health, BTR_125K_AT_36MHZ, BTR_250K_AT_36MHZ, BTR_500K_AT_36MHZ,
};
pub use clocks::{init_bluepill_clocks, PCLK1_HZ, SYSCLK_HZ};
pub use rtm_hw::{
    capture_reset_reason, configure_dbgmcu_freeze, init_chained_micros_timer, now_us,
    F103RtmSupervisor,
};

/// `RustTooner` hardware target & calibration Flash descriptor for STM32F103C8T6 (64 KiB Flash).
pub const TOONER_BSP: ecu_core::tooner::BspToonerSpec = ecu_core::tooner::BspToonerSpec {
    chip: "STM32F103C8Tx",
    target_triple: "thumbv7m-none-eabi",
    cal_flash_addr: CAL_FLASH_PAGE63_ADDR,
    cal_flash_region_size: 1024,
    cal_flash_write_align: 4,
    cal_flash_section: ".cal_flash",
    cal_flash_label: "Page 63 CAL_FLASH",
    default_swd_speed_khz: 1000,
    connect_under_reset: false,
};

/// `RustTooner` hardware target & calibration Flash descriptor for STM32F103CBT6 (128 KiB Flash).
pub const TOONER_BSP_F103CB: ecu_core::tooner::BspToonerSpec = ecu_core::tooner::BspToonerSpec {
    chip: "STM32F103CBTx",
    target_triple: "thumbv7m-none-eabi",
    cal_flash_addr: 0x0801_FC00,
    cal_flash_region_size: 1024,
    cal_flash_write_align: 4,
    cal_flash_section: ".cal_flash",
    cal_flash_label: "Page 127 CAL_FLASH",
    default_swd_speed_khz: 1000,
    connect_under_reset: false,
};
