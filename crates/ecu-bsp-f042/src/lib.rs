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
