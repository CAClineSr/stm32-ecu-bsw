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
