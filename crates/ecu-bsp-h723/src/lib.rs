//! `ecu-bsp-h723` — STM32H723ZGT6 / FK723M1-ZGT6 Board Support Package & MCAL.

#![no_std]

pub mod clocks;
pub mod fdcan;
pub mod internal_flash;
pub mod lin_usart;
pub mod rail_monitor;
pub mod rtm_hw;
pub mod w25q64_ospi;

pub use clocks::{init_fk723_clocks, PLL1Q_HZ, SYSCLK_HZ};
pub use internal_flash::{InternalSector7Writer, CAL_FLASH_SECTOR7_ADDR};
pub use rail_monitor::{InternalRailMonitor, InternalRailSample};
pub use rtm_hw::{
    capture_reset_reason, configure_dbgmcu_freeze, init_micros_timer, now_us, H7RtmSupervisor,
};
pub use w25q64_ospi::{FlashError, W25q64Flash, W25q64Pins};
