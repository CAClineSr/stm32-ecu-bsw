//! STM32F103C8T6 `bxCAN` bit-timing constants (36 MHz PCLK1, 87.5% SP, 0.000% error),
//! accept-all configuration helper, and `CAN1->ESR` health monitor.

use bxcan::{filter::Mask32, Can, Instance};
use ecu_core::can::CanChannelHealth;
use stm32f1xx_hal::pac;

/// 500 kbps @ 36 MHz PCLK1: `BRP=8 (÷9), TS1=5 (6 tq), TS2=0 (1 tq), SJW=0 (1 tq)` -> 87.5% SP.
pub const BTR_500K_AT_36MHZ: u32 = 0x0005_0008;
/// 250 kbps @ 36 MHz PCLK1: `BRP=17 (÷18), TS1=5 (6 tq), TS2=0 (1 tq), SJW=0 (1 tq)` -> 87.5% SP.
pub const BTR_250K_AT_36MHZ: u32 = 0x0005_0011;
/// 125 kbps @ 36 MHz PCLK1: `BRP=35 (÷36), TS1=5 (6 tq), TS2=0 (1 tq), SJW=0 (1 tq)` -> 87.5% SP.
pub const BTR_125K_AT_36MHZ: u32 = 0x0005_0023;

/// Configures a `bxCAN` instance with automatic Bus-Off recovery (`ABOM`), the supplied
/// `BTR` bit timing, optional silent listen-only mode, and an accept-all filter on bank 0.
pub fn configure_bxcan<I: Instance + bxcan::FilterOwner>(
    mut can: Can<I>,
    btr: u32,
    silent: bool,
) -> Can<I> {
    // Note: bxcan 0.7's enable_non_blocking() sets MCR.ABOM = 1 (automatic bus-off recovery).
    can.modify_config()
        .set_bit_timing(btr)
        .set_silent(silent)
        .leave_disabled();

    let mut filters = can.modify_filters();
    filters.enable_bank(0, bxcan::Fifo::Fifo0, Mask32::accept_all());
    drop(filters);

    can.enable_non_blocking().ok();
    can
}

/// Updates `health` from `CAN1->ESR` (`TEC`, `REC`, `EPVF`, `BOFF`).
pub fn service_bxcan_health(health: &mut CanChannelHealth) {
    // SAFETY: read-only access to STM32F103 `CAN1->ESR`.
    unsafe {
        let esr = (*pac::CAN1::ptr()).esr.read();
        health.tx_err_cnt = esr.tec().bits();
        health.rx_err_cnt = esr.rec().bits();
        health.error_passive = esr.epvf().bit_is_set();
        if esr.boff().bit_is_set() {
            health.bus_off_recoveries = health.bus_off_recoveries.saturating_add(1);
        }
    }
}
