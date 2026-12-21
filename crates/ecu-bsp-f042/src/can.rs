//! STM32F042 `bxCAN` bit-timing constants (48 MHz PCLK, 87.5% SP, 0.000% error)
//! and `CAN->ESR` health monitor.

use ecu_core::can::CanChannelHealth;
use stm32f0::stm32f0x2 as pac;

/// 500 kbps @ 48 MHz PCLK: `BRP=5 (÷6), TS1=12 (13 tq), TS2=1 (2 tq), SJW=0 (1 tq)` -> 16 tq, 87.5% SP.
pub const BTR_500K_AT_48MHZ: u32 = 0x001C_0005;
/// 250 kbps @ 48 MHz PCLK: `BRP=11 (÷12), TS1=12 (13 tq), TS2=1 (2 tq), SJW=0 (1 tq)` -> 16 tq, 87.5% SP.
pub const BTR_250K_AT_48MHZ: u32 = 0x001C_000B;
/// 125 kbps @ 48 MHz PCLK: `BRP=23 (÷24), TS1=12 (13 tq), TS2=1 (2 tq), SJW=0 (1 tq)` -> 16 tq, 87.5% SP.
pub const BTR_125K_AT_48MHZ: u32 = 0x001C_0017;

/// Initializes STM32F042 `bxCAN` with `ABOM` (auto bus-off recovery), supplied `btr`,
/// optional silent mode, and an accept-all filter on bank 0.
pub fn init_f042_can_raw(rcc: &mut pac::RCC, can: &mut pac::CAN, btr: u32, silent: bool) {
    rcc.apb1enr.modify(|_, w| w.canen().enabled());

    // Exit sleep and enter initialization mode.
    can.mcr.modify(|_, w| w.sleep().clear_bit().inrq().set_bit());
    while can.msr.read().inak().bit_is_clear() {}

    can.mcr.modify(|_, w| w.abom().set_bit().txfp().set_bit());
    let btr_val = if silent { btr | (1 << 31) } else { btr };
    can.btr.write(|w| unsafe { w.bits(btr_val) });

    // Accept-all 32-bit mask filter on bank 0 -> FIFO 0.
    can.fmr.modify(|_, w| w.finit().set_bit());
    can.fa1r.modify(|_, w| w.fact0().clear_bit());
    can.fm1r.modify(|_, w| w.fbm0().clear_bit());
    can.fs1r.modify(|_, w| w.fsc0().set_bit());
    can.ffa1r.modify(|_, w| w.ffa0().clear_bit());
    can.fb[0].fr1.write(|w| unsafe { w.bits(0) });
    can.fb[0].fr2.write(|w| unsafe { w.bits(0) });
    can.fa1r.modify(|_, w| w.fact0().set_bit());
    can.fmr.modify(|_, w| w.finit().clear_bit());

    // Leave initialization mode.
    can.mcr.modify(|_, w| w.inrq().clear_bit());
    while can.msr.read().inak().bit_is_set() {}
}

/// Updates `health` from STM32F042 `CAN->ESR` (`TEC`, `REC`, `EPVF`, `BOFF`).
pub fn service_f042_can_health(health: &mut CanChannelHealth) {
    // SAFETY: read-only access to STM32F042 `CAN->ESR`.
    unsafe {
        let esr = (*pac::CAN::ptr()).esr.read();
        health.tx_err_cnt = esr.tec().bits();
        health.rx_err_cnt = esr.rec().bits();
        health.error_passive = esr.epvf().bit_is_set();
        if esr.boff().bit_is_set() {
            health.bus_off_recoveries = health.bus_off_recoveries.saturating_add(1);
        }
    }
}
