//! Multi-channel STM32H723 FDCAN hardware init, 40 MHz bit timings, `FDCAN3` Message RAM
//! partitioning, and Bus-Off auto-recovery.

use core::num::{NonZeroU16, NonZeroU8};

use ecu_core::can::CanChannelHealth;
use fdcan::{
    config::{FrameTransmissionConfig, GlobalFilter, NominalBitTiming},
    filter::{ExtendedFilter, ExtendedFilterSlot, StandardFilter, StandardFilterSlot},
    message_ram::{
        EXTENDED_FILTER_MAX, RX_FIFO_MAX, STANDARD_FILTER_MAX, TX_EVENT_MAX, TX_FIFO_MAX,
    },
    ConfigMode, FdCan,
};
use stm32h7xx_hal::{
    can::Can,
    gpio::{
        gpiob::{PB12, PB13},
        gpiod::{PD0, PD1},
        Alternate, Speed,
    },
    pac::{fdcan1, FDCAN1, FDCAN2},
    prelude::*,
    rcc::rec,
};

/// RM0468 Table 2 peripheral base addresses for STM32H723 FDCAN1/2/3 & shared Message RAM.
pub const FDCAN1_BASE_ADDR: usize = 0x4000_A000;
pub const FDCAN2_BASE_ADDR: usize = 0x4000_A400;
pub const FDCAN_MSG_RAM_BASE: usize = 0x4000_AC00;
pub const FDCAN3_BASE_ADDR: usize = 0x4000_D400;
/// Word offset (`2048` words = `+8 KiB` = `0x4000_CC00`) for FDCAN3 inside the 10 KiB Message RAM.
pub const FDCAN3_MSG_RAM_WORD_OFFSET: u16 = 0x800;

/// Zero-sized handle representing STM32H723's third Bosch M_CAN controller (`FDCAN3`).
pub struct FdCan3Peripheral {
    _private: (),
}

unsafe impl fdcan::Instance for FdCan3Peripheral {
    const REGISTERS: *mut fdcan::RegisterBlock = FDCAN3_BASE_ADDR as *mut _;
}

unsafe impl fdcan::message_ram::Instance for FdCan3Peripheral {
    const MSG_RAM: *mut fdcan::message_ram::RegisterBlock =
        (FDCAN_MSG_RAM_BASE + (FDCAN3_MSG_RAM_WORD_OFFSET as usize) * 4) as *mut _;
}

/// 500 kbps nominal bit timing for 40 MHz FDCAN kernel clock (87.5% sample point).
pub fn bit_timing_500k_at_40mhz() -> NominalBitTiming {
    NominalBitTiming {
        prescaler: NonZeroU16::new(5).unwrap(),
        seg1: NonZeroU8::new(13).unwrap(),
        seg2: NonZeroU8::new(2).unwrap(),
        sync_jump_width: NonZeroU8::new(1).unwrap(),
    }
}

/// 250 kbps nominal bit timing for 40 MHz FDCAN kernel clock (87.5% sample point).
pub fn bit_timing_250k_at_40mhz() -> NominalBitTiming {
    NominalBitTiming {
        prescaler: NonZeroU16::new(10).unwrap(),
        seg1: NonZeroU8::new(13).unwrap(),
        seg2: NonZeroU8::new(2).unwrap(),
        sync_jump_width: NonZeroU8::new(1).unwrap(),
    }
}

/// 33.333 kbps nominal bit timing for 40 MHz FDCAN kernel clock (87.5% sample point).
pub fn bit_timing_33k3_at_40mhz() -> NominalBitTiming {
    NominalBitTiming {
        prescaler: NonZeroU16::new(75).unwrap(),
        seg1: NonZeroU8::new(13).unwrap(),
        seg2: NonZeroU8::new(2).unwrap(),
        sync_jump_width: NonZeroU8::new(1).unwrap(),
    }
}

/// Initializes **FDCAN1** and **FDCAN2** into `ConfigMode` (accept-all filters, Classic CAN,
/// RX FIFO0 Line 0 IRQ enabled) so the caller chooses `.into_normal()` or `.into_bus_monitoring()`.
pub fn init_primary_can_buses_config(
    fdcan1: FDCAN1,
    fdcan2: FDCAN2,
    can1_pins: (PD1<Alternate<9>>, PD0<Alternate<9>>),
    can2_pins: (PB13<Alternate<9>>, PB12<Alternate<9>>),
    fdcan_prec: rec::Fdcan,
    timing1: NominalBitTiming,
    timing2: NominalBitTiming,
) -> (
    FdCan<Can<FDCAN1>, ConfigMode>,
    FdCan<Can<FDCAN2>, ConfigMode>,
) {
    let fdcan_prec = fdcan_prec.kernel_clk_mux(rec::FdcanClkSel::Pll1Q);
    // Both FDCAN1 and FDCAN2 (and FDCAN3) share the single RCC APB1H FDCAN clock gate.
    // SAFETY: `rec::Fdcan` is a zero-sized peripheral reset/enable token.
    let fdcan2_prec: rec::Fdcan = unsafe { core::ptr::read(&fdcan_prec) };

    let mut can1 = fdcan1.fdcan(
        can1_pins.0.speed(Speed::VeryHigh),
        can1_pins.1.speed(Speed::VeryHigh),
        fdcan_prec,
    );
    can1.set_protocol_exception_handling(false);
    can1.set_nominal_bit_timing(timing1);
    can1.set_standard_filter(
        StandardFilterSlot::_0,
        StandardFilter::accept_all_into_fifo0(),
    );
    can1.set_extended_filter(
        ExtendedFilterSlot::_0,
        ExtendedFilter::accept_all_into_fifo0(),
    );
    let cfg1 = can1
        .get_config()
        .set_frame_transmit(FrameTransmissionConfig::ClassicCanOnly)
        .set_global_filter(GlobalFilter::default());
    can1.apply_config(cfg1);
    can1.enable_interrupt_line(fdcan::interrupt::InterruptLine::_0, true);
    can1.enable_interrupt(fdcan::interrupt::Interrupt::RxFifo0NewMsg);

    let mut can2 = fdcan2.fdcan(
        can2_pins.0.speed(Speed::VeryHigh),
        can2_pins.1.speed(Speed::VeryHigh),
        fdcan2_prec,
    );
    can2.set_protocol_exception_handling(false);
    can2.set_nominal_bit_timing(timing2);
    can2.set_standard_filter(
        StandardFilterSlot::_0,
        StandardFilter::accept_all_into_fifo0(),
    );
    can2.set_extended_filter(
        ExtendedFilterSlot::_0,
        ExtendedFilter::accept_all_into_fifo0(),
    );
    let cfg2 = can2
        .get_config()
        .set_frame_transmit(FrameTransmissionConfig::ClassicCanOnly)
        .set_global_filter(GlobalFilter::default());
    can2.apply_config(cfg2);
    can2.enable_interrupt_line(fdcan::interrupt::InterruptLine::_0, true);
    can2.enable_interrupt(fdcan::interrupt::Interrupt::RxFifo0NewMsg);

    (can1, can2)
}

/// Initializes **FDCAN3** into `ConfigMode` with its dedicated Message RAM partition at
/// word offset `0x800` (`0x4000_CC00`) and accept-all 11-bit/29-bit FIFO0 filters.
///
/// # Safety
/// Caller must ensure `FDCAN` APB1H + `PLL1Q` clocks are already enabled and this is called
/// at most once.
pub unsafe fn init_fdcan3_config(timing: NominalBitTiming) -> FdCan<FdCan3Peripheral, ConfigMode> {
    let mut can = FdCan::new(FdCan3Peripheral { _private: () }).into_config_mode();
    configure_fdcan3_message_ram();
    can.set_protocol_exception_handling(false);
    can.set_nominal_bit_timing(timing);
    can.set_standard_filter(
        StandardFilterSlot::_0,
        StandardFilter::accept_all_into_fifo0(),
    );
    can.set_extended_filter(
        ExtendedFilterSlot::_0,
        ExtendedFilter::accept_all_into_fifo0(),
    );
    let cfg = can
        .get_config()
        .set_frame_transmit(FrameTransmissionConfig::ClassicCanOnly)
        .set_global_filter(GlobalFilter::default());
    can.apply_config(cfg);
    can
}

/// Programs STM32H723 `FDCAN3` Message RAM pointer registers starting at word offset `0x800`.
pub unsafe fn configure_fdcan3_message_ram() {
    let can = &*(FDCAN3_BASE_ADDR as *const fdcan1::RegisterBlock);
    let mut word_adr: u16 = FDCAN3_MSG_RAM_WORD_OFFSET;

    can.sidfc
        .modify(|_, w| w.flssa().bits(word_adr).lss().bits(STANDARD_FILTER_MAX));
    word_adr += STANDARD_FILTER_MAX as u16;

    can.xidfc
        .modify(|_, w| w.flesa().bits(word_adr).lse().bits(EXTENDED_FILTER_MAX));
    word_adr += 2 * EXTENDED_FILTER_MAX as u16;

    can.rxf0c.modify(|_, w| {
        w.f0sa()
            .bits(word_adr)
            .f0s()
            .bits(RX_FIFO_MAX)
            .f0wm()
            .bits(RX_FIFO_MAX)
    });
    word_adr += 18 * RX_FIFO_MAX as u16;

    can.rxf1c.modify(|_, w| {
        w.f1sa()
            .bits(word_adr)
            .f1s()
            .bits(RX_FIFO_MAX)
            .f1wm()
            .bits(RX_FIFO_MAX)
    });
    word_adr += 18 * RX_FIFO_MAX as u16;

    can.txefc.modify(|_, w| {
        w.efsa()
            .bits(word_adr)
            .efs()
            .bits(TX_EVENT_MAX)
            .efwm()
            .bits(TX_EVENT_MAX)
    });
    word_adr += 2 * TX_EVENT_MAX as u16;

    can.txbc
        .modify(|_, w| w.tbsa().bits(word_adr).tfqs().bits(TX_FIFO_MAX));
    word_adr += 18 * TX_FIFO_MAX as u16;

    can.rxbc.modify(|_, w| w.rbsa().bits(word_adr));

    can.rxesc
        .modify(|_, w| w.rbds().bits(0b111).f1ds().bits(0b111).f0ds().bits(0b111));
    can.txesc.modify(|_, w| w.tbds().bits(0b111));
}

/// Reads Bosch M_CAN `PSR` & `ECR` at `base_addr`, updates `health`, and clears `CCCR.INIT`
/// to trigger automatic Bus-Off recovery if `PSR.BO == 1`.
///
/// Works identically for `FDCAN1_BASE_ADDR`, `FDCAN2_BASE_ADDR`, and `FDCAN3_BASE_ADDR`
/// regardless of whether the controller is in `NormalOperationMode` or `BusMonitoringMode`.
pub fn service_fdcan_health(base_addr: usize, health: &mut CanChannelHealth) {
    // SAFETY: caller passes one of `FDCAN{1,2,3}_BASE_ADDR` mapped to Bosch M_CAN registers.
    unsafe {
        let can = &*(base_addr as *const fdcan1::RegisterBlock);
        let ecr = can.ecr.read();
        let psr = can.psr.read();
        health.tx_err_cnt = ecr.tec().bits();
        health.rx_err_cnt = ecr.rec().bits();
        health.error_passive = psr.ep().bit_is_set();
        if psr.bo().bit_is_set() {
            can.cccr.modify(|_, w| w.init().clear_bit());
            health.bus_off_recoveries = health.bus_off_recoveries.saturating_add(1);
        }
    }
}
