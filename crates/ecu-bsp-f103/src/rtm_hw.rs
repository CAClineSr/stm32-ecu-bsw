//! STM32F103C8T6 hardware backend for `ecu-rtm-cm`:
//! - Chained **`TIM2` (master 1 MHz 16-bit) -> `TIM3` (slave ITR1)** forming a
//!   zero-interrupt, free-running 32-bit `1 MHz` (`1 µs/tick`) counter.
//! - **`TIM4`** `10 Hz` supervisor interrupt + **`IWDG`** independent watchdog gate.
//! - **`RCC->CSR`** reset-cause decode & **`DBGMCU`** freeze under SWD halt.

use core::sync::atomic::{AtomicBool, Ordering};

use ecu_core::rtm::{RtmResetReason, RtmSupervisionDecision, RtmSupervisorEvaluator, RtmTaskSpec};
use ecu_rtm_cm::RtmRegistry;
use stm32f1xx_hal::{
    pac,
    prelude::*,
    rcc::Clocks,
    time::MilliSeconds,
    timer::{CounterHz, Event},
    watchdog::IndependentWatchdog,
};

static TIM_CHAIN_READY: AtomicBool = AtomicBool::new(false);

/// Reads and clears `RCC->CSR` at boot, returning `(decoded_reason, raw_csr)`.
pub fn capture_reset_reason(rcc: &mut pac::RCC) -> (RtmResetReason, u32) {
    let r = rcc.csr.read();
    let raw = r.bits();
    rcc.csr.modify(|_, w| w.rmvf().clear());

    let reason = if r.wwdgrstf().bit_is_set() {
        RtmResetReason::WindowWatchdog
    } else if r.iwdgrstf().bit_is_set() {
        RtmResetReason::IndependentWatchdog
    } else if r.sftrstf().bit_is_set() {
        RtmResetReason::Software
    } else if r.porrstf().bit_is_set() {
        RtmResetReason::PowerOn
    } else if r.pinrstf().bit_is_set() {
        RtmResetReason::PinReset
    } else if r.lpwrrstf().bit_is_set() {
        RtmResetReason::LowPower
    } else {
        RtmResetReason::Unknown
    };
    (reason, raw)
}

/// Freezes `TIM2`, `TIM3`, `TIM4`, and `IWDG` when the Cortex-M3 core is halted under SWD.
pub fn configure_dbgmcu_freeze(dbgmcu: &mut pac::DBGMCU) {
    dbgmcu.cr.modify(|_, w| {
        w.dbg_tim2_stop()
            .set_bit()
            .dbg_tim3_stop()
            .set_bit()
            .dbg_tim4_stop()
            .set_bit()
            .dbg_iwdg_stop()
            .set_bit()
    });
}

/// Chains `TIM2` (1 MHz master) -> `TIM3` (ITR1 slave, RM0008 Table 82) into a
/// free-running 32-bit `1 µs/tick` monotonic counter that runs cleanly through `wfi()`.
pub fn init_chained_micros_timer(tim2: pac::TIM2, tim3: pac::TIM3, clocks: &Clocks) {
    let tim_clk_hz = clocks.pclk1_tim().raw();
    let psc = (tim_clk_hz / 1_000_000).saturating_sub(1) as u16;

    // SAFETY: exclusive boot-time initialization of RCC APB1 clocks and owned TIM2/TIM3.
    unsafe {
        let rcc = &*pac::RCC::ptr();
        rcc.apb1enr
            .modify(|_, w| w.tim2en().set_bit().tim3en().set_bit());
        rcc.apb1rstr
            .modify(|_, w| w.tim2rst().set_bit().tim3rst().set_bit());
        rcc.apb1rstr
            .modify(|_, w| w.tim2rst().clear_bit().tim3rst().clear_bit());
    }

    // Master TIM2: 1 MHz 16-bit up-counter emitting Update TRGO (MMS = 0b010) on every wrap.
    tim2.psc.write(|w| w.psc().bits(psc));
    tim2.arr.write(|w| w.arr().bits(0xFFFF));
    tim2.cr2.modify(|_, w| w.mms().update());
    tim2.egr.write(|w| w.ug().set_bit());
    tim2.sr.write(|w| w.uif().clear_bit());

    // Slave TIM3: External Clock Mode 1 (SMS = 0b111) driven by ITR1 = TIM2 TRGO (TS = 0b001).
    tim3.psc.write(|w| w.psc().bits(0));
    tim3.arr.write(|w| w.arr().bits(0xFFFF));
    tim3.smcr.modify(|_, w| w.ts().itr1().sms().ext_clock_mode());
    tim3.egr.write(|w| w.ug().set_bit());
    tim3.sr.write(|w| w.uif().clear_bit());

    // Enable slave first, then master.
    tim3.cr1.modify(|_, w| w.cen().set_bit());
    tim2.cr1.modify(|_, w| w.cen().set_bit());

    TIM_CHAIN_READY.store(true, Ordering::Release);
}

/// Race-free hi-lo-hi read of the chained `TIM3:TIM2` 32-bit `1 µs` counter.
#[inline]
pub fn now_us() -> u32 {
    if !TIM_CHAIN_READY.load(Ordering::Acquire) {
        return 0;
    }
    // SAFETY:
    // 1. Soundness: `TIM2->CNT` and `TIM3->CNT` are read-only 16-bit hardware counter registers.
    // 2. Necessity: provides lock-free timestamping across all RTIC priorities and `#[idle]`.
    // 3. Concurrency: hi-lo-hi loop guarantees tear-free 32-bit read across TIM2 overflow.
    // 4. Fail-safe: zero side effects on peripherals or actuators.
    unsafe {
        let tim2 = &*pac::TIM2::ptr();
        let tim3 = &*pac::TIM3::ptr();
        loop {
            let hi1 = tim3.cnt.read().cnt().bits();
            let lo = tim2.cnt.read().cnt().bits();
            let hi2 = tim3.cnt.read().cnt().bits();
            if hi1 == hi2 {
                return ((hi1 as u32) << 16) | (lo as u32);
            }
        }
    }
}

/// Hardware timer (`TIM4` @ `10 Hz`) supervisor + `IWDG` watchdog gate for STM32F103C8T6.
pub struct F103RtmSupervisor<const N: usize> {
    tim4: CounterHz<pac::TIM4>,
    iwdg: IndependentWatchdog,
    evaluator: RtmSupervisorEvaluator<N>,
    prev_counts: [u32; N],
    last_window_us: u32,
    registry: &'static RtmRegistry<N>,
    on_emergency_safe: fn(),
}

impl<const N: usize> F103RtmSupervisor<N> {
    /// Initializes `TIM4` (`10 Hz`) and starts `IWDG` (`iwdg_timeout_ms`).
    #[allow(clippy::too_many_arguments)]
    pub fn init(
        tim4: pac::TIM4,
        clocks: &Clocks,
        iwdg: pac::IWDG,
        iwdg_timeout_ms: u32,
        registry: &'static RtmRegistry<N>,
        specs: [RtmTaskSpec; N],
        on_emergency_safe: fn(),
    ) -> Self {
        let mut tim4 = tim4.counter_hz(clocks);
        tim4.start(10.Hz()).expect("TIM4 10 Hz start");
        tim4.clear_interrupt(Event::Update);
        tim4.listen(Event::Update);

        let mut iwdg = IndependentWatchdog::new(iwdg);
        iwdg.start(MilliSeconds::from_ticks(iwdg_timeout_ms));

        Self {
            tim4,
            iwdg,
            evaluator: RtmSupervisorEvaluator::new(specs),
            prev_counts: [0; N],
            last_window_us: now_us(),
            registry,
            on_emergency_safe,
        }
    }

    /// Executes one `100 ms` supervision tick (`TIM4` ISR).
    pub fn on_100ms_tick(&mut self) -> RtmSupervisionDecision {
        self.tim4.clear_interrupt(Event::Update);
        let decision = self.registry.step_supervisor_100ms(
            now_us(),
            &mut self.evaluator,
            &mut self.prev_counts,
            &mut self.last_window_us,
        );
        if decision.force_emergency_safe_state {
            (self.on_emergency_safe)();
        }
        if decision.feed_iwdg {
            self.iwdg.feed();
        }
        decision
    }
}
