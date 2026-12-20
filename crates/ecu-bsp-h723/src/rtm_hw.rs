//! STM32H723 hardware backend for `ecu-rtm-cm`: `TIM2` 1 MHz timebase, `TIM6` 10 Hz
//! supervisor timer, `IWDG1` watchdog gate, `RCC->RSR` reset-cause decode, and `DBGMCU` freeze.

use core::sync::atomic::{AtomicBool, Ordering};

use ecu_core::rtm::{RtmResetReason, RtmSupervisionDecision, RtmSupervisorEvaluator, RtmTaskSpec};
use ecu_rtm_cm::RtmRegistry;
use stm32h7xx_hal::{
    independent_watchdog::IndependentWatchdog,
    pac,
    prelude::*,
    rcc::{rec, CoreClocks},
    time::MilliSeconds,
    timer::{Event, Timer},
};

static TIM2_READY: AtomicBool = AtomicBool::new(false);

/// Reads and clears `RCC->RSR` at boot, returning `(decoded_reason, raw_rsr)`.
pub fn capture_reset_reason(rcc: &mut pac::RCC) -> (RtmResetReason, u32) {
    let r = rcc.rsr.read();
    let raw = r.bits();
    rcc.rsr.modify(|_, w| w.rmvf().clear());

    let reason = if r.wwdg1rstf().is_reset_occourred() {
        RtmResetReason::WindowWatchdog
    } else if r.iwdg1rstf().is_reset_occourred() {
        RtmResetReason::IndependentWatchdog
    } else if r.sftrstf().is_reset_occourred() {
        RtmResetReason::Software
    } else if r.porrstf().is_reset_occourred() {
        RtmResetReason::PowerOn
    } else if r.borrstf().is_reset_occourred() {
        RtmResetReason::Brownout
    } else if r.pinrstf().is_reset_occourred() {
        RtmResetReason::PinReset
    } else if r.lpwrrstf().is_reset_occourred() {
        RtmResetReason::LowPower
    } else if r.cpurstf().is_reset_occourred() {
        RtmResetReason::CpuReset
    } else {
        RtmResetReason::Unknown
    };
    (reason, raw)
}

/// Freezes `IWDG1`, `TIM2`, and `TIM6` when the Cortex-M7 core is halted by an SWD debugger.
pub fn configure_dbgmcu_freeze(dbgmcu: &mut pac::DBGMCU) {
    dbgmcu
        .apb1lfz1
        .modify(|_, w| w.dbg_tim2().set_bit().dbg_tim6().set_bit());
    dbgmcu.apb4fz1.modify(|_, w| w.dbg_wdglsd1().set_bit());
}

/// Starts `TIM2` as a free-running 32-bit `1 MHz` (`1 µs/tick`) monotonic counter.
pub fn init_micros_timer(tim2: pac::TIM2, prec: rec::Tim2, clocks: &CoreClocks) {
    let mut timer = tim2.tick_timer(1.MHz(), prec, clocks);
    timer.reset_counter();
    let _ = timer;
    TIM2_READY.store(true, Ordering::Release);
}

/// Reads the free-running `TIM2` 32-bit microsecond counter (`0` if called before init).
#[inline]
pub fn now_us() -> u32 {
    if !TIM2_READY.load(Ordering::Acquire) {
        return 0;
    }
    // SAFETY:
    // 1. Soundness: `TIM2->CNT` is a single aligned 32-bit hardware read-only register.
    // 2. Necessity: allows lock-free timestamping from any RTIC priority tier and `#[idle]`.
    // 3. Concurrency: read-only access with zero mutation; `TIM2` is owned nowhere else.
    // 4. Fail-safe: no side effects on GPIO or actuators.
    unsafe { (*pac::TIM2::ptr()).cnt.read().cnt().bits() }
}

/// Hardware timer (`TIM6` @ `10 Hz`) supervisor + `IWDG1` watchdog gate for STM32H723.
pub struct H7RtmSupervisor<const N: usize> {
    tim6: Timer<pac::TIM6>,
    iwdg: IndependentWatchdog,
    evaluator: RtmSupervisorEvaluator<N>,
    prev_counts: [u32; N],
    last_window_us: u32,
    registry: &'static RtmRegistry<N>,
    on_emergency_safe: fn(),
}

impl<const N: usize> H7RtmSupervisor<N> {
    /// Initializes `TIM6` (`10 Hz`) and starts `IWDG1` (`iwdg_timeout_ms`).
    /// Call at the **end** of `#[init]`.
    #[allow(clippy::too_many_arguments)]
    pub fn init(
        tim6: pac::TIM6,
        prec: rec::Tim6,
        clocks: &CoreClocks,
        iwdg1: pac::IWDG1,
        iwdg_timeout_ms: u32,
        registry: &'static RtmRegistry<N>,
        specs: [RtmTaskSpec; N],
        on_emergency_safe: fn(),
    ) -> Self {
        let mut tim6 = tim6.timer(10.Hz(), prec, clocks);
        tim6.clear_irq();
        tim6.listen(Event::TimeOut);

        let mut iwdg = IndependentWatchdog::new(iwdg1);
        iwdg.start(MilliSeconds::from_ticks(iwdg_timeout_ms));

        Self {
            tim6,
            iwdg,
            evaluator: RtmSupervisorEvaluator::new(specs),
            prev_counts: [0; N],
            last_window_us: now_us(),
            registry,
            on_emergency_safe,
        }
    }

    /// Executes one `100 ms` supervision tick (`TIM6_DAC` ISR).
    pub fn on_100ms_tick(&mut self) -> RtmSupervisionDecision {
        self.tim6.clear_irq();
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
