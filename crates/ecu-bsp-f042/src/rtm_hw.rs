//! STM32F042 hardware backend for `ecu-rtm-cm`:
//! - Native 32-bit `TIM2` free-running `1 MHz` (`1 µs/tick`) counter.
//! - `TIM14` `10 Hz` (`100 ms`) supervisor interrupt + `IWDG` independent watchdog gate.
//! - `RCC->CSR` reset-cause decode & `DBGMCU->APB1_FZ` freeze under SWD halt.

use portable_atomic::{AtomicBool, Ordering};

use ecu_core::rtm::{RtmResetReason, RtmSupervisionDecision, RtmSupervisorEvaluator, RtmTaskSpec};
use ecu_rtm_cm::RtmRegistry;
use stm32f0::stm32f0x2 as pac;

static TIM2_READY: AtomicBool = AtomicBool::new(false);

/// Reads and clears `RCC->CSR` at boot, returning `(decoded_reason, raw_csr)`.
pub fn capture_reset_reason(rcc: &mut pac::RCC) -> (RtmResetReason, u32) {
    let r = rcc.csr.read();
    let raw = r.bits();
    rcc.csr.modify(|_, w| w.rmvf().clear());

    let reason = if r.wwdgrstf().is_reset() {
        RtmResetReason::WindowWatchdog
    } else if r.iwdgrstf().is_reset() {
        RtmResetReason::IndependentWatchdog
    } else if r.sftrstf().is_reset() {
        RtmResetReason::Software
    } else if r.porrstf().is_reset() {
        RtmResetReason::PowerOn
    } else if r.pinrstf().is_reset() {
        RtmResetReason::PinReset
    } else if r.lpwrrstf().is_reset() {
        RtmResetReason::LowPower
    } else {
        RtmResetReason::Unknown
    };
    (reason, raw)
}

/// Freezes `TIM2`, `TIM14`, and `IWDG` when the Cortex-M0 core is halted under SWD.
pub fn configure_dbgmcu_freeze(dbgmcu: &mut pac::DBGMCU) {
    dbgmcu.apb1_fz.modify(|_, w| {
        w.dbg_tim2_stop()
            .set_bit()
            .dbg_tim14_stop()
            .set_bit()
            .dbg_iwdg_stop()
            .set_bit()
    });
}

/// Initializes native 32-bit `TIM2` as a free-running `1 MHz` (`1 µs/tick`) counter.
pub fn init_micros_timer(rcc: &mut pac::RCC, tim2: &mut pac::TIM2, tim_clk_hz: u32) {
    let psc = (tim_clk_hz / 1_000_000).saturating_sub(1) as u16;
    rcc.apb1enr.modify(|_, w| w.tim2en().enabled());
    rcc.apb1rstr.modify(|_, w| w.tim2rst().reset());
    rcc.apb1rstr.modify(|_, w| w.tim2rst().clear_bit());

    tim2.cr1.write(|w| w.cen().disabled());
    tim2.psc.write(|w| w.psc().bits(psc));
    tim2.arr.write(|w| w.arr().bits(0xFFFF_FFFF));
    tim2.cnt.write(|w| w.cnt().bits(0));
    tim2.egr.write(|w| w.ug().set_bit());
    tim2.sr.write(|w| w.uif().clear_bit());
    tim2.cr1.write(|w| w.cen().enabled());

    TIM2_READY.store(true, Ordering::Release);
}

/// Lock-free 32-bit `1 µs` timestamp from `TIM2->CNT`.
#[inline]
pub fn now_us() -> u32 {
    if !TIM2_READY.load(Ordering::Acquire) {
        return 0;
    }
    // SAFETY: read-only access to 32-bit `TIM2->CNT`.
    unsafe { (*pac::TIM2::ptr()).cnt.read().cnt().bits() }
}

/// Hardware timer (`TIM14` @ `10 Hz`) supervisor + `IWDG` watchdog gate for STM32F042.
pub struct F042RtmSupervisor<const N: usize> {
    tim14: pac::TIM14,
    iwdg: pac::IWDG,
    evaluator: RtmSupervisorEvaluator<N>,
    prev_counts: [u32; N],
    last_window_us: u32,
    registry: &'static RtmRegistry<N>,
    on_emergency_safe: fn(),
}

impl<const N: usize> F042RtmSupervisor<N> {
    /// Initializes `TIM14` at `10 Hz` (`100 ms`) and starts `IWDG` (`iwdg_timeout_ms`, ~40 kHz LSI).
    #[allow(clippy::too_many_arguments)]
    pub fn init(
        rcc: &mut pac::RCC,
        tim14: pac::TIM14,
        tim_clk_hz: u32,
        iwdg: pac::IWDG,
        iwdg_timeout_ms: u32,
        registry: &'static RtmRegistry<N>,
        specs: [RtmTaskSpec; N],
        on_emergency_safe: fn(),
    ) -> Self {
        rcc.apb1enr.modify(|_, w| w.tim14en().enabled());
        rcc.apb1rstr.modify(|_, w| w.tim14rst().reset());
        rcc.apb1rstr.modify(|_, w| w.tim14rst().clear_bit());

        // 10 kHz tick -> ARR = 999 gives exact 10 Hz (100 ms).
        let psc = (tim_clk_hz / 10_000).saturating_sub(1) as u16;
        tim14.psc.write(|w| w.psc().bits(psc));
        tim14.arr.write(|w| unsafe { w.arr().bits(999) });
        tim14.egr.write(|w| w.ug().set_bit());
        tim14.sr.write(|w| w.uif().clear_bit());
        tim14.dier.write(|w| w.uie().enabled());
        tim14.cr1.write(|w| w.cen().enabled());

        // Start IWDG (LSI ~40 kHz, /64 prescaler -> 625 Hz = 1.6 ms/tick).
        let rlr = ((iwdg_timeout_ms.saturating_mul(625)) / 1000).clamp(1, 0x0FFF) as u16;
        iwdg.kr.write(|w| w.key().enable());
        iwdg.kr.write(|w| unsafe { w.bits(0x5555) });
        while iwdg.sr.read().pvu().bit_is_set() {}
        iwdg.pr.write(|w| w.pr().divide_by64());
        while iwdg.sr.read().rvu().bit_is_set() {}
        iwdg.rlr.write(|w| w.rl().bits(rlr));
        while iwdg.sr.read().bits() != 0 {}
        iwdg.kr.write(|w| w.key().reset());

        Self {
            tim14,
            iwdg,
            evaluator: RtmSupervisorEvaluator::new(specs),
            prev_counts: [0; N],
            last_window_us: now_us(),
            registry,
            on_emergency_safe,
        }
    }

    /// Executes one `100 ms` supervision tick (`TIM14` ISR).
    pub fn on_100ms_tick(&mut self) -> RtmSupervisionDecision {
        self.tim14.sr.write(|w| w.uif().clear_bit());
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
            self.iwdg.kr.write(|w| w.key().reset());
        }
        decision
    }
}
