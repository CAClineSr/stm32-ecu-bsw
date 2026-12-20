//! Lock-free per-task execution metrics registry, RAII task/stall guards, and
//! DWARF-compatible [`RtmLiveSnapshot`] layout.

use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, Ordering};

use ecu_core::rtm::{
    RtmResetReason, RtmSupervisionDecision, RtmSupervisorEvaluator, RtmTaskSpec,
};

use crate::stack;

/// Live DWARF-visible RTM snapshot mirrored to RAM (`RTM_LIVE_RAM`) for SWD/RustTooner.
///
/// Field order and types match the canonical RustTooner ABI for `N = 6`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct RtmLiveSnapshot<const N: usize> {
    pub cpu_load_pct_x10: u16,
    pub cpu_load_peak_pct_x10: u16,
    pub last_reset_reason: u8,
    pub supervisor_fault_mask: u8,
    pub timing_fault_active: bool,
    pub _pad: u8,
    pub task_rate_hz: [u16; N],
    pub task_last_exec_us: [u32; N],
    pub task_max_exec_us: [u32; N],
    pub task_min_period_us: [u32; N],
    pub task_max_period_us: [u32; N],
    pub task_overruns: [u32; N],
    pub task_missed_ticks: [u32; N],
    pub stack_used_bytes: u32,
    pub stack_total_bytes: u32,
    pub supervisor_violations: u32,
    pub supervisor_timing_faults: u16,
    pub pvd_events: u16,
    pub boot_rsr_raw: u32,
}

impl<const N: usize> RtmLiveSnapshot<N> {
    pub const fn zeroed() -> Self {
        Self {
            cpu_load_pct_x10: 0,
            cpu_load_peak_pct_x10: 0,
            last_reset_reason: 0,
            supervisor_fault_mask: 0,
            timing_fault_active: false,
            _pad: 0,
            task_rate_hz: [0; N],
            task_last_exec_us: [0; N],
            task_max_exec_us: [0; N],
            task_min_period_us: [0; N],
            task_max_period_us: [0; N],
            task_overruns: [0; N],
            task_missed_ticks: [0; N],
            stack_used_bytes: 0,
            stack_total_bytes: 0,
            supervisor_violations: 0,
            supervisor_timing_faults: 0,
            pvd_events: 0,
            boot_rsr_raw: 0,
        }
    }
}

impl<const N: usize> Default for RtmLiveSnapshot<N> {
    fn default() -> Self {
        Self::zeroed()
    }
}

/// Lock-free per-task execution metrics slot.
pub struct AtomicTaskStats {
    exec_count: AtomicU32,
    prev_start_us: AtomicU32,
    has_started: AtomicBool,
    last_exec_us: AtomicU32,
    max_exec_us: AtomicU32,
    min_period_us: AtomicU32,
    max_period_us: AtomicU32,
    overrun_count: AtomicU32,
    missed_ticks: AtomicU32,
}

impl AtomicTaskStats {
    pub const fn new() -> Self {
        Self {
            exec_count: AtomicU32::new(0),
            prev_start_us: AtomicU32::new(0),
            has_started: AtomicBool::new(false),
            last_exec_us: AtomicU32::new(0),
            max_exec_us: AtomicU32::new(0),
            min_period_us: AtomicU32::new(u32::MAX),
            max_period_us: AtomicU32::new(0),
            overrun_count: AtomicU32::new(0),
            missed_ticks: AtomicU32::new(0),
        }
    }
}

/// Lock-free container for all RTM counters of an ECU with `N` instrumented tasks/ISRs.
pub struct RtmRegistry<const N: usize> {
    specs: [RtmTaskSpec; N],
    stats: [AtomicTaskStats; N],
    rate_hz: [AtomicU16; N],
    us_hi_wraps: AtomicU32,
    us_last_lo: AtomicU32,
    idle_accum_us: AtomicU32,
    cpu_load_pct_x10: AtomicU16,
    cpu_load_peak_pct_x10: AtomicU16,
    stack_used_bytes: AtomicU32,
    stack_total_bytes: AtomicU32,
    boot_reset_reason: AtomicU8,
    boot_rsr_raw: AtomicU32,
    timing_fault_active: AtomicBool,
    supervisor_fault_mask: AtomicU8,
    supervisor_violations: AtomicU32,
    supervisor_timing_faults: AtomicU16,
    pvd_events: AtomicU16,
    flash_stall_in_progress: AtomicBool,
}

impl<const N: usize> RtmRegistry<N> {
    /// Creates a new `const`-initializable RTM registry for `N` tasks.
    pub const fn new(specs: [RtmTaskSpec; N]) -> Self {
        Self {
            specs,
            stats: [const { AtomicTaskStats::new() }; N],
            rate_hz: [const { AtomicU16::new(0) }; N],
            us_hi_wraps: AtomicU32::new(0),
            us_last_lo: AtomicU32::new(0),
            idle_accum_us: AtomicU32::new(0),
            cpu_load_pct_x10: AtomicU16::new(0),
            cpu_load_peak_pct_x10: AtomicU16::new(0),
            stack_used_bytes: AtomicU32::new(0),
            stack_total_bytes: AtomicU32::new(0),
            boot_reset_reason: AtomicU8::new(RtmResetReason::Unknown.as_u8()),
            boot_rsr_raw: AtomicU32::new(0),
            timing_fault_active: AtomicBool::new(false),
            supervisor_fault_mask: AtomicU8::new(0),
            supervisor_violations: AtomicU32::new(0),
            supervisor_timing_faults: AtomicU16::new(0),
            pvd_events: AtomicU16::new(0),
            flash_stall_in_progress: AtomicBool::new(false),
        }
    }

    #[inline]
    pub const fn specs(&self) -> &[RtmTaskSpec; N] {
        &self.specs
    }

    /// Resets the 64-bit microsecond wrap epoch at timer init.
    pub fn reset_us_wrap(&self) {
        self.us_last_lo.store(0, Ordering::Release);
        self.us_hi_wraps.store(0, Ordering::Release);
    }

    /// Updates the 64-bit wrap epoch using a fresh 32-bit `now_us` reading (call at >= 1 Hz).
    pub fn update_us_wrap(&self, lo: u32) {
        let prev = self.us_last_lo.swap(lo, Ordering::AcqRel);
        if lo < prev {
            self.us_hi_wraps.fetch_add(1, Ordering::Release);
        }
    }

    /// Extends a free-running 32-bit microsecond counter reading to 64 bits.
    #[inline]
    pub fn extend_us_64(&self, lo: u32) -> u64 {
        let prev = self.us_last_lo.load(Ordering::Acquire);
        let mut hi = self.us_hi_wraps.load(Ordering::Acquire);
        if lo < prev {
            hi = hi.wrapping_add(1);
        }
        ((hi as u64) << 32) | (lo as u64)
    }

    /// Stores the decoded boot reset cause and raw reset status register.
    pub fn record_boot_reset(&self, reason: RtmResetReason, raw_reg: u32) {
        self.boot_reset_reason
            .store(reason.as_u8(), Ordering::Release);
        self.boot_rsr_raw.store(raw_reg, Ordering::Release);
    }

    /// Paints unused MSP stack RAM at boot and records total/initial usage.
    pub fn paint_stack_at_init(&self) -> u32 {
        let (total, used) = stack::paint_stack_at_init();
        self.stack_total_bytes.store(total, Ordering::Release);
        self.stack_used_bytes.store(used, Ordering::Release);
        total
    }

    /// Scans the painted MSP stack watermark and updates the monotonic peak.
    pub fn scan_stack_used_bytes(&self) -> u32 {
        let used = stack::scan_stack_used_bytes();
        let prev = self.stack_used_bytes.fetch_max(used, Ordering::AcqRel);
        used.max(prev)
    }

    /// Accumulates pure-sleep microseconds measured in `#[idle]`.
    #[inline]
    pub fn record_idle_us(&self, delta_us: u32) {
        self.idle_accum_us.fetch_add(delta_us, Ordering::Relaxed);
    }

    /// Records missed periodic ticks for `task_idx`.
    #[inline]
    pub fn record_missed_ticks(&self, task_idx: usize, missed: u32) {
        if let Some(slot) = self.stats.get(task_idx) {
            slot.missed_ticks.fetch_add(missed, Ordering::Relaxed);
        }
    }

    /// Records a rising edge of a low-voltage / PVD detector.
    #[inline]
    pub fn record_pvd_low_edge(&self) {
        let _ = self
            .pvd_events
            .fetch_update(Ordering::Relaxed, Ordering::Relaxed, |v| {
                Some(v.saturating_add(1))
            });
    }

    /// True when the supervisor has latched a debounced real-time timing fault.
    #[inline]
    pub fn is_timing_fault_active(&self) -> bool {
        self.timing_fault_active.load(Ordering::Acquire)
    }

    /// Enters an RAII scope guard recording period jitter, WCET, overruns, and alive count.
    #[inline]
    pub fn enter_task(&self, task_idx: usize, now_us: fn() -> u32) -> RtmTaskGuard<'_, N> {
        let start_us = now_us();
        if let Some(slot) = self.stats.get(task_idx) {
            let prev = slot.prev_start_us.swap(start_us, Ordering::Relaxed);
            if slot.has_started.swap(true, Ordering::Relaxed) {
                let period_us = start_us.wrapping_sub(prev);
                slot.min_period_us.fetch_min(period_us, Ordering::Relaxed);
                slot.max_period_us.fetch_max(period_us, Ordering::Relaxed);
            }
        }
        RtmTaskGuard {
            registry: self,
            task_idx,
            start_us,
            now_us,
        }
    }

    /// Enters an RAII guard suppressing supervisor stall trips during internal Flash erase/write.
    #[inline]
    pub fn enter_flash_stall(&self) -> CalFlashStallGuard<'_> {
        self.flash_stall_in_progress.store(true, Ordering::Release);
        CalFlashStallGuard {
            flag: &self.flash_stall_in_progress,
        }
    }

    /// Runs one `100 ms` hardware-timer supervisor step, updating CPU load, task rates,
    /// and supervision fault flags.
    pub fn step_supervisor_100ms(
        &self,
        now_us: u32,
        evaluator: &mut RtmSupervisorEvaluator<N>,
        prev_counts: &mut [u32; N],
        last_window_us: &mut u32,
    ) -> RtmSupervisionDecision {
        self.update_us_wrap(now_us);

        let window_us = now_us.wrapping_sub(*last_window_us);
        *last_window_us = now_us;

        let idle_us = self.idle_accum_us.swap(0, Ordering::Relaxed);
        if window_us > 0 {
            let busy_us = window_us.saturating_sub(idle_us);
            let load_x10 = (((busy_us as u64) * 1_000) / (window_us as u64)).min(1_000) as u16;
            self.cpu_load_pct_x10.store(load_x10, Ordering::Release);
            self.cpu_load_peak_pct_x10
                .fetch_max(load_x10, Ordering::Relaxed);
        }

        let mut deltas = [0u32; N];
        for i in 0..N {
            let cur = self.stats[i].exec_count.load(Ordering::Acquire);
            let d = cur.wrapping_sub(prev_counts[i]);
            prev_counts[i] = cur;
            deltas[i] = d;
            let hz = d.saturating_mul(10).min(u16::MAX as u32) as u16;
            self.rate_hz[i].store(hz, Ordering::Relaxed);
        }

        let flash_stall = self.flash_stall_in_progress.load(Ordering::Acquire);
        let decision = evaluator.evaluate_100ms(&deltas, flash_stall);

        self.timing_fault_active
            .store(decision.timing_fault_active, Ordering::Release);
        self.supervisor_fault_mask
            .store(decision.rate_fault_mask, Ordering::Release);
        self.supervisor_violations
            .store(evaluator.total_rate_violations(), Ordering::Relaxed);
        self.supervisor_timing_faults
            .store(evaluator.total_timing_fault_trips(), Ordering::Relaxed);

        decision
    }

    /// Reads a consistent lock-free snapshot of all live RTM metrics.
    pub fn read_live_snapshot(&self) -> RtmLiveSnapshot<N> {
        let mut task_rate_hz = [0u16; N];
        let mut task_last_exec_us = [0u32; N];
        let mut task_max_exec_us = [0u32; N];
        let mut task_min_period_us = [0u32; N];
        let mut task_max_period_us = [0u32; N];
        let mut task_overruns = [0u32; N];
        let mut task_missed_ticks = [0u32; N];

        for i in 0..N {
            let slot = &self.stats[i];
            task_rate_hz[i] = self.rate_hz[i].load(Ordering::Relaxed);
            task_last_exec_us[i] = slot.last_exec_us.load(Ordering::Relaxed);
            task_max_exec_us[i] = slot.max_exec_us.load(Ordering::Relaxed);
            let min_p = slot.min_period_us.load(Ordering::Relaxed);
            task_min_period_us[i] = if min_p == u32::MAX { 0 } else { min_p };
            task_max_period_us[i] = slot.max_period_us.load(Ordering::Relaxed);
            task_overruns[i] = slot.overrun_count.load(Ordering::Relaxed);
            task_missed_ticks[i] = slot.missed_ticks.load(Ordering::Relaxed);
        }

        RtmLiveSnapshot {
            cpu_load_pct_x10: self.cpu_load_pct_x10.load(Ordering::Acquire),
            cpu_load_peak_pct_x10: self.cpu_load_peak_pct_x10.load(Ordering::Relaxed),
            last_reset_reason: self.boot_reset_reason.load(Ordering::Acquire),
            supervisor_fault_mask: self.supervisor_fault_mask.load(Ordering::Relaxed),
            timing_fault_active: self.timing_fault_active.load(Ordering::Acquire),
            _pad: 0,
            task_rate_hz,
            task_last_exec_us,
            task_max_exec_us,
            task_min_period_us,
            task_max_period_us,
            task_overruns,
            task_missed_ticks,
            stack_used_bytes: self.stack_used_bytes.load(Ordering::Relaxed),
            stack_total_bytes: self.stack_total_bytes.load(Ordering::Relaxed),
            supervisor_violations: self.supervisor_violations.load(Ordering::Relaxed),
            supervisor_timing_faults: self.supervisor_timing_faults.load(Ordering::Relaxed),
            pvd_events: self.pvd_events.load(Ordering::Relaxed),
            boot_rsr_raw: self.boot_rsr_raw.load(Ordering::Relaxed),
        }
    }
}

/// RAII scope guard recording one RTIC task/ISR invocation into an [`RtmRegistry`].
pub struct RtmTaskGuard<'a, const N: usize> {
    registry: &'a RtmRegistry<N>,
    task_idx: usize,
    start_us: u32,
    now_us: fn() -> u32,
}

impl<const N: usize> Drop for RtmTaskGuard<'_, N> {
    #[inline]
    fn drop(&mut self) {
        let exec_us = (self.now_us)().wrapping_sub(self.start_us);
        if let Some(slot) = self.registry.stats.get(self.task_idx) {
            slot.last_exec_us.store(exec_us, Ordering::Relaxed);
            slot.max_exec_us.fetch_max(exec_us, Ordering::Relaxed);
            if exec_us > self.registry.specs[self.task_idx].budget_us {
                slot.overrun_count.fetch_add(1, Ordering::Relaxed);
            }
            slot.exec_count.fetch_add(1, Ordering::Release);
        }
    }
}

/// RAII guard marking an intentional internal Flash stall so hardware-timer supervision
/// does not misclassify the instruction-fetch pause as a real-time task failure.
pub struct CalFlashStallGuard<'a> {
    flag: &'a AtomicBool,
}

impl Drop for CalFlashStallGuard<'_> {
    #[inline]
    fn drop(&mut self) {
        self.flag.store(false, Ordering::Release);
    }
}
