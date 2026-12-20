//! Anti-catch-up-storm periodic deadline state machine (monotonic-agnostic).

/// Action returned by [`PeriodicDeadline::advance`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeadlineAction {
    /// Sleep until the given absolute monotonic tick value.
    SleepUntil(u32),
    /// Current tick has already reached/passed the deadline; resynced to `now_ticks`.
    Overrun { missed: u32 },
}

/// Tracks periodic task wakeups and resyncs on overrun instead of triggering a 100% CPU
/// catch-up burst. Wrap in each firmware crate with `Mono::now()` / `Mono::delay_until()`.
#[derive(Debug, Clone, Copy)]
pub struct PeriodicDeadline {
    period_ticks: u32,
    next_tick: u32,
}

impl PeriodicDeadline {
    pub const fn new(period_ticks: u32, start_ticks: u32) -> Self {
        let p = if period_ticks == 0 { 1 } else { period_ticks };
        Self {
            period_ticks: p,
            next_tick: start_ticks,
        }
    }

    #[inline]
    pub const fn period_ticks(&self) -> u32 {
        self.period_ticks
    }

    #[inline]
    pub const fn next_tick(&self) -> u32 {
        self.next_tick
    }

    /// Advances to the next deadline using wrap-safe signed subtraction (`now - next >= 0`).
    pub fn advance(&mut self, now_ticks: u32) -> DeadlineAction {
        let target = self.next_tick.wrapping_add(self.period_ticks);
        let late = now_ticks.wrapping_sub(target) as i32;
        if late >= 0 {
            let missed = (late as u32 / self.period_ticks).saturating_add(1);
            self.next_tick = now_ticks;
            DeadlineAction::Overrun { missed }
        } else {
            self.next_tick = target;
            DeadlineAction::SleepUntil(target)
        }
    }
}
