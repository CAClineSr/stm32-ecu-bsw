//! Generic pure `#![no_std]` Real-Time Metrics (RTM) reset-cause classification and
//! Priority-5 task-rate / alive-supervision evaluator.

#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};

/// Platform-independent classification of STM32 `RCC->RSR` / `RCC->CSR` boot reset cause.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum RtmResetReason {
    #[default]
    Unknown = 0,
    PowerOn = 1,
    PinReset = 2,
    Brownout = 3,
    Software = 4,
    CpuReset = 5,
    IndependentWatchdog = 6,
    WindowWatchdog = 7,
    LowPower = 8,
}

impl RtmResetReason {
    #[inline]
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    #[inline]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::PowerOn,
            2 => Self::PinReset,
            3 => Self::Brownout,
            4 => Self::Software,
            5 => Self::CpuReset,
            6 => Self::IndependentWatchdog,
            7 => Self::WindowWatchdog,
            8 => Self::LowPower,
            _ => Self::Unknown,
        }
    }

    #[inline]
    pub const fn bit_mask(self) -> u8 {
        let v = self.as_u8();
        let shift = if v > 7 { 7 } else { v };
        1u8 << shift
    }

    #[inline]
    pub const fn is_watchdog(self) -> bool {
        matches!(self, Self::IndependentWatchdog | Self::WindowWatchdog)
    }

    #[inline]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Unknown => "UNK",
            Self::PowerOn => "POR",
            Self::PinReset => "PIN",
            Self::Brownout => "BOR",
            Self::Software => "SFT",
            Self::CpuReset => "CPU",
            Self::IndependentWatchdog => "IWDG",
            Self::WindowWatchdog => "WWDG",
            Self::LowPower => "LPWR",
        }
    }
}

/// Static timing specification for one instrumented RTIC task or hardware ISR.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtmTaskSpec {
    /// Short human-readable label for RTT logs.
    pub name: &'static str,
    /// Maximum single-invocation response-time budget (`µs`) before counting an overrun.
    pub budget_us: u32,
    /// Allowed execution count range `(min, max)` within one `100 ms` supervisor window.
    /// Event-driven ISRs and background loops set `None`.
    pub expected_100ms_bounds: Option<(u32, u32)>,
    /// Consecutive bad `100 ms` windows before latching a timing fault (`0` = not supervised).
    pub fault_debounce_windows: u8,
    /// Consecutive zero-execution `100 ms` windows before withholding `IWDG` feed (`0` = disabled).
    pub hard_stall_windows: u8,
}

impl RtmTaskSpec {
    /// Convenience constructor for an event-driven ISR or unsupervised background loop.
    pub const fn unsupervised(name: &'static str, budget_us: u32) -> Self {
        Self {
            name,
            budget_us,
            expected_100ms_bounds: None,
            fault_debounce_windows: 0,
            hard_stall_windows: 0,
        }
    }
}

/// Output of one `100 ms` hardware-timer supervisor evaluation step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtmSupervisionDecision {
    /// Bitmask of tasks (`1 << idx`) whose `100 ms` count fell outside bounds.
    pub rate_fault_mask: u8,
    /// Debounced timing fault state.
    pub timing_fault_active: bool,
    /// True when the supervisor approves feeding the independent hardware watchdog (`IWDG`).
    pub feed_iwdg: bool,
    /// True when the ECU must immediately drive its hardware safe-state callback.
    pub force_emergency_safe_state: bool,
}

/// Generic pure `#![no_std]` task-rate and alive-supervision evaluator.
///
/// Designed to run every `100 ms` from a hardware timer interrupt strictly above
/// application control tasks, independent of RTIC async executors.
#[derive(Debug, Clone, Copy)]
pub struct RtmSupervisorEvaluator<const N: usize> {
    specs: [RtmTaskSpec; N],
    warmup_windows: u8,
    bad_streaks: [u8; N],
    stall_streaks: [u8; N],
    clean_streak: u8,
    timing_fault_active: bool,
    total_rate_violations: u32,
    total_timing_fault_trips: u16,
}

impl<const N: usize> RtmSupervisorEvaluator<N> {
    /// Boot grace: ignore the first 5 × 100 ms (`500 ms`) while tasks start up.
    pub const BOOT_WARMUP_WINDOWS: u8 = 5;
    /// Consecutive clean `100 ms` windows required to clear a latched timing fault.
    pub const RECOVERY_CLEAN_WINDOWS: u8 = 5;

    pub const fn new(specs: [RtmTaskSpec; N]) -> Self {
        Self {
            specs,
            warmup_windows: Self::BOOT_WARMUP_WINDOWS,
            bad_streaks: [0; N],
            stall_streaks: [0; N],
            clean_streak: 0,
            timing_fault_active: false,
            total_rate_violations: 0,
            total_timing_fault_trips: 0,
        }
    }

    #[inline]
    pub const fn timing_fault_active(&self) -> bool {
        self.timing_fault_active
    }

    #[inline]
    pub const fn total_rate_violations(&self) -> u32 {
        self.total_rate_violations
    }

    #[inline]
    pub const fn total_timing_fault_trips(&self) -> u16 {
        self.total_timing_fault_trips
    }

    /// Evaluates one `100 ms` window of per-task execution count deltas.
    ///
    /// When `flash_stall_active` is `true` (standstill internal Flash erase/write),
    /// streaks are cleared and a short 2-window post-stall grace period is armed.
    pub fn evaluate_100ms(
        &mut self,
        deltas: &[u32; N],
        flash_stall_active: bool,
    ) -> RtmSupervisionDecision {
        if flash_stall_active {
            self.bad_streaks = [0; N];
            self.stall_streaks = [0; N];
            self.clean_streak = 0;
            if self.warmup_windows < 2 {
                self.warmup_windows = 2;
            }
            return RtmSupervisionDecision {
                rate_fault_mask: 0,
                timing_fault_active: self.timing_fault_active,
                feed_iwdg: true,
                force_emergency_safe_state: false,
            };
        }

        if self.warmup_windows > 0 {
            self.warmup_windows -= 1;
            return RtmSupervisionDecision {
                rate_fault_mask: 0,
                timing_fault_active: self.timing_fault_active,
                feed_iwdg: true,
                force_emergency_safe_state: false,
            };
        }

        let mut rate_fault_mask: u8 = 0;
        let mut any_critical_bad = false;
        let mut trip_fault = false;
        let mut hard_stall = false;

        let mut i = 0;
        while i < N {
            let spec = self.specs[i];
            let d = deltas[i];
            let bad = if let Some((min_cnt, max_cnt)) = spec.expected_100ms_bounds {
                if d < min_cnt || d > max_cnt {
                    if i < 8 {
                        rate_fault_mask |= 1u8 << i;
                    }
                    self.total_rate_violations = self.total_rate_violations.saturating_add(1);
                    true
                } else {
                    false
                }
            } else {
                false
            };

            if spec.fault_debounce_windows > 0 {
                if bad {
                    any_critical_bad = true;
                    self.bad_streaks[i] = self.bad_streaks[i].saturating_add(1);
                    if self.bad_streaks[i] >= spec.fault_debounce_windows {
                        trip_fault = true;
                    }
                } else {
                    self.bad_streaks[i] = 0;
                }
            }

            if spec.hard_stall_windows > 0 {
                if d == 0 {
                    self.stall_streaks[i] = self.stall_streaks[i].saturating_add(1);
                    if self.stall_streaks[i] >= spec.hard_stall_windows {
                        hard_stall = true;
                    }
                } else {
                    self.stall_streaks[i] = 0;
                }
            }

            i += 1;
        }

        if !any_critical_bad {
            self.clean_streak = self.clean_streak.saturating_add(1);
        } else {
            self.clean_streak = 0;
        }

        if !self.timing_fault_active && trip_fault {
            self.timing_fault_active = true;
            self.total_timing_fault_trips = self.total_timing_fault_trips.saturating_add(1);
        } else if self.timing_fault_active && self.clean_streak >= Self::RECOVERY_CLEAN_WINDOWS {
            self.timing_fault_active = false;
        }

        let feed_iwdg = !hard_stall;
        let force_emergency_safe_state = self.timing_fault_active || hard_stall;

        RtmSupervisionDecision {
            rate_fault_mask,
            timing_fault_active: self.timing_fault_active,
            feed_iwdg,
            force_emergency_safe_state,
        }
    }
}
