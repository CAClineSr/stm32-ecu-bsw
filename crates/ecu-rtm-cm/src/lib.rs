//! `ecu-rtm-cm` — Cortex-M3/M4/M7 real-time metrics, stack watermarking, pure-sleep
//! headroom measurement, anti-catch-up-storm deadlines, and SWD Working-RAM calibration helpers.

#![no_std]

pub mod cal_ram;
pub mod idle;
pub mod metrics;
pub mod stack;
pub mod ticker;

pub use idle::idle_wfi_measure_us;
pub use metrics::{CalFlashStallGuard, RtmLiveSnapshot, RtmRegistry, RtmTaskGuard};
pub use stack::{paint_stack_at_init, scan_stack_used_bytes, STACK_PAINT_WORD};
pub use ticker::{DeadlineAction, PeriodicDeadline};

#[cfg(test)]
mod tests {
    use super::*;
    use core::sync::atomic::{AtomicU32, Ordering};
    use ecu_core::rtm::{RtmSupervisorEvaluator, RtmTaskSpec};

    static FAKE_US: AtomicU32 = AtomicU32::new(0);
    fn fake_now_us() -> u32 {
        FAKE_US.load(Ordering::Relaxed)
    }

    #[test]
    fn periodic_deadline_sleeps_and_resyncs_on_overrun() {
        let mut dl = PeriodicDeadline::new(10, 100);
        assert_eq!(dl.advance(103), DeadlineAction::SleepUntil(110));
        assert_eq!(dl.advance(112), DeadlineAction::SleepUntil(120));
        // Overran past 130 and 140 -> now at 145: missed 2 ticks (130, 140).
        assert_eq!(dl.advance(145), DeadlineAction::Overrun { missed: 2 });
        assert_eq!(dl.next_tick(), 145);
        assert_eq!(dl.advance(148), DeadlineAction::SleepUntil(155));
    }

    #[test]
    fn registry_records_exec_time_overruns_and_cpu_load() {
        const SPECS: [RtmTaskSpec; 2] = [
            RtmTaskSpec {
                name: "t0",
                budget_us: 500,
                expected_100ms_bounds: Some((1, 200)),
                fault_debounce_windows: 2,
                hard_stall_windows: 3,
            },
            RtmTaskSpec::unsupervised("t1", 5_000),
        ];
        let reg = RtmRegistry::new(SPECS);
        FAKE_US.store(1_000, Ordering::Relaxed);
        {
            let _g = reg.enter_task(0, fake_now_us);
            FAKE_US.store(1_700, Ordering::Relaxed); // 700 us > 500 us budget -> overrun
        }
        reg.record_idle_us(75_000);
        let mut eval = RtmSupervisorEvaluator::new(SPECS);
        let mut prev = [0u32; 2];
        let mut last_win = 0u32;
        let _ = reg.step_supervisor_100ms(100_000, &mut eval, &mut prev, &mut last_win);

        let snap = reg.read_live_snapshot();
        assert_eq!(snap.task_max_exec_us[0], 700);
        assert_eq!(snap.task_overruns[0], 1);
        assert_eq!(snap.task_rate_hz[0], 10);
        assert_eq!(snap.cpu_load_pct_x10, 250); // 25.0% busy
    }

    #[test]
    fn rtm_live_snapshot_layout_matches_generic_decoder_formula() {
        fn check<const N: usize>() {
            let expected = ((8 + 2 * N + 3) & !3) + 24 * N + 20;
            assert_eq!(
                core::mem::size_of::<RtmLiveSnapshot<N>>(),
                expected,
                "size mismatch for N={N}"
            );
        }
        check::<1>();
        check::<2>();
        check::<3>();
        check::<4>();
        check::<6>();
    }
}
