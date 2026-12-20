//! Pure-sleep CPU headroom measurement via `PRIMASK + WFI` on Cortex-M.

/// Sleeps the Cortex-M core via `PRIMASK + WFI` so `t1 - t0` measures **pure sleep time**
/// rather than sleep + waking ISR chain duration. Returns elapsed sleep microseconds.
///
/// # Safety
/// Must be called **only** from RTIC `#[idle]` (or a top-level loop holding **zero** locks and
/// **not** nested inside any `cortex_m::interrupt::free` / `critical-section` / RTIC `lock()`),
/// because this function unconditionally re-enables `PRIMASK` after `wfi()`.
#[cfg(target_arch = "arm")]
#[inline]
pub unsafe fn idle_wfi_measure_us(now_us: fn() -> u32) -> u32 {
    cortex_m::interrupt::disable();
    let t0 = now_us();
    cortex_m::asm::wfi();
    let t1 = now_us();
    // SAFETY:
    // 1. Soundness: caller preconditions guarantee no enclosing critical section or lock exists.
    // 2. Necessity: `cortex_m::interrupt::enable()` lets pending IRQs run immediately after WFI.
    // 3. Concurrency: called exclusively in `#[idle]`, which owns zero shared borrows.
    // 4. Fail-safe: immediately allows pending safety ISRs to run.
    cortex_m::interrupt::enable();
    t1.wrapping_sub(t0)
}

#[cfg(not(target_arch = "arm"))]
#[inline]
pub unsafe fn idle_wfi_measure_us(_now_us: fn() -> u32) -> u32 {
    0
}
