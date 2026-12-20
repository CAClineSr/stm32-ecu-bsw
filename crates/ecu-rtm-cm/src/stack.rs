//! MSP stack sentinel painting and high-water-mark scanning for Cortex-M targets.

/// Sentinel pattern painted onto unused MSP stack RAM at boot.
pub const STACK_PAINT_WORD: u32 = 0xA5A5_A5A5;
/// Guard margin below current `SP` during boot stack paint so active frames stay untouched.
pub const STACK_INIT_GUARD_BYTES: usize = 256;

/// Paints unused MSP stack RAM (`_stack_end .. (SP - 256)`) with [`STACK_PAINT_WORD`].
///
/// Returns `(total_bytes, init_used_bytes)`. On non-ARM host builds returns `(0, 0)`.
///
/// # Safety
/// Must be called once during early boot (`#[init]`) before spawning tasks or enabling IRQs.
#[cfg(target_arch = "arm")]
pub fn paint_stack_at_init() -> (u32, u32) {
    extern "C" {
        static mut _stack_end: u32;
        static _stack_start: u32;
    }
    let start_addr = core::ptr::addr_of!(_stack_end) as usize;
    let top_addr = core::ptr::addr_of!(_stack_start) as usize;
    if top_addr <= start_addr {
        return (0, 0);
    }
    let total_bytes = (top_addr - start_addr) as u32;

    let sp = cortex_m::register::msp::read() as usize;
    let paint_end = sp.saturating_sub(STACK_INIT_GUARD_BYTES) & !3;
    let paint_start = (start_addr + 3) & !3;

    if paint_end > paint_start {
        let mut addr = paint_start;
        while addr < paint_end {
            // SAFETY:
            // 1. Soundness: `[_stack_end, SP - 256)` is unused downward-growing MSP RAM, 4-byte aligned.
            // 2. Necessity: `cortex-m-rt` linker stack symbols have no safe slice constructor.
            // 3. Concurrency: called once in `#[init]` before tasks/IRQs are spawned.
            // 4. Fail-safe: only touches unused RAM guarded by a 256-byte margin below SP.
            unsafe {
                core::ptr::write_volatile(addr as *mut u32, STACK_PAINT_WORD);
            }
            addr += 4;
        }
    }

    let init_used = top_addr.saturating_sub(sp) as u32;
    (total_bytes, init_used)
}

#[cfg(not(target_arch = "arm"))]
pub fn paint_stack_at_init() -> (u32, u32) {
    (0, 0)
}

/// Scans the painted MSP stack region from `_stack_end` upward to locate the lowest
/// modified word, returning peak stack consumption in bytes.
#[cfg(target_arch = "arm")]
pub fn scan_stack_used_bytes() -> u32 {
    extern "C" {
        static _stack_end: u32;
        static _stack_start: u32;
    }
    let start_addr = (core::ptr::addr_of!(_stack_end) as usize + 3) & !3;
    let top_addr = core::ptr::addr_of!(_stack_start) as usize;
    if top_addr <= start_addr {
        return 0;
    }

    let mut addr = start_addr;
    while addr < top_addr {
        // SAFETY:
        // 1. Soundness: reads strictly within `[_stack_end, _stack_start)`, 4-byte aligned.
        // 2. Necessity: inspecting untouched stack sentinel words requires raw pointer reads.
        // 3. Concurrency: read-only scan; preemption only moves watermark strictly downward.
        // 4. Fail-safe: read-only diagnostic with no side effects.
        let word = unsafe { core::ptr::read_volatile(addr as *const u32) };
        if word != STACK_PAINT_WORD {
            break;
        }
        addr += 4;
    }

    top_addr.saturating_sub(addr) as u32
}

#[cfg(not(target_arch = "arm"))]
pub fn scan_stack_used_bytes() -> u32 {
    0
}
