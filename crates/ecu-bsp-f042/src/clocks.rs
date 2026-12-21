//! STM32F042 clock tree configuration (48 MHz SYSCLK / 48 MHz PCLK).

use stm32f0::stm32f0x2 as pac;

/// System core clock (Hz).
pub const SYSCLK_HZ: u32 = 48_000_000;
/// APB peripheral clock (Hz) feeding `bxCAN`, `TIM2`, and `TIM14`.
pub const PCLK_HZ: u32 = 48_000_000;

/// Configures STM32F042 to 48 MHz using the internal crystal-less `HSI48` oscillator
/// with 1 Flash wait state and prefetch enabled (RM0091 Section 3.5.1 / 6.2).
pub fn init_f042_hsi48_clocks(rcc: &mut pac::RCC, flash: &mut pac::FLASH) {
    // Enable Flash prefetch + 1 wait state for 24 MHz < SYSCLK <= 48 MHz.
    flash
        .acr
        .modify(|_, w| w.prftbe().enabled().latency().ws1());

    // Enable HSI48 and wait until ready.
    rcc.cr2.modify(|_, w| w.hsi48on().on());
    while rcc.cr2.read().hsi48rdy().is_not_ready() {}

    // HCLK = SYSCLK / 1, PCLK = HCLK / 1, SW = HSI48 (0b11).
    rcc.cfgr
        .modify(|_, w| w.hpre().div1().ppre().div1().sw().hsi48());
    while !rcc.cfgr.read().sws().is_hsi48() {}
}

/// Configures STM32F042 to 48 MHz from an 8 MHz external HSE crystal (`HSE * 6 = 48 MHz`).
pub fn init_f042_hse_8mhz_clocks(rcc: &mut pac::RCC, flash: &mut pac::FLASH) {
    flash
        .acr
        .modify(|_, w| w.prftbe().enabled().latency().ws1());

    rcc.cr.modify(|_, w| w.hseon().on());
    while rcc.cr.read().hserdy().is_not_ready() {}

    // Disable PLL before reconfiguring.
    rcc.cr.modify(|_, w| w.pllon().off());
    while rcc.cr.read().pllrdy().is_ready() {}

    rcc.cfgr.modify(|_, w| {
        w.pllsrc()
            .hse_div_prediv()
            .pllmul()
            .mul6()
            .hpre()
            .div1()
            .ppre()
            .div1()
    });
    rcc.cfgr2.modify(|_, w| w.prediv().div1());

    rcc.cr.modify(|_, w| w.pllon().on());
    while rcc.cr.read().pllrdy().is_not_ready() {}

    rcc.cfgr.modify(|_, w| w.sw().pll());
    while !rcc.cfgr.read().sws().is_pll() {}
}
