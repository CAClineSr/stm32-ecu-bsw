//! STM32F103C8T6 ("Blue Pill") clock tree configuration (8 MHz HSE -> 72 MHz SYSCLK).

use stm32f1xx_hal::{
    flash, pac,
    prelude::*,
    rcc::Clocks,
};

/// System core clock (Hz).
pub const SYSCLK_HZ: u32 = 72_000_000;
/// APB1 peripheral clock (Hz) feeding `bxCAN` (max 36 MHz on STM32F103).
pub const PCLK1_HZ: u32 = 36_000_000;

/// Configures the STM32F103C8T6 from an 8 MHz HSE crystal:
/// - `SYSCLK = 72 MHz`
/// - `HCLK   = 72 MHz`
/// - `PCLK1  = 36 MHz` (`bxCAN`, `TIM2..TIM4` timer clock = `72 MHz` via 2× APB1 rule)
/// - `PCLK2  = 72 MHz`
/// - `ADC    = 12 MHz`
pub fn init_bluepill_clocks(rcc: pac::RCC, flash_acr: &mut flash::ACR) -> Clocks {
    rcc.constrain()
        .cfgr
        .use_hse(8.MHz())
        .sysclk(SYSCLK_HZ.Hz())
        .hclk(SYSCLK_HZ.Hz())
        .pclk1(PCLK1_HZ.Hz())
        .pclk2(SYSCLK_HZ.Hz())
        .adcclk(12.MHz())
        .freeze(flash_acr)
}
