//! FK723M1-ZGT6 (STM32H723ZGT6) clock tree & power domain (VOS0).

use stm32h7xx_hal::{
    pac,
    prelude::*,
    rcc::{self, rec, Ccdr},
};

/// System core clock (Hz) configured in [`init_fk723_clocks`].
/// Evenly divisible by 1,000 Hz for RTIC SysTick monotonic (`480_000` ticks/ms).
pub const SYSCLK_HZ: u32 = 480_000_000;

/// Dedicated FDCAN & SDMMC1 kernel clock (Hz) on `PLL1Q`.
pub const PLL1Q_HZ: u32 = 40_000_000;

/// Configures PWR (VOS0) and RCC clocks from the FK723M1-ZGT6 25 MHz HSE crystal:
/// - `SYSCLK = 480 MHz`
/// - `HCLK   = 240 MHz`
/// - `PLL1Q  = 40 MHz` (drives FDCAN1/2/3 and SDMMC1)
/// - `ADC` kernel clock = `PER` (64 MHz HSI)
pub fn init_fk723_clocks(pwr: pac::PWR, rcc: pac::RCC, syscfg: &pac::SYSCFG) -> Ccdr {
    let pwrcfg = pwr.constrain().vos0(syscfg).freeze();

    let mut ccdr = rcc
        .constrain()
        .use_hse(25.MHz())
        .sys_ck(SYSCLK_HZ.Hz())
        .hclk(240.MHz())
        .pll1_strategy(rcc::PllConfigStrategy::Iterative)
        .pll1_q_ck(PLL1Q_HZ.Hz())
        .freeze(pwrcfg, syscfg);
    ccdr.peripheral.kernel_adc_clk_mux(rec::AdcClkSel::Per);
    ccdr
}
