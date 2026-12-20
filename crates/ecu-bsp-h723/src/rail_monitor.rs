//! STM32H723 internal analog rail (`VDDA` via `VREFINT`), die temperature, and `PWR` PVD monitor.

use embedded_hal_02::blocking::delay::DelayUs;
use stm32h7xx_hal::{
    adc, pac,
    prelude::*,
    rcc::{rec, CoreClocks},
    signature::{TS_CAL_110, TS_CAL_30, VDDA_CALIB, VREFIN_CAL},
};

use crate::clocks::SYSCLK_HZ;

/// Cycle-accurate microsecond delay that does not consume `SYST` (owned by RTIC `Mono`).
struct CycleDelayUs;

impl DelayUs<u8> for CycleDelayUs {
    #[inline]
    fn delay_us(&mut self, us: u8) {
        cortex_m::asm::delay((us as u32) * (SYSCLK_HZ / 1_000_000));
    }
}

/// Snapshot of STM32H723 internal analog rail (`VDDA` via `VREFINT`), die temperature,
/// and hardware `PWR` PVD (2.85 V) status.
#[derive(Debug, Clone, Copy, Default)]
pub struct InternalRailSample {
    pub vdda_mv: u16,
    pub mcu_temp_c: f32,
    pub vref_raw: u16,
    pub vref_cal: u16,
    pub pvd_low: bool,
}

/// Internal `ADC3` (`VREFINT` + `Temperature`) and `PWR` PVD (2.85 V) monitor for the 3.3 V rail.
pub struct InternalRailMonitor {
    adc3: adc::Adc<pac::ADC3, adc::Enabled>,
    vref: adc::Vrefint,
    temp: adc::Temperature,
    vref_cal: u16,
    ts_cal30: u16,
    ts_cal110: u16,
}

impl InternalRailMonitor {
    /// Initializes `ADC3` on the active 64 MHz `PER` clock (`AdcClkSel::Per`), enables
    /// internal `VREFINT` and `VSENSE` channels, and arms hardware `PWR` PVD at 2.85 V.
    pub fn init(adc3: pac::ADC3, adc3_prec: rec::Adc3, clocks: &CoreClocks) -> Self {
        let mut adc3 = adc::Adc::adc3(adc3, 4.MHz(), &mut CycleDelayUs, adc3_prec, clocks);
        adc3.set_sample_time(adc::AdcSampleTime::T_810);

        let mut vref = adc::Vrefint::new();
        let mut temp = adc::Temperature::new();
        vref.enable(&adc3);
        temp.enable(&adc3);
        CycleDelayUs.delay_us(30u8);
        let adc3 = adc3.enable();

        // Arm hardware PWR PVD at 2.85 V threshold (PLS = 0b110, PVDE = 1).
        unsafe {
            (*pac::PWR::ptr())
                .cr1
                .modify(|_, w| w.pls().bits(0b110).pvde().set_bit());
        }

        Self {
            adc3,
            vref,
            temp,
            vref_cal: VREFIN_CAL::read(),
            ts_cal30: TS_CAL_30::read(),
            ts_cal110: TS_CAL_110::read(),
        }
    }

    /// Samples internal `VREFINT`, die temperature, and `PWR_CSR1.PVDO` status.
    pub fn sample(&mut self) -> InternalRailSample {
        let vref_raw: u32 = self.adc3.read(&mut self.vref).unwrap_or(0);
        let temp_raw: u32 = self.adc3.read(&mut self.temp).unwrap_or(0);

        let vref_eff = if self.vref_cal > 4095 && vref_raw <= 4095 {
            vref_raw << 4
        } else {
            vref_raw
        };
        let vdda_mv = if vref_eff > 0 && self.vref_cal > 0 {
            ((VDDA_CALIB as u64 * self.vref_cal as u64) / vref_eff as u64).min(6000) as u16
        } else {
            0
        };

        let temp_eff = if self.ts_cal110 > 4095 && temp_raw <= 4095 {
            (temp_raw << 4) as f32
        } else {
            temp_raw as f32
        };
        let vdda_scale = if vdda_mv > 0 {
            vdda_mv as f32 / 3300.0
        } else {
            1.0
        };
        let temp_at_3v3 = temp_eff * vdda_scale;
        let mcu_temp_c = if self.ts_cal110 > self.ts_cal30 {
            30.0
                + (temp_at_3v3 - self.ts_cal30 as f32)
                    * (80.0 / (self.ts_cal110 - self.ts_cal30) as f32)
        } else {
            0.0
        };

        let pvd_low = unsafe { (*pac::PWR::ptr()).csr1.read().pvdo().bit_is_set() };

        InternalRailSample {
            vdda_mv,
            mcu_temp_c,
            vref_raw: vref_raw as u16,
            vref_cal: self.vref_cal,
            pvd_low,
        }
    }
}
