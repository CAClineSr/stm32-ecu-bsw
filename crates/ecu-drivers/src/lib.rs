//! `ecu-drivers` — MCU-agnostic `embedded-hal 0.2` external automotive IC drivers.

#![no_std]

pub mod ads1115;
pub mod mcp4728;
pub mod ncv7356;
pub mod w25qxx;

pub use ads1115::{raw_to_mv_pga4096, Ads1115DualAdc, Ads1115DualRaw, Ads1115Error, ADS1115_DEFAULT_ADDR};
pub use mcp4728::{mv_to_dac12, Mcp4728Dac, Mcp4728Error, MCP4728_DEFAULT_ADDR};
pub use ncv7356::{Ncv7356Mode, Ncv7356ModePins};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ads1115_and_mcp4728_integer_scaling() {
        // 2:1 divider at 950 mV -> 475 mV at pin -> 475 / 0.125 = 3800 raw counts.
        assert_eq!(raw_to_mv_pga4096(3800, 2, 1), 950);
        assert_eq!(raw_to_mv_pga4096(-10, 2, 1), 0);
        assert_eq!(mv_to_dac12(0, 5_000), 0);
        assert_eq!(mv_to_dac12(2_500, 5_000), 2048);
        assert_eq!(mv_to_dac12(5_000, 5_000), 4095);
        assert_eq!(mv_to_dac12(6_000, 5_000), 4095);
    }
}
