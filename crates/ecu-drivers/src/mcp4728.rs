//! Microchip **MCP4728** 12-bit quad I²C DAC driver with synchronous `LDAC_N` latching.

use embedded_hal_02::{blocking::i2c::Write, digital::v2::OutputPin};

/// Default 7-bit factory I²C address of MCP4728.
pub const MCP4728_DEFAULT_ADDR: u8 = 0x60;

/// MCP4728 I²C error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mcp4728Error {
    I2c,
}

/// Converts target millivolts (`0..=vdd_mv`) into a clamped 12-bit DAC code (`0..=4095`).
#[inline]
pub const fn mv_to_dac12(mv: u16, vdd_mv: u32) -> u16 {
    if vdd_mv == 0 {
        return 0;
    }
    let m = mv as u32;
    let clamped = if m > vdd_mv { vdd_mv } else { m };
    ((clamped * 4095 + (vdd_mv / 2)) / vdd_mv) as u16
}

/// MCP4728 dual-channel synchronous writer (`Channel A` + `Channel B`, `VREF = VDD`, 1× gain).
pub struct Mcp4728Dac<I2C, LDAC> {
    i2c: I2C,
    addr: u8,
    ldac_n: LDAC,
}

impl<I2C, E, LDAC> Mcp4728Dac<I2C, LDAC>
where
    I2C: Write<Error = E>,
    LDAC: OutputPin,
{
    pub fn new(i2c: I2C, addr: u8, mut ldac_n: LDAC) -> Self {
        let _ = ldac_n.set_low();
        Self { i2c, addr, ldac_n }
    }

    /// Writes `ch_a_mv` and `ch_b_mv` (referenced to `vdd_mv`, e.g. `5_000`) and latches
    /// both outputs simultaneously using `LDAC_N`.
    pub fn write_channels_ab_mv(
        &mut self,
        vdd_mv: u32,
        ch_a_mv: u16,
        ch_b_mv: u16,
    ) -> Result<(), Mcp4728Error> {
        let code_a = mv_to_dac12(ch_a_mv, vdd_mv);
        let code_b = mv_to_dac12(ch_b_mv, vdd_mv);

        // Multi-Write: 0x40 = Channel A, 0x42 = Channel B, VREF=0 (VDD), PD=00, GX=0 (1x).
        let cmd_a: [u8; 3] = [0x40, ((code_a >> 8) & 0x0F) as u8, (code_a & 0xFF) as u8];
        let cmd_b: [u8; 3] = [0x42, ((code_b >> 8) & 0x0F) as u8, (code_b & 0xFF) as u8];

        let _ = self.ldac_n.set_high();
        if self.i2c.write(self.addr, &cmd_a).is_err() || self.i2c.write(self.addr, &cmd_b).is_err()
        {
            return Err(Mcp4728Error::I2c);
        }
        let _ = self.ldac_n.set_low();
        Ok(())
    }
}
