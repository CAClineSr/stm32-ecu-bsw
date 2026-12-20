//! Pipelined non-blocking Texas Instruments **ADS1115** 16-bit I²C ADC driver
//! alternating AIN0 and AIN1 at 860 SPS (PGA ±4.096 V, 125 µV/LSB).

use embedded_hal_02::blocking::i2c::{Write, WriteRead};

/// Default 7-bit I²C address of ADS1115 (`ADDR` pin tied to GND).
pub const ADS1115_DEFAULT_ADDR: u8 = 0x48;

const REG_CONVERSION: u8 = 0x00;
const REG_CONFIG: u8 = 0x01;

/// ADS1115 I²C error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ads1115Error {
    I2c,
}

/// Latest raw signed 16-bit conversion pair from AIN0 and AIN1.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Ads1115DualRaw {
    pub ch0_raw: i16,
    pub ch1_raw: i16,
}

/// Converts a raw ADS1115 reading (PGA ±4.096 V = 125 µV/LSB) into millivolts scaled by
/// an external resistive divider ratio `divider_num / divider_den` (pure integer math,
/// soft-float-free for Cortex-M3).
///
/// Example for a 2:1 divider (`10 kΩ / 10 kΩ`): `raw_to_mv_pga4096(raw, 2, 1)`.
#[inline]
pub const fn raw_to_mv_pga4096(raw: i16, divider_num: u32, divider_den: u32) -> u16 {
    if raw <= 0 || divider_den == 0 {
        return 0;
    }
    let uv = (raw as u64) * 125 * (divider_num as u64) / (divider_den as u64);
    let mv = uv / 1000;
    if mv > u16::MAX as u64 {
        u16::MAX
    } else {
        mv as u16
    }
}

/// Non-blocking pipelined dual-channel (`AIN0` / `AIN1`) ADS1115 driver.
pub struct Ads1115DualAdc<I2C> {
    i2c: I2C,
    addr: u8,
    active_channel: u8,
    last_raw: Ads1115DualRaw,
}

impl<I2C, E> Ads1115DualAdc<I2C>
where
    I2C: Write<Error = E> + WriteRead<Error = E>,
{
    pub fn new(i2c: I2C, addr: u8, initial: Ads1115DualRaw) -> Self {
        Self {
            i2c,
            addr,
            active_channel: 0,
            last_raw: initial,
        }
    }

    /// Starts the initial single-shot conversion on `AIN0` at 860 SPS, PGA ±4.096 V.
    pub fn init(&mut self) -> Result<(), Ads1115Error> {
        self.active_channel = 0;
        self.start_conversion(0)
    }

    /// Non-blocking poll: reads the completed conversion (if ready) and immediately kicks
    /// off the next single-shot conversion on the opposite channel.
    pub fn poll_pair_pipelined(&mut self) -> Result<Ads1115DualRaw, Ads1115Error> {
        let mut cfg_buf = [0u8; 2];
        self.i2c
            .write_read(self.addr, &[REG_CONFIG], &mut cfg_buf)
            .map_err(|_| Ads1115Error::I2c)?;
        let cfg = u16::from_be_bytes(cfg_buf);

        // Bit 15 (OS) == 1 indicates conversion is complete.
        if (cfg & 0x8000) != 0 {
            let mut conv_buf = [0u8; 2];
            self.i2c
                .write_read(self.addr, &[REG_CONVERSION], &mut conv_buf)
                .map_err(|_| Ads1115Error::I2c)?;
            let raw = i16::from_be_bytes(conv_buf).max(0);

            if self.active_channel == 0 {
                self.last_raw.ch0_raw = raw;
                self.active_channel = 1;
            } else {
                self.last_raw.ch1_raw = raw;
                self.active_channel = 0;
            }
            self.start_conversion(self.active_channel)?;
        }

        Ok(self.last_raw)
    }

    fn start_conversion(&mut self, channel: u8) -> Result<(), Ads1115Error> {
        let mux: u16 = match channel {
            0 => 0b100 << 12, // AIN0 vs GND
            _ => 0b101 << 12, // AIN1 vs GND
        };
        // OS=1 (start), PGA=001 (±4.096V), MODE=1 (single-shot), DR=111 (860 SPS), COMP_QUE=11 (off)
        let config: u16 = 0x8000 | mux | (0b001 << 9) | (1 << 8) | (0b111 << 5) | 0b11;
        let bytes = config.to_be_bytes();
        self.i2c
            .write(self.addr, &[REG_CONFIG, bytes[0], bytes[1]])
            .map_err(|_| Ads1115Error::I2c)
    }
}
