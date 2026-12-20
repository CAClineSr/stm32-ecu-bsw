//! ON Semiconductor **NCV7356D1R2G** Single-Wire CAN (GMLAN SW-CAN) transceiver mode control.

use embedded_hal_02::digital::v2::OutputPin;

/// NCV7356D1R2G operating mode controlled via `MODE0`/`MODE1`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ncv7356Mode {
    /// `M0 = 0, M1 = 0`: Low-power sleep mode (~60 µA, bus wake-up capable).
    Sleep,
    /// `M0 = 1, M1 = 0`: High-speed diagnostic mode (83.333 kbps).
    HighSpeed,
    /// `M0 = 0, M1 = 1`: High-Voltage Wake-Up (HVWU) transmission mode.
    HighVoltageWakeUp,
    /// `M0 = 1, M1 = 1`: Normal 33.333 kbps GMLAN SW-CAN operation.
    Normal,
}

/// Owns the `MODE0` and `MODE1` GPIO output pins connected to an NCV7356D1R2G transceiver.
pub struct Ncv7356ModePins<M0, M1> {
    m0: M0,
    m1: M1,
    mode: Ncv7356Mode,
}

impl<M0: OutputPin, M1: OutputPin> Ncv7356ModePins<M0, M1> {
    /// Constructs the mode controller and immediately applies `initial_mode`.
    pub fn new(m0: M0, m1: M1, initial_mode: Ncv7356Mode) -> Self {
        let mut s = Self {
            m0,
            m1,
            mode: initial_mode,
        };
        s.set_mode(initial_mode);
        s
    }

    /// Switches the NCV7356 `MODE0`/`MODE1` pins to `mode`.
    pub fn set_mode(&mut self, mode: Ncv7356Mode) {
        match mode {
            Ncv7356Mode::Sleep => {
                let _ = self.m0.set_low();
                let _ = self.m1.set_low();
            }
            Ncv7356Mode::HighSpeed => {
                let _ = self.m0.set_high();
                let _ = self.m1.set_low();
            }
            Ncv7356Mode::HighVoltageWakeUp => {
                let _ = self.m0.set_low();
                let _ = self.m1.set_high();
            }
            Ncv7356Mode::Normal => {
                let _ = self.m0.set_high();
                let _ = self.m1.set_high();
            }
        }
        self.mode = mode;
    }

    #[inline]
    pub const fn mode(&self) -> Ncv7356Mode {
        self.mode
    }
}
