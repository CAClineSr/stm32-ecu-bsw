//! STM32H723 hardware LIN 2.x driver (`USART3` + 16-byte FIFO + `CS` enable pin)
//! backed by `ecu_core::lin::LinRxParser`.

use ecu_core::lin::{LinDiagnostics, LinFrame, LinRxParser, lin_checksum, lin_protected_id, LIN_BAUD_BPS};
use embedded_hal_02::digital::v2::OutputPin;
use stm32h7xx_hal::{
    gpio::{
        gpiod::{PD8, PD9},
        Alternate, Speed,
    },
    pac::USART3,
    prelude::*,
    rcc::{rec, CoreClocks},
    serial::Serial,
};

/// Hardware LIN 2.x transceiver driver on `USART3` (`PD8` TX / `PD9` RX, AF7) + generic `CS` pin.
pub struct Usart3LinDriver<CS> {
    _serial: Serial<USART3>,
    cs_pin: CS,
    parser: LinRxParser,
}

impl<CS: OutputPin> Usart3LinDriver<CS> {
    /// Initializes `USART3` at 19,200 bps 8N1 in hardware LIN mode with 16-byte FIFO enabled
    /// and drives `cs_pin` HIGH (transceiver normal active).
    pub fn init(
        usart3: USART3,
        tx_pin: PD8<Alternate<7>>,
        rx_pin: PD9<Alternate<7>>,
        mut cs_pin: CS,
        prec: rec::Usart3,
        clocks: &CoreClocks,
    ) -> Self {
        let serial = usart3
            .serial(
                (tx_pin.speed(Speed::High), rx_pin.speed(Speed::High)),
                LIN_BAUD_BPS.bps(),
                prec,
                clocks,
            )
            .expect("USART3 LIN init");

        // SAFETY: `self._serial` uniquely owns `USART3`.
        unsafe {
            let u = &*USART3::ptr();
            u.cr1.modify(|_, w| w.ue().clear_bit());
            u.cr2
                .modify(|_, w| w.stop().stop1().linen().set_bit().lbdl().set_bit());
            u.cr1.modify(|_, w| w.fifoen().set_bit());
            u.icr.write(|w| {
                w.lbdcf()
                    .set_bit()
                    .orecf()
                    .set_bit()
                    .fecf()
                    .set_bit()
                    .ncf()
                    .set_bit()
                    .pecf()
                    .set_bit()
            });
            u.cr1.modify(|_, w| w.ue().set_bit());
        }

        let _ = cs_pin.set_high();

        Self {
            _serial: serial,
            cs_pin,
            parser: LinRxParser::new(),
        }
    }

    /// Enables (`true`) or sleeps (`false`) the external LIN transceiver via `CS`.
    pub fn set_enabled(&mut self, enabled: bool) {
        if enabled {
            let _ = self.cs_pin.set_high();
        } else {
            let _ = self.cs_pin.set_low();
        }
    }

    /// Returns current LIN bus diagnostics.
    #[inline]
    pub const fn diag(&self) -> LinDiagnostics {
        self.parser.diag
    }

    /// Transmits a complete LIN 2.x Master frame (13-bit Break + `0x55` + PID + data + checksum).
    pub fn send_frame(&mut self, id: u8, data: &[u8], enhanced_checksum: bool) {
        let len = data.len().min(8);
        let pid = lin_protected_id(id);
        let csum = lin_checksum(pid, &data[..len], enhanced_checksum);

        // SAFETY: `self._serial` uniquely owns `USART3`.
        unsafe {
            let u = &*USART3::ptr();
            u.rqr.write(|w| w.sbkrq().set_bit());
            while u.isr.read().sbkf().bit_is_set() {}

            let write_tx = |b: u8| {
                while u.isr.read().txe().bit_is_clear() {}
                u.tdr.write(|w| w.tdr().bits(b as u16));
            };
            write_tx(0x55);
            write_tx(pid);
            for &b in &data[..len] {
                write_tx(b);
            }
            write_tx(csum);
        }

        self.parser.record_tx();
    }

    /// Non-blocking poll of `USART3` LIN break detector and 16-byte RX FIFO.
    pub fn poll_rx(&mut self) -> Option<LinFrame> {
        let mut completed: Option<LinFrame> = None;

        // SAFETY: `self._serial` uniquely owns `USART3`.
        unsafe {
            let u = &*USART3::ptr();
            let isr_err = u.isr.read();
            if isr_err.ore().bit_is_set()
                || isr_err.fe().bit_is_set()
                || isr_err.nf().bit_is_set()
            {
                u.icr
                    .write(|w| w.orecf().set_bit().fecf().set_bit().ncf().set_bit());
            }

            if u.isr.read().lbdf().bit_is_set() {
                u.icr.write(|w| w.lbdcf().set_bit());
                if let Some(f) = self.parser.on_break() {
                    completed = Some(f);
                }
            }

            while u.isr.read().rxne().bit_is_set() {
                let b = (u.rdr.read().rdr().bits() & 0xFF) as u8;
                if let Some(f) = self.parser.push_byte(b) {
                    completed = Some(f);
                    break;
                }
            }
        }

        completed
    }
}
