//! Hardware-independent CAN bus health diagnostics.

/// Bus-level error and recovery diagnostics for a single CAN/FDCAN controller.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CanChannelHealth {
    pub tx_err_cnt: u8,
    pub rx_err_cnt: u8,
    pub error_passive: bool,
    pub bus_off_recoveries: u32,
}
