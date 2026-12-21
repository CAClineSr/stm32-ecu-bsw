//! `ecu-core` — Pure `#![no_std]`, zero-HAL automotive Basic Software primitives.
//!
//! Works identically on host `x86_64`, Cortex-M7 (`STM32H723`), and Cortex-M3 (`STM32F103`).

#![no_std]

pub mod cal;
pub mod can;
pub mod crc;
pub mod lin;
pub mod lz4;
pub mod nvm;
pub mod rtm;
pub mod tooner;
#[cfg(feature = "wire")]
pub mod wire;
pub mod xcp;

pub use cal::{CalError, CalibrationImage};
pub use can::CanChannelHealth;
pub use crc::{crc16_ccitt, crc32_ieee, crc32_ieee_slice};
pub use lin::{lin_checksum, lin_protected_id, LinDiagnostics, LinFrame, LinRxParser, LIN_BAUD_BPS};
pub use lz4::{compress_block, decompress_block, Lz4Error};
pub use nvm::{NorRingTracker, NvmRecordError, NvmWritePlan, NOR_SECTOR_4K, STM32F1_PAGE_1K};
pub use rtm::{RtmResetReason, RtmSupervisionDecision, RtmSupervisorEvaluator, RtmTaskSpec};
#[cfg(feature = "wire")]
pub use wire::{decode_frame_capped, encode_frame_capped, CobsStreamDecoder, WireError};
pub use xcp::{
    XcpCalibrationSlave, XcpResponse, PAGE_REFERENCE_FLASH, PAGE_WORKING_RAM, XCP_DEFAULT_RX_ID,
    XCP_DEFAULT_TX_ID,
};

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct TestCal {
        magic: u32,
        gain: u32,
        crc32: u32,
    }

    impl TestCal {
        fn new(gain: u32) -> Self {
            let mut c = Self {
                magic: 0x5445_5354,
                gain,
                crc32: 0,
            };
            c.refresh_crc();
            c
        }
    }

    impl CalibrationImage<12> for TestCal {
        fn to_bytes(&self) -> [u8; 12] {
            let mut b = [0u8; 12];
            b[0..4].copy_from_slice(&self.magic.to_le_bytes());
            b[4..8].copy_from_slice(&self.gain.to_le_bytes());
            b[8..12].copy_from_slice(&self.crc32.to_le_bytes());
            b
        }

        fn from_bytes(bytes: &[u8]) -> Result<Self, CalError> {
            if bytes.len() < 12 {
                return Err(CalError::InvalidLength);
            }
            let magic = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
            if magic != 0x5445_5354 {
                return Err(CalError::InvalidMagic(magic));
            }
            let gain = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
            let crc32 = u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]);
            let actual = crc32_ieee(&bytes[..8]);
            if crc32 != actual {
                return Err(CalError::CrcMismatch {
                    expected: crc32,
                    actual,
                });
            }
            let cal = Self { magic, gain, crc32 };
            cal.validate_bounds()?;
            Ok(cal)
        }

        fn validate_bounds(&self) -> Result<(), CalError> {
            if self.gain <= 1000 {
                Ok(())
            } else {
                Err(CalError::OutOfRange)
            }
        }

        fn refresh_crc(&mut self) {
            let b = self.to_bytes();
            self.crc32 = crc32_ieee(&b[..8]);
        }
    }

    #[test]
    fn crc_known_vectors() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc16_ccitt(b"123456789"), 0x29B1);
    }

    #[test]
    fn nor_ring_tracker_w25q64_and_f103_geometries() {
        // W25Q64 4 KiB sector, 16 sectors, 64 B records -> 64 slots/sector, 1024 total.
        let mut h7 = NorRingTracker::<NOR_SECTOR_4K, 16, 64>::new(0x0000_0000);
        assert_eq!(NorRingTracker::<NOR_SECTOR_4K, 16, 64>::SLOTS_PER_SECTOR, 64);
        assert_eq!(NorRingTracker::<NOR_SECTOR_4K, 16, 64>::TOTAL_SLOTS, 1024);
        let p0 = h7.plan_next_write();
        assert_eq!(p0.erase_sector_addr, Some(0));
        h7.commit_write(&p0);
        for _ in 1..64 {
            let p = h7.plan_next_write();
            assert_eq!(p.erase_sector_addr, None);
            h7.commit_write(&p);
        }
        let p64 = h7.plan_next_write();
        assert_eq!(p64.erase_sector_addr, Some(4096));

        // STM32F103 1 KiB page, 4 pages, 32 B records -> 32 slots/page, 128 total.
        let mut f1 = NorRingTracker::<STM32F1_PAGE_1K, 4, 32>::new(0x0800_F000);
        assert_eq!(NorRingTracker::<STM32F1_PAGE_1K, 4, 32>::TOTAL_SLOTS, 128);
        let q0 = f1.plan_next_write();
        assert_eq!(q0.write_addr, 0x0800_F000);
        assert_eq!(q0.erase_sector_addr, Some(0x0800_F000));
        f1.observe_boot_slot(127, 50);
        let wrap = f1.plan_next_write();
        assert_eq!(wrap.slot_index, 0);
        assert_eq!(wrap.next_seq, 51);
        assert_eq!(wrap.erase_sector_addr, Some(0x0800_F000));

        // Non-dividing record size (608 B in 4 KiB sector -> 6 slots/sector, never straddles).
        let odd = NorRingTracker::<NOR_SECTOR_4K, 32, 608>::new(0x0001_0000);
        assert_eq!(NorRingTracker::<NOR_SECTOR_4K, 32, 608>::SLOTS_PER_SECTOR, 6);
        assert_eq!(odd.slot_addr(5), 0x0001_0000 + 5 * 608);
        assert_eq!(odd.slot_addr(6), 0x0001_0000 + 4096);
    }

    #[test]
    fn generic_xcp_slave_download_bounds_and_copy() {
        let base = 0x0800_FC00u32;
        let mut slave = XcpCalibrationSlave::new(TestCal::new(100), base);
        let (res, _) = slave.handle_cro(&[0xFF, 0x00]); // CONNECT
        assert_eq!(res.unwrap().data[0], 0xFF);

        // SET_MTA -> gain field (+4)
        let addr = (base + 4).to_le_bytes();
        slave.handle_cro(&[0xF6, 0, 0, 0, addr[0], addr[1], addr[2], addr[3]]);
        // DOWNLOAD gain = 250
        let v = 250u32.to_le_bytes();
        let (res, updated) = slave.handle_cro(&[0xF0, 4, v[0], v[1], v[2], v[3], 0, 0]);
        assert_eq!(res.unwrap().data[0], 0xFF);
        assert!(updated);
        assert_eq!(slave.active_calibration().gain, 250);

        // Out-of-range gain = 5000 leaves active_cal untouched at 250.
        slave.handle_cro(&[0xF6, 0, 0, 0, addr[0], addr[1], addr[2], addr[3]]);
        let bad = 5000u32.to_le_bytes();
        let (_, updated_bad) = slave.handle_cro(&[0xF0, 4, bad[0], bad[1], bad[2], bad[3], 0, 0]);
        assert!(!updated_bad);
        assert_eq!(slave.active_calibration().gain, 250);

        // COPY_CAL_PAGE Reference -> Working restores 100.
        let (_, restored) = slave.handle_cro(&[0xE9, 0, PAGE_REFERENCE_FLASH, 0, PAGE_WORKING_RAM]);
        assert!(restored);
        assert_eq!(slave.active_calibration().gain, 100);
    }

    #[test]
    fn generic_rtm_supervisor_lifecycle() {
        const SPECS: [RtmTaskSpec; 2] = [
            RtmTaskSpec {
                name: "fast",
                budget_us: 800,
                expected_100ms_bounds: Some((85, 115)),
                fault_debounce_windows: 2,
                hard_stall_windows: 3,
            },
            RtmTaskSpec::unsupervised("bg", 50_000),
        ];
        let mut eval = RtmSupervisorEvaluator::new(SPECS);
        let stalled = [0, 1];
        let ok = [100, 1];

        for _ in 0..RtmSupervisorEvaluator::<2>::BOOT_WARMUP_WINDOWS {
            assert!(eval.evaluate_100ms(&stalled, false).feed_iwdg);
        }
        let d1 = eval.evaluate_100ms(&stalled, false);
        assert_eq!(d1.rate_fault_mask, 0b01);
        assert!(!d1.timing_fault_active);

        let d2 = eval.evaluate_100ms(&stalled, false);
        assert!(d2.timing_fault_active);
        assert!(d2.force_emergency_safe_state);
        assert!(d2.feed_iwdg);

        let d3 = eval.evaluate_100ms(&stalled, false);
        assert!(!d3.feed_iwdg);

        for _ in 0..4 {
            assert!(eval.evaluate_100ms(&ok, false).timing_fault_active);
        }
        assert!(!eval.evaluate_100ms(&ok, false).timing_fault_active);
    }

    #[test]
    fn lin_parser_decodes_valid_enhanced_frame() {
        let mut parser = LinRxParser::new();
        let pid = lin_protected_id(0x2A);
        let payload = [0xCA, 0xFE, 0x20, 0x26];
        let csum = lin_checksum(pid, &payload, true);

        assert!(parser.on_break().is_none());
        assert!(parser.push_byte(0x00).is_none());
        assert!(parser.push_byte(0x55).is_none());
        assert!(parser.push_byte(pid).is_none());
        for &b in &payload {
            assert!(parser.push_byte(b).is_none());
        }
        let frame = parser.push_byte(csum).expect("complete LIN frame");
        assert_eq!(frame.id, 0x2A);
        assert_eq!(frame.len, 4);
        assert_eq!(&frame.data[..4], &payload);
        assert!(frame.checksum_ok);
    }

    #[test]
    fn lz4_block_roundtrips_repetitive_data() {
        let src = [0x11u8; 128];
        let mut comp = [0u8; 64];
        let n = compress_block(&src, &mut comp).expect("should compress");
        assert!(n < src.len());
        let mut out = [0u8; 128];
        let d = decompress_block(&comp[..n], &mut out).expect("should decompress");
        assert_eq!(d, src.len());
        assert_eq!(&out[..d], &src[..]);
    }

    #[cfg(feature = "wire")]
    #[test]
    fn wire_cobs_crc_roundtrip() {
        #[derive(Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
        struct Msg {
            seq: u16,
            val: i32,
        }
        let msg = Msg { seq: 7, val: -42 };
        let mut buf = [0u8; 32];
        let wire = encode_frame_capped::<_, 24>(&msg, &mut buf).unwrap();
        assert_eq!(decode_frame_capped::<Msg, 24>(wire).unwrap(), msg);

        let mut dec = CobsStreamDecoder::<32, 24>::new();
        let mut got = None;
        for &b in wire {
            if let Some(m) = dec.push_byte::<Msg>(b).unwrap() {
                got = Some(m);
            }
        }
        assert_eq!(got, Some(msg));
    }
}
