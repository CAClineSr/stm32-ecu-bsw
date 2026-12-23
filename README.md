# `stm32-ecu-bsw`

Reusable, layered automotive Basic Software (BSW) workspace for STM32 bare-metal ECUs across **Cortex-M7 (`STM32H723ZGT6`)**, **Cortex-M3 (`STM32F103C8T6`)**, and **Cortex-M0 (`STM32F042`)**.

## Crate Layering

```text
ecu-core       (pure #![no_std], zero HAL — x86_64, Cortex-M3/M4/M7)
  ├── crc      IEEE CRC-32 & CRC-16/CCITT-FALSE
  ├── can      CanChannelHealth diagnostics
  ├── nvm      Generic NorRingTracker<SECTOR_SIZE, SECTORS, RECORD_SIZE>
  ├── cal      CalError & CalibrationImage<SIZE> trait
  ├── xcp      Generic ASAM XCP-on-CAN calibration slave (0x700/0x701 default)
  ├── rtm      RtmResetReason, RtmTaskSpec, RtmSupervisorEvaluator<N>
  ├── lz4      Zero-dependency LZ4 block codec
  ├── lin      LIN 2.x PID, checksum & LinRxParser state machine
  └── wire     [feature = "wire"] COBS + postcard + CRC-16 framing

ecu-rtm-cm     (Cortex-M3/M4/M7 runtime helpers — host-testable stubs on x86_64)
  ├── stack    MSP stack paint & high-water-mark scanner
  ├── idle     PRIMASK + WFI pure-sleep measurement
  ├── metrics  Lock-free RtmRegistry<N>, RtmTaskGuard, RtmLiveSnapshot<N>
  ├── ticker   Anti-catch-up-storm PeriodicDeadline state machine
  └── cal_ram  Flash Reference Page loader & live Working RAM SWD poke poller

ecu-drivers    (MCU-agnostic embedded-hal 0.2 external IC drivers)
  ├── ads1115  Pipelined non-blocking 860 SPS dual-channel I2C ADC
  ├── mcp4728  12-bit quad I2C DAC with synchronous LDAC latching
  ├── ncv7356  Single-Wire CAN transceiver M0/M1 mode pins
  └── w25qxx   Universal Winbond W25Qxx SPI NOR Flash constants

ecu-bsp-h723   (STM32H723 / FK723M1-ZGT6 MCAL & BSP)
  ├── clocks          25 MHz HSE -> 480 MHz SYSCLK / 40 MHz PLL1Q
  ├── rail_monitor    ADC3 VREFINT + die temp + 2.85 V PWR PVD
  ├── rtm_hw          TIM2 1 MHz timebase, TIM6 10 Hz supervisor, IWDG1, RCC->RSR
  ├── fdcan           FDCAN1/2/3 init, 40 MHz timings, Bus-Off auto-recovery
  ├── lin_usart       USART3 hardware LIN 2.x + 16-byte FIFO driver
  ├── w25q64_ospi     OCTOSPI1 W25Q64JV driver (+ embedded-storage NorFlash)
  ├── internal_flash  Bank 1 Sector 7 (0x080E_0000) calibration writer
  └── memory_fk723m1.x

ecu-bsp-f103   (STM32F103C8T6 / Blue Pill MCAL & BSP)
  ├── clocks     8 MHz HSE -> 72 MHz SYSCLK / 36 MHz PCLK1
  ├── rtm_hw     Chained TIM2+TIM3 32-bit 1 MHz timer, TIM4 supervisor, IWDG
  ├── can        bxCAN 36 MHz bit timings, accept-all filter, ESR health
  ├── cal_flash  Page 63 (0x0800_FC00) 1 KiB calibration writer
  └── memory_f103c8.x
```

## Target Matrix

| Crate | `x86_64` (host tests) | `thumbv7em-none-eabihf` (H723) | `thumbv7m-none-eabi` (F103) | `thumbv6m-none-eabi` (F042) |
|---|---|---|---|---|
| `ecu-core` | yes | yes | yes (`--no-default-features` for minimal Flash) | yes (`--no-default-features`) |
| `ecu-rtm-cm` | yes (host stubs) | yes | yes | yes (`portable-atomic`) |
| `ecu-drivers` | yes | yes | yes | yes |
| `ecu-tooner-gen` | yes (`build.rs` manifest emitter) | — | — | — |
| `ecu-bsp-h723` | — | yes | — | — |
| `ecu-bsp-f103` | — | — | yes | — |
| `ecu-bsp-f042` | — | — | — | yes |

## `RustTooner` Manifest Generation (`ecu-tooner-gen`)

Each ECU firmware crate declares a `const TOONER_ECU_SPEC: ecu_core::tooner::ToonerEcuSpec` in its `*-core` crate using the host-safe BSP constants in `ecu_core::tooner` (`TOONER_BSP_H723`, `TOONER_BSP_F103C8`, `TOONER_BSP_F103CB`, `TOONER_BSP_F042K6`, `TOONER_BSP_F042F6`, `TOONER_BSP_F042C6`, `TOONER_BSP_F042F4`) — without depending on any Cortex-M `ecu-bsp-*` crate in `*-core` or `[build-dependencies]` — and emits `rust_tooner.json` + `.rust_tooner (INFO)` ELF section in `build.rs`:

```rust
fn main() {
    ecu_tooner_gen::emit_from_build_rs(&my_ecu_core::TOONER_ECU_SPEC).unwrap();
}
```

## Verification Commands

```bash
cargo test
cargo check -p ecu-core --no-default-features --target thumbv6m-none-eabi
cargo check -p ecu-rtm-cm --target thumbv6m-none-eabi
cargo check -p ecu-drivers --target thumbv6m-none-eabi
cargo check -p ecu-bsp-f042 --target thumbv6m-none-eabi
cargo check -p ecu-bsp-f103 --target thumbv7m-none-eabi
cargo check -p ecu-bsp-h723 --target thumbv7em-none-eabihf
```
