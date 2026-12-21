/* Reference linker memory map for STM32H723ZGT6 (FK723M1-ZGT6) — Reference Manual RM0468 */
MEMORY
{
  FLASH     : ORIGIN = 0x08000000, LENGTH = 896K
  CAL_FLASH : ORIGIN = 0x080E0000, LENGTH = 128K
  RAM       : ORIGIN = 0x20000000, LENGTH = 128K
  AXISRAM   : ORIGIN = 0x24000000, LENGTH = 128K
  SRAM_D2   : ORIGIN = 0x30000000, LENGTH = 32K
  SRAM_D3   : ORIGIN = 0x38000000, LENGTH = 16K
}

SECTIONS
{
  .cal_flash : ALIGN(4)
  {
    KEEP(*(.cal_flash .cal_flash.*));
    . = ALIGN(4);
  } > CAL_FLASH

  .sram_d2 (NOLOAD) : ALIGN(4)
  {
    *(.sram_d2 .sram_d2.*);
    . = ALIGN(4);
  } > SRAM_D2

  .axisram (NOLOAD) : ALIGN(8)
  {
    *(.axisram .axisram.*);
    . = ALIGN(8);
  } > AXISRAM

  .rust_tooner (INFO) :
  {
    KEEP(*(.rust_tooner .rust_tooner.*));
  }
};
