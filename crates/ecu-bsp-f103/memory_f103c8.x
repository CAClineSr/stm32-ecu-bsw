/* Reference linker memory map for STM32F103C8T6 ("Blue Pill") — 64 KiB Flash, 20 KiB RAM */
MEMORY
{
  FLASH     : ORIGIN = 0x08000000, LENGTH = 63K
  CAL_FLASH : ORIGIN = 0x0800FC00, LENGTH = 1K
  RAM       : ORIGIN = 0x20000000, LENGTH = 20K
}

SECTIONS
{
  .cal_flash : ALIGN(4)
  {
    KEEP(*(.cal_flash .cal_flash.*));
    . = ALIGN(4);
  } > CAL_FLASH

  .rust_tooner (INFO) :
  {
    KEEP(*(.rust_tooner .rust_tooner.*));
  }
};
