/* Reference linker memory map for STM32F042x4 (16 KiB Flash, 6 KiB RAM) */
MEMORY
{
  FLASH     : ORIGIN = 0x08000000, LENGTH = 15K
  CAL_FLASH : ORIGIN = 0x08003C00, LENGTH = 1K
  RAM       : ORIGIN = 0x20000000, LENGTH = 6K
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
