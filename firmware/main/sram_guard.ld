/* ESP32-C5 RF dump engine exclusively owns SRAM Block 1 (0x40820000..0x40840000).
 * Enforce at link time that static IRAM/DATA/BSS never reach this bank. */
ASSERT(_iram_end <= 0x40820000, "ESP32-C5 RF dump bank (0x40820000) overlaps IRAM")
ASSERT(_data_end <= 0x40820000, "ESP32-C5 RF dump bank (0x40820000) overlaps DATA")
ASSERT(_bss_end  <= 0x40820000, "ESP32-C5 RF dump bank (0x40820000) overlaps BSS")
