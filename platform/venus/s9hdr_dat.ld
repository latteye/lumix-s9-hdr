/*
 * Linker script for DC-S9 FW 0210 S9HDR.DAT resident payload.
 * Verified camera-safe unused DRAM window: 0x11E5B6000 .. 0x11E676000 (768 KiB)
 * Strictly disjoint from EEPROM mirror (0x10F810000 .. 0x10F9163FF).
 */
ENTRY(s9_venus_entry_table)

PROVIDE(s9_fw0210_imu_resume      = 0x11CAABE34);
PROVIDE(s9_fw0210_key_target      = 0x11C918A60);
PROVIDE(s9_fw0210_lut_gen_resume  = 0x11CB69734);
PROVIDE(s9_fw0210_lut_load_resume = 0x11CB69774);

MEMORY {
    PLUGIN_RAM (rwx) : ORIGIN = 0x11E5B6000, LENGTH = 768K
}

SECTIONS {
    . = 0x11E5B6000;

    .text : {
        KEEP(*(.text.entry))
        *(.text .text.*)
    } > PLUGIN_RAM

    .rodata : ALIGN(16) {
        *(.rodata .rodata.*)
    } > PLUGIN_RAM

    .data : ALIGN(16) {
        *(.data .data.*)
    } > PLUGIN_RAM

    . = ALIGN(64);
    __dat_file_end = .;
    ASSERT(__dat_file_end <= 0x11E5FE000, "S9HDR.DAT binary image exceeds 288 KiB loader limit")

    .bss (NOLOAD) : ALIGN(64) {
        __bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    } > PLUGIN_RAM

    ASSERT(__bss_end <= 0x11E676000, "S9HDR.DAT RAM footprint exceeds 768 KiB safe window")

    /DISCARD/ : {
        *(.comment)
        *(.note*)
        *(.eh_frame*)
    }
}
