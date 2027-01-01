/*
 * DC-S9 FW 0210 S9HDR.DAT AArch64 Entry Table & Hardware Hook Trampolines.
 * Linked at fixed address 0x11E5B6000:
 *   +0x00 : b s9_venus_entry_init     (called once by S9AUTO.BIN on cold boot)
 *   +0x04 : b s9_venus_entry_tick     (hook target from IMU_HOOK_ADDR 0x11CAABE30)
 *   +0x08 : b s9_venus_entry_job      (boot/DCIM HDR worker passed to JOB_POST 0x11CBE9810)
 *   +0x0C : .word 0x52444853          ('SHDR')
 *   +0x10 : b s9_venus_entry_key_hook (hook target from P06_KEY_HOOK_ADDR 0x11C9E6D90)
 *   +0x14 : b s9_venus_entry_ui_job   (fast OSD Layer 0 open/redraw/close worker)
 *   +0x18 : b s9_venus_entry_warm     (called by S9AUTO.BIN on warm boot, 0 SD I/O)
 *   +0x1C : b s9_venus_entry_smp_job  (Cortex-A53 Core 1 parallel HDR helper worker)
 *   +0x20 : .word 0                   (populated by S9AUTO.BIN with loaded S9HDR.DAT FNV-1a32)
 */
    .section .text.entry, "ax", %progbits
    .align 2
    .global s9_venus_entry_table
s9_venus_entry_table:
    b s9_venus_entry_init
    b s9_venus_entry_tick
    b s9_venus_entry_job
    .word 0x52444853
    b s9_venus_entry_key_hook
    b s9_venus_entry_ui_job
    b s9_venus_entry_warm
    b s9_venus_entry_smp_job
    .word 0x00000000

    .text
    .align 2

/* Called once by S9AUTO.BIN after loading S9HDR.DAT into 0x11E5B6000 */
    .global s9_venus_entry_init
s9_venus_entry_init:
    stp x29, x30, [sp, #-16]!
    mov x29, sp

    /* Zero .bss (__bss_start .. __bss_end, 16-byte aligned by linker script) */
    ldr x0, =__bss_start
    ldr x1, =__bss_end
1:
    cmp x0, x1
    b.hs 2f
    stp xzr, xzr, [x0], #16
    b 1b
2:
    bl s9_venus_init_c
    mov w0, #0
    ldp x29, x30, [sp], #16
    ret

/* Called on warm boot when DRAM already holds S9HDR.DAT (re-arms RTOS state, 0 SD I/O) */
    .global s9_venus_entry_warm
s9_venus_entry_warm:
    stp x29, x30, [sp, #-16]!
    mov x29, sp
    bl s9_venus_warm_boot_c
    mov w0, #0
    ldp x29, x30, [sp], #16
    ret

/*
 * 1 Hz Hook Trampoline called via `b 0x11E5B6004` patched at 0x11CAABE30.
 * Preserves ALL caller-saved GPRs + FP/NEON q0..q7, executes s9_venus_tick_c(),
 * restores all registers, runs displaced `stp x19, x20, [sp, #-0x50]!`,
 * and jumps back to 0x11CAABE34 without clobbering any register.
 */
    .global s9_venus_entry_tick
s9_venus_entry_tick:
    sub sp, sp, #304
    stp x0,  x1,  [sp, #0]
    stp x2,  x3,  [sp, #16]
    stp x4,  x5,  [sp, #32]
    stp x6,  x7,  [sp, #48]
    stp x8,  x9,  [sp, #64]
    stp x10, x11, [sp, #80]
    stp x12, x13, [sp, #96]
    stp x14, x15, [sp, #112]
    stp x16, x17, [sp, #128]
    stp x18, x29, [sp, #144]
    str x30,      [sp, #160]
    stp q0,  q1,  [sp, #176]
    stp q2,  q3,  [sp, #208]
    stp q4,  q5,  [sp, #240]
    stp q6,  q7,  [sp, #272]

    bl s9_venus_tick_c

    ldp q6,  q7,  [sp, #272]
    ldp q4,  q5,  [sp, #240]
    ldp q2,  q3,  [sp, #208]
    ldp q0,  q1,  [sp, #176]
    ldr x30,      [sp, #160]
    ldp x18, x29, [sp, #144]
    ldp x16, x17, [sp, #128]
    ldp x14, x15, [sp, #112]
    ldp x12, x13, [sp, #96]
    ldp x10, x11, [sp, #80]
    ldp x8,  x9,  [sp, #64]
    ldp x6,  x7,  [sp, #48]
    ldp x4,  x5,  [sp, #32]
    ldp x2,  x3,  [sp, #16]
    ldp x0,  x1,  [sp, #0]
    add sp, sp, #304

    /* Exact displaced instruction from IMU_HOOK_ADDR (0x11CAABE30) */
    .word 0xA9BB53F3
    b s9_fw0210_imu_resume

/*
 * P06 Key-Scan Hook Trampoline called via `bl 0x11E5B6010` at 0x11C9E6D90.
 * Incoming: x0 = scan receiver, x1 = 0x58-byte key bitmap packet, x30 = 0x11C9E6D94.
 * Preserves ALL GPRs x0..x30 + NEON q0..q7, passes x1 to s9_venus_key_hook_c(pkt),
 * and tail-branches directly to 0x11C918A60 with zero register clobber.
 */
    .global s9_venus_entry_key_hook
s9_venus_entry_key_hook:
    sub sp, sp, #304
    stp x0,  x1,  [sp, #0]
    stp x2,  x3,  [sp, #16]
    stp x4,  x5,  [sp, #32]
    stp x6,  x7,  [sp, #48]
    stp x8,  x9,  [sp, #64]
    stp x10, x11, [sp, #80]
    stp x12, x13, [sp, #96]
    stp x14, x15, [sp, #112]
    stp x16, x17, [sp, #128]
    stp x18, x29, [sp, #144]
    str x30,      [sp, #160]
    stp q0,  q1,  [sp, #176]
    stp q2,  q3,  [sp, #208]
    stp q4,  q5,  [sp, #240]
    stp q6,  q7,  [sp, #272]

    mov x0, x1
    bl s9_venus_key_hook_c

    ldp q6,  q7,  [sp, #272]
    ldp q4,  q5,  [sp, #240]
    ldp q2,  q3,  [sp, #208]
    ldp q0,  q1,  [sp, #176]
    ldr x30,      [sp, #160]
    ldp x18, x29, [sp, #144]
    ldp x16, x17, [sp, #128]
    ldp x14, x15, [sp, #112]
    ldp x12, x13, [sp, #96]
    ldp x10, x11, [sp, #80]
    ldp x8,  x9,  [sp, #64]
    ldp x6,  x7,  [sp, #48]
    ldp x4,  x5,  [sp, #32]
    ldp x2,  x3,  [sp, #16]
    ldp x0,  x1,  [sp, #0]
    add sp, sp, #304

    b s9_fw0210_key_target

/*
 * Crazy LUT Slot-Gen Hook Trampoline called via `b s9_venus_entry_lut_gen_hook`
 * patched at 0x11CB69730: uint8_t fn(uint8_t slot).
 * Preserves ALL caller-saved GPRs + NEON q0..q7. If s9_crazy_lut_gen_hook_c(slot)
 * returns non-zero (1..255), returns that generation directly to caller;
 * otherwise executes displaced `and w0, w0, #0xff` (0x12001C00) and resumes 0x11CB69734.
 */
    .global s9_venus_entry_lut_gen_hook
s9_venus_entry_lut_gen_hook:
    sub sp, sp, #304
    stp x0,  x1,  [sp, #0]
    stp x2,  x3,  [sp, #16]
    stp x4,  x5,  [sp, #32]
    stp x6,  x7,  [sp, #48]
    stp x8,  x9,  [sp, #64]
    stp x10, x11, [sp, #80]
    stp x12, x13, [sp, #96]
    stp x14, x15, [sp, #112]
    stp x16, x17, [sp, #128]
    stp x18, x29, [sp, #144]
    str x30,      [sp, #160]
    stp q0,  q1,  [sp, #176]
    stp q2,  q3,  [sp, #208]
    stp q4,  q5,  [sp, #240]
    stp q6,  q7,  [sp, #272]

    and w0, w0, #0xff
    bl s9_crazy_lut_gen_hook_c
    cbz w0, 1f

    /* Intercepted: return our RAM generation counter (1..255) in w0 */
    and x0, x0, #0xff
    str x0, [sp, #0]
    ldp q6,  q7,  [sp, #272]
    ldp q4,  q5,  [sp, #240]
    ldp q2,  q3,  [sp, #208]
    ldp q0,  q1,  [sp, #176]
    ldr x30,      [sp, #160]
    ldp x18, x29, [sp, #144]
    ldp x16, x17, [sp, #128]
    ldp x14, x15, [sp, #112]
    ldp x12, x13, [sp, #96]
    ldp x10, x11, [sp, #80]
    ldp x8,  x9,  [sp, #64]
    ldp x6,  x7,  [sp, #48]
    ldp x4,  x5,  [sp, #32]
    ldp x2,  x3,  [sp, #16]
    ldp x0,  x1,  [sp, #0]
    add sp, sp, #304
    ret

1:
    ldp q6,  q7,  [sp, #272]
    ldp q4,  q5,  [sp, #240]
    ldp q2,  q3,  [sp, #208]
    ldp q0,  q1,  [sp, #176]
    ldr x30,      [sp, #160]
    ldp x18, x29, [sp, #144]
    ldp x16, x17, [sp, #128]
    ldp x14, x15, [sp, #112]
    ldp x12, x13, [sp, #96]
    ldp x10, x11, [sp, #80]
    ldp x8,  x9,  [sp, #64]
    ldp x6,  x7,  [sp, #48]
    ldp x4,  x5,  [sp, #32]
    ldp x2,  x3,  [sp, #16]
    ldp x0,  x1,  [sp, #0]
    add sp, sp, #304
    .word 0x12001C00
    b s9_fw0210_lut_gen_resume

/*
 * Crazy LUT Loader Hook Trampoline called via `b s9_venus_entry_lut_load_hook`
 * patched at 0x11CB69770: lut_obj_t *fn(uint32_t lut_type, uint8_t slot).
 * If s9_crazy_lut_load_hook_c(lut_type, slot) returns a non-NULL immortal RAM
 * lut_obj_t* (slot=0xFE, grid_size=33), returns it directly; otherwise executes
 * displaced `stp x19, x20, [sp, #-0x20]!` (0xA9BE53F3) and resumes 0x11CB69774.
 */
    .global s9_venus_entry_lut_load_hook
s9_venus_entry_lut_load_hook:
    sub sp, sp, #304
    stp x0,  x1,  [sp, #0]
    stp x2,  x3,  [sp, #16]
    stp x4,  x5,  [sp, #32]
    stp x6,  x7,  [sp, #48]
    stp x8,  x9,  [sp, #64]
    stp x10, x11, [sp, #80]
    stp x12, x13, [sp, #96]
    stp x14, x15, [sp, #112]
    stp x16, x17, [sp, #128]
    stp x18, x29, [sp, #144]
    str x30,      [sp, #160]
    stp q0,  q1,  [sp, #176]
    stp q2,  q3,  [sp, #208]
    stp q4,  q5,  [sp, #240]
    stp q6,  q7,  [sp, #272]

    and w1, w1, #0xff
    bl s9_crazy_lut_load_hook_c
    cbz x0, 2f

    /* Intercepted: return our immortal RAM lut_obj_t* in x0 */
    str x0, [sp, #0]
    ldp q6,  q7,  [sp, #272]
    ldp q4,  q5,  [sp, #240]
    ldp q2,  q3,  [sp, #208]
    ldp q0,  q1,  [sp, #176]
    ldr x30,      [sp, #160]
    ldp x18, x29, [sp, #144]
    ldp x16, x17, [sp, #128]
    ldp x14, x15, [sp, #112]
    ldp x12, x13, [sp, #96]
    ldp x10, x11, [sp, #80]
    ldp x8,  x9,  [sp, #64]
    ldp x6,  x7,  [sp, #48]
    ldp x4,  x5,  [sp, #32]
    ldp x2,  x3,  [sp, #16]
    ldp x0,  x1,  [sp, #0]
    add sp, sp, #304
    ret

2:
    ldp q6,  q7,  [sp, #272]
    ldp q4,  q5,  [sp, #240]
    ldp q2,  q3,  [sp, #208]
    ldp q0,  q1,  [sp, #176]
    ldr x30,      [sp, #160]
    ldp x18, x29, [sp, #144]
    ldp x16, x17, [sp, #128]
    ldp x14, x15, [sp, #112]
    ldp x12, x13, [sp, #96]
    ldp x10, x11, [sp, #80]
    ldp x8,  x9,  [sp, #64]
    ldp x6,  x7,  [sp, #48]
    ldp x4,  x5,  [sp, #32]
    ldp x2,  x3,  [sp, #16]
    ldp x0,  x1,  [sp, #0]
    add sp, sp, #304
    .word 0xA9BE53F3
    b s9_fw0210_lut_load_resume

/*
 * Crazy LUT Backup-Sync Guard Hook called via `b s9_venus_entry_lut_sync_hook`
 * patched at 0x11C8C4950 (`void sync_lut_table_to_backup(void *src)`).
 * Temporarily restores the original stock UTF-16LE LUT name in RAM before
 * firmware copies 0x9BAC bytes to persistent 0x1107AD380, then restores our
 * live display name in RAM — 0% NAND/EEPROM name contamination!
 */
    .global s9_venus_entry_lut_sync_hook
s9_venus_entry_lut_sync_hook:
    cbz x0, 3f
    stp x19, x30, [sp, #-0x10]!
    mov x19, x0
    bl s9_crazy_lut_sync_pre_c
    mov x0, x19
    ldr x16, =0x11C8C4954
    blr x16
    mov x0, x19
    bl s9_crazy_lut_sync_post_c
    ldp x19, x30, [sp], #0x10
3:
    ret

/*
 * Crazy LUT Backup-Reload Reapply Hook called via `b s9_venus_entry_lut_reload_hook`
 * patched at 0x11C9B1AD0 (`void reload_lut_table_from_backup(void)`).
 * Lets firmware copy all 39 clean stock rows from 0x1107AD380 -> 0x1165363A8,
 * then immediately re-applies our live .cube UTF-16LE display name to RAM + OSD caches!
 */
    .global s9_venus_entry_lut_reload_hook
s9_venus_entry_lut_reload_hook:
    stp x29, x30, [sp, #-0x10]!
    adr x30, 4f
    str x30, [sp, #-0x10]!
    ldr x16, =0x11C9B1AD4
    br  x16
4:
    bl  s9_crazy_lut_reload_post_c
    ldp x29, x30, [sp], #0x10
    ret

/* Worker thread entry points posted via JOB_POST (0x11CBE9810) */
    .global s9_venus_entry_job
s9_venus_entry_job:
    stp x29, x30, [sp, #-16]!
    mov x29, sp
    bl s9_venus_job_c
    ldp x29, x30, [sp], #16
    ret

    .global s9_venus_entry_ui_job
s9_venus_entry_ui_job:
    stp x29, x30, [sp, #-16]!
    mov x29, sp
    bl s9_venus_ui_job_c
    ldp x29, x30, [sp], #16
    ret

    .global s9_venus_entry_smp_job
s9_venus_entry_smp_job:
    stp x29, x30, [sp, #-16]!
    mov x29, sp
    bl s9_venus_smp_job_c
    ldp x29, x30, [sp], #16
    ret

/* ARMv8 Generic Timer helpers for real on-camera performance measurement */
    .global s9_aarch64_read_cntvct
s9_aarch64_read_cntvct:
    mrs x0, cntvct_el0
    ret

    .global s9_aarch64_read_cntfrq
s9_aarch64_read_cntfrq:
    mrs x0, cntfrq_el0
    ret

/* Clean & invalidate D-cache by VA to PoC across [x0, x0 + x1) (64-byte lines) */
    .global s9_aarch64_dcache_civac_range
s9_aarch64_dcache_civac_range:
    cbz x1, 2f
    add x2, x0, x1
    bic x0, x0, #63
1:
    cmp x0, x2
    b.hs 2f
    dc civac, x0
    add x0, x0, #64
    b 1b
2:
    dsb sy
    ret

/* Patch one 32-bit AArch64 instruction at [x0] = w1 and synchronize D/I-cache */
    .global s9_aarch64_patch_insn_u32
s9_aarch64_patch_insn_u32:
    str w1, [x0]
    dc cvau, x0
    dsb ish
    ic ivau, x0
    dsb ish
    isb
    ret
