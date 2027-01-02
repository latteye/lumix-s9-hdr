#ifndef S9_VENUS_FW0210_H
#define S9_VENUS_FW0210_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Verified Panasonic LUMIX DC-S9 (MC8259) Firmware 0210 RTOS/OSD addresses
 * documented by wlxz-v/latent-venus.
 *
 * CRITICAL SAFETY INVARIANT:
 *   The EEPROM-mirrored range [0x10F810000 .. 0x10F9163FF] MUST NEVER be written.
 *   All plugin heap/stack/OSD allocations must reside inside writable RAM
 *   [0x10F926000 .. 0x120000000) or DMA alias [0x300000000 .. 0x320000000).
 */

/* Firmware identity & hook anchors */
#define S9_FW0210_P09_ANCHOR_ADDR      0x11F0ED7D0ULL
#define S9_FW0210_P09_ANCHOR_VALUE     0xA9015BF5A9BD53F3ULL
#define S9_FW0210_P06_KEY_HOOK_ADDR    0x11C9E6D90ULL
#define S9_FW0210_P06_KEY_HOOK_INSN    0x97FCC734U
#define S9_FW0210_P06_KEY_TARGET_ADDR  0x11C918A60ULL

/* Verified 1 Hz IMU scheduler hook & live BIS/Gyro struct (gyro_ibis_logger / latent-venus) */
#define S9_FW0210_IMU_HOOK_ADDR        0x11CAABE30ULL
#define S9_FW0210_IMU_RESUME_ADDR      0x11CAABE34ULL
#define S9_FW0210_IMU_ORIG_QWORD       0xB0000014A9BB53F3ULL
#define S9_FW0210_BIS_GLOBAL_ADDR      0x116347640ULL /* *(uint64_t*) == 0x1E009300 when stabilizer active */
#define S9_FW0210_BIS_STRUCT_EXPECTED  0x01E009300ULL
#define S9_FW0210_BIS_OFF_RAW_X        0x2FCU         /* int32_t raw IBIS X (>>7 -> nm) */
#define S9_FW0210_BIS_OFF_RAW_Y        0x300U         /* int32_t raw IBIS Y (>>7 -> nm) */
#define S9_FW0210_BIS_OFF_LIVE_GYRO    0x428U         /* int32_t[3] gx, gy, gz (>>12 -> udeg/s) */
#define S9_FW0210_IMX410_PITCH_NM      5980U          /* 5.98 um pixel pitch on DC-S9 */

/*
 * Verified True 14-bit RAW Photo Unlock (`S18_RAW14BIT_PHOTO` / ID 0x0112)
 * Exact 8-word specification from wlxz-v/latent-venus S9MOD.PKG (FW 0210):
 *   - Data table words [0x11E3D0E10..0x11E3D0E2C]: switch burst/EShutter ADC readout 1->0 & bitdepth 12->14
 *   - Code word [0x11CC29604]: `mov w1, #12` (0x52800181) -> `mov w1, #14` (0x528001C1), guarded by `mov w0, #8`
 */
#define S9_FW0210_RAW14_DATA0_VA       0x11E3D0E10ULL
#define S9_FW0210_RAW14_DATA0_STOCK    0x0000000100000000ULL /* lo=0x00000000, hi=0x00000001 */
#define S9_FW0210_RAW14_DATA0_PATCH    0x0000000000000000ULL /* lo=0x00000000, hi=0x00000000 */

#define S9_FW0210_RAW14_DATA1_VA       0x11E3D0E20ULL
#define S9_FW0210_RAW14_DATA1_STOCK    0x0000000C0000000EULL /* lo=14 (0xE), hi=12 (0xC) */
#define S9_FW0210_RAW14_DATA1_PATCH    0x0000000E0000000EULL /* lo=14 (0xE), hi=14 (0xE) */

#define S9_FW0210_RAW14_DATA2_VA       0x11E3D0E28ULL
#define S9_FW0210_RAW14_DATA2_STOCK    0x0000000C0000000EULL /* lo=14 (0xE), hi=12 (0xC) */
#define S9_FW0210_RAW14_DATA2_PATCH    0x0000000E0000000EULL /* lo=14 (0xE), hi=14 (0xE) */

#define S9_FW0210_RAW14_CODE0_VA       0x11CC29600ULL
#define S9_FW0210_RAW14_CODE0_GUARD    0x52800100U           /* mov w0, #8 */
#define S9_FW0210_RAW14_CODE1_VA       0x11CC29604ULL
#define S9_FW0210_RAW14_CODE1_STOCK    0x52800181U           /* mov w1, #12 */
#define S9_FW0210_RAW14_CODE1_PATCH    0x528001C1U           /* mov w1, #14 */

/* Verified camera live state signals (read-only! CLIPNUM/DCF are in EEPROM mirror) */
#define S9_FW0210_REC_SIGNAL_ADDR      0x116AEA800ULL
#define S9_FW0210_REC_SIGNAL_MASK      0xFFU
#define S9_FW0210_REC_SIGNAL_ACTIVE    0x01U
#define S9_FW0210_DRIVE_BYTE_ADDR      0x10FA4C333ULL
#define S9_FW0210_CLIPNUM_RO_ADDR      0x10F825A62ULL /* READ-ONLY! Never write! */
#define S9_FW0210_DCF_FOLDER_RO_ADDR   0x10F825A62ULL /* uint16_t folder (e.g. 102), READ-ONLY */
#define S9_FW0210_DCF_FILENUM_RO_ADDR  0x10F825A64ULL /* uint16_t filenum (e.g. 2999), READ-ONLY */

/* Verified P06 Menu Settings RAM Table & UI/Pipeline Commit APIs (S9CORE.BIN +0x1FD8..0x2094) */
#define S9_FW0210_MENU_STATE_BASE      0x116527000ULL /* Static menu-item RAM table (safe RAM, 110 MiB above EEPROM) */
#define S9_FW0210_MENU_STATE_BYTES     0x00004000U    /* 16 KiB [0x116527000 .. 0x11652B000) */
#define S9_FW0210_UI_SYNC_FN0_ADDR     0x11C9A0AF0ULL /* void(void) */
#define S9_FW0210_UI_SYNC_FN1_ADDR     0x11C8C7540ULL /* void(void) */
#define S9_FW0210_UI_SYNC_FN2_ADDR     0x11C8C57B0ULL /* void(void) */
#define S9_FW0210_UI_SYNC_FN3_ADDR     0x11C89F130ULL /* void(uint32_t zero) */
#define S9_FW0210_UI_SYNC_FN4_ADDR     0x11C97C140ULL /* void(void) */
#define S9_FW0210_UI_SYNC_CHECK_ADDR   0x11C8C8670ULL /* uint32_t(void) */
#define S9_FW0210_UI_SYNC_APPLY_ADDR   0x11C8CD080ULL /* void(uint32_t a, uint32_t b) */

/* Read-only Live-View & Display hardware standby gates (latent-venus doc 91 §8.2) */
#define S9_FW0210_DISP_GATE_0_ADDR     0x10FA4E45CULL /* uint32_t == 0 */
#define S9_FW0210_DISP_GATE_1_ADDR     0x11644B870ULL /* uint32_t == 1 */
#define S9_FW0210_DISP_GATE_2_ADDR     0x11644B880ULL /* uint32_t == 1 */
#define S9_FW0210_DISP_GATE_3_ADDR     0x11644B88CULL /* uint32_t == 0 */
#define S9_FW0210_LV_GATE_0_ADDR       0x10FA4AF40ULL /* uint32_t == 1 */
#define S9_FW0210_LV_CLOSED_0_ADDR     0x117B021D8ULL /* uint32_t == 0 before Layer 0 open */
#define S9_FW0210_LV_CLOSED_1_ADDR     0x117B021DCULL /* uint32_t == 0 before Layer 0 open */

/* Safe RAM window vs EEPROM forbidden zone */
#define S9_FW0210_EEPROM_FORBID_START  0x10F810000ULL
#define S9_FW0210_EEPROM_FORBID_END    0x10F916400ULL
#define S9_FW0210_RAM_SAFE_START       0x10F926000ULL
#define S9_FW0210_RAM_SAFE_END         0x120000000ULL
#define S9_FW0210_OSD_DMA_ALIAS        0x300000000ULL /* Additive non-cached alias: VA + 0x300000000 */

/* Camera-verified 768 KiB unused DRAM window (proven by gyro_ibis_logger MODE=CHECK) */
#define S9_FW0210_PLUGIN_RAM_START     0x11E5B6000ULL
#define S9_FW0210_PLUGIN_RAM_END       0x11E676000ULL
#define S9_FW0210_PLUGIN_RAM_SIZE      0x000C0000ULL /* 768 KiB */

/* Dynamic heap allocator (WARNING: 16 KiB pool limit 0x4000 — do not use for HDR buffers) */
#define S9_FW0210_ALLOC_ADDR           0x11CA5EEE0ULL
#define S9_FW0210_ALLOC_POOL_MAX       0x4000U

/* RTOS Variable Memory Pool API (verified in S9AUTO.BIN / latent-venus codex_boot) */
#define S9_FW0210_RTOS_CRE_MPL_ADDR    0x10F9597A0ULL /* int32_t(desc_copy[0x28], tmpl[0x28], 0x28) -> pool_id >= 1 */
#define S9_FW0210_RTOS_GET_MPL_ADDR    0x10F959C60ULL /* int32_t(pool_id, bytes, &out_va_u64, 0) -> 0 ok */
#define S9_FW0210_MPL_MAGIC_S9LE       0x53394C45U    /* 'S9LE' LE */

/* RTOS SD Card, File I/O, Worker Job, and sprintf API (verified on DC-S9 FW 0210) */
#define S9_FW0210_CARD_INIT_ADDR       0x11CB2ABE0ULL /* int(void) -> 1 ready */
#define S9_FW0210_CARD_READ_ADDR       0x11CB246A0ULL /* int(path, buf, max_len) -> bytes or <0 */
#define S9_FW0210_WRITE_FILE_ADDR      0x11CB245C0ULL /* int(path, buf, len) -> bytes written */
#define S9_FW0210_APPEND_FILE_ADDR     0x11CB24620ULL /* int(path, buf, len) -> bytes written */
#define S9_FW0210_FILE_OPEN_ADDR       0x11CB23F70ULL /* int(obj[0x28], path, flags=2, mode=0) */
#define S9_FW0210_FILE_READ_ADDR       0x11CB23BF0ULL /* int(obj[0x28], buf, len) -> bytes or 0x8000000B */
#define S9_FW0210_FILE_CLOSE_ADDR      0x11CB23F30ULL /* int(obj[0x28]) */
#define S9_FW0210_JOB_POST_ADDR        0x11CBE9810ULL /* int(fn, 0, 0, &zero_u32) -> 0 ok */
#define S9_FW0210_SPRINTF_ADDR         0x11C337314ULL /* int(dst, fmt, ...) */
#define S9_FW0210_FILE_OBJ_SIZE        0x28U
#define S9_FW0210_FILE_EOF_STATUS      0x8000000BU
#define S9_FW0210_CNTVCT_DEFAULT_HZ    24000000ULL    /* 24 MHz Venus counter when CNTFRQ_EL0 reads 0 */

/*
 * Verified FW 0210 DFS Remove/Rename & DCF/LDB Playback Database Sync APIs
 * (disassembled & cross-referenced from P06 DFS_API.c and P09 SMC_dcf.c / dcf_delmode.c):
 *   - PARSE_MOUNT(path, &mount_h, &subpath) : splits "A:\\..." -> (mount_h, "\\..."), 0 ok
 *   - DFS_RENAME(mount_h, old_sub, new_sub, 0) : (rc & 0xFFFF) == 0 ok, 0xA406 if dst exists
 *   - DFS_REMOVE(mount_h, subpath, 0, 0, 0)    : (rc & 0xFFFF) == 0 ok
 *   - DCF_DELETE_PATH(full_path)               : deletes DCIM file AND updates/removes its
 *                                                73-byte record in CONTENTS.D00 + FILEINFO.TBL
 *                                                (returns 0x2001 PTP_RC_OK)
 *   - DCF_COMMIT(drive=0, flags=0x1001)        : flushes in-RAM LDB journal to SD immediately
 */
#define S9_FW0210_PARSE_MOUNT_ADDR     0x11CB24790ULL
#define S9_FW0210_PARSE_MOUNT_INSN1    0xA9017BF5U    /* +4: stp x21, x30, [sp, #0x10] */
#define S9_FW0210_DFS_RENAME_ADDR      0x11C871070ULL
#define S9_FW0210_DFS_RENAME_INSN1     0xA90053F3U    /* +4: stp x19, x20, [sp] */
#define S9_FW0210_DFS_RENAME_INSN2     0x90000005U    /* +8: adrp x5, #0x11c871000 */
#define S9_FW0210_DFS_REMOVE_ADDR      0x11C8711E0ULL
#define S9_FW0210_DFS_REMOVE_INSN1     0xA90053F3U    /* +4: stp x19, x20, [sp] */
#define S9_FW0210_DFS_REMOVE_INSN2     0x12001C53U    /* +8: and w19, w2, #0xff */
#define S9_FW0210_DFS_FIND_FIRST_ADDR  0x11C871D20ULL /* uint16_t(mount, req[0x28], &h, entries, &cnt, 0, &ctx) */
#define S9_FW0210_DFS_FIND_FIRST_INSN1 0xA90053F3U    /* +4: stp x19, x20, [sp] */
#define S9_FW0210_DFS_FIND_CLOSE_ADDR  0x11C872060ULL /* uint16_t(h, ctx) */
#define S9_FW0210_DFS_FIND_CLOSE_INSN0 0xD10843FFU    /* +0: sub sp, sp, #0x210 */
#define S9_FW0210_DFS_FIND_ENTRY_BYTES 0x438U
#define S9_FW0210_DFS_FIND_ATTR_OFF    0x410U
#define S9_FW0210_DFS_FIND_EOF         0xA508U
#define S9_FW0210_DFS_ERR_EXIST        0xA406U

/*
 * Verified FW 0210 Real-Time 3D LUT Hooks & Live ISP Sync (Scheme A — 100% RAM-Only!)
 *   - NEVER writes EEPROM [0x10F810000..0x10F9163FF] and NEVER calls NAND writers.
 *   - 0x11CB69730: uint8_t lut_slot_get_gen(uint8_t slot) — sole caller 0x11CB6581C (Dual-LUT Composer)
 *   - 0x11CB69770: lut_obj_t *lut_slot_load(uint32_t lut_type, uint8_t slot) — 4 callers (ISP/Dual/Cube)
 *   - 0x11C8C9F30/0x11C8CA000/0x11C8C9DF0: Live ISP LUT upload triggers using camera's cached mode args
 */
#define S9_FW0210_LUT_GEN_ADDR         0x11CB69730ULL
#define S9_FW0210_LUT_GEN_RESUME       0x11CB69734ULL
#define S9_FW0210_LUT_GEN_ORIG_INSN    0x12001C00U    /* and w0, w0, #0xff */
#define S9_FW0210_LUT_GEN_GUARD_INSN   0x51000400U    /* +4: sub w0, w0, #1 */

#define S9_FW0210_LUT_LOAD_ADDR        0x11CB69770ULL
#define S9_FW0210_LUT_LOAD_RESUME      0x11CB69774ULL
#define S9_FW0210_LUT_LOAD_ORIG_INSN   0xA9BE53F3U    /* stp x19, x20, [sp, #-0x20]! */
#define S9_FW0210_LUT_LOAD_GUARD_INSN  0x12001C24U    /* +4: and w4, w1, #0xff */

/* Verified FW 0210 LUT Library Backup-Sync Gateway (sole writer to persistent 0x1107AD380!)
 * Hooked so RAM display name override in 0x116523000+0x133B4 NEVER leaks to backup/EEPROM/NAND! */
#define S9_FW0210_LUT_SYNC_ADDR        0x11C8C4950ULL
#define S9_FW0210_LUT_SYNC_RESUME      0x11C8C4954ULL
#define S9_FW0210_LUT_SYNC_ORIG_INSN   0xB4000240U    /* cbz x0, #0x11c8c4998 */
#define S9_FW0210_LUT_SYNC_GUARD_INSN  0xA9BF7BF3U    /* +4: stp x19, x30, [sp, #-0x10]! */

/* Verified FW 0210 LUT Library Reload-From-Backup (0x1107AD380 -> 0x1165363A8 on every menu/detail transition!)
 * Hooked to immediately re-apply our RAM display name after firmware refreshes the RAM table from backup! */
#define S9_FW0210_LUT_RELOAD_ADDR      0x11C9B1AD0ULL
#define S9_FW0210_LUT_RELOAD_ORIG_INSN 0xF81F0FFEU    /* str x30, [sp, #-0x10]! */
#define S9_FW0210_LUT_RELOAD_GUARD     0x97FC4B97U    /* +4: bl 0x11c8c4930 */
#define S9_FW0210_LUT_BACKUP_ADDR      0x1107AD380ULL /* Guaranteed-clean stock LUT library backup (0x9BAC B) */
#define S9_FW0210_LUT_BACKUP_NAME_OFF  0x0000000CULL  /* 0x133B4 - 0x133A8: UTF-16LE name offset within backup row */

/* Verified FW 0210 In-Place Real-Time LUT & Dual-LUT ISP Hot-Reload API (0-EEPROM, 0-NAND!)
 * Disassembled from 0x11C8DEA60 (called with w0=1 at 0x11C8E27B4 & 0x11C8E27D8 on LUT overwrite):
 *   void master_lut_sync(uint8_t force);
 *   When force == 1, bypasses all 12 dedup caches and dispatches IPC 0xF0040026 via
 *   0x11C8DE7F0 (REAL TIME LUT 0x23) or 0x11C8DE880 (MY PHOTO STYLE Dual-LUT 0x26..0x2F)
 *   -> 0x11C9D3F08 -> 0x11C778D80 -> 0x11CB655B0 (Dual-LUT Composer) -> our hooks! */
#define S9_FW0210_LUT_APPLY_ADDR       0x11C8DEA60ULL
#define S9_FW0210_LUT_APPLY_INSN0      0xA9BC53F3U    /* +0x000: stp x19, x20, [sp, #-0x40]! */
#define S9_FW0210_LUT_APPLY_INSN3      0x97FF97A1U    /* +0x00C: bl  0x11c8c48f0 */
#define S9_FW0210_LUT_APPLY_INSN63     0x71008C1FU    /* +0x0FC: cmp w0, #0x23 (REAL TIME LUT) */
#define S9_FW0210_LUT_APPLY_INSN95     0x17FFFF05U    /* +0x17C: b   0x11c8de7f0 (send 0xF0040026) */

#define S9_FW0210_CRAZY_LUT_BYTES      0x000A0000U    /* 640 KiB permanent RAM: 2x lut_obj_t + 1024 catalog + 64 favs */
#define S9_FW0210_EXT_FONT_BYTES       0x00180000U    /* 1.5 MiB permanent RAM: optional A:\S9FONT.BIN (20,992 24x24 CJK) */

#define S9_FW0210_DCF_SEM_PTR_ADDR     0x11E0EAF20ULL /* uint32_t g_smc_dcf_sem_id */
#define S9_FW0210_RTOS_WAI_SEM_ADDR    0x11ECF614CULL
#define S9_FW0210_RTOS_WAI_SEM_INSN1   0x911F0210U    /* +4: add x16, x16, #0x7c0 */
#define S9_FW0210_RTOS_SIG_SEM_ADDR    0x11ECF630CULL
#define S9_FW0210_RTOS_SIG_SEM_INSN1   0x91160210U    /* +4: add x16, x16, #0x580 */
#define S9_FW0210_DCF_DELETE_PATH_ADDR 0x11F1999D0ULL
#define S9_FW0210_DCF_DELETE_INSN1     0xAA0003F3U    /* +4: mov x19, x0 */
#define S9_FW0210_DCF_DELETE_OK        0x2001U        /* PTP_RC_OK */
#define S9_FW0210_DCF_COMMIT_ADDR      0x11F0DC790ULL
#define S9_FW0210_DCF_COMMIT_INSN1     0x2A0003F4U    /* +4: mov w20, w0 */
#define S9_FW0210_DCF_COMMIT_SYNC_FLG  0x1001U

/* OSD Layer 0 (960x640 ARGB8888) — verified against latent-venus doc 91 §2.1-2.5 */
#define S9_FW0210_OSD_WIDTH            960U
#define S9_FW0210_OSD_HEIGHT           640U
#define S9_FW0210_OSD_FMT_ARGB8888     0x15U
#define S9_FW0210_OSD_STRIDE_BYTES     0x0F00U /* 960 * 4 */
#define S9_FW0210_OSD_FB_BYTES         0x00258000U /* 960 * 640 * 4 */
#define S9_FW0210_OSD_FB_ALLOC_BYTES   0x00259000U /* +4 KiB alignment slack */
#define S9_FW0210_FAST_IO_BYTES        0x00080000U /* 512 KiB high-speed SD write/copy buffer */
#define S9_FW0210_FAST_DMA_RD_BYTES    0x00020000U /* 128 KiB SD DMA read-ahead buffer */
#define S9_FW0210_TIER0_BLOCK_BYTES    0x02600000U /* 38.0 MiB single allocation (~34 MiB RAM stage for high-ISO 14b RW2) */
#define S9_FW0210_TIER0_POOL_BYTES     0x02680000U /* 38.5 MiB Tier-0 MPL pool */
#define S9_FW0210_TIER1_BLOCK_BYTES    0x01C00000U /* 28.0 MiB single allocation (OSD + IO + 24 MiB RAM stage) */
#define S9_FW0210_TIER1_POOL_BYTES     0x01C80000U /* 28.5 MiB Tier-1 MPL pool */
#define S9_FW0210_OSD_BLOCK_BYTES      0x0037A000U /* 3.48 MiB single allocation (OSD + 512KB IO + 128KB DMA + 512KB CrazyLUT) */
#define S9_FW0210_OSD_POOL_BYTES       0x003C0000U /* 3.75 MiB Tier-2 fallback MPL pool */
#define S9_FW0210_OSD_ATTR_COUNT       21U         /* attr 0x00 .. 0x14 */

#define S9_FW0210_OSD_LAYER_ENABLE     0x11C75B3C0ULL /* int32_t(layer, enable) */
#define S9_FW0210_OSD_LAYER_CONFIG     0x11C75AE40ULL /* int32_t(desc_0x28*, cb) */
#define S9_FW0210_OSD_LAYER_SET_ATTR   0x11C7598C0ULL /* int32_t(layer, attr, u8_val, cb) */
#define S9_FW0210_OSD_LAYER_GET_ATTR   0x11C759CE0ULL /* int32_t(layer, attr, u8* out) */
#define S9_FW0210_OSD_LAYER_SET_BUF    0x11C75B0F0ULL /* int32_t(layer, fmt, dma_buf, stride, cb) */
#define S9_FW0210_OSD_EMPTY_CALLBACK   0x11C755F90ULL
#define S9_FW0210_OSD_KEEPALIVE_GUARD  0x11E7F341CULL
#define S9_FW0210_OSD_KEEPALIVE_STOCK  0x2A1303E2U    /* mov w2, w19 */
#define S9_FW0210_OSD_KEEPALIVE_PATCH  0x321E0262U    /* orr w2, w19, #4 */
#define S9_FW0210_OSD_REFRESH_ADDR     0x11C968380ULL /* void(void) */
#define S9_FW0210_UI_CLEAR_PEND_ADDR   0x11C967CC0ULL /* void(uint32_t mask=8) */

/*
 * DISP1 Hardware LCD Graphics Channels (hesperus-emulator Machine::scan_out / display.rs):
 *   - Format 0x15 is GPU A8B8G8R8 (memory bytes: R, G, B, A; uint32_t = 0xAABBGGRR).
 *   - Channel 0 (0x16486000) & Channel 1 (0x16487000) hold active Live-View OSD GRSA at +0x440!
 */
#define S9_OSD_RGBA(r, g, b, a) \
    (((uint32_t)(a) << 24) | ((uint32_t)(b) << 16) | ((uint32_t)(g) << 8) | (uint32_t)(r))

#define S9_FW0210_DISP1_CH0_BASE       0x16486000ULL
#define S9_FW0210_DISP1_CH1_BASE       0x16487000ULL
#define S9_FW0210_DISP_GR_TRIGGER_OFF  0x100U /* & 3 == 3 when active */
#define S9_FW0210_DISP_GR_SIZE_OFF     0x400U /* (height << 16) | width */
#define S9_FW0210_DISP_GR_ADDR_OFF     0x440U /* GRSA: low 32-bit DRAM offset */
#define S9_FW0210_DISP_GR_STRIDE_OFF   0x580U /* 3840 (0x0F00) for 960px 32bpp */

/* P06 0x58-byte key scan packet bitmasks (doc 91 §8.2) */
#define S9_HWKEY_PKT_BYTES             0x58U
#define S9_HWKEY_B0_LEFT               0x00000001U
#define S9_HWKEY_B0_RIGHT              0x00000002U
#define S9_HWKEY_B0_UP                 0x00000004U
#define S9_HWKEY_B0_DOWN               0x00000008U
#define S9_HWKEY_B0_SET                0x00000010U
#define S9_HWKEY_B0_PLAY               0x00000020U
#define S9_HWKEY_B0_DISP               0x00000040U
#define S9_HWKEY_B0_BACK               0x00000080U
#define S9_HWKEY_B0_SHUTTER_HALF       0x00000100U
#define S9_HWKEY_B0_SHUTTER_FULL       0x00000200U
#define S9_HWKEY_B0_AFON               0x00000400U
#define S9_HWKEY_B0_REC                0x00000800U
#define S9_HWKEY_B0_Q                  0x00002000U
#define S9_HWKEY_B0_DIAL_L             0x04000000U
#define S9_HWKEY_B0_DIAL_R             0x08000000U

#define S9_HWKEY_B1_FDIAL_L            0x00000001U
#define S9_HWKEY_B1_FDIAL_R            0x00000002U
#define S9_HWKEY_B1_DEL_LONG           0x00001000U

#define S9_HWKEY_B2_LUT                0x02000000U

/* Verified live PhotoStyle / Real-Time LUT RAM offsets under *(u64*)0x11C56ACD8 (0x116523000)
 * Cross-checked against 0x11C8DEA60, 0x11C8DE7F0, 0x11C8DE880, and 0x11CB63F30:
 *   - ui_row in 0..38 -> table_id = *(u16*)(ui + 0x133B0 + ui_row * 0x30C)
 *   - table_id in 2..40 -> 1-based user slot (table_id - 1) in 1..39 passed to 0x11CB69730/0x11CB69770! */
#define S9_FW0210_UI_STATE_PTR_ADDR    0x11C56ACD8ULL
#define S9_FW0210_UI_PS_ID_OFF         0x0E44U    /* 0x23 == REAL TIME LUT */
#define S9_FW0210_UI_LUT_EN_OFF        0x1C58U    /* REAL TIME LUT enable */
#define S9_FW0210_UI_LUT_SLOT_OFF      0x1C59U    /* REAL TIME LUT ui_row (0x29 = OFF) */
#define S9_FW0210_UI_LUT_TBL_OFF       0x133B0ULL /* LUT_LIBRARY_ROW[ui_row].table_id (u16) */
#define S9_FW0210_UI_LUT_NAME_OFF      0x133B4ULL /* LUT_LIBRARY_ROW[ui_row].name_utf16le[256] (0x202 B) */
#define S9_FW0210_UI_LUT_ROW_STRIDE    0x30CULL
/* Verified live OSD display-name caches (0x11C8E1860..0x11C8E18D8, volatile RAM under 0x116523000!) */
#define S9_FW0210_UI_OSD_LUT_FULL_OFF  0x17CAULL  /* 0x1165247CA: 0x200 B UTF-16LE full name */
#define S9_FW0210_UI_OSD_LUT_SHORT_OFF 0x1C40ULL  /* 0x116524C40: 0x18 B UTF-16LE short name (0x10..0x16 B) */

/* Selective UI swallow masks while OSD menu is open (NEVER swallows SHUTTER or REC!) */
#define S9_HWKEY_SWALLOW_B0            0x0C0024FFU
#define S9_HWKEY_SWALLOW_B1            0x00001003U
#define S9_HWKEY_SWALLOW_B2            0x02400000U

/* 0x28-byte descriptor for 0x11C75AE40 layer_config(desc, cb) */
typedef struct s9_osd_layer_desc {
    uint32_t layer_id;   /* +0x00: 0 */
    uint32_t format;     /* +0x04: 0x15 (ARGB8888) */
    uint64_t dma_buf;    /* +0x08: fb_va + 0x300000000ULL */
    uint32_t stride;     /* +0x10: 0x0F00 (960 * 4) */
    uint32_t reserved14; /* +0x14: 0 */
    uint32_t origin_xy;  /* +0x18: 0 */
    uint32_t width;      /* +0x1C: 960 (0x3C0) */
    uint32_t height;     /* +0x20: 640 (0x280) */
    uint32_t flags;      /* +0x24: 0 */
} s9_osd_layer_desc_t;

/* SD card persistence path (RTOS drive A:) */
#define S9_VENUS_CONFIG_PATH           "A:\\S9HDR.CFG"
#define S9_VENUS_DCIM_ROOT             "A:\\DCIM"

/* Sony IMX410 full-frame sensor physical pitch (35.6 mm / 6000 px ~= 5.933 um) */
#define S9_IMX410_PIXEL_PITCH_UM       5.933333

static inline bool s9_venus_addr_is_safe_ram(uint64_t addr, size_t len) {
    if (len == 0) return false;
    uint64_t end = addr + (uint64_t)len;
    if (end < addr) return false; /* overflow */
    /* Reject EEPROM forbidden window unconditionally */
    if (addr < S9_FW0210_EEPROM_FORBID_END && end > S9_FW0210_EEPROM_FORBID_START) {
        return false;
    }
    if (addr >= S9_FW0210_RAM_SAFE_START && end <= S9_FW0210_RAM_SAFE_END) {
        return true;
    }
    uint64_t dma_start = S9_FW0210_RAM_SAFE_START + S9_FW0210_OSD_DMA_ALIAS;
    uint64_t dma_end   = S9_FW0210_RAM_SAFE_END   + S9_FW0210_OSD_DMA_ALIAS;
    if (addr >= dma_start && end <= dma_end) {
        return true;
    }
    return false;
}

static inline uint64_t s9_venus_ram_to_osd_dma(uint64_t ram_addr) {
    if (ram_addr >= S9_FW0210_RAM_SAFE_START && ram_addr < S9_FW0210_RAM_SAFE_END) {
        return ram_addr + S9_FW0210_OSD_DMA_ALIAS;
    }
    return ram_addr;
}

#ifdef __cplusplus
}
#endif

#endif /* S9_VENUS_FW0210_H */
