#ifndef S9_CRAZY_LUT_H
#define S9_CRAZY_LUT_H

#include "s9hdr/s9hdr_lut.h"
#include "s9_venus_fw0210.h"
#include "s9_venus_io.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Crazy LUTs (Scheme A — 100% RAM-Only, Zero NAND / Zero EEPROM Writes):
 *   Extends DC-S9 FW 0210 from 39 NAND LUT slots to up to 1024 SD-card LUTs
 *   (`.cube` / `.cub` / `.vlt` in `A:\LUTS\`) via two read-only-at-rest runtime
 *   hooks:
 *     - 0x11CB69730 (slot generation getter) -> invalidates Dual-LUT cache on swap
 *     - 0x11CB69770 (slot LUT loader)        -> returns immortal RAM lut_obj_t*
 *
 * Permanent RAM footprint: 512 KiB carved from the existing MPL pool
 *   (2 x 216 KiB aligned lut_obj_t + 64 KiB 1024-entry catalog = ~497 KiB).
 */

#define S9_CRAZY_LUT_CHANNELS           2U    /* LUT1 + LUT2 (supports Dual-LUT!) */
#define S9_CRAZY_LUT_NATIVE_GRID        33U   /* Verified DC-S9 FW 0210 native 3D LUT grid */
#define S9_CRAZY_LUT_RGB_COUNT          (33U * 33U * 33U * 3U) /* 107,811 u16 samples */
#define S9_CRAZY_LUT_OBJ_IMMORTAL_SLOT  0xFEU /* > 0x29 => firmware 0x11CB69960 NEVER frees! */
#define S9_CRAZY_LUT_OBJ_USER_META      0x0AU /* Verified user LUT metadata tag */
#define S9_CRAZY_LUT_OBJ_STRIDE         0x34C00U /* 1024-byte aligned stride per lut_obj_t */
#define S9_CRAZY_LUT_MIN_USER_SLOT      1U
#define S9_CRAZY_LUT_MAX_USER_SLOT      39U
#define S9_CRAZY_LUT_SLOT_AUTO          0U    /* Auto-track camera's last queried user slot */

#define S9_CRAZY_LUT_DIR_PATH           "A:\\LUTS"
#define S9_CRAZY_LUT_INDEX_PATH         "A:\\LUTS\\INDEX.TXT"
#define S9_CRAZY_LUT_FAV_PATH           "A:\\LUTS\\FAVORITE.TXT"
#define S9_CRAZY_LUT_LOG_PATH           "A:\\S9LUT.TXT"
#define S9_CRAZY_LUT_MAX_DIR_DEPTH      4U
#define S9_CRAZY_LUT_REL_PATH_MAX       192U
#define S9_CRAZY_LUT_MAX_FAVS           64U

/*
 * Exact DC-S9 FW 0210 in-memory 3D LUT object (verified from 0x11CB69770,
 * 0x11CB69960, 0x11CB69DF0, and 0x11CB69F40).
 * Total size: 0x14 + 215,622 = 215,642 bytes (0x34A5A), padded to 0x34A60.
 */
typedef struct s9_fw0210_lut_obj {
    uint8_t  slot;                         /* +0x00: MUST be 0xFE (immortal sentinel) */
    uint8_t  grid_size;                    /* +0x01: 33 (0x21) */
    uint8_t  gen;                          /* +0x02: monotonic generation (1..255) */
    uint8_t  pad0[5];                      /* +0x03..+0x07: 0 */
    uint64_t pool_handle;                  /* +0x08: 0 (not MPL-owned by firmware) */
    uint32_t meta;                         /* +0x10: 0x0A */
    uint16_t rgb[S9_CRAZY_LUT_RGB_COUNT];  /* +0x14: R-fastest, G-mid, B-slowest, 0..65535 */
    uint8_t  tail_pad[6];                  /* pad to 0x34A60 */
} s9_fw0210_lut_obj_t;

typedef struct s9_crazy_lut_channel {
    uint8_t target_slot;                        /* 0 = AUTO, 1..39 = explicit camera slot */
    volatile uint8_t auto_bound_slot;           /* pinned 1..39 slot when target_slot == AUTO (0 = unbound) */
    volatile uint8_t active;                    /* 1 = loaded & hook active */
    volatile uint8_t gen;                       /* 1..255 monotonic generation counter */
    uint8_t src_grid;                           /* source .cube grid size (e.g. 17/33/65) */
    int32_t catalog_idx;                        /* index in current directory catalog, or -1 if OFF/other dir */
    char    active_filename[S9_LUT_PATH_MAX];
    char    active_rel_path[S9_CRAZY_LUT_REL_PATH_MAX]; /* full path relative to A:\LUTS\ */
    char    active_title[S9_LUT_TITLE_MAX];
    s9_fw0210_lut_obj_t *obj;                   /* 1024-byte aligned immortal RAM buffer */
} s9_crazy_lut_channel_t;

typedef struct s9_crazy_lut_mgr {
    uint8_t initialized;
    uint8_t hooks_installed;                    /* bit0 = 0x11CB69730, bit1 = 0x11CB69770 */
    uint8_t scan_source;                        /* 0=none, 1=DFS_FindFirst, 2=INDEX.TXT */
    uint8_t last_load_err;                      /* 0=OK, non-zero=abs(s9_err_t) */
    volatile uint8_t last_queried_slot;         /* last 1..39 slot requested by firmware */
    uint8_t isp_sync_ok;                        /* 1 if last ISP refresh guard passed */
    int32_t last_isp_rc;                        /* diagnostic: rc from 0x11C6DACE0(0x45, 0) */
    uint16_t last_dfs_rc;                       /* diagnostic: last DFS_FindFirst rc */
    uint32_t last_dfs_raw_count;                /* diagnostic: raw entries returned by DFS */
    uint32_t isp_refresh_count;
    volatile uint32_t gen_hook_hits;
    volatile uint32_t load_hook_hits;
    volatile uint32_t gen_overrides;
    volatile uint32_t load_overrides;
    uint8_t  first_entry_sample[64];            /* diagnostic hex sample when DFS yields 0 LUTs */
    uint8_t  first_entry_sample_valid;
    int32_t  ext_font_loaded_bytes;             /* diagnostic: bytes loaded from A:\S9FONT.BIN */
    uint8_t  name_override_active;              /* 1 when RAM UTF-16LE display name is active on name_override_ui_row */
    uint8_t  name_override_ui_row;              /* 0..38 UI library row whose RAM name is overridden */
    uint16_t saved_name_utf16[257];             /* exact backup of original stock UTF-16LE name (0x202 B) */
    uint16_t override_name_utf16[257];          /* active .cube display name in UTF-16LE (0x202 B) */
    char     cur_dir[S9_CRAZY_LUT_REL_PATH_MAX]; /* relative to A:\LUTS, "" = root, e.g. "Film\\Fuji" */
    uint8_t  dir_depth;                         /* 0 = root, 1..S9_CRAZY_LUT_MAX_DIR_DEPTH */
    uint16_t dir_saved_cursor[S9_CRAZY_LUT_MAX_DIR_DEPTH];
    uint16_t dir_saved_scroll[S9_CRAZY_LUT_MAX_DIR_DEPTH];
    uint8_t  osd_attr_pre[21];                  /* diagnostic: saved Layer 0 attrs[0..20] before open */
    uint8_t  osd_attr_post[21];                 /* diagnostic: active Layer 0 attrs[0..20] after open */
    uint8_t  osd_attr_valid;
    uint8_t  in_fav_view;                       /* 1 when inside virtual [收藏] view */
    uint16_t fav_count;                         /* number of saved favorites in fav_paths (0..64) */
    char    (*fav_paths)[S9_CRAZY_LUT_REL_PATH_MAX]; /* permanent DRAM array[64][192] */
    s9_crazy_lut_channel_t ch[S9_CRAZY_LUT_CHANNELS];
    s9_lut_catalog_t catalog;
} s9_crazy_lut_mgr_t;

/* Global singleton accessed by AArch64 hook trampolines & menu UI */
extern s9_crazy_lut_mgr_t g_crazy_lut;

/* Backup-sync & reload guard callbacks invoked by 0x11C8C4950 & 0x11C9B1AD0 hooks. */
void s9_crazy_lut_sync_pre_c(void *src);
void s9_crazy_lut_sync_post_c(void *src);
void s9_crazy_lut_reload_post_c(void);

/* Reset runtime pointers/active flags on cold or warm boot (safe while hooks are active). */
void s9_crazy_lut_reset_runtime(s9_crazy_lut_mgr_t *mgr);

/*
 * Initialize manager using a 512 KiB permanent RAM block (S9_FW0210_CRAZY_LUT_BYTES).
 * Returns S9_OK on success or S9_ERR_INVALID_ARG if ram_bytes < S9_FW0210_CRAZY_LUT_BYTES.
 */
int s9_crazy_lut_init(s9_crazy_lut_mgr_t *mgr, void *ram_block, size_t ram_bytes);

/* Resolve effective camera slot (1..39) for channel ch (handles AUTO tracking). */
uint8_t s9_crazy_lut_effective_slot(const s9_crazy_lut_mgr_t *mgr, uint8_t ch);

/* Set channel target slot: 0 = AUTO, 1..39 = explicit slot. */
void s9_crazy_lut_set_target_slot(s9_crazy_lut_mgr_t *mgr, uint8_t ch, uint8_t slot);

/* Pack a parsed 3D LUT float cube into an immortal FW 0210 lut_obj_t (slot=0xFE, N=33). */
int s9_crazy_lut_pack_obj(s9_fw0210_lut_obj_t *obj, const float *src_rgb, uint32_t src_n, uint8_t gen);

/*
 * Parse a .cube/.cub/.vlt buffer in memory, resample to 33^3 u16 in scratch,
 * and atomically swap into channel ch's immortal RAM lut_obj_t.
 */
int s9_crazy_lut_load_from_memory(s9_crazy_lut_mgr_t *mgr,
                                  uint8_t ch,
                                  const uint8_t *file_bytes,
                                  size_t file_len,
                                  const char *filename,
                                  int32_t catalog_idx,
                                  void *scratch,
                                  size_t scratch_bytes);

/* Deactivate channel ch and restore camera's stock NAND LUT for that slot. */
void s9_crazy_lut_unload(s9_crazy_lut_mgr_t *mgr, uint8_t ch);

/* Find catalog index by case-insensitive filename; returns -1 if not found. */
int32_t s9_crazy_lut_find_by_filename(const s9_crazy_lut_mgr_t *mgr, const char *filename);

/*
 * Extract a supported LUT filename (.cube/.cub/.vlt) OR subdirectory name from a
 * 0x438-byte FW 0210 DFS_FindFirst entry (auto-handles ASCII and UTF-16LE, skips dotfiles).
 */
bool s9_crazy_lut_extract_dfs_entry(const uint8_t *entry_0x438,
                                    char *out_name,
                                    size_t out_cap,
                                    bool *out_is_dir);

/* Legacy wrapper: extract only supported LUT filenames (skips directories). */
bool s9_crazy_lut_extract_dfs_name(const uint8_t *entry_0x438,
                                   char *out_name,
                                   size_t out_cap);

/* Build full relative path under A:\LUTS\ for an entry in mgr->cur_dir. */
void s9_crazy_lut_build_entry_rel_path(const s9_crazy_lut_mgr_t *mgr,
                                       const s9_lut_entry_t *ent,
                                       char *out,
                                       size_t out_cap);

/* Check if an entry in mgr->cur_dir matches the currently active LUT on channel ch. */
bool s9_crazy_lut_entry_is_active(const s9_crazy_lut_mgr_t *mgr,
                                  uint8_t ch,
                                  const s9_lut_entry_t *ent);

/* Push into a subdirectory under mgr->cur_dir and rescan it via DFS_FindFirst. */
bool s9_crazy_lut_enter_dir(s9_crazy_lut_mgr_t *mgr,
                            const char *dir_name,
                            uint16_t cur_cursor,
                            uint16_t cur_scroll,
                            s9_venus_fs_ops_t *fs,
                            void *scratch,
                            size_t scratch_bytes);

/* Pop back to parent directory, restoring saved cursor/scroll and rescanning it. */
bool s9_crazy_lut_leave_dir(s9_crazy_lut_mgr_t *mgr,
                            uint16_t *out_cursor,
                            uint16_t *out_scroll,
                            s9_venus_fs_ops_t *fs,
                            void *scratch,
                            size_t scratch_bytes);

/* Favorites management (A:\LUTS\FAVORITE.TXT, 1 relative path per line) */
bool s9_crazy_lut_is_fav(const s9_crazy_lut_mgr_t *mgr, const char *rel_path);
bool s9_crazy_lut_entry_is_fav(const s9_crazy_lut_mgr_t *mgr, const s9_lut_entry_t *ent);
/* Toggle favorite in RAM: returns +1 if added, -1 if removed, 0 if invalid/full. */
int  s9_crazy_lut_fav_toggle(s9_crazy_lut_mgr_t *mgr, const char *rel_path);
/* Parse/serialize FAVORITE.TXT buffer (host-testable!) */
uint16_t s9_crazy_lut_fav_parse(s9_crazy_lut_mgr_t *mgr, const char *text, size_t len);
size_t   s9_crazy_lut_fav_format(const s9_crazy_lut_mgr_t *mgr, char *out, size_t out_cap);
/* Load/save A:\LUTS\FAVORITE.TXT on Venus SD card */
int  s9_crazy_lut_fav_load_sd(s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs, void *scratch, size_t scratch_bytes);
bool s9_crazy_lut_fav_save_sd(const s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs, void *scratch, size_t scratch_bytes);

/* Core hook dispatchers (unit-testable on host; called by AArch64 trampolines on camera) */
uint32_t s9_crazy_lut_dispatch_gen(s9_crazy_lut_mgr_t *mgr, uint32_t slot);
void *s9_crazy_lut_dispatch_load(s9_crazy_lut_mgr_t *mgr, uint32_t lut_type, uint32_t slot);

/* AArch64 trampoline C entry points (called from s9_venus_entry.S) */
uint32_t s9_crazy_lut_gen_hook_c(uint32_t slot);
void *s9_crazy_lut_load_hook_c(uint32_t lut_type, uint32_t slot);

/* Venus hardware operations (no-ops / stubs when built on host) */
bool s9_crazy_lut_install_hooks(void);
bool s9_crazy_lut_trigger_isp_refresh(void);
int  s9_crazy_lut_scan_sd(s9_crazy_lut_mgr_t *mgr,
                          s9_venus_fs_ops_t *fs,
                          void *scratch,
                          size_t scratch_bytes);
int  s9_crazy_lut_load_rel_path(s9_crazy_lut_mgr_t *mgr,
                                uint8_t ch,
                                const char *rel_path,
                                int32_t catalog_idx,
                                s9_venus_fs_ops_t *fs,
                                void *scratch,
                                size_t scratch_bytes);
int  s9_crazy_lut_load_from_sd(s9_crazy_lut_mgr_t *mgr,
                               uint8_t ch,
                               int32_t catalog_idx,
                               s9_venus_fs_ops_t *fs,
                               void *scratch,
                               size_t scratch_bytes);
void s9_crazy_lut_write_diag_log(const s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs);

#ifdef __cplusplus
}
#endif

#endif /* S9_CRAZY_LUT_H */
