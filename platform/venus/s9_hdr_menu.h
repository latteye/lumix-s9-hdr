#ifndef S9_HDR_MENU_H
#define S9_HDR_MENU_H

#include "s9hdr/s9hdr_fuse.h"
#include "s9hdr/s9hdr_io.h"
#include "s9_venus_fw0210.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* LUMIX S5M2 / G100D style in-camera Shooting Menu > HDR (2-page, 12 items) */
#define S9_HDR_MENU_ITEM_COUNT 12U

typedef enum s9_hdr_mode {
    S9_HDR_MODE_OFF  = 0,
    S9_HDR_MODE_AUTO = 1,
    S9_HDR_MODE_ON   = 2
} s9_hdr_mode_t;

typedef enum s9_hdr_ev_step {
    S9_HDR_EV_AUTO = 0, /* Auto-pick +/-1, +/-2, or +/-3 EV from EXIF / scene contrast */
    S9_HDR_EV_1    = 1, /* 3 shots: 0, -1, +1 EV */
    S9_HDR_EV_2    = 2, /* 3 shots: 0, -2, +2 EV */
    S9_HDR_EV_3    = 3  /* 3 shots: 0, -3, +3 EV */
} s9_hdr_ev_step_t;

typedef enum s9_hdr_align_pref {
    S9_HDR_ALIGN_OFF   = 0,
    S9_HDR_ALIGN_GYRO  = 1,
    S9_HDR_ALIGN_BLOCK = 2
} s9_hdr_align_pref_t;

typedef enum s9_hdr_wake_key {
    S9_WAKE_DEL   = 0, /* 1. 删除 (Single Delete press in Live View) */
    S9_WAKE_DEL_Q = 1, /* 2. 删除+Q (Default: Delete + Q chord, zero single-key conflict) */
    S9_WAKE_Q     = 2  /* 3. Q (Single Q press in Live View) */
} s9_hdr_wake_key_t;

typedef enum s9_hdr_key {
    S9_KEY_NONE  = 0,
    S9_KEY_MENU  = 1, /* Toggle HDR menu overlay */
    S9_KEY_UP    = 2,
    S9_KEY_DOWN  = 3,
    S9_KEY_LEFT  = 4,
    S9_KEY_RIGHT = 5,
    S9_KEY_OK    = 6,
    S9_KEY_QUICK = 7, /* HDR tab: OFF->AUTO->ON; LUT tab: switch LUT1/LUT2 */
    S9_KEY_BACK       = 8,  /* Close menu overlay (cancel & restore in LUT sidebar) */
    S9_KEY_LUT_NATIVE = 9,  /* Short-press LUT inside LUT sidebar: commit & open Panasonic native LUT UI */
    S9_KEY_OPEN_LUT   = 10, /* Long-press LUT: open Left Floating LUT Sidebar directly */
    S9_KEY_DIAL_L     = 11, /* Front/rear dial CCW: HDR value -1 / LUT page -10 */
    S9_KEY_DIAL_R     = 12, /* Front/rear dial CW:  HDR value +1 / LUT page +10 */
    S9_KEY_FAV_TOGGLE = 13  /* Long-press SET or Q in LUT sidebar: add/remove favorite */
} s9_hdr_key_t;

typedef enum s9_menu_tab {
    S9_MENU_TAB_HDR = 0,
    S9_MENU_TAB_LUT = 1
} s9_menu_tab_t;

typedef enum s9_hdr_busy_state {
    S9_HDR_IDLE       = 0,
    S9_HDR_FUSING     = 1,
    S9_HDR_DONE       = 2,
    S9_HDR_ERROR      = 3,
    S9_HDR_CLEAN_WARN = 4  /* HDR output committed, but >=1 original/LDB cleanup failed */
} s9_hdr_busy_state_t;

typedef struct s9_hdr_cfg {
    uint8_t mode;            /* s9_hdr_mode_t (default: S9_HDR_MODE_OFF for safe opt-in) */
    uint8_t ev_step;         /* s9_hdr_ev_step_t (default: S9_HDR_EV_AUTO) */
    uint8_t auto_aeb;        /* 1 = link HDR ON/OFF to 3-shot AEB, 0 = Off (default) */
    uint8_t align_pref;      /* s9_hdr_align_pref_t (default: S9_HDR_ALIGN_BLOCK) */
    uint8_t save_originals;  /* 1 = save originals as _EV1/_EV2/_EV3 (default), 0 = delete originals */
    uint8_t keep_rw2;        /* 1 = output HDR JPG + HDR RW2 (default), 0 = output HDR JPG only */
    uint8_t raw14_en;        /* 1 = unlock true 14-bit RAW in burst/AEB (default), 0 = stock */
    uint8_t deghost_level;   /* 0=Off, 1=Normal (default), 2=Strong */
    uint8_t shoulder_pct;    /* 35..90 (default: 65 -> 0.65) */
    uint8_t wake_key;        /* s9_hdr_wake_key_t (default: S9_WAKE_DEL_Q) */
    uint8_t fast_fuse;       /* 0 = Standard full-quality core (default), 1 = Fast synthesis */
    uint8_t ultra_hdr;       /* 0 = Off (SDR), 1 = Standard (2.5-3.2 EV), 2 = Strong (3.2 EV) */
} s9_hdr_cfg_t;

typedef struct s9_hdr_menu_state {
    s9_hdr_cfg_t cfg;
    bool menu_open;
    uint8_t cursor;           /* 0..12 */
    bool dirty;               /* true when cfg changed and should be saved to A:\S9HDR.CFG */
    uint8_t cfg_save_failed;  /* 1 when writing A:\S9HDR.CFG failed (e.g. write-protected SD) */
    bool fuse_now_requested;  /* latched true when user selects [FUSE LAST 3 SHOTS] + SET */
    bool aeb_learn_requested; /* latched true when user presses SET on Row 2 (AUTO AEB LINK) */
    uint8_t aeb_learn_state;  /* 0=uncalibrated (1-tap active), 1=step1 ok, 2=linked, 3=retry */
    s9_hdr_busy_state_t busy;
    uint8_t progress_pct;     /* 0..100 overall progress */
    uint8_t rw2_active;       /* 1 when RW2 HDR stage is part of current job */
    uint8_t jpg_active;       /* 1 when JPG HDR stage is part of current job */
    uint8_t rw2_pct;          /* 0..100 independent RW2 HDR progress bar */
    uint8_t jpg_pct;          /* 0..100 independent JPG HDR progress bar */
    bool auto_triggered;      /* true when live scene contrast exceeds Auto-HDR threshold */
    uint16_t dcf_folder;      /* live camera DCF folder (e.g. 102) */
    uint16_t dcf_filenum;     /* live camera DCF file number (e.g. 2999) */
    uint16_t last_out_num;    /* last fused output file number (0 if none yet) */

    /* Crazy LUTs (Bottom Floating Live-Preview Browser, Tab 1) & Multi-Level Dir state */
    uint8_t  active_tab;      /* s9_menu_tab_t: 0 = HDR, 1 = Crazy LUTs */
    bool     tab_focus;       /* true when D-pad cursor is on the left vertical tab rail (Tab 0) */
    uint8_t  lut_ch;          /* active browser channel (0 = single active LUT) */
    uint8_t  lut_status;      /* 0=idle, 1=loading, 2=applied/preview, 3=error, 4=fav_added, 5=fav_removed */
    uint8_t  lut_apply_ch;    /* channel requested for load/unload */
    uint16_t lut_cursor;      /* Root: 0=[收藏], 1=[OFF], 2..=entries; Subdir/Fav: 0..N-1 */
    uint16_t lut_scroll;      /* top visible row in 8-row large-font left sidebar */
    int32_t  lut_apply_idx;   /* -1 = unload/stock, >=0 = catalog idx, -2 = use lut_apply_rel_path */
    char     lut_apply_rel_path[192];  /* explicit relative path for favorites / cross-dir preview */
    bool     lut_apply_requested;      /* legacy/immediate apply request */
    bool     lut_preview_requested;    /* debounced live-preview on cursor movement */
    bool     lut_commit_requested;     /* SET / LUT confirmed highlighted LUT/OFF & closed sidebar */
    bool     lut_open_native_requested;/* Short-press LUT in sidebar: hand off to Panasonic native LUT UI */
    bool     lut_cancel_requested;     /* BACK cancelled preview -> restore pre-open snapshot */
    bool     lut_fav_save_requested;   /* Persist A:\LUTS\FAVORITE.TXT after add/remove */
    bool     lut_dir_enter_requested;  /* RIGHT/SET on [目录] -> push into lut_dir_target */
    bool     lut_dir_leave_requested;  /* LEFT in subdir -> pop to parent dir */
    bool     lut_rescan_requested;     /* Rescan current directory */
    char     lut_dir_target[64];       /* subdirectory name to enter (UTF-8) */
    bool     lut_snapshot_valid;       /* true while LUT browser holds pre-open LUT snapshot */
    uint8_t  lut_snap_was_active;      /* 1 if an SD LUT was active before opening browser */
    char     lut_snap_rel_path[192];   /* relative path under A:\LUTS\ to restore on cancel (UTF-8) */
} s9_hdr_menu_state_t;

/* Live-view / 0 EV histogram summary for smartphone-style Auto HDR trigger */
typedef struct s9_scene_meter {
    float clipped_highlight_pct; /* % of pixels >= 96% white_level */
    float crushed_shadow_pct;    /* % of pixels <= 2% dynamic range */
    float dynamic_range_ev;      /* Estimated p99.5 / p0.5 scene ratio in EV */
} s9_scene_meter_t;

/* Burst cleanup plan: guarantees only fused .RW2 + LUT .JPG remain when save_originals==0 */
#define S9_HDR_PATH_MAX 128U

typedef struct s9_burst_cleanup_plan {
    char temp_rw2_path[S9_HDR_PATH_MAX];
    char final_rw2_path[S9_HDR_PATH_MAX];
    char kept_lut_jpg_path[S9_HDR_PATH_MAX];
    char delete_paths[S9_MAX_BRACKET_FRAMES * 2U][S9_HDR_PATH_MAX];
    size_t delete_count;
} s9_burst_cleanup_plan_t;

void s9_hdr_cfg_default(s9_hdr_cfg_t *cfg);
void s9_hdr_menu_init(s9_hdr_menu_state_t *st);

/* Handle OSD key input; returns true if the OSD framebuffer needs redrawing */
bool s9_hdr_menu_handle_key(s9_hdr_menu_state_t *st, s9_hdr_key_t key);

/* Translate user menu settings into s9_fuse_config_t (always native V8 RW2 on-camera) */
void s9_hdr_cfg_to_fuse_config(const s9_hdr_cfg_t *cfg, s9_fuse_config_t *out_fuse);

/* Evaluate Auto-HDR trigger and recommended bracket EV step (1, 2, or 3 EV) */
bool s9_auto_hdr_should_trigger(const s9_hdr_cfg_t *cfg,
                                const s9_scene_meter_t *meter,
                                uint8_t *out_ev_step);

/* Persist/load A:\S9HDR.CFG binary record with magic + CRC-32 */
int s9_hdr_cfg_save(s9_io_t *io, const s9_hdr_cfg_t *cfg);
int s9_hdr_cfg_load(s9_io_t *io, s9_hdr_cfg_t *out_cfg);

/*
 * Build atomic cleanup plan for a bracketed AEB burst:
 * - ref_index is the 0 EV frame whose LUT-applied .JPG is kept and whose .RW2
 *   is replaced atomically by the fused HDR V8 .RW2.
 * - When save_originals == 0, all other bracket .RW2 and .JPG files are scheduled
 *   for deletion ONLY after fusion & header validation succeed.
 */
int s9_hdr_plan_burst_cleanup(const char *const *rw2_paths,
                              const char *const *jpg_paths,
                              size_t frame_count,
                              size_t ref_index,
                              bool save_originals,
                              s9_burst_cleanup_plan_t *out_plan);

/* Register optional full CJK external font (A:\S9FONT.BIN, "S9FT" v1) loaded into DRAM. */
void s9_hdr_osd_set_ext_font(const void *font_bin, size_t font_bytes);

/*
 * Render HUD badge + optional 12-item Shooting Menu > HDR onto a
 * 960x640 ARGB8888 Layer 0 framebuffer. Zero heap allocation, zero stdio dependency.
 */
void s9_hdr_osd_render(uint32_t *argb_fb,
                       uint32_t width,
                       uint32_t height,
                       const s9_hdr_menu_state_t *st);

/*
 * Fast dirty-rect update for the top-right live HUD pill ONLY (rows 18..47).
 * Avoids clearing/flushing the full 2.45 MiB 960x640 framebuffer on every
 * progress tick during HDR synthesis (~130x less memory traffic).
 */
void s9_hdr_osd_render_hud_only(uint32_t *argb_fb,
                                uint32_t width,
                                uint32_t height,
                                const s9_hdr_menu_state_t *st,
                                uint32_t *out_dirty_y0,
                                uint32_t *out_dirty_y1);

/*
 * Select the optimal 3-frame bracket trio [out_idx[0..2]] from `count` (>= 3)
 * candidate frames given their relative EXIF EVs and the user's selected
 * `ev_step` (S9_HDR_EV_AUTO / EV_1 / EV_2 / EV_3).
 * - For 5-shot 1EV AEB [0,-1,+1,-2,+2] with EV_2, picks [0, -2, +2].
 * - For 7-shot 1EV AEB [0,-1,+1,-2,+2,-3,+3] with EV_3, picks [0, -3, +3].
 * - When all candidate EXIF EVs are identical (untagged/manual), fills
 *   `out_manual_ev[0..2]` with {0, -step, +step} and sets `*out_use_manual_ev = true`.
 */
int s9_hdr_select_bracket_trio(const double *candidate_evs,
                               size_t count,
                               uint8_t ev_step,
                               size_t out_idx[3],
                               double out_manual_ev[3],
                               bool *out_use_manual_ev);

/*
 * Verify that 3 selected EV values form a genuine symmetric AEB trio
 * (each step >= 0.28 EV, total span >= 0.56 EV, and symmetric lower/upper steps).
 * Note: `configured_ev_step` selects which 3 frames to pick from 5/7-shot bursts in
 * `s9_hdr_select_bracket_trio`; any symmetric camera AEB step (+/-1/3 .. +/-3 EV) is valid.
 */
bool s9_hdr_validate_bracket_evs(const double evs[3], uint8_t configured_ev_step);

#ifdef __cplusplus
}
#endif

#endif /* S9_HDR_MENU_H */
