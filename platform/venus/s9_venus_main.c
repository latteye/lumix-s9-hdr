/*
 * DC-S9 FW 0210 In-Camera HDR Resident Plugin (S9HDR.DAT)
 *   - Interactive LUMIX S5M2 / G100D-style Shooting Menu > HDR overlay on OSD Layer 0
 *   - Hardware key-packet interception at P06 (0x11C9E6D90) with zero-leak release drain
 *   - Adjustable 3-shot EV spacing (AUTO / +/-1 EV / +/-2 EV / +/-3 EV)
 *   - Resident DCIM 3-shot V8 .RW2 bracket detector & live progress HUD + legacy MODE=FUSE
 */
#include "s9hdr/s9hdr.h"
#include "s9_hdr_menu.h"
#include "s9_crazy_lut.h"
#include "s9_venus_fw0210.h"
#include "s9_venus_io.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

extern void s9_venus_entry_job(void);
extern void s9_venus_entry_key_hook(void);
extern void s9_venus_entry_ui_job(void);
extern void s9_venus_entry_smp_job(void);
extern uint64_t s9_aarch64_read_cntvct(void);
extern uint64_t s9_aarch64_read_cntfrq(void);
extern void s9_aarch64_dcache_civac_range(const void *va, size_t bytes);
extern void s9_aarch64_patch_insn_u32(uint64_t addr, uint32_t insn);
extern void s9_freestanding_set_arena(void *base, size_t bytes);
extern void s9_freestanding_heap_reset(void);
extern size_t s9_freestanding_heap_capacity(void);

typedef int32_t (*fw_card_init_fn)(void);
typedef int32_t (*fw_job_post_fn)(void (*fn)(void), uint64_t a1, uint64_t a2, uint32_t *zero_u32);
typedef int32_t (*fw_cre_mpl_fn)(uint8_t *copy_0x28, const uint8_t *tmpl_0x28, uint32_t sz);
typedef int32_t (*fw_get_mpl_fn)(int32_t pool_id, uint32_t bytes, uint64_t *out_va, uint32_t zero);
typedef int32_t (*fw_osd_enable_fn)(uint32_t layer, uint32_t en);
typedef int32_t (*fw_osd_config_fn)(const s9_osd_layer_desc_t *desc, uint64_t cb);
typedef int32_t (*fw_osd_set_attr_fn)(uint32_t layer, uint32_t attr, uint32_t val, uint64_t cb);
typedef int32_t (*fw_osd_get_attr_fn)(uint32_t layer, uint32_t attr, uint8_t *out_val);
typedef int32_t (*fw_osd_set_buf_fn)(uint32_t layer, uint32_t fmt, uint64_t dma_buf, uint32_t stride, uint64_t cb);
typedef int32_t (*fw_osd_refresh_fn)(void);

/* ---------------- Plugin State & Static Buffers (all in .bss) ---------------- */

typedef struct s9_plugin_state {
    uint32_t magic;
    uint32_t tick_count;
    uint32_t wait_ticks;
    uint32_t job_state;      /* 0=IDLE, 1=POSTED, 2=BOOT_DONE */
    uint32_t post_retries;
    uint32_t job_zero_arg;
    uint32_t ui_zero_arg;
    volatile uint32_t boot_done;
    volatile uint32_t fuse_busy;
    volatile uint32_t ui_job_posted;
    volatile uint32_t ui_close_req;
    volatile uint32_t key_hook_installed;
    volatile uint8_t  shutter_held;
    volatile uint8_t  shutter_armed;
    uint8_t  shutter_idle_ticks;
    uint8_t  probe_retries;
    uint32_t wall_seconds;
    uint16_t dcf_base_folder;
    uint16_t dcf_base_num;
    uint16_t dcf_seen_num;
    uint16_t dcf_stable_ticks;
    uint32_t hud_hold_ticks;
    uint8_t  raw14_status;   /* 0=SKIP, 1=STOCK_12B, 2=ON_14B, 3=ERR */
    uint8_t  last_raw14_en;
    uint8_t  aeb_hw_state;   /* 0=UNLINKED, 1=SINGLE, 2=AEB_3F */
} s9_plugin_state_t;

typedef struct s9_osd_ctrl {
    bool pool_ready;
    bool is_open;
    int32_t pool_id;
    uint64_t fb_va;
    uint64_t fb_dma;
    uint8_t *fast_io_buf;
    size_t   fast_io_cap;
    uint8_t *fast_dma_buf;
    size_t   fast_dma_cap;
    uint8_t *crazy_lut_buf;
    size_t   crazy_lut_cap;
    uint8_t *ext_font_buf;
    size_t   ext_font_cap;
    uint8_t *ram_stage_buf;
    size_t   ram_stage_cap;
    uint8_t *smp_scratch_buf;
    size_t   smp_scratch_cap;
    uint8_t saved_attr[21];
    uint8_t saved_valid[21];
    bool    full_fb_dirty;
    uint32_t saved_ch0_grsa; /* Stock GC355 Live-View OSD GRSA saved before menu open */
    uint32_t saved_ch0_trig; /* Stock DISP1 Ch0 trigger state saved before menu open */
} s9_osd_ctrl_t;

#define S9_MAX_AEB_PATCHES 8U
typedef struct s9_aeb_patch {
    uint16_t off;        /* byte offset within [0x116527000 .. 0x11652B000) */
    uint8_t  val_single; /* camera Single-Shot / AEB=OFF value */
    uint8_t  val_aeb;    /* camera 3-Shot AEB=ON value */
} s9_aeb_patch_t;

/* Lock-free Cortex-A53 Core 1 helper slot (zero-deadlock atomic CAS state machine) */
typedef struct s9_venus_smp_slot {
    volatile uint32_t state;        /* 0=IDLE, 1=ARMED, 2=CLAIMED, 3=CANCELLED, 4=DONE */
    volatile uint32_t job_inflight; /* 0=idle, 1=RTOS worker queued/active */
    s9_smp_worker_fn  fn;
    void             *task_ctx;
    uint32_t          job_zero_arg;
} s9_venus_smp_slot_t;

/* Live BIS/Gyro angular-rate ring sampled during shutter half/full press */
#define S9_BIS_RING_CAP 128U
typedef struct s9_bis_sample {
    uint64_t tick;
    float    gx_dps;
    float    gy_dps;
} s9_bis_sample_t;

typedef struct s9_ram_stage_io {
    uint8_t *base;
    size_t   cap;
    size_t   len;
    size_t   pos;
    bool     overflow;
    bool     can_spill_sd;
    bool     spilled_sd;
} s9_ram_stage_io_t;

typedef struct s9_sd_cfg {
    bool mode_fuse;
    bool mode_menu;
    bool mode_check;
    bool force_fuse;
    bool rolloff;
    bool deghost;
    bool align;
    char in_path[3][96];
    char out_path[96];
    char lut_file[S9_CRAZY_LUT_CHANNELS][S9_CRAZY_LUT_REL_PATH_MAX];
    uint8_t lut_slot[S9_CRAZY_LUT_CHANNELS];
} s9_sd_cfg_t;

typedef struct s9_cand_meta {
    uint8_t has_ev;
    uint8_t has_exp_mode;
    uint8_t exp_mode;       /* EXIF 0xA402: 0=Auto, 1=Manual, 2=Auto bracket */
    uint8_t has_mn_bracket;
    uint16_t mn_bracket;    /* Panasonic MakerNote 0x0045: >0 when AEB active */
    uint8_t has_seq;
    uint16_t seq_num;       /* Panasonic MakerNote 0x002B: burst index 1..N */
    uint8_t has_time_ms;
    int64_t time_ms;        /* EXIF 0x9003 + 0x9291 capture time in ms */
} s9_cand_meta_t;

static s9_plugin_state_t g_state;
static s9_osd_ctrl_t g_osd;
static s9_hdr_menu_state_t g_menu;
static s9_sd_cfg_t g_cfg;
static s9_venus_fs_ops_t g_fs_ops;
static s9_venus_io_stats_t g_io_stats;
static s9_venus_file_ctx_t g_in_ctx[3];
static s9_venus_seq_writer_t g_out_ctx;
static s9_venus_seq_writer_t g_scratch_w_ctx;
static s9_io_t g_scratch_w_io;
static s9_venus_file_ctx_t g_scratch_r_ctx;
static s9_io_t g_in_io[3];
static s9_io_t g_out_io;

/* Lock-free key event ring & release-edge swallow state for P06 hook */
#define S9_KEY_RING_CAP 16U
static volatile uint8_t g_key_ring[S9_KEY_RING_CAP];
static volatile uint32_t g_key_head;
static volatile uint32_t g_key_tail;
static volatile uint8_t g_ui_hook_open;
static uint32_t g_drain_b[3];
static uint8_t  g_wake_key_held;
/* Physical LUT button short-press (100% native Panasonic LUT menu) vs long-press (>=350ms -> Crazy LUTs 1024) */
static volatile uint8_t  g_lut_hold_state; /* 0=idle, 1=measuring physical LUT press */
static volatile uint64_t g_lut_press_t0;
static uint32_t g_lut_press_pkt[S9_HWKEY_PKT_BYTES / 4u];
static uint32_t g_lut_handoff_pkt[S9_HWKEY_PKT_BYTES / 4u];
/* Long-press SET (>=450ms) inside LUT sidebar toggles favorite without closing menu */
static volatile uint8_t  g_set_hold_state; /* 0=idle, 1=measuring, 2=fav toggled (drain release) */
static volatile uint64_t g_set_press_t0;
#define S9_LUT_LONG_PRESS_MS 350ULL
#define S9_SET_LONG_PRESS_MS 450ULL
typedef void (*fw_key_dispatch_fn)(uint32_t no_free_flag, uint32_t *pkt);

/* Static .bss scratch for OSD descriptor, RTOS pool template, and DCIM scanning */
static s9_osd_layer_desc_t g_osd_desc __attribute__((aligned(16)));
static uint8_t g_mpl_copy[0x28] __attribute__((aligned(16)));
static uint8_t g_mpl_tmpl[0x28] __attribute__((aligned(16)));
static uint8_t g_probe_fobj[64] __attribute__((aligned(64)));
static s9_ram_stage_io_t g_ram_stage;
static s9_ram_stage_io_t g_jpg_in_ram[3];
static char g_tmp_rw2_path[64];
static char g_tmp_jpg_path[64];
static uint32_t g_rename_fallbacks;
static uint32_t g_jpg_preloaded_cnt;
static uint64_t g_del_bak_ticks;
static uint64_t g_del_dcf_ticks;
static uint64_t g_dcf_cmt_ticks;
static char g_probe_path[64];
static char g_cand_rw2[8][64];
static char g_cand_jpg[8][64];
static uint8_t g_cand_has_rw2[8];
static uint8_t g_cand_has_jpg[8];
static char g_cand_prefix[8];
static uint16_t g_cand_nums[8];
static double g_cand_evs[8];
static s9_cand_meta_t g_cand_meta[8];
static double g_manual_evs[3];
static char g_live_rw2_in[3][96];
static char g_live_jpg_in[3][96];
static char g_live_rw2_out[96];
static char g_live_jpg_out[96];
static char g_ev_bak_path[96];
static char g_bak_orig[6][96];
static char g_bak_dst[6][96];
static s9_rw2_reader_t g_probe_rdr;
static s9_jpeg_exif_t g_probe_jexif;
static s9_jpeg_fuse_stats_t g_jpeg_stats;
static s9_venus_smp_slot_t g_smp_slot;
static s9_bis_sample_t g_bis_ring[S9_BIS_RING_CAP];
static uint32_t g_bis_head;
static uint32_t g_bis_count;
static uint64_t g_bis_last_tick;
static s9_align_offset_t g_gyro_priors[3];
static bool g_dcim_batch_active;
static s9_aeb_patch_t g_aeb_map[S9_MAX_AEB_PATCHES];
static uint8_t g_aeb_map_count;
static uint8_t g_aeb_snap_valid;

/* Dedicated 64-byte-aligned .bss DMA buffers (never DMA into stack or heap metadata!) */
static uint8_t g_dma_read_buf[32768] __attribute__((aligned(64)));
static uint8_t g_io_chunk_buf[16384] __attribute__((aligned(64)));
static char g_cfg_buf[1024] __attribute__((aligned(64)));
static char g_log_buf[2048] __attribute__((aligned(64)));
static uint64_t g_fuse_t0;

/* Compact scratch buffers for the in-memory V8 self-test (in .bss, not stack) */
static uint8_t g_st_in_buf[3][4096];
static uint16_t g_st_pix[3][16 * 8];
static uint8_t g_st_strip[2][1024];

/* ---------------- Minimal Zero-Libc Text Formatter ---------------- */

typedef struct str_buf {
    char *dst;
    size_t cap;
    size_t len;
} str_buf_t;

static void sb_init(str_buf_t *sb, char *dst, size_t cap) {
    sb->dst = dst;
    sb->cap = cap;
    sb->len = 0;
    if (cap > 0) dst[0] = '\0';
}

static void sb_ch(str_buf_t *sb, char c) {
    if (sb->len + 1u < sb->cap) {
        sb->dst[sb->len++] = c;
        sb->dst[sb->len] = '\0';
    }
}

static __attribute__((noinline)) void sb_str(str_buf_t *sb, const char *s) {
    while (s && *s) {
        sb_ch(sb, *s++);
    }
}

static __attribute__((noinline)) void sb_u64(str_buf_t *sb, uint64_t v) {
    char tmp[24];
    int n = 0;
    if (v == 0u) {
        sb_ch(sb, '0');
        return;
    }
    while (v > 0u && n < 24) {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0) {
        sb_ch(sb, tmp[--n]);
    }
}

static __attribute__((noinline)) void sb_i64(str_buf_t *sb, int64_t v) {
    if (v < 0) {
        sb_ch(sb, '-');
        sb_u64(sb, (uint64_t)(-(v + 1)) + 1u);
    } else {
        sb_u64(sb, (uint64_t)v);
    }
}

static __attribute__((noinline)) void sb_hex64(str_buf_t *sb, uint64_t v, int digits) {
    static const char hx[] = "0123456789ABCDEF";
    sb_str(sb, "0x");
    for (int i = digits - 1; i >= 0; --i) {
        sb_ch(sb, hx[(v >> (i * 4)) & 0xFu]);
    }
}

/* Format fixed-point value * 100 (e.g., -200 -> "-2.00") */
static void sb_fixed100(str_buf_t *sb, int64_t scaled) {
    if (scaled < 0) {
        sb_ch(sb, '-');
        scaled = -scaled;
    }
    sb_u64(sb, (uint64_t)(scaled / 100));
    sb_ch(sb, '.');
    uint64_t frac = (uint64_t)(scaled % 100);
    sb_ch(sb, (char)('0' + (frac / 10u)));
    sb_ch(sb, (char)('0' + (frac % 10u)));
}

/* ---------------- Config Parser (A:\S9HDR.CFG) ---------------- */

static void copy_str_trim(char *dst, size_t cap, const char *src, size_t len) {
    while (len > 0 && (*src == ' ' || *src == '\t')) {
        src++;
        len--;
    }
    while (len > 0 && (src[len - 1] == ' ' || src[len - 1] == '\t' ||
                       src[len - 1] == '\r' || src[len - 1] == '\n')) {
        len--;
    }
    if (len >= cap) len = cap - 1u;
    memcpy(dst, src, len);
    dst[len] = '\0';
}

static bool key_eq(const char *s, size_t len, const char *lit) {
    size_t llen = strlen(lit);
    if (len != llen) return false;
    for (size_t i = 0; i < len; ++i) {
        char c = s[i];
        if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
        if (c != lit[i]) return false;
    }
    return true;
}

static int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static void sb_hex_raw(str_buf_t *sb, uint32_t v, int digits) {
    static const char hx[] = "0123456789ABCDEF";
    for (int i = digits - 1; i >= 0; --i) {
        sb_ch(sb, hx[(v >> (i * 4)) & 0xFu]);
    }
}

/* Parse AEB_MAP=OOOO:SS:AA,OOOO:SS:AA (offsets within 0x116527000..0x11652AFFF) */
static void parse_aeb_map_str(const char *s) {
    g_aeb_map_count = 0u;
    while (*s && g_aeb_map_count < S9_MAX_AEB_PATCHES) {
        while (*s == ' ' || *s == ',') s++;
        if (!*s) break;
        uint32_t off = 0u;
        int d = 0;
        while ((d = hex_nibble(*s)) >= 0) { off = (off << 4) | (uint32_t)d; s++; }
        if (*s != ':' || off >= S9_FW0210_MENU_STATE_BYTES) break;
        s++;
        uint32_t vs = 0u;
        while ((d = hex_nibble(*s)) >= 0) { vs = (vs << 4) | (uint32_t)d; s++; }
        if (*s != ':' || vs > 0xFFu) break;
        s++;
        uint32_t va = 0u;
        int nd = 0;
        while ((d = hex_nibble(*s)) >= 0) { va = (va << 4) | (uint32_t)d; s++; nd++; }
        if (nd == 0 || va > 0xFFu) break;
        g_aeb_map[g_aeb_map_count].off        = (uint16_t)off;
        g_aeb_map[g_aeb_map_count].val_single = (uint8_t)vs;
        g_aeb_map[g_aeb_map_count].val_aeb    = (uint8_t)va;
        g_aeb_map_count += 1u;
    }
    if (g_aeb_map_count > 0u) {
        g_menu.aeb_learn_state = 2u;
    }
}

static uint32_t parse_u32_str(const char *s) {
    uint32_t v = 0u;
    while (*s >= '0' && *s <= '9') {
        v = v * 10u + (uint32_t)(*s - '0');
        s++;
    }
    return v;
}

static void cfg_set_defaults(s9_sd_cfg_t *c) {
    memset(c, 0, sizeof(*c));
    c->mode_fuse = false;
    c->mode_menu = true;
    c->force_fuse = false;
    c->rolloff = true;
    c->deghost = true;
    c->align = true;
    copy_str_trim(c->in_path[0], sizeof(c->in_path[0]), "A:\\S9HDR_IN\\1.RW2", 17);
    copy_str_trim(c->in_path[1], sizeof(c->in_path[1]), "A:\\S9HDR_IN\\2.RW2", 17);
    copy_str_trim(c->in_path[2], sizeof(c->in_path[2]), "A:\\S9HDR_IN\\3.RW2", 17);
    copy_str_trim(c->out_path,   sizeof(c->out_path),   "A:\\S9HDR_OUT.RW2",  16);
}

static void cfg_parse(s9_sd_cfg_t *c, s9_hdr_cfg_t *mc, const char *text, size_t len) {
    size_t pos = 0;
    while (pos < len) {
        size_t line_start = pos;
        while (pos < len && text[pos] != '\n') pos++;
        size_t line_len = pos - line_start;
        if (pos < len && text[pos] == '\n') pos++;

        const char *ln = text + line_start;
        while (line_len > 0 && (*ln == ' ' || *ln == '\t')) { ln++; line_len--; }
        if (line_len == 0 || ln[0] == '#' || ln[0] == ';') continue;

        size_t eq = 0;
        while (eq < line_len && ln[eq] != '=') eq++;
        if (eq == 0 || eq >= line_len) continue;

        size_t klen = eq;
        while (klen > 0 && (ln[klen - 1] == ' ' || ln[klen - 1] == '\t')) klen--;
        const char *val = ln + eq + 1u;
        size_t vlen = line_len - eq - 1u;
        char vbuf[96];
        copy_str_trim(vbuf, sizeof(vbuf), val, vlen);
        size_t vb_len = strlen(vbuf);

        if (key_eq(ln, klen, "MODE")) {
            c->mode_fuse  = key_eq(vbuf, vb_len, "FUSE");
            c->mode_check = key_eq(vbuf, vb_len, "CHECK");
            c->mode_menu  = !c->mode_fuse && !c->mode_check;
        } else if (key_eq(ln, klen, "FORCE_FUSE")) {
            c->force_fuse = (vbuf[0] == '1');
        } else if (key_eq(ln, klen, "IN1") && vbuf[0]) {
            copy_str_trim(c->in_path[0], sizeof(c->in_path[0]), vbuf, vb_len);
        } else if (key_eq(ln, klen, "IN2") && vbuf[0]) {
            copy_str_trim(c->in_path[1], sizeof(c->in_path[1]), vbuf, vb_len);
        } else if (key_eq(ln, klen, "IN3") && vbuf[0]) {
            copy_str_trim(c->in_path[2], sizeof(c->in_path[2]), vbuf, vb_len);
        } else if (key_eq(ln, klen, "OUT") && vbuf[0]) {
            copy_str_trim(c->out_path, sizeof(c->out_path), vbuf, vb_len);
        } else if (key_eq(ln, klen, "ROLLOFF")) {
            c->rolloff = (vbuf[0] != '0');
        } else if (key_eq(ln, klen, "DEGHOST")) {
            c->deghost = (vbuf[0] != '0');
            if (mc) mc->deghost_level = c->deghost ? 1u : 0u;
        } else if (key_eq(ln, klen, "ALIGN")) {
            c->align = (vbuf[0] != '0');
            if (mc) mc->align_pref = c->align ? (uint8_t)S9_HDR_ALIGN_BLOCK : (uint8_t)S9_HDR_ALIGN_OFF;
        } else if (mc && key_eq(ln, klen, "HDR_MODE")) {
            if (key_eq(vbuf, vb_len, "OFF") || key_eq(vbuf, vb_len, "0")) mc->mode = (uint8_t)S9_HDR_MODE_OFF;
            else if (key_eq(vbuf, vb_len, "ON") || key_eq(vbuf, vb_len, "2")) mc->mode = (uint8_t)S9_HDR_MODE_ON;
            else mc->mode = (uint8_t)S9_HDR_MODE_AUTO;
        } else if (mc && key_eq(ln, klen, "EV_STEP")) {
            if (key_eq(vbuf, vb_len, "1") || key_eq(vbuf, vb_len, "+/-1")) mc->ev_step = (uint8_t)S9_HDR_EV_1;
            else if (key_eq(vbuf, vb_len, "2") || key_eq(vbuf, vb_len, "+/-2")) mc->ev_step = (uint8_t)S9_HDR_EV_2;
            else if (key_eq(vbuf, vb_len, "3") || key_eq(vbuf, vb_len, "+/-3")) mc->ev_step = (uint8_t)S9_HDR_EV_3;
            else mc->ev_step = (uint8_t)S9_HDR_EV_AUTO;
        } else if (mc && key_eq(ln, klen, "ALIGN_MODE")) {
            if (key_eq(vbuf, vb_len, "OFF") || key_eq(vbuf, vb_len, "0")) mc->align_pref = (uint8_t)S9_HDR_ALIGN_OFF;
            else if (key_eq(vbuf, vb_len, "GYRO") || key_eq(vbuf, vb_len, "1")) mc->align_pref = (uint8_t)S9_HDR_ALIGN_GYRO;
            else mc->align_pref = (uint8_t)S9_HDR_ALIGN_BLOCK;
        } else if (mc && key_eq(ln, klen, "SAVE_ORIGINALS")) {
            mc->save_originals = (vbuf[0] == '1' || key_eq(vbuf, vb_len, "ON")) ? 1u : 0u;
        } else if (mc && key_eq(ln, klen, "KEEP_RW2")) {
            mc->keep_rw2 = (vbuf[0] == '0' || key_eq(vbuf, vb_len, "OFF")) ? 0u : 1u;
        } else if (mc && key_eq(ln, klen, "RAW14")) {
            mc->raw14_en = (vbuf[0] == '0' || key_eq(vbuf, vb_len, "OFF")) ? 0u : 1u;
        } else if (mc && key_eq(ln, klen, "AUTO_AEB")) {
            mc->auto_aeb = (vbuf[0] == '0' || key_eq(vbuf, vb_len, "OFF")) ? 0u : 1u;
        } else if (key_eq(ln, klen, "AEB_MAP")) {
            parse_aeb_map_str(vbuf);
        } else if (mc && key_eq(ln, klen, "DEGHOST_LEVEL")) {
            uint32_t lv = parse_u32_str(vbuf);
            mc->deghost_level = (lv <= 2u) ? (uint8_t)lv : 1u;
        } else if (mc && key_eq(ln, klen, "WAKE_KEY")) {
            if (key_eq(vbuf, vb_len, "DEL") || key_eq(vbuf, vb_len, "HOLD_DEL") || key_eq(vbuf, vb_len, "0")) {
                mc->wake_key = (uint8_t)S9_WAKE_DEL;
            } else if (key_eq(vbuf, vb_len, "Q") || key_eq(vbuf, vb_len, "2")) {
                mc->wake_key = (uint8_t)S9_WAKE_Q;
            } else {
                mc->wake_key = (uint8_t)S9_WAKE_DEL_Q; /* Default: 删除+Q */
            }
        } else if (mc && key_eq(ln, klen, "FAST_FUSE")) {
            mc->fast_fuse = (vbuf[0] == '1' || key_eq(vbuf, vb_len, "ON")) ? 1u : 0u;
        } else if (mc && key_eq(ln, klen, "ULTRA_HDR")) {
            if (vbuf[0] == '2' || key_eq(vbuf, vb_len, "STRONG")) mc->ultra_hdr = 2u;
            else if (vbuf[0] == '1' || key_eq(vbuf, vb_len, "ON")) mc->ultra_hdr = 1u;
            else mc->ultra_hdr = 0u;
        } else if (key_eq(ln, klen, "LUT1_FILE")) {
            copy_str_trim(c->lut_file[0], sizeof(c->lut_file[0]), vbuf, vb_len);
        } else if (key_eq(ln, klen, "LUT2_FILE")) {
            copy_str_trim(c->lut_file[1], sizeof(c->lut_file[1]), vbuf, vb_len);
        } else if (key_eq(ln, klen, "LUT1_SLOT")) {
            uint32_t sl = (key_eq(vbuf, vb_len, "AUTO")) ? 0u : parse_u32_str(vbuf);
            c->lut_slot[0] = (sl <= S9_CRAZY_LUT_MAX_USER_SLOT) ? (uint8_t)sl : 0u;
        } else if (key_eq(ln, klen, "LUT2_SLOT")) {
            uint32_t sl = (key_eq(vbuf, vb_len, "AUTO")) ? 0u : parse_u32_str(vbuf);
            c->lut_slot[1] = (sl <= S9_CRAZY_LUT_MAX_USER_SLOT) ? (uint8_t)sl : 0u;
        }
    }
}

static bool save_cfg_to_sd(void) {
    if (!g_fs_ops.write_file) {
        g_menu.cfg_save_failed = true;
        return false;
    }
    static const char *const mode_s[3] = {"OFF", "AUTO", "ON"};
    static const char *const ev_s[4]   = {"AUTO", "1", "2", "3"};
    static const char *const aln_s[3]  = {"OFF", "GYRO", "BLOCK"};
    static const char *const wk_s[3]   = {"DEL", "DEL_Q", "Q"};

    str_buf_t sb;
    sb_init(&sb, g_cfg_buf, sizeof(g_cfg_buf));
    sb_str(&sb, "# LUMIX DC-S9 In-Camera HDR Configuration (FW 0210)\r\n");
    sb_str(&sb, "MODE=MENU\r\n");
    sb_str(&sb, "HDR_MODE="); sb_str(&sb, mode_s[g_menu.cfg.mode % 3u]); sb_str(&sb, "\r\n");
    sb_str(&sb, "EV_STEP="); sb_str(&sb, ev_s[g_menu.cfg.ev_step % 4u]); sb_str(&sb, "\r\n");
    sb_str(&sb, "AUTO_AEB="); sb_u64(&sb, g_menu.cfg.auto_aeb ? 1u : 0u); sb_str(&sb, "\r\n");
    sb_str(&sb, "RAW14="); sb_u64(&sb, g_menu.cfg.raw14_en ? 1u : 0u); sb_str(&sb, "\r\n");
    if (g_aeb_map_count > 0u) {
        sb_str(&sb, "AEB_MAP=");
        for (uint8_t i = 0u; i < g_aeb_map_count; ++i) {
            if (i > 0u) sb_ch(&sb, ',');
            sb_hex_raw(&sb, g_aeb_map[i].off, 4);
            sb_ch(&sb, ':');
            sb_hex_raw(&sb, g_aeb_map[i].val_single, 2);
            sb_ch(&sb, ':');
            sb_hex_raw(&sb, g_aeb_map[i].val_aeb, 2);
        }
        sb_str(&sb, "\r\n");
    }
    sb_str(&sb, "ALIGN_MODE="); sb_str(&sb, aln_s[g_menu.cfg.align_pref % 3u]); sb_str(&sb, "\r\n");
    sb_str(&sb, "KEEP_RW2="); sb_u64(&sb, g_menu.cfg.keep_rw2 ? 1u : 0u); sb_str(&sb, "\r\n");
    sb_str(&sb, "SAVE_ORIGINALS="); sb_u64(&sb, g_menu.cfg.save_originals ? 1u : 0u); sb_str(&sb, "\r\n");
    sb_str(&sb, "DEGHOST_LEVEL="); sb_u64(&sb, g_menu.cfg.deghost_level % 3u); sb_str(&sb, "\r\n");
    sb_str(&sb, "WAKE_KEY="); sb_str(&sb, wk_s[g_menu.cfg.wake_key % 3u]); sb_str(&sb, "\r\n");
    sb_str(&sb, "FAST_FUSE="); sb_u64(&sb, g_menu.cfg.fast_fuse ? 1u : 0u); sb_str(&sb, "\r\n");
    sb_str(&sb, "ULTRA_HDR="); sb_u64(&sb, (uint64_t)(g_menu.cfg.ultra_hdr % 3u)); sb_str(&sb, "\r\n");
    sb_str(&sb, "LUT1_SLOT=");
    if (g_crazy_lut.ch[0].target_slot == 0u) sb_str(&sb, "AUTO");
    else sb_u64(&sb, g_crazy_lut.ch[0].target_slot);
    sb_str(&sb, "\r\n");
    sb_str(&sb, "LUT1_FILE=");
    if (g_crazy_lut.ch[0].active) sb_str(&sb, g_crazy_lut.ch[0].active_rel_path);
    sb_str(&sb, "\r\n");
    sb_str(&sb, "LUT2_SLOT=");
    if (g_crazy_lut.ch[1].target_slot == 0u) sb_str(&sb, "AUTO");
    else sb_u64(&sb, g_crazy_lut.ch[1].target_slot);
    sb_str(&sb, "\r\n");
    sb_str(&sb, "LUT2_FILE=");
    if (g_crazy_lut.ch[1].active) sb_str(&sb, g_crazy_lut.ch[1].active_rel_path);
    sb_str(&sb, "\r\n");
    sb_str(&sb, "ROLLOFF="); sb_u64(&sb, g_cfg.rolloff ? 1u : 0u); sb_str(&sb, "\r\n");
    sb_str(&sb, "IN1="); sb_str(&sb, g_cfg.in_path[0]); sb_str(&sb, "\r\n");
    sb_str(&sb, "IN2="); sb_str(&sb, g_cfg.in_path[1]); sb_str(&sb, "\r\n");
    sb_str(&sb, "IN3="); sb_str(&sb, g_cfg.in_path[2]); sb_str(&sb, "\r\n");
    sb_str(&sb, "OUT="); sb_str(&sb, g_cfg.out_path); sb_str(&sb, "\r\n");
    int32_t wr = g_fs_ops.write_file(NULL, "A:\\S9HDR.CFG", sb.dst, (uint32_t)sb.len);
    if (wr < 0 || (size_t)wr != sb.len) {
        g_menu.cfg_save_failed = true;
        return false;
    }
    g_menu.dirty = false;
    g_menu.cfg_save_failed = false;
    return true;
}

/* ---------------- Compact In-Memory V8 Self-Test ---------------- */

static void wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}
static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

typedef struct st_bw {
    uint8_t *buf;
    size_t cap;
    size_t pos;
    uint64_t acc;
    int bits;
    uint32_t total_bits;
} st_bw_t;

static uint8_t st_bitrev8(uint8_t b) {
    b = (uint8_t)(((b & 0xF0u) >> 4) | ((b & 0x0Fu) << 4));
    b = (uint8_t)(((b & 0xCCu) >> 2) | ((b & 0x33u) << 2));
    return (uint8_t)(((b & 0xAAu) >> 1) | ((b & 0x55u) << 1));
}

static void st_bw_put(st_bw_t *bw, uint32_t val, int nbits) {
    bw->acc = (bw->acc << nbits) | ((uint64_t)val & ((1ull << nbits) - 1ull));
    bw->bits += nbits;
    bw->total_bits += (uint32_t)nbits;
    while (bw->bits >= 8) {
        bw->bits -= 8;
        if (bw->pos < bw->cap) bw->buf[bw->pos++] = st_bitrev8((uint8_t)((bw->acc >> bw->bits) & 0xFFu));
    }
}

static void st_put_diff(st_bw_t *bw, int32_t diff, const uint16_t *sl, const uint16_t *sc) {
    uint32_t ad = (diff < 0) ? (uint32_t)(-diff) : (uint32_t)diff;
    int cat = 0;
    uint32_t tmp = ad;
    while (tmp > 0u) { cat++; tmp >>= 1; }
    st_bw_put(bw, sc[cat], sl[cat]);
    if (cat > 0) {
        uint32_t mag = (diff < 0) ? ((1u << cat) - 1u - ad) : ad;
        st_bw_put(bw, mag, cat);
    }
}

static uint32_t build_selftest_v8(uint8_t *dst, size_t cap, const uint16_t *pix) {
    static const uint16_t sl[17] = {6, 7, 6, 5, 4, 3, 3, 2, 3, 3, 4, 5, 6, 8, 8, 12, 12};
    static const uint16_t sc[17] = {62, 126, 61, 28, 12, 4, 2, 0, 3, 5, 13, 29, 60, 254, 255, 4094, 4095};
    const uint32_t w = 16, h = 8;
    const uint32_t sw[2] = {8, 8};
    const uint32_t sx[2] = {0, 8};
    uint32_t nb[2] = {0, 0}, nby[2] = {0, 0};

    for (int s = 0; s < 2; ++s) {
        st_bw_t bw;
        memset(&bw, 0, sizeof(bw));
        bw.buf = g_st_strip[s];
        bw.cap = sizeof(g_st_strip[s]);
        uint16_t pred[4] = {0, 0, 0, 0};
        for (uint32_t y = 0; y < h; y += 2u) {
            uint16_t fp[4] = {0, 0, 0, 0};
            for (uint32_t bx = 0; bx < sw[s] / 2u; ++bx) {
                uint32_t x0 = sx[s] + bx * 2u;
                uint16_t v[4] = {
                    pix[(y + 0u) * w + (x0 + 0u)],
                    pix[(y + 1u) * w + (x0 + 0u)],
                    pix[(y + 0u) * w + (x0 + 1u)],
                    pix[(y + 1u) * w + (x0 + 1u)]
                };
                for (int k = 0; k < 4; ++k) {
                    st_put_diff(&bw, (int32_t)v[k] - (int32_t)pred[k], sl, sc);
                    pred[k] = v[k];
                }
                if (bx == 0) memcpy(fp, pred, sizeof(fp));
            }
            memcpy(pred, fp, sizeof(pred));
        }
        if (bw.bits > 0 && bw.pos < bw.cap) {
            bw.buf[bw.pos++] = st_bitrev8((uint8_t)((bw.acc << (8 - bw.bits)) & 0xFFu));
        }
        nb[s] = bw.total_bits;
        nby[s] = (uint32_t)bw.pos;
    }

    memset(dst, 0, cap);
    dst[0] = 'I'; dst[1] = 'I';
    wr16(dst + 2, 0x0055u);
    wr32(dst + 4, 8u);
    const uint32_t o_huf = 0x0200u, o_44 = 0x0260u, o_45 = 0x0280u, o_46 = 0x02A0u;
    const uint32_t o_47 = 0x02C0u, o_48 = 0x02E0u, o_64 = 0x0300u, o_r0 = 0x0400u;
    const uint32_t o_r1 = (o_r0 + nby[0] + 31u) & ~31u;
    const uint32_t tot  = (o_r1 + nby[1] + 1023u) & ~1023u;
    if (tot > cap) return 0;

    wr16(dst + o_huf, 17u);
    for (int i = 0; i < 17; ++i) {
        wr16(dst + o_huf + 2 + i * 4, sl[i]);
        wr16(dst + o_huf + 4 + i * 4, sc[i]);
    }
    wr16(dst + o_44, 2u); wr32(dst + o_44 + 2, o_r0);  wr32(dst + o_44 + 6, o_r1);
    wr16(dst + o_45, 2u); wr32(dst + o_45 + 2, sx[0]); wr32(dst + o_45 + 6, sx[1]);
    wr16(dst + o_46, 2u); wr32(dst + o_46 + 2, nb[0]); wr32(dst + o_46 + 6, nb[1]);
    wr16(dst + o_47, 2u); wr16(dst + o_47 + 2, (uint16_t)sw[0]); wr16(dst + o_47 + 4, (uint16_t)sw[1]);
    wr16(dst + o_48, 2u); wr16(dst + o_48 + 2, (uint16_t)h);     wr16(dst + o_48 + 4, (uint16_t)h);
    wr16(dst + o_64, 1u); wr16(dst + o_64 + 2, 0x0122u); wr16(dst + o_64 + 4, 4u);
    wr32(dst + o_64 + 6, 1u); wr32(dst + o_64 + 10, tot);
    memcpy(dst + o_r0, g_st_strip[0], nby[0]);
    memcpy(dst + o_r1, g_st_strip[1], nby[1]);

    struct { uint16_t tag, type; uint32_t cnt, val; } ents[] = {
        {0x0002, 3, 1, w},     {0x0003, 3, 1, h},
        {0x0004, 3, 1, 2},     {0x0005, 3, 1, 2},
        {0x0006, 3, 1, h - 2}, {0x0007, 3, 1, w - 2},
        {0x0009, 3, 1, 1},     {0x000A, 3, 1, 14},
        {0x001C, 3, 1, 512},   {0x001D, 3, 1, 512}, {0x001E, 3, 1, 512},
        {0x002D, 3, 1, 8},     {0x0040, 7, 70, o_huf},
        {0x0042, 3, 1, 2},     {0x0043, 3, 1, 1},
        {0x0044, 7, 10, o_44}, {0x0045, 7, 10, o_45}, {0x0046, 7, 10, o_46},
        {0x0047, 7, 6,  o_47}, {0x0048, 7, 6,  o_48},
        {0x0064, 4, 1,  o_64}, {0x0118, 4, 1,  o_r0}
    };
    uint16_t ne = (uint16_t)(sizeof(ents) / sizeof(ents[0]));
    wr16(dst + 8, ne);
    for (uint16_t i = 0; i < ne; ++i) {
        uint8_t *e = dst + 10 + i * 12;
        wr16(e + 0, ents[i].tag); wr16(e + 2, ents[i].type);
        wr32(e + 4, ents[i].cnt); wr32(e + 8, ents[i].val);
    }
    return tot;
}

static s9_fuse_config_t g_fuse_cfg;
static s9_fuse_stats_t g_fuse_stats;
static s9_rw2_reader_t g_st_rdr;
static s9_mem_io_state_t g_st_in_mem[3];
static s9_io_t g_st_in_io[3];

static __attribute__((noinline)) int run_v8_selftest(size_t *out_peak_heap, size_t *out_bytes) {
    static const double evs[3] = {-2.0, 0.0, 2.0};
    static const double gains[3] = {0.25, 1.0, 4.0};
    for (int k = 0; k < 3; ++k) {
        for (uint32_t y = 0; y < 8; ++y) {
            for (uint32_t x = 0; x < 16; ++x) {
                double e = (x >= 8) ? 1.8 : 0.06;
                double v = 512.0 + e * (16319.0 - 512.0) * gains[k];
                if (v > 16319.0) v = 16319.0;
                g_st_pix[k][y * 16 + x] = (uint16_t)(v + 0.5);
            }
        }
    }

    for (int k = 0; k < 3; ++k) {
        uint32_t sz = build_selftest_v8(g_st_in_buf[k], sizeof(g_st_in_buf[k]), g_st_pix[k]);
        if (sz == 0) return S9_ERR_FORMAT;
        int r = s9_io_mem_open_read(&g_st_in_mem[k], g_st_in_buf[k], sz, &g_st_in_io[k]);
        if (r != S9_OK) return r;
    }

    s9_freestanding_heap_reset();
    s9_alloc_tracker_t tr;
    s9_alloc_t tracked;
    s9_alloc_tracker_init(&tr, s9_alloc_default(), &tracked);

    s9_mem_io_state_t out_mem;
    s9_io_t out_io;
    int rc = s9_io_mem_open_write(&out_mem, &tracked, 4096, &out_io);
    if (rc != S9_OK) return rc;
    out_io.seek = NULL; /* Exercise zero-seek two-pass V8 path in ARM64! */

    s9_fuse_config_default(&g_fuse_cfg);
    g_fuse_cfg.output_format = S9_OUT_RW2_V8;
    g_fuse_cfg.rw2_tonemap = S9_TM_HIGHLIGHT_ROLLOFF;
    g_fuse_cfg.deghost_strength = 1.0f;
    g_fuse_cfg.align.mode = S9_ALIGN_NONE;
    g_fuse_cfg.manual_ev = evs;

    rc = s9_hdr_fuse_streams(g_st_in_io, 3, &out_io, &g_fuse_cfg, &tracked, &g_fuse_stats);
    size_t produced = out_mem.size;
    if (rc == S9_OK) {
        /* Re-open fused V8 RW2 to verify header/tags/decode integrity */
        s9_mem_io_state_t rd_mem;
        s9_io_t rd_io;
        memset(&g_st_rdr, 0, sizeof(g_st_rdr));
        if (s9_io_mem_open_read(&rd_mem, out_mem.data, out_mem.size, &rd_io) == S9_OK &&
            s9_rw2_open(&g_st_rdr, &rd_io, &tracked) == S9_OK) {
            uint16_t row[16];
            rc = s9_rw2_read_raw_row(&g_st_rdr, 4, row);
            if (rc == S9_OK && (row[10] <= 10000u || row[10] >= 16319u)) {
                rc = S9_ERR_RANGE;
            }
            s9_rw2_close(&g_st_rdr);
        } else {
            rc = S9_ERR_FORMAT;
        }
    }
    s9_io_mem_destroy(&out_mem);

    if (out_peak_heap) *out_peak_heap = tr.peak_bytes;
    if (out_bytes) *out_bytes = produced;
    if (rc == S9_OK && (tr.current_bytes != 0u || tr.active_allocs != 0u)) {
        rc = S9_ERR_OOM;
    }
    return rc;
}

extern void s9_aarch64_dcache_civac_range(const void *addr, size_t len);

/* ---------------- OSD Layer 0 Controller (FW 0210 Verified ABI) ---------------- */

/*
 * While Layer 0 is ALREADY open, do NOT check mtrans (0x10FA4E45C), tmask
 * (0x11644B88C), or closed-only pend0/pend1: OSD_REFRESH transitions planes
 * 6 -> 2 -> 6 over ~90 ms, which previously caused a 1-frame flash-close!
 */
static bool osd_open_display_ok(void) {
    uint8_t rec       = *(volatile const uint8_t  *)(uintptr_t)S9_FW0210_REC_SIGNAL_ADDR;
    uint32_t sub_en   = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_DISP_GATE_1_ADDR;
    uint32_t sub_act  = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_DISP_GATE_2_ADDR;
    uint32_t lv_gate  = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_LV_GATE_0_ADDR;
    return (rec == 0u) && (sub_en == 1u) && (sub_act == 1u) && (lv_gate == 1u);
}

static bool osd_closed_liveview_ok(void) {
    if (!osd_open_display_ok()) return false;
    uint32_t mtrans = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_DISP_GATE_0_ADDR;
    uint32_t tmask  = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_DISP_GATE_3_ADDR;
    uint32_t pend0  = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_LV_CLOSED_0_ADDR;
    uint32_t pend1  = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_LV_CLOSED_1_ADDR;
    return (mtrans == 0u) && (tmask == 0u) && (pend0 == 0u) && (pend1 == 0u);
}

static bool osd_ensure_pool(void) {
    if (g_osd.pool_ready) return true;

    fw_cre_mpl_fn cre_mpl = (fw_cre_mpl_fn)(uintptr_t)S9_FW0210_RTOS_CRE_MPL_ADDR;
    fw_get_mpl_fn get_mpl = (fw_get_mpl_fn)(uintptr_t)S9_FW0210_RTOS_GET_MPL_ADDR;

    /*
     * Single-block RTOS MPL allocation with automatic three-tier sizing:
     *   Tier 0 (38.5 MiB pool / 38.0 MiB block): OSD + 512KB IO + 128KB DMA + 34MB RAM stage!
     *   Tier 1 (28.5 MiB pool / 28.0 MiB block): OSD + 512KB IO + 128KB DMA + 24MB RAM stage!
     *   Tier 2 ( 3.25 MiB pool /  2.98 MiB block): OSD + 512KB IO + 128KB DMA (fallback).
     * Never calls get_mpl twice on the same pool (100% non-blocking on uITRON).
     */
    static const uint32_t tier_pool[3] = {
        S9_FW0210_TIER0_POOL_BYTES,
        S9_FW0210_TIER1_POOL_BYTES,
        S9_FW0210_OSD_POOL_BYTES
    };
    static const uint32_t tier_block[3] = {
        S9_FW0210_TIER0_BLOCK_BYTES,
        S9_FW0210_TIER1_BLOCK_BYTES,
        S9_FW0210_OSD_BLOCK_BYTES
    };
    static const char *const tier_names[3] = { "S9HDRMP0", "S9HDRMP1", "S9HDRFB1" };

    int32_t pid = -1;
    uint64_t raw_va = 0u;
    uint32_t alloc_sz = 0u;
    for (int t = 0; t < 3; ++t) {
        memset(g_mpl_tmpl, 0, sizeof(g_mpl_tmpl));
        wr32(g_mpl_tmpl + 0x00, S9_FW0210_MPL_MAGIC_S9LE);
        wr32(g_mpl_tmpl + 0x08, 0x40u);
        wr32(g_mpl_tmpl + 0x0C, tier_pool[t]);
        memcpy(g_mpl_tmpl + 0x1C, tier_names[t], 8u);
        memcpy(g_mpl_copy, g_mpl_tmpl, sizeof(g_mpl_copy));

        pid = cre_mpl(g_mpl_copy, g_mpl_tmpl, 0x28u);
        if (pid >= 1) {
            if (get_mpl(pid, tier_block[t], &raw_va, 0u) == 0 && raw_va != 0u) {
                alloc_sz = tier_block[t];
                break;
            }
            pid = -1;
        }
    }
    if (pid < 1 || alloc_sz == 0u) return false;

    uint64_t block_end = raw_va + (uint64_t)alloc_sz;
    uint64_t fb_va = (raw_va + 0xFFFull) & ~0xFFFull;
    if (fb_va + S9_FW0210_OSD_FB_BYTES > block_end ||
        !s9_venus_addr_is_safe_ram(fb_va, S9_FW0210_OSD_FB_BYTES)) {
        return false;
    }

    g_osd.pool_id = pid;
    g_osd.fb_va   = fb_va;
    g_osd.fb_dma  = s9_venus_ram_to_osd_dma(fb_va);
    memset((void *)(uintptr_t)fb_va, 0, S9_FW0210_OSD_FB_BYTES);
    s9_aarch64_dcache_civac_range((const void *)(uintptr_t)fb_va, S9_FW0210_OSD_FB_BYTES);

    uint64_t cur = (fb_va + S9_FW0210_OSD_FB_BYTES + 63ull) & ~63ull;
    if (cur + S9_FW0210_FAST_IO_BYTES <= block_end &&
        s9_venus_addr_is_safe_ram(cur, S9_FW0210_FAST_IO_BYTES)) {
        g_osd.fast_io_buf = (uint8_t *)(uintptr_t)cur;
        g_osd.fast_io_cap = S9_FW0210_FAST_IO_BYTES;
        cur += S9_FW0210_FAST_IO_BYTES;
    }
    if (cur + S9_FW0210_FAST_DMA_RD_BYTES <= block_end &&
        s9_venus_addr_is_safe_ram(cur, S9_FW0210_FAST_DMA_RD_BYTES)) {
        g_osd.fast_dma_buf = (uint8_t *)(uintptr_t)cur;
        g_osd.fast_dma_cap = S9_FW0210_FAST_DMA_RD_BYTES;
        g_fs_ops.dma_buf   = g_osd.fast_dma_buf;
        g_fs_ops.dma_cap   = g_osd.fast_dma_cap;
        cur += S9_FW0210_FAST_DMA_RD_BYTES;
    }
    cur = (cur + 1023ull) & ~1023ull;
    if (cur + S9_FW0210_CRAZY_LUT_BYTES <= block_end &&
        s9_venus_addr_is_safe_ram(cur, S9_FW0210_CRAZY_LUT_BYTES)) {
        g_osd.crazy_lut_buf = (uint8_t *)(uintptr_t)cur;
        g_osd.crazy_lut_cap = S9_FW0210_CRAZY_LUT_BYTES;
        (void)s9_crazy_lut_init(&g_crazy_lut, g_osd.crazy_lut_buf, g_osd.crazy_lut_cap);
        cur += S9_FW0210_CRAZY_LUT_BYTES;
    }
    if (cur + S9_FW0210_EXT_FONT_BYTES + 0x600000ull <= block_end &&
        s9_venus_addr_is_safe_ram(cur, S9_FW0210_EXT_FONT_BYTES)) {
        g_osd.ext_font_buf = (uint8_t *)(uintptr_t)cur;
        g_osd.ext_font_cap = S9_FW0210_EXT_FONT_BYTES;
        cur += S9_FW0210_EXT_FONT_BYTES;
    }
    if (cur + 0x600000ull <= block_end) {
        size_t total_rem = (size_t)((block_end - cur) & ~(uint64_t)63ull);
        if (s9_venus_addr_is_safe_ram(cur, total_rem)) {
            const size_t smp_bytes  = 0x100000u; /* 1 MiB coherent DRAM scratch for SMP + JPEG carry */
            const size_t heap_bytes = 0x100000u; /* 1 MiB expanded heap arena (>2.5x worst-case JPEG!) */
            size_t stage_bytes = total_rem - smp_bytes - heap_bytes;
            g_osd.ram_stage_buf   = (uint8_t *)(uintptr_t)cur;
            g_osd.ram_stage_cap   = stage_bytes;
            g_osd.smp_scratch_buf = (uint8_t *)(uintptr_t)(cur + stage_bytes);
            g_osd.smp_scratch_cap = smp_bytes;
            s9_freestanding_set_arena((void *)(uintptr_t)(cur + stage_bytes + smp_bytes), heap_bytes);
        }
    } else if (cur + 0x500000ull <= block_end) {
        size_t total_rem = (size_t)((block_end - cur) & ~(uint64_t)63ull);
        if (s9_venus_addr_is_safe_ram(cur, total_rem)) {
            const size_t smp_bytes = 0x100000u; /* 1 MiB coherent DRAM scratch for Core 1 SMP */
            size_t stage_bytes = total_rem - smp_bytes;
            g_osd.ram_stage_buf   = (uint8_t *)(uintptr_t)cur;
            g_osd.ram_stage_cap   = stage_bytes;
            g_osd.smp_scratch_buf = (uint8_t *)(uintptr_t)(cur + stage_bytes);
            g_osd.smp_scratch_cap = smp_bytes;
        }
    } else if (cur + 0x400000ull <= block_end) {
        size_t stage_bytes = (size_t)((block_end - cur) & ~(uint64_t)63ull);
        if (s9_venus_addr_is_safe_ram(cur, stage_bytes)) {
            g_osd.ram_stage_buf = (uint8_t *)(uintptr_t)cur;
            g_osd.ram_stage_cap = stage_bytes;
        }
    }

    g_osd.pool_ready = true;
    return true;
}

static uint8_t *get_active_io_buf(size_t *out_cap) {
    (void)osd_ensure_pool();
    if (g_osd.fast_io_buf != NULL && g_osd.fast_io_cap >= 65536u) {
        *out_cap = g_osd.fast_io_cap;
        return g_osd.fast_io_buf;
    }
    *out_cap = sizeof(g_io_chunk_buf);
    return g_io_chunk_buf;
}

static bool osd_present_hud_only(void) {
    if (!g_osd.is_open || !g_osd.pool_ready) return false;
    uint32_t y0 = 14u, y1 = 88u;
    s9_hdr_osd_render_hud_only((uint32_t *)(uintptr_t)g_osd.fb_va,
                               S9_FW0210_OSD_WIDTH,
                               S9_FW0210_OSD_HEIGHT,
                               &g_menu, &y0, &y1);
    size_t off_b = (size_t)y0 * S9_FW0210_OSD_STRIDE_BYTES;
    size_t len_b = (size_t)(y1 - y0) * S9_FW0210_OSD_STRIDE_BYTES;
    s9_aarch64_dcache_civac_range((const uint8_t *)(uintptr_t)g_osd.fb_va + off_b, len_b);

    fw_osd_set_buf_fn set_buf = (fw_osd_set_buf_fn)(uintptr_t)S9_FW0210_OSD_LAYER_SET_BUF;
    fw_osd_refresh_fn refresh = (fw_osd_refresh_fn)(uintptr_t)S9_FW0210_OSD_REFRESH_ADDR;
    if (set_buf(0u, S9_FW0210_OSD_FMT_ARGB8888, g_osd.fb_dma,
                S9_FW0210_OSD_STRIDE_BYTES, S9_FW0210_OSD_EMPTY_CALLBACK) != 0) {
        return false;
    }
    (void)refresh();
    return true;
}

static bool osd_present_current(void) {
    if (!g_osd.is_open || !g_osd.pool_ready) return false;

    uint16_t ro_folder = *(volatile const uint16_t *)(uintptr_t)S9_FW0210_DCF_FOLDER_RO_ADDR;
    uint16_t ro_num    = *(volatile const uint16_t *)(uintptr_t)S9_FW0210_DCF_FILENUM_RO_ADDR;
    g_menu.dcf_folder  = (g_state.dcf_base_folder >= 100u) ? g_state.dcf_base_folder : ro_folder;
    g_menu.dcf_filenum = (g_state.dcf_base_num > ro_num)   ? g_state.dcf_base_num    : ro_num;

    s9_hdr_osd_render((uint32_t *)(uintptr_t)g_osd.fb_va,
                      S9_FW0210_OSD_WIDTH,
                      S9_FW0210_OSD_HEIGHT,
                      &g_menu);
    g_osd.full_fb_dirty = true;
    s9_aarch64_dcache_civac_range((const void *)(uintptr_t)g_osd.fb_va, S9_FW0210_OSD_FB_BYTES);

    fw_osd_set_buf_fn set_buf = (fw_osd_set_buf_fn)(uintptr_t)S9_FW0210_OSD_LAYER_SET_BUF;
    fw_osd_refresh_fn refresh = (fw_osd_refresh_fn)(uintptr_t)S9_FW0210_OSD_REFRESH_ADDR;
    if (set_buf(0u, S9_FW0210_OSD_FMT_ARGB8888, g_osd.fb_dma,
                S9_FW0210_OSD_STRIDE_BYTES, S9_FW0210_OSD_EMPTY_CALLBACK) != 0) {
        return false;
    }
    (void)refresh();
    return true;
}

static void osd_close_layer(void) {
    if (!g_osd.is_open) return;

    fw_osd_enable_fn   enable   = (fw_osd_enable_fn)(uintptr_t)S9_FW0210_OSD_LAYER_ENABLE;
    fw_osd_set_attr_fn set_attr = (fw_osd_set_attr_fn)(uintptr_t)S9_FW0210_OSD_LAYER_SET_ATTR;
    fw_osd_get_attr_fn get_attr = (fw_osd_get_attr_fn)(uintptr_t)S9_FW0210_OSD_LAYER_GET_ATTR;
    fw_osd_set_buf_fn  set_buf  = (fw_osd_set_buf_fn)(uintptr_t)S9_FW0210_OSD_LAYER_SET_BUF;
    fw_osd_refresh_fn  refresh  = (fw_osd_refresh_fn)(uintptr_t)S9_FW0210_OSD_REFRESH_ADDR;

    if (g_osd.pool_ready) {
        size_t clr_bytes = g_osd.full_fb_dirty
                               ? (size_t)S9_FW0210_OSD_FB_BYTES
                               : (size_t)(96u * S9_FW0210_OSD_STRIDE_BYTES);
        memset((void *)(uintptr_t)g_osd.fb_va, 0, clr_bytes);
        s9_aarch64_dcache_civac_range((const void *)(uintptr_t)g_osd.fb_va, clr_bytes);
        g_osd.full_fb_dirty = false;
    }

    for (uint32_t a = 0u; a <= 20u; ++a) {
        if (!g_osd.saved_valid[a]) continue;
        for (int r = 0; r < 3; ++r) {
            (void)set_attr(0u, a, g_osd.saved_attr[a], S9_FW0210_OSD_EMPTY_CALLBACK);
            uint8_t cur = 0xFFu;
            if (get_attr(0u, a, &cur) == 0 && cur == g_osd.saved_attr[a]) break;
        }
    }

    uint32_t p07 = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_OSD_KEEPALIVE_GUARD;
    if (p07 == S9_FW0210_OSD_KEEPALIVE_PATCH) {
        s9_aarch64_patch_insn_u32(S9_FW0210_OSD_KEEPALIVE_GUARD, S9_FW0210_OSD_KEEPALIVE_STOCK);
    }

    /* Restore stock GC355 Live-View OSD buffer & trigger state so AF boxes work immediately! */
    uint64_t stock_va = 0x100000000ULL + (uint64_t)g_osd.saved_ch0_grsa;
    if (g_osd.saved_ch0_grsa != 0u &&
        (g_osd.saved_ch0_grsa & 3u) == 0u &&
        s9_venus_addr_is_safe_ram(stock_va, S9_FW0210_OSD_FB_BYTES) &&
        stock_va != g_osd.fb_va) {
        uint64_t stock_dma = s9_venus_ram_to_osd_dma(stock_va);
        (void)set_buf(0u, S9_FW0210_OSD_FMT_ARGB8888, stock_dma,
                      S9_FW0210_OSD_STRIDE_BYTES, S9_FW0210_OSD_EMPTY_CALLBACK);
        uint32_t target_en = ((g_osd.saved_ch0_trig & 3u) == 3u) ? 1u : 0u;
        for (int r = 0; r < 3; ++r) {
            if (enable(0u, target_en) == 0) break;
        }
    } else {
        for (int r = 0; r < 3; ++r) {
            if (enable(0u, 0u) == 0) break;
        }
    }

    ((void (*)(uint32_t))(uintptr_t)S9_FW0210_UI_CLEAR_PEND_ADDR)(8u);
    (void)refresh();
    g_osd.is_open = false;
    g_menu.menu_open = false;
    g_ui_hook_open = 0u;
}

static bool osd_open_layer(void) {
    if (g_osd.is_open) return true;
    if (!osd_closed_liveview_ok()) return false;
    if (!osd_ensure_pool()) return false;

    uint32_t p07 = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_OSD_KEEPALIVE_GUARD;
    if (p07 != S9_FW0210_OSD_KEEPALIVE_STOCK && p07 != S9_FW0210_OSD_KEEPALIVE_PATCH) {
        return false;
    }

    g_osd.saved_ch0_grsa = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_DISP1_CH0_BASE + S9_FW0210_DISP_GR_ADDR_OFF);
    g_osd.saved_ch0_trig = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_DISP1_CH0_BASE + S9_FW0210_DISP_GR_TRIGGER_OFF);

    fw_osd_enable_fn   enable   = (fw_osd_enable_fn)(uintptr_t)S9_FW0210_OSD_LAYER_ENABLE;
    fw_osd_config_fn   config   = (fw_osd_config_fn)(uintptr_t)S9_FW0210_OSD_LAYER_CONFIG;
    fw_osd_set_attr_fn set_attr = (fw_osd_set_attr_fn)(uintptr_t)S9_FW0210_OSD_LAYER_SET_ATTR;
    fw_osd_get_attr_fn get_attr = (fw_osd_get_attr_fn)(uintptr_t)S9_FW0210_OSD_LAYER_GET_ATTR;

    memset(g_osd.saved_valid, 0, sizeof(g_osd.saved_valid));
    for (uint32_t a = 0u; a <= 20u; ++a) {
        uint8_t v = 0u;
        if (get_attr(0u, a, &v) == 0) {
            g_osd.saved_attr[a] = v;
            g_osd.saved_valid[a] = 1u;
        }
    }

    if (p07 == S9_FW0210_OSD_KEEPALIVE_STOCK) {
        s9_aarch64_patch_insn_u32(S9_FW0210_OSD_KEEPALIVE_GUARD, S9_FW0210_OSD_KEEPALIVE_PATCH);
    }
    g_osd.is_open = true;

    memset(&g_osd_desc, 0, sizeof(g_osd_desc));
    g_osd_desc.layer_id = 0u;
    g_osd_desc.format   = S9_FW0210_OSD_FMT_ARGB8888;
    g_osd_desc.dma_buf  = g_osd.fb_dma;
    g_osd_desc.stride   = S9_FW0210_OSD_STRIDE_BYTES;
    g_osd_desc.width    = S9_FW0210_OSD_WIDTH;
    g_osd_desc.height   = S9_FW0210_OSD_HEIGHT;

    uint8_t base_a9  = g_osd.saved_valid[9]  ? g_osd.saved_attr[9]  : 0xFFu;
    uint8_t base_a10 = g_osd.saved_valid[10] ? g_osd.saved_attr[10] : 0xFFu;
    if (enable(0u, 1u) != 0 ||
        config(&g_osd_desc, S9_FW0210_OSD_EMPTY_CALLBACK) != 0 ||
        set_attr(0u, 0x0Au, (uint32_t)(base_a10 | 4u), S9_FW0210_OSD_EMPTY_CALLBACK) != 0 ||
        set_attr(0u, 0x09u, (uint32_t)(base_a9  | 4u), S9_FW0210_OSD_EMPTY_CALLBACK) != 0) {
        osd_close_layer();
        return false;
    }
    for (uint32_t a = 0u; a <= 20u; ++a) {
        g_crazy_lut.osd_attr_pre[a] = g_osd.saved_valid[a] ? g_osd.saved_attr[a] : 0xEEu;
        uint8_t pv = 0xEEu;
        (void)get_attr(0u, a, &pv);
        g_crazy_lut.osd_attr_post[a] = pv;
    }
    g_crazy_lut.osd_attr_valid = 1u;
    bool present_ok = g_menu.menu_open ? osd_present_current() : osd_present_hud_only();
    if (!present_ok) {
        osd_close_layer();
        return false;
    }
    return true;
}

/* ---------------- P06 Key Packet Hook & Async UI Worker ---------------- */

static void key_ring_push(s9_hdr_key_t k) {
    uint32_t h = g_key_head;
    uint32_t next = (h + 1u) & (S9_KEY_RING_CAP - 1u);
    if (next != g_key_tail) {
        g_key_ring[h] = (uint8_t)k;
        g_key_head = next;
    }
}

static s9_hdr_key_t key_ring_pop(void) {
    uint32_t t = g_key_tail;
    if (t == g_key_head) return S9_KEY_NONE;
    s9_hdr_key_t k = (s9_hdr_key_t)g_key_ring[t];
    g_key_tail = (t + 1u) & (S9_KEY_RING_CAP - 1u);
    return k;
}

static void schedule_ui_job(void) {
    if (g_state.ui_job_posted != 0u) return;
    g_state.ui_job_posted = 1u;
    g_state.ui_zero_arg = 0u;
    fw_job_post_fn post_fn = (fw_job_post_fn)(uintptr_t)S9_FW0210_JOB_POST_ADDR;
    if (post_fn(s9_venus_entry_ui_job, 0u, 0u, &g_state.ui_zero_arg) != 0) {
        g_state.ui_job_posted = 0u;
    }
}

static void swallow_pkt_mask(uint32_t *pkt, uint32_t m0, uint32_t m1, uint32_t m2, bool zero_dials) {
    pkt[0] &= ~m0; pkt[1] &= ~m0; pkt[2] &= ~m0; pkt[3] &= ~m0;
    pkt[4] &= ~m1; pkt[5] &= ~m1; pkt[6] &= ~m1; pkt[7] &= ~m1;
    pkt[8] &= ~m2; pkt[9] &= ~m2; pkt[10] &= ~m2;
    pkt[11] &= ~(m0 | m2);
    if (zero_dials) {
        pkt[15] = 0u;
        pkt[16] = 0u;
    }
}

/* ---------------- True 14-Bit RAW Unlock (S18_RAW14BIT_PHOTO / 0x0112) ---------------- */

static bool s9_venus_apply_raw14(bool enable) {
    g_state.last_raw14_en = enable ? 1u : 0u;
    uint64_t p09 = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    if (p09 != S9_FW0210_P09_ANCHOR_VALUE) {
        g_state.raw14_status = 0u;
        return false;
    }

    volatile uint64_t *d0p = (volatile uint64_t *)(uintptr_t)S9_FW0210_RAW14_DATA0_VA;
    volatile uint64_t *d1p = (volatile uint64_t *)(uintptr_t)S9_FW0210_RAW14_DATA1_VA;
    volatile uint64_t *d2p = (volatile uint64_t *)(uintptr_t)S9_FW0210_RAW14_DATA2_VA;
    uint32_t c0 = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_RAW14_CODE0_VA;
    uint32_t c1 = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_RAW14_CODE1_VA;
    uint64_t d0 = *d0p;
    uint64_t d1 = *d1p;
    uint64_t d2 = *d2p;

    bool anchor_ok = (c0 == S9_FW0210_RAW14_CODE0_GUARD) &&
                     (c1 == S9_FW0210_RAW14_CODE1_STOCK || c1 == S9_FW0210_RAW14_CODE1_PATCH) &&
                     (d0 == S9_FW0210_RAW14_DATA0_STOCK || d0 == S9_FW0210_RAW14_DATA0_PATCH) &&
                     (d1 == S9_FW0210_RAW14_DATA1_STOCK || d1 == S9_FW0210_RAW14_DATA1_PATCH) &&
                     (d2 == S9_FW0210_RAW14_DATA2_STOCK || d2 == S9_FW0210_RAW14_DATA2_PATCH);
    if (!anchor_ok) {
        g_state.raw14_status = 0u;
        return false;
    }

    uint64_t t_d0 = enable ? S9_FW0210_RAW14_DATA0_PATCH : S9_FW0210_RAW14_DATA0_STOCK;
    uint64_t t_d1 = enable ? S9_FW0210_RAW14_DATA1_PATCH : S9_FW0210_RAW14_DATA1_STOCK;
    uint64_t t_d2 = enable ? S9_FW0210_RAW14_DATA2_PATCH : S9_FW0210_RAW14_DATA2_STOCK;
    uint32_t t_c1 = enable ? S9_FW0210_RAW14_CODE1_PATCH : S9_FW0210_RAW14_CODE1_STOCK;

    *d0p = t_d0;
    *d1p = t_d1;
    *d2p = t_d2;
    s9_aarch64_dcache_civac_range((const void *)(uintptr_t)S9_FW0210_RAW14_DATA0_VA, 32u);
    s9_aarch64_patch_insn_u32(S9_FW0210_RAW14_CODE1_VA, t_c1);

    uint32_t v_c1 = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_RAW14_CODE1_VA;
    bool ok = (*d0p == t_d0 && *d1p == t_d1 && *d2p == t_d2 && v_c1 == t_c1);
    g_state.raw14_status = ok ? (enable ? 2u : 1u) : 3u;
    return ok;
}

/* ---------------- Auto-AEB Drive Register Learner & Live Sync ---------------- */

static uint8_t *get_aeb_snap_workspace(void) {
    if (!osd_ensure_pool()) return NULL;
    if (g_osd.smp_scratch_buf != NULL && g_osd.smp_scratch_cap >= 0x100000u) {
        return g_osd.smp_scratch_buf + (0x100000u - 32768u);
    }
    if (g_osd.fast_io_buf != NULL && g_osd.fast_io_cap >= 65536u) {
        return g_osd.fast_io_buf + (g_osd.fast_io_cap - 32768u);
    }
    return NULL;
}

static void s9_venus_learn_aeb_step(void) {
    uint64_t p09 = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    if (p09 != S9_FW0210_P09_ANCHOR_VALUE) {
        g_menu.aeb_learn_state = 3u;
        return;
    }
    uint8_t *ws = get_aeb_snap_workspace();
    if (!ws) {
        g_menu.aeb_learn_state = 3u;
        return;
    }

    uint8_t *snap0   = ws;
    uint8_t *stable0 = ws + S9_FW0210_MENU_STATE_BYTES;
    volatile const uint8_t *hw = (volatile const uint8_t *)(uintptr_t)S9_FW0210_MENU_STATE_BASE;

    if (g_aeb_snap_valid == 0u) {
        for (uint32_t i = 0u; i < S9_FW0210_MENU_STATE_BYTES; ++i) {
            snap0[i] = hw[i];
        }
        for (volatile uint32_t sp = 0u; sp < 4096u; ++sp) {}
        for (uint32_t i = 0u; i < S9_FW0210_MENU_STATE_BYTES; ++i) {
            stable0[i] = (hw[i] == snap0[i]) ? 1u : 0u;
        }
        g_aeb_snap_valid = 1u;
        g_menu.aeb_learn_state = 1u;
        return;
    }

    s9_aeb_patch_t found[S9_MAX_AEB_PATCHES];
    uint32_t cnt = 0u;
    for (uint32_t i = 0u; i < S9_FW0210_MENU_STATE_BYTES; ++i) {
        if (stable0[i] == 0u) continue;
        uint8_t v1 = hw[i];
        if (v1 == snap0[i]) continue;
        if (cnt < S9_MAX_AEB_PATCHES) {
            found[cnt].off        = (uint16_t)i;
            found[cnt].val_single = snap0[i];
            found[cnt].val_aeb    = v1;
        }
        cnt += 1u;
    }
    /* Stability re-read check on candidate bytes */
    if (cnt >= 1u && cnt <= S9_MAX_AEB_PATCHES) {
        for (volatile uint32_t sp = 0u; sp < 4096u; ++sp) {}
        for (uint32_t k = 0u; k < cnt; ++k) {
            if (hw[found[k].off] != found[k].val_aeb) {
                cnt = 0u;
                break;
            }
        }
    }

    g_aeb_snap_valid = 0u;
    if (cnt >= 1u && cnt <= S9_MAX_AEB_PATCHES) {
        memcpy(g_aeb_map, found, cnt * sizeof(s9_aeb_patch_t));
        g_aeb_map_count = (uint8_t)cnt;
        g_menu.aeb_learn_state = 2u;
        g_state.aeb_hw_state   = 2u;
        g_menu.dirty = true;
    } else {
        g_menu.aeb_learn_state = 3u;
    }
}

static bool s9_venus_sync_aeb_drive(void) {
    if (g_aeb_map_count == 0u || g_menu.cfg.auto_aeb == 0u) return false;
    if (g_osd.is_open || g_menu.menu_open) return false;

    uint64_t p09 = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    if (p09 != S9_FW0210_P09_ANCHOR_VALUE || !osd_open_display_ok()) return false;

    volatile uint8_t *hw = (volatile uint8_t *)(uintptr_t)S9_FW0210_MENU_STATE_BASE;
    bool want_aeb = (g_menu.cfg.mode != (uint8_t)S9_HDR_MODE_OFF);
    bool any_diff = false;
    uint16_t min_off = 0xFFFFu, max_off = 0u;

    for (uint8_t i = 0u; i < g_aeb_map_count; ++i) {
        uint16_t off = g_aeb_map[i].off;
        if (off >= S9_FW0210_MENU_STATE_BYTES) return false;
        uint8_t cur = hw[off];
        if (cur != g_aeb_map[i].val_single && cur != g_aeb_map[i].val_aeb) {
            /* Respect unrelated manual bracket modes (e.g. Focus/WB bracket) without clobbering */
            return false;
        }
        uint8_t tgt = want_aeb ? g_aeb_map[i].val_aeb : g_aeb_map[i].val_single;
        if (cur != tgt) {
            any_diff = true;
            if (off < min_off) min_off = off;
            if (off > max_off) max_off = off;
        }
    }

    if (!any_diff) {
        g_state.aeb_hw_state = want_aeb ? 2u : 1u;
        return true;
    }

    for (uint8_t i = 0u; i < g_aeb_map_count; ++i) {
        uint8_t tgt = want_aeb ? g_aeb_map[i].val_aeb : g_aeb_map[i].val_single;
        hw[g_aeb_map[i].off] = tgt;
    }
    s9_aarch64_dcache_civac_range((const void *)(uintptr_t)(S9_FW0210_MENU_STATE_BASE + min_off),
                                  (size_t)(max_off - min_off + 1u));

    /* Verified FW 0210 UI/pipeline commit chain (from latent-venus S9CORE.BIN +0x2010..0x2090) */
    ((void (*)(void))(uintptr_t)S9_FW0210_UI_SYNC_FN0_ADDR)();
    ((void (*)(void))(uintptr_t)S9_FW0210_UI_SYNC_FN1_ADDR)();
    ((void (*)(void))(uintptr_t)S9_FW0210_UI_SYNC_FN2_ADDR)();
    ((void (*)(uint32_t))(uintptr_t)S9_FW0210_UI_SYNC_FN3_ADDR)(0u);
    ((void (*)(void))(uintptr_t)S9_FW0210_UI_SYNC_FN4_ADDR)();
    if ((((uint32_t (*)(void))(uintptr_t)S9_FW0210_UI_SYNC_CHECK_ADDR)() & 0xFFu) == 0u) {
        ((void (*)(uint32_t, uint32_t))(uintptr_t)S9_FW0210_UI_SYNC_APPLY_ADDR)(1u, 1u);
    }

    g_state.aeb_hw_state = want_aeb ? 2u : 1u;
    return true;
}

/* ---------------- Live BIS/Gyro Burst Ring & Zero-Deadlock Dual-Core SMP ---------------- */

static void sample_bis_gyro_if_active(void) {
    uint64_t bis_va = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_BIS_GLOBAL_ADDR;
    if (bis_va != S9_FW0210_BIS_STRUCT_EXPECTED) return;

    uint64_t now = s9_aarch64_read_cntvct();
    uint64_t frq = s9_aarch64_read_cntfrq();
    uint64_t min_dt = (frq > 1000u) ? (frq / 250u) : 1u; /* ~4 ms max sample rate */
    if (g_bis_count > 0u && now >= g_bis_last_tick && (now - g_bis_last_tick) < min_dt) {
        return;
    }

    int32_t raw_gx = *(volatile const int32_t *)(uintptr_t)(bis_va + S9_FW0210_BIS_OFF_LIVE_GYRO);
    int32_t raw_gy = *(volatile const int32_t *)(uintptr_t)(bis_va + S9_FW0210_BIS_OFF_LIVE_GYRO + 4u);
    float gx = (float)(raw_gx >> 12) * 1.0e-6f; /* udeg/s -> deg/s */
    float gy = (float)(raw_gy >> 12) * 1.0e-6f;
    if (!(gx >= -400.0f && gx <= 400.0f && gy >= -400.0f && gy <= 400.0f)) return;

    uint32_t slot = g_bis_head % S9_BIS_RING_CAP;
    g_bis_ring[slot].tick   = now;
    g_bis_ring[slot].gx_dps = gx;
    g_bis_ring[slot].gy_dps = gy;
    g_bis_head += 1u;
    if (g_bis_count < S9_BIS_RING_CAP) g_bis_count += 1u;
    g_bis_last_tick = now;
}

void s9_venus_smp_job_c(void) {
    uint32_t exp = 1u;
    if (__atomic_compare_exchange_n(&g_smp_slot.state, &exp, 2u, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        s9_smp_worker_fn fn = g_smp_slot.fn;
        void *tctx = g_smp_slot.task_ctx;
        if (fn) {
            fn(tctx);
        }
        __atomic_store_n(&g_smp_slot.job_inflight, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_smp_slot.state, 4u, __ATOMIC_RELEASE);
    } else {
        /* Cancelled before wake-up (e.g. single-worker FIFO queue): touch zero caller memory */
        __atomic_store_n(&g_smp_slot.state, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_smp_slot.job_inflight, 0u, __ATOMIC_RELEASE);
    }
}

static int venus_smp_spawn(void *exec_ctx, s9_smp_worker_fn fn, void *task_ctx) {
    (void)exec_ctx;
    if (!fn) return -1;
    if (__atomic_load_n(&g_smp_slot.job_inflight, __ATOMIC_ACQUIRE) != 0u) return -1;
    if (__atomic_load_n(&g_smp_slot.state, __ATOMIC_ACQUIRE) != 0u) return -1;

    g_smp_slot.fn = fn;
    g_smp_slot.task_ctx = task_ctx;
    g_smp_slot.job_zero_arg = 0u;
    __atomic_store_n(&g_smp_slot.state, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_smp_slot.job_inflight, 1u, __ATOMIC_RELEASE);

    fw_job_post_fn post_fn = (fw_job_post_fn)(uintptr_t)S9_FW0210_JOB_POST_ADDR;
    if (post_fn(s9_venus_entry_smp_job, 0u, 0u, &g_smp_slot.job_zero_arg) != 0) {
        __atomic_store_n(&g_smp_slot.state, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_smp_slot.job_inflight, 0u, __ATOMIC_RELEASE);
        return -1;
    }
    return 0;
}

static bool venus_smp_await_or_cancel(void *exec_ctx) {
    (void)exec_ctx;
    uint64_t frq = s9_aarch64_read_cntfrq();
    if (frq == 0u) frq = S9_FW0210_CNTVCT_DEFAULT_HZ;
    uint64_t t0  = s9_aarch64_read_cntvct();
    uint64_t max_dt = frq / 200u; /* 5 ms wake-up window (once per photo) */
    if (max_dt == 0u) max_dt = 120000u;

    for (uint32_t spin = 0u; spin < 500000u; ++spin) {
        uint32_t st = __atomic_load_n(&g_smp_slot.state, __ATOMIC_ACQUIRE);
        if (st == 2u || st == 4u) return true;
        if (st != 1u) return false;
        if ((s9_aarch64_read_cntvct() - t0) >= max_dt) break;
#if defined(__aarch64__)
        __asm__ volatile("yield" ::: "memory");
#endif
    }

    uint32_t exp = 1u;
    if (__atomic_compare_exchange_n(&g_smp_slot.state, &exp, 3u, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return false;
    }
    return (exp == 2u || exp == 4u);
}

static void venus_smp_join_claimed(void *exec_ctx) {
    (void)exec_ctx;
    while (__atomic_load_n(&g_smp_slot.state, __ATOMIC_ACQUIRE) != 4u) {
#if defined(__aarch64__)
        __asm__ volatile("yield" ::: "memory");
#endif
    }
    __atomic_store_n(&g_smp_slot.state, 0u, __ATOMIC_RELEASE);
}

static void init_venus_smp_exec(s9_smp_exec_t *out_smp) {
    memset(out_smp, 0, sizeof(*out_smp));
    out_smp->exec_ctx           = NULL;
    out_smp->spawn_helper       = venus_smp_spawn;
    out_smp->await_or_cancel    = venus_smp_await_or_cancel;
    out_smp->join_claimed       = venus_smp_join_claimed;
    out_smp->dram_scratch       = g_osd.smp_scratch_buf;
    out_smp->dram_scratch_bytes = g_osd.smp_scratch_cap;
}

static uint64_t s9_effective_cntfrq(void);

void s9_venus_key_hook_c(uint32_t *pkt) {
    if (!pkt) return;

    uint32_t orig_raw0 = pkt[0];
    uint32_t orig_raw1 = pkt[4];
    uint32_t orig_raw2 = pkt[8];

    /* 0) Observe physical shutter state & sample live BIS/Gyro (NEVER modify shutter bits in pkt!) */
    bool phys_full = ((orig_raw0 & S9_HWKEY_B0_SHUTTER_FULL) != 0u);
    g_state.shutter_held = ((orig_raw0 & (S9_HWKEY_B0_SHUTTER_HALF | S9_HWKEY_B0_SHUTTER_FULL)) != 0u) ? 1u : 0u;
    if (phys_full) {
        if (g_state.shutter_armed == 0u) {
            g_bis_head = 0u;
            g_bis_count = 0u;
        }
        g_state.shutter_armed = 1u;
        g_state.shutter_idle_ticks = 0u;
        g_state.probe_retries = 0u;
    }
    if (g_state.shutter_held != 0u || g_state.shutter_armed != 0u) {
        sample_bis_gyro_if_active();
    }

    /*
     * 1) Release-edge drain: swallow using previous drain mask FIRST (so the
     *    release packet itself never leaks to stock firmware!), then shrink by orig_raw.
     */
    uint32_t d0 = g_drain_b[0];
    uint32_t d1 = g_drain_b[1];
    uint32_t d2 = g_drain_b[2];
    if ((d0 | d1 | d2) != 0u) {
        swallow_pkt_mask(pkt, d0, d1, d2, false);
        g_drain_b[0] = d0 & orig_raw0;
        g_drain_b[1] = d1 & orig_raw1;
        g_drain_b[2] = d2 & orig_raw2;
    }

    uint32_t raw0 = pkt[0];
    uint32_t raw1 = pkt[4];

    /* 2) Never block Shutter / REC / Playback: immediately close overlay & pass through */
    const uint32_t urgent_b0 = S9_HWKEY_B0_SHUTTER_HALF | S9_HWKEY_B0_SHUTTER_FULL |
                               S9_HWKEY_B0_REC | S9_HWKEY_B0_PLAY;
    if ((orig_raw0 & urgent_b0) != 0u) {
        g_wake_key_held = 0u;
        g_lut_hold_state = 0u;
        g_set_hold_state = 0u;
        if (g_ui_hook_open != 0u || g_menu.menu_open || g_osd.is_open) {
            g_ui_hook_open = 0u;
            g_state.ui_close_req = 1u;
            schedule_ui_job();
        }
        return;
    }

    /* 3) Menu closed: watch edge-triggered wake shortcuts in clean Live View (release-edge drained via g_drain_b!) */
    if (g_ui_hook_open == 0u) {
        if (g_state.boot_done == 0u || g_state.fuse_busy != 0u || !osd_closed_liveview_ok()) {
            /* If a short-press LUT was already swallowed while waiting for release, replay it so it's never lost! */
            if (g_lut_hold_state == 1u) {
                g_lut_hold_state = 0u;
                ((fw_key_dispatch_fn)(uintptr_t)S9_FW0210_P06_KEY_TARGET_ADDR)(1u, g_lut_press_pkt);
            } else {
                g_lut_hold_state = 0u;
            }
            return;
        }

        /*
         * Universal chord: Delete/Back + Q simultaneously.
         * Note: In DC-S9 Photo Live View, physical Delete reports on Bank 1 (0x1000) rather than Bank 0 BACK (0x80)!
         */
        bool del_held   = ((raw0 & S9_HWKEY_B0_BACK) != 0u) || ((raw1 & S9_HWKEY_B1_DEL_LONG) != 0u);
        bool q_held     = ((raw0 & S9_HWKEY_B0_Q) != 0u);
        bool chord_edge = (((pkt[1] & (S9_HWKEY_B0_BACK | S9_HWKEY_B0_Q)) != 0u) ||
                           ((pkt[5] & S9_HWKEY_B1_DEL_LONG) != 0u));

        bool lut_ext_ready = (g_crazy_lut.initialized != 0u && g_crazy_lut.catalog.count > 0u);
        bool wake_lut = false;

        /*
         * Scheme A physical LUT button split (when SD:\LUTS\ has >= 1 LUT):
         *   - Short press (< 350ms)  -> immediately replay the saved hardware press packet via
         *     0x11C918A60(1, g_lut_press_pkt) (w0=1 skips msg free!) then pass this real release
         *     packet straight through! Single-tap opens native Panasonic LUT menu every time!
         *   - Long press  (>= 350ms) -> open Crazy LUTs 1024 browser directly!
         *   - Instant chord DEL+LUT  -> open Crazy LUTs 1024 immediately with 0ms wait!
         */
        if (lut_ext_ready) {
            if (del_held && ((pkt[9] & S9_HWKEY_B2_LUT) != 0u)) {
                g_lut_hold_state = 0u;
                wake_lut = true;
            } else if (g_lut_hold_state == 0u && ((pkt[9] & S9_HWKEY_B2_LUT) != 0u)) {
                memcpy(g_lut_press_pkt, pkt, S9_HWKEY_PKT_BYTES);
                g_lut_press_t0 = s9_aarch64_read_cntvct();
                g_lut_hold_state = 1u;
                swallow_pkt_mask(pkt, 0u, 0u, S9_HWKEY_B2_LUT, false);
                return;
            } else if (g_lut_hold_state == 1u) {
                uint64_t frq = s9_effective_cntfrq();
                uint64_t now = s9_aarch64_read_cntvct();
                uint64_t elapsed_ms = (frq > 0ULL) ? (((now - g_lut_press_t0) * 1000ULL) / frq) : 0ULL;
                if ((orig_raw2 & S9_HWKEY_B2_LUT) != 0u) {
                    swallow_pkt_mask(pkt, 0u, 0u, S9_HWKEY_B2_LUT, false);
                    if (elapsed_ms >= S9_LUT_LONG_PRESS_MS) {
                        g_lut_hold_state = 0u;
                        wake_lut = true;
                    } else {
                        return;
                    }
                } else {
                    g_lut_hold_state = 0u;
                    if (elapsed_ms >= S9_LUT_LONG_PRESS_MS) {
                        swallow_pkt_mask(pkt, 0u, 0u, S9_HWKEY_B2_LUT, false);
                        wake_lut = true;
                    } else {
                        /* Short press confirmed: replay exact press packet now (w0=1 -> no free!),
                         * then let s9_venus_entry_key_hook deliver this real release packet right behind it! */
                        ((fw_key_dispatch_fn)(uintptr_t)S9_FW0210_P06_KEY_TARGET_ADDR)(1u, g_lut_press_pkt);
                        return;
                    }
                }
            }
        }

        bool wake = false;
        if (wake_lut) {
            wake = true;
        } else if (del_held && q_held && chord_edge) {
            wake = true;
        } else if (g_menu.cfg.wake_key == (uint8_t)S9_WAKE_DEL) {
            if ((pkt[5] & S9_HWKEY_B1_DEL_LONG) != 0u) wake = true;
        } else if (g_menu.cfg.wake_key == (uint8_t)S9_WAKE_Q) {
            if ((pkt[1] & S9_HWKEY_B0_Q) != 0u) wake = true;
        }

        if (wake) {
            bool wake_held_now = ((orig_raw0 & (S9_HWKEY_B0_BACK | S9_HWKEY_B0_Q)) != 0u) ||
                                 ((orig_raw1 & S9_HWKEY_B1_DEL_LONG) != 0u) ||
                                 ((orig_raw2 & S9_HWKEY_B2_LUT) != 0u);
            g_ui_hook_open = 1u;
            g_wake_key_held = wake_held_now ? 1u : 0u;
            g_drain_b[0] = (orig_raw0 & S9_HWKEY_SWALLOW_B0) |
                           (((orig_raw1 & S9_HWKEY_B1_DEL_LONG) != 0u) ? S9_HWKEY_B0_BACK : 0u);
            g_drain_b[1] = orig_raw1 & S9_HWKEY_SWALLOW_B1;
            g_drain_b[2] = orig_raw2 & S9_HWKEY_SWALLOW_B2;
            swallow_pkt_mask(pkt, S9_HWKEY_SWALLOW_B0, S9_HWKEY_SWALLOW_B1, S9_HWKEY_SWALLOW_B2, true);
            key_ring_push(wake_lut ? S9_KEY_OPEN_LUT : S9_KEY_MENU);
            schedule_ui_job();
        }
        return;
    }

    /*
     * 4) Menu open: release-edge guard (`ignore_wake_release` absorbs any trailing
     *    B0_BACK pulse on the release packet itself, then clears immediately!).
     */
    bool ignore_wake_release = (g_wake_key_held != 0u);
    if (g_wake_key_held != 0u) {
        bool wake_still_held = ((orig_raw0 & (S9_HWKEY_B0_BACK | S9_HWKEY_B0_Q)) != 0u) ||
                               ((orig_raw1 & S9_HWKEY_B1_DEL_LONG) != 0u) ||
                               ((orig_raw2 & S9_HWKEY_B2_LUT) != 0u);
        if (!wake_still_held) {
            g_wake_key_held = 0u;
        }
    }

    uint32_t e0 = pkt[1];
    uint32_t r0 = pkt[1] | pkt[2];
    uint32_t e1 = pkt[5];
    uint32_t r1 = pkt[5] | pkt[6];
    uint32_t e2 = pkt[9];
    bool queued = false;

    bool del_held_open = ((raw0 & S9_HWKEY_B0_BACK) != 0u) || ((raw1 & S9_HWKEY_B1_DEL_LONG) != 0u);
    bool close_chord   = del_held_open && ((raw0 & S9_HWKEY_B0_Q) != 0u) &&
                         (((e0 & (S9_HWKEY_B0_BACK | S9_HWKEY_B0_Q)) != 0u) || ((e1 & S9_HWKEY_B1_DEL_LONG) != 0u));
    bool close_edge = ((e0 & S9_HWKEY_B0_BACK) != 0u) ||
                      ((e1 & S9_HWKEY_B1_DEL_LONG) != 0u) ||
                      close_chord;

    if (close_edge && !ignore_wake_release) {
        g_ui_hook_open = 0u;
        g_lut_hold_state = 0u;
        g_set_hold_state = 0u;
        g_drain_b[0] = (orig_raw0 & S9_HWKEY_SWALLOW_B0) |
                       (((orig_raw1 & S9_HWKEY_B1_DEL_LONG) != 0u) ? S9_HWKEY_B0_BACK : 0u);
        g_drain_b[1] = orig_raw1 & S9_HWKEY_SWALLOW_B1;
        g_drain_b[2] = orig_raw2 & S9_HWKEY_SWALLOW_B2;
        key_ring_push(S9_KEY_BACK);
        queued = true;
    } else if (g_menu.active_tab == (uint8_t)S9_MENU_TAB_LUT &&
               ((e0 & S9_HWKEY_B0_SET) != 0u || g_set_hold_state != 0u)) {
        g_wake_key_held = 0u;
        if (g_set_hold_state == 0u && (e0 & S9_HWKEY_B0_SET) != 0u) {
            g_set_press_t0 = s9_aarch64_read_cntvct();
            g_set_hold_state = 1u;
        } else if (g_set_hold_state == 1u) {
            uint64_t frq = s9_effective_cntfrq();
            uint64_t now = s9_aarch64_read_cntvct();
            uint64_t elapsed_ms = (frq > 0ULL) ? (((now - g_set_press_t0) * 1000ULL) / frq) : 0ULL;
            if ((orig_raw0 & S9_HWKEY_B0_SET) != 0u) {
                if (elapsed_ms >= S9_SET_LONG_PRESS_MS) {
                    g_set_hold_state = 2u;
                    key_ring_push(S9_KEY_FAV_TOGGLE);
                    queued = true;
                }
            } else {
                g_set_hold_state = 0u;
                if (elapsed_ms >= S9_SET_LONG_PRESS_MS) {
                    key_ring_push(S9_KEY_FAV_TOGGLE);
                } else {
                    g_drain_b[0] = orig_raw0 & S9_HWKEY_SWALLOW_B0;
                    g_drain_b[1] = orig_raw1 & S9_HWKEY_SWALLOW_B1;
                    g_drain_b[2] = orig_raw2 & S9_HWKEY_SWALLOW_B2;
                    key_ring_push(S9_KEY_OK);
                }
                queued = true;
            }
        } else if (g_set_hold_state == 2u && (orig_raw0 & S9_HWKEY_B0_SET) == 0u) {
            g_set_hold_state = 0u;
        }
    } else if ((e0 & S9_HWKEY_B0_SET) != 0u) {
        g_wake_key_held = 0u;
        g_drain_b[0] = orig_raw0 & S9_HWKEY_SWALLOW_B0;
        g_drain_b[1] = orig_raw1 & S9_HWKEY_SWALLOW_B1;
        g_drain_b[2] = orig_raw2 & S9_HWKEY_SWALLOW_B2;
        key_ring_push(S9_KEY_OK);
        queued = true;
    } else if ((e2 & S9_HWKEY_B2_LUT) != 0u && !ignore_wake_release &&
               g_menu.active_tab == (uint8_t)S9_MENU_TAB_LUT) {
        /*
         * Short-press LUT inside our LUT sidebar:
         *   Commit highlighted LUT -> close sidebar -> replay native LUT press+release
         *   so Panasonic's native LUT adjustment menu pops straight up (no SET needed)!
         */
        memcpy(g_lut_handoff_pkt, pkt, S9_HWKEY_PKT_BYTES);
        g_ui_hook_open = 0u;
        g_lut_hold_state = 0u;
        g_set_hold_state = 0u;
        g_wake_key_held = 0u;
        g_drain_b[0] = orig_raw0 & S9_HWKEY_SWALLOW_B0;
        g_drain_b[1] = orig_raw1 & S9_HWKEY_SWALLOW_B1;
        g_drain_b[2] = (orig_raw2 & S9_HWKEY_SWALLOW_B2) | S9_HWKEY_B2_LUT;
        key_ring_push(S9_KEY_LUT_NATIVE);
        queued = true;
    } else if ((e0 & S9_HWKEY_B0_Q) != 0u && !ignore_wake_release) {
        key_ring_push(S9_KEY_QUICK);
        queued = true;
    } else if ((r0 & S9_HWKEY_B0_UP) != 0u) {
        g_wake_key_held = 0u;
        key_ring_push(S9_KEY_UP);
        queued = true;
    } else if ((r0 & S9_HWKEY_B0_DOWN) != 0u) {
        g_wake_key_held = 0u;
        key_ring_push(S9_KEY_DOWN);
        queued = true;
    } else if ((r0 & S9_HWKEY_B0_LEFT) != 0u) {
        g_wake_key_held = 0u;
        key_ring_push(S9_KEY_LEFT);
        queued = true;
    } else if ((r0 & S9_HWKEY_B0_RIGHT) != 0u) {
        g_wake_key_held = 0u;
        key_ring_push(S9_KEY_RIGHT);
        queued = true;
    } else if ((r0 & S9_HWKEY_B0_DIAL_L) != 0u || (r1 & S9_HWKEY_B1_FDIAL_L) != 0u) {
        g_wake_key_held = 0u;
        key_ring_push(S9_KEY_DIAL_L);
        queued = true;
    } else if ((r0 & S9_HWKEY_B0_DIAL_R) != 0u || (r1 & S9_HWKEY_B1_FDIAL_R) != 0u) {
        g_wake_key_held = 0u;
        key_ring_push(S9_KEY_DIAL_R);
        queued = true;
    }

    swallow_pkt_mask(pkt, S9_HWKEY_SWALLOW_B0, S9_HWKEY_SWALLOW_B1, S9_HWKEY_SWALLOW_B2, true);
    if (queued) {
        schedule_ui_job();
    }
}

static void sync_dcim_watermark_from_sd(void);

static void post_fuse_worker(void) {
    if (g_state.fuse_busy != 0u || g_state.job_state == 1u) return;
    g_state.job_state = 1u;
    g_state.job_zero_arg = 0u;
    fw_job_post_fn post_fn = (fw_job_post_fn)(uintptr_t)S9_FW0210_JOB_POST_ADDR;
    if (post_fn(s9_venus_entry_job, 0u, 0u, &g_state.job_zero_arg) != 0) {
        g_state.job_state = 2u;
    }
}

static uint8_t *crazy_lut_scratch_buf(size_t *out_cap) {
    if (out_cap) *out_cap = 0u;
    if (g_state.fuse_busy == 0u && g_osd.ram_stage_buf != NULL && g_osd.ram_stage_cap >= 0x100000u) {
        if (out_cap) *out_cap = g_osd.ram_stage_cap;
        return g_osd.ram_stage_buf;
    }
    if (g_osd.fast_io_buf != NULL && g_osd.fast_io_cap >= 0x40000u) {
        if (out_cap) *out_cap = g_osd.fast_io_cap;
        return g_osd.fast_io_buf;
    }
    return NULL;
}

static int32_t load_ext_font_file(uint8_t *dst, size_t max_bytes) {
    if (!dst || max_bytes < 16u) return -1;
    if (g_fs_ops.file_open && g_fs_ops.file_read && g_fs_ops.file_close) {
        _Alignas(64) uint64_t fobj[8];
        memset(fobj, 0, sizeof(fobj));
        if (g_fs_ops.file_open(NULL, fobj, "A:\\S9FONT.BIN", S9_VENUS_MODE_READ) == 0u) {
            size_t total = 0u;
            size_t chunk_cap = (g_fs_ops.dma_buf && g_fs_ops.dma_cap > 0u) ? g_fs_ops.dma_cap : 65536u;
            for (;;) {
                if (total >= max_bytes) break;
                size_t want = max_bytes - total;
                if (want > chunk_cap) want = chunk_cap;
                uint8_t *rb = (g_fs_ops.dma_buf && g_fs_ops.dma_cap >= want) ? g_fs_ops.dma_buf : (dst + total);
                uint32_t got = 0u;
                uint32_t rc = g_fs_ops.file_read(NULL, fobj, rb, (uint32_t)want, &got);
                if (rc != 0u && rc != S9_FW0210_FILE_EOF_STATUS) break;
                if (got == 0u) break;
                if ((size_t)got > want) got = (uint32_t)want;
                if (rb != dst + total) memcpy(dst + total, rb, (size_t)got);
                total += (size_t)got;
                if (rc == S9_FW0210_FILE_EOF_STATUS || (size_t)got < want) break;
            }
            (void)g_fs_ops.file_close(NULL, fobj);
            if (total > 16u) return (int32_t)total;
        }
    }
    if (g_fs_ops.card_read) {
        return g_fs_ops.card_read(NULL, "A:\\S9FONT.BIN", dst, (uint32_t)max_bytes);
    }
    return -1;
}

static void crazy_lut_boot_setup(void) {
    if (!osd_ensure_pool() || !g_crazy_lut.initialized) return;

    /* Load optional full-CJK 24x24 font (A:\S9FONT.BIN) into permanent DRAM via chunked DMA read */
    g_crazy_lut.ext_font_loaded_bytes = 0;
    if (g_osd.ext_font_buf != NULL && g_osd.ext_font_cap >= 16u) {
        int32_t flen = load_ext_font_file(g_osd.ext_font_buf, g_osd.ext_font_cap);
        g_crazy_lut.ext_font_loaded_bytes = flen;
        if (flen > 16) {
            s9_hdr_osd_set_ext_font(g_osd.ext_font_buf, (size_t)flen);
        }
    }

    for (uint8_t ch = 0u; ch < S9_CRAZY_LUT_CHANNELS; ++ch) {
        s9_crazy_lut_set_target_slot(&g_crazy_lut, ch, g_cfg.lut_slot[ch]);
    }

    /* Prefer ram_stage_buf (24-34 MiB) during boot scan/load — fuse_busy is 1 during boot_done==0,
       so pass g_osd.ram_stage_buf directly because HDR fusion has not started yet! */
    uint8_t *scratch = (g_osd.ram_stage_buf != NULL && g_osd.ram_stage_cap >= 0x100000u)
                       ? g_osd.ram_stage_buf : g_osd.fast_io_buf;
    size_t scratch_cap = (g_osd.ram_stage_buf != NULL && g_osd.ram_stage_cap >= 0x100000u)
                         ? g_osd.ram_stage_cap : g_osd.fast_io_cap;
    if (!scratch || scratch_cap < 0x10000u) return;

    /* Auto-detect: only activate Crazy LUTs 1024 (hooks + physical LUT key) when A:\LUTS\ has >= 1 LUT! */
    int found = s9_crazy_lut_scan_sd(&g_crazy_lut, &g_fs_ops, scratch, scratch_cap);
    if (found > 0) {
        (void)s9_crazy_lut_fav_load_sd(&g_crazy_lut, &g_fs_ops, scratch, scratch_cap);
        (void)s9_crazy_lut_install_hooks();
        for (uint8_t ch = 0u; ch < S9_CRAZY_LUT_CHANNELS; ++ch) {
            if (g_cfg.lut_file[ch][0] != '\0') {
                int32_t idx = s9_crazy_lut_find_by_filename(&g_crazy_lut, g_cfg.lut_file[ch]);
                (void)s9_crazy_lut_load_rel_path(&g_crazy_lut, ch, g_cfg.lut_file[ch], idx,
                                                 &g_fs_ops, scratch, scratch_cap);
            }
        }
    }
    s9_crazy_lut_write_diag_log(&g_crazy_lut, &g_fs_ops);
}

static bool str_eq_ascii(const char *a, const char *b) {
    if (!a || !b) return false;
    while (*a && *b) {
        char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a + ('a' - 'A')) : *a;
        char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b + ('a' - 'A')) : *b;
        if (ca != cb) return false;
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0');
}

static bool lut_apply_idx_now(uint8_t ch_idx, int32_t catalog_idx) {
    if (g_state.fuse_busy != 0u || !osd_ensure_pool() || !g_crazy_lut.initialized) {
        g_menu.lut_status = 3u;
        return false;
    }
    (void)s9_crazy_lut_install_hooks();
    if (catalog_idx == -1) {
        /* Always unload, restore clean stock name from 0x1107AD380, and refresh ISP! */
        s9_crazy_lut_unload(&g_crazy_lut, ch_idx);
        (void)s9_crazy_lut_trigger_isp_refresh();
        g_menu.lut_status = 0u;
        return true;
    }
    if (catalog_idx == -2) {
        /* Virtual Favorites view: load directly by g_menu.lut_apply_rel_path */
        const char *rp = g_menu.lut_apply_rel_path;
        if (!rp[0]) {
            g_menu.lut_status = 3u;
            return false;
        }
        if (g_crazy_lut.ch[ch_idx].active && str_eq_ascii(g_crazy_lut.ch[ch_idx].active_rel_path, rp)) {
            g_menu.lut_status = 2u;
            return true;
        }
        size_t scap = 0u;
        uint8_t *sbuf = crazy_lut_scratch_buf(&scap);
        int32_t cidx = s9_crazy_lut_find_by_filename(&g_crazy_lut, rp);
        if (sbuf && scap >= 0x10000u &&
            s9_crazy_lut_load_rel_path(&g_crazy_lut, ch_idx, rp, cidx,
                                       &g_fs_ops, sbuf, scap) == S9_OK) {
            g_menu.lut_status = 2u;
            return true;
        }
        g_menu.lut_status = 3u;
        return false;
    }
    if (catalog_idx < 0 || (uint32_t)catalog_idx >= g_crazy_lut.catalog.count || !g_crazy_lut.catalog.entries) {
        g_menu.lut_status = 3u;
        return false;
    }
    const s9_lut_entry_t *ent = &g_crazy_lut.catalog.entries[catalog_idx];
    if ((ent->flags & S9_LUT_FLAG_DIR) != 0U) {
        return false;
    }
    /* Skip redundant SD read if this exact LUT is already active live! */
    if (s9_crazy_lut_entry_is_active(&g_crazy_lut, ch_idx, ent)) {
        g_menu.lut_status = 2u;
        return true;
    }
    size_t scap = 0u;
    uint8_t *sbuf = crazy_lut_scratch_buf(&scap);
    if (sbuf && scap >= 0x10000u &&
        s9_crazy_lut_load_from_sd(&g_crazy_lut, ch_idx, catalog_idx,
                                  &g_fs_ops, sbuf, scap) == S9_OK) {
        g_menu.lut_status = 2u;
        return true;
    }
    g_menu.lut_status = 3u;
    return false;
}

static void lut_restore_snapshot_now(void) {
    if (!g_menu.lut_snapshot_valid) return;
    g_menu.lut_snapshot_valid = false;
    if (g_state.fuse_busy != 0u || !osd_ensure_pool() || !g_crazy_lut.initialized) return;

    const s9_crazy_lut_channel_t *ch = &g_crazy_lut.ch[0];
    if (g_menu.lut_snap_was_active == 0u) {
        if (ch->active) {
            s9_crazy_lut_unload(&g_crazy_lut, 0u);
            (void)s9_crazy_lut_trigger_isp_refresh();
        }
        g_menu.lut_status = 0u;
    } else if (g_menu.lut_snap_rel_path[0] != '\0') {
        /* Only reload if current active LUT differs from pre-open snapshot */
        bool same = (ch->active != 0u &&
                     str_eq_ascii(ch->active_rel_path, g_menu.lut_snap_rel_path));
        if (!same) {
            size_t scap = 0u;
            uint8_t *sbuf = crazy_lut_scratch_buf(&scap);
            if (sbuf && scap >= 0x10000u) {
                int32_t idx = s9_crazy_lut_find_by_filename(&g_crazy_lut, g_menu.lut_snap_rel_path);
                (void)s9_crazy_lut_load_rel_path(&g_crazy_lut, 0u, g_menu.lut_snap_rel_path,
                                                 idx, &g_fs_ops, sbuf, scap);
            }
        }
        g_menu.lut_status = 2u;
    }
}

/* Wait up to ~120ms for fast-scrolling keys before triggering SD LUT preview load. */
static bool lut_debounce_wait_interrupted(void) {
#if defined(S9_TARGET_VENUS_AARCH64)
    uint64_t frq = s9_effective_cntfrq();
    if (frq == 0ULL) return false;
    uint64_t wait_ticks = (frq * 120ULL) / 1000ULL;
    uint64_t t0 = s9_aarch64_read_cntvct();
    while ((s9_aarch64_read_cntvct() - t0) < wait_ticks) {
        if (g_key_head != g_key_tail || g_state.ui_close_req != 0u) {
            return true;
        }
        __asm__ volatile("yield" ::: "memory");
    }
#endif
    return false;
}

void s9_venus_ui_job_c(void) {
    g_state.ui_job_posted = 0u;

    for (;;) {
        if (g_state.ui_close_req != 0u) {
            g_state.ui_close_req = 0u;
            /* Half-press shutter commits whatever live preview is on screen so user can shoot immediately */
            bool was_dirty = g_menu.dirty || g_menu.lut_snapshot_valid;
            g_menu.menu_open = false;
            g_menu.active_tab = (uint8_t)S9_MENU_TAB_HDR;
            g_menu.tab_focus = false;
            g_menu.lut_preview_requested = false;
            g_menu.lut_cancel_requested = false;
            g_menu.lut_commit_requested = false;
            g_menu.lut_open_native_requested = false;
            g_menu.lut_snapshot_valid = false;
            g_menu.cfg_save_failed = false;
            g_lut_hold_state = 0u;
            g_set_hold_state = 0u;
            osd_close_layer();
            (void)s9_venus_sync_aeb_drive();
            if (was_dirty && g_state.fuse_busy == 0u) {
                if (!save_cfg_to_sd() && osd_open_layer()) {
                    g_state.hud_hold_ticks = 4u;
                }
            }
            if (g_crazy_lut.initialized && g_state.fuse_busy == 0u) {
                s9_crazy_lut_write_diag_log(&g_crazy_lut, &g_fs_ops);
            }
            return;
        }

        uint8_t prev_mode = g_menu.cfg.mode;
        bool changed = false;
        for (;;) {
            s9_hdr_key_t k = key_ring_pop();
            if (k == S9_KEY_NONE) break;
            if (s9_hdr_menu_handle_key(&g_menu, k)) {
                changed = true;
            }
        }

        if (g_menu.aeb_learn_requested) {
            g_menu.aeb_learn_requested = false;
            s9_venus_learn_aeb_step();
            sync_dcim_watermark_from_sd();
            changed = true;
        } else if (prev_mode == (uint8_t)S9_HDR_MODE_OFF &&
                   g_menu.cfg.mode != (uint8_t)S9_HDR_MODE_OFF) {
            /* Advance DCF watermark past any photos taken while HDR_MODE was OFF! */
            sync_dcim_watermark_from_sd();
        }

        if (g_menu.lut_dir_enter_requested) {
            g_menu.lut_dir_enter_requested = false;
            if (g_state.fuse_busy == 0u && osd_ensure_pool() && g_crazy_lut.initialized) {
                size_t scap = 0u;
                uint8_t *sbuf = crazy_lut_scratch_buf(&scap);
                if (sbuf && scap >= 0x10000u &&
                    s9_crazy_lut_enter_dir(&g_crazy_lut, g_menu.lut_dir_target,
                                           g_menu.lut_cursor, g_menu.lut_scroll,
                                           &g_fs_ops, sbuf, scap)) {
                    g_menu.lut_cursor = 0u;
                    g_menu.lut_scroll = 0u;
                    /* If first item inside the entered folder is a LUT file, queue live preview! */
                    if (g_crazy_lut.catalog.count > 0u && g_crazy_lut.catalog.entries != NULL &&
                        (g_crazy_lut.catalog.entries[0].flags & S9_LUT_FLAG_DIR) == 0u) {
                        g_menu.lut_apply_ch = 0u;
                        g_menu.lut_apply_idx = 0;
                        g_menu.lut_preview_requested = true;
                    }
                }
            }
            changed = true;
        }

        if (g_menu.lut_dir_leave_requested) {
            g_menu.lut_dir_leave_requested = false;
            if (g_state.fuse_busy == 0u && osd_ensure_pool() && g_crazy_lut.initialized) {
                size_t scap = 0u;
                uint8_t *sbuf = crazy_lut_scratch_buf(&scap);
                uint16_t prev_cur = 0u, prev_scr = 0u;
                if (sbuf && scap >= 0x10000u &&
                    s9_crazy_lut_leave_dir(&g_crazy_lut, &prev_cur, &prev_scr,
                                           &g_fs_ops, sbuf, scap)) {
                    g_menu.lut_cursor = prev_cur;
                    g_menu.lut_scroll = prev_scr;
                }
            }
            changed = true;
        }

        if (g_menu.lut_rescan_requested) {
            g_menu.lut_rescan_requested = false;
            if (g_state.fuse_busy == 0u && osd_ensure_pool() && g_crazy_lut.initialized) {
                size_t scap = 0u;
                uint8_t *sbuf = crazy_lut_scratch_buf(&scap);
                if (sbuf && scap >= 0x10000u) {
                    (void)s9_crazy_lut_scan_sd(&g_crazy_lut, &g_fs_ops, sbuf, scap);
                    s9_crazy_lut_write_diag_log(&g_crazy_lut, &g_fs_ops);
                }
            }
            changed = true;
        }

        if (g_menu.lut_fav_save_requested) {
            g_menu.lut_fav_save_requested = false;
            if (g_state.fuse_busy == 0u && osd_ensure_pool() && g_crazy_lut.initialized) {
                size_t scap = 0u;
                uint8_t *sbuf = crazy_lut_scratch_buf(&scap);
                if (sbuf && scap >= 0x1000u) {
                    (void)s9_crazy_lut_fav_save_sd(&g_crazy_lut, &g_fs_ops, sbuf, scap);
                }
            }
            changed = true;
        }

        if (g_menu.lut_cancel_requested) {
            g_menu.lut_cancel_requested = false;
            g_menu.lut_preview_requested = false;
            g_menu.lut_commit_requested = false;
            lut_restore_snapshot_now();
            changed = true;
        }

        if (g_menu.lut_commit_requested || g_menu.lut_apply_requested) {
            g_menu.lut_commit_requested = false;
            g_menu.lut_apply_requested = false;
            g_menu.lut_preview_requested = false;
            (void)lut_apply_idx_now((uint8_t)(g_menu.lut_apply_ch & 1u), g_menu.lut_apply_idx);
            s9_crazy_lut_write_diag_log(&g_crazy_lut, &g_fs_ops);
            changed = true;
        }

        if (!changed && !g_osd.is_open && !g_menu.lut_preview_requested) return;

        if (g_menu.cfg.raw14_en != g_state.last_raw14_en) {
            (void)s9_venus_apply_raw14(g_menu.cfg.raw14_en != 0u);
        }

        if (g_menu.menu_open) {
            if (!g_osd.is_open) {
                if (!osd_open_layer()) {
                    g_menu.menu_open = false;
                    g_ui_hook_open = 0u;
                    return;
                }
            } else {
                (void)osd_present_current();
            }

            /* Debounced real-time 60fps LUT preview: cursor already rendered above with 0ms lag! */
            if (g_menu.lut_preview_requested && g_menu.active_tab == (uint8_t)S9_MENU_TAB_LUT) {
                if (lut_debounce_wait_interrupted()) {
                    continue; /* User kept scrolling/tapping — process new keys immediately! */
                }
                g_menu.lut_preview_requested = false;
                g_menu.lut_status = 1u;
                (void)osd_present_current();
                (void)lut_apply_idx_now((uint8_t)(g_menu.lut_apply_ch & 1u), g_menu.lut_apply_idx);
                (void)osd_present_current();
                if (g_key_head != g_key_tail || g_state.ui_close_req != 0u) {
                    continue;
                }
            }
            return;
        } else {
            g_ui_hook_open = 0u;
            g_lut_hold_state = 0u;
            g_set_hold_state = 0u;
            if (g_osd.is_open && g_menu.busy != S9_HDR_FUSING) {
                osd_close_layer();
            } else if (g_osd.is_open) {
                (void)osd_present_current();
            }
            (void)s9_venus_sync_aeb_drive();
            if (g_menu.dirty && g_state.fuse_busy == 0u) {
                if (!save_cfg_to_sd()) {
                    g_state.hud_hold_ticks = 4u;
                    if (!g_osd.is_open) {
                        (void)osd_open_layer();
                    } else {
                        (void)osd_present_hud_only();
                    }
                }
            }
            if (g_crazy_lut.initialized && g_state.fuse_busy == 0u) {
                s9_crazy_lut_write_diag_log(&g_crazy_lut, &g_fs_ops);
            }
            if (g_menu.fuse_now_requested) {
                post_fuse_worker();
            }
            if (g_menu.lut_open_native_requested) {
                g_menu.lut_open_native_requested = false;
#if defined(S9_TARGET_VENUS_AARCH64)
                /* Allow ~15ms for stock GC355 OSD restore before posting native LUT press+release */
                uint64_t frq = s9_effective_cntfrq();
                if (frq > 0ULL) {
                    uint64_t wait_t = (frq * 15ULL) / 1000ULL;
                    uint64_t t0 = s9_aarch64_read_cntvct();
                    while ((s9_aarch64_read_cntvct() - t0) < wait_t) {
                        __asm__ volatile("yield" ::: "memory");
                    }
                }
                uint32_t press_pkt[S9_HWKEY_PKT_BYTES / 4u];
                uint32_t rel_pkt[S9_HWKEY_PKT_BYTES / 4u];
                memcpy(press_pkt, g_lut_handoff_pkt, S9_HWKEY_PKT_BYTES);
                press_pkt[8]  |= S9_HWKEY_B2_LUT;
                press_pkt[9]  |= S9_HWKEY_B2_LUT;
                press_pkt[10]  = 0u;
                press_pkt[11]  = 0u;

                memcpy(rel_pkt, press_pkt, S9_HWKEY_PKT_BYTES);
                rel_pkt[8]    &= ~S9_HWKEY_B2_LUT;
                rel_pkt[9]     = 0u;
                rel_pkt[10]    = 0u;
                rel_pkt[11]    = S9_HWKEY_B2_LUT;

                fw_key_dispatch_fn dispatch = (fw_key_dispatch_fn)(uintptr_t)S9_FW0210_P06_KEY_TARGET_ADDR;
                dispatch(1u, press_pkt);
                dispatch(1u, rel_pkt);
#endif
            }
            return;
        }
    }
}

/* ---------------- Entry Points Called From s9_venus_entry.S ---------------- */

void s9_venus_init_c(void) {
    s9_freestanding_heap_reset();
    memset(&g_state, 0, sizeof(g_state));
    memset(&g_osd, 0, sizeof(g_osd));
    s9_crazy_lut_reset_runtime(&g_crazy_lut);
    s9_hdr_menu_init(&g_menu);
    g_state.magic = 0x52444853u; /* 'SHDR' */
    g_state.wait_ticks = 6u;     /* ~6s post-boot delay for SD mount */
    g_lut_hold_state = 0u;
}

static void install_key_hook_once(void);

void s9_venus_warm_boot_c(void) {
    /* Soft power-off/on with DRAM retained: re-arm boot supervisor cleanly (0 immediate SD I/O) */
    g_key_head = 0u;
    g_key_tail = 0u;
    g_ui_hook_open = 0u;
    g_drain_b[0] = g_drain_b[1] = g_drain_b[2] = 0u;
    g_wake_key_held = 0u;
    g_lut_hold_state = 0u;
    g_osd.is_open = false;
    g_osd.pool_ready = false;
    g_osd.fast_io_buf = NULL;
    g_osd.fast_io_cap = 0u;
    g_osd.fast_dma_buf = NULL;
    g_osd.fast_dma_cap = 0u;
    g_osd.crazy_lut_buf = NULL;
    g_osd.crazy_lut_cap = 0u;
    g_osd.ext_font_buf = NULL;
    g_osd.ext_font_cap = 0u;
    s9_hdr_osd_set_ext_font(NULL, 0u);
    g_osd.ram_stage_buf = NULL;
    g_osd.ram_stage_cap = 0u;
    g_osd.smp_scratch_buf = NULL;
    g_osd.smp_scratch_cap = 0u;
    s9_crazy_lut_reset_runtime(&g_crazy_lut);
    s9_freestanding_set_arena(NULL, 0u);
    memset(&g_smp_slot, 0, sizeof(g_smp_slot));
    g_bis_head = 0u;
    g_bis_count = 0u;
    g_aeb_snap_valid = 0u;
    if (!g_cfg.mode_check) {
        install_key_hook_once(); /* Self-heal P06 key hook if ROM unpacked over 0x11C9E6D90 */
    }
    (void)s9_venus_apply_raw14(g_menu.cfg.raw14_en != 0u);
    (void)s9_venus_sync_aeb_drive();
    g_menu.menu_open = false;
    g_menu.busy = S9_HDR_IDLE;
    g_state.ui_job_posted = 0u;
    g_state.ui_close_req = 0u;
    g_state.shutter_held = 0u;
    g_state.shutter_armed = 0u;
    g_state.shutter_idle_ticks = 0u;
    g_state.probe_retries = 0u;
    if (g_state.fuse_busy == 0u) {
        g_state.boot_done = 0u; /* Re-read S9HDR.CFG & refresh DCIM watermark on +4s worker */
        g_state.tick_count = 0u;
        g_state.wait_ticks = 4u;
        g_state.post_retries = 0u;
        g_state.job_state = 0u;
    }
}

void s9_venus_tick_c(void) {
    g_state.wall_seconds += 1u;

    /* 1) Initial post-boot job (~6s after power-on) */
    if (g_state.job_state == 0u) {
        g_state.tick_count += 1u;
        if (g_state.tick_count < g_state.wait_ticks) return;
        uint8_t rec = *(volatile const uint8_t *)(uintptr_t)S9_FW0210_REC_SIGNAL_ADDR;
        if (rec != 0u) return;

        g_state.job_state = 1u;
        g_state.job_zero_arg = 0u;
        fw_job_post_fn post_fn = (fw_job_post_fn)(uintptr_t)S9_FW0210_JOB_POST_ADDR;
        if (post_fn(s9_venus_entry_job, 0u, 0u, &g_state.job_zero_arg) != 0) {
            g_state.post_retries += 1u;
            g_state.job_state = (g_state.post_retries < 3u) ? 0u : 2u;
        }
        return;
    }

    if (g_state.boot_done == 0u) return;

    /* 1 Hz backstop for physical SET long-press (>=450ms -> Favorite toggle) inside LUT sidebar */
    if (g_ui_hook_open != 0u && g_set_hold_state == 1u &&
        g_menu.active_tab == (uint8_t)S9_MENU_TAB_LUT) {
        uint64_t frq = s9_effective_cntfrq();
        uint64_t now = s9_aarch64_read_cntvct();
        if (frq > 0ULL && (((now - g_set_press_t0) * 1000ULL) / frq) >= S9_SET_LONG_PRESS_MS) {
            g_set_hold_state = 2u;
            key_ring_push(S9_KEY_FAV_TOGGLE);
            schedule_ui_job();
        }
    }

    /* 1 Hz backstop for physical LUT long-press in case key-scan packet only fires on press/release */
    if (g_ui_hook_open == 0u && g_lut_hold_state == 1u &&
        g_state.fuse_busy == 0u && g_crazy_lut.initialized && g_crazy_lut.catalog.count > 0u) {
        uint64_t frq = s9_effective_cntfrq();
        uint64_t now = s9_aarch64_read_cntvct();
        if (frq > 0ULL && (((now - g_lut_press_t0) * 1000ULL) / frq) >= S9_LUT_LONG_PRESS_MS) {
            /* Release is already drained by g_drain_b[2] + g_wake_key_held; never leave a stale state! */
            g_lut_hold_state = 0u;
            g_ui_hook_open = 1u;
            g_wake_key_held = 1u;
            g_drain_b[2] |= S9_HWKEY_B2_LUT;
            key_ring_push(S9_KEY_OPEN_LUT);
            schedule_ui_job();
        }
    }

    /* Self-heal P06 key hook & (when SD:\LUTS has >=1 LUT) Crazy LUT hooks at 1 Hz */
    install_key_hook_once();
    if (g_crazy_lut.initialized && g_crazy_lut.catalog.count > 0u) {
        (void)s9_crazy_lut_install_hooks();
        static uint32_t s_last_lut_log_hits = 0u;
        static uint32_t s_last_lut_log_sec  = 0u;
        uint32_t cur_hits = g_crazy_lut.gen_hook_hits + g_crazy_lut.load_hook_hits;
        if (cur_hits != s_last_lut_log_hits &&
            g_state.fuse_busy == 0u && !g_osd.is_open &&
            (g_state.wall_seconds - s_last_lut_log_sec) >= 4u) {
            s_last_lut_log_hits = cur_hits;
            s_last_lut_log_sec  = g_state.wall_seconds;
            s9_crazy_lut_write_diag_log(&g_crazy_lut, &g_fs_ops);
        }
    }

    /*
     * 2) OSD Layer 0 lifecycle:
     *    NEVER poll closed-only display gates while our own Layer 0 is open (enabling
     *    Layer 0 flips those gates to 0, which previously auto-closed the menu after 2-3s!).
     *    Only force-close on active video recording (`rec != 0`) or HUD completion timer.
     */
    if (g_osd.is_open) {
        uint8_t rec_now = *(volatile const uint8_t *)(uintptr_t)S9_FW0210_REC_SIGNAL_ADDR;
        if (rec_now != 0u) {
            g_ui_hook_open = 0u;
            g_state.ui_close_req = 1u;
            schedule_ui_job();
        } else if (!g_menu.menu_open && g_menu.busy != S9_HDR_FUSING && g_state.hud_hold_ticks > 0u) {
            g_state.hud_hold_ticks -= 1u;
            if (g_state.hud_hold_ticks == 0u) {
                g_menu.busy = S9_HDR_IDLE;
                g_menu.cfg_save_failed = false;
                g_ui_hook_open = 0u;
                g_state.ui_close_req = 1u;
                schedule_ui_job();
            }
        }
    }

    /* 3) Resident 1 Hz shutter + DCF monitor (works even when EEPROM 0x10F825A64 stays static!) */
    if (g_state.fuse_busy != 0u || g_state.job_state == 1u) return;
    uint8_t rec = *(volatile const uint8_t *)(uintptr_t)S9_FW0210_REC_SIGNAL_ADDR;
    if (rec != 0u || g_state.shutter_held != 0u) {
        g_state.shutter_idle_ticks = 0u;
        return;
    }

    if (g_menu.fuse_now_requested) {
        post_fuse_worker();
        return;
    }

    uint16_t cur_folder = *(volatile const uint16_t *)(uintptr_t)S9_FW0210_DCF_FOLDER_RO_ADDR;
    uint16_t cur_num    = *(volatile const uint16_t *)(uintptr_t)S9_FW0210_DCF_FILENUM_RO_ADDR;
    if (g_state.dcf_base_folder >= 100u) cur_folder = g_state.dcf_base_folder;
    g_menu.dcf_folder  = cur_folder;
    g_menu.dcf_filenum = (g_state.dcf_base_num > cur_num) ? g_state.dcf_base_num : cur_num;

    if (g_menu.cfg.mode == (uint8_t)S9_HDR_MODE_OFF) {
        if (cur_folder >= 100u && cur_num > 0u &&
            (cur_folder > g_state.dcf_base_folder ||
             (cur_folder == g_state.dcf_base_folder && cur_num > g_state.dcf_base_num))) {
            g_state.dcf_base_folder = cur_folder;
            g_state.dcf_base_num    = cur_num;
            g_state.dcf_seen_num    = cur_num;
        }
        g_state.shutter_armed = 0u;
        g_state.shutter_idle_ticks = 0u;
        g_state.dcf_stable_ticks = 0u;
        return;
    }

    /* Primary trigger: physical SHUTTER_FULL seen by P06 hook -> wait 3s after release to let SD flush */
    if (g_state.shutter_armed != 0u) {
        g_state.shutter_idle_ticks += 1u;
        if (g_state.shutter_idle_ticks >= 3u) {
            g_state.shutter_idle_ticks = 0u;
            post_fuse_worker();
            return;
        }
    }

    /* Secondary trigger: DCF counter delta >= 3 (for emulation or external remote shutter) */
    if (cur_folder < 100u || cur_num == 0u) return;
    if (g_state.dcf_base_folder == 0u) {
        g_state.dcf_base_folder = cur_folder;
        g_state.dcf_base_num    = cur_num;
        g_state.dcf_seen_num    = cur_num;
        return;
    }

    int32_t delta = (cur_folder == g_state.dcf_base_folder)
                        ? ((int32_t)cur_num - (int32_t)g_state.dcf_base_num)
                        : (int32_t)cur_num;
    if (delta < 3) {
        g_state.dcf_seen_num = cur_num;
        g_state.dcf_stable_ticks = 0u;
        return;
    }

    if (cur_num != g_state.dcf_seen_num) {
        g_state.dcf_seen_num = cur_num;
        g_state.dcf_stable_ticks = 1u;
        return;
    }
    g_state.dcf_stable_ticks += 1u;
    if (g_state.dcf_stable_ticks >= 2u) {
        g_state.dcf_stable_ticks = 0u;
        post_fuse_worker();
    }
}

/* ---------------- File Existence, DCIM Trio Discovery & Fusion ---------------- */

static bool venus_file_exists(const char *path) {
    if (!g_fs_ops.file_open || !g_fs_ops.file_close || !path || !path[0]) return false;
    memset(g_probe_fobj, 0, sizeof(g_probe_fobj));
    if (g_fs_ops.file_open(g_fs_ops.user_ctx, g_probe_fobj, path, S9_VENUS_MODE_READ) != 0U) {
        return false;
    }
    (void)g_fs_ops.file_close(g_fs_ops.user_ctx, g_probe_fobj);
    return true;
}

static void build_dcim_ext_path(char *dst, size_t cap, uint16_t folder, uint16_t num,
                                char prefix, const char *suffix_ext) {
    str_buf_t sb;
    sb_init(&sb, dst, cap);
    sb_str(&sb, "A:\\DCIM\\");
    sb_u64(&sb, folder);
    sb_str(&sb, "_PANA\\");
    sb_ch(&sb, prefix);
    sb_u64(&sb, folder);
    sb_ch(&sb, (char)('0' + ((num / 1000u) % 10u)));
    sb_ch(&sb, (char)('0' + ((num / 100u)  % 10u)));
    sb_ch(&sb, (char)('0' + ((num / 10u)   % 10u)));
    sb_ch(&sb, (char)('0' + (num % 10u)));
    sb_str(&sb, suffix_ext);
}

static void build_dcim_rw2_path(char *dst, size_t cap, uint16_t folder, uint16_t num, char prefix) {
    build_dcim_ext_path(dst, cap, folder, num, prefix, ".RW2");
}

static void build_dcim_jpg_path(char *dst, size_t cap, uint16_t folder, uint16_t num, char prefix) {
    build_dcim_ext_path(dst, cap, folder, num, prefix, ".JPG");
}

/* Same-directory 8.3 .TMP path inside A:\DCIM\<folder>_PANA\ so DFS_RENAME succeeds without copying */
static void build_dcim_tmp_path(char *dst, size_t cap, uint16_t folder, const char *filename) {
    str_buf_t sb;
    sb_init(&sb, dst, cap);
    sb_str(&sb, "A:\\DCIM\\");
    sb_u64(&sb, folder);
    sb_str(&sb, "_PANA\\");
    sb_str(&sb, filename);
}

/* Probe whether DCF slot <folder>-<num> exists on SD (.RW2 and/or .JPG, P or _ prefix) */
static bool dcim_slot_probe_ex(uint16_t folder, uint16_t num,
                               bool *out_has_rw2, bool *out_has_jpg, char *out_prefix) {
    bool hr = false, hj = false;
    char pfx = 'P';

    build_dcim_ext_path(g_probe_path, sizeof(g_probe_path), folder, num, 'P', ".RW2");
    if (venus_file_exists(g_probe_path)) { hr = true; pfx = 'P'; }
    else {
        build_dcim_ext_path(g_probe_path, sizeof(g_probe_path), folder, num, '_', ".RW2");
        if (venus_file_exists(g_probe_path)) { hr = true; pfx = '_'; }
    }

    build_dcim_ext_path(g_probe_path, sizeof(g_probe_path), folder, num, pfx, ".JPG");
    if (venus_file_exists(g_probe_path)) { hj = true; }
    else if (!hr) {
        char alt = (pfx == 'P') ? '_' : 'P';
        build_dcim_ext_path(g_probe_path, sizeof(g_probe_path), folder, num, alt, ".JPG");
        if (venus_file_exists(g_probe_path)) { hj = true; pfx = alt; }
    }

    if (out_has_rw2) *out_has_rw2 = hr;
    if (out_has_jpg) *out_has_jpg = hj;
    if (out_prefix)  *out_prefix  = pfx;
    return (hr || hj);
}

static bool dcim_slot_probe(uint16_t folder, uint16_t num, bool *out_has_rw2, char *out_prefix) {
    return dcim_slot_probe_ex(folder, num, out_has_rw2, NULL, out_prefix);
}

/* Advance DCF watermark past any photos already present on SD before boot */
static void sync_dcim_watermark_from_sd(void) {
    uint16_t folder = *(volatile const uint16_t *)(uintptr_t)S9_FW0210_DCF_FOLDER_RO_ADDR;
    uint16_t num    = *(volatile const uint16_t *)(uintptr_t)S9_FW0210_DCF_FILENUM_RO_ADDR;
    if (folder < 100u) folder = 100u;

    uint16_t best_num = num;
    uint32_t misses = 0u;
    uint16_t probe_start = (num > 0u) ? (uint16_t)(num + 1u) : 1u;
    for (uint32_t step = 0u; step < 128u && (uint32_t)probe_start + step <= 9999u; ++step) {
        uint16_t cand = (uint16_t)(probe_start + step);
        if (dcim_slot_probe(folder, cand, NULL, NULL)) {
            best_num = cand;
            misses = 0u;
        } else {
            misses += 1u;
            if (misses >= 4u) break;
        }
    }

    /* Also check if camera rolled over to <folder+1>_PANA\P<folder+1>0001 */
    if (dcim_slot_probe((uint16_t)(folder + 1u), 1u, NULL, NULL)) {
        folder = (uint16_t)(folder + 1u);
        best_num = 1u;
        misses = 0u;
        for (uint16_t cand = 2u; cand <= 128u; ++cand) {
            if (dcim_slot_probe(folder, cand, NULL, NULL)) {
                best_num = cand;
                misses = 0u;
            } else if (++misses >= 4u) {
                break;
            }
        }
    }

    g_state.dcf_base_folder = folder;
    g_state.dcf_base_num    = best_num;
    g_state.dcf_seen_num    = best_num;
    g_menu.dcf_folder       = folder;
    g_menu.dcf_filenum      = best_num;
}

static void install_key_hook_once(void) {
    uint32_t cur = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_P06_KEY_HOOK_ADDR;
    int64_t delta = (int64_t)(uintptr_t)s9_venus_entry_key_hook - (int64_t)S9_FW0210_P06_KEY_HOOK_ADDR;
    uint32_t bl_insn = 0x94000000u | ((uint32_t)(delta >> 2) & 0x03FFFFFFu);
    if (cur == bl_insn) {
        g_state.key_hook_installed = 1u;
    } else if (cur == S9_FW0210_P06_KEY_HOOK_INSN) {
        s9_aarch64_patch_insn_u32(S9_FW0210_P06_KEY_HOOK_ADDR, bl_insn);
        g_state.key_hook_installed = 1u;
    }
}

/* ---------------- In-RAM Stage Stream (With Seamless SD Spillover) ---------------- */

static uint8_t *get_scratch_seq_buf(size_t *out_cap) {
    size_t cap = 0u;
    uint8_t *buf = get_active_io_buf(&cap);
    if (buf == g_osd.fast_io_buf && cap >= S9_FW0210_FAST_IO_BYTES) {
        /* Second 256 KiB half reserved exclusively for scratch writer! */
        buf += (S9_FW0210_FAST_IO_BYTES / 2u);
        cap  = (S9_FW0210_FAST_IO_BYTES / 2u);
    }
    *out_cap = cap;
    return buf;
}

static bool g_scratch_used_ram = false;
static bool g_scratch_used_sd  = false;

static size_t ram_stage_write(void *ctx, const void *buf, size_t size) {
    s9_ram_stage_io_t *m = (s9_ram_stage_io_t *)ctx;
    if (!m || m->overflow) return 0u;
    if (size == 0u) return 0u;

    if (m->spilled_sd) {
        if (!s9_io_write_exact(&g_scratch_w_io, buf, size)) {
            m->overflow = true;
            return 0u;
        }
        m->pos += size;
        if (m->pos > m->len) m->len = m->pos;
        return size;
    }

    if (m->pos + size <= m->cap) {
        memcpy(m->base + m->pos, buf, size);
        m->pos += size;
        if (m->pos > m->len) m->len = m->pos;
        return size;
    }

    /* High-ISO 14-bit V8 strip payload exceeded DRAM pool: spill seamlessly to A:\S9HDR.TMP! */
    if (m->can_spill_sd) {
        size_t scap = 0u;
        uint8_t *sbuf = get_scratch_seq_buf(&scap);
        if (s9_venus_io_open_seq_writer(&g_scratch_w_ctx, &g_fs_ops, "A:\\S9HDR.TMP",
                                        sbuf, scap, &g_scratch_w_io) == S9_OK) {
            bool ok = (m->len == 0u) || s9_io_write_exact(&g_scratch_w_io, m->base, m->len);
            if (ok && s9_io_write_exact(&g_scratch_w_io, buf, size)) {
                m->spilled_sd = true;
                g_scratch_used_ram = false;
                g_scratch_used_sd  = true;
                m->pos += size;
                m->len = m->pos;
                return size;
            }
            (void)s9_io_close(&g_scratch_w_io);
        }
    }

    m->overflow = true;
    return 0u;
}

static size_t ram_stage_read(void *ctx, void *buf, size_t size) {
    s9_ram_stage_io_t *m = (s9_ram_stage_io_t *)ctx;
    if (!m || m->pos >= m->len) return 0u;
    size_t rem = m->len - m->pos;
    size_t take = (size < rem) ? size : rem;
    memcpy(buf, m->base + m->pos, take);
    m->pos += take;
    return take;
}

static int ram_stage_seek(void *ctx, int64_t offset, s9_seek_whence_t whence) {
    s9_ram_stage_io_t *m = (s9_ram_stage_io_t *)ctx;
    if (!m) return -1;
    int64_t target = 0;
    if (whence == S9_SEEK_SET) target = offset;
    else if (whence == S9_SEEK_CUR) target = (int64_t)m->pos + offset;
    else if (whence == S9_SEEK_END) target = (int64_t)m->len + offset;
    else return -1;
    if (target < 0 || (size_t)target > m->cap) return -1;
    m->pos = (size_t)target;
    if (m->pos > m->len) m->len = m->pos;
    return 0;
}

static int64_t ram_stage_tell(void *ctx) {
    s9_ram_stage_io_t *m = (s9_ram_stage_io_t *)ctx;
    return m ? (int64_t)m->pos : -1;
}

static int ram_stage_close(void *ctx) {
    s9_ram_stage_io_t *m = (s9_ram_stage_io_t *)ctx;
    if (!m) return -1;
    if (m->spilled_sd) {
        int rc = s9_io_close(&g_scratch_w_io);
        return (rc == S9_OK && !m->overflow) ? 0 : -1;
    }
    return !m->overflow ? 0 : -1;
}

static void ram_stage_open(s9_ram_stage_io_t *m, uint8_t *base, size_t cap,
                           bool reset_len, bool allow_seek, s9_io_t *out_io) {
    m->base = base;
    m->cap  = cap;
    if (reset_len) m->len = 0u;
    m->pos = 0u;
    m->overflow = false;
    m->can_spill_sd = false;
    m->spilled_sd   = false;
    memset(out_io, 0, sizeof(*out_io));
    out_io->ctx   = m;
    out_io->read  = ram_stage_read;
    out_io->write = ram_stage_write;
    out_io->seek  = allow_seek ? ram_stage_seek : NULL;
    out_io->tell  = ram_stage_tell;
    out_io->close = ram_stage_close;
}

static int venus_write_mem_to_sd(const char *dst_path, const uint8_t *data, size_t total_len) {
    if (!dst_path || !data || total_len == 0u || !g_fs_ops.write_file || !g_fs_ops.append_file) {
        return S9_ERR_IO;
    }
    const size_t max_chunk = 524288u; /* 512 KiB chunks */
    size_t done = 0u;
    bool first = true;
    while (done < total_len) {
        uint32_t chunk = (total_len - done > max_chunk) ? (uint32_t)max_chunk : (uint32_t)(total_len - done);
        uint64_t t0 = g_fs_ops.now_ticks ? g_fs_ops.now_ticks() : 0u;
        int32_t wr = first ? g_fs_ops.write_file(g_fs_ops.user_ctx, dst_path, data + done, chunk)
                           : g_fs_ops.append_file(g_fs_ops.user_ctx, dst_path, data + done, chunk);
        if (g_fs_ops.now_ticks) g_io_stats.write_ticks += (g_fs_ops.now_ticks() - t0);
        if (first) g_io_stats.write_calls += 1u; else g_io_stats.append_calls += 1u;
        first = false;
        if (wr < 0 || (uint32_t)wr != chunk) return S9_ERR_IO;
        g_io_stats.bytes_written += (uint64_t)chunk;
        done += (size_t)chunk;
    }
    return S9_OK;
}

static int venus_scratch_open_write(void *ctx, s9_io_t *out_w) {
    (void)ctx;
    (void)osd_ensure_pool();
    g_scratch_used_ram = false;
    g_scratch_used_sd  = false;
    if (g_osd.ram_stage_buf != NULL && g_osd.ram_stage_cap >= 0x1000000u) {
        g_scratch_used_ram = true;
        ram_stage_open(&g_ram_stage, g_osd.ram_stage_buf, g_osd.ram_stage_cap, true, false, out_w);
        g_ram_stage.can_spill_sd = true;
        return S9_OK;
    }
    g_scratch_used_sd = true;
    size_t cap = 0u;
    uint8_t *buf = get_scratch_seq_buf(&cap);
    return s9_venus_io_open_seq_writer(&g_scratch_w_ctx, &g_fs_ops, "A:\\S9HDR.TMP",
                                       buf, cap, out_w);
}

static int venus_scratch_open_read(void *ctx, s9_io_t *out_r) {
    (void)ctx;
    if (g_scratch_used_ram && !g_ram_stage.spilled_sd) {
        ram_stage_open(&g_ram_stage, g_osd.ram_stage_buf, g_osd.ram_stage_cap, false, true, out_r);
        return S9_OK;
    }
    return s9_venus_io_open(&g_scratch_r_ctx, &g_fs_ops, "A:\\S9HDR.TMP",
                            S9_VENUS_MODE_READ, out_r);
}

/* Stream-copy src_path -> dst_path in 256 KiB chunks, optionally patching MPF offsets in chunk 0 */
static int venus_copy_file_patched(const char *src_path,
                                   const char *dst_path,
                                   const s9_jpeg_mpf_patch_t *mpf_patch) {
    if (!src_path || !dst_path || !g_fs_ops.file_open || !g_fs_ops.file_read ||
        !g_fs_ops.file_close || !g_fs_ops.write_file || !g_fs_ops.append_file) {
        return S9_ERR_IO;
    }
    memset(g_probe_fobj, 0, sizeof(g_probe_fobj));
    if (g_fs_ops.file_open(g_fs_ops.user_ctx, g_probe_fobj, src_path, S9_VENUS_MODE_READ) != 0U) {
        return S9_ERR_IO;
    }

    size_t bcap = 0u;
    uint8_t *buf = get_active_io_buf(&bcap);
    if (buf == g_io_chunk_buf) {
        /* If 256 KiB pool unavailable, use 64 KiB DMA buffer so chunk 0 covers APP2 MPF (@ ~52 KB)! */
        buf = g_dma_read_buf;
        bcap = sizeof(g_dma_read_buf);
    }

    bool first = true;
    int rc = S9_OK;
    for (;;) {
        uint32_t got = 0u;
        uint32_t st = g_fs_ops.file_read(g_fs_ops.user_ctx, g_probe_fobj, buf, (uint32_t)bcap, &got);
        if (st != 0U && st != S9_FW0210_FILE_EOF_STATUS) {
            rc = S9_ERR_IO;
            break;
        }
        if (got == 0u) break;
        if (first && mpf_patch && mpf_patch->valid) {
            size_t need_len = (size_t)mpf_patch->entry0_size_off + 4u;
            if ((size_t)mpf_patch->entry1_size_off + 4u > need_len) need_len = (size_t)mpf_patch->entry1_size_off + 4u;
            if ((size_t)mpf_patch->entry1_off_off  + 4u > need_len) need_len = (size_t)mpf_patch->entry1_off_off  + 4u;
            if (mpf_patch->has_entry2) {
                if ((size_t)mpf_patch->entry2_size_off + 4u > need_len) need_len = (size_t)mpf_patch->entry2_size_off + 4u;
                if ((size_t)mpf_patch->entry2_off_off  + 4u > need_len) need_len = (size_t)mpf_patch->entry2_off_off  + 4u;
            }
            if (mpf_patch->has_xmp_gc && mpf_patch->xmp_body_cap > 0u) {
                size_t xend = (size_t)mpf_patch->xmp_body_off + (size_t)mpf_patch->xmp_body_cap;
                if (xend > need_len) need_len = xend;
            }
            if (need_len > (size_t)got) {
                rc = S9_ERR_IO;
                break;
            }
            s9_jpeg_apply_mpf_patch_mem(buf, (size_t)got, mpf_patch);
        }
        int32_t wr = first ? g_fs_ops.write_file(g_fs_ops.user_ctx, dst_path, buf, got)
                           : g_fs_ops.append_file(g_fs_ops.user_ctx, dst_path, buf, got);
        first = false;
        if (wr < 0 || (uint32_t)wr != got) {
            rc = S9_ERR_IO;
            break;
        }
        if (st == S9_FW0210_FILE_EOF_STATUS || got < (uint32_t)bcap) {
            break;
        }
    }
    (void)g_fs_ops.file_close(g_fs_ops.user_ctx, g_probe_fobj);
    return rc;
}

typedef int32_t  (*fw_rtos_sem_fn)(uint32_t sem_id);
typedef uint32_t (*fw_dcf_del_path_fn)(const char *full_path);
typedef uint32_t (*fw_dcf_commit_fn)(uint32_t drive_idx, uint32_t flags);

static char g_del_dcim_path[64];

static bool venus_dcf_sync_ready(void) {
    uint64_t p09 = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    if (p09 != S9_FW0210_P09_ANCHOR_VALUE) return false;
    uint32_t del_i1 = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_DCF_DELETE_PATH_ADDR + 4ULL);
    uint32_t cmt_i1 = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_DCF_COMMIT_ADDR + 4ULL);
    return (del_i1 == S9_FW0210_DCF_DELETE_INSN1 && cmt_i1 == S9_FW0210_DCF_COMMIT_INSN1);
}

static uint32_t venus_dcf_lock(void) {
    if (!venus_dcf_sync_ready()) return 0U;
    uint32_t wai_i1 = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_RTOS_WAI_SEM_ADDR + 4ULL);
    uint32_t sig_i1 = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_RTOS_SIG_SEM_ADDR + 4ULL);
    if (wai_i1 != S9_FW0210_RTOS_WAI_SEM_INSN1 || sig_i1 != S9_FW0210_RTOS_SIG_SEM_INSN1) return 0U;
    uint32_t sem_id = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_DCF_SEM_PTR_ADDR;
    if (sem_id == 0U) return 0U;
    if (((fw_rtos_sem_fn)(uintptr_t)S9_FW0210_RTOS_WAI_SEM_ADDR)(sem_id) < 0) return 0U;
    return sem_id;
}

static void venus_dcf_unlock(uint32_t sem_id, bool commit_journal) {
    if (commit_journal && venus_dcf_sync_ready()) {
        /* Flush in-RAM CONTENTS.D00 / FILEINFO.TBL journal before releasing DCF lock (matches 0x11F175DE4) */
        (void)((fw_dcf_commit_fn)(uintptr_t)S9_FW0210_DCF_COMMIT_ADDR)(0U, S9_FW0210_DCF_COMMIT_SYNC_FLG);
    }
    if (sem_id != 0U) {
        (void)((fw_rtos_sem_fn)(uintptr_t)S9_FW0210_RTOS_SIG_SEM_ADDR)(sem_id);
    }
}

/*
 * Delete one DCIM media file AND synchronize the camera's in-RAM Playback database
 * (CONTENTS.D00 + GROUPINF.D00 + FILEINFO.TBL) via verified FW 0210 0x11F1999D0.
 * When stub_if_moved == true (SAVE_ORIGINALS=1 after renaming original to _EVx),
 * creates a 4-byte stub at the vacated DCF path so 0x11F1999D0 cleanly removes the
 * orphaned Playback entry without touching the _EVx backup file.
 */
static bool venus_delete_dcim_media(const char *dcim_path, bool stub_if_moved, bool *out_used_dcf) {
    if (!dcim_path || !dcim_path[0]) return false;
    if (venus_dcf_sync_ready()) {
        bool created_stub = false;
        if (stub_if_moved && !venus_file_exists(dcim_path) && g_fs_ops.write_file) {
            created_stub = (g_fs_ops.write_file(g_fs_ops.user_ctx, dcim_path, "DEL", 4U) == 4);
        }
        uint32_t rc = ((fw_dcf_del_path_fn)(uintptr_t)S9_FW0210_DCF_DELETE_PATH_ADDR)(dcim_path) & 0xFFFFU;
        if (rc == S9_FW0210_DCF_DELETE_OK) {
            if (out_used_dcf) *out_used_dcf = true;
            return true;
        }
        if (created_stub && g_fs_ops.file_delete) {
            (void)g_fs_ops.file_delete(g_fs_ops.user_ctx, dcim_path);
        }
    }
    if (!stub_if_moved && g_fs_ops.file_delete) {
        return (g_fs_ops.file_delete(g_fs_ops.user_ctx, dcim_path) == 0U);
    }
    return false;
}

static bool venus_delete_file_checked(const char *path) {
    if (!path || !path[0]) return false;
    if (!venus_file_exists(path)) return true;
    if (!g_fs_ops.file_delete) return false;
    return (g_fs_ops.file_delete(g_fs_ops.user_ctx, path) == 0U && !venus_file_exists(path));
}

static void venus_delete_file_if_supported(const char *path) {
    if (!path || !path[0]) return;
    if (g_fs_ops.file_delete) {
        (void)g_fs_ops.file_delete(g_fs_ops.user_ctx, path);
    }
}

/* Sequentially preload an SD file into 64B-aligned DRAM in 256 KiB bursts (false if > cap or I/O error) */
static bool venus_preload_file_to_ram(const char *path, uint8_t *dst, size_t cap, size_t *out_len) {
    if (!path || !path[0] || !dst || cap < 65536u || !out_len ||
        !g_fs_ops.file_open || !g_fs_ops.file_read || !g_fs_ops.file_close) {
        return false;
    }
    memset(g_probe_fobj, 0, sizeof(g_probe_fobj));
    if (g_fs_ops.file_open(g_fs_ops.user_ctx, g_probe_fobj, path, S9_VENUS_MODE_READ) != 0U) {
        return false;
    }
    g_io_stats.opens += 1u;

    size_t total = 0u;
    bool ok = true;
    const uint32_t max_chunk = 262144u; /* 256 KiB sequential SD DMA bursts */
    while (total < cap) {
        size_t rem = cap - total;
        uint32_t req = (rem > (size_t)max_chunk) ? max_chunk : (uint32_t)rem;
        uint32_t got = 0u;
        uint64_t t0 = g_fs_ops.now_ticks ? g_fs_ops.now_ticks() : 0u;
        uint32_t st = g_fs_ops.file_read(g_fs_ops.user_ctx, g_probe_fobj, dst + total, req, &got);
        if (g_fs_ops.now_ticks) g_io_stats.read_ticks += (g_fs_ops.now_ticks() - t0);
        g_io_stats.reads += 1u;
        g_io_stats.bytes_read += (uint64_t)got;
        if (st != 0U && st != S9_FW0210_FILE_EOF_STATUS) {
            ok = false;
            break;
        }
        total += (size_t)got;
        if (got == 0u || st == S9_FW0210_FILE_EOF_STATUS || got < req) {
            break;
        }
        if (total == cap) {
            /* Verify file actually ended at cap; if more bytes remain, abort preload cleanly */
            uint32_t extra = 0u;
            uint32_t st2 = g_fs_ops.file_read(g_fs_ops.user_ctx, g_probe_fobj, g_io_chunk_buf, 64u, &extra);
            if ((st2 != 0U && st2 != S9_FW0210_FILE_EOF_STATUS) || extra > 0u) {
                ok = false;
            }
            break;
        }
    }
    (void)g_fs_ops.file_close(g_fs_ops.user_ctx, g_probe_fobj);
    if (!ok || total < 64u) return false;
    *out_len = total;
    return true;
}

static int venus_move_to_backup(const char *src_path, const char *bak_path) {
    if (!src_path || !src_path[0] || !bak_path || !bak_path[0]) return S9_ERR_INVALID_ARG;
    if (!venus_file_exists(src_path)) return S9_ERR_IO;
    if (g_fs_ops.file_rename) {
        if (g_fs_ops.file_rename(g_fs_ops.user_ctx, src_path, bak_path) == 0U &&
            venus_file_exists(bak_path)) {
            return S9_OK;
        }
    }
    g_rename_fallbacks += 1u;
    int rc = venus_copy_file_patched(src_path, bak_path, NULL);
    if (rc == S9_OK && venus_file_exists(bak_path)) {
        if (venus_delete_file_checked(src_path)) {
            return S9_OK;
        }
        venus_delete_file_if_supported(bak_path);
        return S9_ERR_IO;
    }
    venus_delete_file_if_supported(bak_path);
    return (rc != S9_OK) ? rc : S9_ERR_IO;
}

/* Commit a validated temporary output into final_path WITHOUT deleting tmp_path on failure */
static int venus_commit_tmp_to_final(const char *tmp_path,
                                     const char *final_path,
                                     const s9_jpeg_mpf_patch_t *mpf_patch) {
    if (!tmp_path || !tmp_path[0] || !final_path || !final_path[0]) return S9_ERR_INVALID_ARG;
    if (!venus_file_exists(tmp_path)) return S9_ERR_IO;
    bool need_patch = (mpf_patch != NULL && mpf_patch->valid);
    if (!need_patch && g_fs_ops.file_rename) {
        if (g_fs_ops.file_rename(g_fs_ops.user_ctx, tmp_path, final_path) == 0U &&
            venus_file_exists(final_path)) {
            return S9_OK;
        }
    }
    g_rename_fallbacks += 1u;
    int rc = venus_copy_file_patched(tmp_path, final_path, mpf_patch);
    if (rc != S9_OK || !venus_file_exists(final_path)) {
        venus_delete_file_if_supported(final_path);
        return (rc != S9_OK) ? rc : S9_ERR_IO;
    }
    venus_delete_file_if_supported(tmp_path);
    return S9_OK;
}

static void append_io_telemetry(str_buf_t *sb, uint64_t total_ticks) {
    uint64_t io_ticks = g_io_stats.read_ticks + g_io_stats.write_ticks;
    uint64_t cpu_ticks = (total_ticks > io_ticks) ? (total_ticks - io_ticks) : 0u;
    sb_str(sb, "TICKS_TOT=");   sb_u64(sb, total_ticks);
    sb_str(sb, " RD=");         sb_u64(sb, g_io_stats.read_ticks);
    sb_str(sb, " WR=");         sb_u64(sb, g_io_stats.write_ticks);
    sb_str(sb, " CPU=");        sb_u64(sb, cpu_ticks);
    sb_str(sb, "\r\nIO_OPENS="); sb_u64(sb, g_io_stats.opens);
    sb_str(sb, " READS=");      sb_u64(sb, g_io_stats.reads);
    sb_str(sb, " KB_READ=");    sb_u64(sb, g_io_stats.bytes_read / 1024u);
    sb_str(sb, " KB_DISCARD="); sb_u64(sb, g_io_stats.discard_bytes / 1024u);
    sb_str(sb, "\r\nIO_HITS="); sb_u64(sb, g_io_stats.slot_hits);
    sb_str(sb, " MISSES=");     sb_u64(sb, g_io_stats.slot_misses);
    sb_str(sb, " WR=");         sb_u64(sb, g_io_stats.write_calls);
    sb_str(sb, " APP=");        sb_u64(sb, g_io_stats.append_calls);
    sb_str(sb, " KB_WR=");      sb_u64(sb, g_io_stats.bytes_written / 1024u);
    sb_str(sb, " WR_RC=");      sb_i64(sb, g_io_stats.last_wr_ret);
    sb_ch(sb, '/');             sb_u64(sb, g_io_stats.last_wr_req);
    sb_str(sb, "\r\n");
}

static void update_osd_hud_progress(uint8_t pct) {
    g_menu.busy = S9_HDR_FUSING;
    g_menu.progress_pct = pct;
    uint8_t rec = *(volatile const uint8_t *)(uintptr_t)S9_FW0210_REC_SIGNAL_ADDR;
    if (rec != 0u) return;

    if (g_osd.is_open) {
        if (g_menu.menu_open) (void)osd_present_current();
        else                  (void)osd_present_hud_only();
    } else if (osd_closed_liveview_ok()) {
        if (osd_open_layer()) {
            (void)osd_present_hud_only();
        }
    }
}

static uint8_t g_prog_pct_lo = 5u;
static uint8_t g_prog_pct_hi = 98u;

static void write_fuse_progress(void *ctx, const char *stage, uint32_t step, uint32_t total) {
    (void)ctx;
    uint8_t raw_pct = 5u;
    if (stage) {
        if (stage[0] == 'O') raw_pct = (uint8_t)(2u + step * 2u);
        else if (stage[0] == 'A') raw_pct = 10u;
        else if (stage[0] == 'F') {
            raw_pct = (uint8_t)(12u + ((total > 0u) ? ((step * 62u) / total) : 0u));
        } else if (stage[0] == 'W') {
            raw_pct = (uint8_t)(76u + ((total > 0u) ? ((step * 22u) / total) : 0u));
        } else if (stage[0] == 'P' && stage[4] == '1') {
            raw_pct = (uint8_t)(12u + ((total > 0u) ? ((step * 43u) / total) : 0u));
        } else if (stage[0] == 'P' && stage[4] == '2') {
            raw_pct = (uint8_t)(55u + ((total > 0u) ? ((step * 45u) / total) : 0u));
        }
    }
    uint8_t span = (g_prog_pct_hi > g_prog_pct_lo) ? (g_prog_pct_hi - g_prog_pct_lo) : 1u;
    uint8_t pct = (uint8_t)(g_prog_pct_lo + ((uint32_t)raw_pct * (uint32_t)span) / 100u);
    g_menu.rw2_pct = raw_pct;
    update_osd_hud_progress(pct);

    /* Only write intermediate S9HDR.TXT in batch MODE=FUSE (avoids 9 extra SD FAT writes per shot!) */
    if (g_cfg.mode_fuse && g_state.boot_done == 0u) {
        uint64_t dt = s9_aarch64_read_cntvct() - g_fuse_t0;
        str_buf_t sb;
        sb_init(&sb, g_log_buf, sizeof(g_log_buf));
        sb_str(&sb, "S9HDR v" S9HDR_VERSION_STRING " (DC-S9 FW 0210)\r\n");
        sb_str(&sb, "MODE=FUSE\r\n");
        sb_str(&sb, "STAGE="); sb_str(&sb, stage ? stage : "?");
        sb_ch(&sb, ' '); sb_u64(&sb, step); sb_ch(&sb, '/'); sb_u64(&sb, total);
        sb_str(&sb, "\r\n");
        append_io_telemetry(&sb, dt);
        sb_str(&sb, "STATUS=RUNNING\r\n");
        g_fs_ops.write_file(NULL, "A:\\S9HDR.TXT", sb.dst, (uint32_t)sb.len);
    }
}

static void write_jpeg_progress(void *ctx, uint32_t row_done, uint32_t total_rows) {
    (void)ctx;
    uint32_t raw_pct = (total_rows > 0u) ? ((row_done * 100u) / total_rows) : 50u;
    uint8_t j_pct = (uint8_t)(4u + ((raw_pct * 92u) / 100u));
    g_menu.jpg_pct = j_pct;
    uint8_t span = (g_prog_pct_hi > g_prog_pct_lo) ? (g_prog_pct_hi - g_prog_pct_lo) : 1u;
    uint8_t pct = (uint8_t)(g_prog_pct_lo + (raw_pct * (uint32_t)span) / 100u);
    update_osd_hud_progress(pct);
}

static uint64_t s9_effective_cntfrq(void) {
    uint64_t frq = s9_aarch64_read_cntfrq();
    return (frq >= 1000u) ? frq : S9_FW0210_CNTVCT_DEFAULT_HZ;
}

static int execute_three_frame_fuse(const char *in0, const char *in1, const char *in2,
                                    const char *out_primary, const char *out_fallback,
                                    const double *manual_ev_opt,
                                    const s9_align_offset_t *gyro_priors_opt,
                                    const s9_align_offset_t *exact_shifts_opt,
                                    int st_rc) {
    const char *ins[3] = {in0, in1, in2};
    const char *chosen_out = out_primary;
    uint64_t cntfrq = s9_effective_cntfrq();
    g_scratch_used_ram = false;
    g_scratch_used_sd  = false;

    if (!g_dcim_batch_active) {
        g_menu.rw2_active = 1u;
        g_menu.jpg_active = 0u;
        g_menu.rw2_pct    = 2u;
        g_menu.jpg_pct    = 0u;
    }

    memset(&g_io_stats, 0, sizeof(g_io_stats));
    g_fuse_t0 = s9_aarch64_read_cntvct();
    write_fuse_progress(NULL, "OPEN", 0u, 3u);

    s9_freestanding_heap_reset();
    s9_alloc_tracker_t tr;
    s9_alloc_t tracked;
    s9_alloc_tracker_init(&tr, s9_alloc_default(), &tracked);

    int rc = S9_OK;
    int opened = 0;
    for (int i = 0; i < 3; ++i) {
        rc = s9_venus_io_open(&g_in_ctx[i], &g_fs_ops, ins[i], S9_VENUS_MODE_READ, &g_in_io[i]);
        if (rc != S9_OK) break;
        opened++;
        write_fuse_progress(NULL, "OPEN", (uint32_t)opened, 3u);
    }

    bool out_opened = false;
    uint32_t wall_s0 = g_state.wall_seconds;
    size_t out_wcap = 0u;
    uint8_t *out_wbuf = get_active_io_buf(&out_wcap);
    if (out_wbuf == g_osd.fast_io_buf && out_wcap >= S9_FW0210_FAST_IO_BYTES) {
        /* First 256 KiB half for g_out_ctx (second 256 KiB half reserved for g_scratch_w_ctx!) */
        out_wcap = S9_FW0210_FAST_IO_BYTES / 2u;
    }
    if (rc == S9_OK) {
        rc = s9_venus_io_open_seq_writer(&g_out_ctx, &g_fs_ops, out_primary,
                                         out_wbuf, out_wcap, &g_out_io);
        if (rc == S9_OK) {
            if (out_fallback && out_fallback[0]) {
                copy_str_trim(g_out_ctx.alt_path, sizeof(g_out_ctx.alt_path),
                              out_fallback, strlen(out_fallback));
            }
            out_opened = true;
        } else if (out_fallback && out_fallback[0]) {
            chosen_out = out_fallback;
            rc = s9_venus_io_open_seq_writer(&g_out_ctx, &g_fs_ops, out_fallback,
                                             out_wbuf, out_wcap, &g_out_io);
            if (rc == S9_OK) out_opened = true;
        }
    }

    memset(&g_fuse_stats, 0, sizeof(g_fuse_stats));
    uint64_t t_f0 = s9_aarch64_read_cntvct();
    s9_smp_exec_t rw2_smp;
    bool can_smp_rw2 = (osd_ensure_pool() &&
                        g_osd.ram_stage_buf != NULL &&
                        g_osd.ram_stage_cap >= 0x1000000u &&
                        g_osd.smp_scratch_buf != NULL);
    if (can_smp_rw2) {
        init_venus_smp_exec(&rw2_smp);
    }
    if (rc == S9_OK) {
        s9_hdr_cfg_to_fuse_config(&g_menu.cfg, &g_fuse_cfg);
        if (exact_shifts_opt != NULL && g_menu.cfg.align_pref != (uint8_t)S9_HDR_ALIGN_OFF) {
            /* Reuse static-locked 1:1 shifts from JPEG pass — skips 3-frame V8 alignment decode! */
            g_fuse_cfg.align.mode = S9_ALIGN_GYRO_HINT;
            g_fuse_cfg.align.gyro_hints = exact_shifts_opt;
        } else if (g_menu.cfg.align_pref == (uint8_t)S9_HDR_ALIGN_GYRO) {
            if (gyro_priors_opt != NULL) {
                g_fuse_cfg.align.mode = S9_ALIGN_GYRO_HINT;
                g_fuse_cfg.align.gyro_hints = gyro_priors_opt;
            } else {
                /* Graceful fallback to downsampled Bayer block-match when no live gyro burst exists */
                g_fuse_cfg.align.mode = S9_ALIGN_BLOCK_MATCH;
                g_fuse_cfg.align.max_shift_px = 64;
            }
        }
        g_fuse_cfg.output_format = S9_OUT_RW2_V8;
        g_fuse_cfg.band_rows = 2u;
        g_fuse_cfg.rw2_tonemap = g_cfg.rolloff ? S9_TM_HIGHLIGHT_ROLLOFF : S9_TM_LINEAR_SCALE;
        g_fuse_cfg.manual_ev = manual_ev_opt;
        g_fuse_cfg.progress_cb = write_fuse_progress;
        g_fuse_cfg.progress_ctx = NULL;
        g_fuse_cfg.scratch_open_write = venus_scratch_open_write;
        g_fuse_cfg.scratch_open_read = venus_scratch_open_read;
        g_fuse_cfg.scratch_ctx = NULL;
        g_fuse_cfg.smp_opt = can_smp_rw2 ? &rw2_smp : NULL;
        rc = s9_hdr_fuse_streams(g_in_io, 3, &g_out_io, &g_fuse_cfg, &tracked, &g_fuse_stats);
    }

    int64_t out_bytes = 0;
    if (out_opened) {
        out_bytes = g_out_io.tell ? g_out_io.tell(g_out_io.ctx) : 0;
        int close_rc = s9_io_close(&g_out_io);
        if (rc == S9_OK && close_rc != S9_OK) rc = close_rc;
        if (g_out_ctx.path[0] != '\0') {
            chosen_out = g_out_ctx.path;
        }
    }
    for (int i = 0; i < opened; ++i) {
        (void)s9_io_close(&g_in_io[i]);
    }
    if (g_scratch_used_sd) {
        if (g_fs_ops.file_delete) {
            (void)g_fs_ops.file_delete(g_fs_ops.user_ctx, "A:\\S9HDR.TMP");
        } else {
            (void)g_fs_ops.write_file(NULL, "A:\\S9HDR.TMP", "DONE", 4u);
        }
    }

    uint64_t t_f1 = s9_aarch64_read_cntvct();
    uint32_t wall_sec = g_state.wall_seconds - wall_s0;
    uint64_t fuse_ms = (cntfrq > 0u) ? (((t_f1 - t_f0) * 1000ull) / cntfrq) : ((uint64_t)wall_sec * 1000ull);
    bool ok = (rc == S9_OK && tr.current_bytes == 0u);

    if (ok) g_menu.rw2_pct = 100u;
    if (g_dcim_batch_active) {
        if (!ok) {
            g_menu.busy = S9_HDR_ERROR;
            g_menu.progress_pct = 0u;
            g_state.hud_hold_ticks = 4u;
        }
        if (g_osd.is_open) {
            if (g_menu.menu_open) (void)osd_present_current();
            else                  (void)osd_present_hud_only();
        }
        return ok ? S9_OK : ((rc != S9_OK) ? rc : S9_ERR_OOM);
    }

    g_menu.busy = ok ? S9_HDR_DONE : S9_HDR_ERROR;
    g_menu.progress_pct = ok ? 100u : 0u;
    g_state.hud_hold_ticks = 4u;
    if (g_osd.is_open) {
        if (g_menu.menu_open) (void)osd_present_current();
        else                  (void)osd_present_hud_only();
    }

    str_buf_t sb;
    sb_init(&sb, g_log_buf, sizeof(g_log_buf));
    sb_str(&sb, "S9HDR v" S9HDR_VERSION_STRING " (DC-S9 FW 0210)\r\n");
    sb_str(&sb, "MODE=FUSE\r\n");
    sb_str(&sb, "SELFTEST="); sb_str(&sb, (st_rc == S9_OK) ? "PASS\r\n" : "FAIL\r\n");
    sb_str(&sb, "RAW14_CFG="); sb_u64(&sb, g_menu.cfg.raw14_en);
    sb_str(&sb, " RAW14_HW="); sb_u64(&sb, g_state.raw14_status);
    sb_str(&sb, " SMP_WORKERS="); sb_u64(&sb, g_fuse_stats.smp_workers_used ? g_fuse_stats.smp_workers_used : 1u);
    sb_str(&sb, "\r\n");
    sb_str(&sb, "IN1="); sb_str(&sb, in0); sb_str(&sb, "\r\n");
    sb_str(&sb, "IN2="); sb_str(&sb, in1); sb_str(&sb, "\r\n");
    sb_str(&sb, "IN3="); sb_str(&sb, in2); sb_str(&sb, "\r\n");
    sb_str(&sb, "OUT="); sb_str(&sb, chosen_out); sb_str(&sb, "\r\n");
    sb_str(&sb, "RC=");  sb_i64(&sb, rc); sb_str(&sb, " ("); sb_str(&sb, s9_status_str((s9_status_t)rc)); sb_str(&sb, ")\r\n");
    sb_str(&sb, "OUT_BYTES=");   sb_i64(&sb, out_bytes); sb_str(&sb, "\r\n");
    sb_str(&sb, "ELAPSED_MS=");  sb_u64(&sb, fuse_ms);
    sb_str(&sb, " CNTVCT_D=");   sb_u64(&sb, t_f1 - t_f0); sb_str(&sb, "\r\n");
    sb_str(&sb, "PEAK_HEAP=");   sb_u64(&sb, tr.peak_bytes); sb_str(&sb, "\r\n");
    sb_str(&sb, "LEAK_BYTES=");  sb_u64(&sb, tr.current_bytes); sb_str(&sb, "\r\n");
    sb_str(&sb, "DEGHOSTED=");   sb_u64(&sb, g_fuse_stats.deghosted_pixels); sb_str(&sb, "\r\n");
    append_io_telemetry(&sb, t_f1 - g_fuse_t0);
    sb_str(&sb, "EV=");
    for (int i = 0; i < 3; ++i) {
        if (i > 0) sb_ch(&sb, ',');
        sb_fixed100(&sb, (int64_t)(g_fuse_stats.ev_offsets[i] * 100.0 + (g_fuse_stats.ev_offsets[i] >= 0.0 ? 0.5 : -0.5)));
    }
    sb_str(&sb, "\r\nSHIFTS=");
    for (int i = 0; i < 3; ++i) {
        if (i > 0) sb_ch(&sb, ';');
        sb_i64(&sb, g_fuse_stats.offsets[i].dx); sb_ch(&sb, ','); sb_i64(&sb, g_fuse_stats.offsets[i].dy);
    }
    sb_str(&sb, "\r\nIN_HASH=");
    for (int i = 0; i < 3; ++i) {
        if (i > 0) sb_ch(&sb, ',');
        sb_hex64(&sb, g_in_ctx[i].read_hash, 16);
    }
    sb_str(&sb, "\r\nOUT_HASH=");
    sb_hex64(&sb, g_out_ctx.write_hash, 16);
    sb_str(&sb, "\r\nSTATUS=");
    sb_str(&sb, ok ? "OK\r\n" : "ERROR\r\n");
    g_fs_ops.write_file(NULL, "A:\\S9HDR.TXT", sb.dst, (uint32_t)sb.len);
    return rc;
}

/* Estimate 3-frame burst pixel priors from live BIS/Gyro ring for pure-JPG handheld mode */
static bool estimate_burst_gyro_priors(const char *j0, const char *j1, const char *j2,
                                       s9_align_offset_t out_priors[3]) {
    if (g_bis_count < 4u) return false;
    uint64_t frq = s9_effective_cntfrq();

    /* Probe focal length from middle JPEG Exif (fallback 28.0 mm for manual lenses) */
    double focal_mm = 28.0;
    if (j1 && j1[0] &&
        s9_venus_io_open(&g_in_ctx[1], &g_fs_ops, j1, S9_VENUS_MODE_READ, &g_in_io[1]) == S9_OK) {
        if (s9_jpeg_probe_exif(&g_in_io[1], &g_probe_jexif) == S9_OK &&
            g_probe_jexif.has_focal_mm && g_probe_jexif.focal_length_mm >= 8.0 &&
            g_probe_jexif.focal_length_mm <= 600.0) {
            focal_mm = g_probe_jexif.focal_length_mm;
        }
        (void)s9_io_close(&g_in_io[1]);
    }
    (void)j0;
    (void)j2;

    uint32_t cnt = g_bis_count;
    uint32_t start = (g_bis_head >= cnt) ? (g_bis_head - cnt) : 0u;
    uint64_t t_last = g_bis_ring[(start + cnt - 1u) % S9_BIS_RING_CAP].tick;
    uint64_t dt_frame = (frq * 110ull) / 1000ull; /* ~110 ms inter-frame spacing at 9 fps AEB */
    if (t_last < dt_frame * 2ull) return false;
    uint64_t t_f[3] = { t_last - dt_frame * 2ull, t_last - dt_frame, t_last };
    uint64_t t_ref  = t_f[1];

    double deg_x[3] = {0.0, 0.0, 0.0};
    double deg_y[3] = {0.0, 0.0, 0.0};
    double inv_frq  = 1.0 / (double)frq;

    for (uint32_t k = 1u; k < cnt; ++k) {
        const s9_bis_sample_t *s0 = &g_bis_ring[(start + k - 1u) % S9_BIS_RING_CAP];
        const s9_bis_sample_t *s1 = &g_bis_ring[(start + k) % S9_BIS_RING_CAP];
        if (s1->tick <= s0->tick) continue;
        for (int f = 0; f < 3; ++f) {
            if (f == 1) continue;
            uint64_t lo = (t_ref < t_f[f]) ? t_ref : t_f[f];
            uint64_t hi = (t_ref < t_f[f]) ? t_f[f] : t_ref;
            double sign = (t_ref <= t_f[f]) ? 1.0 : -1.0;
            uint64_t seg0 = (s0->tick > lo) ? s0->tick : lo;
            uint64_t seg1 = (s1->tick < hi) ? s1->tick : hi;
            if (seg1 <= seg0) continue;
            double dt_s = (double)(seg1 - seg0) * inv_frq;
            deg_x[f] += sign * 0.5 * ((double)s0->gx_dps + (double)s1->gx_dps) * dt_s;
            deg_y[f] += sign * 0.5 * ((double)s0->gy_dps + (double)s1->gy_dps) * dt_s;
        }
    }

    const double focal_px = (focal_mm * 1000.0) / 5.980;
    const double deg2rad  = 0.017453292519943295;
    for (int f = 0; f < 3; ++f) {
        if (f == 1) {
            out_priors[f].dx = 0;
            out_priors[f].dy = 0;
            out_priors[f].confidence = 1.0f;
            continue;
        }
        double rx = deg_x[f] * deg2rad;
        double ry = deg_y[f] * deg2rad;
        double tx = rx + (rx * rx * rx) * (1.0 / 3.0);
        double ty = ry + (ry * ry * ry) * (1.0 / 3.0);
        int32_t px = (int32_t)(focal_px * tx + ((tx >= 0.0) ? 0.5 : -0.5));
        int32_t py = (int32_t)(focal_px * ty + ((ty >= 0.0) ? 0.5 : -0.5));
        if (px > 96) px = 96; else if (px < -96) px = -96;
        if (py > 96) py = 96; else if (py < -96) py = -96;
        out_priors[f].dx = px;
        out_priors[f].dy = py;
        out_priors[f].confidence = 0.85f;
    }
    return true;
}

static int execute_three_jpeg_fuse(const char *j0, const char *j1, const char *j2,
                                   const char *tmp_jpg_path,
                                   const s9_align_offset_t *raw_shifts_opt,
                                   const s9_align_offset_t *gyro_priors_opt,
                                   uint32_t raw_sensor_w,
                                   bool *out_staged_in_ram,
                                   size_t *out_peak_heap,
                                   int64_t *out_jpg_bytes) {
    const char *ins[3] = {j0, j1, j2};
    (void)osd_ensure_pool();
    if (out_staged_in_ram) *out_staged_in_ram = false;

    s9_freestanding_heap_reset();
    s9_alloc_tracker_t tr;
    s9_alloc_t tracked;
    s9_alloc_tracker_init(&tr, s9_alloc_default(), &tracked);

    int rc = S9_OK;
    int opened = 0;
    bool use_ram_stage = (g_osd.ram_stage_buf != NULL && g_osd.ram_stage_cap >= 0x1000000u);
    size_t out_stage_cap = g_osd.ram_stage_cap;
    g_jpg_preloaded_cnt = 0u;

    /*
     * Partition ram_stage_buf during JPEG synthesis:
     *   [0 .. out_stage_cap)        : DRAM-staged fused output JPEG (in-place MPF/XMP patching)
     *   [preload_off .. cap)        : sequentially preloaded input JPEGs (256 KiB SD bursts)
     * Any input that exceeds the remaining preload slice falls back cleanly to 64 KiB SD reads.
     */
    size_t preload_off = 0u;
    if (use_ram_stage) {
        size_t res_out = (g_osd.ram_stage_cap > 0x1200000u) ? 0xE00000u : 0xC00000u;
        preload_off = (res_out + 63u) & ~(size_t)63u;
    }
    for (int i = 0; i < 3; ++i) {
        bool preloaded = false;
        if (use_ram_stage && preload_off + 65536u <= g_osd.ram_stage_cap) {
            size_t flen = 0u;
            uint8_t *slice = g_osd.ram_stage_buf + preload_off;
            size_t rem = g_osd.ram_stage_cap - preload_off;
            if (venus_preload_file_to_ram(ins[i], slice, rem, &flen)) {
                g_jpg_in_ram[i].len = flen;
                ram_stage_open(&g_jpg_in_ram[i], slice, flen, false, true, &g_in_io[i]);
                preload_off = (preload_off + flen + 63u) & ~(size_t)63u;
                g_jpg_preloaded_cnt += 1u;
                preloaded = true;
            }
        }
        if (!preloaded) {
            rc = s9_venus_io_open(&g_in_ctx[i], &g_fs_ops, ins[i], S9_VENUS_MODE_READ, &g_in_io[i]);
            if (rc != S9_OK) break;
        }
        opened++;
    }
    if (use_ram_stage && g_jpg_preloaded_cnt > 0u) {
        out_stage_cap = (g_osd.ram_stage_cap > 0x1200000u) ? 0xE00000u : 0xC00000u;
    }

    bool out_opened = false;
    size_t wcap = 0u;
    uint8_t *wbuf = get_active_io_buf(&wcap);
    if (rc == S9_OK) {
        if (use_ram_stage) {
            /* Stage entire fused JPEG in DRAM (with native seek so MPF offsets patch in-place!) */
            ram_stage_open(&g_ram_stage, g_osd.ram_stage_buf, out_stage_cap, true, true, &g_out_io);
            out_opened = true;
            if (out_staged_in_ram) *out_staged_in_ram = true;
        } else {
            rc = s9_venus_io_open_seq_writer(&g_out_ctx, &g_fs_ops, tmp_jpg_path,
                                             wbuf, wcap, &g_out_io);
            if (rc == S9_OK) out_opened = true;
        }
    }

    memset(&g_jpeg_stats, 0, sizeof(g_jpeg_stats));
    s9_smp_exec_t jpg_smp;
    bool can_smp_jpg = (use_ram_stage && g_osd.smp_scratch_buf != NULL);
    if (can_smp_jpg) {
        init_venus_smp_exec(&jpg_smp);
    }
    if (rc == S9_OK) {
        s9_jpeg_fuse_cfg_t jcfg;
        s9_jpeg_fuse_cfg_default(&jcfg);
        jcfg.quality = 93u;
        jcfg.deghost_strength = (g_menu.cfg.deghost_level == 0u) ? 0.0f
                              : ((g_menu.cfg.deghost_level >= 2u) ? 1.8f : 1.0f);
        jcfg.auto_align = (g_menu.cfg.align_pref != (uint8_t)S9_HDR_ALIGN_OFF);
        jcfg.shifts_opt = raw_shifts_opt;
        jcfg.gyro_priors_opt = gyro_priors_opt;
        jcfg.ref_sensor_width = raw_sensor_w;
        jcfg.progress_cb = write_jpeg_progress;
        jcfg.progress_ctx = NULL;
        jcfg.smp_opt = can_smp_jpg ? &jpg_smp : NULL;
        jcfg.fast_fuse = (g_menu.cfg.fast_fuse != 0u);
        jcfg.ultra_hdr = (g_menu.cfg.ultra_hdr != 0u);
        jcfg.hdr_headroom_ev = (g_menu.cfg.ultra_hdr >= 2u) ? 3.2f : 0.0f;
        rc = s9_jpeg_fuse_streams(g_in_io, &g_out_io, &jcfg, &tracked, &g_jpeg_stats);
    }

    int64_t jbytes = 0;
    if (out_opened) {
        jbytes = use_ram_stage ? (int64_t)g_ram_stage.len : (g_out_io.tell ? g_out_io.tell(g_out_io.ctx) : 0);
        int close_rc = s9_io_close(&g_out_io);
        if (rc == S9_OK && close_rc != S9_OK) rc = close_rc;
    }
    for (int i = 0; i < opened; ++i) {
        (void)s9_io_close(&g_in_io[i]);
    }
    if (out_peak_heap) *out_peak_heap = tr.peak_bytes;
    if (out_jpg_bytes) *out_jpg_bytes = jbytes;
    if (rc == S9_OK && tr.current_bytes != 0u) rc = S9_ERR_OOM;
    return rc;
}

static void probe_candidate_slot_ev(size_t idx_slot) {
    g_cand_evs[idx_slot] = 0.0;
    memset(&g_cand_meta[idx_slot], 0, sizeof(g_cand_meta[idx_slot]));

    /* Always verify .JPG is unlocked & SOF0-complete (prevents cold-boot 1st-shot flush race!) */
    if (g_cand_has_jpg[idx_slot]) {
        s9_freestanding_heap_reset();
        if (s9_venus_io_open(&g_in_ctx[0], &g_fs_ops, g_cand_jpg[idx_slot],
                             S9_VENUS_MODE_READ, &g_in_io[0]) == S9_OK) {
            if (s9_jpeg_probe_exif(&g_in_io[0], &g_probe_jexif) == S9_OK &&
                g_probe_jexif.width > 0u && g_probe_jexif.height > 0u) {
                if (g_probe_jexif.has_exposure || g_probe_jexif.has_bias) {
                    g_cand_evs[idx_slot] = g_probe_jexif.computed_ev;
                    g_cand_meta[idx_slot].has_ev = 1u;
                }
                if (g_probe_jexif.has_exposure_mode) {
                    g_cand_meta[idx_slot].has_exp_mode = 1u;
                    g_cand_meta[idx_slot].exp_mode = (uint8_t)g_probe_jexif.exposure_mode;
                }
                if (g_probe_jexif.has_mn_bracket) {
                    g_cand_meta[idx_slot].has_mn_bracket = 1u;
                    g_cand_meta[idx_slot].mn_bracket = g_probe_jexif.mn_bracket_mode;
                }
                if (g_probe_jexif.mn_sequence_num > 0u) {
                    g_cand_meta[idx_slot].has_seq = 1u;
                    g_cand_meta[idx_slot].seq_num = (uint16_t)g_probe_jexif.mn_sequence_num;
                }
                if (g_probe_jexif.has_capture_time) {
                    g_cand_meta[idx_slot].has_time_ms = 1u;
                    g_cand_meta[idx_slot].time_ms = g_probe_jexif.capture_time_ms;
                }
            } else {
                g_cand_has_jpg[idx_slot] = 0u;
            }
            (void)s9_io_close(&g_in_io[0]);
        } else {
            g_cand_has_jpg[idx_slot] = 0u;
        }
        if (g_menu.cfg.keep_rw2 == 0u && g_cand_has_jpg[idx_slot]) {
            return;
        }
    }

    if (g_cand_has_rw2[idx_slot]) {
        s9_freestanding_heap_reset();
        if (s9_venus_io_open(&g_in_ctx[0], &g_fs_ops, g_cand_rw2[idx_slot],
                             S9_VENUS_MODE_READ, &g_in_io[0]) == S9_OK) {
            memset(&g_probe_rdr, 0, sizeof(g_probe_rdr));
            if (s9_rw2_open(&g_probe_rdr, &g_in_io[0], s9_alloc_default()) == S9_OK &&
                (g_probe_rdr.info.packing != S9_RAW_PACK_PANA_V8 || g_probe_rdr.info.v8.present)) {
                if (g_probe_rdr.info.has_exposure_time &&
                    g_probe_rdr.info.exposure_time_sec > 0.0) {
                    double iso_v = (g_probe_rdr.info.has_iso && g_probe_rdr.info.iso > 0u)
                                       ? (double)g_probe_rdr.info.iso
                                       : 100.0;
                    double e = g_probe_rdr.info.exposure_time_sec * (iso_v / 100.0);
                    if (g_probe_rdr.info.has_f_number && g_probe_rdr.info.f_number > 0.1) {
                        e /= (g_probe_rdr.info.f_number * g_probe_rdr.info.f_number);
                    }
                    union { double d; uint64_t u; } bits = { e };
                    int exp2 = (int)((bits.u >> 52) & 0x7FFull) - 1023;
                    bits.u = (bits.u & 0x000FFFFFFFFFFFFFull) | 0x3FF0000000000000ull;
                    double m = bits.d - 1.0;
                    g_cand_evs[idx_slot] = (double)exp2 + m * (1.44269504 - m * (0.72134752 - 0.48089835 * m));
                    g_cand_meta[idx_slot].has_ev = 1u;
                } else if (g_probe_rdr.info.has_exposure_bias && !g_cand_meta[idx_slot].has_ev) {
                    g_cand_evs[idx_slot] = g_probe_rdr.info.exposure_bias_ev;
                    g_cand_meta[idx_slot].has_ev = 1u;
                }
                if (g_probe_rdr.info.has_exposure_mode && !g_cand_meta[idx_slot].has_exp_mode) {
                    g_cand_meta[idx_slot].has_exp_mode = 1u;
                    g_cand_meta[idx_slot].exp_mode = (uint8_t)g_probe_rdr.info.exposure_mode;
                }
                if (g_probe_rdr.info.has_mn_bracket && !g_cand_meta[idx_slot].has_mn_bracket) {
                    g_cand_meta[idx_slot].has_mn_bracket = 1u;
                    g_cand_meta[idx_slot].mn_bracket = g_probe_rdr.info.mn_bracket_mode;
                }
                if (g_probe_rdr.info.mn_sequence_num > 0u && !g_cand_meta[idx_slot].has_seq) {
                    g_cand_meta[idx_slot].has_seq = 1u;
                    g_cand_meta[idx_slot].seq_num = (uint16_t)g_probe_rdr.info.mn_sequence_num;
                }
                if (g_probe_rdr.info.has_capture_time && !g_cand_meta[idx_slot].has_time_ms) {
                    g_cand_meta[idx_slot].has_time_ms = 1u;
                    g_cand_meta[idx_slot].time_ms = g_probe_rdr.info.capture_time_ms;
                }
                s9_rw2_close(&g_probe_rdr);
            } else {
                /* RW2 header still unfinalized by Venus Engine SD writer */
                g_cand_has_rw2[idx_slot] = 0u;
            }
            (void)s9_io_close(&g_in_io[0]);
        } else {
            /* RW2 still locked for write by Venus Engine SD writer */
            g_cand_has_rw2[idx_slot] = 0u;
        }
    }
}

static void push_dcim_candidate(size_t *io_cnt, uint16_t folder, uint16_t n,
                                bool has_rw2, bool has_jpg, char pfx) {
    size_t c = *io_cnt;
    if (c == 7u) {
        for (size_t k = 0u; k < 6u; ++k) {
            memcpy(g_cand_rw2[k], g_cand_rw2[k + 1u], sizeof(g_cand_rw2[0]));
            memcpy(g_cand_jpg[k], g_cand_jpg[k + 1u], sizeof(g_cand_jpg[0]));
            g_cand_has_rw2[k] = g_cand_has_rw2[k + 1u];
            g_cand_has_jpg[k] = g_cand_has_jpg[k + 1u];
            g_cand_prefix[k]  = g_cand_prefix[k + 1u];
            g_cand_nums[k]    = g_cand_nums[k + 1u];
            g_cand_evs[k]     = g_cand_evs[k + 1u];
            g_cand_meta[k]    = g_cand_meta[k + 1u];
        }
        c = 6u;
    }
    g_cand_rw2[c][0] = '\0';
    g_cand_jpg[c][0] = '\0';
    if (has_rw2) build_dcim_rw2_path(g_cand_rw2[c], sizeof(g_cand_rw2[0]), folder, n, pfx);
    if (has_jpg) build_dcim_jpg_path(g_cand_jpg[c], sizeof(g_cand_jpg[0]), folder, n, pfx);
    g_cand_has_rw2[c] = has_rw2 ? 1u : 0u;
    g_cand_has_jpg[c] = has_jpg ? 1u : 0u;
    g_cand_prefix[c]  = pfx;
    g_cand_nums[c]    = n;
    probe_candidate_slot_ev(c);
    *io_cnt = c + 1u;
}

static bool cand_slot_is_aeb(size_t c) {
    const s9_cand_meta_t *m = &g_cand_meta[c];
    if (!m->has_ev) return false;
    bool aeb_exif_ok = (m->has_exp_mode && m->exp_mode == 2u) ||
                       (!m->has_exp_mode && m->has_mn_bracket && m->mn_bracket != 0u);
    if (!aeb_exif_ok) return false;
    if (m->has_mn_bracket && m->mn_bracket == 0u) return false;
    return true;
}

static bool cand_pair_same_aeb_burst(size_t a, size_t b) {
    if (!cand_slot_is_aeb(a) || !cand_slot_is_aeb(b)) return false;
    if (g_cand_nums[b] != (uint16_t)(g_cand_nums[a] + 1u)) return false;
    if (g_cand_prefix[a] != g_cand_prefix[b]) return false;
    /* Panasonic MakerNote 0x002B SequenceNumber increments 1..N within a single burst */
    if (g_cand_meta[a].has_seq && g_cand_meta[b].has_seq) {
        if (g_cand_meta[b].seq_num <= g_cand_meta[a].seq_num) return false;
    }
    if (g_cand_meta[a].has_time_ms && g_cand_meta[b].has_time_ms) {
        int64_t dt = g_cand_meta[b].time_ms - g_cand_meta[a].time_ms;
        if (dt < -1000 || dt > 6000) return false;
    }
    return true;
}

/*
 * P0-1 Strict Automatic-AEB Burst Selector:
 *   Finds the latest contiguous single-shutter AEB burst run `[b0 .. b1]` (`3 <= len <= 7`),
 *   verifying contiguous DCF sequence, EXIF `ExposureMode == 2` / MakerNote `0x0045 != 0`,
 *   ascending MakerNote `0x002B` burst index, tight capture timestamps, and symmetric EV steps.
 *   Never falls back to flat/manual EVs and never cherry-picks across separate single shots!
 */
static bool select_verified_auto_aeb_burst(size_t cand_cnt,
                                           uint8_t ev_step_cfg,
                                           size_t out_idx[3],
                                           size_t *out_burst_start,
                                           size_t *out_burst_end) {
    if (cand_cnt < 3u) return false;

    /* Walk newest-first to locate the latest valid contiguous AEB burst group */
    size_t pos = cand_cnt;
    while (pos >= 3u) {
        size_t b_end = pos - 1u;
        if (!cand_slot_is_aeb(b_end)) {
            pos -= 1u;
            continue;
        }
        size_t b_start = b_end;
        while (b_start > 0u && cand_pair_same_aeb_burst(b_start - 1u, b_start)) {
            b_start -= 1u;
        }
        size_t blen = b_end - b_start + 1u;
        if (blen >= 3u) {
            bool span_ok = true;
            if (g_cand_meta[b_start].has_time_ms && g_cand_meta[b_end].has_time_ms) {
                int64_t tot_dt = g_cand_meta[b_end].time_ms - g_cand_meta[b_start].time_ms;
                if (tot_dt < -1000 || tot_dt > 15000) span_ok = false;
            }
            size_t rel[3] = {0u, 1u, 2u};
            bool use_man = false;
            if (span_ok &&
                s9_hdr_select_bracket_trio(&g_cand_evs[b_start], blen, ev_step_cfg,
                                           rel, g_manual_evs, &use_man) == S9_OK &&
                !use_man) {
                size_t i0 = b_start + rel[0];
                size_t i1 = b_start + rel[1];
                size_t i2 = b_start + rel[2];
                double trio_evs[3] = { g_cand_evs[i0], g_cand_evs[i1], g_cand_evs[i2] };
                if (s9_hdr_validate_bracket_evs(trio_evs, ev_step_cfg)) {
                    out_idx[0] = i0;
                    out_idx[1] = i1;
                    out_idx[2] = i2;
                    *out_burst_start = b_start;
                    *out_burst_end   = b_end;
                    return true;
                }
            }
        }
        pos = b_start;
    }
    return false;
}

/*
 * P0-2 / P0-3 / P1-5 Transactional Output Commit & Atomic Backup Rollback:
 *   1. Flush RAM-staged JPG to same-folder S9HDR_J.TMP and validate all .TMP outputs BEFORE touching originals;
 *   2. Back up originals (_EV1.._EV3 when save_orig==true, or _BAK for target slot 3 when save_orig==false),
 *      rolling back every completed rename immediately if ANY backup fails;
 *   3. Commit .TMP outputs into slot 3 and verify final files exist (rolling back slot 3 on any error);
 *   4. Only after final HDR files are verified on SD: clean unused originals & sync CONTENTS.D00.
 */
static int commit_dcim_outputs_and_cleanup(uint16_t folder,
                                           const size_t chron[3],
                                           bool do_rw2,
                                           bool do_jpg,
                                           bool save_orig,
                                           bool jpg_in_ram,
                                           int64_t rw2_out_bytes,
                                           int64_t *io_jpg_out_bytes,
                                           uint32_t *out_del_ok,
                                           uint32_t *out_del_expected,
                                           bool *out_dcf_synced,
                                           bool *out_clean_warn,
                                           uint64_t *out_commit_ticks,
                                           uint64_t *out_del_ticks) {
    static const char *const ev_jpg_sfx[3] = {"_EV1.JPG", "_EV2.JPG", "_EV3.JPG"};
    static const char *const ev_rw2_sfx[3] = {"_EV1.RW2", "_EV2.RW2", "_EV3.RW2"};

    *out_del_ok       = 0u;
    *out_del_expected = 0u;
    *out_dcf_synced   = false;
    *out_clean_warn   = false;
    if (out_commit_ticks) *out_commit_ticks = 0u;
    if (out_del_ticks)    *out_del_ticks    = 0u;

    uint64_t t_commit0 = s9_aarch64_read_cntvct();

    /* Phase 1: Flush RAM-staged JPEG to same-folder S9HDR_J.TMP & validate all temporary outputs */
    if (do_jpg) {
        if (jpg_in_ram) {
            /* Note: s9_jpeg_fuse_streams pads MPF JPEGs with <=511 zero bytes to a 512B sector boundary! */
            size_t eoi_end = g_ram_stage.len;
            while (eoi_end > 2u && (g_ram_stage.len - eoi_end) < 512u &&
                   g_ram_stage.base[eoi_end - 1u] == 0x00u) {
                eoi_end -= 1u;
            }
            if (!g_ram_stage.base || g_ram_stage.len < 256u || eoi_end < 4u ||
                g_ram_stage.base[0] != 0xFFu || g_ram_stage.base[1] != 0xD8u ||
                g_ram_stage.base[eoi_end - 2u] != 0xFFu ||
                g_ram_stage.base[eoi_end - 1u] != 0xD9u) {
                if (do_rw2) venus_delete_file_if_supported(g_tmp_rw2_path);
                return S9_ERR_IO;
            }
            int wrc = venus_write_mem_to_sd(g_tmp_jpg_path, g_ram_stage.base, g_ram_stage.len);
            if (wrc != S9_OK) {
                venus_delete_file_if_supported(g_tmp_jpg_path);
                if (do_rw2) venus_delete_file_if_supported(g_tmp_rw2_path);
                return wrc;
            }
            *io_jpg_out_bytes = (int64_t)g_ram_stage.len;
        }
        if (*io_jpg_out_bytes < 256 || !venus_file_exists(g_tmp_jpg_path)) {
            venus_delete_file_if_supported(g_tmp_jpg_path);
            if (do_rw2) venus_delete_file_if_supported(g_tmp_rw2_path);
            return S9_ERR_IO;
        }
    }
    if (do_rw2) {
        if (rw2_out_bytes < 512 || !venus_file_exists(g_tmp_rw2_path)) {
            venus_delete_file_if_supported(g_tmp_rw2_path);
            if (do_jpg) venus_delete_file_if_supported(g_tmp_jpg_path);
            return S9_ERR_IO;
        }
    }

    /* Phase 2: Back up originals atomically (full rollback if any single backup fails!) */
    uint32_t bak_cnt = 0u;
    size_t last_ci   = chron[2];
    uint16_t last_n  = g_cand_nums[last_ci];
    char last_pfx    = g_cand_prefix[last_ci] ? g_cand_prefix[last_ci] : 'P';
    int rc           = S9_OK;
    bool rw2_committed = false;
    bool jpg_committed = false;

    if (save_orig) {
        for (int m = 0; m < 3; ++m) {
            size_t ci = chron[m];
            uint16_t cnum = g_cand_nums[ci];
            char cpfx = g_cand_prefix[ci] ? g_cand_prefix[ci] : 'P';
            if (g_cand_has_jpg[ci]) {
                build_dcim_ext_path(g_ev_bak_path, sizeof(g_ev_bak_path), folder, cnum, cpfx, ev_jpg_sfx[m]);
                rc = venus_move_to_backup(g_cand_jpg[ci], g_ev_bak_path);
                if (rc != S9_OK) goto rollback_backups;
                copy_str_trim(g_bak_orig[bak_cnt], sizeof(g_bak_orig[0]), g_cand_jpg[ci], strlen(g_cand_jpg[ci]));
                copy_str_trim(g_bak_dst[bak_cnt],  sizeof(g_bak_dst[0]),  g_ev_bak_path,  strlen(g_ev_bak_path));
                bak_cnt += 1u;
            }
            if (g_cand_has_rw2[ci]) {
                build_dcim_ext_path(g_ev_bak_path, sizeof(g_ev_bak_path), folder, cnum, cpfx, ev_rw2_sfx[m]);
                rc = venus_move_to_backup(g_cand_rw2[ci], g_ev_bak_path);
                if (rc != S9_OK) goto rollback_backups;
                copy_str_trim(g_bak_orig[bak_cnt], sizeof(g_bak_orig[0]), g_cand_rw2[ci], strlen(g_cand_rw2[ci]));
                copy_str_trim(g_bak_dst[bak_cnt],  sizeof(g_bak_dst[0]),  g_ev_bak_path,  strlen(g_ev_bak_path));
                bak_cnt += 1u;
            }
        }
    } else {
        if (do_rw2 && g_cand_has_rw2[last_ci]) {
            build_dcim_ext_path(g_ev_bak_path, sizeof(g_ev_bak_path), folder, last_n, last_pfx, "_BAK.RW2");
            venus_delete_file_if_supported(g_ev_bak_path);
            rc = venus_move_to_backup(g_live_rw2_out, g_ev_bak_path);
            if (rc != S9_OK) goto rollback_backups;
            copy_str_trim(g_bak_orig[bak_cnt], sizeof(g_bak_orig[0]), g_live_rw2_out, strlen(g_live_rw2_out));
            copy_str_trim(g_bak_dst[bak_cnt],  sizeof(g_bak_dst[0]),  g_ev_bak_path,  strlen(g_ev_bak_path));
            bak_cnt += 1u;
        }
        if (do_jpg && g_cand_has_jpg[last_ci]) {
            build_dcim_ext_path(g_ev_bak_path, sizeof(g_ev_bak_path), folder, last_n, last_pfx, "_BAK.JPG");
            venus_delete_file_if_supported(g_ev_bak_path);
            rc = venus_move_to_backup(g_live_jpg_out, g_ev_bak_path);
            if (rc != S9_OK) goto rollback_backups;
            copy_str_trim(g_bak_orig[bak_cnt], sizeof(g_bak_orig[0]), g_live_jpg_out, strlen(g_live_jpg_out));
            copy_str_trim(g_bak_dst[bak_cnt],  sizeof(g_bak_dst[0]),  g_ev_bak_path,  strlen(g_ev_bak_path));
            bak_cnt += 1u;
        }
    }

    /* Phase 3: Commit same-folder temporary HDR files into final DCF slot 3 & verify on SD */
    if (do_rw2) {
        rc = venus_commit_tmp_to_final(g_tmp_rw2_path, g_live_rw2_out, NULL);
        if (rc != S9_OK) goto rollback_backups;
        rw2_committed = true;
    }
    if (do_jpg) {
        const s9_jpeg_mpf_patch_t *patch_opt = jpg_in_ram ? NULL : &g_jpeg_stats.mpf_patch;
        rc = venus_commit_tmp_to_final(g_tmp_jpg_path, g_live_jpg_out, patch_opt);
        if (rc != S9_OK) goto rollback_backups;
        jpg_committed = true;
    }

    uint64_t t_del0 = s9_aarch64_read_cntvct();
    if (out_commit_ticks) *out_commit_ticks = t_del0 - t_commit0;

    /* Phase 4: Final outputs verified! Now clean up temporary slot-3 backups & unused originals */
    uint32_t del_ok = 0u;
    uint32_t del_exp = 0u;
    bool dcf_synced = false;

    if (!save_orig) {
        for (uint32_t k = 0u; k < bak_cnt; ++k) {
            del_exp += 1u;
            if (venus_delete_file_checked(g_bak_dst[k])) {
                del_ok += 1u;
            }
        }
    }
    uint64_t t_del1 = s9_aarch64_read_cntvct();
    g_del_bak_ticks = t_del1 - t_del0;

    bool can_sync_moved = venus_dcf_sync_ready();
    uint32_t dcf_sem = venus_dcf_lock();
    for (int m = 0; m < 2; ++m) {
        size_t ci = chron[m];
        uint16_t cnum = g_cand_nums[ci];
        char cpfx = g_cand_prefix[ci] ? g_cand_prefix[ci] : 'P';
        if (g_cand_has_rw2[ci] && (!save_orig || can_sync_moved)) {
            build_dcim_rw2_path(g_del_dcim_path, sizeof(g_del_dcim_path), folder, cnum, cpfx);
            del_exp += 1u;
            if (venus_delete_dcim_media(g_del_dcim_path, save_orig, &dcf_synced) &&
                (save_orig || !venus_file_exists(g_del_dcim_path))) {
                del_ok += 1u;
            }
        }
        if (g_cand_has_jpg[ci] && (!save_orig || can_sync_moved)) {
            build_dcim_jpg_path(g_del_dcim_path, sizeof(g_del_dcim_path), folder, cnum, cpfx);
            del_exp += 1u;
            if (venus_delete_dcim_media(g_del_dcim_path, save_orig, &dcf_synced) &&
                (save_orig || !venus_file_exists(g_del_dcim_path))) {
                del_ok += 1u;
            }
        }
    }
    if (!do_rw2 && g_cand_has_rw2[last_ci] && (!save_orig || can_sync_moved)) {
        del_exp += 1u;
        if (venus_delete_dcim_media(g_live_rw2_out, save_orig, &dcf_synced) &&
            (save_orig || !venus_file_exists(g_live_rw2_out))) {
            del_ok += 1u;
        }
    }
    uint64_t t_del2 = s9_aarch64_read_cntvct();
    g_del_dcf_ticks = t_del2 - t_del1;
    venus_dcf_unlock(dcf_sem, dcf_synced);
    uint64_t t_del3 = s9_aarch64_read_cntvct();
    g_dcf_cmt_ticks = t_del3 - t_del2;
    if (out_del_ticks) *out_del_ticks = t_del3 - t_del0;

    *out_del_ok       = del_ok;
    *out_del_expected = del_exp;
    *out_dcf_synced   = dcf_synced;
    *out_clean_warn   = (del_ok < del_exp);
    return S9_OK;

rollback_backups:
    if (out_commit_ticks) *out_commit_ticks = s9_aarch64_read_cntvct() - t_commit0;
    if (rw2_committed) {
        venus_delete_file_if_supported(g_live_rw2_out);
    }
    if (jpg_committed) {
        venus_delete_file_if_supported(g_live_jpg_out);
    }
    bool all_restored = true;
    for (uint32_t k = bak_cnt; k > 0u; --k) {
        uint32_t bi = k - 1u;
        if (venus_move_to_backup(g_bak_dst[bi], g_bak_orig[bi]) != S9_OK ||
            !venus_file_exists(g_bak_orig[bi])) {
            all_restored = false;
        }
    }
    /* Only remove .TMP staging files once 100% of originals are verified back in place */
    if (all_restored) {
        venus_delete_file_if_supported(g_tmp_rw2_path);
        venus_delete_file_if_supported(g_tmp_jpg_path);
    }
    return (rc != S9_OK) ? rc : S9_ERR_IO;
}

static bool fuse_latest_dcim_bracket(bool manual_request) {
    uint16_t ro_folder = *(volatile const uint16_t *)(uintptr_t)S9_FW0210_DCF_FOLDER_RO_ADDR;
    uint16_t ro_num    = *(volatile const uint16_t *)(uintptr_t)S9_FW0210_DCF_FILENUM_RO_ADDR;
    uint16_t folder    = (g_state.dcf_base_folder >= 100u) ? g_state.dcf_base_folder : ro_folder;
    if (folder < 100u) folder = 100u;

    size_t cand_cnt = 0u;
    uint16_t highest_found = g_state.dcf_base_num;

    uint32_t retries_used = g_state.probe_retries;

    if (manual_request) {
        sync_dcim_watermark_from_sd();
        folder = g_state.dcf_base_folder;
        highest_found = g_state.dcf_base_num;
        if (highest_found < 3u) return false;
        uint16_t start_n = (highest_found > 8u) ? (uint16_t)(highest_found - 8u) : 1u;
        for (uint16_t n = start_n; n <= highest_found; ++n) {
            bool has_rw2 = false, has_jpg = false;
            char pfx = 'P';
            if (!dcim_slot_probe_ex(folder, n, &has_rw2, &has_jpg, &pfx)) continue;
            push_dcim_candidate(&cand_cnt, folder, n, has_rw2, has_jpg, pfx);
        }
    } else {
        uint16_t start_n = (uint16_t)(g_state.dcf_base_num + 1u);
        uint16_t min_target = (ro_num > g_state.dcf_base_num) ? ro_num : start_n;
        uint32_t misses = 0u;
        bool found_any = false;
        /* Lightweight existence scan first (never cap at 7 oldest files if user shot while HDR=OFF!) */
        for (uint32_t step = 0u; step < 128u && (uint32_t)start_n + step <= 9999u; ++step) {
            uint16_t n = (uint16_t)(start_n + step);
            if (dcim_slot_probe_ex(folder, n, NULL, NULL, NULL)) {
                highest_found = n;
                found_any = true;
                misses = 0u;
            } else if (n >= min_target) {
                misses += 1u;
                if (misses >= 4u) break;
            }
        }

        if (!found_any && dcim_slot_probe_ex((uint16_t)(folder + 1u), 1u, NULL, NULL, NULL)) {
            folder = (uint16_t)(folder + 1u);
            g_state.dcf_base_folder = folder;
            g_state.dcf_base_num = 0u;
            start_n = 1u;
            highest_found = 0u;
            for (uint16_t n = 1u; n <= 64u; ++n) {
                if (!dcim_slot_probe_ex(folder, n, NULL, NULL, NULL)) break;
                highest_found = n;
                found_any = true;
            }
        }

        if (found_any) {
            /* Probe EXIF only on the NEWEST <= 7 slots so latest burst is always in window! */
            uint16_t win_start = (highest_found > 6u && (uint16_t)(highest_found - 6u) > start_n)
                                     ? (uint16_t)(highest_found - 6u)
                                     : start_n;
            for (uint16_t n = win_start; n <= highest_found; ++n) {
                bool has_rw2 = false, has_jpg = false;
                char pfx = 'P';
                if (!dcim_slot_probe_ex(folder, n, &has_rw2, &has_jpg, &pfx)) continue;
                push_dcim_candidate(&cand_cnt, folder, n, has_rw2, has_jpg, pfx);
            }
        }

        if (cand_cnt < 3u) {
            /* If captured frame(s) already prove non-AEB single-shot EXIF, advance watermark immediately */
            bool known_non_aeb = (cand_cnt > 0u);
            for (size_t k = 0u; k < cand_cnt; ++k) {
                const s9_cand_meta_t *m = &g_cand_meta[k];
                bool non_aeb = (m->has_exp_mode && m->exp_mode != 2u) ||
                               (m->has_mn_bracket && m->mn_bracket == 0u);
                if (!non_aeb) {
                    known_non_aeb = false;
                    break;
                }
            }
            if (!known_non_aeb && g_state.shutter_armed != 0u && g_state.probe_retries < 8u) {
                g_state.probe_retries += 1u;
                g_state.shutter_idle_ticks = 2u; /* Re-probe in 1s */
            } else {
                if (highest_found > g_state.dcf_base_num) {
                    g_state.dcf_base_folder = folder;
                    g_state.dcf_base_num    = highest_found;
                    g_state.dcf_seen_num    = highest_found;
                    g_menu.dcf_folder       = folder;
                    g_menu.dcf_filenum      = highest_found;
                }
                g_state.shutter_armed = 0u;
                g_state.probe_retries = 0u;
            }
            return false;
        }

        /*
         * Wait for Venus Engine's background SD writer to finish flushing the latest 3-frame burst!
         * Real DC-S9 RAW+FINE bursts flush in the order:
         *   shot1.JPG -> shot2.JPG -> shot1.RW2 -> shot2.RW2 -> shot3.JPG -> shot3.RW2 (~30 MB last!).
         * P1-2: If KEEP_RW2==1 and RAW flush times out after 8 retries, NEVER downgrade to JPG-only
         *       (which would delete existing RAW originals) — abort cleanly leaving all originals intact!
         */
        bool any_rw2 = false, all_cands_rw2 = true;
        bool any_jpg = false, all_cands_jpg = true;
        size_t tail_k0 = (cand_cnt > 3u) ? (cand_cnt - 3u) : 0u;
        for (size_t k = tail_k0; k < cand_cnt; ++k) {
            if (g_cand_has_rw2[k]) any_rw2 = true; else all_cands_rw2 = false;
            if (g_cand_has_jpg[k]) any_jpg = true; else all_cands_jpg = false;
        }
        bool flush_incomplete = ((g_menu.cfg.keep_rw2 != 0u) && any_rw2 && !all_cands_rw2) ||
                                (any_jpg && !all_cands_jpg);
        if (flush_incomplete) {
            if (g_state.probe_retries < 8u) {
                g_state.shutter_armed = 1u;
                g_state.probe_retries += 1u;
                g_state.shutter_idle_ticks = 2u; /* Re-probe in 1s */
                return false;
            }
            g_state.dcf_base_folder = folder;
            g_state.dcf_base_num    = highest_found;
            g_state.dcf_seen_num    = highest_found;
            g_menu.dcf_folder       = folder;
            g_menu.dcf_filenum      = highest_found;
            g_state.shutter_armed   = 0u;
            g_state.probe_retries   = 0u;
            g_menu.busy             = S9_HDR_ERROR;
            g_menu.progress_pct     = 0u;
            g_state.hud_hold_ticks  = 4u;
            if (g_osd.is_open) {
                if (g_menu.menu_open) (void)osd_present_current();
                else                  (void)osd_present_hud_only();
            }
            str_buf_t sb;
            sb_init(&sb, g_log_buf, sizeof(g_log_buf));
            sb_str(&sb, "S9HDR v" S9HDR_VERSION_STRING " (DC-S9 FW 0210)\r\nMODE=ABORT_INCOMPLETE_MEDIA\r\n");
            sb_str(&sb, "KEEP_RW2="); sb_u64(&sb, g_menu.cfg.keep_rw2 ? 1u : 0u);
            sb_str(&sb, " ANY_RW2="); sb_u64(&sb, any_rw2 ? 1u : 0u);
            sb_str(&sb, " ALL_RW2="); sb_u64(&sb, all_cands_rw2 ? 1u : 0u);
            sb_str(&sb, " ALL_JPG="); sb_u64(&sb, all_cands_jpg ? 1u : 0u);
            sb_str(&sb, "\r\nSTATUS=RAW_INCOMPLETE_ABORT\r\n");
            g_fs_ops.write_file(NULL, "A:\\S9HDR.TXT", sb.dst, (uint32_t)sb.len);
            return false;
        }

        retries_used            = g_state.probe_retries;
        g_state.dcf_base_folder = folder;
        g_state.dcf_base_num    = highest_found;
        g_state.dcf_seen_num    = highest_found;
        g_menu.dcf_folder       = folder;
        g_menu.dcf_filenum      = highest_found;
        g_state.shutter_armed   = 0u;
        g_state.probe_retries   = 0u;
    }

    if (cand_cnt < 3u) return false;

    size_t idx[3] = {0u, 1u, 2u};
    size_t burst_start = 0u, burst_end = 0u;
    bool use_manual = false;
    if (manual_request) {
        if (s9_hdr_select_bracket_trio(g_cand_evs, cand_cnt, g_menu.cfg.ev_step,
                                       idx, g_manual_evs, &use_manual) != S9_OK) {
            return false;
        }
    } else {
        if (!select_verified_auto_aeb_burst(cand_cnt, g_menu.cfg.ev_step,
                                            idx, &burst_start, &burst_end)) {
            return false;
        }
    }

    /* Sort the 3 selected candidate slots in chronological DCF order -> _EV1, _EV2, _EV3 */
    size_t chron[3] = { idx[0], idx[1], idx[2] };
    for (int a = 0; a < 2; ++a) {
        for (int b = a + 1; b < 3; ++b) {
            if (g_cand_nums[chron[b]] < g_cand_nums[chron[a]]) {
                size_t t = chron[a];
                chron[a] = chron[b];
                chron[b] = t;
            }
        }
    }

    size_t last_ci    = chron[2];
    uint16_t last_num = g_cand_nums[last_ci];
    char last_pfx     = g_cand_prefix[last_ci] ? g_cand_prefix[last_ci] : 'P';

    bool have_all_jpg = (g_cand_has_jpg[idx[0]] && g_cand_has_jpg[idx[1]] && g_cand_has_jpg[idx[2]]);
    bool have_all_rw2 = (g_cand_has_rw2[idx[0]] && g_cand_has_rw2[idx[1]] && g_cand_has_rw2[idx[2]]);
    bool trio_any_rw2 = (g_cand_has_rw2[idx[0]] || g_cand_has_rw2[idx[1]] || g_cand_has_rw2[idx[2]]);
    bool trio_any_jpg = (g_cand_has_jpg[idx[0]] || g_cand_has_jpg[idx[1]] || g_cand_has_jpg[idx[2]]);

    /* P1-2: Never silently drop RW2 (or JPG) when part of the trio is missing that format! */
    if ((g_menu.cfg.keep_rw2 != 0u && trio_any_rw2 && !have_all_rw2) ||
        (trio_any_jpg && !have_all_jpg)) {
        g_menu.busy            = S9_HDR_ERROR;
        g_menu.progress_pct    = 0u;
        g_state.hud_hold_ticks = 4u;
        if (g_osd.is_open) {
            if (g_menu.menu_open) (void)osd_present_current();
            else                  (void)osd_present_hud_only();
        }
        return false;
    }

    bool do_rw2 = (g_menu.cfg.keep_rw2 != 0u) && have_all_rw2;
    bool do_jpg = have_all_jpg;
    /* Fallback: if user set KEEP_RW2=OFF on a RAW-only camera setup with 0 JPGs, still fuse RW2 */
    if (!do_jpg && !do_rw2 && have_all_rw2) {
        do_rw2 = true;
    }
    if (!do_jpg && !do_rw2) return false;

    build_dcim_jpg_path(g_live_jpg_out, sizeof(g_live_jpg_out), folder, last_num, last_pfx);
    build_dcim_rw2_path(g_live_rw2_out, sizeof(g_live_rw2_out), folder, last_num, last_pfx);
    build_dcim_tmp_path(g_tmp_rw2_path, sizeof(g_tmp_rw2_path), folder, "S9HDR_O.TMP");
    build_dcim_tmp_path(g_tmp_jpg_path, sizeof(g_tmp_jpg_path), folder, "S9HDR_J.TMP");
    g_rename_fallbacks = 0u;
    g_jpg_preloaded_cnt = 0u;
    g_del_bak_ticks = 0u;
    g_del_dcf_ticks = 0u;
    g_dcf_cmt_ticks = 0u;

    bool save_orig = (g_menu.cfg.save_originals != 0u);

    g_dcim_batch_active = true;
    g_menu.rw2_active = do_rw2 ? 1u : 0u;
    g_menu.jpg_active = do_jpg ? 1u : 0u;
    g_menu.rw2_pct    = do_rw2 ? 2u : 0u;
    g_menu.jpg_pct    = (!do_rw2 && do_jpg) ? 2u : 0u;
    update_osd_hud_progress(3u);

    /* Read directly from untouched DCIM originals during synthesis (P0-2 transactional safety!) */
    for (int i = 0; i < 3; ++i) {
        copy_str_trim(g_live_rw2_in[i], sizeof(g_live_rw2_in[i]),
                      g_cand_rw2[idx[i]], strlen(g_cand_rw2[idx[i]]));
        copy_str_trim(g_live_jpg_in[i], sizeof(g_live_jpg_in[i]),
                      g_cand_jpg[idx[i]], strlen(g_cand_jpg[idx[i]]));
    }

    /* Clean any stale .TMP staging artifacts (both same-directory and legacy root) */
    if (do_rw2) {
        venus_delete_file_if_supported(g_tmp_rw2_path);
        venus_delete_file_if_supported("A:\\S9HDR_O.TMP");
    }
    if (do_jpg) {
        venus_delete_file_if_supported(g_tmp_jpg_path);
        venus_delete_file_if_supported("A:\\S9HDR_J.TMP");
    }

    int rc = S9_OK;
    bool have_jpg_exact_shifts = false;
    s9_align_offset_t jpg_exact_shifts[3];
    memset(jpg_exact_shifts, 0, sizeof(jpg_exact_shifts));
    bool jpg_in_ram = false;
    bool jpg_used_ram = false;
    uint64_t jpg_ticks = 0u;
    uint64_t jpg_rd_ticks = 0u;
    uint64_t rw2_ticks = 0u;
    uint64_t commit_ticks = 0u;
    uint64_t del_ticks = 0u;
    int64_t rw2_out_bytes = 0;
    int64_t jpg_out_bytes = 0;
    size_t jpg_peak_heap = 0u;
    uint32_t t_wall0 = g_state.wall_seconds;
    uint64_t t_tick0 = s9_aarch64_read_cntvct();
    memset(&g_io_stats, 0, sizeof(g_io_stats));
    memset(&g_fuse_stats, 0, sizeof(g_fuse_stats));
    memset(&g_jpeg_stats, 0, sizeof(g_jpeg_stats));

    /* Estimate live BIS/Gyro priors up front so BOTH JPG and RW2 can use them! */
    bool have_gyro = (g_menu.cfg.align_pref != (uint8_t)S9_HDR_ALIGN_OFF &&
                      estimate_burst_gyro_priors(g_live_jpg_in[0],
                                                 have_all_jpg ? g_live_jpg_in[1] : "",
                                                 g_live_jpg_in[2],
                                                 g_gyro_priors));
    g_bis_count = 0u;

    /*
     * Step 1: Run Mertens Multi-Scale LUT-HDR JPEG synthesis FIRST when enabled.
     *         Its static-locked 1:1 shifts (when L-size 1:1 sensor pitch) are reused directly
     *         by RW2 V8 synthesis, skipping the entire 3-frame V8 alignment decode (~25% of RW2 time)!
     */
    if (do_jpg) {
        g_prog_pct_lo = 4u;
        g_prog_pct_hi = do_rw2 ? 30u : 94u;
        g_menu.jpg_pct = 3u;
        update_osd_hud_progress(g_prog_pct_lo);
        rc = execute_three_jpeg_fuse(g_live_jpg_in[0], g_live_jpg_in[1], g_live_jpg_in[2],
                                     g_tmp_jpg_path,
                                     NULL,
                                     have_gyro ? g_gyro_priors : NULL,
                                     6000u,
                                     &jpg_in_ram,
                                     &jpg_peak_heap,
                                     &jpg_out_bytes);
        if (rc == S9_OK && jpg_in_ram) jpg_used_ram = true;
        if (rc == S9_OK && do_rw2) {
            /* Flush DRAM-staged JPEG to same-folder S9HDR_J.TMP before RW2 reuses ram_stage_buf */
            if (jpg_in_ram) {
                size_t eoi_end = g_ram_stage.len;
                while (eoi_end > 2u && (g_ram_stage.len - eoi_end) < 512u &&
                       g_ram_stage.base[eoi_end - 1u] == 0x00u) {
                    eoi_end -= 1u;
                }
                if (!g_ram_stage.base || g_ram_stage.len < 256u || eoi_end < 4u ||
                    g_ram_stage.base[0] != 0xFFu || g_ram_stage.base[1] != 0xD8u ||
                    g_ram_stage.base[eoi_end - 2u] != 0xFFu ||
                    g_ram_stage.base[eoi_end - 1u] != 0xD9u) {
                    rc = S9_ERR_IO;
                } else {
                    rc = venus_write_mem_to_sd(g_tmp_jpg_path, g_ram_stage.base, g_ram_stage.len);
                    if (rc == S9_OK) {
                        jpg_out_bytes = (int64_t)g_ram_stage.len;
                        jpg_in_ram = false;
                        /* MPF + Ultra HDR XMP were already patched in-place via ram_stage_seek */
                        g_jpeg_stats.mpf_patch.valid = false;
                    }
                }
            }
            if (rc == S9_OK) {
                g_menu.jpg_pct = 100u;
                uint32_t eff_w = (g_jpeg_stats.height * 3u > g_jpeg_stats.width * 2u)
                                     ? (g_jpeg_stats.height * 3u / 2u)
                                     : g_jpeg_stats.width;
                if (eff_w >= 5800u && g_menu.cfg.align_pref != (uint8_t)S9_HDR_ALIGN_OFF) {
                    for (int k = 0; k < 3; ++k) {
                        jpg_exact_shifts[k].dx = s9_align_snap_even(g_jpeg_stats.shifts[k].dx);
                        jpg_exact_shifts[k].dy = s9_align_snap_even(g_jpeg_stats.shifts[k].dy);
                        jpg_exact_shifts[k].confidence = 1.0f;
                    }
                    have_jpg_exact_shifts = true;
                }
            }
        }
        jpg_ticks = s9_aarch64_read_cntvct() - t_tick0;
        jpg_rd_ticks = g_io_stats.read_ticks;
        if (rc != S9_OK) {
            venus_delete_file_if_supported(g_tmp_jpg_path);
        }
    }

    /* Step 2: Optional 14-bit V8 HDR RAW synthesis -> staged in same DCIM folder for fast rename */
    if (rc == S9_OK && do_rw2) {
        uint64_t t_rw2_0 = s9_aarch64_read_cntvct();
        g_prog_pct_lo = do_jpg ? 32u : 4u;
        g_prog_pct_hi = 94u;
        g_menu.rw2_pct = 3u;
        update_osd_hud_progress(g_prog_pct_lo);
        rc = execute_three_frame_fuse(g_live_rw2_in[0], g_live_rw2_in[1], g_live_rw2_in[2],
                                      g_tmp_rw2_path, NULL,
                                      use_manual ? g_manual_evs : NULL,
                                      have_gyro ? g_gyro_priors : NULL,
                                      have_jpg_exact_shifts ? jpg_exact_shifts : NULL,
                                      S9_OK);
        rw2_ticks = s9_aarch64_read_cntvct() - t_rw2_0;
        if (rc == S9_OK) {
            rw2_out_bytes = g_out_ctx.total_written;
        } else {
            venus_delete_file_if_supported(g_tmp_rw2_path);
            if (do_jpg) venus_delete_file_if_supported(g_tmp_jpg_path);
        }
    }

    /* Step 3: Transactional validate -> atomic backup (with rollback) -> commit -> verify -> cleanup */
    uint32_t del_ok_cnt = 0u;
    uint32_t del_exp_cnt = 0u;
    bool dcf_synced = false;
    bool clean_warn = false;
    if (rc == S9_OK) {
        update_osd_hud_progress(96u);
        rc = commit_dcim_outputs_and_cleanup(folder, chron, do_rw2, do_jpg, save_orig,
                                             jpg_in_ram, rw2_out_bytes, &jpg_out_bytes,
                                             &del_ok_cnt, &del_exp_cnt, &dcf_synced, &clean_warn,
                                             &commit_ticks, &del_ticks);
    }

    g_dcim_batch_active = false;
    g_prog_pct_lo = 5u;
    g_prog_pct_hi = 98u;

    bool ok = (rc == S9_OK);
    if (ok) {
        if (do_rw2) g_menu.rw2_pct = 100u;
        if (do_jpg) g_menu.jpg_pct = 100u;
    }
    g_menu.busy = !ok ? S9_HDR_ERROR : (clean_warn ? S9_HDR_CLEAN_WARN : S9_HDR_DONE);
    g_menu.progress_pct = ok ? 100u : 0u;
    g_state.hud_hold_ticks = clean_warn ? 6u : 4u;
    if (ok) g_menu.last_out_num = last_num;
    if (g_osd.is_open) {
        if (g_menu.menu_open) (void)osd_present_current();
        else                  (void)osd_present_hud_only();
    }

    /* Write authoritative summary log for JPG+RW2, JPG-only, and RW2-only runs */
    {
        uint64_t dt_ticks = s9_aarch64_read_cntvct() - t_tick0;
        uint32_t dt_sec = g_state.wall_seconds - t_wall0;
        const char *mode_name = (do_jpg && do_rw2) ? "FUSE_JPG_RW2\r\n"
                              : (do_jpg ? "FUSE_JPG_ONLY\r\n" : "FUSE_RW2_ONLY\r\n");
        const char *st_name   = !ok ? "ERROR\r\n"
                              : (clean_warn ? "PARTIAL_CLEANUP_WARN\r\n" : "OK\r\n");
        str_buf_t sb;
        sb_init(&sb, g_log_buf, sizeof(g_log_buf));
        sb_str(&sb, "S9HDR v" S9HDR_VERSION_STRING " (DC-S9 FW 0210)\r\n");
        sb_str(&sb, "MODE="); sb_str(&sb, mode_name);
        sb_str(&sb, "RAW14_CFG="); sb_u64(&sb, g_menu.cfg.raw14_en);
        sb_str(&sb, " RAW14_HW="); sb_u64(&sb, g_state.raw14_status);
        sb_str(&sb, " AEB_HW=");   sb_u64(&sb, g_state.aeb_hw_state);
        sb_str(&sb, " FAST_FUSE="); sb_u64(&sb, g_menu.cfg.fast_fuse ? 1u : 0u);
        sb_str(&sb, " ULTRA_HDR="); sb_u64(&sb, (uint64_t)(g_menu.cfg.ultra_hdr % 3u));
        if (do_jpg) {
            sb_str(&sb, " SMP_JPG="); sb_u64(&sb, g_jpeg_stats.smp_workers_used ? g_jpeg_stats.smp_workers_used : 1u);
            if (g_jpeg_stats.gainmap_bytes > 0u) {
                sb_str(&sb, " GM_BYTES="); sb_u64(&sb, g_jpeg_stats.gainmap_bytes);
            }
        }
        if (do_rw2) {
            sb_str(&sb, " SMP_RW2="); sb_u64(&sb, g_fuse_stats.smp_workers_used ? g_fuse_stats.smp_workers_used : 1u);
        }
        sb_str(&sb, "\r\n");
        if (do_jpg) {
            sb_str(&sb, "RAM_STAGE="); sb_str(&sb, jpg_used_ram ? "YES" : "SD_FALLBACK");
            sb_str(&sb, " JPG_PRELOAD="); sb_u64(&sb, g_jpg_preloaded_cnt);
            sb_str(&sb, " JPG_TICKS="); sb_u64(&sb, jpg_ticks);
            sb_str(&sb, " JPG_RD="); sb_u64(&sb, jpg_rd_ticks);
            if (do_rw2) {
                sb_str(&sb, " RW2_TICKS="); sb_u64(&sb, rw2_ticks);
            }
            sb_str(&sb, "\r\n");
        } else if (do_rw2) {
            sb_str(&sb, "RW2_TICKS="); sb_u64(&sb, rw2_ticks);
            sb_str(&sb, "\r\n");
        }
        sb_str(&sb, "COMMIT_TICKS="); sb_u64(&sb, commit_ticks);
        sb_str(&sb, " DEL_TICKS="); sb_u64(&sb, del_ticks);
        sb_str(&sb, " DEL_BAK="); sb_u64(&sb, g_del_bak_ticks);
        sb_str(&sb, " DEL_DCF="); sb_u64(&sb, g_del_dcf_ticks);
        sb_str(&sb, " DCF_CMT="); sb_u64(&sb, g_dcf_cmt_ticks);
        sb_str(&sb, " REN_FB="); sb_u64(&sb, g_rename_fallbacks);
        sb_str(&sb, "\r\n");
        sb_str(&sb, "SAVE_ORIGINALS="); sb_u64(&sb, save_orig ? 1u : 0u);
        sb_str(&sb, " KEEP_RW2="); sb_u64(&sb, do_rw2 ? 1u : 0u);
        sb_str(&sb, " CFG_KEEP_RW2="); sb_u64(&sb, g_menu.cfg.keep_rw2 ? 1u : 0u);
        sb_str(&sb, " PROBE_RETRIES="); sb_u64(&sb, retries_used);
        sb_str(&sb, " DEL_OK="); sb_u64(&sb, del_ok_cnt);
        sb_str(&sb, " DEL_EXP="); sb_u64(&sb, del_exp_cnt);
        sb_str(&sb, " DCF_SYNC="); sb_u64(&sb, dcf_synced ? 1u : 0u);
        sb_str(&sb, "\r\n");
        if (do_rw2) {
            sb_str(&sb, "RW2_SHIFTS=");
            for (int i = 0; i < 3; ++i) {
                if (i > 0) sb_ch(&sb, ';');
                sb_i64(&sb, g_fuse_stats.offsets[i].dx); sb_ch(&sb, ','); sb_i64(&sb, g_fuse_stats.offsets[i].dy);
            }
            sb_str(&sb, " RW2_BYTES="); sb_i64(&sb, rw2_out_bytes);
            sb_str(&sb, "\r\n");
        }
        if (do_jpg) {
            sb_str(&sb, "JPG_SHIFTS=");
            for (int i = 0; i < 3; ++i) {
                if (i > 0) sb_ch(&sb, ';');
                sb_i64(&sb, g_jpeg_stats.shifts[i].dx); sb_ch(&sb, ','); sb_i64(&sb, g_jpeg_stats.shifts[i].dy);
            }
            sb_str(&sb, "\r\n");
            sb_str(&sb, "OUT_JPG="); sb_str(&sb, g_live_jpg_out); sb_str(&sb, "\r\n");
        }
        if (do_rw2) {
            sb_str(&sb, "OUT_RW2="); sb_str(&sb, g_live_rw2_out); sb_str(&sb, "\r\n");
        }
        if (do_jpg) {
            sb_str(&sb, "JPG_BYTES="); sb_i64(&sb, jpg_out_bytes);
            sb_str(&sb, " MPF_BYTES="); sb_u64(&sb, g_jpeg_stats.mpf_preview_bytes);
            sb_str(&sb, " THUMB_BYTES="); sb_u64(&sb, g_jpeg_stats.thumb_bytes); sb_str(&sb, "\r\n");
            sb_str(&sb, "JPG_PEAK_HEAP="); sb_u64(&sb, jpg_peak_heap); sb_str(&sb, "\r\n");
        }
        append_io_telemetry(&sb, dt_ticks);
        sb_str(&sb, "ELAPSED_SEC="); sb_u64(&sb, dt_sec);
        sb_str(&sb, " CNTVCT_D="); sb_u64(&sb, dt_ticks); sb_str(&sb, "\r\n");
        sb_str(&sb, "RC="); sb_i64(&sb, rc); sb_str(&sb, "\r\n");
        sb_str(&sb, "STATUS="); sb_str(&sb, st_name);
        g_fs_ops.write_file(NULL, "A:\\S9HDR.TXT", sb.dst, (uint32_t)sb.len);
    }

    return ok;
}

void s9_venus_job_c(void) {
    g_state.fuse_busy = 1u;

    if (g_state.boot_done != 0u) {
        bool manual = g_menu.fuse_now_requested;
        g_menu.fuse_now_requested = false;
        (void)fuse_latest_dcim_bracket(manual);
        g_state.fuse_busy = 0u;
        g_state.job_state = 2u;
        return;
    }

    fw_card_init_fn card_init = (fw_card_init_fn)(uintptr_t)S9_FW0210_CARD_INIT_ADDR;
    if (card_init() != 1) {
        g_state.fuse_busy = 0u;
        g_state.job_state = 2u;
        return;
    }

    s9_venus_fs_ops_fw0210(&g_fs_ops);
    memset(&g_io_stats, 0, sizeof(g_io_stats));
    g_fs_ops.dma_buf   = g_dma_read_buf;
    g_fs_ops.dma_cap   = sizeof(g_dma_read_buf);
    g_fs_ops.now_ticks = s9_aarch64_read_cntvct;
    g_fs_ops.stats     = &g_io_stats;
    cfg_set_defaults(&g_cfg);

    /* Load optional A:\S9HDR.CFG via verified CARD_READ */
    int32_t cfg_len = g_fs_ops.card_read(NULL, "A:\\S9HDR.CFG", g_cfg_buf, (uint32_t)(sizeof(g_cfg_buf) - 1u));
    bool cfg_found = (cfg_len > 0);
    if (cfg_found) {
        g_cfg_buf[cfg_len] = '\0';
        cfg_parse(&g_cfg, &g_menu.cfg, g_cfg_buf, (size_t)cfg_len);
    }

    /* P1-1: MODE=CHECK is strictly read-only — skip RAW14/AEB hardware writes, key hook & resident auto-fuse */
    if (!g_cfg.mode_check) {
        (void)s9_venus_apply_raw14(g_menu.cfg.raw14_en != 0u);
        (void)s9_venus_sync_aeb_drive();
    }

    /* Discover true SD card DCF watermark (even when EEPROM 0x10F825A64 lags behind!) */
    sync_dcim_watermark_from_sd();

    /* Read-only hardware telemetry */
    uint64_t p09_anchor = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    uint8_t  drive_byte = *(volatile const uint8_t  *)(uintptr_t)S9_FW0210_DRIVE_BYTE_ADDR;
    uint16_t clipnum_ro = *(volatile const uint16_t *)(uintptr_t)S9_FW0210_CLIPNUM_RO_ADDR;
    uint64_t cntfrq     = s9_effective_cntfrq();
    uint64_t t_st0      = s9_aarch64_read_cntvct();

    size_t st_peak = 0, st_bytes = 0;
    int st_rc = run_v8_selftest(&st_peak, &st_bytes);
    uint64_t t_st1 = s9_aarch64_read_cntvct();
    uint64_t st_us = (cntfrq > 0u) ? (((t_st1 - t_st0) * 1000000ull) / cntfrq) : 0u;

    /* Install P06 hardware key hook & initialize Crazy LUTs (0 NAND) ONLY in active MENU / FUSE modes */
    if (!g_cfg.mode_check) {
        install_key_hook_once();
        crazy_lut_boot_setup();
    }

    /* Run batch IN1..IN3 -> OUT fuse ONLY when requested AND output does not already exist */
    bool run_boot_fuse = false;
    if (g_cfg.mode_fuse && !g_cfg.mode_check) {
        if (g_cfg.force_fuse || !venus_file_exists(g_cfg.out_path)) {
            if (venus_file_exists(g_cfg.in_path[0])) {
                run_boot_fuse = true;
            }
        }
    }

    if (!run_boot_fuse) {
        const char *mode_tag = g_cfg.mode_check ? "CHECK\r\n"
                             : (g_cfg.mode_fuse ? "RESIDENT_HDR\r\n" : "MENU\r\n");
        str_buf_t sb;
        sb_init(&sb, g_log_buf, sizeof(g_log_buf));
        sb_str(&sb, "S9HDR v" S9HDR_VERSION_STRING " (DC-S9 FW 0210)\r\n");
        sb_str(&sb, "MODE="); sb_str(&sb, mode_tag);
        sb_str(&sb, "MENU_HOOK="); sb_str(&sb, g_state.key_hook_installed ? "INSTALLED\r\n" : "SKIPPED\r\n");
        sb_str(&sb, "HDR_MODE="); sb_u64(&sb, g_menu.cfg.mode);
        sb_str(&sb, " EV_STEP="); sb_u64(&sb, g_menu.cfg.ev_step);
        sb_str(&sb, " AEB_MAP_N="); sb_u64(&sb, g_aeb_map_count);
        sb_str(&sb, " RAW14="); sb_u64(&sb, g_menu.cfg.raw14_en);
        sb_str(&sb, " RAW14_HW="); sb_u64(&sb, g_state.raw14_status);
        sb_str(&sb, "\r\nCFG_FOUND="); sb_str(&sb, cfg_found ? "YES\r\n" : "NO (defaults)\r\n");
        sb_str(&sb, "SELFTEST=");  sb_str(&sb, (st_rc == S9_OK) ? "PASS" : "FAIL");
        sb_str(&sb, " rc=");       sb_i64(&sb, st_rc);
        sb_str(&sb, " peak_heap="); sb_u64(&sb, st_peak);
        sb_str(&sb, " out_bytes="); sb_u64(&sb, st_bytes);
        sb_str(&sb, " us=");       sb_u64(&sb, st_us);
        sb_str(&sb, "\r\n");
        sb_str(&sb, "P09_ANCHOR="); sb_hex64(&sb, p09_anchor, 16);
        sb_str(&sb, (p09_anchor == S9_FW0210_P09_ANCHOR_VALUE) ? " (MATCH)\r\n" : " (DIFF)\r\n");
        sb_str(&sb, "DRIVE_BYTE="); sb_hex64(&sb, drive_byte, 2); sb_str(&sb, "\r\n");
        sb_str(&sb, "CLIPNUM_RO="); sb_u64(&sb, clipnum_ro);
        sb_str(&sb, " DCF_NUM=");   sb_u64(&sb, g_state.dcf_base_num); sb_str(&sb, "\r\n");
        sb_str(&sb, "CNTFRQ_HZ=");  sb_u64(&sb, cntfrq); sb_str(&sb, "\r\n");
        sb_str(&sb, "RAM_WINDOW=0x11E5B6000..0x11E676000 heap_cap=");
        sb_u64(&sb, s9_freestanding_heap_capacity()); sb_str(&sb, "\r\n");
        sb_str(&sb, "STATUS="); sb_str(&sb, (st_rc == S9_OK) ? "OK\r\n" : "ERROR\r\n");
        g_fs_ops.write_file(NULL, "A:\\S9HDR.TXT", sb.dst, (uint32_t)sb.len);
        /* In MODE=CHECK, leave boot_done = 0 so resident 1 Hz auto-fusion never runs! */
        g_state.boot_done = g_cfg.mode_check ? 0u : 1u;
        g_state.fuse_busy = 0u;
        g_state.job_state = 2u;
        return;
    }

    (void)execute_three_frame_fuse(g_cfg.in_path[0], g_cfg.in_path[1], g_cfg.in_path[2],
                                   g_cfg.out_path, NULL, NULL, NULL, NULL, st_rc);
    g_state.boot_done = 1u;
    g_state.fuse_busy = 0u;
    g_state.job_state = 2u;
}
