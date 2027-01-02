#include "s9_crazy_lut.h"
#include "s9hdr/s9hdr.h"

#include <stddef.h>
#include <string.h>

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(offsetof(s9_fw0210_lut_obj_t, slot) == 0x00U, "lut_obj slot offset");
_Static_assert(offsetof(s9_fw0210_lut_obj_t, grid_size) == 0x01U, "lut_obj grid_size offset");
_Static_assert(offsetof(s9_fw0210_lut_obj_t, gen) == 0x02U, "lut_obj gen offset");
_Static_assert(offsetof(s9_fw0210_lut_obj_t, pool_handle) == 0x08U, "lut_obj pool_handle offset");
_Static_assert(offsetof(s9_fw0210_lut_obj_t, meta) == 0x10U, "lut_obj meta offset");
_Static_assert(offsetof(s9_fw0210_lut_obj_t, rgb) == 0x14U, "lut_obj rgb offset");
_Static_assert(sizeof(s9_fw0210_lut_obj_t) == 0x34A60U, "lut_obj exact FW0210 size");
_Static_assert((2U * S9_CRAZY_LUT_OBJ_STRIDE + S9_LUT_MAX_SLOTS * sizeof(s9_lut_entry_t)) <=
                   S9_FW0210_CRAZY_LUT_BYTES,
               "Crazy LUT permanent buffers must fit in 512 KiB");
#endif

s9_crazy_lut_mgr_t g_crazy_lut;

#ifdef S9_TARGET_VENUS_AARCH64
extern void s9_venus_entry_lut_gen_hook(void);
extern void s9_venus_entry_lut_load_hook(void);
extern void s9_venus_entry_lut_sync_hook(void);
extern void s9_venus_entry_lut_reload_hook(void);
extern void s9_aarch64_patch_insn_u32(void *addr, uint32_t insn);
extern void s9_aarch64_dcache_civac_range(const void *addr, size_t len);
#endif

static void crazy_mem_barrier(void) {
#if defined(__aarch64__)
    __asm__ volatile("dmb ish" ::: "memory");
#elif defined(__GNUC__) || defined(__clang__)
    __sync_synchronize();
#endif
}

static uint8_t next_gen(uint8_t cur) {
    uint8_t g = (uint8_t)(cur + 1U);
    return (g == 0U) ? 1U : g;
}

static void copy_str_trunc(char *dst, size_t cap, const char *src) {
    if (!dst || cap == 0U) return;
    if (!src) {
        dst[0] = '\0';
        return;
    }
    size_t n = 0U;
    while (src[n] != '\0' && n + 1U < cap) {
        dst[n] = src[n];
        ++n;
    }
    dst[n] = '\0';
}

static char to_lower_ascii(char c) {
    return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

static bool eq_nocase(const char *a, const char *b) {
    if (!a || !b) return false;
    while (*a && *b) {
        if (to_lower_ascii(*a) != to_lower_ascii(*b)) return false;
        ++a;
        ++b;
    }
    return (*a == '\0' && *b == '\0');
}

static uintptr_t align_up_uptr(uintptr_t v, size_t align) {
    uintptr_t m = (uintptr_t)(align - 1U);
    return (v + m) & ~m;
}

static void crazy_lut_restore_ram_name(s9_crazy_lut_mgr_t *mgr);

void s9_crazy_lut_reset_runtime(s9_crazy_lut_mgr_t *mgr) {
    if (!mgr) return;
    crazy_lut_restore_ram_name(mgr);
    mgr->initialized = 0U;
    for (uint32_t i = 0U; i < S9_CRAZY_LUT_CHANNELS; ++i) {
        mgr->ch[i].active = 0U;
    }
    crazy_mem_barrier();
    memset(mgr, 0, sizeof(*mgr));
    for (uint32_t i = 0U; i < S9_CRAZY_LUT_CHANNELS; ++i) {
        mgr->ch[i].catalog_idx = -1;
        mgr->ch[i].target_slot = (i == 0U) ? S9_CRAZY_LUT_SLOT_AUTO : 2U;
    }
}

int s9_crazy_lut_init(s9_crazy_lut_mgr_t *mgr, void *ram_block, size_t ram_bytes) {
    if (!mgr || !ram_block || ram_bytes < S9_FW0210_CRAZY_LUT_BYTES) {
        return S9_ERR_INVALID_ARG;
    }

    uintptr_t base = (uintptr_t)ram_block;
    uintptr_t end  = base + ram_bytes;
    uintptr_t p0   = align_up_uptr(base, 1024U);
    uintptr_t p1   = p0 + S9_CRAZY_LUT_OBJ_STRIDE;
    uintptr_t pcat = p1 + S9_CRAZY_LUT_OBJ_STRIDE;
    size_t cat_bytes = (size_t)S9_LUT_MAX_SLOTS * sizeof(s9_lut_entry_t);
    uintptr_t pfav = align_up_uptr(pcat + cat_bytes, 16U);
    size_t fav_bytes = (size_t)S9_CRAZY_LUT_MAX_FAVS * S9_CRAZY_LUT_REL_PATH_MAX;
    if (pfav + fav_bytes > end) {
        return S9_ERR_INVALID_ARG;
    }

    /* Preserve any already-configured target_slot / active_filename if re-initialized */
    uint8_t prev_slot[S9_CRAZY_LUT_CHANNELS];
    char prev_file[S9_CRAZY_LUT_CHANNELS][S9_LUT_PATH_MAX];
    bool had_prev = (mgr->initialized != 0U);
    if (had_prev) {
        for (uint32_t i = 0U; i < S9_CRAZY_LUT_CHANNELS; ++i) {
            prev_slot[i] = mgr->ch[i].target_slot;
            copy_str_trunc(prev_file[i], sizeof(prev_file[i]), mgr->ch[i].active_filename);
        }
    }

    uint8_t prev_hooks = mgr->hooks_installed;
    memset(mgr, 0, sizeof(*mgr));
    mgr->hooks_installed = prev_hooks;

    s9_lut_entry_t *cat_storage = (s9_lut_entry_t *)pcat;
    memset(cat_storage, 0, cat_bytes);
    s9_lut_catalog_init(&mgr->catalog, cat_storage, S9_LUT_MAX_SLOTS);

    mgr->fav_paths = (char (*)[S9_CRAZY_LUT_REL_PATH_MAX])pfav;
    memset(mgr->fav_paths, 0, fav_bytes);
    mgr->fav_count = 0U;

    for (uint32_t i = 0U; i < S9_CRAZY_LUT_CHANNELS; ++i) {
        s9_fw0210_lut_obj_t *obj = (s9_fw0210_lut_obj_t *)((i == 0U) ? p0 : p1);
        memset(obj, 0, sizeof(*obj));
        obj->slot      = S9_CRAZY_LUT_OBJ_IMMORTAL_SLOT;
        obj->grid_size = S9_CRAZY_LUT_NATIVE_GRID;
        obj->gen       = 1U;
        obj->meta      = S9_CRAZY_LUT_OBJ_USER_META;

        mgr->ch[i].obj         = obj;
        mgr->ch[i].active      = 0U;
        mgr->ch[i].gen         = 1U;
        mgr->ch[i].catalog_idx = -1;
        /* Channel 0 (LUT1) defaults to AUTO (tracks active camera slot); Channel 1 (LUT2) defaults to Slot 2 */
        mgr->ch[i].target_slot = had_prev ? prev_slot[i] : ((i == 0U) ? S9_CRAZY_LUT_SLOT_AUTO : 2U);
        if (had_prev) {
            copy_str_trunc(mgr->ch[i].active_filename, sizeof(mgr->ch[i].active_filename), prev_file[i]);
        }
    }

    mgr->initialized = 1U;
    return S9_OK;
}

/*
 * Read the camera's exact live 1-based hardware user slot (1..39) for Single REAL TIME LUT:
 *   ui_row = *(u8*)(0x116523000 + 0x1C59) -> table_id = *(u16*)(ui + 0x133B0 + ui_row * 0x30C)
 *   table_id in 2..40 -> 1-based user slot (table_id - 1) in 1..39 (verified from 0x11CB63F30).
 */
static uint8_t read_live_ui_hw_slot_ex(uint8_t *out_ps, uint8_t *out_en, uint8_t *out_ui_row) {
    if (out_ui_row) *out_ui_row = 0x29U;
#if defined(S9_TARGET_VENUS_AARCH64)
    uint64_t p09 = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    if (p09 == S9_FW0210_P09_ANCHOR_VALUE) {
        uint64_t ui = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_UI_STATE_PTR_ADDR;
        if (s9_venus_addr_is_safe_ram(ui, 0x20000U)) {
            uint8_t ps     = *(volatile const uint8_t *)(uintptr_t)(ui + S9_FW0210_UI_PS_ID_OFF);
            uint8_t en     = *(volatile const uint8_t *)(uintptr_t)(ui + S9_FW0210_UI_LUT_EN_OFF);
            uint8_t ui_row = *(volatile const uint8_t *)(uintptr_t)(ui + S9_FW0210_UI_LUT_SLOT_OFF);
            if (out_ps) *out_ps = ps;
            if (out_en) *out_en = en;
            if (out_ui_row) *out_ui_row = ui_row;
            if (ui_row < 0x29U) {
                uint64_t row_va = ui + S9_FW0210_UI_LUT_TBL_OFF +
                                  (uint64_t)ui_row * S9_FW0210_UI_LUT_ROW_STRIDE;
                uint16_t tid = *(volatile const uint16_t *)(uintptr_t)row_va;
                if (tid >= 2U && tid <= 40U) {
                    return (uint8_t)(tid - 1U);
                }
            }
        }
    }
#else
    (void)out_ps;
    (void)out_en;
#endif
    return 0U;
}

static uint8_t read_live_ui_hw_slot_for_ch(uint8_t ch, uint8_t *out_ps, uint8_t *out_en) {
    if (ch != 0U) return 0U;
    return read_live_ui_hw_slot_ex(out_ps, out_en, NULL);
}

static uint16_t *get_live_ui_name_ptr(uint8_t ui_row) {
#if defined(S9_TARGET_VENUS_AARCH64)
    if (ui_row >= 0x29U) return NULL;
    uint64_t p09 = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    if (p09 != S9_FW0210_P09_ANCHOR_VALUE) return NULL;
    uint64_t ui = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_UI_STATE_PTR_ADDR;
    if (!s9_venus_addr_is_safe_ram(ui, 0x20000U)) return NULL;
    return (uint16_t *)(uintptr_t)(ui + S9_FW0210_UI_LUT_NAME_OFF +
                                   (uint64_t)ui_row * S9_FW0210_UI_LUT_ROW_STRIDE);
#else
    (void)ui_row;
    return NULL;
#endif
}

#ifdef S9_TARGET_VENUS_AARCH64
static void encode_display_name_utf16(const char *title, const char *filename,
                                      uint16_t out[257]) {
    memset(out, 0, 257U * sizeof(uint16_t));
    const char *src = (title && title[0] != '\0') ? title : filename;
    if (!src) return;
    /* Strip .cube/.cub/.vlt extension when falling back to filename */
    size_t len = strlen(src);
    if (src == filename) {
        for (size_t i = len; i > 0U; --i) {
            if (src[i - 1U] == '.') {
                len = i - 1U;
                break;
            }
        }
    }
    size_t pos = 0U;
    size_t out_n = 0U;
    while (pos < len && out_n < 255U) {
        uint8_t b0 = (uint8_t)src[pos];
        if (b0 < 0x80U) {
            out[out_n++] = (uint16_t)b0;
            pos += 1U;
        } else if ((b0 & 0xE0U) == 0xC0U && pos + 1U < len) {
            uint16_t cp = (uint16_t)(((uint16_t)(b0 & 0x1FU) << 6) |
                                     ((uint16_t)src[pos + 1U] & 0x3FU));
            out[out_n++] = cp;
            pos += 2U;
        } else if ((b0 & 0xF0U) == 0xE0U && pos + 2U < len) {
            uint16_t cp = (uint16_t)(((uint16_t)(b0 & 0x0FU) << 12) |
                                     (((uint16_t)src[pos + 1U] & 0x3FU) << 6) |
                                     ((uint16_t)src[pos + 2U] & 0x3FU));
            out[out_n++] = cp;
            pos += 3U;
        } else {
            pos += 1U;
        }
    }
    out[out_n] = 0U;
}
#endif

static void write_live_osd_name_caches(const uint16_t name_utf16[257]) {
#if defined(S9_TARGET_VENUS_AARCH64)
    if (!name_utf16) return;
    uint64_t p09 = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    if (p09 != S9_FW0210_P09_ANCHOR_VALUE) return;
    uint64_t ui = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_UI_STATE_PTR_ADDR;
    if (!s9_venus_addr_is_safe_ram(ui, 0x20000U)) return;

    /* 1) Short OSD name buffer (0x116524C40, 0x18 B, up to 11 UTF-16LE chars + NUL) */
    uint8_t *short_p = (uint8_t *)(uintptr_t)(ui + S9_FW0210_UI_OSD_LUT_SHORT_OFF);
    memset(short_p, 0, 0x18U);
    memcpy(short_p, name_utf16, 0x16U);
    s9_aarch64_dcache_civac_range(short_p, 0x18U);

    /* 2) Full OSD name buffer (0x1165247CA, 0x200 B UTF-16LE) */
    uint8_t *full_p = (uint8_t *)(uintptr_t)(ui + S9_FW0210_UI_OSD_LUT_FULL_OFF);
    memcpy(full_p, name_utf16, 0x200U);
    s9_aarch64_dcache_civac_range(full_p, 0x200U);
#else
    (void)name_utf16;
#endif
}

#if defined(S9_TARGET_VENUS_AARCH64)
static const uint16_t *get_stock_backup_name_ptr(uint8_t ui_row) {
    if (ui_row >= 0x29U) return NULL;
    uint64_t p09 = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    if (p09 != S9_FW0210_P09_ANCHOR_VALUE) return NULL;
    uint64_t addr = S9_FW0210_LUT_BACKUP_ADDR + S9_FW0210_LUT_BACKUP_NAME_OFF +
                    (uint64_t)ui_row * S9_FW0210_UI_LUT_ROW_STRIDE;
    if (!s9_venus_addr_is_safe_ram(addr, 257U * sizeof(uint16_t))) return NULL;
    return (const uint16_t *)(uintptr_t)addr;
}
#endif

static void crazy_lut_restore_ram_name_ex(s9_crazy_lut_mgr_t *mgr, bool force_from_backup) {
    if (!mgr) return;
    if (!force_from_backup && mgr->name_override_active == 0U) return;
    uint8_t ui_row = mgr->name_override_ui_row;
#if defined(S9_TARGET_VENUS_AARCH64)
    if (mgr->name_override_active == 0U || ui_row >= 0x29U) {
        /* Explicit unload: even after a battery-free warm upgrade where .bss was wiped, restore active UI row from 0x1107AD380! */
        uint8_t live_row = 0x29U;
        (void)read_live_ui_hw_slot_ex(NULL, NULL, &live_row);
        if (live_row < 0x29U) {
            ui_row = live_row;
        } else {
            return;
        }
    }
    const uint16_t *clean_src = get_stock_backup_name_ptr(ui_row);
    const uint16_t *restore_src = clean_src ? clean_src
                                            : ((mgr->name_override_active != 0U) ? mgr->saved_name_utf16 : NULL);
    if (!restore_src) return;
    /* Keep name_override_active == 1 until dst is fully restored (zero race window for 0x11C8C4950!) */
    uint16_t *dst = get_live_ui_name_ptr(ui_row);
    if (dst) {
        memcpy(dst, restore_src, sizeof(mgr->saved_name_utf16));
        s9_aarch64_dcache_civac_range(dst, sizeof(mgr->saved_name_utf16));
    }
    write_live_osd_name_caches(restore_src);
    crazy_mem_barrier();
    mgr->name_override_active = 0U;
    mgr->name_override_ui_row = 0x29U;
#else
    if (mgr->name_override_active == 0U) return;
    uint16_t *dst = get_live_ui_name_ptr(ui_row);
    if (dst) {
        memcpy(dst, mgr->saved_name_utf16, sizeof(mgr->saved_name_utf16));
    }
    write_live_osd_name_caches(mgr->saved_name_utf16);
    crazy_mem_barrier();
    mgr->name_override_active = 0U;
    mgr->name_override_ui_row = 0x29U;
#endif
}

static void crazy_lut_restore_ram_name(s9_crazy_lut_mgr_t *mgr) {
    crazy_lut_restore_ram_name_ex(mgr, false);
}

#ifdef S9_TARGET_VENUS_AARCH64
static void crazy_lut_apply_ram_name(s9_crazy_lut_mgr_t *mgr, uint8_t ui_row,
                                     const char *title, const char *filename) {
    /* Only override RAM display name when 0x11C8C4950 backup-sync guard hook (bit2) is installed! */
    if (!mgr || (mgr->hooks_installed & 0x04U) == 0U || ui_row >= 0x29U) return;
    uint16_t *dst = get_live_ui_name_ptr(ui_row);
    if (!dst) return;

    if (mgr->name_override_active != 0U && mgr->name_override_ui_row != ui_row) {
        crazy_lut_restore_ram_name(mgr);
    }
    /* Encode into local buffer first; NEVER drop name_override_active while dst holds an override! */
    uint16_t tmp_utf16[257];
    encode_display_name_utf16(title, filename, tmp_utf16);
    if (mgr->name_override_active == 0U) {
        /* Arm Hook 3 guard BEFORE writing a single byte to dst (0% race window for 0x11C8C4950!) */
        const uint16_t *clean_src = get_stock_backup_name_ptr(ui_row);
        memcpy(mgr->saved_name_utf16, clean_src ? clean_src : dst, sizeof(mgr->saved_name_utf16));
        mgr->name_override_ui_row = ui_row;
        memcpy(mgr->override_name_utf16, tmp_utf16, sizeof(mgr->override_name_utf16));
        crazy_mem_barrier();
        mgr->name_override_active = 1U;
        crazy_mem_barrier();
    } else {
        /* Already armed on this ui_row: keep name_override_active == 1 continuously during update! */
        memcpy(mgr->override_name_utf16, tmp_utf16, sizeof(mgr->override_name_utf16));
        crazy_mem_barrier();
    }
    memcpy(dst, mgr->override_name_utf16, sizeof(mgr->override_name_utf16));
    s9_aarch64_dcache_civac_range(dst, sizeof(mgr->override_name_utf16));
    write_live_osd_name_caches(mgr->override_name_utf16);
}
#endif

static uint16_t *get_src_table_name_ptr(void *src, uint8_t ui_row) {
    if (!src || ui_row >= 0x29U) return NULL;
    return (uint16_t *)((uint8_t *)src + S9_FW0210_LUT_BACKUP_NAME_OFF +
                        (size_t)ui_row * (size_t)S9_FW0210_UI_LUT_ROW_STRIDE);
}

void s9_crazy_lut_sync_pre_c(void *src) {
    if (g_crazy_lut.name_override_active == 0U || g_crazy_lut.name_override_ui_row >= 0x29U) return;
    uint8_t row = g_crazy_lut.name_override_ui_row;
    uint16_t *dst = get_live_ui_name_ptr(row);
    if (dst) {
        memcpy(dst, g_crazy_lut.saved_name_utf16, sizeof(g_crazy_lut.saved_name_utf16));
#ifdef S9_TARGET_VENUS_AARCH64
        s9_aarch64_dcache_civac_range(dst, sizeof(g_crazy_lut.saved_name_utf16));
#endif
    }
    /* Also sanitize caller's src buffer in case firmware passed a stack/temp copy of 0x1165363A8! */
    uint16_t *src_name = get_src_table_name_ptr(src, row);
    if (src_name && src_name != dst) {
        memcpy(src_name, g_crazy_lut.saved_name_utf16, sizeof(g_crazy_lut.saved_name_utf16));
#ifdef S9_TARGET_VENUS_AARCH64
        s9_aarch64_dcache_civac_range(src_name, sizeof(g_crazy_lut.saved_name_utf16));
#endif
    }
}

void s9_crazy_lut_sync_post_c(void *src) {
    (void)src;
    if (g_crazy_lut.name_override_active == 0U || g_crazy_lut.name_override_ui_row >= 0x29U) return;
    uint8_t row = g_crazy_lut.name_override_ui_row;
#ifdef S9_TARGET_VENUS_AARCH64
    /* Defense-in-depth: guarantee 0x1107AD380 persistent backup NEVER holds our override name! */
    uint16_t *bkp = (uint16_t *)(uintptr_t)get_stock_backup_name_ptr(row);
    if (bkp) {
        memcpy(bkp, g_crazy_lut.saved_name_utf16, sizeof(g_crazy_lut.saved_name_utf16));
        s9_aarch64_dcache_civac_range(bkp, sizeof(g_crazy_lut.saved_name_utf16));
    }
#endif
    uint16_t *dst = get_live_ui_name_ptr(row);
    if (dst) {
        memcpy(dst, g_crazy_lut.override_name_utf16, sizeof(g_crazy_lut.override_name_utf16));
#ifdef S9_TARGET_VENUS_AARCH64
        s9_aarch64_dcache_civac_range(dst, sizeof(g_crazy_lut.override_name_utf16));
#endif
    }
}

void s9_crazy_lut_reload_post_c(void) {
    if (g_crazy_lut.name_override_active == 0U) return;
    uint16_t *dst = get_live_ui_name_ptr(g_crazy_lut.name_override_ui_row);
    if (dst) {
        memcpy(dst, g_crazy_lut.override_name_utf16, sizeof(g_crazy_lut.override_name_utf16));
#ifdef S9_TARGET_VENUS_AARCH64
        s9_aarch64_dcache_civac_range(dst, sizeof(g_crazy_lut.override_name_utf16));
#endif
    }
    write_live_osd_name_caches(g_crazy_lut.override_name_utf16);
}

uint8_t s9_crazy_lut_effective_slot(const s9_crazy_lut_mgr_t *mgr, uint8_t ch) {
    if (!mgr || ch >= S9_CRAZY_LUT_CHANNELS) return 1U;
    uint8_t tgt = mgr->ch[ch].target_slot;
    if (tgt >= S9_CRAZY_LUT_MIN_USER_SLOT && tgt <= S9_CRAZY_LUT_MAX_USER_SLOT) {
        return tgt;
    }
    /* AUTO mode: prefer pinned slot for this channel (keeps other 38 built-in NAND LUTs intact!) */
    uint8_t bound = mgr->ch[ch].auto_bound_slot;
    if (bound >= S9_CRAZY_LUT_MIN_USER_SLOT && bound <= S9_CRAZY_LUT_MAX_USER_SLOT) {
        return bound;
    }
    uint8_t live = read_live_ui_hw_slot_for_ch(ch, NULL, NULL);
    if (live >= S9_CRAZY_LUT_MIN_USER_SLOT && live <= S9_CRAZY_LUT_MAX_USER_SLOT) {
        return live;
    }
    uint8_t seen = mgr->last_queried_slot;
    if (seen >= S9_CRAZY_LUT_MIN_USER_SLOT && seen <= S9_CRAZY_LUT_MAX_USER_SLOT) {
        if (ch == 1U && mgr->ch[0].active != 0U) {
            uint8_t s0 = s9_crazy_lut_effective_slot(mgr, 0U);
            if (seen == s0) {
                return (seen < S9_CRAZY_LUT_MAX_USER_SLOT) ? (uint8_t)(seen + 1U) : 1U;
            }
        }
        return seen;
    }
    return (ch == 0U) ? 1U : 2U;
}

void s9_crazy_lut_set_target_slot(s9_crazy_lut_mgr_t *mgr, uint8_t ch, uint8_t slot) {
    if (!mgr || ch >= S9_CRAZY_LUT_CHANNELS) return;
    if (slot > S9_CRAZY_LUT_MAX_USER_SLOT) slot = S9_CRAZY_LUT_SLOT_AUTO;
    mgr->ch[ch].target_slot = slot;
    if (mgr->ch[ch].active != 0U) {
        uint8_t g = next_gen(mgr->ch[ch].gen);
        mgr->ch[ch].gen = g;
        if (mgr->ch[ch].obj) {
            mgr->ch[ch].obj->gen = g;
        }
    }
}

int s9_crazy_lut_pack_obj(s9_fw0210_lut_obj_t *obj, const float *src_rgb, uint32_t src_n, uint8_t gen) {
    if (!obj || !src_rgb || src_n < 2U) return S9_ERR_INVALID_ARG;
    obj->slot        = S9_CRAZY_LUT_OBJ_IMMORTAL_SLOT;
    obj->grid_size   = S9_CRAZY_LUT_NATIVE_GRID;
    obj->gen         = (gen == 0U) ? 1U : gen;
    memset(obj->pad0, 0, sizeof(obj->pad0));
    obj->pool_handle = 0ULL;
    obj->meta        = S9_CRAZY_LUT_OBJ_USER_META;
    memset(obj->tail_pad, 0, sizeof(obj->tail_pad));
    return s9_lut_resample_to_u16(src_rgb, src_n, S9_CRAZY_LUT_NATIVE_GRID, 65535U, obj->rgb);
}

int s9_crazy_lut_load_from_memory(s9_crazy_lut_mgr_t *mgr,
                                  uint8_t ch,
                                  const uint8_t *file_bytes,
                                  size_t file_len,
                                  const char *filename,
                                  int32_t catalog_idx,
                                  void *scratch,
                                  size_t scratch_bytes) {
    if (!mgr || mgr->initialized == 0U || ch >= S9_CRAZY_LUT_CHANNELS ||
        !mgr->ch[ch].obj || !file_bytes || file_len == 0U || !scratch) {
        return S9_ERR_INVALID_ARG;
    }

    /*
     * Scratch layout:
     *   [0 .. 0x34C00)       : temporary resampled u16[33^3 * 3] (215,622 B)
     *   [0x34C00 .. end)     : float rgb_storage[max_grid^3 * 3]
     * Parsing & resampling happen entirely in scratch BEFORE touching the live
     * immortal lut_obj_t, minimizing the atomic swap window to < 0.5 ms!
     */
    const size_t u16_stage_bytes = S9_CRAZY_LUT_OBJ_STRIDE;
    if (scratch_bytes <= u16_stage_bytes + (17U * 17U * 17U * 3U * sizeof(float)) + 64U) {
        return S9_ERR_OOM;
    }

    uint8_t *sc = (uint8_t *)scratch;
    uint16_t *tmp_u16 = (uint16_t *)sc;
    uintptr_t flt_addr = align_up_uptr((uintptr_t)(sc + u16_stage_bytes), 16U);
    size_t flt_avail_bytes = ((uintptr_t)(sc + scratch_bytes) > flt_addr)
                                 ? (size_t)((uintptr_t)(sc + scratch_bytes) - flt_addr)
                                 : 0U;
    size_t flt_cap = flt_avail_bytes / sizeof(float);

    s9_lut_meta_t meta;
    memset(&meta, 0, sizeof(meta));
    int rc = s9_lut_parse_mem(file_bytes, file_len, &meta, (float *)flt_addr, flt_cap);
    if (rc != S9_OK) {
        mgr->last_load_err = (uint8_t)((rc < 0) ? -rc : rc);
        return rc;
    }

    rc = s9_lut_resample_to_u16((const float *)flt_addr, meta.lut_size,
                                S9_CRAZY_LUT_NATIVE_GRID, 65535U, tmp_u16);
    if (rc != S9_OK) {
        mgr->last_load_err = (uint8_t)((rc < 0) ? -rc : rc);
        return rc;
    }

    /* Atomic swap into immortal RAM lut_obj_t */
    s9_crazy_lut_channel_t *c = &mgr->ch[ch];
    uint8_t g = next_gen(c->gen);

    c->active = 0U;
    crazy_mem_barrier();

    s9_fw0210_lut_obj_t *obj = c->obj;
    obj->slot        = S9_CRAZY_LUT_OBJ_IMMORTAL_SLOT;
    obj->grid_size   = S9_CRAZY_LUT_NATIVE_GRID;
    obj->gen         = g;
    memset(obj->pad0, 0, sizeof(obj->pad0));
    obj->pool_handle = 0ULL;
    obj->meta        = S9_CRAZY_LUT_OBJ_USER_META;
    memcpy(obj->rgb, tmp_u16, (size_t)S9_CRAZY_LUT_RGB_COUNT * sizeof(uint16_t));
    memset(obj->tail_pad, 0, sizeof(obj->tail_pad));

#ifdef S9_TARGET_VENUS_AARCH64
    s9_aarch64_dcache_civac_range(obj, sizeof(*obj));
#endif

    c->gen         = g;
    c->src_grid    = meta.lut_size;
    c->catalog_idx = catalog_idx;
    copy_str_trunc(c->active_rel_path, sizeof(c->active_rel_path), filename ? filename : "");
    {
        /* Keep leaf filename in active_filename for compact display & fallback title */
        const char *leaf = filename ? filename : "";
        for (const char *p = leaf; *p != '\0'; ++p) {
            if (*p == '\\' || *p == '/') leaf = p + 1;
        }
        copy_str_trunc(c->active_filename, sizeof(c->active_filename), leaf);
        if (meta.title[0] != '\0') {
            copy_str_trunc(c->active_title, sizeof(c->active_title), meta.title);
            if (catalog_idx >= 0 && (uint32_t)catalog_idx < mgr->catalog.count &&
                mgr->catalog.entries != NULL) {
                copy_str_trunc(mgr->catalog.entries[catalog_idx].title,
                               sizeof(mgr->catalog.entries[catalog_idx].title), meta.title);
            }
        } else if (leaf[0] != '\0') {
            copy_str_trunc(c->active_title, sizeof(c->active_title), leaf);
        } else {
            c->active_title[0] = '\0';
        }
    }

    crazy_mem_barrier();
    c->active = 1U;
    crazy_mem_barrier();

    mgr->last_load_err = 0U;
    return S9_OK;
}

void s9_crazy_lut_unload(s9_crazy_lut_mgr_t *mgr, uint8_t ch) {
    if (!mgr || ch >= S9_CRAZY_LUT_CHANNELS) return;
    if (ch == 0U) {
        crazy_lut_restore_ram_name_ex(mgr, true);
    }
    s9_crazy_lut_channel_t *c = &mgr->ch[ch];
    c->active = 0U;
    crazy_mem_barrier();
    c->gen = next_gen(c->gen);
    c->auto_bound_slot = 0U;
    c->src_grid = 0U;
    c->catalog_idx = -1;
    c->active_filename[0] = '\0';
    c->active_rel_path[0] = '\0';
    c->active_title[0] = '\0';
}

void s9_crazy_lut_build_entry_rel_path(const s9_crazy_lut_mgr_t *mgr,
                                       const s9_lut_entry_t *ent,
                                       char *out,
                                       size_t out_cap) {
    if (!out || out_cap == 0U) return;
    out[0] = '\0';
    if (!mgr || !ent) return;
    size_t p = 0U;
    if (mgr->cur_dir[0] != '\0') {
        const char *d = mgr->cur_dir;
        while (*d && p + 1U < out_cap) out[p++] = *d++;
        if (p + 1U < out_cap) out[p++] = '\\';
    }
    const char *f = ent->rel_path;
    while (*f && p + 1U < out_cap) out[p++] = *f++;
    out[p] = '\0';
}

bool s9_crazy_lut_entry_is_active(const s9_crazy_lut_mgr_t *mgr,
                                  uint8_t ch,
                                  const s9_lut_entry_t *ent) {
    if (!mgr || ch >= S9_CRAZY_LUT_CHANNELS || !ent) return false;
    if ((ent->flags & S9_LUT_FLAG_DIR) != 0U) return false;
    const s9_crazy_lut_channel_t *c = &mgr->ch[ch];
    if (c->active == 0U || c->active_rel_path[0] == '\0') return false;
    char full_rel[S9_CRAZY_LUT_REL_PATH_MAX];
    s9_crazy_lut_build_entry_rel_path(mgr, ent, full_rel, sizeof(full_rel));
    return eq_nocase(c->active_rel_path, full_rel);
}

bool s9_crazy_lut_enter_dir(s9_crazy_lut_mgr_t *mgr,
                            const char *dir_name,
                            uint16_t cur_cursor,
                            uint16_t cur_scroll,
                            s9_venus_fs_ops_t *fs,
                            void *scratch,
                            size_t scratch_bytes) {
    if (!mgr || mgr->initialized == 0U || !dir_name || dir_name[0] == '\0') return false;
    if (mgr->dir_depth >= S9_CRAZY_LUT_MAX_DIR_DEPTH) return false;
    /* Reject path traversal, separators, drive colons, dotfiles, or control bytes */
    if (dir_name[0] == '.') return false;
    for (size_t k = 0U; dir_name[k] != '\0'; ++k) {
        unsigned char c = (unsigned char)dir_name[k];
        if (c < 0x20U || c == 0x7FU || c == ':' || c == '\\' || c == '/' ||
            (c == '.' && dir_name[k + 1U] == '.')) {
            return false;
        }
    }

    size_t cur_len = strlen(mgr->cur_dir);
    size_t add_len = strlen(dir_name);
    if (cur_len + (cur_len > 0U ? 1U : 0U) + add_len + 1U >= sizeof(mgr->cur_dir)) {
        return false;
    }

    mgr->dir_saved_cursor[mgr->dir_depth] = cur_cursor;
    mgr->dir_saved_scroll[mgr->dir_depth] = cur_scroll;
    if (cur_len > 0U) {
        mgr->cur_dir[cur_len++] = '\\';
    }
    memcpy(mgr->cur_dir + cur_len, dir_name, add_len + 1U);
    mgr->dir_depth += 1U;

    if (fs && scratch && scratch_bytes > 0U) {
        (void)s9_crazy_lut_scan_sd(mgr, fs, scratch, scratch_bytes);
    }
    return true;
}

bool s9_crazy_lut_leave_dir(s9_crazy_lut_mgr_t *mgr,
                            uint16_t *out_cursor,
                            uint16_t *out_scroll,
                            s9_venus_fs_ops_t *fs,
                            void *scratch,
                            size_t scratch_bytes) {
    if (!mgr || mgr->initialized == 0U || mgr->dir_depth == 0U) return false;
    mgr->dir_depth -= 1U;

    /* Strip trailing "\subdir" segment from cur_dir */
    size_t len = strlen(mgr->cur_dir);
    size_t cut = 0U;
    for (size_t i = len; i > 0U; --i) {
        if (mgr->cur_dir[i - 1U] == '\\') {
            cut = i - 1U;
            break;
        }
    }
    mgr->cur_dir[cut] = '\0';

    if (out_cursor) *out_cursor = mgr->dir_saved_cursor[mgr->dir_depth];
    if (out_scroll) *out_scroll = mgr->dir_saved_scroll[mgr->dir_depth];

    if (fs && scratch && scratch_bytes > 0U) {
        (void)s9_crazy_lut_scan_sd(mgr, fs, scratch, scratch_bytes);
    }
    return true;
}

static bool fav_path_is_valid(const char *p) {
    if (!p || p[0] == '\0' || p[0] == '.') return false;
    size_t len = 0U;
    for (; p[len] != '\0'; ++len) {
        unsigned char c = (unsigned char)p[len];
        if (c < 0x20U || c == 0x7FU || c == ':') return false;
        if (c == '.' && p[len + 1U] == '.') return false;
        if ((c == '\\' || c == '/') && p[len + 1U] == '.') return false;
    }
    return (len >= 5U && len < S9_CRAZY_LUT_REL_PATH_MAX && s9_lut_is_supported_ext(p));
}

bool s9_crazy_lut_is_fav(const s9_crazy_lut_mgr_t *mgr, const char *rel_path) {
    if (!mgr || !mgr->fav_paths || !rel_path || rel_path[0] == '\0') return false;
    for (uint16_t i = 0U; i < mgr->fav_count; ++i) {
        if (eq_nocase(mgr->fav_paths[i], rel_path)) return true;
    }
    return false;
}

bool s9_crazy_lut_entry_is_fav(const s9_crazy_lut_mgr_t *mgr, const s9_lut_entry_t *ent) {
    if (!mgr || !ent || (ent->flags & S9_LUT_FLAG_DIR) != 0U) return false;
    char full_rel[S9_CRAZY_LUT_REL_PATH_MAX];
    s9_crazy_lut_build_entry_rel_path(mgr, ent, full_rel, sizeof(full_rel));
    return s9_crazy_lut_is_fav(mgr, full_rel);
}

int s9_crazy_lut_fav_toggle(s9_crazy_lut_mgr_t *mgr, const char *rel_path) {
    if (!mgr || !mgr->fav_paths || !rel_path) return 0;
    char norm[S9_CRAZY_LUT_REL_PATH_MAX];
    size_t n = 0U;
    while (*rel_path == '\\' || *rel_path == '/') rel_path++;
    while (rel_path[n] != '\0' && n + 1U < sizeof(norm)) {
        norm[n] = (rel_path[n] == '/') ? '\\' : rel_path[n];
        n++;
    }
    norm[n] = '\0';
    if (!fav_path_is_valid(norm)) return 0;

    for (uint16_t i = 0U; i < mgr->fav_count; ++i) {
        if (eq_nocase(mgr->fav_paths[i], norm)) {
            /* Remove in-place preserving order */
            for (uint16_t j = i; (uint32_t)j + 1U < (uint32_t)mgr->fav_count; ++j) {
                memcpy(mgr->fav_paths[j], mgr->fav_paths[j + 1U], S9_CRAZY_LUT_REL_PATH_MAX);
            }
            mgr->fav_count -= 1U;
            mgr->fav_paths[mgr->fav_count][0] = '\0';
            return -1;
        }
    }
    if (mgr->fav_count >= S9_CRAZY_LUT_MAX_FAVS) return 0;
    copy_str_trunc(mgr->fav_paths[mgr->fav_count], S9_CRAZY_LUT_REL_PATH_MAX, norm);
    mgr->fav_count += 1U;
    return +1;
}

uint16_t s9_crazy_lut_fav_parse(s9_crazy_lut_mgr_t *mgr, const char *text, size_t len) {
    if (!mgr || !mgr->fav_paths) return 0U;
    mgr->fav_count = 0U;
    if (!text || len == 0U) return 0U;

    size_t pos = 0U;
    if (len >= 3U && (uint8_t)text[0] == 0xEFU && (uint8_t)text[1] == 0xBBU && (uint8_t)text[2] == 0xBFU) {
        pos = 3U;
    }
    while (pos < len && mgr->fav_count < S9_CRAZY_LUT_MAX_FAVS) {
        size_t s = pos;
        while (pos < len && text[pos] != '\n') pos++;
        size_t e = pos;
        if (pos < len && text[pos] == '\n') pos++;
        while (s < e && (text[s] == ' ' || text[s] == '\t' || text[s] == '\r')) s++;
        while (e > s && (text[e - 1U] == ' ' || text[e - 1U] == '\t' || text[e - 1U] == '\r')) e--;
        if (s >= e || text[s] == '#') continue;

        char line[S9_CRAZY_LUT_REL_PATH_MAX];
        size_t n = 0U;
        while (s < e && n + 1U < sizeof(line)) {
            char c = text[s++];
            line[n++] = (c == '/') ? '\\' : c;
        }
        line[n] = '\0';
        if (fav_path_is_valid(line) && !s9_crazy_lut_is_fav(mgr, line)) {
            copy_str_trunc(mgr->fav_paths[mgr->fav_count], S9_CRAZY_LUT_REL_PATH_MAX, line);
            mgr->fav_count += 1U;
        }
    }
    return mgr->fav_count;
}

size_t s9_crazy_lut_fav_format(const s9_crazy_lut_mgr_t *mgr, char *out, size_t out_cap) {
    if (!out || out_cap == 0U) return 0U;
    size_t p = 0U;
    out[0] = '\0';
    if (!mgr || !mgr->fav_paths) return 0U;
    for (uint16_t i = 0U; i < mgr->fav_count; ++i) {
        const char *s = mgr->fav_paths[i];
        size_t slen = strlen(s);
        if (slen == 0U || p + slen + 3U > out_cap) break;
        memcpy(out + p, s, slen);
        p += slen;
        out[p++] = '\r';
        out[p++] = '\n';
    }
    out[p] = '\0';
    return p;
}

int32_t s9_crazy_lut_find_by_filename(const s9_crazy_lut_mgr_t *mgr, const char *filename) {
    if (!mgr || mgr->initialized == 0U || !filename || filename[0] == '\0') return -1;
    for (uint32_t i = 0U; i < mgr->catalog.count; ++i) {
        const s9_lut_entry_t *ent = &mgr->catalog.entries[i];
        if ((ent->flags & S9_LUT_FLAG_DIR) != 0U) continue;
        if (eq_nocase(ent->rel_path, filename)) {
            return (int32_t)i;
        }
        char full_rel[S9_CRAZY_LUT_REL_PATH_MAX];
        s9_crazy_lut_build_entry_rel_path(mgr, ent, full_rel, sizeof(full_rel));
        if (eq_nocase(full_rel, filename)) {
            return (int32_t)i;
        }
    }
    return -1;
}

static int find_channel_for_slot(s9_crazy_lut_mgr_t *mgr, uint8_t s, bool require_obj) {
    /* Pass 1: explicit target_slot (1..39) always takes precedence over AUTO */
    for (uint8_t i = 0U; i < S9_CRAZY_LUT_CHANNELS; ++i) {
        if (mgr->ch[i].active != 0U && mgr->ch[i].target_slot == s &&
            (!require_obj || mgr->ch[i].obj != NULL)) {
            return (int)i;
        }
    }
    /* Pass 2: pinned AUTO slot (auto_bound_slot == s) — leaves all other 38 built-in NAND LUTs untouched! */
    for (uint8_t i = 0U; i < S9_CRAZY_LUT_CHANNELS; ++i) {
        if (mgr->ch[i].active != 0U && mgr->ch[i].target_slot == 0U &&
            mgr->ch[i].auto_bound_slot == s &&
            (!require_obj || mgr->ch[i].obj != NULL)) {
            return (int)i;
        }
    }
    /* Track last queried slot only for unpinned fallback */
    mgr->last_queried_slot = s;
    /* Pass 3: unpinned AUTO channel (auto_bound_slot == 0, e.g., loaded before entering REAL TIME LUT) */
    for (uint8_t i = 0U; i < S9_CRAZY_LUT_CHANNELS; ++i) {
        if (mgr->ch[i].active != 0U && mgr->ch[i].target_slot == 0U &&
            mgr->ch[i].auto_bound_slot == 0U &&
            (!require_obj || mgr->ch[i].obj != NULL)) {
            return (int)i;
        }
    }
    return -1;
}

uint32_t s9_crazy_lut_dispatch_gen(s9_crazy_lut_mgr_t *mgr, uint32_t slot) {
    if (!mgr || mgr->initialized == 0U) return 0U;
    mgr->gen_hook_hits += 1U;
    /* Verified from 0x11CB63F30: user LUT slots are 1-based 1..39 (table_id 2..40 minus 1). */
    uint8_t s = (uint8_t)(slot & 0xFFU);
    if (s < S9_CRAZY_LUT_MIN_USER_SLOT || s > S9_CRAZY_LUT_MAX_USER_SLOT) {
        return 0U;
    }

    int idx = find_channel_for_slot(mgr, s, false);
    if (idx >= 0) {
        mgr->gen_overrides += 1U;
        return (uint32_t)mgr->ch[idx].gen;
    }
    return 0U;
}

void *s9_crazy_lut_dispatch_load(s9_crazy_lut_mgr_t *mgr, uint32_t lut_type, uint32_t slot) {
    if (!mgr || mgr->initialized == 0U) return NULL;
    mgr->load_hook_hits += 1U;
    /* Only intercept user 3D LUTs (lut_type == 0, 1-based slot 1..39; Sample LUTs use lut_type == 2) */
    if (lut_type != 0U) return NULL;
    uint8_t s = (uint8_t)(slot & 0xFFU);
    if (s < S9_CRAZY_LUT_MIN_USER_SLOT || s > S9_CRAZY_LUT_MAX_USER_SLOT) {
        return NULL;
    }

    int idx = find_channel_for_slot(mgr, s, true);
    if (idx >= 0) {
        mgr->load_overrides += 1U;
        return (void *)mgr->ch[idx].obj;
    }
    return NULL;
}

uint32_t s9_crazy_lut_gen_hook_c(uint32_t slot) {
    return s9_crazy_lut_dispatch_gen(&g_crazy_lut, slot);
}

void *s9_crazy_lut_load_hook_c(uint32_t lut_type, uint32_t slot) {
    return s9_crazy_lut_dispatch_load(&g_crazy_lut, lut_type, slot);
}

static bool utf8_append_bmp(char *dst, size_t cap, size_t *pos, uint16_t cp) {
    size_t n = *pos;
    if (cp < 0x80U) {
        if (n + 1U >= cap) return false;
        dst[n++] = (char)cp;
    } else if (cp < 0x800U) {
        if (n + 2U >= cap) return false;
        dst[n++] = (char)(0xC0U | (cp >> 6));
        dst[n++] = (char)(0x80U | (cp & 0x3FU));
    } else {
        if (n + 3U >= cap) return false;
        dst[n++] = (char)(0xE0U | (cp >> 12));
        dst[n++] = (char)(0x80U | ((cp >> 6) & 0x3FU));
        dst[n++] = (char)(0x80U | (cp & 0x3FU));
    }
    *pos = n;
    return true;
}

static bool try_extract_name_at(const uint8_t *buf, size_t max_bytes,
                                char *out, size_t out_cap, bool is_dir) {
    if (!buf || max_bytes < 2U || !out || out_cap < 8U) return false;

    char raw[S9_LUT_PATH_MAX];
    size_t n = 0U;

    /* Detect UTF-16LE (ASCII first char with high byte 0x00, or valid BMP CJK with even NUL) */
    bool looks_utf16le = (buf[0] >= 0x20U && buf[0] <= 0x7EU && buf[1] == 0x00U);
    if (!looks_utf16le && max_bytes >= 6U) {
        /* Check if first code unit is CJK (0x3000..0x9FFF) in UTF-16LE followed by valid code units + 0x0000 */
        uint16_t u0 = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
        if (u0 >= 0x3000U && u0 <= 0x9FFFU) {
            bool valid_u16 = false;
            for (size_t off = 0U; off + 1U < max_bytes && off < 128U; off += 2U) {
                uint16_t ch = (uint16_t)buf[off] | ((uint16_t)buf[off + 1U] << 8);
                if (ch == 0U) {
                    valid_u16 = (off >= 2U);
                    break;
                }
                if (ch < 0x20U || ch == 0x7FU || (ch >= 0xD800U && ch <= 0xDFFFU)) break;
            }
            /* Only prefer UTF-16LE if the raw bytes are NOT already valid UTF-8 */
            if (valid_u16) {
                bool valid_u8 = true;
                for (size_t off = 0U; off < max_bytes && buf[off] != 0U; ) {
                    uint8_t b0 = buf[off];
                    if (b0 >= 0x20U && b0 <= 0x7EU) { off += 1U; }
                    else if ((b0 & 0xE0U) == 0xC0U && b0 >= 0xC2U && off + 1U < max_bytes &&
                             (buf[off + 1U] & 0xC0U) == 0x80U) { off += 2U; }
                    else if ((b0 & 0xF0U) == 0xE0U && off + 2U < max_bytes &&
                             (buf[off + 1U] & 0xC0U) == 0x80U && (buf[off + 2U] & 0xC0U) == 0x80U) { off += 3U; }
                    else { valid_u8 = false; break; }
                }
                if (!valid_u8) looks_utf16le = true;
            }
        }
    }

    if (looks_utf16le) {
        for (size_t off = 0U; off + 1U < max_bytes; off += 2U) {
            uint16_t ch = (uint16_t)buf[off] | ((uint16_t)buf[off + 1U] << 8);
            if (ch == 0U) break;
            if (ch < 0x20U || ch == 0x7FU || (ch >= 0xD800U && ch <= 0xDFFFU)) return false;
            if (!utf8_append_bmp(raw, sizeof(raw), &n, ch)) break;
        }
    } else if (buf[0] >= 0x20U) {
        /* Standard null-terminated ASCII / UTF-8 byte string (verified at entry+0x000 in 0x11c8747a0) */
        for (size_t off = 0U; off < max_bytes && buf[off] != 0U; ) {
            uint8_t b0 = buf[off];
            if (b0 >= 0x20U && b0 <= 0x7EU) {
                if (n + 1U >= sizeof(raw)) break;
                raw[n++] = (char)b0;
                off += 1U;
            } else if ((b0 & 0xE0U) == 0xC0U && b0 >= 0xC2U && off + 1U < max_bytes &&
                       (buf[off + 1U] & 0xC0U) == 0x80U) {
                if (n + 2U >= sizeof(raw)) break;
                raw[n++] = (char)b0;
                raw[n++] = (char)buf[off + 1U];
                off += 2U;
            } else if ((b0 & 0xF0U) == 0xE0U && off + 2U < max_bytes &&
                       (buf[off + 1U] & 0xC0U) == 0x80U && (buf[off + 2U] & 0xC0U) == 0x80U) {
                if (n + 3U >= sizeof(raw)) break;
                raw[n++] = (char)b0;
                raw[n++] = (char)buf[off + 1U];
                raw[n++] = (char)buf[off + 2U];
                off += 3U;
            } else if ((b0 & 0xF8U) == 0xF0U && b0 <= 0xF4U && off + 3U < max_bytes &&
                       (buf[off + 1U] & 0xC0U) == 0x80U && (buf[off + 2U] & 0xC0U) == 0x80U &&
                       (buf[off + 3U] & 0xC0U) == 0x80U) {
                if (n + 4U >= sizeof(raw)) break;
                raw[n++] = (char)b0;
                raw[n++] = (char)buf[off + 1U];
                raw[n++] = (char)buf[off + 2U];
                raw[n++] = (char)buf[off + 3U];
                off += 4U;
            } else {
                return false;
            }
        }
    } else {
        return false;
    }

    raw[n] = '\0';
    if (is_dir ? (n < 1U) : (n < 5U)) return false;

    /* Strip any directory prefix */
    const char *base = raw;
    for (size_t i = 0U; raw[i] != '\0'; ++i) {
        if (raw[i] == '\\' || raw[i] == '/') base = &raw[i + 1U];
    }
    /* Skip "." / ".." / macOS AppleDouble dotfiles (._*) or hidden entries */
    if (base[0] == '\0' || base[0] == '.') return false;
    if (!is_dir && !s9_lut_is_supported_ext(base)) return false;

    copy_str_trunc(out, out_cap, base);
    return true;
}

bool s9_crazy_lut_extract_dfs_entry(const uint8_t *entry_0x438,
                                    char *out_name,
                                    size_t out_cap,
                                    bool *out_is_dir) {
    if (!entry_0x438 || !out_name || out_cap < 8U) return false;

    /* Verified FAT attribute word at +0x410 (from 0x11CB248E8): bit 4 = DIR (0x10), bit 3 = VOL (0x08) */
    uint32_t attr = (uint32_t)entry_0x438[S9_FW0210_DFS_FIND_ATTR_OFF + 0U] |
                    ((uint32_t)entry_0x438[S9_FW0210_DFS_FIND_ATTR_OFF + 1U] << 8) |
                    ((uint32_t)entry_0x438[S9_FW0210_DFS_FIND_ATTR_OFF + 2U] << 16) |
                    ((uint32_t)entry_0x438[S9_FW0210_DFS_FIND_ATTR_OFF + 3U] << 24);
    if ((attr & 0x08U) != 0U) {
        return false; /* Skip FAT volume label */
    }
    bool is_dir = ((attr & 0x10U) != 0U);

    /* Probe standard LFN & 8.3 offsets inside [0x000 .. 0x40F] */
    static const uint16_t k_offsets[] = {
        0x000U, 0x004U, 0x008U, 0x010U, 0x014U, 0x200U, 0x204U, 0x208U, 0x210U, 0x300U
    };
    for (size_t i = 0U; i < sizeof(k_offsets) / sizeof(k_offsets[0]); ++i) {
        uint16_t off = k_offsets[i];
        if (try_extract_name_at(entry_0x438 + off,
                                (size_t)(S9_FW0210_DFS_FIND_ATTR_OFF - off),
                                out_name, out_cap, is_dir)) {
            if (out_is_dir) *out_is_dir = is_dir;
            return true;
        }
    }
    return false;
}

bool s9_crazy_lut_extract_dfs_name(const uint8_t *entry_0x438,
                                   char *out_name,
                                   size_t out_cap) {
    bool is_dir = false;
    if (!s9_crazy_lut_extract_dfs_entry(entry_0x438, out_name, out_cap, &is_dir)) return false;
    return !is_dir;
}

/* ==================== Venus FW 0210 Hardware Operations ==================== */

#ifdef S9_TARGET_VENUS_AARCH64

typedef int32_t  (*fw_parse_mount_fn)(const char *path, uint64_t *out_mount, const char **out_subpath);
typedef uint16_t (*fw_dfs_find_first_fn)(uint64_t mount_h, const void *req_0x28,
                                         uint64_t *out_h, void *entries, uint32_t *out_cnt,
                                         uint32_t flags, uint64_t *out_ctx);
typedef uint16_t (*fw_dfs_find_close_fn)(uint64_t h, uint64_t ctx);

typedef struct fw_dfs_find_req {
    const char *subpath;   /* +0x00 */
    uint16_t    flags;     /* +0x08: 3 (files + dirs, verified @ 0x11CB248AC) */
    uint16_t    max_cnt;   /* +0x0A: max entries to return (<= 1024) */
    uint32_t    pad0c;     /* +0x0C: 0 */
    uint64_t    pad10;     /* +0x10: 0 */
    void       *dma_buf;   /* +0x18: NULL (DFS allocates internal 0x120000 MPL buffer) */
    uint64_t    pad20;     /* +0x20: 0 */
} fw_dfs_find_req_t;

static uint32_t encode_aarch64_b(uint64_t src_va, uint64_t dst_va) {
    int64_t delta = (int64_t)(dst_va - src_va);
    int64_t imm26 = delta >> 2;
    if (imm26 < -(1LL << 25) || imm26 >= (1LL << 25)) return 0U;
    return 0x14000000U | ((uint32_t)imm26 & 0x03FFFFFFU);
}

bool s9_crazy_lut_install_hooks(void) {
    uint64_t p09 = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    if (p09 != S9_FW0210_P09_ANCHOR_VALUE) return false;

    uint8_t mask = 0U;

    /* Hook 1: 0x11CB69730 (slot generation getter) */
    uint32_t b_gen = encode_aarch64_b(S9_FW0210_LUT_GEN_ADDR,
                                      (uint64_t)(uintptr_t)&s9_venus_entry_lut_gen_hook);
    if (b_gen != 0U) {
        volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)S9_FW0210_LUT_GEN_ADDR;
        if (p[1] == S9_FW0210_LUT_GEN_GUARD_INSN) {
            if (p[0] == S9_FW0210_LUT_GEN_ORIG_INSN ||
                ((p[0] & 0xFC000000U) == 0x14000000U && p[0] != b_gen)) {
                s9_aarch64_patch_insn_u32((void *)(uintptr_t)S9_FW0210_LUT_GEN_ADDR, b_gen);
            }
            if (p[0] == b_gen) mask |= 0x01U;
        }
    }

    /* Hook 2: 0x11CB69770 (3D LUT loader) */
    uint32_t b_load = encode_aarch64_b(S9_FW0210_LUT_LOAD_ADDR,
                                       (uint64_t)(uintptr_t)&s9_venus_entry_lut_load_hook);
    if (b_load != 0U) {
        volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)S9_FW0210_LUT_LOAD_ADDR;
        if (p[1] == S9_FW0210_LUT_LOAD_GUARD_INSN) {
            if (p[0] == S9_FW0210_LUT_LOAD_ORIG_INSN ||
                ((p[0] & 0xFC000000U) == 0x14000000U && p[0] != b_load)) {
                s9_aarch64_patch_insn_u32((void *)(uintptr_t)S9_FW0210_LUT_LOAD_ADDR, b_load);
            }
            if (p[0] == b_load) mask |= 0x02U;
        }
    }

    /* Hook 3: 0x11C8C4950 (LUT table backup-sync guard — keeps 0x1107AD380/NAND 100% clean!) */
    uint32_t b_sync = encode_aarch64_b(S9_FW0210_LUT_SYNC_ADDR,
                                       (uint64_t)(uintptr_t)&s9_venus_entry_lut_sync_hook);
    if (b_sync != 0U) {
        volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)S9_FW0210_LUT_SYNC_ADDR;
        if (p[1] == S9_FW0210_LUT_SYNC_GUARD_INSN) {
            if (p[0] == S9_FW0210_LUT_SYNC_ORIG_INSN ||
                ((p[0] & 0xFC000000U) == 0x14000000U && p[0] != b_sync)) {
                s9_aarch64_patch_insn_u32((void *)(uintptr_t)S9_FW0210_LUT_SYNC_ADDR, b_sync);
            }
            if (p[0] == b_sync) mask |= 0x04U;
        }
    }

    /* Hook 4: 0x11C9B1AD0 (LUT table reload-from-backup — re-applies our RAM name on every menu open!) */
    uint32_t b_rel = encode_aarch64_b(S9_FW0210_LUT_RELOAD_ADDR,
                                      (uint64_t)(uintptr_t)&s9_venus_entry_lut_reload_hook);
    if (b_rel != 0U) {
        volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)S9_FW0210_LUT_RELOAD_ADDR;
        if (p[1] == S9_FW0210_LUT_RELOAD_GUARD) {
            if (p[0] == S9_FW0210_LUT_RELOAD_ORIG_INSN ||
                ((p[0] & 0xFC000000U) == 0x14000000U && p[0] != b_rel)) {
                s9_aarch64_patch_insn_u32((void *)(uintptr_t)S9_FW0210_LUT_RELOAD_ADDR, b_rel);
            }
            if (p[0] == b_rel) mask |= 0x08U;
        }
    }

    g_crazy_lut.hooks_installed = mask;
    return ((mask & 0x03U) == 0x03U);
}

typedef void (*fw_lut_apply_fn)(uint8_t force);
typedef void (*fw_osd_refresh_fn)(void);

bool s9_crazy_lut_trigger_isp_refresh(void) {
    uint64_t p09 = *(volatile const uint64_t *)(uintptr_t)S9_FW0210_P09_ANCHOR_ADDR;
    if (p09 != S9_FW0210_P09_ANCHOR_VALUE) return false;

    const volatile uint32_t *ap = (const volatile uint32_t *)(uintptr_t)S9_FW0210_LUT_APPLY_ADDR;
    if (ap[0]  != S9_FW0210_LUT_APPLY_INSN0 ||
        ap[3]  != S9_FW0210_LUT_APPLY_INSN3 ||
        ap[63] != S9_FW0210_LUT_APPLY_INSN63 ||
        ap[95] != S9_FW0210_LUT_APPLY_INSN95) {
        g_crazy_lut.isp_sync_ok = 0U;
        return false;
    }

    uint8_t ps_id = 0U, lut_en = 0U;
    (void)read_live_ui_hw_slot_for_ch(0U, &ps_id, &lut_en);
    crazy_mem_barrier();

    /* Panasonic's exact in-place LUT hot-reload call (0x11C8DEA60(1), 0 EEPROM / 0 NAND!):
     * Bypasses all 12 dedup caches and sends IPC 0xF0040026 -> 0x11C778D80 -> 0x11CB655B0! */
    ((fw_lut_apply_fn)(uintptr_t)S9_FW0210_LUT_APPLY_ADDR)(1U);
    ((fw_osd_refresh_fn)(uintptr_t)S9_FW0210_OSD_REFRESH_ADDR)();
    g_crazy_lut.last_isp_rc = 0;

    g_crazy_lut.isp_sync_ok = (ps_id == 0x23U) ? 1U : 2U;
    g_crazy_lut.isp_refresh_count += 1U;
    return true;
}

static uint32_t scan_sd_via_dfs(s9_crazy_lut_mgr_t *mgr, void *scratch, size_t scratch_bytes) {
    if (!mgr || !scratch || scratch_bytes < S9_FW0210_DFS_FIND_ENTRY_BYTES * 8U) return 0U;

    uint32_t g_pm = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_PARSE_MOUNT_ADDR + 4ULL);
    uint32_t g_ff = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_DFS_FIND_FIRST_ADDR + 4ULL);
    uint32_t g_fc = *(volatile const uint32_t *)(uintptr_t)S9_FW0210_DFS_FIND_CLOSE_ADDR;
    if (g_pm != S9_FW0210_PARSE_MOUNT_INSN1 ||
        g_ff != S9_FW0210_DFS_FIND_FIRST_INSN1 ||
        g_fc != S9_FW0210_DFS_FIND_CLOSE_INSN0) {
        return 0U;
    }

    fw_parse_mount_fn    parse_mount = (fw_parse_mount_fn)(uintptr_t)S9_FW0210_PARSE_MOUNT_ADDR;
    fw_dfs_find_first_fn find_first  = (fw_dfs_find_first_fn)(uintptr_t)S9_FW0210_DFS_FIND_FIRST_ADDR;
    fw_dfs_find_close_fn find_close  = (fw_dfs_find_close_fn)(uintptr_t)S9_FW0210_DFS_FIND_CLOSE_ADDR;

    uint32_t max_entries = (uint32_t)(scratch_bytes / S9_FW0210_DFS_FIND_ENTRY_BYTES);
    if (max_entries > S9_LUT_MAX_SLOTS) max_entries = S9_LUT_MAX_SLOTS;
    if (max_entries == 0U) return 0U;

    /* Build scan patterns for mgr->cur_dir ("" -> A:\LUTS\*, "Film" -> A:\LUTS\Film\*) */
    char base_dir[216];
    {
        size_t p = 0U;
        const char *pfx = S9_CRAZY_LUT_DIR_PATH;
        while (*pfx && p + 1U < sizeof(base_dir)) base_dir[p++] = *pfx++;
        if (mgr->cur_dir[0] != '\0') {
            if (p + 1U < sizeof(base_dir)) base_dir[p++] = '\\';
            const char *d = mgr->cur_dir;
            while (*d && p + 1U < sizeof(base_dir)) base_dir[p++] = *d++;
        }
        base_dir[p] = '\0';
    }

    char pat[224];
    static const char *const k_suffix[3] = { "\\*", "\\*.*", "" };

    mgr->first_entry_sample_valid = 0U;
    for (size_t p = 0U; p < 3U; ++p) {
        size_t k = 0U;
        for (const char *s = base_dir; *s && k + 1U < sizeof(pat); ++s) pat[k++] = *s;
        for (const char *s = k_suffix[p]; *s && k + 1U < sizeof(pat); ++s) pat[k++] = *s;
        pat[k] = '\0';

        uint64_t mount_h = 0ULL;
        const char *subpath = NULL;
        if (parse_mount(pat, &mount_h, &subpath) < 0 || !subpath) {
            continue;
        }

        fw_dfs_find_req_t req;
        memset(&req, 0, sizeof(req));
        req.subpath = subpath;
        req.flags   = 3U;
        req.max_cnt = (uint16_t)max_entries;
        req.dma_buf = NULL;

        uint64_t find_h  = 0ULL;
        uint64_t find_ctx = 0ULL;
        uint32_t raw_cnt = 0U;
        uint16_t rc = find_first(mount_h, &req, &find_h, scratch, &raw_cnt, 0U, &find_ctx);
        if (find_h != 0ULL) {
            (void)find_close(find_h, find_ctx);
        }

        mgr->last_dfs_rc = rc;
        mgr->last_dfs_raw_count = raw_cnt;

        if ((rc != 0U && rc != S9_FW0210_DFS_FIND_EOF) || raw_cnt == 0U) {
            continue;
        }
        if (raw_cnt > max_entries) raw_cnt = max_entries;

        const uint8_t *entries = (const uint8_t *)scratch;
        memcpy(mgr->first_entry_sample, entries, sizeof(mgr->first_entry_sample));
        mgr->first_entry_sample_valid = 1U;

        uint32_t added = 0U;
        for (uint32_t i = 0U; i < raw_cnt && mgr->catalog.count < mgr->catalog.capacity; ++i) {
            const uint8_t *ep = entries + (size_t)i * S9_FW0210_DFS_FIND_ENTRY_BYTES;
            char fname[S9_LUT_PATH_MAX];
            bool is_dir = false;
            if (s9_crazy_lut_extract_dfs_entry(ep, fname, sizeof(fname), &is_dir)) {
                uint8_t flags = is_dir ? (uint8_t)S9_LUT_FLAG_DIR : 0U;
                if (s9_lut_catalog_add(&mgr->catalog, fname, is_dir ? fname : NULL,
                                       (uint8_t)S9_PS_UNKNOWN, 0U, flags) == S9_OK) {
                    added += 1U;
                }
            }
        }
        if (added > 0U) {
            s9_lut_catalog_sort(&mgr->catalog);
            return added;
        }
    }
    return 0U;
}

static int32_t read_file_into_buf(s9_venus_fs_ops_t *fs, const char *path,
                                  uint8_t *dst, size_t max_bytes) {
    if (!fs || !path || !dst || max_bytes == 0U) return -1;

    if (fs->file_open && fs->file_read && fs->file_close) {
        _Alignas(64) uint64_t fobj[8];
        memset(fobj, 0, sizeof(fobj));
        if (fs->file_open(fs->user_ctx, fobj, path, S9_VENUS_MODE_READ) == 0U) {
            size_t total = 0U;
            size_t chunk_cap = (fs->dma_buf && fs->dma_cap > 0U) ? fs->dma_cap : 65536U;
            for (;;) {
                if (total >= max_bytes) break;
                size_t want = max_bytes - total;
                if (want > chunk_cap) want = chunk_cap;
                uint8_t *rb = (fs->dma_buf && fs->dma_cap >= want) ? fs->dma_buf : (dst + total);
                uint32_t got = 0U;
                uint32_t rc = fs->file_read(fs->user_ctx, fobj, rb, (uint32_t)want, &got);
                if (rc != 0U && rc != S9_FW0210_FILE_EOF_STATUS) break;
                if (got == 0U) break;
                if ((size_t)got > want) got = (uint32_t)want;
                if (rb != dst + total) {
                    memcpy(dst + total, rb, (size_t)got);
                }
                total += (size_t)got;
                if (rc == S9_FW0210_FILE_EOF_STATUS || (size_t)got < want) break;
            }
            (void)fs->file_close(fs->user_ctx, fobj);
            if (total > 0U) return (int32_t)total;
        }
    }

    if (fs->card_read) {
        return fs->card_read(fs->user_ctx, path, dst, (uint32_t)max_bytes);
    }
    return -1;
}

static void probe_catalog_titles(s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs) {
    if (!mgr || !mgr->catalog.entries || !fs || !fs->file_open || !fs->file_read || !fs->file_close) {
        return;
    }
    uint8_t hdr[256];
    uint32_t probed = 0U;
    for (uint32_t i = 0U; i < mgr->catalog.count && probed < 64U; ++i) {
        s9_lut_entry_t *ent = &mgr->catalog.entries[i];
        if ((ent->flags & S9_LUT_FLAG_DIR) != 0U) continue;
        probed += 1U;

        char rel[S9_CRAZY_LUT_REL_PATH_MAX];
        char full[224];
        s9_crazy_lut_build_entry_rel_path(mgr, ent, rel, sizeof(rel));
        size_t p = 0U;
        const char *pfx = "A:\\LUTS\\";
        while (*pfx && p + 1U < sizeof(full)) full[p++] = *pfx++;
        for (const char *s = rel; *s && p + 1U < sizeof(full); ++s) full[p++] = *s;
        full[p] = '\0';

        _Alignas(64) uint64_t fobj[8];
        memset(fobj, 0, sizeof(fobj));
        if (fs->file_open(fs->user_ctx, fobj, full, S9_VENUS_MODE_READ) == 0U) {
            uint8_t *rb = (fs->dma_buf && fs->dma_cap >= sizeof(hdr)) ? fs->dma_buf : hdr;
            uint32_t got = 0U;
            uint32_t rc = fs->file_read(fs->user_ctx, fobj, rb, (uint32_t)sizeof(hdr), &got);
            (void)fs->file_close(fs->user_ctx, fobj);
            if ((rc == 0U || rc == S9_FW0210_FILE_EOF_STATUS) && got > 0U) {
                if (got > sizeof(hdr)) got = (uint32_t)sizeof(hdr);
                if (rb != hdr) memcpy(hdr, rb, got);
                s9_lut_meta_t meta;
                if (s9_lut_probe_header_mem(hdr, got, &meta) == S9_OK && meta.title[0] != '\0') {
                    copy_str_trunc(ent->title, sizeof(ent->title), meta.title);
                }
            }
        }
    }
}

int s9_crazy_lut_scan_sd(s9_crazy_lut_mgr_t *mgr,
                         s9_venus_fs_ops_t *fs,
                         void *scratch,
                         size_t scratch_bytes) {
    if (!mgr || mgr->initialized == 0U || !fs || !scratch) return S9_ERR_INVALID_ARG;

    mgr->catalog.count = 0U;
    mgr->scan_source = 0U;

    /* 1) Zero-config automatic SD directory enumeration of A:\LUTS\ via DFS_FindFirst */
    uint32_t dfs_n = scan_sd_via_dfs(mgr, scratch, scratch_bytes);
    if (dfs_n > 0U) {
        mgr->scan_source = 1U;
        /* Read UTF-8 TITLE headers (first 256 B) so Chinese/custom LUT titles display automatically! */
        probe_catalog_titles(mgr, fs);
    }

    /* 2) Optional A:\LUTS\INDEX.TXT fallback (root directory only, when DFS returned 0) */
    if (mgr->catalog.count == 0U && mgr->cur_dir[0] == '\0') {
        size_t max_idx = (scratch_bytes > 131072U) ? 131072U : scratch_bytes;
        int32_t n = read_file_into_buf(fs, S9_CRAZY_LUT_INDEX_PATH, (uint8_t *)scratch, max_idx);
        if (n > 0) {
            (void)s9_lut_catalog_parse_index(&mgr->catalog, (const char *)scratch, (size_t)n);
            if (mgr->catalog.count > 0U) {
                mgr->scan_source = 2U;
            }
        }
    }

    /* Re-sync channel catalog_idx against current directory after rescan */
    for (uint8_t i = 0U; i < S9_CRAZY_LUT_CHANNELS; ++i) {
        if (mgr->ch[i].active_rel_path[0] != '\0') {
            mgr->ch[i].catalog_idx = s9_crazy_lut_find_by_filename(mgr, mgr->ch[i].active_rel_path);
        } else {
            mgr->ch[i].catalog_idx = -1;
        }
    }

    return (int)mgr->catalog.count;
}

int s9_crazy_lut_load_rel_path(s9_crazy_lut_mgr_t *mgr,
                               uint8_t ch,
                               const char *rel_path,
                               int32_t catalog_idx,
                               s9_venus_fs_ops_t *fs,
                               void *scratch,
                               size_t scratch_bytes) {
    if (!mgr || mgr->initialized == 0U || ch >= S9_CRAZY_LUT_CHANNELS || !fs || !scratch) {
        return S9_ERR_INVALID_ARG;
    }

    if (!rel_path || rel_path[0] == '\0') {
        s9_crazy_lut_unload(mgr, ch);
        (void)s9_crazy_lut_trigger_isp_refresh();
        return S9_OK;
    }

    /* Defense-in-depth: reject traversal, drive colons, or control bytes */
    for (size_t k = 0U; rel_path[k] != '\0'; ++k) {
        unsigned char c = (unsigned char)rel_path[k];
        if (c < 0x20U || c == 0x7FU || c == ':' ||
            (c == '.' && rel_path[k + 1U] == '.')) {
            mgr->last_load_err = (uint8_t)(-S9_ERR_INVALID_ARG);
            return S9_ERR_INVALID_ARG;
        }
    }

    char full_path[224];
    {
        size_t p = 0U;
        const char *pfx = "A:\\LUTS\\";
        while (*pfx && p + 1U < sizeof(full_path)) full_path[p++] = *pfx++;
        const char *fn = rel_path;
        while (*fn && p + 1U < sizeof(full_path)) full_path[p++] = *fn++;
        full_path[p] = '\0';
    }

    /*
     * Partition scratch into:
     *   [0 .. parse_bytes)        : s9_crazy_lut_load_from_memory() scratch (u16 + float)
     *   [parse_bytes .. end)      : raw .cube/.cub/.vlt file read buffer
     */
    size_t parse_bytes = S9_CRAZY_LUT_OBJ_STRIDE + (65U * 65U * 65U * 3U * sizeof(float)) + 4096U;
    if (scratch_bytes < parse_bytes + 131072U) {
        /* Compact budget (e.g. Tier-2 fallback): support up to 33^3 .cube files */
        parse_bytes = S9_CRAZY_LUT_OBJ_STRIDE + (33U * 33U * 33U * 3U * sizeof(float)) + 4096U;
    }
    if (scratch_bytes <= parse_bytes + 4096U) {
        mgr->last_load_err = (uint8_t)(-S9_ERR_OOM);
        return S9_ERR_OOM;
    }

    uint8_t *file_buf = (uint8_t *)scratch + parse_bytes;
    size_t file_cap = scratch_bytes - parse_bytes;
    if (file_cap > 10U * 1024U * 1024U) file_cap = 10U * 1024U * 1024U;

    int32_t flen = read_file_into_buf(fs, full_path, file_buf, file_cap);
    if (flen <= 0) {
        mgr->last_load_err = (uint8_t)(-S9_ERR_IO);
        return S9_ERR_IO;
    }

    int rc = s9_crazy_lut_load_from_memory(mgr, ch, file_buf, (size_t)flen,
                                           rel_path, catalog_idx,
                                           scratch, parse_bytes);
    if (rc == S9_OK) {
        /* Pin AUTO mode to the camera's currently active single LUT slot (0x1C59 -> table_id-1)
         * and update its volatile RAM UTF-16LE display name (protected by 0x11C8C4950 hook!). */
        if (ch == 0U) {
            uint8_t ui_row = 0x29U;
            uint8_t live = read_live_ui_hw_slot_ex(NULL, NULL, &ui_row);
            if (mgr->ch[0].target_slot == S9_CRAZY_LUT_SLOT_AUTO &&
                live >= S9_CRAZY_LUT_MIN_USER_SLOT && live <= S9_CRAZY_LUT_MAX_USER_SLOT) {
                mgr->ch[0].auto_bound_slot = live;
            }
            if (ui_row < 0x29U && live >= S9_CRAZY_LUT_MIN_USER_SLOT) {
                crazy_lut_apply_ram_name(mgr, ui_row,
                                         mgr->ch[0].active_title,
                                         mgr->ch[0].active_filename);
            }
        }
        (void)s9_crazy_lut_trigger_isp_refresh();
    }
    return rc;
}

int s9_crazy_lut_load_from_sd(s9_crazy_lut_mgr_t *mgr,
                              uint8_t ch,
                              int32_t catalog_idx,
                              s9_venus_fs_ops_t *fs,
                              void *scratch,
                              size_t scratch_bytes) {
    if (!mgr || mgr->initialized == 0U || ch >= S9_CRAZY_LUT_CHANNELS || !fs || !scratch) {
        return S9_ERR_INVALID_ARG;
    }

    if (catalog_idx < 0 || (uint32_t)catalog_idx >= mgr->catalog.count) {
        s9_crazy_lut_unload(mgr, ch);
        (void)s9_crazy_lut_trigger_isp_refresh();
        return S9_OK;
    }

    const s9_lut_entry_t *ent = &mgr->catalog.entries[catalog_idx];
    if ((ent->flags & S9_LUT_FLAG_DIR) != 0U) {
        return S9_ERR_INVALID_ARG;
    }

    char rel_path[S9_CRAZY_LUT_REL_PATH_MAX];
    s9_crazy_lut_build_entry_rel_path(mgr, ent, rel_path, sizeof(rel_path));
    return s9_crazy_lut_load_rel_path(mgr, ch, rel_path, catalog_idx, fs, scratch, scratch_bytes);
}

static size_t log_append(char *dst, size_t cap, size_t pos, const char *s) {
    if (!dst || !s) return pos;
    while (*s && pos + 1U < cap) dst[pos++] = *s++;
    dst[pos] = '\0';
    return pos;
}

static size_t log_u32(char *dst, size_t cap, size_t pos, uint32_t v) {
    char tmp[16];
    size_t n = 0U;
    if (v == 0U) {
        tmp[n++] = '0';
    } else {
        while (v > 0U && n < sizeof(tmp)) {
            tmp[n++] = (char)('0' + (v % 10U));
            v /= 10U;
        }
    }
    while (n > 0U && pos + 1U < cap) dst[pos++] = tmp[--n];
    dst[pos] = '\0';
    return pos;
}

static size_t log_hex(char *dst, size_t cap, size_t pos, uint32_t v, uint32_t digits) {
    static const char hx[] = "0123456789ABCDEF";
    for (uint32_t i = digits; i > 0U; --i) {
        if (pos + 1U < cap) dst[pos++] = hx[(v >> ((i - 1U) * 4U)) & 0xFU];
    }
    dst[pos] = '\0';
    return pos;
}

int s9_crazy_lut_fav_load_sd(s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs,
                             void *scratch, size_t scratch_bytes) {
    if (!mgr || !mgr->fav_paths || !fs || !scratch || scratch_bytes < 512U) return 0;
    size_t cap = (scratch_bytes > 32768U) ? 32768U : scratch_bytes;
    int32_t n = read_file_into_buf(fs, S9_CRAZY_LUT_FAV_PATH, (uint8_t *)scratch, cap);
    if (n <= 0) {
        mgr->fav_count = 0U;
        return 0;
    }
    return (int)s9_crazy_lut_fav_parse(mgr, (const char *)scratch, (size_t)n);
}

bool s9_crazy_lut_fav_save_sd(const s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs,
                              void *scratch, size_t scratch_bytes) {
    if (!mgr || !mgr->fav_paths || !fs || !fs->write_file || !scratch || scratch_bytes < 512U) {
        return false;
    }
    size_t cap = (scratch_bytes > 32768U) ? 32768U : scratch_bytes;
    size_t len = s9_crazy_lut_fav_format(mgr, (char *)scratch, cap);
    /* Write at least a comment header when empty so FAVORITE.TXT stays valid & non-empty */
    if (len == 0U) {
        const char *empty_hdr = "# S9 Crazy LUTs Favorites\r\n";
        len = strlen(empty_hdr);
        memcpy(scratch, empty_hdr, len);
    }
    int32_t wr = fs->write_file(fs->user_ctx, S9_CRAZY_LUT_FAV_PATH, scratch, (uint32_t)len);
    return (wr >= 0 && (size_t)wr == len);
}

void s9_crazy_lut_write_diag_log(const s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs) {
    if (!mgr || !fs || !fs->write_file) return;
    static char s_lut_log[1024];
    size_t p = 0U;
    s_lut_log[0] = '\0';
    p = log_append(s_lut_log, sizeof(s_lut_log), p, "S9_CRAZY_LUT v0.3.2 (RAM-ONLY)\r\n");
    p = log_append(s_lut_log, sizeof(s_lut_log), p, "HOOKS=0x");
    p = log_hex(s_lut_log, sizeof(s_lut_log), p, mgr->hooks_installed, 2U);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, " SCAN_SRC=");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p, mgr->scan_source);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, " COUNT=");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p, mgr->catalog.count);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, " DFS_RC=0x");
    p = log_hex(s_lut_log, sizeof(s_lut_log), p, mgr->last_dfs_rc, 4U);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, " DFS_RAW=");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p, mgr->last_dfs_raw_count);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, "\r\n");

    p = log_append(s_lut_log, sizeof(s_lut_log), p, "LAST_SLOT=");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p, mgr->last_queried_slot);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, " GEN_HITS=");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p, mgr->gen_hook_hits);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, "/");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p, mgr->gen_overrides);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, " LOAD_HITS=");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p, mgr->load_hook_hits);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, "/");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p, mgr->load_overrides);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, " ISP_SYNC=");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p, mgr->isp_refresh_count);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, " ISP_RC=0x");
    p = log_hex(s_lut_log, sizeof(s_lut_log), p, (uint32_t)mgr->last_isp_rc, 8U);
    {
        uint8_t ups = 0U, uen = 0U;
        uint8_t uslot = read_live_ui_hw_slot_for_ch(0U, &ups, &uen);
        p = log_append(s_lut_log, sizeof(s_lut_log), p, " UI_PS=0x");
        p = log_hex(s_lut_log, sizeof(s_lut_log), p, ups, 2U);
        p = log_append(s_lut_log, sizeof(s_lut_log), p, " UI_EN=");
        p = log_u32(s_lut_log, sizeof(s_lut_log), p, uen);
        p = log_append(s_lut_log, sizeof(s_lut_log), p, " UI_SLOT=");
        p = log_u32(s_lut_log, sizeof(s_lut_log), p, uslot);
    }
    p = log_append(s_lut_log, sizeof(s_lut_log), p, "\r\n");

    for (uint8_t i = 0U; i < S9_CRAZY_LUT_CHANNELS; ++i) {
        const s9_crazy_lut_channel_t *c = &mgr->ch[i];
        p = log_append(s_lut_log, sizeof(s_lut_log), p, (i == 0U) ? "LUT1=" : "LUT2=");
        p = log_append(s_lut_log, sizeof(s_lut_log), p, c->active ? c->active_filename : "OFF");
        p = log_append(s_lut_log, sizeof(s_lut_log), p, " TGT=");
        p = log_u32(s_lut_log, sizeof(s_lut_log), p, c->target_slot);
        p = log_append(s_lut_log, sizeof(s_lut_log), p, " EFF=");
        p = log_u32(s_lut_log, sizeof(s_lut_log), p, s9_crazy_lut_effective_slot(mgr, i));
        p = log_append(s_lut_log, sizeof(s_lut_log), p, " GEN=");
        p = log_u32(s_lut_log, sizeof(s_lut_log), p, c->gen);
        p = log_append(s_lut_log, sizeof(s_lut_log), p, "\r\n");
    }

    if (mgr->catalog.count == 0U && mgr->first_entry_sample_valid != 0U) {
        p = log_append(s_lut_log, sizeof(s_lut_log), p, "DFS_ENTRY0=");
        for (size_t i = 0U; i < 32U; ++i) {
            p = log_hex(s_lut_log, sizeof(s_lut_log), p, mgr->first_entry_sample[i], 2U);
        }
        p = log_append(s_lut_log, sizeof(s_lut_log), p, "\r\n");
    }

    p = log_append(s_lut_log, sizeof(s_lut_log), p, "FONT_LEN=");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p,
                (mgr->ext_font_loaded_bytes > 0) ? (uint32_t)mgr->ext_font_loaded_bytes : 0U);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, " FAV_N=");
    p = log_u32(s_lut_log, sizeof(s_lut_log), p, mgr->fav_count);
    p = log_append(s_lut_log, sizeof(s_lut_log), p, "\r\n");

    (void)fs->write_file(fs->user_ctx, S9_CRAZY_LUT_LOG_PATH, s_lut_log, (uint32_t)p);
}

#else /* Host stubs for unit testing */

bool s9_crazy_lut_install_hooks(void) { return false; }
bool s9_crazy_lut_trigger_isp_refresh(void) { return false; }
int s9_crazy_lut_scan_sd(s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs, void *scratch, size_t scratch_bytes) {
    (void)mgr; (void)fs; (void)scratch; (void)scratch_bytes;
    return 0;
}
int s9_crazy_lut_load_rel_path(s9_crazy_lut_mgr_t *mgr, uint8_t ch, const char *rel_path,
                               int32_t catalog_idx, s9_venus_fs_ops_t *fs,
                               void *scratch, size_t scratch_bytes) {
    (void)mgr; (void)ch; (void)rel_path; (void)catalog_idx; (void)fs; (void)scratch; (void)scratch_bytes;
    return S9_ERR_UNSUPPORTED_FORMAT;
}
int s9_crazy_lut_load_from_sd(s9_crazy_lut_mgr_t *mgr, uint8_t ch, int32_t catalog_idx,
                              s9_venus_fs_ops_t *fs, void *scratch, size_t scratch_bytes) {
    (void)mgr; (void)ch; (void)catalog_idx; (void)fs; (void)scratch; (void)scratch_bytes;
    return S9_ERR_UNSUPPORTED_FORMAT;
}
int s9_crazy_lut_fav_load_sd(s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs, void *scratch, size_t scratch_bytes) {
    (void)mgr; (void)fs; (void)scratch; (void)scratch_bytes;
    return 0;
}
bool s9_crazy_lut_fav_save_sd(const s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs, void *scratch, size_t scratch_bytes) {
    (void)mgr; (void)fs; (void)scratch; (void)scratch_bytes;
    return true;
}
void s9_crazy_lut_write_diag_log(const s9_crazy_lut_mgr_t *mgr, s9_venus_fs_ops_t *fs) {
    (void)mgr; (void)fs;
}

#endif /* S9_TARGET_VENUS_AARCH64 */
