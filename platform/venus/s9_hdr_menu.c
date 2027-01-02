#include "s9_hdr_menu.h"
#include "s9_crazy_lut.h"
#include "s9_cjk_glyphs.h"
#include "s9hdr/s9hdr.h"

#include <math.h>
#include <string.h>

#define S9_CFG_MAGIC_0 'S'
#define S9_CFG_MAGIC_1 '9'
#define S9_CFG_MAGIC_2 'H'
#define S9_CFG_MAGIC_3 'C'
#define S9_CFG_VERSION 1U
#define S9_CFG_RECORD_SIZE 16U

static uint32_t cfg_crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (int b = 0; b < 8; ++b) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1U));
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

static void cfg_wr32le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static uint32_t cfg_rd32le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

void s9_hdr_cfg_default(s9_hdr_cfg_t *cfg) {
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->mode = (uint8_t)S9_HDR_MODE_OFF;   /* Conservative v0.1.0 default: explicit user opt-in */
    cfg->ev_step = (uint8_t)S9_HDR_EV_AUTO;
    cfg->auto_aeb = 0U;                     /* Conservative v0.1.0 default: Off until user enables */
    cfg->align_pref = (uint8_t)S9_HDR_ALIGN_BLOCK;
    cfg->save_originals = 1U;               /* Conservative v0.1.0 default: preserve _EV1.._EV3 */
    cfg->keep_rw2 = 1U;                     /* Default: synthesize both LUT-HDR JPG and 14-bit V8 RW2 */
    cfg->raw14_en = 1U;                     /* Default: unlock true 14-bit RAW in burst/AEB (S18/0x0112) */
    cfg->deghost_level = 1U;                /* Normal motion de-ghosting */
    cfg->shoulder_pct = 65U;                /* 0.65 C1 highlight shoulder */
    cfg->wake_key = (uint8_t)S9_WAKE_DEL_Q; /* Default: Delete + Q chord */
    cfg->fast_fuse = 0U;                    /* Default: Standard full-quality core */
    cfg->ultra_hdr = 0U;                    /* Default: Off (opt-in ISO 21496-1 Ultra HDR) */
}

void s9_hdr_menu_init(s9_hdr_menu_state_t *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    s9_hdr_cfg_default(&st->cfg);
}

static void cycle_item(s9_hdr_cfg_t *c, uint8_t cursor, int delta) {
    if (cursor == 0U) {
        c->mode = (uint8_t)((c->mode + 3U + (uint8_t)(delta < 0 ? 2U : 1U)) % 3U);
    } else if (cursor == 1U) {
        c->ev_step = (uint8_t)((c->ev_step + 4U + (uint8_t)(delta < 0 ? 3U : 1U)) % 4U);
    } else if (cursor == 2U) {
        c->auto_aeb = (uint8_t)(c->auto_aeb ? 0U : 1U);
    } else if (cursor == 3U) {
        c->raw14_en = (uint8_t)(c->raw14_en ? 0U : 1U);
    } else if (cursor == 4U) {
        c->keep_rw2 = (uint8_t)(c->keep_rw2 ? 0U : 1U);
    } else if (cursor == 5U) {
        c->save_originals = (uint8_t)(c->save_originals ? 0U : 1U);
    } else if (cursor == 6U) {
        c->align_pref = (uint8_t)((c->align_pref + 3U + (uint8_t)(delta < 0 ? 2U : 1U)) % 3U);
    } else if (cursor == 7U) {
        c->deghost_level = (uint8_t)((c->deghost_level + 3U + (uint8_t)(delta < 0 ? 2U : 1U)) % 3U);
    } else if (cursor == 8U) {
        c->wake_key = (uint8_t)((c->wake_key + 3U + (uint8_t)(delta < 0 ? 2U : 1U)) % 3U);
    } else if (cursor == 9U) {
        c->fast_fuse = (uint8_t)(c->fast_fuse ? 0U : 1U);
    } else if (cursor == 10U) {
        c->ultra_hdr = (uint8_t)((c->ultra_hdr + 3U + (uint8_t)(delta < 0 ? 2U : 1U)) % 3U);
    }
}

#define S9_LUT_VISIBLE_ROWS 8U

/*
 * Row layout in Left Floating Sidebar:
 *   - Virtual Favorites view (in_fav_view == 1): rows 0 .. fav_count - 1
 *   - Root directory (dir_depth == 0):           row 0 = [★ 收藏], row 1 = [OFF] stock, rows 2.. = catalog[row - 2]
 *   - Subdirectory (dir_depth > 0):              rows 0 .. count - 1 = catalog[row]
 */
static uint32_t lut_browser_total_rows(void) {
    if (g_crazy_lut.in_fav_view != 0U) {
        return (uint32_t)g_crazy_lut.fav_count;
    }
    uint32_t count = g_crazy_lut.catalog.count;
    return (g_crazy_lut.dir_depth == 0U) ? (count + 2U) : count;
}

static bool lut_browser_row_is_fav_folder(uint32_t row) {
    return (g_crazy_lut.in_fav_view == 0U && g_crazy_lut.dir_depth == 0U && row == 0U);
}

static bool lut_browser_row_is_off(uint32_t row) {
    return (g_crazy_lut.in_fav_view == 0U && g_crazy_lut.dir_depth == 0U && row == 1U);
}

static int32_t lut_browser_row_to_entry_idx(uint32_t row) {
    if (g_crazy_lut.in_fav_view != 0U) return -2; /* Virtual favorites use fav_paths[row] */
    if (g_crazy_lut.dir_depth == 0U) {
        if (row < 2U) return -1;
        return (int32_t)(row - 2U);
    }
    return (int32_t)row;
}

static void lut_copy_str(char *dst, size_t cap, const char *src) {
    size_t n = 0U;
    if (!dst || cap == 0U) return;
    if (src) {
        while (src[n] != '\0' && n + 1U < cap) {
            dst[n] = src[n];
            n++;
        }
    }
    dst[n] = '\0';
}

/* Extract the target relative path for a selectable LUT row; returns false for folders/[收藏]. */
static bool lut_browser_get_row_target(uint32_t row, int32_t *out_idx, char *out_rel, size_t out_cap) {
    if (out_rel && out_cap > 0U) out_rel[0] = '\0';
    if (g_crazy_lut.in_fav_view != 0U) {
        if (!g_crazy_lut.fav_paths || row >= g_crazy_lut.fav_count) return false;
        if (out_idx) *out_idx = -2;
        lut_copy_str(out_rel, out_cap, g_crazy_lut.fav_paths[row]);
        return true;
    }
    if (lut_browser_row_is_fav_folder(row)) return false;
    if (lut_browser_row_is_off(row)) {
        if (out_idx) *out_idx = -1;
        return true;
    }
    int32_t idx = lut_browser_row_to_entry_idx(row);
    if (idx < 0 || (uint32_t)idx >= g_crazy_lut.catalog.count || !g_crazy_lut.catalog.entries) {
        return false;
    }
    const s9_lut_entry_t *ent = &g_crazy_lut.catalog.entries[idx];
    if ((ent->flags & S9_LUT_FLAG_DIR) != 0U) return false;
    if (out_idx) *out_idx = idx;
    s9_crazy_lut_build_entry_rel_path(&g_crazy_lut, ent, out_rel, out_cap);
    return true;
}

static void lut_browser_clamp_scroll(s9_hdr_menu_state_t *st, uint32_t total_rows) {
    if (!st) return;
    if (total_rows == 0U) {
        st->lut_cursor = 0U;
        st->lut_scroll = 0U;
        return;
    }
    if (st->lut_cursor >= total_rows) {
        st->lut_cursor = (uint16_t)(total_rows - 1U);
    }
    if (st->lut_cursor < st->lut_scroll) {
        st->lut_scroll = st->lut_cursor;
    } else if (st->lut_cursor >= st->lut_scroll + S9_LUT_VISIBLE_ROWS) {
        st->lut_scroll = (uint16_t)(st->lut_cursor - S9_LUT_VISIBLE_ROWS + 1U);
    }
    if (total_rows <= S9_LUT_VISIBLE_ROWS) {
        st->lut_scroll = 0U;
    } else if ((uint32_t)st->lut_scroll + S9_LUT_VISIBLE_ROWS > total_rows) {
        st->lut_scroll = (uint16_t)(total_rows - S9_LUT_VISIBLE_ROWS);
    }
}

static void lut_browser_capture_snapshot(s9_hdr_menu_state_t *st) {
    if (!st || st->lut_snapshot_valid) return;
    const s9_crazy_lut_channel_t *ch = &g_crazy_lut.ch[0];
    st->lut_snapshot_valid = true;
    st->lut_snap_was_active = ch->active ? 1U : 0U;
    lut_copy_str(st->lut_snap_rel_path, sizeof(st->lut_snap_rel_path),
                 ch->active ? ch->active_rel_path : "");
}

static bool lut_str_eq_nocase(const char *a, const char *b) {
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

static void lut_browser_sync_cursor(s9_hdr_menu_state_t *st) {
    if (!st) return;
    st->lut_ch = 0U;
    uint32_t total_rows = lut_browser_total_rows();
    const s9_crazy_lut_channel_t *ch = &g_crazy_lut.ch[0];
    if (g_crazy_lut.in_fav_view != 0U) {
        if (ch->active && g_crazy_lut.fav_paths) {
            for (uint32_t i = 0U; i < g_crazy_lut.fav_count; ++i) {
                if (lut_str_eq_nocase(g_crazy_lut.fav_paths[i], ch->active_rel_path)) {
                    st->lut_cursor = (uint16_t)i;
                    lut_browser_clamp_scroll(st, total_rows);
                    return;
                }
            }
        }
    } else if (ch->active && g_crazy_lut.catalog.entries != NULL) {
        for (uint32_t i = 0U; i < g_crazy_lut.catalog.count; ++i) {
            if (s9_crazy_lut_entry_is_active(&g_crazy_lut, 0U, &g_crazy_lut.catalog.entries[i])) {
                st->lut_cursor = (uint16_t)((g_crazy_lut.dir_depth == 0U) ? (i + 2U) : i);
                lut_browser_clamp_scroll(st, total_rows);
                return;
            }
        }
    }
    if (total_rows == 0U) {
        st->lut_cursor = 0U;
    } else if (st->lut_cursor >= total_rows) {
        st->lut_cursor = 0U;
    }
    lut_browser_clamp_scroll(st, total_rows);
}

static void lut_browser_queue_preview_for_cursor(s9_hdr_menu_state_t *st) {
    if (!st) return;
    uint32_t total_rows = lut_browser_total_rows();
    if (total_rows == 0U) {
        st->lut_preview_requested = false;
        return;
    }
    int32_t idx = -1;
    char rel[192];
    if (!lut_browser_get_row_target(st->lut_cursor, &idx, rel, sizeof(rel))) {
        /* Stepping over [★ 收藏] or [目录] never triggers LUT preview flicker */
        st->lut_preview_requested = false;
        return;
    }
    st->lut_apply_ch = 0U;
    st->lut_apply_idx = idx;
    lut_copy_str(st->lut_apply_rel_path, sizeof(st->lut_apply_rel_path), rel);
    st->lut_preview_requested = true;
}

bool s9_hdr_menu_handle_key(s9_hdr_menu_state_t *st, s9_hdr_key_t key) {
    if (!st || key == S9_KEY_NONE) return false;

    if (key == S9_KEY_OPEN_LUT) {
        st->menu_open = true;
        st->active_tab = (uint8_t)S9_MENU_TAB_LUT;
        st->tab_focus = false;
        lut_browser_capture_snapshot(st);
        lut_browser_sync_cursor(st);
        return true;
    }

    if (key == S9_KEY_MENU) {
        st->menu_open = !st->menu_open;
        st->active_tab = (uint8_t)S9_MENU_TAB_HDR;
        st->tab_focus = false;
        if (!st->menu_open && st->lut_snapshot_valid) {
            st->lut_cancel_requested = true;
        }
        return true;
    }

    if (key == S9_KEY_BACK) {
        if (!st->menu_open) return false;
        bool was_lut = (st->active_tab == (uint8_t)S9_MENU_TAB_LUT);
        st->menu_open = false;
        st->active_tab = (uint8_t)S9_MENU_TAB_HDR;
        st->tab_focus = false;
        st->lut_preview_requested = false;
        if (was_lut && st->lut_snapshot_valid) {
            st->lut_cancel_requested = true;
        }
        return true;
    }

    if (key == S9_KEY_QUICK) {
        if (st->menu_open && st->active_tab == (uint8_t)S9_MENU_TAB_LUT) {
            /* Q inside LUT sidebar toggles favorite immediately (or rescans if root is empty) */
            if (g_crazy_lut.in_fav_view == 0U && g_crazy_lut.catalog.count == 0U) {
                st->lut_rescan_requested = true;
                return true;
            }
            key = S9_KEY_FAV_TOGGLE;
        } else {
            st->cfg.mode = (uint8_t)((st->cfg.mode + 1U) % 3U);
            st->dirty = true;
            return true;
        }
    }

    if (!st->menu_open) {
        return false;
    }

    if (key == S9_KEY_FAV_TOGGLE) {
        if (st->active_tab != (uint8_t)S9_MENU_TAB_LUT) return false;
        int32_t idx = -1;
        char rel[192];
        if (!lut_browser_get_row_target(st->lut_cursor, &idx, rel, sizeof(rel)) || rel[0] == '\0') {
            return false; /* Ignore [收藏], [OFF], and [目录] folders */
        }
        int delta = s9_crazy_lut_fav_toggle(&g_crazy_lut, rel);
        if (delta != 0) {
            st->lut_fav_save_requested = true;
            st->lut_status = (delta > 0) ? 4U : 5U; /* 4 = 已加入收藏, 5 = 已移出收藏 */
            if (g_crazy_lut.in_fav_view != 0U) {
                uint32_t new_total = lut_browser_total_rows();
                lut_browser_clamp_scroll(st, new_total);
                if (new_total > 0U) {
                    lut_browser_queue_preview_for_cursor(st);
                } else {
                    st->lut_preview_requested = false;
                }
            }
            return true;
        }
        return false;
    }

    if (key == S9_KEY_LUT_NATIVE) {
        if (!st->menu_open || st->active_tab != (uint8_t)S9_MENU_TAB_LUT) {
            return false; /* Strictly decoupled: LUT key does nothing in HDR menu */
        }
        int32_t idx = -1;
        char rel[192];
        if (lut_browser_get_row_target(st->lut_cursor, &idx, rel, sizeof(rel))) {
            st->lut_apply_ch = 0U;
            st->lut_apply_idx = idx;
            lut_copy_str(st->lut_apply_rel_path, sizeof(st->lut_apply_rel_path), rel);
            st->lut_commit_requested = true;
            st->lut_status = 1U;
            st->dirty = true;
        }
        st->lut_preview_requested = false;
        st->lut_snapshot_valid = false;
        st->lut_open_native_requested = true;
        st->menu_open = false;
        st->active_tab = (uint8_t)S9_MENU_TAB_HDR;
        st->tab_focus = false;
        return true;
    }

    /* Independent LUT Left Floating Sidebar — completely decoupled from HDR menu */
    if (st->active_tab == (uint8_t)S9_MENU_TAB_LUT) {
        uint32_t count = g_crazy_lut.catalog.count;
        uint32_t total_rows = lut_browser_total_rows();
        switch (key) {
            case S9_KEY_LEFT:
                st->lut_preview_requested = false;
                if (g_crazy_lut.in_fav_view != 0U) {
                    g_crazy_lut.in_fav_view = 0U;
                    st->lut_cursor = 0U; /* Land back on [★ 收藏] row at root */
                    st->lut_scroll = 0U;
                    return true;
                }
                if (g_crazy_lut.dir_depth > 0U) {
                    st->lut_dir_leave_requested = true;
                    return true;
                }
                return false; /* Never jump from LUT sidebar into HDR menu */
            case S9_KEY_UP:
                if (total_rows > 0U) {
                    st->lut_cursor = (uint16_t)((st->lut_cursor == 0U)
                                                ? (total_rows - 1U)
                                                : (st->lut_cursor - 1U));
                    lut_browser_clamp_scroll(st, total_rows);
                    lut_browser_queue_preview_for_cursor(st);
                }
                return true;
            case S9_KEY_DOWN:
                if (total_rows > 0U) {
                    st->lut_cursor = (uint16_t)((st->lut_cursor + 1U) % total_rows);
                    lut_browser_clamp_scroll(st, total_rows);
                    lut_browser_queue_preview_for_cursor(st);
                }
                return true;
            case S9_KEY_DIAL_L:
                if (total_rows > 1U) {
                    if (st->lut_cursor == 0U) {
                        st->lut_cursor = (uint16_t)(total_rows - 1U);
                    } else if (st->lut_cursor <= 10U) {
                        st->lut_cursor = 0U;
                    } else {
                        st->lut_cursor = (uint16_t)(st->lut_cursor - 10U);
                    }
                    lut_browser_clamp_scroll(st, total_rows);
                    lut_browser_queue_preview_for_cursor(st);
                }
                return true;
            case S9_KEY_DIAL_R:
                if (total_rows > 1U) {
                    if ((uint32_t)st->lut_cursor + 1U >= total_rows) {
                        st->lut_cursor = 0U;
                    } else if ((uint32_t)st->lut_cursor + 10U >= total_rows) {
                        st->lut_cursor = (uint16_t)(total_rows - 1U);
                    } else {
                        st->lut_cursor = (uint16_t)(st->lut_cursor + 10U);
                    }
                    lut_browser_clamp_scroll(st, total_rows);
                    lut_browser_queue_preview_for_cursor(st);
                }
                return true;
            case S9_KEY_RIGHT: {
                if (lut_browser_row_is_fav_folder(st->lut_cursor)) {
                    g_crazy_lut.in_fav_view = 1U;
                    st->lut_cursor = 0U;
                    st->lut_scroll = 0U;
                    if (g_crazy_lut.fav_count > 0U) {
                        lut_browser_queue_preview_for_cursor(st);
                    } else {
                        st->lut_preview_requested = false;
                    }
                    return true;
                }
                int32_t idx = lut_browser_row_to_entry_idx(st->lut_cursor);
                if (idx >= 0 && (uint32_t)idx < count && g_crazy_lut.catalog.entries != NULL &&
                    (g_crazy_lut.catalog.entries[idx].flags & S9_LUT_FLAG_DIR) != 0U) {
                    lut_copy_str(st->lut_dir_target, sizeof(st->lut_dir_target),
                                 g_crazy_lut.catalog.entries[idx].rel_path);
                    st->lut_dir_enter_requested = true;
                    st->lut_preview_requested = false;
                    return true;
                }
                if (total_rows > 1U) {
                    if ((uint32_t)st->lut_cursor + 1U >= total_rows) {
                        st->lut_cursor = 0U;
                    } else if ((uint32_t)st->lut_cursor + S9_LUT_VISIBLE_ROWS >= total_rows) {
                        st->lut_cursor = (uint16_t)(total_rows - 1U);
                    } else {
                        st->lut_cursor = (uint16_t)(st->lut_cursor + S9_LUT_VISIBLE_ROWS);
                    }
                    lut_browser_clamp_scroll(st, total_rows);
                    lut_browser_queue_preview_for_cursor(st);
                }
                return true;
            }
            case S9_KEY_OK: {
                if (lut_browser_row_is_fav_folder(st->lut_cursor)) {
                    g_crazy_lut.in_fav_view = 1U;
                    st->lut_cursor = 0U;
                    st->lut_scroll = 0U;
                    if (g_crazy_lut.fav_count > 0U) {
                        lut_browser_queue_preview_for_cursor(st);
                    } else {
                        st->lut_preview_requested = false;
                    }
                    return true;
                }
                if (total_rows == 0U) {
                    if (g_crazy_lut.in_fav_view != 0U) {
                        g_crazy_lut.in_fav_view = 0U;
                        st->lut_cursor = 0U;
                        st->lut_scroll = 0U;
                    } else if (g_crazy_lut.dir_depth > 0U) {
                        st->lut_dir_leave_requested = true;
                    } else {
                        st->lut_rescan_requested = true;
                    }
                    return true;
                }
                int32_t idx = lut_browser_row_to_entry_idx(st->lut_cursor);
                if (idx >= 0 && (uint32_t)idx < count && g_crazy_lut.catalog.entries != NULL &&
                    (g_crazy_lut.catalog.entries[idx].flags & S9_LUT_FLAG_DIR) != 0U) {
                    lut_copy_str(st->lut_dir_target, sizeof(st->lut_dir_target),
                                 g_crazy_lut.catalog.entries[idx].rel_path);
                    st->lut_dir_enter_requested = true;
                    st->lut_preview_requested = false;
                    return true;
                }
                char rel[192];
                if (!lut_browser_get_row_target(st->lut_cursor, &idx, rel, sizeof(rel))) {
                    return false;
                }
                /* Commit highlighted LUT or [OFF] and close sidebar back to shooting! */
                st->lut_apply_ch = 0U;
                st->lut_apply_idx = idx;
                lut_copy_str(st->lut_apply_rel_path, sizeof(st->lut_apply_rel_path), rel);
                st->lut_preview_requested = false;
                st->lut_commit_requested = true;
                st->lut_snapshot_valid = false;
                st->lut_status = 1U;
                st->menu_open = false;
                st->active_tab = (uint8_t)S9_MENU_TAB_HDR;
                st->tab_focus = false;
                st->dirty = true;
                return true;
            }
            default:
                return false;
        }
    }

    /* Pure 12-item HDR Menu (opened exclusively via DEL+Q / configured HDR wake key) */
    switch (key) {
        case S9_KEY_UP:
            st->cursor = (uint8_t)((st->cursor + S9_HDR_MENU_ITEM_COUNT - 1U) % S9_HDR_MENU_ITEM_COUNT);
            return true;
        case S9_KEY_DOWN:
            st->cursor = (uint8_t)((st->cursor + 1U) % S9_HDR_MENU_ITEM_COUNT);
            return true;
        case S9_KEY_LEFT:
        case S9_KEY_DIAL_L:
            if (st->cursor >= 11U) return false;
            cycle_item(&st->cfg, st->cursor, -1);
            st->dirty = true;
            return true;
        case S9_KEY_RIGHT:
        case S9_KEY_DIAL_R:
            if (st->cursor == 11U) return false;
            cycle_item(&st->cfg, st->cursor, +1);
            st->dirty = true;
            return true;
        case S9_KEY_OK:
            if (st->cursor == 11U) {
                if (st->busy != S9_HDR_FUSING) {
                    st->fuse_now_requested = true;
                    st->menu_open = false;
                }
                return true;
            }
            if (st->cursor == 2U) {
                /* SET on Row 2 (AUTO AEB LINK) triggers 2-step camera AEB register calibration! */
                st->cfg.auto_aeb = 1U;
                st->aeb_learn_requested = true;
                st->dirty = true;
                return true;
            }
            cycle_item(&st->cfg, st->cursor, +1);
            st->dirty = true;
            return true;
        default:
            return false;
    }
}

void s9_hdr_cfg_to_fuse_config(const s9_hdr_cfg_t *cfg, s9_fuse_config_t *out_fuse) {
    s9_fuse_config_default(out_fuse);
    if (!cfg || !out_fuse) return;

    out_fuse->output_format = S9_OUT_RW2_V8;
    out_fuse->rw2_tonemap = S9_TM_HIGHLIGHT_ROLLOFF;
    uint8_t sp = cfg->shoulder_pct;
    if (sp < 35U) sp = 35U;
    if (sp > 90U) sp = 90U;
    out_fuse->rw2_shoulder = (float)sp * 0.01f;

    if (cfg->deghost_level == 0U) out_fuse->deghost_strength = 0.0f;
    else if (cfg->deghost_level >= 2U) out_fuse->deghost_strength = 1.6f;
    else out_fuse->deghost_strength = 1.0f;

    if (cfg->align_pref == S9_HDR_ALIGN_GYRO) {
        out_fuse->align.mode = S9_ALIGN_GYRO_HINT;
        out_fuse->align.max_shift_px = 64;
    } else if (cfg->align_pref == S9_HDR_ALIGN_BLOCK) {
        out_fuse->align.mode = S9_ALIGN_BLOCK_MATCH;
        out_fuse->align.max_shift_px = 64;
    } else {
        out_fuse->align.mode = S9_ALIGN_NONE;
    }
    out_fuse->fast_fuse = (cfg->fast_fuse != 0U);
    out_fuse->align.fast_mode = out_fuse->fast_fuse;
}

bool s9_auto_hdr_should_trigger(const s9_hdr_cfg_t *cfg,
                                const s9_scene_meter_t *meter,
                                uint8_t *out_ev_step) {
    if (!cfg) return false;
    if (cfg->mode == S9_HDR_MODE_OFF) {
        if (out_ev_step) *out_ev_step = 0U;
        return false;
    }

    uint8_t step = (cfg->ev_step == S9_HDR_EV_AUTO) ? 2U : cfg->ev_step;
    if (cfg->mode == S9_HDR_MODE_ON) {
        if (cfg->ev_step == S9_HDR_EV_AUTO && meter) {
            if (meter->dynamic_range_ev >= 12.0f || meter->clipped_highlight_pct >= 8.0f) {
                step = 3U;
            } else if (meter->dynamic_range_ev >= 9.5f || meter->clipped_highlight_pct >= 2.5f) {
                step = 2U;
            } else {
                step = 1U;
            }
        }
        if (out_ev_step) *out_ev_step = step;
        return true;
    }

    /* S9_HDR_MODE_AUTO: trigger only on high-contrast scenes */
    if (!meter) {
        if (out_ev_step) *out_ev_step = 0U;
        return false;
    }
    bool high_contrast =
        (meter->clipped_highlight_pct >= 1.5f && meter->crushed_shadow_pct >= 3.0f) ||
        (meter->clipped_highlight_pct >= 4.0f) ||
        (meter->dynamic_range_ev >= 10.0f);

    if (!high_contrast) {
        if (out_ev_step) *out_ev_step = 0U;
        return false;
    }

    if (cfg->ev_step == S9_HDR_EV_AUTO) {
        if (meter->clipped_highlight_pct >= 8.0f || meter->dynamic_range_ev >= 12.5f) {
            step = 3U;
        } else if (meter->clipped_highlight_pct >= 3.0f || meter->dynamic_range_ev >= 11.0f) {
            step = 2U;
        } else {
            step = 1U;
        }
    }
    if (out_ev_step) *out_ev_step = step;
    return true;
}

int s9_hdr_cfg_save(s9_io_t *io, const s9_hdr_cfg_t *cfg) {
    if (!io || !cfg) return S9_ERR_INVALID_ARG;
    uint8_t rec[S9_CFG_RECORD_SIZE];
    memset(rec, 0, sizeof(rec));
    rec[0] = S9_CFG_MAGIC_0;
    rec[1] = S9_CFG_MAGIC_1;
    rec[2] = S9_CFG_MAGIC_2;
    rec[3] = S9_CFG_MAGIC_3;
    rec[4] = S9_CFG_VERSION;
    rec[5] = cfg->mode;
    rec[6] = cfg->ev_step;
    rec[7] = cfg->align_pref;
    rec[8] = cfg->save_originals;
    rec[9] = cfg->deghost_level;
    rec[10] = cfg->shoulder_pct;
    rec[11] = (uint8_t)(((cfg->wake_key <= 2U) ? cfg->wake_key : 0U) |
                        ((cfg->ultra_hdr == 1U) ? 0x08U : ((cfg->ultra_hdr >= 2U) ? 0x04U : 0x00U)) |
                        (cfg->keep_rw2 ? 0x00U : 0x10U) |
                        (cfg->raw14_en ? 0x00U : 0x20U) |
                        (cfg->fast_fuse ? 0x40U : 0x00U) |
                        (cfg->auto_aeb ? 0x00U : 0x80U));
    uint32_t crc = cfg_crc32(rec, 12U);
    cfg_wr32le(rec + 12U, crc);

    if (io->seek(io->ctx, 0, S9_SEEK_SET) != 0) return S9_ERR_IO;
    if (!s9_io_write_exact(io, rec, sizeof(rec))) return S9_ERR_IO;
    return S9_OK;
}

int s9_hdr_cfg_load(s9_io_t *io, s9_hdr_cfg_t *out_cfg) {
    if (!io || !out_cfg) return S9_ERR_INVALID_ARG;
    s9_hdr_cfg_default(out_cfg);

    uint8_t rec[S9_CFG_RECORD_SIZE];
    if (io->seek(io->ctx, 0, S9_SEEK_SET) != 0) return S9_ERR_IO;
    if (!s9_io_read_exact(io, rec, sizeof(rec))) return S9_ERR_FORMAT;

    if (rec[0] != S9_CFG_MAGIC_0 || rec[1] != S9_CFG_MAGIC_1 ||
        rec[2] != S9_CFG_MAGIC_2 || rec[3] != S9_CFG_MAGIC_3 ||
        rec[4] != S9_CFG_VERSION) {
        return S9_ERR_FORMAT;
    }
    uint32_t expected_crc = cfg_rd32le(rec + 12U);
    if (cfg_crc32(rec, 12U) != expected_crc) {
        return S9_ERR_FORMAT;
    }
    if (rec[5] > S9_HDR_MODE_ON || rec[6] > S9_HDR_EV_3 || rec[7] > S9_HDR_ALIGN_BLOCK) {
        return S9_ERR_FORMAT;
    }

    out_cfg->mode = rec[5];
    out_cfg->ev_step = rec[6];
    out_cfg->align_pref = rec[7];
    out_cfg->save_originals = rec[8] ? 1U : 0U;
    out_cfg->deghost_level = (rec[9] <= 2U) ? rec[9] : 1U;
    out_cfg->shoulder_pct = (rec[10] >= 35U && rec[10] <= 90U) ? rec[10] : 65U;
    out_cfg->wake_key = ((rec[11] & 0x03U) <= 2U) ? (rec[11] & 0x03U) : 0U;
    out_cfg->ultra_hdr = (rec[11] & 0x04U) ? 2U : ((rec[11] & 0x08U) ? 1U : 0U);
    out_cfg->keep_rw2 = (rec[11] & 0x10U) ? 0U : 1U;
    out_cfg->raw14_en = (rec[11] & 0x20U) ? 0U : 1U;
    out_cfg->fast_fuse = (rec[11] & 0x40U) ? 1U : 0U;
    out_cfg->auto_aeb = (rec[11] & 0x80U) ? 0U : 1U;
    return S9_OK;
}

static bool copy_str_checked(char *dst, size_t cap, const char *src) {
    size_t len = strlen(src);
    if (len + 1U > cap) return false;
    memcpy(dst, src, len + 1U);
    return true;
}

static const char *find_last_dot(const char *s) {
    const char *last = NULL;
    for (; *s != '\0'; ++s) {
        if (*s == '.') last = s;
    }
    return last;
}

static bool replace_extension(char *dst, size_t cap, const char *src, const char *new_ext) {
    const char *dot = find_last_dot(src);
    size_t base_len = dot ? (size_t)(dot - src) : strlen(src);
    size_t ext_len = strlen(new_ext);
    if (base_len + ext_len + 1U > cap) return false;
    memcpy(dst, src, base_len);
    memcpy(dst + base_len, new_ext, ext_len + 1U);
    return true;
}

int s9_hdr_plan_burst_cleanup(const char *const *rw2_paths,
                              const char *const *jpg_paths,
                              size_t frame_count,
                              size_t ref_index,
                              bool save_originals,
                              s9_burst_cleanup_plan_t *out_plan) {
    if (!rw2_paths || !out_plan || frame_count == 0 ||
        frame_count > S9_MAX_BRACKET_FRAMES || ref_index >= frame_count ||
        !rw2_paths[ref_index]) {
        return S9_ERR_INVALID_ARG;
    }

    memset(out_plan, 0, sizeof(*out_plan));

    if (!replace_extension(out_plan->temp_rw2_path, S9_HDR_PATH_MAX, rw2_paths[ref_index], ".TMP")) {
        return S9_ERR_RANGE;
    }

    if (save_originals) {
        /* Keep all original brackets; write fused output alongside as *_HDR.RW2 */
        if (!replace_extension(out_plan->final_rw2_path, S9_HDR_PATH_MAX, rw2_paths[ref_index], "_HDR.RW2")) {
            return S9_ERR_RANGE;
        }
        if (jpg_paths && jpg_paths[ref_index]) {
            if (!copy_str_checked(out_plan->kept_lut_jpg_path, S9_HDR_PATH_MAX, jpg_paths[ref_index])) {
                return S9_ERR_RANGE;
            }
        }
        out_plan->delete_count = 0U;
        return S9_OK;
    }

    /*
     * Clean mode (default):
     *   - Atomically replace the 0 EV ref .RW2 with the fused HDR V8 .RW2
     *   - Keep the 0 EV LUT-applied .JPG untouched (same DCF stem!)
     *   - Schedule all non-reference bracket .RW2 and .JPG files for deletion
     */
    if (!copy_str_checked(out_plan->final_rw2_path, S9_HDR_PATH_MAX, rw2_paths[ref_index])) {
        return S9_ERR_RANGE;
    }
    if (jpg_paths && jpg_paths[ref_index]) {
        if (!copy_str_checked(out_plan->kept_lut_jpg_path, S9_HDR_PATH_MAX, jpg_paths[ref_index])) {
            return S9_ERR_RANGE;
        }
    }

    for (size_t i = 0; i < frame_count; ++i) {
        if (i == ref_index) continue;
        if (rw2_paths[i]) {
            if (!copy_str_checked(out_plan->delete_paths[out_plan->delete_count++],
                                  S9_HDR_PATH_MAX, rw2_paths[i])) {
                return S9_ERR_RANGE;
            }
        }
        if (jpg_paths && jpg_paths[i]) {
            if (!copy_str_checked(out_plan->delete_paths[out_plan->delete_count++],
                                  S9_HDR_PATH_MAX, jpg_paths[i])) {
                return S9_ERR_RANGE;
            }
        }
    }

    return S9_OK;
}

int s9_hdr_select_bracket_trio(const double *candidate_evs,
                               size_t count,
                               uint8_t ev_step,
                               size_t out_idx[3],
                               double out_manual_ev[3],
                               bool *out_use_manual_ev) {
    if (!candidate_evs || !out_idx || !out_manual_ev || !out_use_manual_ev || count < 3U) {
        return S9_ERR_INVALID_ARG;
    }

    double min_ev = candidate_evs[0];
    double max_ev = candidate_evs[0];
    for (size_t i = 1U; i < count; ++i) {
        if (candidate_evs[i] < min_ev) min_ev = candidate_evs[i];
        if (candidate_evs[i] > max_ev) max_ev = candidate_evs[i];
    }

    /* Flat / missing EXIF EV (< 0.55 EV total span): manual-only fallback */
    if ((max_ev - min_ev) < 0.55) {
        double step = (ev_step == S9_HDR_EV_AUTO || ev_step > S9_HDR_EV_3)
                          ? 2.0
                          : (double)ev_step;
        out_idx[0] = count - 3U;
        out_idx[1] = count - 2U;
        out_idx[2] = count - 1U;
        out_manual_ev[0] = 0.0;
        out_manual_ev[1] = -step;
        out_manual_ev[2] = +step;
        *out_use_manual_ev = true;
        return S9_OK;
    }

    *out_use_manual_ev = false;
    out_manual_ev[0] = 0.0;
    out_manual_ev[1] = 0.0;
    out_manual_ev[2] = 0.0;

    if (count == 3U || ev_step == S9_HDR_EV_AUTO || ev_step > S9_HDR_EV_3) {
        out_idx[0] = count - 3U;
        out_idx[1] = count - 2U;
        out_idx[2] = count - 1U;
        return S9_OK;
    }

    /*
     * Multi-frame AEB burst (e.g. 5f*1EV or 7f*1EV) with explicit 3-shot EV spacing
     * (+/-1 EV, +/-2 EV, or +/-3 EV): find the median-EV anchor (0 EV) and pick the
     * distinct frames closest to (anchor, anchor - step, anchor + step).
     */
    double anchor_ev = 0.5 * (min_ev + max_ev);
    size_t idx0 = 0U;
    double best0 = fabs(candidate_evs[0] - anchor_ev);
    for (size_t i = 1U; i < count; ++i) {
        double d = fabs(candidate_evs[i] - anchor_ev);
        if (d < best0) {
            best0 = d;
            idx0 = i;
        }
    }
    anchor_ev = candidate_evs[idx0];
    double target_neg = anchor_ev - (double)ev_step;
    double target_pos = anchor_ev + (double)ev_step;

    size_t idx_neg = count;
    double best_neg = 1e9;
    for (size_t i = 0U; i < count; ++i) {
        if (i == idx0) continue;
        double d = fabs(candidate_evs[i] - target_neg);
        if (d < best_neg) {
            best_neg = d;
            idx_neg = i;
        }
    }

    size_t idx_pos = count;
    double best_pos = 1e9;
    for (size_t i = 0U; i < count; ++i) {
        if (i == idx0 || i == idx_neg) continue;
        double d = fabs(candidate_evs[i] - target_pos);
        if (d < best_pos) {
            best_pos = d;
            idx_pos = i;
        }
    }

    if (idx_neg >= count || idx_pos >= count) {
        out_idx[0] = count - 3U;
        out_idx[1] = count - 2U;
        out_idx[2] = count - 1U;
        return S9_OK;
    }

    out_idx[0] = idx0;
    out_idx[1] = idx_neg;
    out_idx[2] = idx_pos;
    return S9_OK;
}

bool s9_hdr_validate_bracket_evs(const double evs[3], uint8_t configured_ev_step) {
    (void)configured_ev_step;
    if (!evs) return false;
    double e0 = evs[0], e1 = evs[1], e2 = evs[2];
    if (e0 > e1) { double t = e0; e0 = e1; e1 = t; }
    if (e1 > e2) { double t = e1; e1 = e2; e2 = t; }
    if (e0 > e1) { double t = e0; e0 = e1; e1 = t; }

    double step_lo = e1 - e0;
    double step_hi = e2 - e1;
    double span    = e2 - e0;
    /* Minimum LUMIX AEB step is 1/3 EV (~0.33 EV -> span ~0.67 EV); max +/-3..4 EV */
    if (step_lo < 0.28 || step_hi < 0.28 || span < 0.56 || span > 9.0) {
        return false;
    }
    double max_step = (step_hi > step_lo) ? step_hi : step_lo;
    /* Reject asymmetric casual exposures (e.g. 1/60s, 1/125s, 1/500s -> steps 1.06 vs 2.00) */
    if (fabs(step_hi - step_lo) > (0.30 * max_step + 0.18)) {
        return false;
    }
    return true;
}

/* ---------------- Compact 5x7 Bitmap Font & ARGB8888 OSD Renderer ---------------- */

static void glyph_5x7(char ch, uint8_t rows[7]) {
    memset(rows, 0, 7);
    if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 'a' + 'A');
    switch (ch) {
        case 'A': { static const uint8_t g[7]={0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}; memcpy(rows,g,7); break; }
        case 'B': { static const uint8_t g[7]={0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}; memcpy(rows,g,7); break; }
        case 'C': { static const uint8_t g[7]={0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}; memcpy(rows,g,7); break; }
        case 'D': { static const uint8_t g[7]={0x1C,0x12,0x11,0x11,0x11,0x12,0x1C}; memcpy(rows,g,7); break; }
        case 'E': { static const uint8_t g[7]={0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}; memcpy(rows,g,7); break; }
        case 'F': { static const uint8_t g[7]={0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}; memcpy(rows,g,7); break; }
        case 'G': { static const uint8_t g[7]={0x0E,0x11,0x10,0x17,0x11,0x11,0x0E}; memcpy(rows,g,7); break; }
        case 'H': { static const uint8_t g[7]={0x11,0x11,0x11,0x1F,0x11,0x11,0x11}; memcpy(rows,g,7); break; }
        case 'I': { static const uint8_t g[7]={0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}; memcpy(rows,g,7); break; }
        case 'J': { static const uint8_t g[7]={0x07,0x02,0x02,0x02,0x12,0x12,0x0C}; memcpy(rows,g,7); break; }
        case 'K': { static const uint8_t g[7]={0x11,0x12,0x14,0x18,0x14,0x12,0x11}; memcpy(rows,g,7); break; }
        case 'L': { static const uint8_t g[7]={0x10,0x10,0x10,0x10,0x10,0x10,0x1F}; memcpy(rows,g,7); break; }
        case 'M': { static const uint8_t g[7]={0x11,0x1B,0x15,0x15,0x11,0x11,0x11}; memcpy(rows,g,7); break; }
        case 'N': { static const uint8_t g[7]={0x11,0x19,0x15,0x13,0x11,0x11,0x11}; memcpy(rows,g,7); break; }
        case 'O': { static const uint8_t g[7]={0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}; memcpy(rows,g,7); break; }
        case 'P': { static const uint8_t g[7]={0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}; memcpy(rows,g,7); break; }
        case 'Q': { static const uint8_t g[7]={0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}; memcpy(rows,g,7); break; }
        case 'R': { static const uint8_t g[7]={0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}; memcpy(rows,g,7); break; }
        case 'S': { static const uint8_t g[7]={0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}; memcpy(rows,g,7); break; }
        case 'T': { static const uint8_t g[7]={0x1F,0x04,0x04,0x04,0x04,0x04,0x04}; memcpy(rows,g,7); break; }
        case 'U': { static const uint8_t g[7]={0x11,0x11,0x11,0x11,0x11,0x11,0x0E}; memcpy(rows,g,7); break; }
        case 'V': { static const uint8_t g[7]={0x11,0x11,0x11,0x11,0x11,0x0A,0x04}; memcpy(rows,g,7); break; }
        case 'W': { static const uint8_t g[7]={0x11,0x11,0x11,0x15,0x15,0x1B,0x11}; memcpy(rows,g,7); break; }
        case 'X': { static const uint8_t g[7]={0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}; memcpy(rows,g,7); break; }
        case 'Y': { static const uint8_t g[7]={0x11,0x11,0x0A,0x04,0x04,0x04,0x04}; memcpy(rows,g,7); break; }
        case 'Z': { static const uint8_t g[7]={0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}; memcpy(rows,g,7); break; }
        case '0': { static const uint8_t g[7]={0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}; memcpy(rows,g,7); break; }
        case '1': { static const uint8_t g[7]={0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}; memcpy(rows,g,7); break; }
        case '2': { static const uint8_t g[7]={0x0E,0x11,0x01,0x06,0x08,0x10,0x1F}; memcpy(rows,g,7); break; }
        case '3': { static const uint8_t g[7]={0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E}; memcpy(rows,g,7); break; }
        case '4': { static const uint8_t g[7]={0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}; memcpy(rows,g,7); break; }
        case '5': { static const uint8_t g[7]={0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}; memcpy(rows,g,7); break; }
        case '6': { static const uint8_t g[7]={0x0E,0x10,0x1E,0x11,0x11,0x11,0x0E}; memcpy(rows,g,7); break; }
        case '7': { static const uint8_t g[7]={0x1F,0x01,0x02,0x04,0x08,0x08,0x08}; memcpy(rows,g,7); break; }
        case '8': { static const uint8_t g[7]={0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}; memcpy(rows,g,7); break; }
        case '9': { static const uint8_t g[7]={0x0E,0x11,0x11,0x0F,0x01,0x01,0x0E}; memcpy(rows,g,7); break; }
        case '+': { static const uint8_t g[7]={0x00,0x04,0x04,0x1F,0x04,0x04,0x00}; memcpy(rows,g,7); break; }
        case '-': { static const uint8_t g[7]={0x00,0x00,0x00,0x1F,0x00,0x00,0x00}; memcpy(rows,g,7); break; }
        case '*': { static const uint8_t g[7]={0x00,0x15,0x0E,0x1F,0x0E,0x15,0x00}; memcpy(rows,g,7); break; }
        case '/': { static const uint8_t g[7]={0x01,0x02,0x02,0x04,0x08,0x08,0x10}; memcpy(rows,g,7); break; }
        case ':': { static const uint8_t g[7]={0x00,0x04,0x04,0x00,0x04,0x04,0x00}; memcpy(rows,g,7); break; }
        case '.': { static const uint8_t g[7]={0x00,0x00,0x00,0x00,0x00,0x0C,0x0C}; memcpy(rows,g,7); break; }
        case ',': { static const uint8_t g[7]={0x00,0x00,0x00,0x00,0x04,0x04,0x08}; memcpy(rows,g,7); break; }
        case '!': { static const uint8_t g[7]={0x04,0x04,0x04,0x04,0x04,0x00,0x04}; memcpy(rows,g,7); break; }
        case '%': { static const uint8_t g[7]={0x19,0x1A,0x02,0x04,0x08,0x0B,0x13}; memcpy(rows,g,7); break; }
        case '<': { static const uint8_t g[7]={0x02,0x04,0x08,0x10,0x08,0x04,0x02}; memcpy(rows,g,7); break; }
        case '>': { static const uint8_t g[7]={0x10,0x08,0x04,0x02,0x04,0x08,0x10}; memcpy(rows,g,7); break; }
        case '(': { static const uint8_t g[7]={0x02,0x04,0x08,0x08,0x08,0x04,0x02}; memcpy(rows,g,7); break; }
        case ')': { static const uint8_t g[7]={0x08,0x04,0x02,0x02,0x02,0x04,0x08}; memcpy(rows,g,7); break; }
        case '[': { static const uint8_t g[7]={0x0E,0x08,0x08,0x08,0x08,0x08,0x0E}; memcpy(rows,g,7); break; }
        case ']': { static const uint8_t g[7]={0x0E,0x02,0x02,0x02,0x02,0x02,0x0E}; memcpy(rows,g,7); break; }
        case '_': { static const uint8_t g[7]={0x00,0x00,0x00,0x00,0x00,0x00,0x1F}; memcpy(rows,g,7); break; }
        default: break;
    }
}

static size_t str_append(char *dst, size_t cap, size_t pos, const char *s) {
    if (!s || pos + 1U >= cap) return pos;
    while (*s != '\0' && pos + 1U < cap) {
        dst[pos++] = *s++;
    }
    dst[pos] = '\0';
    return pos;
}

static size_t str_append_u32(char *dst, size_t cap, size_t pos, uint32_t v) {
    char tmp[12];
    size_t n = 0U;
    if (v == 0U) {
        tmp[n++] = '0';
    } else {
        while (v > 0U && n < sizeof(tmp)) {
            tmp[n++] = (char)('0' + (v % 10U));
            v /= 10U;
        }
    }
    while (n > 0U && pos + 1U < cap) {
        dst[pos++] = tmp[--n];
    }
    if (cap > 0U) dst[pos] = '\0';
    return pos;
}

static size_t str_append_pad4(char *dst, size_t cap, size_t pos, uint32_t v) {
    if (pos + 5U > cap) return pos;
    dst[pos++] = (char)('0' + ((v / 1000U) % 10U));
    dst[pos++] = (char)('0' + ((v / 100U) % 10U));
    dst[pos++] = (char)('0' + ((v / 10U) % 10U));
    dst[pos++] = (char)('0' + (v % 10U));
    dst[pos] = '\0';
    return pos;
}

static void osd_fill_rect(uint32_t *fb, uint32_t w, uint32_t h,
                          uint32_t x0, uint32_t y0, uint32_t rw, uint32_t rh, uint32_t argb) {
    uint32_t x1 = (x0 + rw > w) ? w : (x0 + rw);
    uint32_t y1 = (y0 + rh > h) ? h : (y0 + rh);
    for (uint32_t y = y0; y < y1; ++y) {
        uint32_t *row = fb + (size_t)y * (size_t)w;
        for (uint32_t x = x0; x < x1; ++x) {
            row[x] = argb;
        }
    }
}

static const uint8_t *g_ext_font_glyphs = NULL;
static uint16_t       g_ext_font_first  = 0U;
static uint32_t       g_ext_font_count  = 0U;
static uint16_t       g_ext_font_dim    = 0U; /* 16 (S9FT v1) or 24 (S9FT v2 native) */
static uint16_t       g_ext_font_stride = 0U; /* 32 bytes (16x16) or 72 bytes (24x24) */

void s9_hdr_osd_set_ext_font(const void *font_bin, size_t font_bytes) {
    g_ext_font_glyphs = NULL;
    g_ext_font_first  = 0U;
    g_ext_font_count  = 0U;
    g_ext_font_dim    = 0U;
    g_ext_font_stride = 0U;
    if (!font_bin || font_bytes < 16U) return;
    const uint8_t *b = (const uint8_t *)font_bin;
    if (b[0] != 'S' || b[1] != '9' || b[2] != 'F' || b[3] != 'T') return;
    uint16_t ver = (uint16_t)b[4] | ((uint16_t)b[5] << 8);
    uint16_t gw  = (uint16_t)b[6] | ((uint16_t)b[7] << 8);
    uint16_t gh  = (uint16_t)b[8] | ((uint16_t)b[9] << 8);
    uint16_t fcp = (uint16_t)b[10] | ((uint16_t)b[11] << 8);
    uint32_t cnt = (uint32_t)b[12] | ((uint32_t)b[13] << 8) |
                   ((uint32_t)b[14] << 16) | ((uint32_t)b[15] << 24);
    uint16_t stride = 0U;
    if (ver == 1U && gw == 16U && gh == 16U) stride = 32U;
    else if (ver == 2U && gw == 24U && gh == 24U) stride = 72U;
    else return;
    if (cnt == 0U || font_bytes < 16U + (size_t)cnt * (size_t)stride) return;
    g_ext_font_glyphs = b + 16U;
    g_ext_font_first  = fcp;
    g_ext_font_count  = cnt;
    g_ext_font_dim    = gw;
    g_ext_font_stride = stride;
}

static const s9_cjk18_glyph_t *lookup_cjk18(uint16_t cp) {
    uint32_t lo = 0U, hi = S9_CJK18_COUNT;
    while (lo < hi) {
        uint32_t mid = lo + ((hi - lo) >> 1);
        uint16_t mcp = k_s9_cjk18[mid].cp;
        if (mcp == cp) return &k_s9_cjk18[mid];
        if (mcp < cp) lo = mid + 1U;
        else          hi = mid;
    }
    return NULL;
}

static char normalize_cjk_punct(uint16_t cp) {
    if (cp >= 0xFF01U && cp <= 0xFF5EU) return (char)(cp - 0xFF01U + 0x21U);
    switch (cp) {
        case 0x3000U: return ' ';
        case 0x3001U: return ',';
        case 0x3002U: return '.';
        case 0x3010U: return '[';
        case 0x3011U: return ']';
        case 0x2014U: return '-';
        default: return 0;
    }
}

static void osd_draw_ascii_glyph(uint32_t *fb, uint32_t w, uint32_t h,
                                 uint32_t cx, uint32_t y0, uint32_t scale,
                                 char ch, uint32_t col) {
    uint8_t rows[7];
    glyph_5x7(ch, rows);
    for (uint32_t ry = 0; ry < 7U; ++ry) {
        for (uint32_t rx = 0; rx < 5U; ++rx) {
            if ((rows[ry] >> (4U - rx)) & 1U) {
                osd_fill_rect(fb, w, h, cx + rx * scale, y0 + ry * scale, scale, scale, col);
            }
        }
    }
}

static void osd_draw_cjk24_from_ext(uint32_t *fb, uint32_t w, uint32_t h,
                                    uint32_t cx, uint32_t gy0,
                                    const uint8_t *g24, uint32_t out_dim, uint32_t col) {
    for (uint32_t dy = 0U; dy < out_dim; ++dy) {
        uint32_t py = gy0 + dy;
        if (py >= h) break;
        uint32_t sy = (out_dim == 24U) ? dy : ((dy * 24U) / out_dim);
        const uint8_t *rb = g24 + sy * 3U;
        uint32_t mask = (uint32_t)rb[0] | ((uint32_t)rb[1] << 8) | ((uint32_t)rb[2] << 16);
        uint32_t *dst_row = fb + (size_t)py * (size_t)w;
        for (uint32_t dx = 0U; dx < out_dim; ++dx) {
            uint32_t sx = (out_dim == 24U) ? dx : ((dx * 24U) / out_dim);
            if (((mask >> sx) & 1U) != 0U && cx + dx < w) {
                dst_row[cx + dx] = col;
            }
        }
    }
}

static void osd_draw_cjk18_scaled(uint32_t *fb, uint32_t w, uint32_t h,
                                  uint32_t cx, uint32_t gy0,
                                  const s9_cjk18_glyph_t *gl, uint32_t out_dim, uint32_t col) {
    for (uint32_t dy = 0U; dy < out_dim; ++dy) {
        uint32_t py = gy0 + dy;
        if (py >= h) break;
        uint32_t sy = (out_dim == 18U) ? dy : ((dy * 18U) / out_dim);
        const uint8_t *rb = &gl->rows[sy * 3U];
        uint32_t mask = (uint32_t)rb[0] | ((uint32_t)rb[1] << 8) | ((uint32_t)rb[2] << 16);
        uint32_t *dst_row = fb + (size_t)py * (size_t)w;
        for (uint32_t dx = 0U; dx < out_dim; ++dx) {
            uint32_t sx = (out_dim == 18U) ? dx : ((dx * 18U) / out_dim);
            if (((mask >> sx) & 1U) != 0U && cx + dx < w) {
                dst_row[cx + dx] = col;
            }
        }
    }
}

static void osd_draw_text(uint32_t *fb, uint32_t w, uint32_t h,
                          uint32_t x0, uint32_t y0, uint32_t scale,
                          const char *text, uint32_t col) {
    uint32_t cx = x0;
    uint32_t target_cjk = (scale >= 3U) ? 24U : 18U;
    uint32_t cjk_adv    = (scale >= 3U) ? 25U : 19U;
    const uint8_t *p = (const uint8_t *)text;
    while (p && *p != 0U) {
        if ((*p & 0x80U) == 0U) {
            osd_draw_ascii_glyph(fb, w, h, cx, y0, scale, (char)*p, col);
            cx += 6U * scale;
            p += 1;
        } else if ((*p & 0xF0U) == 0xE0U && p[1] != 0U && p[2] != 0U) {
            uint16_t cp = (uint16_t)(((uint32_t)(p[0] & 0x0FU) << 12) |
                                     ((uint32_t)(p[1] & 0x3FU) << 6) |
                                      (uint32_t)(p[2] & 0x3FU));
            uint32_t gy0 = (y0 >= 2U) ? (y0 - 2U) : 0U;
            bool in_ext = (g_ext_font_glyphs != NULL &&
                           cp >= g_ext_font_first &&
                           (uint32_t)(cp - g_ext_font_first) < g_ext_font_count);
            if (cp == 0x2605U) {
                /* Crisp 5-point star glyph '★' for Favorites */
                static const uint8_t star7[7] = { 0x04, 0x04, 0x1F, 0x0E, 0x0E, 0x1B, 0x11 };
                for (uint32_t ry = 0U; ry < 7U; ++ry) {
                    for (uint32_t rx = 0U; rx < 5U; ++rx) {
                        if ((star7[ry] >> (4U - rx)) & 1U) {
                            osd_fill_rect(fb, w, h, cx + rx * scale, y0 + ry * scale, scale, scale, col);
                        }
                    }
                }
                cx += 6U * scale;
            } else if (scale >= 3U && in_ext && g_ext_font_dim == 24U) {
                /* Razor-sharp native 24x24 YaHei glyph from S9FONT.BIN! */
                const uint8_t *g24 = g_ext_font_glyphs + (size_t)(cp - g_ext_font_first) * 72U;
                osd_draw_cjk24_from_ext(fb, w, h, cx, gy0, g24, 24U, col);
                cx += cjk_adv;
            } else {
                const s9_cjk18_glyph_t *gl = lookup_cjk18(cp);
                if (gl) {
                    osd_draw_cjk18_scaled(fb, w, h, cx, gy0, gl, target_cjk, col);
                    cx += cjk_adv;
                } else if (in_ext && g_ext_font_dim == 24U) {
                    const uint8_t *g24 = g_ext_font_glyphs + (size_t)(cp - g_ext_font_first) * 72U;
                    osd_draw_cjk24_from_ext(fb, w, h, cx, gy0, g24, target_cjk, col);
                    cx += cjk_adv;
                } else if (in_ext && g_ext_font_dim == 16U) {
                    const uint8_t *g16 = g_ext_font_glyphs + (size_t)(cp - g_ext_font_first) * 32U;
                    for (uint32_t dy = 0U; dy < target_cjk; ++dy) {
                        uint32_t py = gy0 + dy;
                        if (py >= h) break;
                        uint32_t sy = (dy * 16U) / target_cjk;
                        uint32_t mask = (uint32_t)g16[sy * 2U] | ((uint32_t)g16[sy * 2U + 1U] << 8);
                        uint32_t *dst_row = fb + (size_t)py * (size_t)w;
                        for (uint32_t dx = 0U; dx < target_cjk; ++dx) {
                            uint32_t sx = (dx * 16U) / target_cjk;
                            if (((mask >> sx) & 1U) != 0U && cx + dx < w) {
                                dst_row[cx + dx] = col;
                            }
                        }
                    }
                    cx += cjk_adv;
                } else {
                    char norm = normalize_cjk_punct(cp);
                    if (norm != 0) {
                        osd_draw_ascii_glyph(fb, w, h, cx, y0, scale, norm, col);
                        cx += 6U * scale;
                    } else {
                        osd_fill_rect(fb, w, h, cx + 2U, y0, target_cjk - 4U, target_cjk - 4U, col);
                        osd_fill_rect(fb, w, h, cx + 4U, y0 + 2U, target_cjk - 8U, target_cjk - 8U,
                                      S9_OSD_RGBA(0x14, 0x18, 0x20, 0xFF));
                        cx += cjk_adv;
                    }
                }
            }
            p += 3;
        } else if ((*p & 0xE0U) == 0xC0U && p[1] != 0U) {
            p += 2;
        } else if ((*p & 0xF8U) == 0xF0U && p[1] != 0U && p[2] != 0U && p[3] != 0U) {
            p += 4;
        } else {
            p += 1;
        }
    }
}

/* Draw 7-stop [-3..-1, 0, +1..+3] 3-shot EV spacing bar on Row 1 (ABGR8888) */
static void osd_draw_ev_ruler(uint32_t *fb, uint32_t w, uint32_t h,
                              uint32_t x0, uint32_t y0,
                              uint8_t ev_step, bool sel, bool enabled) {
    uint32_t base_col = sel ? S9_OSD_RGBA(0x5A, 0x3E, 0x00, 0xFF)
                            : S9_OSD_RGBA(0x42, 0x4A, 0x58, 0xFF);
    uint32_t hit_col  = !enabled ? S9_OSD_RGBA(0x7D, 0x85, 0x94, 0xFF)
                      : (sel     ? S9_OSD_RGBA(0x10, 0x12, 0x14, 0xFF)
                                 : S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
    uint8_t step = (ev_step == S9_HDR_EV_AUTO || ev_step > S9_HDR_EV_3) ? 2U : ev_step;

    osd_fill_rect(fb, w, h, x0, y0 + 8U, 98U, 2U, base_col);
    for (int s = -3; s <= 3; ++s) {
        uint32_t tx = x0 + (uint32_t)(s + 3) * 16U;
        bool active = (s == 0) || (s == -(int)step) || (s == (int)step);
        if (ev_step == S9_HDR_EV_AUTO && (s == -1 || s == 1)) {
            osd_fill_rect(fb, w, h, tx, y0 + 5U, 3U, 8U, hit_col);
        } else if (active) {
            osd_fill_rect(fb, w, h, tx - 1U, y0 + 2U, 5U, 14U, hit_col);
        } else {
            osd_fill_rect(fb, w, h, tx, y0 + 6U, 2U, 6U, base_col);
        }
    }
}

static void osd_draw_single_prog_row(uint32_t *fb, uint32_t w, uint32_t h,
                                     uint32_t bx, uint32_t ry,
                                     const char *label, uint8_t pct) {
    if (pct > 100U) pct = 100U;
    char pct_str[8];
    size_t pp = str_append_u32(pct_str, sizeof(pct_str), 0U, (uint32_t)pct);
    (void)str_append(pct_str, sizeof(pct_str), pp, "%");

    uint32_t lbl_col = (pct >= 100U) ? S9_OSD_RGBA(0x5C, 0xE0, 0x92, 0xFF)
                                     : S9_OSD_RGBA(0xFF, 0xD1, 0x66, 0xFF);
    osd_draw_text(fb, w, h, bx + 10U, ry, 2U, label, lbl_col);
    uint32_t px_txt = bx + 196U - (uint32_t)strlen(pct_str) * 12U;
    osd_draw_text(fb, w, h, px_txt, ry, 2U, pct_str, S9_OSD_RGBA(0xFF, 0xFF, 0xFF, 0xFF));

    /* Track + filled bar (186 x 7 px) */
    uint32_t bar_x = bx + 10U;
    uint32_t bar_y = ry + 17U;
    uint32_t bar_w = 186U;
    osd_fill_rect(fb, w, h, bar_x, bar_y, bar_w, 7U, S9_OSD_RGBA(0x2A, 0x30, 0x3C, 0xFF));
    uint32_t fill_w = (bar_w * (uint32_t)pct) / 100U;
    if (fill_w > 0U) {
        uint32_t fill_col = (pct >= 100U) ? S9_OSD_RGBA(0x28, 0xB4, 0x63, 0xFF)
                                          : S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF);
        osd_fill_rect(fb, w, h, bar_x, bar_y, fill_w, 7U, fill_col);
    }
}

static void osd_draw_hud_pill_inner(uint32_t *argb_fb,
                                    uint32_t width,
                                    uint32_t height,
                                    const s9_hdr_menu_state_t *st) {
    static const char *const ev_short[4] = {"AUTO", "+-1", "+-2", "+-3"};
    const uint32_t card_x = width - 224U;
    const uint32_t hud_y  = 60U; /* Shifted down by 1 card height (+42 px) to clear native top-right viewfinder icons */
    /* Clear full 212x74 top-right HUD region [56..130) */
    osd_fill_rect(argb_fb, width, height, card_x, hud_y - 4U, 212U, 74U, 0x00000000U);

    if (st->cfg.mode == S9_HDR_MODE_OFF && st->busy == S9_HDR_IDLE && !st->menu_open) {
        return;
    }

    if (st->busy == S9_HDR_FUSING) {
        bool has_rw2 = (st->rw2_active != 0U);
        bool has_jpg = (st->jpg_active != 0U);
        if (has_rw2 && has_jpg) {
            osd_fill_rect(argb_fb, width, height, card_x, hud_y, 206U, 70U, S9_OSD_RGBA(0x14, 0x18, 0x20, 0xEA));
            osd_fill_rect(argb_fb, width, height, card_x, hud_y, 4U,   70U, S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
            osd_draw_single_prog_row(argb_fb, width, height, card_x, hud_y + 5U,  "RW2 HDR", st->rw2_pct);
            osd_draw_single_prog_row(argb_fb, width, height, card_x, hud_y + 37U, "JPG HDR", st->jpg_pct);
            return;
        }
        const char *single_lbl = has_jpg ? "JPG HDR" : (has_rw2 ? "RW2 HDR" : "HDR");
        uint8_t single_pct = has_jpg ? st->jpg_pct : (has_rw2 ? st->rw2_pct : st->progress_pct);
        osd_fill_rect(argb_fb, width, height, card_x, hud_y, 206U, 40U, S9_OSD_RGBA(0x14, 0x18, 0x20, 0xEA));
        osd_fill_rect(argb_fb, width, height, card_x, hud_y, 4U,   40U, S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
        osd_draw_single_prog_row(argb_fb, width, height, card_x, hud_y + 6U, single_lbl, single_pct);
        return;
    }

    uint32_t bx = width - 176U;
    char badge[32];
    size_t bp = 0U;
    badge[0] = '\0';
    uint32_t bg = S9_OSD_RGBA(0x18, 0x1B, 0x20, 0xCC);
    uint32_t fg = S9_OSD_RGBA(0xFF, 0xFF, 0xFF, 0xFF);
    if (st->busy == S9_HDR_DONE) {
        (void)str_append(badge, sizeof(badge), bp, "合成完成");
        bg = S9_OSD_RGBA(0x1E, 0x7A, 0x46, 0xDD);
    } else if (st->busy == S9_HDR_CLEAN_WARN) {
        (void)str_append(badge, sizeof(badge), bp, "清理异常");
        bg = S9_OSD_RGBA(0xB8, 0x72, 0x10, 0xDD);
    } else if (st->busy == S9_HDR_ERROR) {
        (void)str_append(badge, sizeof(badge), bp, "合成失败");
        bg = S9_OSD_RGBA(0xB8, 0x26, 0x2E, 0xDD);
    } else if (st->cfg_save_failed != 0U) {
        (void)str_append(badge, sizeof(badge), bp, "保存失败");
        bg = S9_OSD_RGBA(0xB8, 0x26, 0x2E, 0xDD);
    } else if (st->cfg.mode == S9_HDR_MODE_OFF) {
        (void)str_append(badge, sizeof(badge), bp, st->cfg.raw14_en ? "14B RAW" : "HDR 关闭");
        fg = st->cfg.raw14_en ? S9_OSD_RGBA(0x5C, 0xE0, 0x92, 0xFF)
                              : S9_OSD_RGBA(0x9A, 0xA3, 0xB2, 0xFF);
    } else if (st->cfg.mode == S9_HDR_MODE_AUTO) {
        bp = str_append(badge, sizeof(badge), bp, "HDR A ");
        (void)str_append(badge, sizeof(badge), bp, ev_short[st->cfg.ev_step % 4U]);
        fg = st->auto_triggered ? S9_OSD_RGBA(0xFF, 0xCC, 0x33, 0xFF)
                                : S9_OSD_RGBA(0xE8, 0xEC, 0xF2, 0xFF);
    } else {
        bp = str_append(badge, sizeof(badge), bp, "HDR ");
        (void)str_append(badge, sizeof(badge), bp, ev_short[st->cfg.ev_step % 4U]);
        fg = S9_OSD_RGBA(0xFF, 0xCC, 0x33, 0xFF);
    }
    osd_fill_rect(argb_fb, width, height, bx, hud_y, 158U, 30U, bg);
    osd_fill_rect(argb_fb, width, height, bx, hud_y, 4U,   30U, S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
    osd_draw_text(argb_fb, width, height, bx + 14U, hud_y + 8U, 2U, badge, fg);
}

void s9_hdr_osd_render_hud_only(uint32_t *argb_fb,
                                uint32_t width,
                                uint32_t height,
                                const s9_hdr_menu_state_t *st,
                                uint32_t *out_dirty_y0,
                                uint32_t *out_dirty_y1) {
    if (!argb_fb || !st || width < 320U || height < 240U) return;
    osd_draw_hud_pill_inner(argb_fb, width, height, st);
    if (out_dirty_y0) *out_dirty_y0 = 56U;
    if (out_dirty_y1) *out_dirty_y1 = 130U;
}

/* UTF-8 boundary-safe width-aware truncator: max_cols is in ASCII-char units (CJK = 1.5 -> 2 units) */
static size_t str_append_trunc(char *dst, size_t cap, size_t pos, const char *src, size_t max_cols) {
    if (!dst || !src || cap == 0U || pos + 1U >= cap) return pos;
    size_t cols = 0U;
    const uint8_t *p = (const uint8_t *)src;
    while (*p != 0U) {
        size_t clen = 1U;
        size_t cwidth = 1U;
        if ((*p & 0x80U) == 0U) {
            clen = 1U; cwidth = 1U;
        } else if ((*p & 0xE0U) == 0xC0U && p[1] != 0U) {
            clen = 2U; cwidth = 1U;
        } else if ((*p & 0xF0U) == 0xE0U && p[1] != 0U && p[2] != 0U) {
            clen = 3U; cwidth = 2U;
        } else if ((*p & 0xF8U) == 0xF0U && p[1] != 0U && p[2] != 0U && p[3] != 0U) {
            clen = 4U; cwidth = 2U;
        } else {
            p += 1U;
            continue;
        }
        if (cols + cwidth > max_cols || pos + clen >= cap) break;
        for (size_t i = 0U; i < clen; ++i) dst[pos++] = (char)p[i];
        cols += cwidth;
        p += clen;
    }
    dst[pos] = '\0';
    return pos;
}

static void format_leaf_display_name(char *dst, size_t cap, const char *rel_path) {
    if (!dst || cap == 0U) return;
    dst[0] = '\0';
    if (!rel_path) return;
    const char *leaf = rel_path;
    for (const char *p = rel_path; *p != '\0'; ++p) {
        if (*p == '\\' || *p == '/') leaf = p + 1;
    }
    size_t len = strlen(leaf);
    for (size_t i = len; i > 0U; --i) {
        if (leaf[i - 1U] == '.') {
            len = i - 1U;
            break;
        }
    }
    if (len >= cap) len = cap - 1U;
    memcpy(dst, leaf, len);
    dst[len] = '\0';
}

static void osd_render_lut_left_sidebar(uint32_t *argb_fb,
                                        uint32_t width,
                                        uint32_t height,
                                        const s9_hdr_menu_state_t *st) {
    /*
     * Large-Font Left Floating Translucent Sidebar (24x24 native CJK + scale=3 ASCII):
     *   - Left panel: x = 16..440 (w = 424, ~44% width), y = 20..620 (h = 600)
     *   - Right area: x = 440..960 (w = 520, ~54% full-height screen): 100% transparent 60fps Live View!
     *   - 8 large, razor-sharp visible rows (48px tall each) + virtual top [★ 收藏] folder.
     */
    const uint32_t bx = 16U;
    const uint32_t bw = 424U;
    const uint32_t by = 20U;
    const uint32_t bh = (height > 40U) ? (height - 40U) : height; /* 600 on 960x640 */

    const bool in_fav  = (g_crazy_lut.in_fav_view != 0U);
    const bool is_root = (!in_fav && g_crazy_lut.dir_depth == 0U);
    const uint32_t count = in_fav ? (uint32_t)g_crazy_lut.fav_count : g_crazy_lut.catalog.count;
    const uint32_t total_rows = lut_browser_total_rows();
    const s9_crazy_lut_channel_t *ch = &g_crazy_lut.ch[0];

    /* LUMIX amber top accent bar (4px) + sleek translucent obsidian glass body */
    osd_fill_rect(argb_fb, width, height, bx, by, bw, 4U, S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
    osd_fill_rect(argb_fb, width, height, bx, by + 4U, bw, bh - 4U, S9_OSD_RGBA(0x0E, 0x11, 0x17, 0xB6));

    /* Header line 1 (y = by + 12, scale=3 / 24px CJK): Breadcrumb + [cur/tot] */
    {
        char hdr[64];
        size_t hp = 0U;
        hdr[0] = '\0';
        if (in_fav) {
            (void)str_append(hdr, sizeof(hdr), hp, "★ 收藏夹");
        } else {
            hp = str_append(hdr, sizeof(hdr), hp, "LUTS");
            if (g_crazy_lut.cur_dir[0] != '\0') {
                hp = str_append(hdr, sizeof(hdr), hp, "/");
                (void)str_append_trunc(hdr, sizeof(hdr), hp, g_crazy_lut.cur_dir, 10U);
                for (size_t k = 0U; hdr[k] != '\0'; ++k) {
                    if (hdr[k] == '\\') hdr[k] = '/';
                }
            }
        }
        osd_draw_text(argb_fb, width, height, bx + 14U, by + 14U, 3U, hdr,
                      in_fav ? S9_OSD_RGBA(0xFF, 0xD1, 0x66, 0xFF)
                             : S9_OSD_RGBA(0xFF, 0xFF, 0xFF, 0xFF));
    }
    {
        char cnt_str[24];
        size_t cp = 0U;
        cnt_str[0] = '\0';
        uint32_t disp_cur = 0U;
        if (total_rows > 0U) {
            if (is_root) {
                disp_cur = (st->lut_cursor >= 2U) ? ((uint32_t)st->lut_cursor - 1U) : 0U;
            } else {
                disp_cur = (uint32_t)st->lut_cursor + 1U;
            }
        }
        cp = str_append(cnt_str, sizeof(cnt_str), cp, "[");
        cp = str_append_u32(cnt_str, sizeof(cnt_str), cp, disp_cur);
        cp = str_append(cnt_str, sizeof(cnt_str), cp, "/");
        cp = str_append_u32(cnt_str, sizeof(cnt_str), cp, count);
        (void)str_append(cnt_str, sizeof(cnt_str), cp, "]");
        osd_draw_text(argb_fb, width, height, bx + bw - 118U, by + 18U, 2U, cnt_str,
                      S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
    }

    /* Header line 2 (y = by + 48): Live preview / favorite toast strip */
    osd_fill_rect(argb_fb, width, height, bx + 10U, by + 46U, bw - 20U, 28U,
                  S9_OSD_RGBA(0x18, 0x1E, 0x29, 0xCC));
    {
        char stat_str[64];
        size_t sp = 0U;
        stat_str[0] = '\0';
        uint32_t stat_col = S9_OSD_RGBA(0x5C, 0xE0, 0x92, 0xFF);
        if (st->lut_status == 1U) {
            (void)str_append(stat_str, sizeof(stat_str), sp, "加载预览...");
            stat_col = S9_OSD_RGBA(0xFF, 0xD1, 0x66, 0xFF);
        } else if (st->lut_status == 3U) {
            (void)str_append(stat_str, sizeof(stat_str), sp, "读取失败");
            stat_col = S9_OSD_RGBA(0xFF, 0x6B, 0x6B, 0xFF);
        } else if (st->lut_status == 4U) {
            (void)str_append(stat_str, sizeof(stat_str), sp, "★ 已加入收藏夹");
            stat_col = S9_OSD_RGBA(0xFF, 0xD1, 0x66, 0xFF);
        } else if (st->lut_status == 5U) {
            (void)str_append(stat_str, sizeof(stat_str), sp, "已移出收藏夹");
            stat_col = S9_OSD_RGBA(0xFF, 0xA9, 0x4D, 0xFF);
        } else if (g_crazy_lut.isp_sync_ok == 2U) {
            (void)str_append(stat_str, sizeof(stat_str), sp, "请开启实时LUT");
            stat_col = S9_OSD_RGBA(0xFF, 0xA9, 0x4D, 0xFF);
        } else if (ch->active && ch->active_title[0] != '\0') {
            sp = str_append(stat_str, sizeof(stat_str), sp, "预览: ");
            (void)str_append_trunc(stat_str, sizeof(stat_str), sp, ch->active_title, 22U);
        } else {
            (void)str_append(stat_str, sizeof(stat_str), sp, "当前: 原厂LUT");
            stat_col = S9_OSD_RGBA(0xA0, 0xAA, 0xBA, 0xFF);
        }
        osd_draw_text(argb_fb, width, height, bx + 16U, by + 53U, 2U, stat_str, stat_col);
    }

    osd_fill_rect(argb_fb, width, height, bx + 10U, by + 79U, bw - 20U, 1U,
                  S9_OSD_RGBA(0x30, 0x37, 0x45, 0xEE));

    /* 8 large visible rows (y = by + 86 + vis * 54, each 48px tall -> 432px) */
    const uint32_t list_y = by + 86U;
    if (total_rows == 0U) {
        osd_draw_text(argb_fb, width, height, bx + 20U, list_y + 44U, 3U,
                      in_fav ? "暂无收藏" : (is_root ? "无 LUT 文件" : "空目录"),
                      S9_OSD_RGBA(0xFF, 0xD1, 0x66, 0xFF));
        osd_draw_text(argb_fb, width, height, bx + 20U, list_y + 88U, 2U,
                      in_fav ? "在LUT上长按SET或按Q收藏" : "按左键返回上级",
                      S9_OSD_RGBA(0xB4, 0xBE, 0xCE, 0xFF));
    } else {
        uint32_t scroll = (uint32_t)st->lut_scroll;
        for (uint32_t vis = 0U; vis < S9_LUT_VISIBLE_ROWS; ++vis) {
            uint32_t row = scroll + vis;
            if (row >= total_rows) break;
            uint32_t ry = list_y + vis * 54U;
            bool sel = (st->lut_cursor == row);

            bool is_fav_dir = lut_browser_row_is_fav_folder(row);
            bool is_off_row = lut_browser_row_is_off(row);
            int32_t ent_idx = lut_browser_row_to_entry_idx(row);
            const s9_lut_entry_t *ent = (!in_fav && ent_idx >= 0 &&
                                         (uint32_t)ent_idx < g_crazy_lut.catalog.count &&
                                         g_crazy_lut.catalog.entries)
                                        ? &g_crazy_lut.catalog.entries[ent_idx]
                                        : NULL;
            bool is_dir = (ent != NULL && (ent->flags & S9_LUT_FLAG_DIR) != 0U);
            bool is_fav_item = in_fav || (ent != NULL && s9_crazy_lut_entry_is_fav(&g_crazy_lut, ent));
            bool is_active_row = false;
            if (is_off_row) {
                is_active_row = (!ch->active);
            } else if (in_fav && g_crazy_lut.fav_paths && row < g_crazy_lut.fav_count) {
                is_active_row = (ch->active != 0U && lut_str_eq_nocase(ch->active_rel_path, g_crazy_lut.fav_paths[row]));
            } else if (ent != NULL && !is_dir) {
                is_active_row = s9_crazy_lut_entry_is_active(&g_crazy_lut, 0U, ent);
            }

            uint32_t row_bg = sel ? S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xF2)
                                  : (is_fav_dir ? S9_OSD_RGBA(0x28, 0x22, 0x14, 0xB8)
                                                : S9_OSD_RGBA(0x18, 0x1D, 0x26, 0x96));
            uint32_t lbl_fg = sel ? S9_OSD_RGBA(0x0E, 0x11, 0x17, 0xFF)
                                  : ((is_fav_dir || is_dir) ? S9_OSD_RGBA(0xFF, 0xD1, 0x66, 0xFF)
                                                            : (is_active_row ? S9_OSD_RGBA(0x5C, 0xE0, 0x92, 0xFF)
                                                                             : S9_OSD_RGBA(0xF2, 0xF6, 0xFA, 0xFF)));
            uint32_t tag_fg = sel ? S9_OSD_RGBA(0x0E, 0x11, 0x17, 0xFF)
                                  : ((is_fav_dir || is_dir || is_fav_item) ? S9_OSD_RGBA(0xFF, 0xCC, 0x33, 0xFF)
                                                                           : S9_OSD_RGBA(0x5C, 0xE0, 0x92, 0xFF));

            osd_fill_rect(argb_fb, width, height, bx + 10U, ry, bw - 28U, 48U, row_bg);

            char line[96];
            size_t lp = 0U;
            line[0] = '\0';
            if (is_fav_dir) {
                lp = str_append(line, sizeof(line), lp, "★ 收藏 (");
                lp = str_append_u32(line, sizeof(line), lp, (uint32_t)g_crazy_lut.fav_count);
                (void)str_append(line, sizeof(line), lp, ")");
            } else if (is_off_row) {
                (void)str_append(line, sizeof(line), lp, "关闭 (原厂)");
            } else if (in_fav && g_crazy_lut.fav_paths && row < g_crazy_lut.fav_count) {
                char leaf[64];
                format_leaf_display_name(leaf, sizeof(leaf), g_crazy_lut.fav_paths[row]);
                (void)str_append_trunc(line, sizeof(line), lp, leaf, 18U);
            } else if (is_dir) {
                (void)str_append_trunc(line, sizeof(line), lp, ent->rel_path, 18U);
            } else if (ent != NULL) {
                const char *name = (ent->title[0] != '\0') ? ent->title : ent->rel_path;
                (void)str_append_trunc(line, sizeof(line), lp, name, 18U);
            }
            osd_draw_text(argb_fb, width, height, bx + 20U, ry + 14U, 3U, line, lbl_fg);

            if (is_fav_dir || is_dir) {
                osd_draw_text(argb_fb, width, height, bx + bw - 48U, ry + 14U, 3U, ">", tag_fg);
            } else if (is_fav_item) {
                osd_draw_text(argb_fb, width, height, bx + bw - 48U, ry + 14U, 3U, "★", tag_fg);
            } else if (is_active_row) {
                osd_draw_text(argb_fb, width, height, bx + bw - 48U, ry + 14U, 3U, "*", tag_fg);
            }
        }
    }

    /* Proportional right-edge scrollbar alongside the 8 visible rows */
    const uint32_t sb_y = list_y;
    const uint32_t sb_h = 426U;
    osd_fill_rect(argb_fb, width, height, bx + bw - 12U, sb_y, 4U, sb_h,
                  S9_OSD_RGBA(0x2A, 0x31, 0x3E, 0xDD));
    uint32_t thumb_h = sb_h;
    uint32_t thumb_y = sb_y;
    if (total_rows > S9_LUT_VISIBLE_ROWS) {
        thumb_h = (sb_h * S9_LUT_VISIBLE_ROWS) / total_rows;
        if (thumb_h < 30U) thumb_h = 30U;
        uint32_t max_scroll = total_rows - S9_LUT_VISIBLE_ROWS;
        thumb_y = sb_y + ((sb_h - thumb_h) * (uint32_t)st->lut_scroll) / max_scroll;
    }
    osd_fill_rect(argb_fb, width, height, bx + bw - 12U, thumb_y, 4U, thumb_h,
                  S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));

    /* Compact 2-line footer key guide inside sidebar */
    const uint32_t fy = by + bh - 70U;
    osd_fill_rect(argb_fb, width, height, bx + 10U, fy, bw - 20U, 1U,
                  S9_OSD_RGBA(0x30, 0x37, 0x45, 0xEE));
    osd_draw_text(argb_fb, width, height, bx + 12U, fy + 10U, 2U,
                  in_fav ? "上下:预览  左:返回  长按SET/Q:移出收藏"
                         : (is_root ? "上下:预览  右:进目录  长按SET/Q:收藏"
                                    : "上下:预览  左:上级  长按SET/Q:收藏"),
                  S9_OSD_RGBA(0xD8, 0xE0, 0xEC, 0xFF));
    osd_draw_text(argb_fb, width, height, bx + 12U, fy + 38U, 2U,
                  "LUT:回原厂微调  SET:确认  返回:取消",
                  S9_OSD_RGBA(0xFF, 0xD1, 0x66, 0xFF));
}

void s9_hdr_osd_render(uint32_t *argb_fb,
                       uint32_t width,
                       uint32_t height,
                       const s9_hdr_menu_state_t *st) {
    if (!argb_fb || !st || width < 320U || height < 240U) return;

    /* Clear Layer 0 to fully transparent (alpha = 0x00 passes 60fps Live View through) */
    memset(argb_fb, 0, (size_t)width * (size_t)height * sizeof(uint32_t));

    /* 1) Live-view top-right HUD (split RW2 HDR + JPG HDR progress bars when fusing) */
    osd_draw_hud_pill_inner(argb_fb, width, height, st);

    if (!st->menu_open) return;

    /* Independent LUT Left Floating Sidebar — leaves right 58% full-height Live View 100% open! */
    if (st->active_tab == (uint8_t)S9_MENU_TAB_LUT) {
        osd_render_lut_left_sidebar(argb_fb, width, height, st);
        return;
    }

    /*
     * 2) LUMIX S5M2 / G100D Shooting Menu > HDR Panel
     *    Bounds: x = 76..884 (w = 808), y = 120..594 (h = 474)
     *    Top accent bar spans y = 120..125 (including x = 140, y = 120 -> 0xFFF2A900U).
     */
    const uint32_t wx = 76U, wy = 120U, ww = 808U, wh = 474U;
    const uint32_t rail_w = 64U;
    const uint32_t px = wx + rail_w;
    const uint32_t pw = ww - rail_w;

    osd_fill_rect(argb_fb, width, height, wx, wy + 6U, rail_w, wh - 6U, S9_OSD_RGBA(0x18, 0x1B, 0x22, 0xEE));
    osd_fill_rect(argb_fb, width, height, px, wy + 6U, pw,     wh - 6U, S9_OSD_RGBA(0x12, 0x15, 0x1B, 0xEE));
    osd_fill_rect(argb_fb, width, height, px - 1U, wy + 6U, 1U, wh - 6U, S9_OSD_RGBA(0x2E, 0x34, 0x40, 0xFF));

    /* LUMIX amber top accent bar (ABGR8888: 0xFF00A9F2) */
    osd_fill_rect(argb_fb, width, height, wx, wy, ww, 6U, S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));

    /* Left vertical tabs: Tab 0 = HDR (拍照), Tab 1 = Crazy LUTs 1024 (LUT) */
    static const char *const tab_names[4] = {"拍照", "LUT", "设置", "我的"};
    for (uint32_t t = 0U; t < 4U; ++t) {
        uint32_t ty = wy + 18U + t * 54U;
        bool tab_sel = (t == (uint32_t)st->active_tab);
        uint32_t tbg = tab_sel ? S9_OSD_RGBA(0xD4, 0x20, 0x2C, 0xFF)
                               : S9_OSD_RGBA(0x23, 0x28, 0x33, 0xFF);
        uint32_t tfg = tab_sel ? S9_OSD_RGBA(0xFF, 0xFF, 0xFF, 0xFF)
                               : S9_OSD_RGBA(0x78, 0x80, 0x8E, 0xFF);
        if (tab_sel && st->tab_focus) {
            osd_fill_rect(argb_fb, width, height, wx + 4U, ty - 4U, rail_w - 8U, 50U,
                          S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
        }
        osd_fill_rect(argb_fb, width, height, wx + 8U, ty, rail_w - 16U, 42U, tbg);
        osd_draw_text(argb_fb, width, height, (t == 1U) ? (wx + 14U) : (wx + 13U),
                      ty + 14U, 2U, tab_names[t], tfg);
    }

    /* Header title + page indicator + live DCF counter */
    uint32_t page_idx = (st->cursor >= 8U) ? 1U : 0U;
    uint32_t page_base = page_idx * 8U;
    osd_draw_text(argb_fb, width, height, px + 20U, wy + 16U, 2U,
                  (page_idx == 0U) ? "拍摄菜单 > 机内HDR合成  [1/2]"
                                   : "拍摄菜单 > 机内HDR合成  [2/2]",
                  S9_OSD_RGBA(0xFF, 0xFF, 0xFF, 0xFF));
    {
        char hdr_rt[24];
        size_t hp = 0U;
        hdr_rt[0] = '\0';
        if (st->dcf_folder >= 100U && st->dcf_filenum > 0U) {
            hp = str_append_u32(hdr_rt, sizeof(hdr_rt), hp, (uint32_t)st->dcf_folder);
            hp = str_append(hdr_rt, sizeof(hdr_rt), hp, "-");
            (void)str_append_pad4(hdr_rt, sizeof(hdr_rt), hp, (uint32_t)st->dcf_filenum);
        } else {
            (void)str_append(hdr_rt, sizeof(hdr_rt), hp, st->cfg.raw14_en ? "14B ON" : "12B STK");
        }
        osd_draw_text(argb_fb, width, height, px + pw - 150U, wy + 16U, 2U, hdr_rt,
                      S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
    }
    osd_fill_rect(argb_fb, width, height, px + 16U, wy + 42U, pw - 32U, 2U,
                  S9_OSD_RGBA(0x2B, 0x30, 0x3B, 0xFF));

    static const char *const labels[S9_HDR_MENU_ITEM_COUNT] = {
        "HDR 开关",
        "包围曝光跨度 (3张)",
        "一键联动机内AEB",
        "真 14-Bit RAW",
        "保留 HDR RW2",
        "保留包围原图",
        "手持防抖对齐",
        "运动去鬼影",
        "菜单唤醒按键",
        "极速合成",
        "Ultra HDR",
        "立即合成最近3张 [测试]"
    };
    static const char *const mode_vals[3]  = {"关闭", "自动", "开启"};
    static const char *const ev_vals[4]    = {"自动识别", "+/-1 EV", "+/-2 EV", "+/-3 EV"};
    static const char *const align_vals[3] = {"关闭", "陀螺仪", "像素精配准"};
    static const char *const degh_vals[3]  = {"关闭", "标准", "强力"};
    static const char *const wake_vals[3]  = {"删除", "删除+Q", "Q"};

    const char *aeb_val = "关闭";
    if (st->cfg.auto_aeb) {
        if (st->aeb_learn_state == 1U)      aeb_val = "第2步:开AEB点SET";
        else if (st->aeb_learn_state == 2U) aeb_val = "已联动机内AEB";
        else if (st->aeb_learn_state == 3U) aeb_val = "重试(点SET)";
        else                                aeb_val = "未校准(点SET)";
    }

    const char *vals[S9_HDR_MENU_ITEM_COUNT];
    vals[0] = mode_vals[st->cfg.mode % 3U];
    vals[1] = ev_vals[st->cfg.ev_step % 4U];
    vals[2] = aeb_val;
    vals[3] = st->cfg.raw14_en ? "开启 (真14位)" : "关闭 (原厂12位)";
    vals[4] = st->cfg.keep_rw2 ? "开启 (JPG+RW2)" : "关闭 (仅JPG极速)";
    vals[5] = st->cfg.save_originals ? "保留 (_EV1..3)" : "不保留 (仅留成片)";
    vals[6] = align_vals[st->cfg.align_pref % 3U];
    vals[7] = degh_vals[st->cfg.deghost_level % 3U];
    vals[8] = wake_vals[st->cfg.wake_key % 3U];
    vals[9] = st->cfg.fast_fuse ? "开启" : "关闭";
    vals[10] = degh_vals[st->cfg.ultra_hdr % 3U]; /* 关闭 / 标准 / 强力 */
    vals[11] = (st->busy == S9_HDR_FUSING) ? "正在合成中..." : "[按 SET 立即合成]";

    bool hdr_enabled = (st->cfg.mode != S9_HDR_MODE_OFF);

    for (uint32_t vis = 0U; vis < 8U; ++vis) {
        uint32_t row = page_base + vis;
        if (row >= S9_HDR_MENU_ITEM_COUNT) break;
        uint32_t ry = wy + 48U + vis * 42U;
        bool sel = (!st->tab_focus && st->cursor == row);
        /* Row 3 (14-BIT RAW) & Row 8 (SHORTCUT) stay bright even when HDR == OFF! */
        bool dim = (!hdr_enabled && ((row >= 1U && row <= 2U) || (row >= 4U && row <= 7U) || row == 9U || row == 10U));
        uint32_t row_bg = sel ? S9_OSD_RGBA(0xE5, 0x9E, 0x00, 0xF2)
                              : S9_OSD_RGBA(0x1C, 0x20, 0x29, 0xB8);
        uint32_t lbl_fg = sel ? S9_OSD_RGBA(0x10, 0x12, 0x14, 0xFF)
                              : (dim ? S9_OSD_RGBA(0x6B, 0x73, 0x82, 0xFF)
                                     : S9_OSD_RGBA(0xEA, 0xEF, 0xF5, 0xFF));
        uint32_t val_fg = sel ? S9_OSD_RGBA(0x10, 0x12, 0x14, 0xFF)
                              : (dim ? S9_OSD_RGBA(0x6B, 0x73, 0x82, 0xFF)
                                     : S9_OSD_RGBA(0xFF, 0xCC, 0x33, 0xFF));

        osd_fill_rect(argb_fb, width, height, px + 16U, ry, pw - 38U, 38U, row_bg);
        if (sel) {
            osd_draw_text(argb_fb, width, height, px + 26U, ry + 12U, 2U, ">", lbl_fg);
        }
        osd_draw_text(argb_fb, width, height, px + 46U, ry + 12U, 2U, labels[row], lbl_fg);

        if (row == 1U) {
            osd_draw_ev_ruler(argb_fb, width, height, px + 344U, ry + 10U,
                              st->cfg.ev_step, sel, hdr_enabled);
        }

        if (sel && row < 11U) {
            osd_draw_text(argb_fb, width, height, px + 462U, ry + 12U, 2U, "<", val_fg);
            osd_draw_text(argb_fb, width, height, px + 480U, ry + 12U, 2U, vals[row], val_fg);
            osd_draw_text(argb_fb, width, height, px + pw - 38U, ry + 12U, 2U, ">", val_fg);
        } else {
            osd_draw_text(argb_fb, width, height, px + 480U, ry + 12U, 2U, vals[row], val_fg);
        }
    }

    /* S5M2 right-edge 2-page scrollbar */
    osd_fill_rect(argb_fb, width, height, px + pw - 14U, wy + 48U, 4U, 332U,
                  S9_OSD_RGBA(0x28, 0x2E, 0x3A, 0xFF));
    osd_fill_rect(argb_fb, width, height, px + pw - 14U,
                  (page_idx == 0U) ? (wy + 48U) : (wy + 214U), 4U, 166U,
                  S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));

    /* Bottom S5M2 description & key guide footer */
    const uint32_t fy = wy + 394U;
    osd_fill_rect(argb_fb, width, height, px + 16U, fy, pw - 32U, 66U, S9_OSD_RGBA(0x19, 0x1D, 0x26, 0xF4));
    osd_fill_rect(argb_fb, width, height, px + 16U, fy, pw - 32U, 2U,  S9_OSD_RGBA(0x3A, 0x41, 0x50, 0xFF));

    char hint[128];
    size_t hp = 0U;
    hint[0] = '\0';
    uint32_t hint_fg = S9_OSD_RGBA(0xFF, 0xD1, 0x66, 0xFF);
    if (st->busy == S9_HDR_FUSING) {
        if (st->rw2_active && st->jpg_active) {
            hp = str_append(hint, sizeof(hint), hp, "正在合成 RW2: ");
            hp = str_append_u32(hint, sizeof(hint), hp, (uint32_t)st->rw2_pct);
            hp = str_append(hint, sizeof(hint), hp, "%  |  JPG: ");
            hp = str_append_u32(hint, sizeof(hint), hp, (uint32_t)st->jpg_pct);
            (void)str_append(hint, sizeof(hint), hp, "%");
        } else if (st->jpg_active) {
            hp = str_append(hint, sizeof(hint), hp, "JPG 合成中: ");
            hp = str_append_u32(hint, sizeof(hint), hp, (uint32_t)st->jpg_pct);
            (void)str_append(hint, sizeof(hint), hp, "%");
        } else {
            hp = str_append(hint, sizeof(hint), hp, "RW2 合成中: ");
            hp = str_append_u32(hint, sizeof(hint), hp, (uint32_t)(st->rw2_active ? st->rw2_pct : st->progress_pct));
            (void)str_append(hint, sizeof(hint), hp, "%");
        }
    } else if (st->cfg_save_failed != 0U) {
        (void)str_append(hint, sizeof(hint), hp, "配置保存失败: 请检查SD卡写保护");
        hint_fg = S9_OSD_RGBA(0xFF, 0x6B, 0x6B, 0xFF);
    } else if (st->busy == S9_HDR_CLEAN_WARN) {
        (void)str_append(hint, sizeof(hint), hp, "成片已保存, 但部分原图清理失败");
        hint_fg = S9_OSD_RGBA(0xFF, 0xA9, 0x4D, 0xFF);
    } else if (st->cursor == 0U) {
        if (st->cfg.mode == S9_HDR_MODE_OFF) {
            (void)str_append(hint, sizeof(hint), hp, "关闭HDR: 自动恢复相机单拍模式");
        } else {
            (void)str_append(hint, sizeof(hint), hp, "开启HDR: 3张包围自动合成至最后一张文件名");
        }
    } else if (st->cursor == 1U) {
        (void)str_append(hint, sizeof(hint), hp, "支持任意3张包围曝光跨度 (推荐3张*2EV)");
    } else if (st->cursor == 2U) {
        if (st->aeb_learn_state == 1U) {
            (void)str_append(hint, sizeof(hint), hp, "单拍下按SET第1步, 开相机3张AEB后再按SET联动");
        } else if (st->aeb_learn_state == 2U) {
            (void)str_append(hint, sizeof(hint), hp, "已联动! 开HDR自动切3张AEB, 关HDR自动切回单拍");
        } else if (st->aeb_learn_state == 3U) {
            (void)str_append(hint, sizeof(hint), hp, "校准失败: 请先切回单拍后按SET重新开始第1步");
        } else {
            (void)str_append(hint, sizeof(hint), hp, "单拍下按SET第1步, 开相机3张AEB后再按SET联动");
        }
    } else if (st->cursor == 3U) {
        if (st->cfg.raw14_en) {
            (void)str_append(hint, sizeof(hint), hp, "解锁连拍/AEB与电子快门下的真14位ADC无损RAW");
        } else {
            (void)str_append(hint, sizeof(hint), hp, "原厂固件: 连拍与AEB模式下RAW会自动降至12位");
        }
    } else if (st->cursor == 4U) {
        if (st->cfg.keep_rw2) {
            (void)str_append(hint, sizeof(hint), hp, "同时输出套LUT的HDR JPG与14位无损HDR RW2");
        } else {
            (void)str_append(hint, sizeof(hint), hp, "极速模式: 仅合成套LUT的HDR JPG, 跳过RW2");
        }
    } else if (st->cursor == 5U) {
        if (st->cfg.save_originals) {
            (void)str_append(hint, sizeof(hint), hp, "原图改名为 _EV1..3 保留, 成片占用末槽正式名");
        } else {
            (void)str_append(hint, sizeof(hint), hp, "自动清理原图, 仅保留合成图占用最后一张正式名");
        }
    } else if (st->cursor == 8U) {
        if (st->cfg.wake_key == (uint8_t)S9_WAKE_DEL) {
            (void)str_append(hint, sizeof(hint), hp, "取景下按删除键或删除+Q呼出菜单");
        } else if (st->cfg.wake_key == (uint8_t)S9_WAKE_Q) {
            (void)str_append(hint, sizeof(hint), hp, "取景下按Q键或删除+Q呼出菜单");
        } else {
            (void)str_append(hint, sizeof(hint), hp, "取景下同时按删除+Q呼出菜单");
        }
    } else if (st->cursor == 9U) {
        if (st->cfg.fast_fuse) {
            (void)str_append(hint, sizeof(hint), hp, "极速合成: 跳过重扫与局部微对比融合, 速度更快");
        } else {
            (void)str_append(hint, sizeof(hint), hp, "标准核心: 完整局部融合与精配准, 无画质妥协");
        }
    } else if (st->cursor == 10U) {
        if (st->cfg.ultra_hdr >= 2U) {
            (void)str_append(hint, sizeof(hint), hp, "强力Ultra HDR: 3.2EV高光澎湃激发(适合小红书HDR)");
        } else if (st->cfg.ultra_hdr == 1U) {
            (void)str_append(hint, sizeof(hint), hp, "标准Ultra HDR: 2.5EV通透高光激发, 兼容安卓HDR屏");
        } else {
            (void)str_append(hint, sizeof(hint), hp, "关闭: 输出标准SDR JPG, 兼容所有设备");
        }
    } else if (st->cursor == 11U) {
        if (st->last_out_num > 0U) {
            hp = str_append(hint, sizeof(hint), hp, "上次输出槽位: ");
            hp = str_append_u32(hint, sizeof(hint), hp, (uint32_t)st->dcf_folder);
            hp = str_append(hint, sizeof(hint), hp, "-");
            (void)str_append_pad4(hint, sizeof(hint), hp, (uint32_t)st->last_out_num);
        } else {
            (void)str_append(hint, sizeof(hint), hp, "按 SET 立即合成卡上最近拍摄的 3 张照片");
        }
    } else {
        (void)str_append(hint, sizeof(hint), hp, "双核NEON加速 + 陀螺仪/边缘精配准手持防抖");
    }

    osd_draw_text(argb_fb, width, height, px + 28U, fy + 12U, 2U, hint, hint_fg);
    osd_draw_text(argb_fb, width, height, px + 28U, fy + 38U, 2U,
                  "上下:选择  左右/拨轮:调节  SET:确认  返回:退出",
                  S9_OSD_RGBA(0x9A, 0xA3, 0xB2, 0xFF));
}
