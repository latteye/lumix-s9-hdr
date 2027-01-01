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
        c->ultra_hdr = (uint8_t)(c->ultra_hdr ? 0U : 1U);
    }
}

#define S9_LUT_VISIBLE_ROWS 7U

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

static void lut_browser_sync_cursor(s9_hdr_menu_state_t *st) {
    if (!st) return;
    st->lut_ch = 0U;
    uint32_t count = g_crazy_lut.catalog.count;
    uint32_t total_rows = count + 1U; /* Row 0 = OFF (stock), Row 1..N = LUTs */
    const s9_crazy_lut_channel_t *ch = &g_crazy_lut.ch[0];
    if (ch->active && ch->catalog_idx >= 0 && (uint32_t)ch->catalog_idx < count) {
        st->lut_cursor = (uint16_t)(ch->catalog_idx + 1);
    } else if (count > 0U && st->lut_cursor == 0U) {
        st->lut_cursor = 1U; /* Land directly on first LUT */
    } else if (st->lut_cursor >= total_rows) {
        st->lut_cursor = (count > 0U) ? 1U : 0U;
    }
    lut_browser_clamp_scroll(st, total_rows);
}

bool s9_hdr_menu_handle_key(s9_hdr_menu_state_t *st, s9_hdr_key_t key) {
    if (!st || key == S9_KEY_NONE) return false;

    if (key == S9_KEY_OPEN_LUT) {
        st->menu_open = true;
        st->active_tab = (uint8_t)S9_MENU_TAB_LUT;
        st->tab_focus = false;
        lut_browser_sync_cursor(st);
        return true;
    }

    if (key == S9_KEY_MENU) {
        st->menu_open = !st->menu_open;
        st->active_tab = (uint8_t)S9_MENU_TAB_HDR;
        st->tab_focus = false;
        return true;
    }

    if (key == S9_KEY_BACK) {
        if (!st->menu_open) return false;
        st->menu_open = false;
        st->active_tab = (uint8_t)S9_MENU_TAB_HDR;
        st->tab_focus = false;
        return true;
    }

    if (key == S9_KEY_QUICK) {
        if (st->menu_open && st->active_tab == (uint8_t)S9_MENU_TAB_LUT) {
            return false; /* Keep single-LUT menu clean; Q only toggles HDR mode */
        }
        st->cfg.mode = (uint8_t)((st->cfg.mode + 1U) % 3U);
        st->dirty = true;
        return true;
    }

    if (!st->menu_open) {
        return false;
    }

    if (key == S9_KEY_TAB) {
        st->active_tab = (st->active_tab == (uint8_t)S9_MENU_TAB_HDR)
                         ? (uint8_t)S9_MENU_TAB_LUT
                         : (uint8_t)S9_MENU_TAB_HDR;
        st->tab_focus = false;
        if (st->active_tab == (uint8_t)S9_MENU_TAB_LUT) {
            lut_browser_sync_cursor(st);
        }
        return true;
    }

    /* Left Vertical Tab Rail Focus (native LUMIX navigation: LEFT -> rail, UP/DOWN -> tab, RIGHT/SET -> pane) */
    if (st->tab_focus) {
        switch (key) {
            case S9_KEY_UP:
            case S9_KEY_DOWN:
            case S9_KEY_DIAL_L:
            case S9_KEY_DIAL_R:
                st->active_tab = (st->active_tab == (uint8_t)S9_MENU_TAB_HDR)
                                 ? (uint8_t)S9_MENU_TAB_LUT
                                 : (uint8_t)S9_MENU_TAB_HDR;
                if (st->active_tab == (uint8_t)S9_MENU_TAB_LUT) {
                    lut_browser_sync_cursor(st);
                }
                return true;
            case S9_KEY_RIGHT:
            case S9_KEY_OK:
                st->tab_focus = false;
                return true;
            default:
                return false;
        }
    }

    /* Tab 1: Clean Single-LUT 1024 Browser (Row 0 = OFF/stock, Row 1..N = SD:\LUTS files) */
    if (st->active_tab == (uint8_t)S9_MENU_TAB_LUT) {
        uint32_t count = g_crazy_lut.catalog.count;
        uint32_t total_rows = count + 1U;
        switch (key) {
            case S9_KEY_LEFT:
                st->tab_focus = true;
                return true;
            case S9_KEY_UP:
                st->lut_cursor = (uint16_t)((st->lut_cursor == 0U)
                                            ? (total_rows - 1U)
                                            : (st->lut_cursor - 1U));
                lut_browser_clamp_scroll(st, total_rows);
                return true;
            case S9_KEY_DOWN:
                st->lut_cursor = (uint16_t)((st->lut_cursor + 1U) % total_rows);
                lut_browser_clamp_scroll(st, total_rows);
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
                }
                return true;
            case S9_KEY_RIGHT:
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
                }
                return true;
            case S9_KEY_OK:
                if (count == 0U) {
                    st->lut_rescan_requested = true;
                    return true;
                }
                st->lut_apply_ch = 0U;
                st->lut_apply_idx = (int32_t)st->lut_cursor - 1; /* Row 0 -> -1 (OFF), Row 1+ -> 0..count-1 */
                st->lut_apply_requested = true;
                st->lut_status = 1U;
                st->dirty = true;
                return true;
            default:
                return false;
        }
    }

    switch (key) {
        case S9_KEY_LEFT:
            st->tab_focus = true;
            return true;
        case S9_KEY_UP:
            st->cursor = (uint8_t)((st->cursor + S9_HDR_MENU_ITEM_COUNT - 1U) % S9_HDR_MENU_ITEM_COUNT);
            return true;
        case S9_KEY_DOWN:
            st->cursor = (uint8_t)((st->cursor + 1U) % S9_HDR_MENU_ITEM_COUNT);
            return true;
        case S9_KEY_DIAL_L:
            if (st->cursor >= 11U) return false;
            cycle_item(&st->cfg, st->cursor, -1);
            st->dirty = true;
            return true;
        case S9_KEY_RIGHT:
        case S9_KEY_DIAL_R:
            if (st->cursor == 12U) {
                st->active_tab = (uint8_t)S9_MENU_TAB_LUT;
                st->tab_focus = false;
                lut_browser_sync_cursor(st);
                return true;
            }
            if (st->cursor == 11U) return false;
            cycle_item(&st->cfg, st->cursor, +1);
            st->dirty = true;
            return true;
        case S9_KEY_OK:
            if (st->cursor == 12U) {
                st->active_tab = (uint8_t)S9_MENU_TAB_LUT;
                st->tab_focus = false;
                lut_browser_sync_cursor(st);
                return true;
            }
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
                        (cfg->ultra_hdr ? 0x08U : 0x00U) |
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
    out_cfg->ultra_hdr = (rec[11] & 0x08U) ? 1U : 0U;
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

static void osd_draw_text(uint32_t *fb, uint32_t w, uint32_t h,
                          uint32_t x0, uint32_t y0, uint32_t scale,
                          const char *text, uint32_t col) {
    uint32_t cx = x0;
    const uint8_t *p = (const uint8_t *)text;
    while (p && *p != 0U) {
        if ((*p & 0x80U) == 0U) {
            uint8_t rows[7];
            glyph_5x7((char)*p, rows);
            for (uint32_t ry = 0; ry < 7U; ++ry) {
                for (uint32_t rx = 0; rx < 5U; ++rx) {
                    if ((rows[ry] >> (4U - rx)) & 1U) {
                        osd_fill_rect(fb, w, h, cx + rx * scale, y0 + ry * scale, scale, scale, col);
                    }
                }
            }
            cx += 6U * scale;
            p += 1;
        } else if ((*p & 0xF0U) == 0xE0U && p[1] != 0U && p[2] != 0U) {
            uint16_t cp = (uint16_t)(((uint32_t)(p[0] & 0x0FU) << 12) |
                                     ((uint32_t)(p[1] & 0x3FU) << 6) |
                                      (uint32_t)(p[2] & 0x3FU));
            const s9_cjk18_glyph_t *gl = lookup_cjk18(cp);
            uint32_t gy0 = (y0 >= 2U) ? (y0 - 2U) : 0U;
            if (gl) {
                for (uint32_t ry = 0U; ry < 18U; ++ry) {
                    uint32_t py = gy0 + ry;
                    if (py >= h) break;
                    const uint8_t *rb = &gl->rows[ry * 3U];
                    uint32_t mask = (uint32_t)rb[0] | ((uint32_t)rb[1] << 8) | ((uint32_t)rb[2] << 16);
                    uint32_t *dst_row = fb + (size_t)py * (size_t)w;
                    for (uint32_t rx = 0U; rx < 18U; ++rx) {
                        if (((mask >> rx) & 1U) != 0U && cx + rx < w) {
                            dst_row[cx + rx] = col;
                        }
                    }
                }
            }
            cx += 19U;
            p += 3;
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
    uint32_t card_x = width - 224U;
    /* Clear full 212x74 top-right HUD region */
    osd_fill_rect(argb_fb, width, height, card_x, 14U, 212U, 74U, 0x00000000U);

    if (st->cfg.mode == S9_HDR_MODE_OFF && st->busy == S9_HDR_IDLE && !st->menu_open) {
        return;
    }

    if (st->busy == S9_HDR_FUSING) {
        bool has_rw2 = (st->rw2_active != 0U);
        bool has_jpg = (st->jpg_active != 0U);
        if (has_rw2 && has_jpg) {
            osd_fill_rect(argb_fb, width, height, card_x, 18U, 206U, 70U, S9_OSD_RGBA(0x14, 0x18, 0x20, 0xEA));
            osd_fill_rect(argb_fb, width, height, card_x, 18U, 4U,   70U, S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
            osd_draw_single_prog_row(argb_fb, width, height, card_x, 23U, "RW2 HDR", st->rw2_pct);
            osd_draw_single_prog_row(argb_fb, width, height, card_x, 55U, "JPG HDR", st->jpg_pct);
            return;
        }
        const char *single_lbl = has_jpg ? "JPG HDR" : (has_rw2 ? "RW2 HDR" : "HDR");
        uint8_t single_pct = has_jpg ? st->jpg_pct : (has_rw2 ? st->rw2_pct : st->progress_pct);
        osd_fill_rect(argb_fb, width, height, card_x, 18U, 206U, 40U, S9_OSD_RGBA(0x14, 0x18, 0x20, 0xEA));
        osd_fill_rect(argb_fb, width, height, card_x, 18U, 4U,   40U, S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
        osd_draw_single_prog_row(argb_fb, width, height, card_x, 24U, single_lbl, single_pct);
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
    osd_fill_rect(argb_fb, width, height, bx, 18U, 158U, 30U, bg);
    osd_fill_rect(argb_fb, width, height, bx, 18U, 4U,   30U, S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
    osd_draw_text(argb_fb, width, height, bx + 14U, 26U, 2U, badge, fg);
}

void s9_hdr_osd_render_hud_only(uint32_t *argb_fb,
                                uint32_t width,
                                uint32_t height,
                                const s9_hdr_menu_state_t *st,
                                uint32_t *out_dirty_y0,
                                uint32_t *out_dirty_y1) {
    if (!argb_fb || !st || width < 320U || height < 240U) return;
    osd_draw_hud_pill_inner(argb_fb, width, height, st);
    if (out_dirty_y0) *out_dirty_y0 = 14U;
    if (out_dirty_y1) *out_dirty_y1 = 88U;
}

static size_t str_append_pad3(char *dst, size_t cap, size_t pos, uint32_t v) {
    char tmp[12];
    if (v < 1000U) {
        tmp[0] = (char)('0' + (v / 100U) % 10U);
        tmp[1] = (char)('0' + (v / 10U) % 10U);
        tmp[2] = (char)('0' + (v % 10U));
        tmp[3] = '\0';
        return str_append(dst, cap, pos, tmp);
    }
    return str_append_u32(dst, cap, pos, v);
}

static size_t str_append_trunc(char *dst, size_t cap, size_t pos, const char *src, size_t max_chars) {
    if (!dst || !src || cap == 0U || pos + 1U >= cap) return pos;
    size_t written = 0U;
    while (*src && written < max_chars && pos + 1U < cap) {
        dst[pos++] = *src++;
        written++;
    }
    dst[pos] = '\0';
    return pos;
}

static void osd_render_lut_tab(uint32_t *argb_fb,
                               uint32_t width,
                               uint32_t height,
                               const s9_hdr_menu_state_t *st,
                               uint32_t px, uint32_t wy, uint32_t pw) {
    uint32_t count = g_crazy_lut.catalog.count;
    uint32_t total_rows = count + 1U;
    const s9_crazy_lut_channel_t *ch = &g_crazy_lut.ch[0];

    /* Header title + [cur/total] counter */
    osd_draw_text(argb_fb, width, height, px + 20U, wy + 16U, 2U,
                  "CRAZY LUTs 1024  (SD:\\LUTS)",
                  S9_OSD_RGBA(0xFF, 0xFF, 0xFF, 0xFF));
    {
        char cnt_str[24];
        size_t cp = 0U;
        cnt_str[0] = '\0';
        cp = str_append(cnt_str, sizeof(cnt_str), cp, "[");
        cp = str_append_pad3(cnt_str, sizeof(cnt_str), cp, (uint32_t)st->lut_cursor);
        cp = str_append(cnt_str, sizeof(cnt_str), cp, "/");
        cp = str_append_pad3(cnt_str, sizeof(cnt_str), cp, count);
        (void)str_append(cnt_str, sizeof(cnt_str), cp, "]");
        osd_draw_text(argb_fb, width, height, px + pw - 156U, wy + 16U, 2U, cnt_str,
                      S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
    }
    osd_fill_rect(argb_fb, width, height, px + 16U, wy + 42U, pw - 32U, 2U,
                  S9_OSD_RGBA(0x2B, 0x30, 0x3B, 0xFF));

    /* Clean Single-LUT Active Slot & Name status strip */
    const uint32_t sy = wy + 48U;
    osd_fill_rect(argb_fb, width, height, px + 16U, sy, pw - 38U, 34U,
                  S9_OSD_RGBA(0x1E, 0x24, 0x30, 0xF0));
    {
        char slot_str[28];
        size_t sp = 0U;
        slot_str[0] = '\0';
        sp = str_append(slot_str, sizeof(slot_str), sp, "槽位 #");
        (void)str_append_u32(slot_str, sizeof(slot_str), sp,
                             (uint32_t)s9_crazy_lut_effective_slot(&g_crazy_lut, 0U));
        osd_fill_rect(argb_fb, width, height, px + 22U, sy + 5U, 108U, 24U,
                      S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
        osd_draw_text(argb_fb, width, height, px + 30U, sy + 10U, 2U, slot_str,
                      S9_OSD_RGBA(0x10, 0x12, 0x14, 0xFF));
    }

    {
        char act_str[56];
        size_t ap = 0U;
        act_str[0] = '\0';
        if (ch->active && ch->active_title[0] != '\0') {
            ap = str_append(act_str, sizeof(act_str), ap, "-> ");
            (void)str_append_trunc(act_str, sizeof(act_str), ap, ch->active_title, 28U);
            osd_draw_text(argb_fb, width, height, px + 144U, sy + 10U, 2U, act_str,
                          S9_OSD_RGBA(0x5C, 0xE0, 0x92, 0xFF));
        } else {
            osd_draw_text(argb_fb, width, height, px + 144U, sy + 10U, 2U, "-> 原厂 LUT",
                          S9_OSD_RGBA(0x88, 0x92, 0xA2, 0xFF));
        }
    }

    osd_draw_text(argb_fb, width, height, px + pw - 96U, sy + 10U, 2U,
                  (g_crazy_lut.hooks_installed & 0x03U) ? "[RAM]" : "[OFF]",
                  (g_crazy_lut.hooks_installed & 0x03U) ? S9_OSD_RGBA(0x5C, 0xE0, 0x92, 0xFF)
                                                        : S9_OSD_RGBA(0x88, 0x92, 0xA2, 0xFF));

    /* 7 scrollable LUT rows: Row 0 = OFF (stock), Row 1..N = SD:\LUTS files */
    uint32_t scroll = (uint32_t)st->lut_scroll;
    for (uint32_t vis = 0U; vis < S9_LUT_VISIBLE_ROWS; ++vis) {
        uint32_t row = scroll + vis;
        if (row >= total_rows) break;
        uint32_t ry = wy + 88U + vis * 42U;
        bool sel = (!st->tab_focus && st->lut_cursor == row);
        bool is_active_row = (row == 0U)
                             ? (!ch->active)
                             : (ch->active && ch->catalog_idx == (int32_t)(row - 1U));

        uint32_t row_bg = sel ? S9_OSD_RGBA(0xE5, 0x9E, 0x00, 0xF2)
                              : S9_OSD_RGBA(0x1C, 0x20, 0x29, 0xB8);
        uint32_t lbl_fg = sel ? S9_OSD_RGBA(0x10, 0x12, 0x14, 0xFF)
                              : (is_active_row ? S9_OSD_RGBA(0x5C, 0xE0, 0x92, 0xFF)
                                               : S9_OSD_RGBA(0xEA, 0xEF, 0xF5, 0xFF));
        uint32_t tag_fg = sel ? S9_OSD_RGBA(0x10, 0x12, 0x14, 0xFF)
                              : S9_OSD_RGBA(0x5C, 0xE0, 0x92, 0xFF);

        osd_fill_rect(argb_fb, width, height, px + 16U, ry, pw - 38U, 38U, row_bg);
        if (sel) {
            osd_draw_text(argb_fb, width, height, px + 26U, ry + 12U, 2U, ">", lbl_fg);
        }

        char line[72];
        size_t lp = 0U;
        line[0] = '\0';
        lp = str_append(line, sizeof(line), lp, "[");
        lp = str_append_pad3(line, sizeof(line), lp, row);
        lp = str_append(line, sizeof(line), lp, "] ");
        if (row == 0U) {
            (void)str_append(line, sizeof(line), lp, "关闭 (恢复原厂 LUT)");
        } else if (g_crazy_lut.catalog.entries != NULL) {
            const s9_lut_entry_t *ent = &g_crazy_lut.catalog.entries[row - 1U];
            const char *name = (ent->title[0] != '\0') ? ent->title : ent->rel_path;
            (void)str_append_trunc(line, sizeof(line), lp, name, 38U);
        }
        osd_draw_text(argb_fb, width, height, px + 46U, ry + 12U, 2U, line, lbl_fg);

        if (is_active_row) {
            osd_draw_text(argb_fb, width, height, px + pw - 108U, ry + 12U, 2U,
                          (row == 0U) ? "[原厂]" : "[已开启]", tag_fg);
        }
    }

    /* Proportional right-edge scrollbar */
    const uint32_t sb_y = wy + 88U;
    const uint32_t sb_h = 290U;
    osd_fill_rect(argb_fb, width, height, px + pw - 14U, sb_y, 4U, sb_h,
                  S9_OSD_RGBA(0x28, 0x2E, 0x3A, 0xFF));
    uint32_t thumb_h = sb_h;
    uint32_t thumb_y = sb_y;
    if (total_rows > S9_LUT_VISIBLE_ROWS) {
        thumb_h = (sb_h * S9_LUT_VISIBLE_ROWS) / total_rows;
        if (thumb_h < 24U) thumb_h = 24U;
        uint32_t max_scroll = total_rows - S9_LUT_VISIBLE_ROWS;
        thumb_y = sb_y + ((sb_h - thumb_h) * scroll) / max_scroll;
    }
    osd_fill_rect(argb_fb, width, height, px + pw - 14U, thumb_y, 4U, thumb_h,
                  S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));

    /* Bottom status & key guide footer */
    const uint32_t fy = wy + 394U;
    osd_fill_rect(argb_fb, width, height, px + 16U, fy, pw - 32U, 66U,
                  S9_OSD_RGBA(0x19, 0x1D, 0x26, 0xF4));
    osd_fill_rect(argb_fb, width, height, px + 16U, fy, pw - 32U, 2U,
                  S9_OSD_RGBA(0x3A, 0x41, 0x50, 0xFF));

    const char *hint = "按左键切回 HDR / LUT 菜单  |  0 NAND";
    uint32_t hint_fg = S9_OSD_RGBA(0xFF, 0xD1, 0x66, 0xFF);
    if (count == 0U) {
        hint = "SD:\\LUTS: 0 文件 (.cube/.vlt)  按 SET 重扫";
        hint_fg = S9_OSD_RGBA(0xFF, 0xA9, 0x4D, 0xFF);
    } else if (st->lut_status == 1U) {
        hint = "LOADING LUT -> RAM...";
    } else if (st->lut_status == 2U) {
        if (g_crazy_lut.isp_sync_ok == 2U) {
            hint = "请先开启相机 REAL TIME LUT (照片格调)";
            hint_fg = S9_OSD_RGBA(0xFF, 0xA9, 0x4D, 0xFF);
        } else {
            hint = "OK: RAM LUT 已开启 (0 NAND)";
            hint_fg = S9_OSD_RGBA(0x5C, 0xE0, 0x92, 0xFF);
        }
    } else if (st->lut_status == 3U) {
        hint = "失败: 请检查 .cube / .vlt 文件";
        hint_fg = S9_OSD_RGBA(0xFF, 0x6B, 0x6B, 0xFF);
    }

    osd_draw_text(argb_fb, width, height, px + 28U, fy + 12U, 2U, hint, hint_fg);
    osd_draw_text(argb_fb, width, height, px + 28U, fy + 38U, 2U,
                  st->tab_focus ? "上下:切菜单  右/SET:选择  返回:退出"
                                : "左:切菜单  上下:选择  右/拨轮:+/-10  SET:确认  返回:退出",
                  S9_OSD_RGBA(0x9A, 0xA3, 0xB2, 0xFF));
}

void s9_hdr_osd_render(uint32_t *argb_fb,
                       uint32_t width,
                       uint32_t height,
                       const s9_hdr_menu_state_t *st) {
    if (!argb_fb || !st || width < 320U || height < 240U) return;

    /* Clear Layer 0 to fully transparent (alpha = 0x00 passes Live View through) */
    memset(argb_fb, 0, (size_t)width * (size_t)height * sizeof(uint32_t));

    /* 1) Live-view top-right HUD (split RW2 HDR + JPG HDR progress bars when fusing) */
    osd_draw_hud_pill_inner(argb_fb, width, height, st);

    if (!st->menu_open) return;

    /*
     * 2) LUMIX S5M2 / G100D Shooting Menu > HDR Panel
     *    Bounds: x = 76..884 (w = 808), y = 120..594 (h = 474)
     *    Top accent bar spans y = 120..125 (including x = 140, y = 120 -> 0xFFF2A900U).
     */
    const uint32_t wx = 76U, wy = 120U, ww = 808U, wh = 474U;
    const uint32_t rail_w = 64U;
    const uint32_t px = wx + rail_w;
    const uint32_t pw = ww - rail_w;

    /* Left category tab rail + right menu body (LUT tab uses lighter alpha so Live View color shines through!) */
    uint8_t panel_a = (st->active_tab == (uint8_t)S9_MENU_TAB_LUT) ? 0xC4U : 0xEEU;
    osd_fill_rect(argb_fb, width, height, wx, wy + 6U, rail_w, wh - 6U, S9_OSD_RGBA(0x18, 0x1B, 0x22, panel_a));
    osd_fill_rect(argb_fb, width, height, px, wy + 6U, pw,     wh - 6U, S9_OSD_RGBA(0x12, 0x15, 0x1B, panel_a));
    osd_fill_rect(argb_fb, width, height, px - 1U, wy + 6U, 1U, wh - 6U, S9_OSD_RGBA(0x2E, 0x34, 0x40, 0xFF));

    /* LUMIX amber top accent bar (ABGR8888: 0xFF00A9F2) */
    osd_fill_rect(argb_fb, width, height, wx, wy, ww, 6U, S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));

    /* Left vertical tabs: Tab 0 = HDR (拍照), Tab 1 = Crazy LUTs 1024 (LUT)
     * When st->tab_focus is true, highlight the active left tab with a crisp LUMIX amber cursor! */
    static const char *const tab_names[4] = {"拍照", "LUT", "设置", "我的"};
    for (uint32_t t = 0U; t < 4U; ++t) {
        uint32_t ty = wy + 18U + t * 54U;
        bool tab_sel = (t == (uint32_t)st->active_tab);
        uint32_t tbg = tab_sel ? S9_OSD_RGBA(0xD4, 0x20, 0x2C, 0xFF)
                               : S9_OSD_RGBA(0x23, 0x28, 0x33, 0xFF);
        uint32_t tfg = tab_sel ? S9_OSD_RGBA(0xFF, 0xFF, 0xFF, 0xFF)
                               : S9_OSD_RGBA(0x78, 0x80, 0x8E, 0xFF);
        if (tab_sel && st->tab_focus) {
            /* Bright LUMIX amber focus frame around active left tab */
            osd_fill_rect(argb_fb, width, height, wx + 4U, ty - 4U, rail_w - 8U, 50U,
                          S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF));
        }
        osd_fill_rect(argb_fb, width, height, wx + 8U, ty, rail_w - 16U, 42U, tbg);
        osd_draw_text(argb_fb, width, height, (t == 1U) ? (wx + 14U) : (wx + 13U),
                      ty + 14U, 2U, tab_names[t], tfg);
    }

    if (st->active_tab == (uint8_t)S9_MENU_TAB_LUT) {
        osd_render_lut_tab(argb_fb, width, height, st, px, wy, pw);
        return;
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
        "立即合成最近3张 [测试]",
        "机内 1024 LUT 选择"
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

    char lut_entry_val[32];
    {
        size_t lp = 0U;
        lut_entry_val[0] = '\0';
        lp = str_append(lut_entry_val, sizeof(lut_entry_val), lp, "[");
        lp = str_append_u32(lut_entry_val, sizeof(lut_entry_val), lp, g_crazy_lut.catalog.count);
        (void)str_append(lut_entry_val, sizeof(lut_entry_val), lp, " LUT] 按SET>");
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
    vals[10] = st->cfg.ultra_hdr ? "开启" : "关闭";
    vals[11] = (st->busy == S9_HDR_FUSING) ? "正在合成中..." : "[按 SET 立即合成]";
    vals[12] = lut_entry_val;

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
        if (st->cfg.ultra_hdr) {
            (void)str_append(hint, sizeof(hint), hp, "Ultra HDR: 写入ISO增益图, 支持HDR屏高亮显示");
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
    } else if (st->cursor == 12U) {
        (void)str_append(hint, sizeof(hint), hp, "SD:\\LUTS 实时加载 (0 NAND), 按 SET 选择 LUT");
    } else {
        (void)str_append(hint, sizeof(hint), hp, "双核NEON加速 + 陀螺仪/边缘精配准手持防抖");
    }

    osd_draw_text(argb_fb, width, height, px + 28U, fy + 12U, 2U, hint, hint_fg);
    osd_draw_text(argb_fb, width, height, px + 28U, fy + 38U, 2U,
                  st->tab_focus ? "上下:切菜单  右/SET:选择  返回:退出"
                                : "左:切菜单  上下:选择  右/拨轮:调节  SET:确认  返回:退出",
                  S9_OSD_RGBA(0x9A, 0xA3, 0xB2, 0xFF));
}
