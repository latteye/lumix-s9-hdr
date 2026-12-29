#include "s9hdr/s9hdr.h"
#include "rw2_v8_internal.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#if defined(__aarch64__) || defined(__ARM_NEON)
#include <arm_neon.h>
#define S9_ALIGN_HAVE_NEON 1
#else
#define S9_ALIGN_HAVE_NEON 0
#endif

int32_t s9_align_snap_even(int32_t delta) {
    if (delta >= 0) {
        return ((delta + 1) / 2) * 2;
    }
    return -(((-delta + 1) / 2) * 2);
}

/*
 * Compact normalized green-channel thumbnail (0xFFFF marks saturated/invalid cells).
 * Peak footprint for max 160x120 uint16_t is ~38 KB per thumbnail.
 */
#define S9_THUMB_SAT_SENTINEL 0xFFFFu
#define S9_THUMB_MAX_W        160u
#define S9_THUMB_MAX_H        120u
#define S9_FINE_QUAD_W        128u
#define S9_FINE_QUAD_H        96u

typedef struct s9_green_thumb {
    uint32_t w;
    uint32_t h;
    uint32_t quad_bin; /* Bayer 2x2 quads per thumbnail cell */
    uint16_t *pix;     /* Normalized irradiance scaled to [0..65534], or S9_THUMB_SAT_SENTINEL */
} s9_green_thumb_t;

static void green_positions_for_cfa(s9_cfa_pattern_t cfa, uint32_t *g0x, uint32_t *g1x) {
    /* Row 0 and Row 1 green column parity inside a 2x2 Bayer quad */
    switch (cfa) {
        case S9_CFA_RGGB: *g0x = 1; *g1x = 0; break;
        case S9_CFA_GRBG: *g0x = 0; *g1x = 1; break;
        case S9_CFA_GBRG: *g0x = 0; *g1x = 1; break;
        case S9_CFA_BGGR: *g0x = 1; *g1x = 0; break;
        default:          *g0x = 1; *g1x = 0; break;
    }
}

/*
 * Stream rows of a reader in ONE single forward pass into:
 *   - out_coarse: binned green-channel thumbnail over [0..tw*quad_bin) x [0..th*quad_bin)
 *   - out_fine (optional): unbinned central crop [fine_x0..+fine_w) x [fine_y0..+fine_h)
 * Eliminates the extra rewind + half-frame V8 re-decode between coarse and fine passes.
 */
static int build_green_thumbs_one_pass(s9_rw2_reader_t *reader, double exposure_ratio,
                                       uint32_t tw, uint32_t th, uint32_t quad_bin,
                                       uint32_t fine_x0, uint32_t fine_y0,
                                       uint32_t fine_w, uint32_t fine_h,
                                       const s9_alloc_t *alloc,
                                       s9_green_thumb_t *out_coarse,
                                       s9_green_thumb_t *out_fine) {
    memset(out_coarse, 0, sizeof(*out_coarse));
    out_coarse->w = tw;
    out_coarse->h = th;
    out_coarse->quad_bin = quad_bin;
    out_coarse->pix = (uint16_t *)s9_malloc(alloc, (size_t)tw * (size_t)th * sizeof(uint16_t));
    if (!out_coarse->pix) return S9_ERR_OOM;

    bool do_fine = (out_fine != NULL && fine_w > 0u && fine_h > 0u);
    if (out_fine) {
        memset(out_fine, 0, sizeof(*out_fine));
    }
    if (do_fine) {
        out_fine->w = fine_w;
        out_fine->h = fine_h;
        out_fine->quad_bin = 1u;
        out_fine->pix = (uint16_t *)s9_malloc(alloc, (size_t)fine_w * (size_t)fine_h * sizeof(uint16_t));
        if (!out_fine->pix) {
            s9_free(alloc, out_coarse->pix);
            out_coarse->pix = NULL;
            return S9_ERR_OOM;
        }
        for (size_t p = 0; p < (size_t)fine_w * (size_t)fine_h; ++p) {
            out_fine->pix[p] = S9_THUMB_SAT_SENTINEL;
        }
    }

    /* Restrict row copy width to the region actually inspected by coarse/fine alignment */
    uint32_t max_quad_x = tw * quad_bin;
    if (do_fine && fine_x0 + fine_w > max_quad_x) max_quad_x = fine_x0 + fine_w;
    uint32_t width = max_quad_x * 2u;
    if (width > reader->info.active_width) width = reader->info.active_width;
    uint16_t *row0 = (uint16_t *)s9_malloc(alloc, (size_t)reader->info.active_width * sizeof(uint16_t));
    uint16_t *row1 = (uint16_t *)s9_malloc(alloc, (size_t)reader->info.active_width * sizeof(uint16_t));
    uint32_t *acc_sum = (uint32_t *)s9_malloc(alloc, (size_t)tw * sizeof(uint32_t));
    uint32_t *acc_cnt = (uint32_t *)s9_malloc(alloc, (size_t)tw * sizeof(uint32_t));
    if (!row0 || !row1 || !acc_sum || !acc_cnt) {
        s9_free(alloc, row0);
        s9_free(alloc, row1);
        s9_free(alloc, acc_sum);
        s9_free(alloc, acc_cnt);
        s9_free(alloc, out_coarse->pix);
        out_coarse->pix = NULL;
        if (do_fine) {
            s9_free(alloc, out_fine->pix);
            out_fine->pix = NULL;
        }
        return S9_ERR_OOM;
    }

    uint32_t g0x = 1, g1x = 0;
    green_positions_for_cfa(reader->info.cfa, &g0x, &g1x);
    uint16_t ibl0 = reader->info.black_level[g0x];
    uint16_t ibl1 = reader->info.black_level[2u + g1x];
    float bl0 = (float)ibl0;
    float bl1 = (float)ibl1;
    float span = (float)reader->info.white_level - 0.5f * (bl0 + bl1);
    if (span < 1.0f) span = 1.0f;
    float sat_thresh = 0.92f * span;
    uint16_t isat_thresh = (uint16_t)(sat_thresh + 0.5f);
    if (isat_thresh < 1u) isat_thresh = 1u;
    float norm_scale = (float)(16384.0 / (span * (exposure_ratio > 1e-6 ? exposure_ratio : 1.0)));
    /* Fixed-point Q16 scale for (g0 + g1): avg = ((g0 + g1) * scale_q16 + 32768) >> 16 */
    uint32_t scale_q16 = (uint32_t)(0.5f * norm_scale * 65536.0f + 0.5f);

    int rc = S9_OK;
    for (uint32_t ty = 0; ty < th; ++ty) {
        memset(acc_sum, 0, (size_t)tw * sizeof(uint32_t));
        memset(acc_cnt, 0, (size_t)tw * sizeof(uint32_t));

        for (uint32_t by = 0; by < quad_bin; ++by) {
            uint32_t qy = ty * quad_bin + by;
            uint32_t y0 = qy * 2u;
            uint32_t y1 = y0 + 1u;
            if (y1 >= reader->info.active_height) break;

            rc = s9_rw2_read_row(reader, y0, row0);
            if (rc != S9_OK) break;
            rc = s9_rw2_read_row(reader, y1, row1);
            if (rc != S9_OK) break;

            for (uint32_t tx = 0; tx < tw; ++tx) {
                uint32_t qx_base = tx * quad_bin;
                uint32_t bx = 0u;
                uint32_t l_sum = 0u;
                uint32_t l_cnt = 0u;
#if S9_ALIGN_HAVE_NEON
                uint16x8_t v_bl0 = vdupq_n_u16(ibl0);
                uint16x8_t v_bl1 = vdupq_n_u16(ibl1);
                uint16x8_t v_sat = vdupq_n_u16(isat_thresh);
                uint32x4_t v_sc  = vdupq_n_u32(scale_q16);
                uint32x4_t v_rnd = vdupq_n_u32(32768u);
                uint32x4_t v_max = vdupq_n_u32(65534u);
                for (; bx + 8u <= quad_bin && (qx_base + bx + 7u) * 2u + 1u < width; bx += 8u) {
                    uint32_t x_off = (qx_base + bx) * 2u;
                    uint16x8x2_t r0p = vld2q_u16(row0 + x_off);
                    uint16x8x2_t r1p = vld2q_u16(row1 + x_off);
                    uint16x8_t g0v = vqsubq_u16(r0p.val[g0x], v_bl0);
                    uint16x8_t g1v = vqsubq_u16(r1p.val[g1x], v_bl1);
                    uint16x8_t ok  = vmvnq_u16(vorrq_u16(vcgeq_u16(g0v, v_sat), vcgeq_u16(g1v, v_sat)));
                    uint16x8_t ones = vshrq_n_u16(ok, 15);
                    uint32x4_t s_lo = vaddl_u16(vget_low_u16(g0v), vget_low_u16(g1v));
                    uint32x4_t s_hi = vaddl_u16(vget_high_u16(g0v), vget_high_u16(g1v));
                    uint32x4_t a_lo = vminq_u32(vshrq_n_u32(vmlaq_u32(v_rnd, s_lo, v_sc), 16), v_max);
                    uint32x4_t a_hi = vminq_u32(vshrq_n_u32(vmlaq_u32(v_rnd, s_hi, v_sc), 16), v_max);
                    a_lo = vandq_u32(a_lo, vmovl_u16(vget_low_u16(ok)));
                    a_hi = vandq_u32(a_hi, vmovl_u16(vget_high_u16(ok)));
                    l_sum += vaddvq_u32(vaddq_u32(a_lo, a_hi));
                    l_cnt += vaddvq_u16(ones);
                }
#endif
                for (; bx < quad_bin; ++bx) {
                    uint32_t x0 = (qx_base + bx) * 2u;
                    if (x0 + 1u >= width) break;
                    uint16_t r0 = row0[x0 + g0x];
                    uint16_t r1 = row1[x0 + g1x];
                    uint16_t g0 = (r0 > ibl0) ? (uint16_t)(r0 - ibl0) : 0u;
                    uint16_t g1 = (r1 > ibl1) ? (uint16_t)(r1 - ibl1) : 0u;
                    if (g0 >= isat_thresh || g1 >= isat_thresh) continue;
                    uint32_t avg = ((uint32_t)(g0 + g1) * scale_q16 + 32768u) >> 16;
                    if (avg > 65534u) avg = 65534u;
                    l_sum += avg;
                    l_cnt += 1u;
                }
                acc_sum[tx] += l_sum;
                acc_cnt[tx] += l_cnt;
            }

            if (do_fine && qy >= fine_y0 && qy < fine_y0 + fine_h) {
                uint16_t *fdst = out_fine->pix + (size_t)(qy - fine_y0) * (size_t)fine_w;
                for (uint32_t fx = 0; fx < fine_w; ++fx) {
                    uint32_t x0 = (fine_x0 + fx) * 2u;
                    if (x0 + 1u >= width) break;
                    uint16_t r0 = row0[x0 + g0x];
                    uint16_t r1 = row1[x0 + g1x];
                    uint16_t g0 = (r0 > ibl0) ? (uint16_t)(r0 - ibl0) : 0u;
                    uint16_t g1 = (r1 > ibl1) ? (uint16_t)(r1 - ibl1) : 0u;
                    if (g0 >= isat_thresh || g1 >= isat_thresh) {
                        fdst[fx] = S9_THUMB_SAT_SENTINEL;
                    } else {
                        uint32_t v = ((uint32_t)(g0 + g1) * scale_q16 + 32768u) >> 16;
                        if (v >= S9_THUMB_SAT_SENTINEL) v = S9_THUMB_SAT_SENTINEL - 1u;
                        fdst[fx] = (uint16_t)v;
                    }
                }
            }
        }
        if (rc != S9_OK) break;

        for (uint32_t tx = 0; tx < tw; ++tx) {
            if (acc_cnt[tx] == 0u) {
                out_coarse->pix[ty * tw + tx] = S9_THUMB_SAT_SENTINEL;
            } else {
                uint32_t v = acc_sum[tx] / acc_cnt[tx];
                if (v >= S9_THUMB_SAT_SENTINEL) v = S9_THUMB_SAT_SENTINEL - 1u;
                out_coarse->pix[ty * tw + tx] = (uint16_t)v;
            }
        }
    }

    s9_free(alloc, row0);
    s9_free(alloc, row1);
    s9_free(alloc, acc_sum);
    s9_free(alloc, acc_cnt);
    if (rc != S9_OK) {
        s9_free(alloc, out_coarse->pix);
        out_coarse->pix = NULL;
        if (do_fine) {
            s9_free(alloc, out_fine->pix);
            out_fine->pix = NULL;
        }
    }
    return rc;
}

static void search_sad(const s9_green_thumb_t *ref, const s9_green_thumb_t *cur,
                       int32_t center_dx, int32_t center_dy, int32_t radius,
                       int32_t *out_dx, int32_t *out_dy, float *out_conf) {
    int32_t best_dx = center_dx;
    int32_t best_dy = center_dy;
    double best_score = 1e30;
    double zero_score = 1e30;

    int32_t w = (int32_t)ref->w;
    int32_t h = (int32_t)ref->h;

    for (int32_t dy = center_dy - radius; dy <= center_dy + radius; ++dy) {
        for (int32_t dx = center_dx - radius; dx <= center_dx + radius; ++dx) {
            int32_t y_start = (dy < 0) ? -dy : 0;
            int32_t y_end = (dy > 0) ? (h - dy) : h;
            int32_t x_start = (dx < 0) ? -dx : 0;
            int32_t x_end = (dx > 0) ? (w - dx) : w;
            if (x_end - x_start < 4 || y_end - y_start < 4) continue;

            uint64_t sad = 0;
            uint64_t valid = 0;
            for (int32_t y = y_start; y < y_end; ++y) {
                const uint16_t *rrow = ref->pix + (size_t)y * (size_t)w;
                const uint16_t *crow = cur->pix + (size_t)(y + dy) * (size_t)w;
                int32_t x = x_start;
#if S9_ALIGN_HAVE_NEON
                uint16x8_t vsent = vdupq_n_u16(S9_THUMB_SAT_SENTINEL);
                uint32x4_t vsad = vdupq_n_u32(0);
                uint32x4_t vcnt = vdupq_n_u32(0);
                for (; x + 8 <= x_end; x += 8) {
                    uint16x8_t rv = vld1q_u16(rrow + x);
                    uint16x8_t cv = vld1q_u16(crow + x + dx);
                    uint16x8_t bad = vorrq_u16(vceqq_u16(rv, vsent), vceqq_u16(cv, vsent));
                    uint16x8_t mask = vmvnq_u16(bad);
                    uint16x8_t diff = vandq_u16(vabdq_u16(rv, cv), mask);
                    uint16x8_t ones = vshrq_n_u16(mask, 15);
                    vsad = vpadalq_u16(vsad, diff);
                    vcnt = vpadalq_u16(vcnt, ones);
                }
                sad += (uint64_t)vaddvq_u32(vsad);
                valid += (uint64_t)vaddvq_u32(vcnt);
#endif
                for (; x < x_end; ++x) {
                    uint16_t rv = rrow[x];
                    uint16_t cv = crow[x + dx];
                    if (rv == S9_THUMB_SAT_SENTINEL || cv == S9_THUMB_SAT_SENTINEL) continue;
                    int32_t d = (int32_t)rv - (int32_t)cv;
                    sad += (uint64_t)(d < 0 ? -d : d);
                    valid += 1u;
                }
            }
            if (valid < 16u) continue;
            double mean_sad = (double)sad / (double)valid;
            if (dx == center_dx && dy == center_dy) {
                zero_score = mean_sad;
            }
            if (mean_sad < best_score) {
                best_score = mean_sad;
                best_dx = dx;
                best_dy = dy;
            }
        }
    }

    *out_dx = best_dx;
    *out_dy = best_dy;
    if (best_score >= 1e29) {
        *out_conf = 0.0f;
    } else if (zero_score > 1e-6 && zero_score < 1e29) {
        double ratio = best_score / zero_score;
        float conf = (float)(1.0 - 0.5 * ratio);
        if (conf < 0.0f) conf = 0.0f;
        if (conf > 1.0f) conf = 1.0f;
        *out_conf = conf;
    } else {
        *out_conf = 1.0f;
    }
}

int s9_align_estimate(s9_rw2_reader_t *readers, size_t frame_count, size_t ref_index,
                      const double *exposure_ratios,
                      const s9_align_config_t *config,
                      const s9_alloc_t *alloc,
                      s9_align_offset_t *out_offsets) {
    if (!readers || !out_offsets || frame_count == 0 || ref_index >= frame_count) {
        return S9_ERR_INVALID_ARG;
    }
    const s9_alloc_t *a = alloc ? alloc : s9_alloc_default();
    s9_align_mode_t mode = config ? config->mode : S9_ALIGN_NONE;

    for (size_t i = 0; i < frame_count; ++i) {
        out_offsets[i].dx = 0;
        out_offsets[i].dy = 0;
        out_offsets[i].confidence = 1.0f;
    }

    if (mode == S9_ALIGN_NONE || frame_count == 1) {
        return S9_OK;
    }

    if (mode == S9_ALIGN_GYRO_HINT) {
        if (!config || !config->gyro_hints) return S9_ERR_INVALID_ARG;
        for (size_t i = 0; i < frame_count; ++i) {
            if (i == ref_index) continue;
            out_offsets[i].dx = s9_align_snap_even(config->gyro_hints[i].dx);
            out_offsets[i].dy = s9_align_snap_even(config->gyro_hints[i].dy);
            out_offsets[i].confidence = (config->gyro_hints[i].confidence > 0.0f)
                                            ? config->gyro_hints[i].confidence
                                            : 1.0f;
        }
        return S9_OK;
    }

    if (mode != S9_ALIGN_BLOCK_MATCH) {
        return S9_ERR_INVALID_ARG;
    }

    int32_t max_shift_px = (config && config->max_shift_px > 0) ? config->max_shift_px : 32;
    uint32_t pair_w = readers[ref_index].info.active_width / 2u;
    uint32_t pair_h = readers[ref_index].info.active_height / 2u;
    if (pair_w < 8u || pair_h < 8u) {
        return S9_OK;
    }

    /*
     * On multi-strip V8 files (DC-S9 2-strip 24MP: Strip 0 left, Strip 1 right),
     * restrict translation alignment to Strip 0 (full vertical height, left half ~12 MP).
     * Full vertical height preserves sky+foreground texture for reliable shift estimation
     * while avoiding Strip 1 reads altogether (~2x less alignment I/O).
     */
    bool strip0_only = (readers[ref_index].info.packing == S9_RAW_PACK_PANA_V8 &&
                        readers[ref_index].info.v8.strips_h >= 2u &&
                        pair_w >= 512u);
    uint32_t align_pair_w = strip0_only ? (pair_w / 2u - 16u) : pair_w;
    /* Stop V8 decode right past optical center + mid-foreground (62.5% height), saving 37.5% alignment I/O */
    uint32_t align_pair_h = (strip0_only && pair_h >= 1024u) ? (pair_h * 5u / 8u) : pair_h;

    uint32_t bin_x = (align_pair_w + S9_THUMB_MAX_W - 1u) / S9_THUMB_MAX_W;
    uint32_t bin_y = (align_pair_h + S9_THUMB_MAX_H - 1u) / S9_THUMB_MAX_H;
    uint32_t bin = (bin_x > bin_y) ? bin_x : bin_y;
    if (bin < 1u) bin = 1u;

    uint32_t tw = align_pair_w / bin;
    uint32_t th = align_pair_h / bin;
    if (tw < 8u || th < 8u) return S9_OK;

    uint32_t fine_w = (align_pair_w < S9_FINE_QUAD_W) ? align_pair_w : S9_FINE_QUAD_W;
    uint32_t fine_h = (align_pair_h < S9_FINE_QUAD_H) ? align_pair_h : S9_FINE_QUAD_H;
    uint32_t fine_x0 = (align_pair_w - fine_w) / 2u;
    /* Anchor fine patch at optical sensor center (pair_h / 2) whenever covered by coarse pass */
    uint32_t opt_cy = (pair_h > fine_h) ? ((pair_h - fine_h) / 2u) : 0u;
    uint32_t fine_y0 = (opt_cy + fine_h <= th * bin) ? opt_cy : ((align_pair_h - fine_h) / 2u);
    bool use_fine = (bin > 1u && fine_y0 + fine_h <= th * bin);

    if (strip0_only) {
        uint32_t x_hi = readers[ref_index].info.crop_left + align_pair_w * 2u;
        for (size_t k = 0; k < frame_count; ++k) {
            if (readers[k].v8) {
                s9_v8_set_x_window(readers[k].v8, 0u, x_hi);
            }
        }
    }

    s9_green_thumb_t ref_coarse;
    s9_green_thumb_t ref_fine;
    memset(&ref_fine, 0, sizeof(ref_fine));
    int rc = build_green_thumbs_one_pass(&readers[ref_index], exposure_ratios[ref_index],
                                         tw, th, bin,
                                         fine_x0, fine_y0, fine_w, fine_h,
                                         a, &ref_coarse, use_fine ? &ref_fine : NULL);
    if (rc != S9_OK) {
        if (strip0_only) {
            for (size_t k = 0; k < frame_count; ++k) {
                if (readers[k].v8) s9_v8_set_x_window(readers[k].v8, 0u, readers[k].info.raw_width);
            }
        }
        return rc;
    }

    int32_t coarse_radius = (max_shift_px / (int32_t)(2u * bin)) + 1;
    if (coarse_radius < 1) coarse_radius = 1;

    for (size_t i = 0; i < frame_count; ++i) {
        if (i == ref_index) continue;

        s9_green_thumb_t cur_coarse;
        s9_green_thumb_t cur_fine;
        memset(&cur_fine, 0, sizeof(cur_fine));
        rc = build_green_thumbs_one_pass(&readers[i], exposure_ratios[i],
                                         tw, th, bin,
                                         fine_x0, fine_y0, fine_w, fine_h,
                                         a, &cur_coarse, use_fine ? &cur_fine : NULL);
        if (rc != S9_OK) break;

        int32_t cdx = 0, cdy = 0;
        float conf = 0.0f;
        search_sad(&ref_coarse, &cur_coarse, 0, 0, coarse_radius, &cdx, &cdy, &conf);
        s9_free(a, cur_coarse.pix);

        int32_t quad_dx = cdx * (int32_t)bin;
        int32_t quad_dy = cdy * (int32_t)bin;

        if (use_fine && ref_fine.pix && cur_fine.pix) {
            int32_t fine_radius = (int32_t)bin + 2;
            int32_t fdx = quad_dx, fdy = quad_dy;
            search_sad(&ref_fine, &cur_fine, quad_dx, quad_dy, fine_radius, &fdx, &fdy, &conf);
            quad_dx = fdx;
            quad_dy = fdy;
        }
        s9_free(a, cur_fine.pix);

        /* Clamp to max_shift_px and convert Bayer quads -> even full-res pixels */
        int32_t px_dx = quad_dx * 2;
        int32_t px_dy = quad_dy * 2;
        int32_t max_even = s9_align_snap_even(max_shift_px);
        if (px_dx > max_even) px_dx = max_even;
        if (px_dx < -max_even) px_dx = -max_even;
        if (px_dy > max_even) px_dy = max_even;
        if (px_dy < -max_even) px_dy = -max_even;

        out_offsets[i].dx = px_dx;
        out_offsets[i].dy = px_dy;
        out_offsets[i].confidence = conf;
    }

    if (strip0_only) {
        for (size_t k = 0; k < frame_count; ++k) {
            if (readers[k].v8) {
                s9_v8_set_x_window(readers[k].v8, 0u, readers[k].info.raw_width);
            }
        }
    }

    s9_free(a, ref_fine.pix);
    s9_free(a, ref_coarse.pix);
    return rc;
}
