#include "s9hdr/s9hdr.h"
#include "rw2_v8_internal.h"

#include <math.h>
#include <string.h>

#if defined(__aarch64__) || defined(__ARM_NEON)
#include <arm_neon.h>
#define S9_HAVE_NEON 1
#else
#define S9_HAVE_NEON 0
#endif

#if defined(_MSC_VER)
#include <intrin.h>
static inline int32_t s9_raw_load_acq(const volatile int32_t *p) {
    int32_t v = *p;
    _ReadWriteBarrier();
    return v;
}
static inline void s9_raw_store_rel(volatile int32_t *p, int32_t v) {
    _ReadWriteBarrier();
    *p = v;
    _mm_mfence();
}
static inline void s9_raw_cpu_relax(void) {
    _mm_pause();
}
#else
static inline int32_t s9_raw_load_acq(const volatile int32_t *p) {
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}
static inline void s9_raw_store_rel(volatile int32_t *p, int32_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}
static inline void s9_raw_cpu_relax(void) {
#if defined(__aarch64__)
    __asm__ volatile("yield" ::: "memory");
#endif
}
#endif

#if defined(__GNUC__) || defined(__clang__)
#define S9_RAW_NOINLINE __attribute__((noinline))
#else
#define S9_RAW_NOINLINE
#endif

void s9_fuse_config_default(s9_fuse_config_t *cfg) {
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->manual_ev = NULL;
    cfg->ref_index = -1;
    cfg->output_format = S9_OUT_DNG_16;
    cfg->rw2_tonemap = S9_TM_HIGHLIGHT_ROLLOFF;
    cfg->rw2_shoulder = 0.65f;
    cfg->deghost_strength = 1.0f;
    cfg->sat_start = 0.90f;
    cfg->sat_end = 0.98f;
    cfg->band_rows = S9_DEFAULT_BAND_ROWS;
    cfg->align.mode = S9_ALIGN_NONE;
    cfg->align.max_shift_px = 32;
    cfg->align.gyro_hints = NULL;
}

static int compute_raw_evs(const s9_rw2_reader_t *readers, size_t n,
                           const double *manual_ev, double *raw_ev) {
    if (manual_ev) {
        for (size_t i = 0; i < n; ++i) {
            raw_ev[i] = manual_ev[i];
        }
        return S9_OK;
    }

    /* Try full EXIF radiometric exposure first: EV_rel = log2(shutter * ISO / f_number^2) */
    bool all_have_shutter = true;
    for (size_t i = 0; i < n; ++i) {
        if (!readers[i].info.has_exposure_time || readers[i].info.exposure_time_sec <= 0.0) {
            all_have_shutter = false;
            break;
        }
    }
    if (all_have_shutter) {
        for (size_t i = 0; i < n; ++i) {
            double t = readers[i].info.exposure_time_sec;
            double iso = (readers[i].info.has_iso && readers[i].info.iso > 0)
                             ? (double)readers[i].info.iso
                             : 100.0;
            double f = (readers[i].info.has_f_number && readers[i].info.f_number > 0.0)
                           ? readers[i].info.f_number
                           : 2.8;
            raw_ev[i] = log2((t * iso) / (f * f));
        }
        return S9_OK;
    }

    /* Fallback to ExposureBiasValue */
    bool all_have_bias = true;
    for (size_t i = 0; i < n; ++i) {
        if (!readers[i].info.has_exposure_bias) {
            all_have_bias = false;
            break;
        }
    }
    if (all_have_bias) {
        for (size_t i = 0; i < n; ++i) {
            raw_ev[i] = readers[i].info.exposure_bias_ev;
        }
        return S9_OK;
    }

    /* Default to equal exposure if neither manual EV nor EXIF is present */
    for (size_t i = 0; i < n; ++i) {
        raw_ev[i] = 0.0;
    }
    return S9_OK;
}

static size_t pick_median_ev_index(const double *raw_ev, size_t n) {
    size_t idx[S9_MAX_BRACKET_FRAMES];
    for (size_t i = 0; i < n; ++i) idx[i] = i;
    /* Insertion sort (n <= 9) */
    for (size_t i = 1; i < n; ++i) {
        size_t key = idx[i];
        size_t j = i;
        while (j > 0 && raw_ev[idx[j - 1]] > raw_ev[key]) {
            idx[j] = idx[j - 1];
            --j;
        }
        idx[j] = key;
    }
    return idx[n / 2u];
}

static inline float highlight_rolloff_c1(float u, float shoulder, float u_max) {
    if (u <= shoulder) return u;
    if (u >= u_max) return 1.0f;
    float t = u - shoulder;
    float T = u_max - shoulder;
    float H = 1.0f - shoulder;
    if (T <= H + 1e-6f) {
        return (u < 1.0f) ? u : 1.0f;
    }
    float denom = H + (1.0f - H / T) * t;
    return shoulder + (H * t) / denom;
}

typedef struct s9_fuse_params {
    size_t frame_count;
    size_t ref_idx;
    float sat_start;
    float sat_end;
    float inv_sat_span;
    float deghost_strength;
    float dg_c_mag;
    float dg_c_sig;
    float dg_c_sig2;
    float f_gain[S9_MAX_BRACKET_FRAMES];
    float f_inv_gain[S9_MAX_BRACKET_FRAMES];
    float f_inv_gain_sq[S9_MAX_BRACKET_FRAMES];
    float f_gain_sq[S9_MAX_BRACKET_FRAMES];
    float f_read_var[S9_MAX_BRACKET_FRAMES];
    float f_bl[S9_MAX_BRACKET_FRAMES][4];
    float f_inv_span[S9_MAX_BRACKET_FRAMES][4];
    s9_align_offset_t offsets[S9_MAX_BRACKET_FRAMES];
} s9_fuse_params_t;

/*
 * Fuse one Bayer sample at coordinate (x, c) across all frames in O(1) RAM,
 * combining inverse-variance photon+read-noise MLE weights with reference-anchored
 * motion de-ghosting. Uses exact squared-variance rejection so >99% of pixels
 * avoid sqrtf() and fdiv completely.
 */
static inline float fuse_one_pixel(const s9_fuse_params_t *p,
                                   uint16_t *const *in_rows,
                                   const bool *row_valid,
                                   int64_t x,
                                   int64_t x_min,
                                   int64_t x_max,
                                   uint32_t c,
                                   uint64_t *all_clipped,
                                   uint64_t *deghosted) {
    /* Reference frame anchor for motion de-ghosting (offsets[ref_idx] == (0,0)) */
    bool have_ref_anchor = false;
    float ref_e = 0.0f;
    float ref_var = 0.0f;
    if (p->deghost_strength > 0.0f && row_valid[p->ref_idx] && x >= x_min && x < x_max) {
        float r_lin = (float)in_rows[p->ref_idx][(uint32_t)x] - p->f_bl[p->ref_idx][c];
        float r_pos = (r_lin > 0.0f) ? r_lin : 0.0f;
        float r_u = r_pos * p->f_inv_span[p->ref_idx][c];
        if (r_u < p->sat_start) {
            have_ref_anchor = true;
            ref_e = r_lin; /* gain[ref_idx] == 1.0 */
            ref_var = r_pos + p->f_read_var[p->ref_idx];
        }
    }

    float sum_w = 0.0f;
    float sum_we = 0.0f;
    float fallback_e = 0.0f;
    float best_fallback_gain = 1e30f;
    bool pixel_deghosted = false;

    for (size_t i = 0; i < p->frame_count; ++i) {
        if (!row_valid[i]) continue;
        int64_t src_x = x + (int64_t)p->offsets[i].dx;
        if (src_x < x_min || src_x >= x_max) continue;

        float lin = (float)in_rows[i][(uint32_t)src_x] - p->f_bl[i][c];
        float clamped_lin = (lin > 0.0f) ? lin : 0.0f;
        float u = clamped_lin * p->f_inv_span[i][c];
        float e_est = lin * p->f_inv_gain[i];

        if (p->f_gain[i] < best_fallback_gain) {
            best_fallback_gain = p->f_gain[i];
            fallback_e = clamped_lin * p->f_inv_gain[i];
        }

        float w_sat;
        if (u <= p->sat_start) {
            w_sat = 1.0f;
        } else if (u >= p->sat_end) {
            continue;
        } else {
            float t = (u - p->sat_start) * p->inv_sat_span;
            w_sat = 1.0f - (3.0f * t * t - 2.0f * t * t * t);
        }

        float w_ghost = 1.0f;
        if (have_ref_anchor && i != p->ref_idx) {
            float diff = fabsf(e_est - ref_e);
            float ref_mag = (ref_e > 0.0f) ? ref_e : 0.0f;
            float est_mag = (e_est > 0.0f) ? e_est : 0.0f;
            float max_mag = (ref_mag > est_mag) ? ref_mag : est_mag;
            float mag_term = p->dg_c_mag * max_mag;
            if (diff > mag_term) {
                float rem = diff - mag_term;
                float var_sum = ref_var + (clamped_lin + p->f_read_var[i]) * p->f_inv_gain_sq[i];
                if (rem * rem > p->dg_c_sig2 * var_sum) {
                    float tol = p->dg_c_sig * sqrtf(var_sum) + mag_term;
                    if (tol < 1.0f) tol = 1.0f;
                    float z = diff / tol;
                    if (z > 1.0f) {
                        float ex = z - 1.0f;
                        float ex2 = ex * ex;
                        w_ghost = 1.0f / (1.0f + 4.0f * ex2 * ex2);
                        if (w_ghost < 0.5f) pixel_deghosted = true;
                    }
                }
            }
        }

        /* Inverse-variance MLE weight: gain^2 / (signal + read_noise_var) */
        float w = w_sat * w_ghost * p->f_gain_sq[i] / (clamped_lin + p->f_read_var[i]);
        sum_w += w;
        sum_we += w * e_est;
    }

    if (pixel_deghosted) {
        *deghosted += 1u;
    }

    if (sum_w > 0.0f) {
        return sum_we / sum_w;
    }
    *all_clipped += 1u;
    return fallback_e;
}

#if S9_HAVE_NEON && defined(__aarch64__)
/* Pipelined 24-bit accurate reciprocal division (avoids non-pipelined Cortex-A53 FDIV stalls) */
static inline float32x4_t fast_vdivq_f32(float32x4_t num, float32x4_t den) {
    float32x4_t r = vrecpeq_f32(den);
    r = vmulq_f32(vrecpsq_f32(den, r), r);
    r = vmulq_f32(vrecpsq_f32(den, r), r);
    return vmulq_f32(num, r);
}

/* 1-step reciprocal (~16-bit precision, 0.0015% max rel err) for smooth SNR weights */
static inline float32x4_t fast_wdivq_f32(float32x4_t num, float32x4_t den) {
    float32x4_t r = vrecpeq_f32(den);
    r = vmulq_f32(vrecpsq_f32(den, r), r);
    return vmulq_f32(num, r);
}

/* Dedicated register-resident unrolled 3-frame AEB fast path (< 400B stack, zero inner frame loop) */
static __attribute__((noinline)) void fuse_active_span_neon_3f(const s9_fuse_params_t *p,
                                                               uint16_t *const *in_rows,
                                                               const bool *row_valid,
                                                               uint32_t cur_x, uint32_t vec_end,
                                                               uint32_t rect_x0, uint32_t crop_l,
                                                               uint32_t row_c_base,
                                                               int64_t sx_lo, int64_t sx_hi,
                                                               float *out_e,
                                                               uint64_t *all_clipped,
                                                               uint64_t *deghosted) {
    uint32_t c0 = row_c_base;
    uint32_t c1 = row_c_base | 1u;
    const size_t ridx = p->ref_idx;
    const size_t o1   = (ridx == 0u) ? 1u : 0u;
    const size_t o2   = (ridx == 2u) ? 1u : 2u;

    const float bl_r[4]  = { p->f_bl[ridx][c0], p->f_bl[ridx][c1], p->f_bl[ridx][c0], p->f_bl[ridx][c1] };
    const float bl_1[4]  = { p->f_bl[o1][c0],   p->f_bl[o1][c1],   p->f_bl[o1][c0],   p->f_bl[o1][c1]   };
    const float bl_2[4]  = { p->f_bl[o2][c0],   p->f_bl[o2][c1],   p->f_bl[o2][c0],   p->f_bl[o2][c1]   };
    const float isp_r[4] = { p->f_inv_span[ridx][c0], p->f_inv_span[ridx][c1], p->f_inv_span[ridx][c0], p->f_inv_span[ridx][c1] };
    const float isp_1[4] = { p->f_inv_span[o1][c0],   p->f_inv_span[o1][c1],   p->f_inv_span[o1][c0],   p->f_inv_span[o1][c1]   };
    const float isp_2[4] = { p->f_inv_span[o2][c0],   p->f_inv_span[o2][c1],   p->f_inv_span[o2][c0],   p->f_inv_span[o2][c1]   };

    const uint16_t *row_r  = in_rows[ridx] + p->offsets[ridx].dx;
    const uint16_t *row_o1 = in_rows[o1]   + p->offsets[o1].dx;
    const uint16_t *row_o2 = in_rows[o2]   + p->offsets[o2].dx;

    const float32x4_t v_zero    = vdupq_n_f32(0.0f);
    const float32x4_t v_one     = vdupq_n_f32(1.0f);
    const float32x4_t v_two     = vdupq_n_f32(2.0f);
    const float32x4_t v_three   = vdupq_n_f32(3.0f);
    const float32x4_t v_sat_s   = vdupq_n_f32(p->sat_start);
    const float32x4_t v_inv_sat = vdupq_n_f32(p->inv_sat_span);
    const float32x4_t v_dg_mag  = vdupq_n_f32(p->dg_c_mag);
    const float32x4_t v_dg_sig2 = vdupq_n_f32(p->dg_c_sig2);
    const bool do_dg            = (p->deghost_strength > 0.0f);

    const float32x4_t v_ref_bl    = vld1q_f32(bl_r);
    const float32x4_t v_bl_1      = vld1q_f32(bl_1);
    const float32x4_t v_bl_2      = vld1q_f32(bl_2);
    const float32x4_t v_ref_ispan = vld1q_f32(isp_r);
    const float32x4_t v_isp_1     = vld1q_f32(isp_1);
    const float32x4_t v_isp_2     = vld1q_f32(isp_2);
    const float32x4_t v_ig_r      = vdupq_n_f32(p->f_inv_gain[ridx]);
    const float32x4_t v_ig_1      = vdupq_n_f32(p->f_inv_gain[o1]);
    const float32x4_t v_ig_2      = vdupq_n_f32(p->f_inv_gain[o2]);
    const float32x4_t v_gsq_r     = vdupq_n_f32(p->f_gain_sq[ridx]);
    const float32x4_t v_gsq_1     = vdupq_n_f32(p->f_gain_sq[o1]);
    const float32x4_t v_gsq_2     = vdupq_n_f32(p->f_gain_sq[o2]);
    const float32x4_t v_igsq_1    = vdupq_n_f32(p->f_inv_gain_sq[o1]);
    const float32x4_t v_igsq_2    = vdupq_n_f32(p->f_inv_gain_sq[o2]);
    const float32x4_t v_ref_rvar  = vdupq_n_f32(p->f_read_var[ridx]);
    const float32x4_t v_rvar_1    = vdupq_n_f32(p->f_read_var[o1]);
    const float32x4_t v_rvar_2    = vdupq_n_f32(p->f_read_var[o2]);

    float a_diff[4], a_magt[4], a_vsum[4], a_wg[4];
    uint32_t a_sus[4], a_hit[4];

    for (; cur_x + 4u <= vec_end; cur_x += 4u) {
        uint16x4_t r16 = vld1_u16(row_r + cur_x);
        float32x4_t r_lin = vsubq_f32(vcvtq_f32_u32(vmovl_u16(r16)), v_ref_bl);
        float32x4_t r_pos = vmaxq_f32(r_lin, v_zero);
        float32x4_t r_u   = vmulq_f32(r_pos, v_ref_ispan);
        float32x4_t r_e   = vmulq_f32(r_lin, v_ig_r);
        float32x4_t r_var = vaddq_f32(r_pos, v_ref_rvar);

        float32x4_t rt  = vminq_f32(vmaxq_f32(vmulq_f32(vsubq_f32(r_u, v_sat_s), v_inv_sat), v_zero), v_one);
        float32x4_t rt2 = vmulq_f32(rt, rt);
        float32x4_t r_wsat = vsubq_f32(v_one, vmulq_f32(rt2, vsubq_f32(v_three, vmulq_f32(v_two, rt))));
        float32x4_t v_sum_w  = fast_wdivq_f32(vmulq_f32(r_wsat, v_gsq_r), r_var);
        float32x4_t v_sum_we = vmulq_f32(v_sum_w, r_e);
        uint32x4_t v_has_anchor = vcltq_f32(r_u, v_sat_s);
        uint32x4_t v_dg_hit = vdupq_n_u32(0u);

        #define FUSE_NONREF_FRAME(ROW_PTR, VBL, VISP, VIG, VGSQ, VIGSQ, VRVAR) do { \
            uint16x4_t p16_ = vld1_u16((ROW_PTR) + cur_x); \
            float32x4_t lin_ = vsubq_f32(vcvtq_f32_u32(vmovl_u16(p16_)), (VBL)); \
            float32x4_t pos_ = vmaxq_f32(lin_, v_zero); \
            float32x4_t u_   = vmulq_f32(pos_, (VISP)); \
            float32x4_t e_   = vmulq_f32(lin_, (VIG)); \
            float32x4_t t_   = vminq_f32(vmaxq_f32(vmulq_f32(vsubq_f32(u_, v_sat_s), v_inv_sat), v_zero), v_one); \
            float32x4_t t2_  = vmulq_f32(t_, t_); \
            float32x4_t ws_  = vsubq_f32(v_one, vmulq_f32(t2_, vsubq_f32(v_three, vmulq_f32(v_two, t_)))); \
            float32x4_t rv_  = vaddq_f32(pos_, (VRVAR)); \
            float32x4_t wg_  = v_one; \
            if (do_dg) { \
                float32x4_t v_diff = vabdq_f32(e_, r_e); \
                float32x4_t v_maxm = vmaxq_f32(vmaxq_f32(r_e, v_zero), vmaxq_f32(e_, v_zero)); \
                float32x4_t v_magt = vmulq_f32(v_dg_mag, v_maxm); \
                float32x4_t v_rem  = vmaxq_f32(vsubq_f32(v_diff, v_magt), v_zero); \
                float32x4_t v_vsum = vmlaq_f32(r_var, rv_, (VIGSQ)); \
                uint32x4_t v_sus = vandq_u32(v_has_anchor, \
                                             vcgtq_f32(vmulq_f32(v_rem, v_rem), vmulq_f32(v_dg_sig2, v_vsum))); \
                if (vmaxvq_u32(v_sus) != 0u) { \
                    vst1q_f32(a_diff, v_diff); vst1q_f32(a_magt, v_magt); \
                    vst1q_f32(a_vsum, v_vsum); vst1q_u32(a_sus, v_sus); \
                    for (int ln = 0; ln < 4; ++ln) { \
                        a_wg[ln] = 1.0f; a_hit[ln] = 0u; \
                        if (a_sus[ln]) { \
                            float tol = p->dg_c_sig * sqrtf(a_vsum[ln]) + a_magt[ln]; \
                            if (tol < 1.0f) tol = 1.0f; \
                            float z = a_diff[ln] / tol; \
                            if (z > 1.0f) { \
                                float ex = z - 1.0f, ex2 = ex * ex; \
                                a_wg[ln] = 1.0f / (1.0f + 4.0f * ex2 * ex2); \
                                if (a_wg[ln] < 0.5f) a_hit[ln] = 1u; \
                            } \
                        } \
                    } \
                    wg_ = vld1q_f32(a_wg); \
                    v_dg_hit = vorrq_u32(v_dg_hit, vld1q_u32(a_hit)); \
                } \
            } \
            float32x4_t w_ = fast_wdivq_f32(vmulq_f32(vmulq_f32(ws_, wg_), (VGSQ)), rv_); \
            v_sum_w  = vaddq_f32(v_sum_w, w_); \
            v_sum_we = vmlaq_f32(v_sum_we, w_, e_); \
        } while (0)

        FUSE_NONREF_FRAME(row_o1, v_bl_1, v_isp_1, v_ig_1, v_gsq_1, v_igsq_1, v_rvar_1);
        FUSE_NONREF_FRAME(row_o2, v_bl_2, v_isp_2, v_ig_2, v_gsq_2, v_igsq_2, v_rvar_2);
        #undef FUSE_NONREF_FRAME

        if (vmaxvq_u32(v_dg_hit) != 0u) {
            vst1q_u32(a_hit, v_dg_hit);
            *deghosted += (uint64_t)(a_hit[0] + a_hit[1] + a_hit[2] + a_hit[3]);
        }

        uint32x4_t v_ok = vcgtq_f32(v_sum_w, v_zero);
        if (vminvq_u32(v_ok) != 0u) {
            vst1q_f32(out_e + (cur_x - rect_x0), fast_vdivq_f32(v_sum_we, v_sum_w));
        } else {
            for (uint32_t ln = 0; ln < 4u; ++ln) {
                uint32_t px = cur_x + ln;
                uint32_t c = row_c_base | ((px - crop_l) & 1u);
                out_e[px - rect_x0] = fuse_one_pixel(p, in_rows, row_valid, (int64_t)px,
                                                     sx_lo, sx_hi, c, all_clipped, deghosted);
            }
        }
    }
}

static __attribute__((noinline)) void fuse_active_span_neon_nf(const s9_fuse_params_t *p,
                                                               uint16_t *const *in_rows,
                                                               const bool *row_valid,
                                                               uint32_t cur_x, uint32_t vec_end,
                                                               uint32_t x_end,
                                                               uint32_t rect_x0, uint32_t crop_l,
                                                               uint32_t row_c_base,
                                                               int64_t sx_lo, int64_t sx_hi,
                                                               float *out_e,
                                                               uint64_t *all_clipped,
                                                               uint64_t *deghosted);

/*
 * AArch64 NEON 4-pixel-wide vectorized interior row fuser.
 * Processes 2 Bayer pairs [c0, c1, c0, c1] per iteration using native ARMv8
 * 4-wide FMLA/FDIV and fast squared-variance de-ghosting rejection (0 sqrtf on >99% vectors).
 */
static __attribute__((noinline)) void fuse_active_span_neon(const s9_fuse_params_t *p,
                                  uint16_t *const *in_rows,
                                  const bool *row_valid,
                                  uint32_t x_start,
                                  uint32_t x_end,
                                  uint32_t crop_l,
                                  uint32_t row_c_base,
                                  int64_t sx_lo,
                                  int64_t sx_hi,
                                  float *out_e,
                                  uint32_t rect_x0,
                                  uint64_t *all_clipped,
                                  uint64_t *deghosted) {
    /* Verify all frames have valid rows and compute safe interior [ix0, ix1) */
    bool all_valid = true;
    int64_t ix0 = (int64_t)x_start;
    int64_t ix1 = (int64_t)x_end;
    for (size_t i = 0; i < p->frame_count; ++i) {
        if (!row_valid[i]) {
            all_valid = false;
            break;
        }
        int64_t fl = sx_lo - (int64_t)p->offsets[i].dx;
        int64_t fh = sx_hi - (int64_t)p->offsets[i].dx;
        if (fl > ix0) ix0 = fl;
        if (fh < ix1) ix1 = fh;
    }
    if (!all_valid || ix1 - ix0 < 8) {
        for (uint32_t x = x_start; x < x_end; ++x) {
            uint32_t c = row_c_base | ((x - crop_l) & 1u);
            out_e[x - rect_x0] = fuse_one_pixel(p, in_rows, row_valid, (int64_t)x,
                                                sx_lo, sx_hi, c, all_clipped, deghosted);
        }
        return;
    }

    /* Scalar lead-in up to even Bayer offset */
    uint32_t cur_x = x_start;
    uint32_t vec_start = (uint32_t)ix0;
    if (((vec_start - crop_l) & 1u) != 0u) vec_start++;
    while (cur_x < vec_start) {
        uint32_t c = row_c_base | ((cur_x - crop_l) & 1u);
        out_e[cur_x - rect_x0] = fuse_one_pixel(p, in_rows, row_valid, (int64_t)cur_x,
                                                sx_lo, sx_hi, c, all_clipped, deghosted);
        cur_x++;
    }

    uint32_t vec_end = (uint32_t)ix1;
    if (p->frame_count == 3u) {
        uint32_t nvec = ((vec_end - cur_x) & ~3u);
        fuse_active_span_neon_3f(p, in_rows, row_valid, cur_x, vec_end, rect_x0,
                                 crop_l, row_c_base, sx_lo, sx_hi, out_e, all_clipped, deghosted);
        cur_x += nvec;
        while (cur_x < x_end) {
            uint32_t c = row_c_base | ((cur_x - crop_l) & 1u);
            out_e[cur_x - rect_x0] = fuse_one_pixel(p, in_rows, row_valid, (int64_t)cur_x,
                                                    sx_lo, sx_hi, c, all_clipped, deghosted);
            cur_x++;
        }
        return;
    }

    fuse_active_span_neon_nf(p, in_rows, row_valid, cur_x, vec_end, x_end,
                             rect_x0, crop_l, row_c_base, sx_lo, sx_hi,
                             out_e, all_clipped, deghosted);
}

static __attribute__((noinline)) void fuse_active_span_neon_nf(const s9_fuse_params_t *p,
                                                               uint16_t *const *in_rows,
                                                               const bool *row_valid,
                                                               uint32_t cur_x, uint32_t vec_end,
                                                               uint32_t x_end,
                                                               uint32_t rect_x0, uint32_t crop_l,
                                                               uint32_t row_c_base,
                                                               int64_t sx_lo, int64_t sx_hi,
                                                               float *out_e,
                                                               uint64_t *all_clipped,
                                                               uint64_t *deghosted) {
    uint32_t c0 = row_c_base;
    uint32_t c1 = row_c_base | 1u;

    const float32x4_t v_zero = vdupq_n_f32(0.0f);
    const float32x4_t v_one = vdupq_n_f32(1.0f);
    const float32x4_t v_two = vdupq_n_f32(2.0f);
    const float32x4_t v_three = vdupq_n_f32(3.0f);
    const float32x4_t v_sat_s = vdupq_n_f32(p->sat_start);
    const float32x4_t v_inv_sat = vdupq_n_f32(p->inv_sat_span);
    const float32x4_t v_dg_mag = vdupq_n_f32(p->dg_c_mag);
    const float32x4_t v_dg_sig2 = vdupq_n_f32(p->dg_c_sig2);
    const bool do_dg = (p->deghost_strength > 0.0f);
    const size_t ridx = p->ref_idx;

    float bl_pair[S9_MAX_BRACKET_FRAMES][4];
    float ispan_pair[S9_MAX_BRACKET_FRAMES][4];
    for (size_t i = 0; i < p->frame_count; ++i) {
        bl_pair[i][0] = p->f_bl[i][c0];
        bl_pair[i][1] = p->f_bl[i][c1];
        bl_pair[i][2] = p->f_bl[i][c0];
        bl_pair[i][3] = p->f_bl[i][c1];
        ispan_pair[i][0] = p->f_inv_span[i][c0];
        ispan_pair[i][1] = p->f_inv_span[i][c1];
        ispan_pair[i][2] = p->f_inv_span[i][c0];
        ispan_pair[i][3] = p->f_inv_span[i][c1];
    }

    const float32x4_t v_ref_bl    = vld1q_f32(bl_pair[ridx]);
    const float32x4_t v_ref_ispan = vld1q_f32(ispan_pair[ridx]);
    const float32x4_t v_ref_rvar  = vdupq_n_f32(p->f_read_var[ridx]);

    for (; cur_x + 4u <= vec_end; cur_x += 4u) {
        float32x4_t v_ref_e = v_zero;
        float32x4_t v_ref_var = v_zero;
        uint32x4_t v_has_anchor = vdupq_n_u32(0u);
        if (do_dg) {
            uint16x4_t r16 = vld1_u16(in_rows[ridx] + cur_x);
            float32x4_t r_lin = vsubq_f32(vcvtq_f32_u32(vmovl_u16(r16)), v_ref_bl);
            float32x4_t r_pos = vmaxq_f32(r_lin, v_zero);
            float32x4_t r_u = vmulq_f32(r_pos, v_ref_ispan);
            v_has_anchor = vcltq_f32(r_u, v_sat_s);
            v_ref_e = r_lin;
            v_ref_var = vaddq_f32(r_pos, v_ref_rvar);
        }

        float32x4_t v_sum_w = v_zero;
        float32x4_t v_sum_we = v_zero;
        uint32x4_t v_dg_hit = vdupq_n_u32(0u);

        for (size_t i = 0; i < p->frame_count; ++i) {
            uint32_t sx = (uint32_t)((int64_t)cur_x + (int64_t)p->offsets[i].dx);
            uint16x4_t p16 = vld1_u16(in_rows[i] + sx);
            float32x4_t v_lin = vsubq_f32(vcvtq_f32_u32(vmovl_u16(p16)), vld1q_f32(bl_pair[i]));
            float32x4_t v_clamped = vmaxq_f32(v_lin, v_zero);
            float32x4_t v_u = vmulq_f32(v_clamped, vld1q_f32(ispan_pair[i]));
            float32x4_t v_e = vmulq_f32(v_lin, vdupq_n_f32(p->f_inv_gain[i]));

            /* Smooth saturation weight: 1 - (3t^2 - 2t^3), t = clamp((u-sat_s)*inv_sat, 0, 1) */
            float32x4_t v_t = vminq_f32(vmaxq_f32(vmulq_f32(vsubq_f32(v_u, v_sat_s), v_inv_sat), v_zero), v_one);
            float32x4_t v_t2 = vmulq_f32(v_t, v_t);
            float32x4_t v_wsat = vsubq_f32(v_one, vmulq_f32(v_t2, vsubq_f32(v_three, vmulq_f32(v_two, v_t))));

            float32x4_t v_wghost = v_one;
            float32x4_t v_rvar_i = vaddq_f32(v_clamped, vdupq_n_f32(p->f_read_var[i]));
            if (do_dg && i != ridx) {
                float32x4_t v_diff = vabdq_f32(v_e, v_ref_e);
                float32x4_t v_maxm = vmaxq_f32(vmaxq_f32(v_ref_e, v_zero), vmaxq_f32(v_e, v_zero));
                float32x4_t v_magt = vmulq_f32(v_dg_mag, v_maxm);
                float32x4_t v_rem = vmaxq_f32(vsubq_f32(v_diff, v_magt), v_zero);
                float32x4_t v_vsum = vmlaq_f32(v_ref_var, v_rvar_i, vdupq_n_f32(p->f_inv_gain_sq[i]));
                uint32x4_t v_sus = vandq_u32(v_has_anchor,
                                             vcgtq_f32(vmulq_f32(v_rem, v_rem),
                                                       vmulq_f32(v_dg_sig2, v_vsum)));
                if (vmaxvq_u32(v_sus) != 0u) {
                    float a_diff[4], a_magt[4], a_vsum[4], a_wg[4];
                    uint32_t a_sus[4];
                    vst1q_f32(a_diff, v_diff);
                    vst1q_f32(a_magt, v_magt);
                    vst1q_f32(a_vsum, v_vsum);
                    vst1q_u32(a_sus, v_sus);
                    uint32_t a_hit[4] = {0u, 0u, 0u, 0u};
                    for (int ln = 0; ln < 4; ++ln) {
                        a_wg[ln] = 1.0f;
                        if (a_sus[ln]) {
                            float tol = p->dg_c_sig * sqrtf(a_vsum[ln]) + a_magt[ln];
                            if (tol < 1.0f) tol = 1.0f;
                            float z = a_diff[ln] / tol;
                            if (z > 1.0f) {
                                float ex = z - 1.0f;
                                float ex2 = ex * ex;
                                a_wg[ln] = 1.0f / (1.0f + 4.0f * ex2 * ex2);
                                if (a_wg[ln] < 0.5f) a_hit[ln] = 1u;
                            }
                        }
                    }
                    v_wghost = vld1q_f32(a_wg);
                    v_dg_hit = vorrq_u32(v_dg_hit, vld1q_u32(a_hit));
                }
            }

            float32x4_t v_w = fast_vdivq_f32(vmulq_f32(vmulq_f32(v_wsat, v_wghost),
                                                       vdupq_n_f32(p->f_gain_sq[i])),
                                             v_rvar_i);
            v_sum_w = vaddq_f32(v_sum_w, v_w);
            v_sum_we = vmlaq_f32(v_sum_we, v_w, v_e);
        }

        if (vmaxvq_u32(v_dg_hit) != 0u) {
            uint32_t a_hit[4];
            vst1q_u32(a_hit, v_dg_hit);
            *deghosted += (uint64_t)(a_hit[0] + a_hit[1] + a_hit[2] + a_hit[3]);
        }

        uint32x4_t v_ok = vcgtq_f32(v_sum_w, v_zero);
        if (vminvq_u32(v_ok) != 0u) {
            vst1q_f32(out_e + (cur_x - rect_x0), fast_vdivq_f32(v_sum_we, v_sum_w));
        } else {
            /* Rare all-clipped lane(s): scalar fallback */
            for (uint32_t ln = 0; ln < 4u; ++ln) {
                uint32_t xx = cur_x + ln;
                uint32_t c = row_c_base | ((xx - crop_l) & 1u);
                out_e[xx - rect_x0] = fuse_one_pixel(p, in_rows, row_valid, (int64_t)xx,
                                                     sx_lo, sx_hi, c, all_clipped, deghosted);
            }
        }
    }

    /* Scalar tail */
    while (cur_x < x_end) {
        uint32_t c = row_c_base | ((cur_x - crop_l) & 1u);
        out_e[cur_x - rect_x0] = fuse_one_pixel(p, in_rows, row_valid, (int64_t)cur_x,
                                                sx_lo, sx_hi, c, all_clipped, deghosted);
        cur_x++;
    }
}
#endif

#ifndef S9_FREESTANDING
static void quantize_float_row_u16(const float *src, uint32_t width, float scale,
                                   uint16_t *dst, uint16_t *io_min, uint16_t *io_max) {
    uint16_t mn = *io_min;
    uint16_t mx = *io_max;
    uint32_t x = 0;
#if S9_HAVE_NEON
    float32x4_t vscale = vdupq_n_f32(scale);
    float32x4_t vzero = vdupq_n_f32(0.0f);
    float32x4_t vmax = vdupq_n_f32(65535.0f);
    float32x4_t vhalf = vdupq_n_f32(0.5f);
    uint16x4_t vmin_u = vdup_n_u16(mn);
    uint16x4_t vmax_u = vdup_n_u16(mx);
    for (; x + 4u <= width; x += 4u) {
        float32x4_t v = vmulq_f32(vld1q_f32(src + x), vscale);
        v = vminq_f32(vmaxq_f32(v, vzero), vmax);
        uint32x4_t qi = vcvtq_u32_f32(vaddq_f32(v, vhalf));
        uint16x4_t q16 = vmovn_u32(qi);
        vst1_u16(dst + x, q16);
        vmin_u = vmin_u16(vmin_u, q16);
        vmax_u = vmax_u16(vmax_u, q16);
    }
    uint16_t tmp_mn[4], tmp_mx[4];
    vst1_u16(tmp_mn, vmin_u);
    vst1_u16(tmp_mx, vmax_u);
    for (int k = 0; k < 4; ++k) {
        if (tmp_mn[k] < mn) mn = tmp_mn[k];
        if (tmp_mx[k] > mx) mx = tmp_mx[k];
    }
#endif
    for (; x < width; ++x) {
        float scaled = src[x] * scale;
        uint16_t q;
        if (scaled <= 0.0f) q = 0u;
        else if (scaled >= 65535.0f) q = 65535u;
        else q = (uint16_t)(scaled + 0.5f);
        dst[x] = q;
        if (q < mn) mn = q;
        if (q > mx) mx = q;
    }
    *io_min = mn;
    *io_max = mx;
}

static int fuse_to_dng_16(s9_rw2_reader_t *readers,
                          const s9_fuse_params_t *p,
                          const s9_fuse_config_t *cfg,
                          s9_io_t *output_dng,
                          const s9_alloc_t *a,
                          float out_scale,
                          double baseline_ev,
                          uint64_t *out_all_clipped,
                          uint64_t *out_deghosted,
                          uint16_t *out_min,
                          uint16_t *out_max) {
    uint32_t width = readers[p->ref_idx].info.active_width;
    uint32_t height = readers[p->ref_idx].info.active_height;

    s9_dng_meta_t dng_meta;
    s9_dng_meta_init_from_rw2(&dng_meta, &readers[p->ref_idx].info, baseline_ev);
    s9_dng_writer_t dng_writer;
    int rc = s9_dng_begin(&dng_writer, output_dng, &dng_meta);
    if (rc != S9_OK) return rc;

    uint16_t *in_rows[S9_MAX_BRACKET_FRAMES];
    memset(in_rows, 0, sizeof(in_rows));
    uint32_t band_h = (cfg->band_rows < height) ? cfg->band_rows : height;
    uint16_t *out_band = (uint16_t *)s9_malloc(a, (size_t)width * (size_t)band_h * sizeof(uint16_t));
    float *e_row = (float *)s9_malloc(a, (size_t)width * sizeof(float));
    if (!out_band || !e_row) {
        rc = S9_ERR_OOM;
        goto cleanup;
    }
    for (size_t i = 0; i < p->frame_count; ++i) {
        in_rows[i] = (uint16_t *)s9_malloc(a, (size_t)width * sizeof(uint16_t));
        if (!in_rows[i]) {
            rc = S9_ERR_OOM;
            goto cleanup;
        }
    }

    uint64_t all_clipped = 0;
    uint64_t deghosted = 0;
    uint16_t mn = 65535u;
    uint16_t mx = 0u;
    uint32_t band_pos = 0;

    for (uint32_t y = 0; y < height; ++y) {
        bool row_valid[S9_MAX_BRACKET_FRAMES];
        for (size_t i = 0; i < p->frame_count; ++i) {
            int64_t src_y = (int64_t)y + (int64_t)p->offsets[i].dy;
            if (src_y >= 0 && src_y < (int64_t)height) {
                rc = s9_rw2_read_row(&readers[i], (uint32_t)src_y, in_rows[i]);
                if (rc != S9_OK) goto cleanup;
                row_valid[i] = true;
            } else {
                row_valid[i] = false;
            }
        }

        uint32_t row_c_base = (y & 1u) << 1;
        for (uint32_t x = 0; x < width; ++x) {
            uint32_t c = row_c_base | (x & 1u);
            e_row[x] = fuse_one_pixel(p, in_rows, row_valid, (int64_t)x, 0, (int64_t)width,
                                      c, &all_clipped, &deghosted);
        }

        uint16_t *dst = out_band + (size_t)band_pos * (size_t)width;
        quantize_float_row_u16(e_row, width, out_scale, dst, &mn, &mx);

        band_pos += 1u;
        if (band_pos == band_h || y + 1u == height) {
            rc = s9_dng_write_rows(&dng_writer, out_band, band_pos);
            if (rc != S9_OK) goto cleanup;
            band_pos = 0u;
        }
    }

    rc = s9_dng_finish(&dng_writer);
    if (rc == S9_OK) {
        *out_all_clipped = all_clipped;
        *out_deghosted = deghosted;
        *out_min = mn;
        *out_max = mx;
    }

cleanup:
    s9_free(a, e_row);
    s9_free(a, out_band);
    for (size_t i = 0; i < p->frame_count; ++i) {
        s9_free(a, in_rows[i]);
    }
    return rc;
}
#endif /* !S9_FREESTANDING */

static S9_RAW_NOINLINE int fuse_and_encode_v8_pair(const s9_fuse_params_t *p,
                                                   uint16_t *const *rows_r0,
                                                   const bool *valid_r0,
                                                   uint16_t *const *rows_r1,
                                                   const bool *valid_r1,
                                                   const uint32_t raw_y[2],
                                                   const s9_v8_strip_rect_t *rect_ptr,
                                                   uint32_t crop_l, uint32_t crop_r,
                                                   uint32_t crop_t, uint32_t crop_b,
                                                   uint16_t ref_white,
                                                   const float ref_bl[4],
                                                   const float ref_inv_span[4],
                                                   bool use_rolloff,
                                                   float shoulder,
                                                   float u_max,
                                                   float linear_k,
                                                   float *e_pair[2],
                                                   uint16_t *out_pair[2],
                                                   struct s9_v8_rw2_writer *v8w,
                                                   uint64_t *io_all_clipped,
                                                   uint64_t *io_deghosted,
                                                   uint16_t *io_mn,
                                                   uint16_t *io_mx) {
    const s9_v8_strip_rect_t rect = *rect_ptr;
    int64_t sx_lo = (int64_t)((rect.x0 > crop_l) ? rect.x0 : crop_l);
    int64_t sx_hi = (int64_t)(((rect.x0 + rect.width) < crop_r) ? (rect.x0 + rect.width) : crop_r);
    uint64_t all_clipped = *io_all_clipped;
    uint64_t deghosted   = *io_deghosted;
    uint16_t mn          = *io_mn;
    uint16_t mx          = *io_mx;

    for (int pr = 0; pr < 2; ++pr) {
        uint16_t *const *in_rows = (pr == 0) ? rows_r0 : rows_r1;
        const bool *row_valid    = (pr == 0) ? valid_r0 : valid_r1;
        uint32_t y = raw_y[pr];
        bool y_active = (y >= crop_t && y < crop_b);
        if (!y_active) {
            memcpy(out_pair[pr], in_rows[p->ref_idx] + rect.x0,
                   (size_t)rect.width * sizeof(uint16_t));
            memset(e_pair[pr], 0, (size_t)rect.width * sizeof(float));
        } else {
            uint32_t row_c_base = ((y - crop_t) & 1u) << 1;
            uint32_t act_x0 = (rect.x0 > crop_l) ? rect.x0 : crop_l;
            uint32_t act_x1 = ((rect.x0 + rect.width) < crop_r) ? (rect.x0 + rect.width) : crop_r;
            for (uint32_t x = rect.x0; x < act_x0; ++x) {
                uint32_t lx = x - rect.x0;
                out_pair[pr][lx] = in_rows[p->ref_idx][x];
                e_pair[pr][lx] = 0.0f;
            }
#if S9_HAVE_NEON && defined(__aarch64__)
            if (act_x0 < act_x1) {
                fuse_active_span_neon(p, in_rows, row_valid,
                                      act_x0, act_x1, crop_l, row_c_base,
                                      sx_lo, sx_hi, e_pair[pr], rect.x0,
                                      &all_clipped, &deghosted);
            }
#else
            for (uint32_t x = act_x0; x < act_x1; ++x) {
                uint32_t lx = x - rect.x0;
                uint32_t c = row_c_base | ((x - crop_l) & 1u);
                e_pair[pr][lx] = fuse_one_pixel(p, in_rows, row_valid,
                                                (int64_t)x,
                                                sx_lo, sx_hi,
                                                c, &all_clipped, &deghosted);
            }
#endif
            for (uint32_t x = act_x1; x < rect.x0 + rect.width; ++x) {
                uint32_t lx = x - rect.x0;
                out_pair[pr][lx] = in_rows[p->ref_idx][x];
                e_pair[pr][lx] = 0.0f;
            }
        }
    }

    bool y0_act = (raw_y[0] >= crop_t && raw_y[0] < crop_b);
    bool y1_act = (raw_y[1] >= crop_t && raw_y[1] < crop_b);
    if (y0_act && y1_act) {
        uint32_t c0_base = ((raw_y[0] - crop_t) & 1u) << 1;
        uint32_t c1_base = ((raw_y[1] - crop_t) & 1u) << 1;
        uint32_t lx = 0u;
#if S9_HAVE_NEON && defined(__aarch64__)
        float bl_r0_arr[4], bl_r1_arr[4], isp_r0_arr[4], isp_r1_arr[4];
        uint16x4_t vmin_v = vdup_n_u16(mn);
        uint16x4_t vmax_v = vdup_n_u16(mx);
        while (lx < rect.width && (rect.x0 + lx < crop_l || (((rect.x0 + lx) - crop_l) & 1u) != 0u)) {
            uint32_t x0 = rect.x0 + lx;
            for (int pr = 0; pr < 2; ++pr) {
                uint32_t cb = (pr == 0) ? c0_base : c1_base;
                for (uint32_t dx = 0; dx < 2u && lx + dx < rect.width; ++dx) {
                    uint32_t xx = x0 + dx;
                    if (xx >= crop_l && xx < crop_r) {
                        uint32_t cc = cb | ((xx - crop_l) & 1u);
                        float ev = e_pair[pr][lx + dx];
                        float u = (ev > 0.0f) ? (ev * ref_inv_span[cc]) : 0.0f;
                        float k = use_rolloff ? ((u > shoulder) ? (highlight_rolloff_c1(u, shoulder, u_max) / u) : 1.0f) : linear_k;
                        float adu = ref_bl[cc] + ev * k;
                        if (adu < 0.0f) adu = 0.0f;
                        else if (adu > (float)ref_white) adu = (float)ref_white;
                        uint16_t q = (uint16_t)(adu + 0.5f);
                        out_pair[pr][lx + dx] = q;
                        if (q < mn) mn = q;
                        if (q > mx) mx = q;
                    }
                }
            }
            lx += 2u;
        }
        bl_r0_arr[0] = ref_bl[c0_base];       bl_r0_arr[1] = ref_bl[c0_base | 1u];
        bl_r0_arr[2] = ref_bl[c0_base];       bl_r0_arr[3] = ref_bl[c0_base | 1u];
        bl_r1_arr[0] = ref_bl[c1_base];       bl_r1_arr[1] = ref_bl[c1_base | 1u];
        bl_r1_arr[2] = ref_bl[c1_base];       bl_r1_arr[3] = ref_bl[c1_base | 1u];
        isp_r0_arr[0] = ref_inv_span[c0_base]; isp_r0_arr[1] = ref_inv_span[c0_base | 1u];
        isp_r0_arr[2] = ref_inv_span[c0_base]; isp_r0_arr[3] = ref_inv_span[c0_base | 1u];
        isp_r1_arr[0] = ref_inv_span[c1_base]; isp_r1_arr[1] = ref_inv_span[c1_base | 1u];
        isp_r1_arr[2] = ref_inv_span[c1_base]; isp_r1_arr[3] = ref_inv_span[c1_base | 1u];

        const float32x4_t v_bl0  = vld1q_f32(bl_r0_arr);
        const float32x4_t v_bl1  = vld1q_f32(bl_r1_arr);
        const float32x4_t v_isp0 = vld1q_f32(isp_r0_arr);
        const float32x4_t v_isp1 = vld1q_f32(isp_r1_arr);
        const float32x4_t v_z    = vdupq_n_f32(0.0f);
        const float32x4_t v_wmax = vdupq_n_f32((float)ref_white);
        const float32x4_t v_half = vdupq_n_f32(0.5f);
        const float base_k = use_rolloff ? 1.0f : linear_k;

        for (; lx + 4u <= rect.width && rect.x0 + lx + 3u < crop_r; lx += 4u) {
            float32x4_t ev0 = vld1q_f32(e_pair[0] + lx);
            float32x4_t ev1 = vld1q_f32(e_pair[1] + lx);
            if (use_rolloff) {
                float32x4_t u_max4 = vmaxq_f32(vmulq_f32(ev0, v_isp0), vmulq_f32(ev1, v_isp1));
                if (vmaxvq_f32(u_max4) > shoulder) {
                    float u4[4];
                    vst1q_f32(u4, u_max4);
                    float up0 = (u4[0] > u4[1]) ? u4[0] : u4[1];
                    float up1 = (u4[2] > u4[3]) ? u4[2] : u4[3];
                    float k0 = (up0 <= shoulder) ? 1.0f : (highlight_rolloff_c1(up0, shoulder, u_max) / up0);
                    float k1 = (up1 <= shoulder) ? 1.0f : (highlight_rolloff_c1(up1, shoulder, u_max) / up1);
                    float kv[4] = { k0, k0, k1, k1 };
                    float32x4_t vk = vld1q_f32(kv);
                    float32x4_t a0 = vminq_f32(vmaxq_f32(vmlaq_f32(v_bl0, ev0, vk), v_z), v_wmax);
                    float32x4_t a1 = vminq_f32(vmaxq_f32(vmlaq_f32(v_bl1, ev1, vk), v_z), v_wmax);
                    uint16x4_t q0 = vmovn_u32(vcvtq_u32_f32(vaddq_f32(a0, v_half)));
                    uint16x4_t q1 = vmovn_u32(vcvtq_u32_f32(vaddq_f32(a1, v_half)));
                    vst1_u16(out_pair[0] + lx, q0);
                    vst1_u16(out_pair[1] + lx, q1);
                    vmin_v = vmin_u16(vmin_v, vmin_u16(q0, q1));
                    vmax_v = vmax_u16(vmax_v, vmax_u16(q0, q1));
                    continue;
                }
            }
            float32x4_t a0 = vminq_f32(vmaxq_f32(vmlaq_n_f32(v_bl0, ev0, base_k), v_z), v_wmax);
            float32x4_t a1 = vminq_f32(vmaxq_f32(vmlaq_n_f32(v_bl1, ev1, base_k), v_z), v_wmax);
            uint16x4_t q0 = vmovn_u32(vcvtq_u32_f32(vaddq_f32(a0, v_half)));
            uint16x4_t q1 = vmovn_u32(vcvtq_u32_f32(vaddq_f32(a1, v_half)));
            vst1_u16(out_pair[0] + lx, q0);
            vst1_u16(out_pair[1] + lx, q1);
            vmin_v = vmin_u16(vmin_v, vmin_u16(q0, q1));
            vmax_v = vmax_u16(vmax_v, vmax_u16(q0, q1));
        }
        {
            uint16_t tmn = vminv_u16(vmin_v);
            uint16_t tmx = vmaxv_u16(vmax_v);
            if (tmn < mn) mn = tmn;
            if (tmx > mx) mx = tmx;
        }
#endif
        for (; lx < rect.width; lx += 2u) {
            uint32_t x0 = rect.x0 + lx;
            uint32_t x1 = x0 + 1u;
            if (x0 < crop_l || x1 >= crop_r) {
                for (int pr = 0; pr < 2; ++pr) {
                    uint32_t cb = (pr == 0) ? c0_base : c1_base;
                    for (uint32_t dx = 0; dx < 2u; ++dx) {
                        uint32_t xx = x0 + dx;
                        if (xx >= crop_l && xx < crop_r) {
                            uint32_t cc = cb | ((xx - crop_l) & 1u);
                            float ev = e_pair[pr][lx + dx];
                            float u = (ev > 0.0f) ? (ev * ref_inv_span[cc]) : 0.0f;
                            float k = use_rolloff ? ((u > shoulder) ? (highlight_rolloff_c1(u, shoulder, u_max) / u) : 1.0f) : linear_k;
                            float adu = ref_bl[cc] + ev * k;
                            if (adu < 0.0f) adu = 0.0f;
                            else if (adu > (float)ref_white) adu = (float)ref_white;
                            uint16_t q = (uint16_t)(adu + 0.5f);
                            out_pair[pr][lx + dx] = q;
                            if (q < mn) mn = q;
                            if (q > mx) mx = q;
                        }
                    }
                }
                continue;
            }
            uint32_t cc[4] = {
                c0_base | ((x0 - crop_l) & 1u),
                c0_base | ((x1 - crop_l) & 1u),
                c1_base | ((x0 - crop_l) & 1u),
                c1_base | ((x1 - crop_l) & 1u)
            };
            float ev[4] = { e_pair[0][lx], e_pair[0][lx + 1u], e_pair[1][lx], e_pair[1][lx + 1u] };
            float k = linear_k;
            if (use_rolloff) {
                float u_peak = 0.0f;
                for (int q = 0; q < 4; ++q) {
                    float u = ev[q] * ref_inv_span[cc[q]];
                    if (u > u_peak) u_peak = u;
                }
                k = (u_peak <= shoulder) ? 1.0f : (highlight_rolloff_c1(u_peak, shoulder, u_max) / u_peak);
            }
            uint16_t qv[4];
            for (int q = 0; q < 4; ++q) {
                float adu = ref_bl[cc[q]] + ev[q] * k;
                if (adu < 0.0f) adu = 0.0f;
                else if (adu > (float)ref_white) adu = (float)ref_white;
                qv[q] = (uint16_t)(adu + 0.5f);
                if (qv[q] < mn) mn = qv[q];
                if (qv[q] > mx) mx = qv[q];
            }
            out_pair[0][lx] = qv[0]; out_pair[0][lx + 1u] = qv[1];
            out_pair[1][lx] = qv[2]; out_pair[1][lx + 1u] = qv[3];
        }
    } else if (y0_act || y1_act) {
        int pr = y0_act ? 0 : 1;
        uint32_t cb = ((raw_y[pr] - crop_t) & 1u) << 1;
        for (uint32_t lx = 0; lx < rect.width; ++lx) {
            uint32_t xx = rect.x0 + lx;
            if (xx >= crop_l && xx < crop_r) {
                uint32_t cc = cb | ((xx - crop_l) & 1u);
                float ev = e_pair[pr][lx];
                float u = (ev > 0.0f) ? (ev * ref_inv_span[cc]) : 0.0f;
                float k = use_rolloff ? ((u > shoulder) ? (highlight_rolloff_c1(u, shoulder, u_max) / u) : 1.0f) : linear_k;
                float adu = ref_bl[cc] + ev * k;
                if (adu < 0.0f) adu = 0.0f;
                if (adu > (float)ref_white) adu = (float)ref_white;
                uint16_t q = (uint16_t)(adu + 0.5f);
                out_pair[pr][lx] = q;
                if (q < mn) mn = q;
                if (q > mx) mx = q;
            }
        }
    }

    *io_all_clipped = all_clipped;
    *io_deghosted   = deghosted;
    *io_mn          = mn;
    *io_mx          = mx;
    return s9_v8_rw2_writer_write_pair(v8w, out_pair[0], out_pair[1]);
}

#define S9_V8_SMP_RING 4

typedef struct v8_smp_slot {
    uint16_t *rows[2][3];
    bool      valid[2][3];
    uint32_t  raw_y[2];
    uint32_t  strip_idx;
    bool      begin_strip;
    bool      end_strip;
} v8_smp_slot_t;

typedef struct v8_smp_pipe_ctx {
    v8_smp_slot_t slots[S9_V8_SMP_RING];
    s9_v8_strip_rect_t rects[16];
    const s9_fuse_params_t *p;
    uint32_t crop_l, crop_r, crop_t, crop_b;
    uint16_t ref_white;
    float ref_bl[4];
    float ref_inv_span[4];
    bool use_rolloff;
    float shoulder, u_max, linear_k;
    float *e_pair[2];
    uint16_t *out_pair[2];
    struct s9_v8_rw2_writer *v8w;
    int32_t total_items;
    volatile int32_t produced_idx;
    volatile int32_t stop_at_idx;
    volatile int32_t consumed_idx;
    int consumer_rc;
    uint64_t all_clipped;
    uint64_t deghosted;
    uint16_t mn;
    uint16_t mx;
} v8_smp_pipe_ctx_t;

static void v8_smp_consumer_worker(void *vctx) {
    v8_smp_pipe_ctx_t *sc = (v8_smp_pipe_ctx_t *)vctx;
    sc->consumer_rc = S9_OK;
    for (int32_t idx = 0; idx < sc->total_items; ++idx) {
        for (;;) {
            if (s9_raw_load_acq(&sc->produced_idx) >= idx) break;
            int32_t stop = s9_raw_load_acq(&sc->stop_at_idx);
            if (stop >= 0 && idx >= stop) return;
            s9_raw_cpu_relax();
        }
        const v8_smp_slot_t *sl = &sc->slots[idx & (S9_V8_SMP_RING - 1)];
        if (sl->begin_strip) {
            int rc = s9_v8_rw2_writer_begin_strip(sc->v8w, sl->strip_idx);
            if (rc != S9_OK) { sc->consumer_rc = rc; s9_raw_store_rel(&sc->consumed_idx, sc->total_items); return; }
        }
        int rc = fuse_and_encode_v8_pair(sc->p,
                                         sl->rows[0], sl->valid[0],
                                         sl->rows[1], sl->valid[1],
                                         sl->raw_y, &sc->rects[sl->strip_idx],
                                         sc->crop_l, sc->crop_r, sc->crop_t, sc->crop_b,
                                         sc->ref_white, sc->ref_bl, sc->ref_inv_span,
                                         sc->use_rolloff, sc->shoulder, sc->u_max, sc->linear_k,
                                         sc->e_pair, sc->out_pair, sc->v8w,
                                         &sc->all_clipped, &sc->deghosted, &sc->mn, &sc->mx);
        if (rc == S9_OK && sl->end_strip) {
            rc = s9_v8_rw2_writer_end_strip(sc->v8w);
        }
        if (rc != S9_OK) {
            sc->consumer_rc = rc;
            s9_raw_store_rel(&sc->consumed_idx, sc->total_items);
            return;
        }
        s9_raw_store_rel(&sc->consumed_idx, idx);
    }
}

static size_t null_sink_write(void *ctx, const void *src, size_t nbytes) {
    (void)src;
    if (ctx) {
        *(uint64_t *)ctx += (uint64_t)nbytes;
    }
    return nbytes;
}

static S9_RAW_NOINLINE int decode_v8_row_pair(s9_rw2_reader_t *readers,
                                              const s9_fuse_params_t *p,
                                              const uint32_t raw_y[2],
                                              uint32_t crop_t, uint32_t crop_b,
                                              uint16_t *rows_r0[S9_MAX_BRACKET_FRAMES],
                                              bool valid_r0[S9_MAX_BRACKET_FRAMES],
                                              uint16_t *rows_r1[S9_MAX_BRACKET_FRAMES],
                                              bool valid_r1[S9_MAX_BRACKET_FRAMES]) {
    for (int pr = 0; pr < 2; ++pr) {
        uint16_t **dst_rows = (pr == 0) ? rows_r0 : rows_r1;
        bool *dst_valid     = (pr == 0) ? valid_r0 : valid_r1;
        uint32_t y = raw_y[pr];
        bool y_active = (y >= crop_t && y < crop_b);
        for (size_t i = 0; i < p->frame_count; ++i) {
            if (!y_active) {
                if (i == p->ref_idx) {
                    int rc = s9_rw2_read_raw_row(&readers[i], y, dst_rows[i]);
                    if (rc != S9_OK) return rc;
                    dst_valid[i] = true;
                } else {
                    dst_valid[i] = false;
                }
            } else {
                int64_t src_y = (int64_t)y + (int64_t)p->offsets[i].dy;
                if (src_y >= (int64_t)crop_t && src_y < (int64_t)crop_b) {
                    int rc = s9_rw2_read_raw_row(&readers[i], (uint32_t)src_y, dst_rows[i]);
                    if (rc != S9_OK) return rc;
                    dst_valid[i] = true;
                } else {
                    dst_valid[i] = false;
                }
            }
        }
    }
    return S9_OK;
}

static int fuse_to_rw2_v8_pass(s9_rw2_reader_t *readers,
                               s9_io_t *inputs,
                               const s9_fuse_params_t *p,
                               const s9_fuse_config_t *cfg,
                               s9_io_t *output_rw2,
                               const s9_alloc_t *a,
                               double e_max,
                               float ref_min_span,
                               const s9_v8_prepatch_t *prepatch,
                               s9_v8_prepatch_t *out_layout,
                               bool staged_strips_only,
                               uint64_t *out_all_clipped,
                               uint64_t *out_deghosted,
                               uint16_t *out_min,
                               uint16_t *out_max,
                               uint32_t *out_workers) {
    if (out_workers) *out_workers = 1u;
    const s9_rw2_info_t *ref_info = &readers[p->ref_idx].info;
    uint32_t raw_w = ref_info->raw_width;
    uint32_t raw_h = ref_info->raw_height;
    uint32_t crop_l = ref_info->crop_left;
    uint32_t crop_r = ref_info->crop_right;
    uint32_t crop_t = ref_info->crop_top;
    uint32_t crop_b = ref_info->crop_bottom;
    uint16_t ref_white = ref_info->white_level;

    for (size_t i = 0; i < p->frame_count; ++i) {
        if (readers[i].info.raw_width != raw_w || readers[i].info.raw_height != raw_h ||
            readers[i].info.crop_left != crop_l || readers[i].info.crop_top != crop_t) {
            return S9_ERR_MISMATCH;
        }
    }

    struct s9_v8_rw2_writer *v8w = NULL;
    int rc = staged_strips_only
                 ? s9_v8_rw2_writer_open_staged(&v8w, output_rw2, &inputs[p->ref_idx], ref_info, a)
                 : s9_v8_rw2_writer_open_ex(&v8w, output_rw2, &inputs[p->ref_idx], ref_info, a, prepatch);
    if (rc != S9_OK) return rc;

    uint32_t num_strips = s9_v8_rw2_writer_strip_count(v8w);
    uint32_t max_strip_w = 0;
    for (uint32_t si = 0; si < num_strips; ++si) {
        s9_v8_strip_rect_t r;
        s9_v8_rw2_writer_strip_rect(v8w, si, &r);
        if (r.width > max_strip_w) max_strip_w = r.width;
    }

    uint16_t *in_rows_r0[S9_MAX_BRACKET_FRAMES];
    uint16_t *in_rows_r1[S9_MAX_BRACKET_FRAMES];
    memset(in_rows_r0, 0, sizeof(in_rows_r0));
    memset(in_rows_r1, 0, sizeof(in_rows_r1));
    float *e_pair[2] = {NULL, NULL};
    uint16_t *out_pair[2] = {NULL, NULL};
    uint8_t *smp_ring_heap = NULL;
    v8_smp_pipe_ctx_t *smp_ctx = NULL;

    for (size_t i = 0; i < p->frame_count; ++i) {
        in_rows_r0[i] = (uint16_t *)s9_malloc(a, (size_t)raw_w * sizeof(uint16_t));
        in_rows_r1[i] = (uint16_t *)s9_malloc(a, (size_t)raw_w * sizeof(uint16_t));
        if (!in_rows_r0[i] || !in_rows_r1[i]) {
            rc = S9_ERR_OOM;
            goto cleanup;
        }
    }
    for (int r = 0; r < 2; ++r) {
        e_pair[r] = (float *)s9_malloc(a, (size_t)max_strip_w * sizeof(float));
        out_pair[r] = (uint16_t *)s9_malloc(a, (size_t)max_strip_w * sizeof(uint16_t));
        if (!e_pair[r] || !out_pair[r]) {
            rc = S9_ERR_OOM;
            goto cleanup;
        }
    }

    float u_max = (float)(e_max / (double)ref_min_span);
    if (u_max < 1.0f) u_max = 1.0f;
    float shoulder = cfg->rw2_shoulder;
    if (shoulder < 0.35f) shoulder = 0.35f;
    if (shoulder > 0.90f) shoulder = 0.90f;
    bool use_rolloff = (cfg->rw2_tonemap == S9_TM_HIGHLIGHT_ROLLOFF) && (u_max > 1.001f);
    float linear_k = (u_max > 1.0f) ? (1.0f / u_max) : 1.0f;

    float ref_bl[4];
    float ref_span[4];
    float ref_inv_span[4];
    for (int c = 0; c < 4; ++c) {
        ref_bl[c] = (float)ref_info->black_level[c];
        ref_span[c] = (float)ref_white - ref_bl[c];
        if (ref_span[c] < 1.0f) ref_span[c] = 1.0f;
        ref_inv_span[c] = 1.0f / ref_span[c];
    }

    uint64_t all_clipped = 0;
    uint64_t deghosted = 0;
    uint16_t mn = 65535u;
    uint16_t mx = 0u;

    const char *pass_tag = staged_strips_only
                               ? "FUSE"
                               : ((prepatch != NULL) ? "PASS2" : (out_layout != NULL ? "PASS1" : "FUSE"));
    const uint32_t total_steps = num_strips * 4u;

    const s9_smp_exec_t *smp = cfg->smp_opt;
    size_t ring_bytes = (size_t)S9_V8_SMP_RING * 2u * 3u * (size_t)raw_w * sizeof(uint16_t);
    uint16_t *ring_base = NULL;
    if (p->frame_count == 3u && num_strips <= 16u &&
        smp != NULL && smp->spawn_helper != NULL &&
        smp->await_or_cancel != NULL && smp->join_claimed != NULL) {
        if (smp->dram_scratch != NULL && smp->dram_scratch_bytes >= ring_bytes) {
            ring_base = (uint16_t *)(void *)smp->dram_scratch;
        } else if (ring_bytes <= 98304u) {
            smp_ring_heap = (uint8_t *)s9_malloc(a, ring_bytes);
            if (smp_ring_heap) ring_base = (uint16_t *)(void *)smp_ring_heap;
        }
    }

    bool ran_smp = false;
    if (ring_base != NULL) {
        smp_ctx = (v8_smp_pipe_ctx_t *)s9_calloc(a, 1u, sizeof(*smp_ctx));
        if (smp_ctx) {
            int32_t tot_pairs = 0;
            for (uint32_t si = 0; si < num_strips; ++si) {
                s9_v8_rw2_writer_strip_rect(v8w, si, &smp_ctx->rects[si]);
                tot_pairs += (int32_t)(smp_ctx->rects[si].height / 2u);
            }
            if (tot_pairs >= 4) {
                for (int sl = 0; sl < S9_V8_SMP_RING; ++sl) {
                    for (int pr = 0; pr < 2; ++pr) {
                        for (int f = 0; f < 3; ++f) {
                            smp_ctx->slots[sl].rows[pr][f] = ring_base + (((size_t)sl * 6u + (size_t)pr * 3u + (size_t)f) * (size_t)raw_w);
                        }
                    }
                }
                smp_ctx->p = p;
                smp_ctx->crop_l = crop_l; smp_ctx->crop_r = crop_r;
                smp_ctx->crop_t = crop_t; smp_ctx->crop_b = crop_b;
                smp_ctx->ref_white = ref_white;
                memcpy(smp_ctx->ref_bl, ref_bl, sizeof(ref_bl));
                memcpy(smp_ctx->ref_inv_span, ref_inv_span, sizeof(ref_inv_span));
                smp_ctx->use_rolloff = use_rolloff;
                smp_ctx->shoulder = shoulder; smp_ctx->u_max = u_max; smp_ctx->linear_k = linear_k;
                smp_ctx->e_pair[0] = e_pair[0]; smp_ctx->e_pair[1] = e_pair[1];
                smp_ctx->out_pair[0] = out_pair[0]; smp_ctx->out_pair[1] = out_pair[1];
                smp_ctx->v8w = v8w;
                smp_ctx->total_items = tot_pairs;
                smp_ctx->produced_idx = -1;
                smp_ctx->stop_at_idx  = -1;
                smp_ctx->consumed_idx = -1;
                smp_ctx->mn = 65535u;
                smp_ctx->mx = 0u;

                s9_v8_strip_rect_t r0 = smp_ctx->rects[0];
                for (size_t i = 0; i < 3u; ++i) {
                    if (readers[i].v8) s9_v8_set_x_window(readers[i].v8, r0.x0, r0.x0 + r0.width);
                }
                v8_smp_slot_t *s0 = &smp_ctx->slots[0];
                s0->raw_y[0] = r0.y0; s0->raw_y[1] = r0.y0 + 1u;
                s0->strip_idx = 0u;
                s0->begin_strip = true;
                s0->end_strip = (r0.height <= 2u);
                rc = decode_v8_row_pair(readers, p, s0->raw_y, crop_t, crop_b,
                                        s0->rows[0], s0->valid[0], s0->rows[1], s0->valid[1]);
                if (rc == S9_OK) {
                    s9_raw_store_rel(&smp_ctx->produced_idx, 0);
                    if (smp->spawn_helper(smp->exec_ctx, v8_smp_consumer_worker, smp_ctx) == 0 &&
                        smp->await_or_cancel(smp->exec_ctx)) {
                        ran_smp = true;
                        if (out_workers) *out_workers = 2u;
                        int32_t g_idx = 0;
                        for (uint32_t si = 0; si < num_strips && rc == S9_OK; ++si) {
                            s9_v8_strip_rect_t rect = smp_ctx->rects[si];
                            if (si > 0u) {
                                for (size_t i = 0; i < 3u; ++i) {
                                    if (readers[i].v8) s9_v8_set_x_window(readers[i].v8, rect.x0, rect.x0 + rect.width);
                                }
                            }
                            uint32_t next_q = 0u;
                            for (uint32_t ry = 0; ry < rect.height; ry += 2u) {
                                if (cfg->progress_cb && next_q < 4u && (uint64_t)ry * 4u >= (uint64_t)rect.height * (uint64_t)next_q) {
                                    cfg->progress_cb(cfg->progress_ctx, pass_tag, si * 4u + next_q + 1u, total_steps);
                                    next_q++;
                                }
                                if (si == 0u && ry == 0u) {
                                    g_idx = 1;
                                    continue;
                                }
                                while (g_idx - s9_raw_load_acq(&smp_ctx->consumed_idx) >= S9_V8_SMP_RING) {
                                    s9_raw_cpu_relax();
                                }
                                if (smp_ctx->consumer_rc != S9_OK) {
                                    rc = smp_ctx->consumer_rc;
                                    break;
                                }
                                v8_smp_slot_t *sl = &smp_ctx->slots[g_idx & (S9_V8_SMP_RING - 1)];
                                sl->raw_y[0] = rect.y0 + ry;
                                sl->raw_y[1] = rect.y0 + ry + 1u;
                                sl->strip_idx = si;
                                sl->begin_strip = (ry == 0u);
                                sl->end_strip   = (ry + 2u >= rect.height);
                                rc = decode_v8_row_pair(readers, p, sl->raw_y, crop_t, crop_b,
                                                        sl->rows[0], sl->valid[0], sl->rows[1], sl->valid[1]);
                                if (rc != S9_OK) {
                                    s9_raw_store_rel(&smp_ctx->stop_at_idx, g_idx);
                                    break;
                                }
                                s9_raw_store_rel(&smp_ctx->produced_idx, g_idx);
                                g_idx++;
                            }
                        }
                        smp->join_claimed(smp->exec_ctx);
                        if (rc == S9_OK && smp_ctx->consumer_rc != S9_OK) {
                            rc = smp_ctx->consumer_rc;
                        }
                        all_clipped = smp_ctx->all_clipped;
                        deghosted   = smp_ctx->deghosted;
                        mn          = smp_ctx->mn;
                        mx          = smp_ctx->mx;
                    } else {
                        for (size_t i = 0; i < 3u; ++i) {
                            if (readers[i].v8) s9_v8_set_x_window(readers[i].v8, 0u, raw_w);
                        }
                    }
                }
            }
        }
    }

    if (!ran_smp && rc == S9_OK) {
        for (uint32_t si = 0; si < num_strips; ++si) {
            s9_v8_strip_rect_t rect;
            s9_v8_rw2_writer_strip_rect(v8w, si, &rect);

            for (size_t i = 0; i < p->frame_count; ++i) {
                if (readers[i].v8) {
                    s9_v8_set_x_window(readers[i].v8, rect.x0, rect.x0 + rect.width);
                }
            }

            rc = s9_v8_rw2_writer_begin_strip(v8w, si);
            if (rc != S9_OK) goto cleanup;

            uint32_t next_q = 0u;
            for (uint32_t ry = 0; ry < rect.height; ry += 2u) {
                if (cfg->progress_cb && next_q < 4u && (uint64_t)ry * 4u >= (uint64_t)rect.height * (uint64_t)next_q) {
                    cfg->progress_cb(cfg->progress_ctx, pass_tag, si * 4u + next_q + 1u, total_steps);
                    next_q++;
                }
                uint32_t raw_y[2] = {rect.y0 + ry, rect.y0 + ry + 1u};
                bool valid_r0[S9_MAX_BRACKET_FRAMES];
                bool valid_r1[S9_MAX_BRACKET_FRAMES];

                rc = decode_v8_row_pair(readers, p, raw_y, crop_t, crop_b,
                                        in_rows_r0, valid_r0, in_rows_r1, valid_r1);
                if (rc != S9_OK) goto cleanup;

                rc = fuse_and_encode_v8_pair(p, in_rows_r0, valid_r0, in_rows_r1, valid_r1,
                                             raw_y, &rect, crop_l, crop_r, crop_t, crop_b,
                                             ref_white, ref_bl, ref_inv_span,
                                             use_rolloff, shoulder, u_max, linear_k,
                                             e_pair, out_pair, v8w,
                                             &all_clipped, &deghosted, &mn, &mx);
                if (rc != S9_OK) goto cleanup;
            }

            rc = s9_v8_rw2_writer_end_strip(v8w);
            if (rc != S9_OK) goto cleanup;
        }
    }
    /* Restore full V8 x-windows on readers */
    for (size_t i = 0; i < p->frame_count; ++i) {
        if (readers[i].v8) {
            s9_v8_set_x_window(readers[i].v8, 0u, raw_w);
        }
    }

    if (rc == S9_OK) {
        rc = s9_v8_rw2_writer_finish(v8w);
    }
    if (rc == S9_OK) {
        if (out_layout) {
            s9_v8_rw2_writer_get_layout(v8w, out_layout);
        }
        *out_all_clipped = all_clipped;
        *out_deghosted = deghosted;
        *out_min = mn;
        *out_max = mx;
    }

cleanup:
    s9_free(a, smp_ctx);
    s9_free(a, smp_ring_heap);
    for (int r = 0; r < 2; ++r) {
        s9_free(a, e_pair[r]);
        s9_free(a, out_pair[r]);
    }
    for (size_t i = 0; i < p->frame_count; ++i) {
        s9_free(a, in_rows_r0[i]);
        s9_free(a, in_rows_r1[i]);
    }
    s9_v8_rw2_writer_close(v8w, a);
    return rc;
}

static int fuse_to_rw2_v8(s9_rw2_reader_t *readers,
                          s9_io_t *inputs,
                          const s9_fuse_params_t *p,
                          const s9_fuse_config_t *cfg,
                          s9_io_t *output_rw2,
                          const s9_alloc_t *a,
                          double e_max,
                          float ref_min_span,
                          uint64_t *out_all_clipped,
                          uint64_t *out_deghosted,
                          uint16_t *out_min,
                          uint16_t *out_max,
                          uint32_t *out_workers) {
    if (out_workers) *out_workers = 1u;
    /* Random-access output: single-pass write + seek-back patch */
    if (output_rw2->seek != NULL) {
        return fuse_to_rw2_v8_pass(readers, inputs, p, cfg, output_rw2, a,
                                   e_max, ref_min_span, NULL, NULL, false,
                                   out_all_clipped, out_deghosted, out_min, out_max, out_workers);
    }

    s9_v8_prepatch_t *layout = (s9_v8_prepatch_t *)s9_calloc(a, 1, sizeof(s9_v8_prepatch_t));
    if (!layout) return S9_ERR_OOM;

    if (cfg->scratch_open_write && cfg->scratch_open_read) {
        s9_io_t scratch_w;
        memset(&scratch_w, 0, sizeof(scratch_w));
        int rc = cfg->scratch_open_write(cfg->scratch_ctx, &scratch_w);
        if (rc == S9_OK) {
            rc = fuse_to_rw2_v8_pass(readers, inputs, p, cfg, &scratch_w, a,
                                     e_max, ref_min_span, NULL, layout, true,
                                     out_all_clipped, out_deghosted, out_min, out_max, out_workers);
            if (scratch_w.close) {
                int crc = scratch_w.close(scratch_w.ctx);
                if (rc == S9_OK && crc != 0) rc = S9_ERR_IO;
            }
        }
        if (rc == S9_OK) {
            s9_io_t scratch_r;
            memset(&scratch_r, 0, sizeof(scratch_r));
            rc = cfg->scratch_open_read(cfg->scratch_ctx, &scratch_r);
            if (rc == S9_OK) {
                rc = s9_v8_rw2_assemble_staged(output_rw2, &inputs[p->ref_idx],
                                               &readers[p->ref_idx].info,
                                               &scratch_r, layout, a,
                                               cfg->progress_cb, cfg->progress_ctx);
                if (scratch_r.close) {
                    (void)scratch_r.close(scratch_r.ctx);
                }
            }
        }
        s9_free(a, layout);
        return rc;
    }

    uint64_t sink_bytes = 0;
    s9_io_t sink_io;
    memset(&sink_io, 0, sizeof(sink_io));
    sink_io.ctx = &sink_bytes;
    sink_io.write = null_sink_write;

    int rc = fuse_to_rw2_v8_pass(readers, inputs, p, cfg, &sink_io, a,
                                 e_max, ref_min_span, NULL, layout, false,
                                 out_all_clipped, out_deghosted, out_min, out_max, out_workers);
    if (rc == S9_OK) {
        rc = fuse_to_rw2_v8_pass(readers, inputs, p, cfg, output_rw2, a,
                                 e_max, ref_min_span, layout, NULL, false,
                                 out_all_clipped, out_deghosted, out_min, out_max, out_workers);
    }
    s9_free(a, layout);
    return rc;
}

int s9_hdr_fuse_streams(s9_io_t *inputs, size_t frame_count,
                        s9_io_t *output_dng,
                        const s9_fuse_config_t *config,
                        const s9_alloc_t *alloc,
                        s9_fuse_stats_t *out_stats) {
    if (!inputs || !output_dng || frame_count == 0 || frame_count > S9_MAX_BRACKET_FRAMES) {
        return S9_ERR_INVALID_ARG;
    }

    const s9_alloc_t *a = alloc ? alloc : s9_alloc_default();
    s9_fuse_config_t cfg;
    if (config) {
        cfg = *config;
    } else {
        s9_fuse_config_default(&cfg);
    }
    if (cfg.sat_start <= 0.0f || cfg.sat_start >= 1.0f) cfg.sat_start = 0.90f;
    if (cfg.sat_end <= cfg.sat_start || cfg.sat_end > 1.0f) cfg.sat_end = 0.98f;
    if (cfg.band_rows == 0) cfg.band_rows = S9_DEFAULT_BAND_ROWS;
    if (cfg.rw2_shoulder <= 0.0f) cfg.rw2_shoulder = 0.65f;
    if (cfg.deghost_strength < 0.0f) cfg.deghost_strength = 0.0f;

    s9_rw2_reader_t *readers = (s9_rw2_reader_t *)s9_calloc(a, frame_count, sizeof(s9_rw2_reader_t));
    if (!readers) return S9_ERR_OOM;

    int rc = S9_OK;
    for (size_t i = 0; i < frame_count; ++i) {
        if (cfg.progress_cb) {
            cfg.progress_cb(cfg.progress_ctx, "PARSE", (uint32_t)(i + 1u), (uint32_t)frame_count);
        }
        rc = s9_rw2_open(&readers[i], &inputs[i], a);
        if (rc != S9_OK) goto cleanup_readers;
    }

    uint32_t width = readers[0].info.active_width;
    uint32_t height = readers[0].info.active_height;
    s9_cfa_pattern_t cfa = readers[0].info.cfa;
    for (size_t i = 1; i < frame_count; ++i) {
        if (readers[i].info.active_width != width ||
            readers[i].info.active_height != height ||
            readers[i].info.cfa != cfa) {
            rc = S9_ERR_MISMATCH;
            goto cleanup_readers;
        }
    }

    /* Resolve EV offsets and reference frame */
    double raw_ev[S9_MAX_BRACKET_FRAMES];
    compute_raw_evs(readers, frame_count, cfg.manual_ev, raw_ev);

    size_t ref_idx = 0;
    if (cfg.ref_index >= 0) {
        if ((size_t)cfg.ref_index >= frame_count) {
            rc = S9_ERR_INVALID_ARG;
            goto cleanup_readers;
        }
        ref_idx = (size_t)cfg.ref_index;
    } else {
        ref_idx = pick_median_ev_index(raw_ev, frame_count);
    }

    double ev_offsets[S9_MAX_BRACKET_FRAMES];
    double gains[S9_MAX_BRACKET_FRAMES];
    double gain_min = 1e30;
    size_t darkest_idx = ref_idx;
    for (size_t i = 0; i < frame_count; ++i) {
        ev_offsets[i] = raw_ev[i] - raw_ev[ref_idx];
        gains[i] = pow(2.0, ev_offsets[i]);
        if (gains[i] < gain_min) {
            gain_min = gains[i];
            darkest_idx = i;
        }
    }

    /* Estimate Bayer-even translation offsets (low-memory pre-pass if enabled) */
    s9_fuse_params_t *params = (s9_fuse_params_t *)s9_calloc(a, 1, sizeof(s9_fuse_params_t));
    if (!params) {
        rc = S9_ERR_OOM;
        goto cleanup_readers;
    }
    params->frame_count = frame_count;
    params->ref_idx = ref_idx;
    params->sat_start = cfg.sat_start;
    params->sat_end = cfg.sat_end;
    params->inv_sat_span = 1.0f / (cfg.sat_end - cfg.sat_start);
    params->deghost_strength = cfg.deghost_strength;
    if (cfg.deghost_strength > 0.0f) {
        float inv_s = 1.0f / cfg.deghost_strength;
        params->dg_c_mag = 0.18f * inv_s;
        params->dg_c_sig = 3.5f * 1.41421356f * inv_s;
        params->dg_c_sig2 = params->dg_c_sig * params->dg_c_sig;
    }

    if (cfg.progress_cb) {
        cfg.progress_cb(cfg.progress_ctx, "ALIGN", 0u, (uint32_t)frame_count);
    }
    rc = s9_align_estimate(readers, frame_count, ref_idx, gains, &cfg.align, a, params->offsets);
    if (rc != S9_OK) goto cleanup_params;
    if (cfg.progress_cb) {
        cfg.progress_cb(cfg.progress_ctx, "ALIGN", (uint32_t)frame_count, (uint32_t)frame_count);
    }

    float ref_min_span = 1e30f;
    for (int c = 0; c < 4; ++c) {
        float sp = (float)readers[ref_idx].info.white_level - (float)readers[ref_idx].info.black_level[c];
        if (sp < ref_min_span) ref_min_span = sp;
    }
    if (ref_min_span < 1.0f) ref_min_span = 1.0f;

    float darkest_min_span = 1e30f;
    for (int c = 0; c < 4; ++c) {
        float sp = (float)readers[darkest_idx].info.white_level - (float)readers[darkest_idx].info.black_level[c];
        if (sp < darkest_min_span) darkest_min_span = sp;
    }
    if (darkest_min_span < 1.0f) darkest_min_span = 1.0f;

    double e_max = (double)darkest_min_span / gain_min;
    float out_scale = (float)(65535.0 / e_max);
    double baseline_ev = log2(e_max / (double)ref_min_span);
    if (baseline_ev < 0.0) baseline_ev = 0.0;

    for (size_t i = 0; i < frame_count; ++i) {
        params->f_gain[i] = (float)gains[i];
        params->f_inv_gain[i] = (float)(1.0 / gains[i]);
        params->f_inv_gain_sq[i] = params->f_inv_gain[i] * params->f_inv_gain[i];
        params->f_gain_sq[i] = params->f_gain[i] * params->f_gain[i];
        float scale_bits = (float)readers[i].info.white_level / 16319.0f;
        params->f_read_var[i] = 16.0f * scale_bits * scale_bits;
        if (params->f_read_var[i] < 0.5f) params->f_read_var[i] = 0.5f;
        for (int c = 0; c < 4; ++c) {
            params->f_bl[i][c] = (float)readers[i].info.black_level[c];
            float sp = (float)readers[i].info.white_level - params->f_bl[i][c];
            params->f_inv_span[i][c] = (sp > 1.0f) ? (1.0f / sp) : 1.0f;
        }
    }

    uint64_t all_clipped = 0;
    uint64_t deghosted = 0;
    uint16_t out_min = 65535u;
    uint16_t out_max = 0u;
    uint32_t smp_workers = 1u;

    if (cfg.output_format == S9_OUT_RW2_V8) {
        rc = fuse_to_rw2_v8(readers, inputs, params, &cfg, output_dng, a,
                            e_max, ref_min_span,
                            &all_clipped, &deghosted, &out_min, &out_max, &smp_workers);
    } else {
#ifdef S9_FREESTANDING
        (void)out_scale;
        rc = S9_ERR_UNSUPPORTED_FORMAT;
#else
        rc = fuse_to_dng_16(readers, params, &cfg, output_dng, a,
                            out_scale, baseline_ev,
                            &all_clipped, &deghosted, &out_min, &out_max);
#endif
    }

    if (rc == S9_OK && out_stats) {
        memset(out_stats, 0, sizeof(*out_stats));
        out_stats->width = width;
        out_stats->height = height;
        out_stats->frame_count = frame_count;
        out_stats->ref_index = ref_idx;
        out_stats->output_format = cfg.output_format;
        for (size_t i = 0; i < frame_count; ++i) {
            out_stats->ev_offsets[i] = ev_offsets[i];
            out_stats->exposure_ratios[i] = gains[i];
            out_stats->offsets[i] = params->offsets[i];
        }
        out_stats->baseline_exposure_ev = baseline_ev;
        out_stats->all_clipped_pixels = all_clipped;
        out_stats->deghosted_pixels = deghosted;
        out_stats->out_min = out_min;
        out_stats->out_max = out_max;
        out_stats->smp_workers_used = smp_workers;
    }

cleanup_params:
    s9_free(a, params);
cleanup_readers:
    for (size_t i = 0; i < frame_count; ++i) {
        s9_rw2_close(&readers[i]);
    }
    s9_free(a, readers);
    return rc;
}
