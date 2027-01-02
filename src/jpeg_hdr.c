#include "s9hdr/s9hdr_jpeg.h"
#include "s9hdr/s9hdr.h"

#include <math.h>
#include <string.h>
#if defined(_MSC_VER)
#include <intrin.h>
static inline int32_t s9_jpg_load_acq(const volatile int32_t *p) {
    int32_t v = *p;
    _ReadWriteBarrier();
    return v;
}
static inline void s9_jpg_store_rel(volatile int32_t *p, int32_t v) {
    _ReadWriteBarrier();
    *p = v;
    _mm_mfence();
}
static inline void s9_jpg_cpu_relax(void) {
    _mm_pause();
}
#else
static inline int32_t s9_jpg_load_acq(const volatile int32_t *p) {
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}
static inline void s9_jpg_store_rel(volatile int32_t *p, int32_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}
static inline void s9_jpg_cpu_relax(void) {
#if defined(__aarch64__)
    __asm__ volatile("yield" ::: "memory");
#endif
}
#endif
#if defined(__aarch64__) || defined(__ARM_NEON)
#include <arm_neon.h>
#define S9_JPEG_NEON 1
#else
#define S9_JPEG_NEON 0
#endif

#if defined(_MSC_VER)
#include <stdlib.h>
#endif

static inline uint32_t s9_bswap32(uint32_t v) {
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_bswap32(v);
#elif defined(_MSC_VER)
    return (uint32_t)_byteswap_ulong((unsigned long)v);
#else
    return ((v & 0x000000FFu) << 24) | ((v & 0x0000FF00u) << 8) |
           ((v & 0x00FF0000u) >> 8)  | ((v & 0xFF000000u) >> 24);
#endif
}

/* ---------------- JPEG Standard Tables (ITU-T T.81 / ISO 10918-1) ---------------- */

static const uint8_t k_zigzag[64] = {
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63
};

static const uint8_t k_std_lum_quant_nat[64] = {
    16, 11, 10, 16,  24,  40,  51,  61,
    12, 12, 14, 19,  26,  58,  60,  55,
    14, 13, 16, 24,  40,  57,  69,  56,
    14, 17, 22, 29,  51,  87,  80,  62,
    18, 22, 37, 56,  68, 109, 103,  77,
    24, 35, 55, 64,  81, 104, 113,  92,
    49, 64, 78, 87, 103, 121, 120, 101,
    72, 92, 95, 98, 112, 100, 103,  99
};

static const uint8_t k_std_chr_quant_nat[64] = {
    17, 18, 24, 47, 99, 99, 99, 99,
    18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99
};

static const uint8_t k_bits_dc_lum[16] = {0,1,5,1,1,1,1,1,1,0,0,0,0,0,0,0};
static const uint8_t k_val_dc_lum[12]  = {0,1,2,3,4,5,6,7,8,9,10,11};

static const uint8_t k_bits_dc_chr[16] = {0,3,1,1,1,1,1,1,1,1,1,0,0,0,0,0};
static const uint8_t k_val_dc_chr[12]  = {0,1,2,3,4,5,6,7,8,9,10,11};

static const uint8_t k_bits_ac_lum[16] = {0,2,1,3,3,2,4,3,5,5,4,4,0,0,1,0x7d};
static const uint8_t k_val_ac_lum[162] = {
    0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,0x41,0x06,0x13,0x51,0x61,0x07,
    0x22,0x71,0x14,0x32,0x81,0x91,0xa1,0x08,0x23,0x42,0xb1,0xc1,0x15,0x52,0xd1,0xf0,
    0x24,0x33,0x62,0x72,0x82,0x09,0x0a,0x16,0x17,0x18,0x19,0x1a,0x25,0x26,0x27,0x28,
    0x29,0x2a,0x34,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,0x49,
    0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,0x69,
    0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x83,0x84,0x85,0x86,0x87,0x88,0x89,
    0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,0xa6,0xa7,
    0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,0xc4,0xc5,
    0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,0xe1,0xe2,
    0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf1,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
    0xf9,0xfa
};

static const uint8_t k_bits_ac_chr[16] = {0,2,1,2,4,4,3,4,7,5,4,4,0,1,2,0x77};
static const uint8_t k_val_ac_chr[162] = {
    0x00,0x01,0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,
    0x13,0x22,0x32,0x81,0x08,0x14,0x42,0x91,0xa1,0xb1,0xc1,0x09,0x23,0x33,0x52,0xf0,
    0x15,0x62,0x72,0xd1,0x0a,0x16,0x24,0x34,0xe1,0x25,0xf1,0x17,0x18,0x19,0x1a,0x26,
    0x27,0x28,0x29,0x2a,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,
    0x49,0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,
    0x69,0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x82,0x83,0x84,0x85,0x86,0x87,
    0x88,0x89,0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,
    0xa6,0xa7,0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,
    0xc4,0xc5,0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,
    0xe2,0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
    0xf9,0xfa
};

/* ---------------- Endian Helpers ---------------- */

static uint16_t rd_be16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}
static uint16_t rd_tiff16(const uint8_t *p, bool le) {
    return le ? (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)) : rd_be16(p);
}
static uint32_t rd_tiff32(const uint8_t *p, bool le) {
    return le ? ((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24))
              : (((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3]);
}
static void wr_tiff32(uint8_t *p, uint32_t v, bool le) {
    if (le) {
        p[0] = (uint8_t)(v & 0xFFu);
        p[1] = (uint8_t)((v >> 8) & 0xFFu);
        p[2] = (uint8_t)((v >> 16) & 0xFFu);
        p[3] = (uint8_t)((v >> 24) & 0xFFu);
    } else {
        p[0] = (uint8_t)((v >> 24) & 0xFFu);
        p[1] = (uint8_t)((v >> 16) & 0xFFu);
        p[2] = (uint8_t)((v >> 8) & 0xFFu);
        p[3] = (uint8_t)(v & 0xFFu);
    }
}
static uint8_t clamp_u8(int32_t v) {
    return (v < 0) ? 0u : ((v > 255) ? 255u : (uint8_t)v);
}

/* ---------------- 13-bit Fixed-Point Loeffler 8x8 IDCT & FDCT ---------------- */

#define FIX_0_298631336  2446
#define FIX_0_390180644  3196
#define FIX_0_541196100  4433
#define FIX_0_765366865  6270
#define FIX_0_899976223  7373
#define FIX_1_175875602  9633
#define FIX_1_501321110  12299
#define FIX_1_847759065  15137
#define FIX_1_961570560  16069
#define FIX_2_053119869  16819
#define FIX_2_562915447  20995
#define FIX_3_072711026  25172

#define DESCALE(x, n) (((x) + (1 << ((n) - 1))) >> (n))

#if S9_JPEG_NEON
/*
 * 8-wide 16-bit Q15 Loeffler 1D IDCT using vqrdmulhq_n_s16.
 * Pass 1 takes dequantized coef[64] shifted << 1 (gain 2); Pass 2 outputs >> 4 + 128 (total 2D gain 1/8).
 * Uses the cancellation-free z3/z4 rotation (-0.7857/+1.1759) so intermediates never overflow int16.
 * When top4_only is true (rows 4..7 all zero), evaluates the exact 4-input reduced butterfly directly.
 */
static inline void neon_idct_1d_8col_s16(int16x8_t *x0, int16x8_t *x1, int16x8_t *x2, int16x8_t *x3,
                                         int16x8_t *x4, int16x8_t *x5, int16x8_t *x6, int16x8_t *x7,
                                         bool top4_only, int pass_idx) {
    int16x8_t r0 = *x0, r1 = *x1, r2 = *x2, r3 = *x3;
    int16x8_t tmp10, tmp11, tmp12, tmp13, t0, t1, t2, t3;

    if (top4_only) {
        int16x8_t z1   = vqrdmulhq_n_s16(r2, 17734); /*  0.541196100 */
        int16x8_t tmp2 = z1;
        int16x8_t tmp3 = vaddq_s16(z1, vqrdmulhq_n_s16(r2, 25080)); /* 1.306562965 */
        tmp10 = vaddq_s16(r0, tmp3); tmp13 = vsubq_s16(r0, tmp3);
        tmp11 = vaddq_s16(r0, tmp2); tmp12 = vsubq_s16(r0, tmp2);

        int16x8_t c1_1 = vaddq_s16(r1, vqrdmulhq_n_s16(r1, 12682)); /* 1.387039845 */
        int16x8_t c3_1 = vaddq_s16(r1, vqrdmulhq_n_s16(r1,  5763)); /* 1.175875602 */
        int16x8_t c5_1 = vqrdmulhq_n_s16(r1, 25746);                /* 0.785694958 */
        int16x8_t c7_1 = vqrdmulhq_n_s16(r1,  9041);                /* 0.275899379 */
        int16x8_t c1_3 = vaddq_s16(r3, vqrdmulhq_n_s16(r3, 12682));
        int16x8_t c3_3 = vaddq_s16(r3, vqrdmulhq_n_s16(r3,  5763));
        int16x8_t c5_3 = vqrdmulhq_n_s16(r3, 25746);
        int16x8_t c7_3 = vqrdmulhq_n_s16(r3,  9041);
        t0 = vsubq_s16(c7_1, c5_3);
        t1 = vsubq_s16(c5_1, c1_3);
        t2 = vsubq_s16(c3_1, c7_3);
        t3 = vaddq_s16(c1_1, c3_3);
    } else {
        int16x8_t r4 = *x4, r5 = *x5, r6 = *x6, r7 = *x7;
        int16x8_t z1   = vqrdmulhq_n_s16(vaddq_s16(r2, r6), 17734); /*  0.541196100 */
        int16x8_t tmp2 = vaddq_s16(z1, vsubq_s16(vqrdmulhq_n_s16(r6, 4989), vshlq_n_s16(r6, 1))); /* -1.847759065 */
        int16x8_t tmp3 = vaddq_s16(z1, vqrdmulhq_n_s16(r2, 25080)); /*  0.765366865 */
        int16x8_t tmp0 = vaddq_s16(r0, r4);
        int16x8_t tmp1 = vsubq_s16(r0, r4);
        tmp10 = vaddq_s16(tmp0, tmp3); tmp13 = vsubq_s16(tmp0, tmp3);
        tmp11 = vaddq_s16(tmp1, tmp2); tmp12 = vsubq_s16(tmp1, tmp2);

        int16x8_t s1 = vaddq_s16(r7, r1);
        int16x8_t s2 = vaddq_s16(r5, r3);
        int16x8_t s3 = vaddq_s16(r7, r3);
        int16x8_t s4 = vaddq_s16(r5, r1);
        int16x8_t z1o = vqrdmulhq_n_s16(s1, -29490); /* -0.899976223 */
        int16x8_t z2o = vsubq_s16(vqrdmulhq_n_s16(s2, -18446), vshlq_n_s16(s2, 1)); /* -2.562915447 */
        int16x8_t z3o = vaddq_s16(vqrdmulhq_n_s16(s3, -25746), vaddq_s16(s4, vqrdmulhq_n_s16(s4, 5763)));
        int16x8_t z4o = vaddq_s16(vaddq_s16(s3, vqrdmulhq_n_s16(s3, 5763)), vqrdmulhq_n_s16(s4, 25746));

        t0 = vaddq_s16(vqrdmulhq_n_s16(r7, 9786), vaddq_s16(z1o, z3o)); /* 0.298631336 */
        t1 = vaddq_s16(vaddq_s16(vshlq_n_s16(r5, 1), vqrdmulhq_n_s16(r5, 1741)), vaddq_s16(z2o, z4o)); /* 2.053119869 */
        t2 = vaddq_s16(vaddq_s16(vaddq_s16(r3, vshlq_n_s16(r3, 1)), vqrdmulhq_n_s16(r3, 2383)), vaddq_s16(z2o, z3o)); /* 3.072711026 */
        t3 = vaddq_s16(vsubq_s16(vshlq_n_s16(r1, 1), vqrdmulhq_n_s16(r1, 16341)), vaddq_s16(z1o, z4o)); /* 1.501321110 */
    }

    if (pass_idx == 1) {
        *x0 = vqaddq_s16(tmp10, t3); *x7 = vqsubq_s16(tmp10, t3);
        *x1 = vqaddq_s16(tmp11, t2); *x6 = vqsubq_s16(tmp11, t2);
        *x2 = vqaddq_s16(tmp12, t1); *x5 = vqsubq_s16(tmp12, t1);
        *x3 = vqaddq_s16(tmp13, t0); *x4 = vqsubq_s16(tmp13, t0);
    } else {
        int16x8_t v128 = vdupq_n_s16(128);
        *x0 = vaddq_s16(v128, vrshrq_n_s16(vqaddq_s16(tmp10, t3), 4));
        *x7 = vaddq_s16(v128, vrshrq_n_s16(vqsubq_s16(tmp10, t3), 4));
        *x1 = vaddq_s16(v128, vrshrq_n_s16(vqaddq_s16(tmp11, t2), 4));
        *x6 = vaddq_s16(v128, vrshrq_n_s16(vqsubq_s16(tmp11, t2), 4));
        *x2 = vaddq_s16(v128, vrshrq_n_s16(vqaddq_s16(tmp12, t1), 4));
        *x5 = vaddq_s16(v128, vrshrq_n_s16(vqsubq_s16(tmp12, t1), 4));
        *x3 = vaddq_s16(v128, vrshrq_n_s16(vqaddq_s16(tmp13, t0), 4));
        *x4 = vaddq_s16(v128, vrshrq_n_s16(vqsubq_s16(tmp13, t0), 4));
    }
}

static inline void neon_transpose_8x8_s16(int16x8_t *r0, int16x8_t *r1, int16x8_t *r2, int16x8_t *r3,
                                          int16x8_t *r4, int16x8_t *r5, int16x8_t *r6, int16x8_t *r7) {
    int16x8_t a0 = vtrn1q_s16(*r0, *r1), a1 = vtrn2q_s16(*r0, *r1);
    int16x8_t a2 = vtrn1q_s16(*r2, *r3), a3 = vtrn2q_s16(*r2, *r3);
    int16x8_t a4 = vtrn1q_s16(*r4, *r5), a5 = vtrn2q_s16(*r4, *r5);
    int16x8_t a6 = vtrn1q_s16(*r6, *r7), a7 = vtrn2q_s16(*r6, *r7);

    int32x4_t b0 = vtrn1q_s32(vreinterpretq_s32_s16(a0), vreinterpretq_s32_s16(a2));
    int32x4_t b2 = vtrn2q_s32(vreinterpretq_s32_s16(a0), vreinterpretq_s32_s16(a2));
    int32x4_t b1 = vtrn1q_s32(vreinterpretq_s32_s16(a1), vreinterpretq_s32_s16(a3));
    int32x4_t b3 = vtrn2q_s32(vreinterpretq_s32_s16(a1), vreinterpretq_s32_s16(a3));
    int32x4_t b4 = vtrn1q_s32(vreinterpretq_s32_s16(a4), vreinterpretq_s32_s16(a6));
    int32x4_t b6 = vtrn2q_s32(vreinterpretq_s32_s16(a4), vreinterpretq_s32_s16(a6));
    int32x4_t b5 = vtrn1q_s32(vreinterpretq_s32_s16(a5), vreinterpretq_s32_s16(a7));
    int32x4_t b7 = vtrn2q_s32(vreinterpretq_s32_s16(a5), vreinterpretq_s32_s16(a7));

    *r0 = vreinterpretq_s16_s64(vtrn1q_s64(vreinterpretq_s64_s32(b0), vreinterpretq_s64_s32(b4)));
    *r4 = vreinterpretq_s16_s64(vtrn2q_s64(vreinterpretq_s64_s32(b0), vreinterpretq_s64_s32(b4)));
    *r1 = vreinterpretq_s16_s64(vtrn1q_s64(vreinterpretq_s64_s32(b1), vreinterpretq_s64_s32(b5)));
    *r5 = vreinterpretq_s16_s64(vtrn2q_s64(vreinterpretq_s64_s32(b1), vreinterpretq_s64_s32(b5)));
    *r2 = vreinterpretq_s16_s64(vtrn1q_s64(vreinterpretq_s64_s32(b2), vreinterpretq_s64_s32(b6)));
    *r6 = vreinterpretq_s16_s64(vtrn2q_s64(vreinterpretq_s64_s32(b2), vreinterpretq_s64_s32(b6)));
    *r3 = vreinterpretq_s16_s64(vtrn1q_s64(vreinterpretq_s64_s32(b3), vreinterpretq_s64_s32(b7)));
    *r7 = vreinterpretq_s16_s64(vtrn2q_s64(vreinterpretq_s64_s32(b3), vreinterpretq_s64_s32(b7)));
}

/*
 * 8-wide 16-bit Q15 Loeffler 1D FDCT using vqrdmulhq_n_s16 with integer+fraction split.
 * Pass 1 inputs are (pixel-128) << 1 in [-256, +254] -> outputs in [-2048, +2032] (exact).
 * Pass 2 inputs are in [-2048, +2032], max intermediate < 22,000 (< 32,767), outputs >> 4 in [-1024, +1016].
 */
static inline void neon_fdct_1d_8col_s16(int16x8_t *x0, int16x8_t *x1, int16x8_t *x2, int16x8_t *x3,
                                         int16x8_t *x4, int16x8_t *x5, int16x8_t *x6, int16x8_t *x7,
                                         int pass_idx) {
    int16x8_t tmp0 = vaddq_s16(*x0, *x7), tmp7 = vsubq_s16(*x0, *x7);
    int16x8_t tmp1 = vaddq_s16(*x1, *x6), tmp6 = vsubq_s16(*x1, *x6);
    int16x8_t tmp2 = vaddq_s16(*x2, *x5), tmp5 = vsubq_s16(*x2, *x5);
    int16x8_t tmp3 = vaddq_s16(*x3, *x4), tmp4 = vsubq_s16(*x3, *x4);

    int16x8_t tmp10 = vaddq_s16(tmp0, tmp3), tmp13 = vsubq_s16(tmp0, tmp3);
    int16x8_t tmp11 = vaddq_s16(tmp1, tmp2), tmp12 = vsubq_s16(tmp1, tmp2);
    int16x8_t z1 = vqrdmulhq_n_s16(vaddq_s16(tmp12, tmp13), 17734); /* 0.541196100 */

    int16x8_t z4 = vaddq_s16(tmp4, tmp7), z2 = vaddq_s16(tmp5, tmp6);
    int16x8_t z3 = vaddq_s16(tmp4, tmp6), z1b = vaddq_s16(tmp5, tmp7);
    int16x8_t z34 = vaddq_s16(z3, z1b);
    int16x8_t z5 = vaddq_s16(z34, vqrdmulhq_n_s16(z34, 5763)); /* 1.175875602 */

    tmp4 = vqrdmulhq_n_s16(tmp4, 9786);                                                /*  0.298631336 */
    tmp5 = vaddq_s16(vshlq_n_s16(tmp5, 1), vqrdmulhq_n_s16(tmp5, 1741));               /*  2.053119869 */
    tmp6 = vaddq_s16(vaddq_s16(tmp6, vshlq_n_s16(tmp6, 1)), vqrdmulhq_n_s16(tmp6, 2383)); /* 3.072711026 */
    tmp7 = vaddq_s16(tmp7, vqrdmulhq_n_s16(tmp7, 16427));                              /*  1.501321110 */
    z4   = vqrdmulhq_n_s16(z4, -29490);                                                /* -0.899976223 */
    z2   = vsubq_s16(vqrdmulhq_n_s16(z2, 14322), vaddq_s16(z2, vshlq_n_s16(z2, 1)));   /* -2.562915447 */
    z3   = vaddq_s16(vsubq_s16(z5, vshlq_n_s16(z3, 1)), vqrdmulhq_n_s16(z3, 1259));    /* -1.961570560 */
    z1b  = vaddq_s16(z5, vqrdmulhq_n_s16(z1b, -12785));                                /* -0.390180644 */

    int16x8_t o0 = vaddq_s16(tmp10, tmp11);
    int16x8_t o4 = vsubq_s16(tmp10, tmp11);
    int16x8_t o2 = vaddq_s16(z1, vqrdmulhq_n_s16(tmp13, 25080));                       /*  0.765366865 */
    int16x8_t o6 = vaddq_s16(vsubq_s16(z1, vshlq_n_s16(tmp12, 1)), vqrdmulhq_n_s16(tmp12, 4989)); /* -1.847759065 */
    int16x8_t o7 = vaddq_s16(tmp4, vaddq_s16(z4, z3));
    int16x8_t o5 = vaddq_s16(tmp5, vaddq_s16(z2, z1b));
    int16x8_t o3 = vaddq_s16(tmp6, vaddq_s16(z2, z3));
    int16x8_t o1 = vaddq_s16(tmp7, vaddq_s16(z4, z1b));

    if (pass_idx == 1) {
        *x0 = o0; *x1 = o1; *x2 = o2; *x3 = o3;
        *x4 = o4; *x5 = o5; *x6 = o6; *x7 = o7;
    } else {
        *x0 = vrshrq_n_s16(o0, 4); *x1 = vrshrq_n_s16(o1, 4);
        *x2 = vrshrq_n_s16(o2, 4); *x3 = vrshrq_n_s16(o3, 4);
        *x4 = vrshrq_n_s16(o4, 4); *x5 = vrshrq_n_s16(o5, 4);
        *x6 = vrshrq_n_s16(o6, 4); *x7 = vrshrq_n_s16(o7, 4);
    }
}
#endif

#if S9_JPEG_NEON
static void jpeg_idct_8x8(const int16_t coef[64], uint8_t zz_or,
                          uint8_t *out_rows, uint32_t out_stride) {
    /*
     * Bit-exact 1D fast paths for sparse blocks (very common in Cb/Cr, sky, & edges):
     *   - Only row 0 nonzero ((zz_or & 0x38u) == 0u) -> 1 horizontal 1D IDCT, broadcast 8 rows!
     *   - Only col 0 nonzero ((zz_or & 0x07u) == 0u) -> 1 vertical 1D IDCT, broadcast 1 byte/row!
     */
    if ((zz_or & 0x38u) == 0u) {
#else
static void jpeg_idct_8x8(const int16_t coef[64], uint8_t col_mask, uint8_t row_mask,
                          uint8_t *out_rows, uint32_t out_stride) {
    if ((row_mask & 0xFEu) == 0u) {
#endif
        int32_t w0 = (int32_t)coef[0] * 4, w1 = (int32_t)coef[1] * 4;
        int32_t w2 = (int32_t)coef[2] * 4, w3 = (int32_t)coef[3] * 4;
        int32_t w4 = (int32_t)coef[4] * 4, w5 = (int32_t)coef[5] * 4;
        int32_t w6 = (int32_t)coef[6] * 4, w7 = (int32_t)coef[7] * 4;
        int32_t z1 = (w2 + w6) * FIX_0_541196100;
        int32_t tmp2 = z1 + w6 * (-FIX_1_847759065);
        int32_t tmp3 = z1 + w2 * FIX_0_765366865;
        int32_t tmp0 = (w0 + w4) << 13, tmp1 = (w0 - w4) << 13;
        int32_t tmp10 = tmp0 + tmp3, tmp13 = tmp0 - tmp3;
        int32_t tmp11 = tmp1 + tmp2, tmp12 = tmp1 - tmp2;
        int32_t t0 = w7, t1 = w5, t2 = w3, t3 = w1;
        z1 = t0 + t3; int32_t z2 = t1 + t2, z3 = t0 + t2, z4 = t1 + t3;
        int32_t z5 = (z3 + z4) * FIX_1_175875602;
        t0 *= FIX_0_298631336; t1 *= FIX_2_053119869;
        t2 *= FIX_3_072711026; t3 *= FIX_1_501321110;
        z1 *= (-FIX_0_899976223); z2 *= (-FIX_2_562915447);
        z3 *= (-FIX_1_961570560); z4 *= (-FIX_0_390180644);
        z3 += z5; z4 += z5;
        t0 += z1 + z3; t1 += z2 + z4; t2 += z2 + z3; t3 += z1 + z4;
        uint8_t row0[8];
        row0[0] = clamp_u8(128 + DESCALE(tmp10 + t3, 18));
        row0[7] = clamp_u8(128 + DESCALE(tmp10 - t3, 18));
        row0[1] = clamp_u8(128 + DESCALE(tmp11 + t2, 18));
        row0[6] = clamp_u8(128 + DESCALE(tmp11 - t2, 18));
        row0[2] = clamp_u8(128 + DESCALE(tmp12 + t1, 18));
        row0[5] = clamp_u8(128 + DESCALE(tmp12 - t1, 18));
        row0[3] = clamp_u8(128 + DESCALE(tmp13 + t0, 18));
        row0[4] = clamp_u8(128 + DESCALE(tmp13 - t0, 18));
#if S9_JPEG_NEON
        uint8x8_t v = vld1_u8(row0);
        for (uint32_t r = 0u; r < 8u; ++r) vst1_u8(out_rows + r * out_stride, v);
#else
        for (uint32_t r = 0u; r < 8u; ++r) memcpy(out_rows + r * out_stride, row0, 8u);
#endif
        return;
    }
#if S9_JPEG_NEON
    if ((zz_or & 0x07u) == 0u) {
#else
    if ((col_mask & 0xFEu) == 0u) {
#endif
        int32_t z2 = coef[16], z3 = coef[48];
        int32_t z1 = (z2 + z3) * FIX_0_541196100;
        int32_t tmp2 = z1 + z3 * (-FIX_1_847759065);
        int32_t tmp3 = z1 + z2 * FIX_0_765366865;
        int32_t tmp0 = ((int32_t)coef[0] + (int32_t)coef[32]) << 13;
        int32_t tmp1 = ((int32_t)coef[0] - (int32_t)coef[32]) << 13;
        int32_t tmp10 = tmp0 + tmp3, tmp13 = tmp0 - tmp3;
        int32_t tmp11 = tmp1 + tmp2, tmp12 = tmp1 - tmp2;
        int32_t t0 = coef[56], t1 = coef[40], t2 = coef[24], t3 = coef[8];
        z1 = t0 + t3; z2 = t1 + t2; z3 = t0 + t2; int32_t z4 = t1 + t3;
        int32_t z5 = (z3 + z4) * FIX_1_175875602;
        t0 *= FIX_0_298631336; t1 *= FIX_2_053119869;
        t2 *= FIX_3_072711026; t3 *= FIX_1_501321110;
        z1 *= (-FIX_0_899976223); z2 *= (-FIX_2_562915447);
        z3 *= (-FIX_1_961570560); z4 *= (-FIX_0_390180644);
        z3 += z5; z4 += z5;
        t0 += z1 + z3; t1 += z2 + z4; t2 += z2 + z3; t3 += z1 + z4;
        uint8_t col0[8];
        col0[0] = clamp_u8(128 + DESCALE(DESCALE(tmp10 + t3, 11), 5));
        col0[7] = clamp_u8(128 + DESCALE(DESCALE(tmp10 - t3, 11), 5));
        col0[1] = clamp_u8(128 + DESCALE(DESCALE(tmp11 + t2, 11), 5));
        col0[6] = clamp_u8(128 + DESCALE(DESCALE(tmp11 - t2, 11), 5));
        col0[2] = clamp_u8(128 + DESCALE(DESCALE(tmp12 + t1, 11), 5));
        col0[5] = clamp_u8(128 + DESCALE(DESCALE(tmp12 - t1, 11), 5));
        col0[3] = clamp_u8(128 + DESCALE(DESCALE(tmp13 + t0, 11), 5));
        col0[4] = clamp_u8(128 + DESCALE(DESCALE(tmp13 - t0, 11), 5));
        for (uint32_t r = 0u; r < 8u; ++r) {
#if S9_JPEG_NEON
            vst1_u8(out_rows + r * out_stride, vdup_n_u8(col0[r]));
#else
            uint64_t pat = (uint64_t)col0[r] * 0x0101010101010101ULL;
            memcpy(out_rows + r * out_stride, &pat, 8u);
#endif
        }
        return;
    }

#if S9_JPEG_NEON
    bool top4_rows = ((zz_or & 0x20u) == 0u);
    bool top4_cols = ((zz_or & 0x04u) == 0u);
    int16x8_t r0 = vqshlq_n_s16(vld1q_s16(coef +  0), 1);
    int16x8_t r1 = vqshlq_n_s16(vld1q_s16(coef +  8), 1);
    int16x8_t r2 = vqshlq_n_s16(vld1q_s16(coef + 16), 1);
    int16x8_t r3 = vqshlq_n_s16(vld1q_s16(coef + 24), 1);
    int16x8_t r4, r5, r6, r7;
    if (top4_rows) {
        r4 = r5 = r6 = r7 = vdupq_n_s16(0);
    } else {
        r4 = vqshlq_n_s16(vld1q_s16(coef + 32), 1);
        r5 = vqshlq_n_s16(vld1q_s16(coef + 40), 1);
        r6 = vqshlq_n_s16(vld1q_s16(coef + 48), 1);
        r7 = vqshlq_n_s16(vld1q_s16(coef + 56), 1);
    }

    neon_idct_1d_8col_s16(&r0, &r1, &r2, &r3, &r4, &r5, &r6, &r7, top4_rows, 1);
    neon_transpose_8x8_s16(&r0, &r1, &r2, &r3, &r4, &r5, &r6, &r7);
    neon_idct_1d_8col_s16(&r0, &r1, &r2, &r3, &r4, &r5, &r6, &r7, top4_cols, 2);
    neon_transpose_8x8_s16(&r0, &r1, &r2, &r3, &r4, &r5, &r6, &r7);

    vst1_u8(out_rows + 0u * out_stride, vqmovun_s16(r0));
    vst1_u8(out_rows + 1u * out_stride, vqmovun_s16(r1));
    vst1_u8(out_rows + 2u * out_stride, vqmovun_s16(r2));
    vst1_u8(out_rows + 3u * out_stride, vqmovun_s16(r3));
    vst1_u8(out_rows + 4u * out_stride, vqmovun_s16(r4));
    vst1_u8(out_rows + 5u * out_stride, vqmovun_s16(r5));
    vst1_u8(out_rows + 6u * out_stride, vqmovun_s16(r6));
    vst1_u8(out_rows + 7u * out_stride, vqmovun_s16(r7));
#else
    int32_t ws[64];

    for (int col = 0; col < 8; ++col) {
        const int16_t *in = coef + col;
        if ((col_mask & (1u << col)) == 0u) {
            ws[col +  0] = 0; ws[col +  8] = 0; ws[col + 16] = 0; ws[col + 24] = 0;
            ws[col + 32] = 0; ws[col + 40] = 0; ws[col + 48] = 0; ws[col + 56] = 0;
            continue;
        }
        if ((in[8] | in[16] | in[24] | in[32] | in[40] | in[48] | in[56]) == 0) {
            int32_t dc = (int32_t)in[0] * 4;
            ws[col +  0] = dc; ws[col +  8] = dc; ws[col + 16] = dc; ws[col + 24] = dc;
            ws[col + 32] = dc; ws[col + 40] = dc; ws[col + 48] = dc; ws[col + 56] = dc;
            continue;
        }
        int32_t z2 = in[16], z3 = in[48];
        int32_t z1 = (z2 + z3) * FIX_0_541196100;
        int32_t tmp2 = z1 + z3 * (-FIX_1_847759065);
        int32_t tmp3 = z1 + z2 * FIX_0_765366865;
        z2 = in[0]; z3 = in[32];
        int32_t tmp0 = (z2 + z3) << 13;
        int32_t tmp1 = (z2 - z3) << 13;
        int32_t tmp10 = tmp0 + tmp3, tmp13 = tmp0 - tmp3;
        int32_t tmp11 = tmp1 + tmp2, tmp12 = tmp1 - tmp2;

        int32_t t0 = in[56], t1 = in[40], t2 = in[24], t3 = in[8];
        z1 = t0 + t3; z2 = t1 + t2; z3 = t0 + t2;
        int32_t z4 = t1 + t3;
        int32_t z5 = (z3 + z4) * FIX_1_175875602;
        t0 *= FIX_0_298631336; t1 *= FIX_2_053119869;
        t2 *= FIX_3_072711026; t3 *= FIX_1_501321110;
        z1 *= (-FIX_0_899976223); z2 *= (-FIX_2_562915447);
        z3 *= (-FIX_1_961570560); z4 *= (-FIX_0_390180644);
        z3 += z5; z4 += z5;
        t0 += z1 + z3; t1 += z2 + z4; t2 += z2 + z3; t3 += z1 + z4;

        ws[col +  0] = DESCALE(tmp10 + t3, 11);
        ws[col + 56] = DESCALE(tmp10 - t3, 11);
        ws[col +  8] = DESCALE(tmp11 + t2, 11);
        ws[col + 48] = DESCALE(tmp11 - t2, 11);
        ws[col + 16] = DESCALE(tmp12 + t1, 11);
        ws[col + 40] = DESCALE(tmp12 - t1, 11);
        ws[col + 24] = DESCALE(tmp13 + t0, 11);
        ws[col + 32] = DESCALE(tmp13 - t0, 11);
    }

    for (int row = 0; row < 8; ++row) {
        const int32_t *w = ws + row * 8;
        uint8_t *out = out_rows + (uint32_t)row * out_stride;
        int32_t z2 = w[2], z3 = w[6];
        int32_t z1 = (z2 + z3) * FIX_0_541196100;
        int32_t tmp2 = z1 + z3 * (-FIX_1_847759065);
        int32_t tmp3 = z1 + z2 * FIX_0_765366865;
        int32_t tmp0 = (w[0] + w[4]) << 13;
        int32_t tmp1 = (w[0] - w[4]) << 13;
        int32_t tmp10 = tmp0 + tmp3, tmp13 = tmp0 - tmp3;
        int32_t tmp11 = tmp1 + tmp2, tmp12 = tmp1 - tmp2;

        int32_t t0 = w[7], t1 = w[5], t2 = w[3], t3 = w[1];
        z1 = t0 + t3; z2 = t1 + t2; z3 = t0 + t2;
        int32_t z4 = t1 + t3;
        int32_t z5 = (z3 + z4) * FIX_1_175875602;
        t0 *= FIX_0_298631336; t1 *= FIX_2_053119869;
        t2 *= FIX_3_072711026; t3 *= FIX_1_501321110;
        z1 *= (-FIX_0_899976223); z2 *= (-FIX_2_562915447);
        z3 *= (-FIX_1_961570560); z4 *= (-FIX_0_390180644);
        z3 += z5; z4 += z5;
        t0 += z1 + z3; t1 += z2 + z4; t2 += z2 + z3; t3 += z1 + z4;

        out[0] = clamp_u8(128 + DESCALE(tmp10 + t3, 18));
        out[7] = clamp_u8(128 + DESCALE(tmp10 - t3, 18));
        out[1] = clamp_u8(128 + DESCALE(tmp11 + t2, 18));
        out[6] = clamp_u8(128 + DESCALE(tmp11 - t2, 18));
        out[2] = clamp_u8(128 + DESCALE(tmp12 + t1, 18));
        out[5] = clamp_u8(128 + DESCALE(tmp12 - t1, 18));
        out[3] = clamp_u8(128 + DESCALE(tmp13 + t0, 18));
        out[4] = clamp_u8(128 + DESCALE(tmp13 - t0, 18));
    }
#endif
}

static void jpeg_fdct_8x8(const uint8_t *in_rows, uint32_t in_stride, int32_t out_nat[64]) {
#if S9_JPEG_NEON
    const uint8x8_t v128 = vdup_n_u8(128u);
    int16x8_t r0 = vshlq_n_s16(vreinterpretq_s16_u16(vsubl_u8(vld1_u8(in_rows + 0u * in_stride), v128)), 1);
    int16x8_t r1 = vshlq_n_s16(vreinterpretq_s16_u16(vsubl_u8(vld1_u8(in_rows + 1u * in_stride), v128)), 1);
    int16x8_t r2 = vshlq_n_s16(vreinterpretq_s16_u16(vsubl_u8(vld1_u8(in_rows + 2u * in_stride), v128)), 1);
    int16x8_t r3 = vshlq_n_s16(vreinterpretq_s16_u16(vsubl_u8(vld1_u8(in_rows + 3u * in_stride), v128)), 1);
    int16x8_t r4 = vshlq_n_s16(vreinterpretq_s16_u16(vsubl_u8(vld1_u8(in_rows + 4u * in_stride), v128)), 1);
    int16x8_t r5 = vshlq_n_s16(vreinterpretq_s16_u16(vsubl_u8(vld1_u8(in_rows + 5u * in_stride), v128)), 1);
    int16x8_t r6 = vshlq_n_s16(vreinterpretq_s16_u16(vsubl_u8(vld1_u8(in_rows + 6u * in_stride), v128)), 1);
    int16x8_t r7 = vshlq_n_s16(vreinterpretq_s16_u16(vsubl_u8(vld1_u8(in_rows + 7u * in_stride), v128)), 1);

    /* 8-wide Pass 1 (horizontal FDCT across all 8 rows in ONE pass!) */
    neon_transpose_8x8_s16(&r0, &r1, &r2, &r3, &r4, &r5, &r6, &r7);
    neon_fdct_1d_8col_s16(&r0, &r1, &r2, &r3, &r4, &r5, &r6, &r7, 1);

    /* 8-wide Pass 2 (vertical FDCT down all 8 columns in ONE pass!) */
    neon_transpose_8x8_s16(&r0, &r1, &r2, &r3, &r4, &r5, &r6, &r7);
    neon_fdct_1d_8col_s16(&r0, &r1, &r2, &r3, &r4, &r5, &r6, &r7, 2);

    vst1q_s32(out_nat +  0, vmovl_s16(vget_low_s16(r0))); vst1q_s32(out_nat +  4, vmovl_s16(vget_high_s16(r0)));
    vst1q_s32(out_nat +  8, vmovl_s16(vget_low_s16(r1))); vst1q_s32(out_nat + 12, vmovl_s16(vget_high_s16(r1)));
    vst1q_s32(out_nat + 16, vmovl_s16(vget_low_s16(r2))); vst1q_s32(out_nat + 20, vmovl_s16(vget_high_s16(r2)));
    vst1q_s32(out_nat + 24, vmovl_s16(vget_low_s16(r3))); vst1q_s32(out_nat + 28, vmovl_s16(vget_high_s16(r3)));
    vst1q_s32(out_nat + 32, vmovl_s16(vget_low_s16(r4))); vst1q_s32(out_nat + 36, vmovl_s16(vget_high_s16(r4)));
    vst1q_s32(out_nat + 40, vmovl_s16(vget_low_s16(r5))); vst1q_s32(out_nat + 44, vmovl_s16(vget_high_s16(r5)));
    vst1q_s32(out_nat + 48, vmovl_s16(vget_low_s16(r6))); vst1q_s32(out_nat + 52, vmovl_s16(vget_high_s16(r6)));
    vst1q_s32(out_nat + 56, vmovl_s16(vget_low_s16(r7))); vst1q_s32(out_nat + 60, vmovl_s16(vget_high_s16(r7)));
#else
    int32_t ws[64];

    for (int row = 0; row < 8; ++row) {
        const uint8_t *s = in_rows + (uint32_t)row * in_stride;
        int32_t d0 = (int32_t)s[0] - 128, d1 = (int32_t)s[1] - 128;
        int32_t d2 = (int32_t)s[2] - 128, d3 = (int32_t)s[3] - 128;
        int32_t d4 = (int32_t)s[4] - 128, d5 = (int32_t)s[5] - 128;
        int32_t d6 = (int32_t)s[6] - 128, d7 = (int32_t)s[7] - 128;

        int32_t tmp0 = d0 + d7, tmp7 = d0 - d7;
        int32_t tmp1 = d1 + d6, tmp6 = d1 - d6;
        int32_t tmp2 = d2 + d5, tmp5 = d2 - d5;
        int32_t tmp3 = d3 + d4, tmp4 = d3 - d4;

        int32_t tmp10 = tmp0 + tmp3, tmp13 = tmp0 - tmp3;
        int32_t tmp11 = tmp1 + tmp2, tmp12 = tmp1 - tmp2;

        int32_t *w = ws + row * 8;
        w[0] = (tmp10 + tmp11) << 2;
        w[4] = (tmp10 - tmp11) << 2;
        int32_t z1 = (tmp12 + tmp13) * FIX_0_541196100;
        w[2] = DESCALE(z1 + tmp13 * FIX_0_765366865, 11);
        w[6] = DESCALE(z1 + tmp12 * (-FIX_1_847759065), 11);

        int32_t z4 = tmp4 + tmp7, z2 = tmp5 + tmp6;
        int32_t z3 = tmp4 + tmp6, z1b = tmp5 + tmp7;
        int32_t z5 = (z3 + z1b) * FIX_1_175875602;
        tmp4 *= FIX_0_298631336; tmp5 *= FIX_2_053119869;
        tmp6 *= FIX_3_072711026; tmp7 *= FIX_1_501321110;
        z4 *= (-FIX_0_899976223); z2 *= (-FIX_2_562915447);
        z3 *= (-FIX_1_961570560); z1b *= (-FIX_0_390180644);
        z3 += z5; z1b += z5;

        w[7] = DESCALE(tmp4 + z4 + z3, 11);
        w[5] = DESCALE(tmp5 + z2 + z1b, 11);
        w[3] = DESCALE(tmp6 + z2 + z3, 11);
        w[1] = DESCALE(tmp7 + z4 + z1b, 11);
    }

    for (int col = 0; col < 8; ++col) {
        int32_t *w = ws + col;
        int32_t tmp0 = w[0] + w[56], tmp7 = w[0] - w[56];
        int32_t tmp1 = w[8] + w[48], tmp6 = w[8] - w[48];
        int32_t tmp2 = w[16] + w[40], tmp5 = w[16] - w[40];
        int32_t tmp3 = w[24] + w[32], tmp4 = w[24] - w[32];

        int32_t tmp10 = tmp0 + tmp3, tmp13 = tmp0 - tmp3;
        int32_t tmp11 = tmp1 + tmp2, tmp12 = tmp1 - tmp2;

        out_nat[col +  0] = DESCALE(tmp10 + tmp11, 5);
        out_nat[col + 32] = DESCALE(tmp10 - tmp11, 5);
        int32_t z1 = (tmp12 + tmp13) * FIX_0_541196100;
        out_nat[col + 16] = DESCALE(z1 + tmp13 * FIX_0_765366865, 18);
        out_nat[col + 48] = DESCALE(z1 + tmp12 * (-FIX_1_847759065), 18);

        int32_t z4 = tmp4 + tmp7, z2 = tmp5 + tmp6;
        int32_t z3 = tmp4 + tmp6, z1b = tmp5 + tmp7;
        int32_t z5 = (z3 + z1b) * FIX_1_175875602;
        tmp4 *= FIX_0_298631336; tmp5 *= FIX_2_053119869;
        tmp6 *= FIX_3_072711026; tmp7 *= FIX_1_501321110;
        z4 *= (-FIX_0_899976223); z2 *= (-FIX_2_562915447);
        z3 *= (-FIX_1_961570560); z1b *= (-FIX_0_390180644);
        z3 += z5; z1b += z5;

        out_nat[col + 56] = DESCALE(tmp4 + z4 + z3, 18);
        out_nat[col + 40] = DESCALE(tmp5 + z2 + z1b, 18);
        out_nat[col + 24] = DESCALE(tmp6 + z2 + z3, 18);
        out_nat[col +  8] = DESCALE(tmp7 + z4 + z1b, 18);
    }
#endif
}

/* ---------------- EXIF + MPF Header Parser ---------------- */

static double approx_log2_pos(double e) {
    if (e <= 0.0) return 0.0;
    union { double d; uint64_t u; } bits = { e };
    int exp2 = (int)((bits.u >> 52) & 0x7FFull) - 1023;
    bits.u = (bits.u & 0x000FFFFFFFFFFFFFull) | 0x3FF0000000000000ull;
    double m = bits.d - 1.0;
    return (double)exp2 + m * (1.44269504 - m * (0.72134752 - 0.48089835 * m));
}

static bool parse_jpg_datetime_ms(const char *dt_str, const char *subsec_str, int64_t *out_ms) {
    if (!dt_str || !out_ms) return false;
    for (int i = 0; i < 19; ++i) {
        char c = dt_str[i];
        if (i == 4 || i == 7 || i == 13 || i == 16) {
            if (c != ':' && c != '-') return false;
        } else if (i == 10) {
            if (c != ' ' && c != 'T') return false;
        } else if (c < '0' || c > '9') {
            return false;
        }
    }
    int yr = (dt_str[0] - '0') * 1000 + (dt_str[1] - '0') * 100 + (dt_str[2] - '0') * 10 + (dt_str[3] - '0');
    int mo = (dt_str[5] - '0') * 10 + (dt_str[6] - '0');
    int dy = (dt_str[8] - '0') * 10 + (dt_str[9] - '0');
    int hh = (dt_str[11] - '0') * 10 + (dt_str[12] - '0');
    int mm = (dt_str[14] - '0') * 10 + (dt_str[15] - '0');
    int ss = (dt_str[17] - '0') * 10 + (dt_str[18] - '0');
    if (yr < 1970 || mo < 1 || mo > 12 || dy < 1 || dy > 31 || hh > 23 || mm > 59 || ss > 60) {
        return false;
    }
    int y = yr - (mo <= 2 ? 1 : 0);
    int era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153u * (unsigned)(mo + (mo > 2 ? -3 : 9)) + 2u) / 5u + (unsigned)dy - 1u;
    unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    int64_t days = (int64_t)era * 146097LL + (int64_t)doe - 719468LL;

    int sub_ms = 0;
    if (subsec_str) {
        int mul = 100;
        for (int i = 0; subsec_str[i] >= '0' && subsec_str[i] <= '9' && mul >= 1; ++i) {
            sub_ms += (subsec_str[i] - '0') * mul;
            mul /= 10;
        }
    }
    *out_ms = ((days * 86400LL + (int64_t)hh * 3600LL + (int64_t)mm * 60LL + (int64_t)ss) * 1000LL) + sub_ms;
    return true;
}

static void read_tiff_ascii_mem(const uint8_t *tiff, uint32_t tiff_len, bool le,
                                uint32_t cnt, const uint8_t *val_b, char *dst, size_t cap) {
    if (cap == 0u) return;
    dst[0] = '\0';
    if (cnt == 0u) return;
    size_t n = (cnt < cap - 1u) ? (size_t)cnt : (cap - 1u);
    if (cnt <= 4u) {
        memcpy(dst, val_b, n);
        dst[n] = '\0';
    } else {
        uint32_t off = rd_tiff32(val_b, le);
        if (off + n <= tiff_len) {
            memcpy(dst, tiff + off, n);
            dst[n] = '\0';
        }
    }
}

static void parse_exif_app1(const uint8_t *seg, uint32_t seg_payload_len,
                            uint32_t seg_payload_file_off, s9_jpeg_exif_t *out) {
    if (seg_payload_len < 16u || memcmp(seg, "Exif\0\0", 6) != 0) return;
    const uint8_t *tiff = seg + 6u;
    uint32_t tiff_len = seg_payload_len - 6u;
    uint32_t tiff_file_off = seg_payload_file_off + 6u;

    bool le = false;
    if (tiff[0] == 'I' && tiff[1] == 'I' && tiff[2] == 42 && tiff[3] == 0) le = true;
    else if (tiff[0] == 'M' && tiff[1] == 'M' && tiff[2] == 0 && tiff[3] == 42) le = false;
    else return;

    uint32_t ifd0_off = rd_tiff32(tiff + 4u, le);
    if (ifd0_off + 2u > tiff_len) return;
    uint16_t n0 = rd_tiff16(tiff + ifd0_off, le);
    if (ifd0_off + 2u + (uint32_t)n0 * 12u + 4u > tiff_len) return;

    uint32_t exif_ifd_off = 0u;
    for (uint16_t k = 0u; k < n0; ++k) {
        const uint8_t *e = tiff + ifd0_off + 2u + (uint32_t)k * 12u;
        uint16_t tag = rd_tiff16(e, le);
        if (tag == 0x8769u) {
            exif_ifd_off = rd_tiff32(e + 8u, le);
        }
    }

    char dt_orig[24] = {0};
    char subsec[8] = {0};

    if (exif_ifd_off > 0u && exif_ifd_off + 2u <= tiff_len) {
        uint16_t ne = rd_tiff16(tiff + exif_ifd_off, le);
        for (uint16_t k = 0u; k < ne && exif_ifd_off + 2u + (uint32_t)(k + 1u) * 12u <= tiff_len; ++k) {
            const uint8_t *e = tiff + exif_ifd_off + 2u + (uint32_t)k * 12u;
            uint16_t tag = rd_tiff16(e, le);
            uint16_t typ = rd_tiff16(e + 2u, le);
            uint32_t cnt = rd_tiff32(e + 4u, le);
            uint32_t val = rd_tiff32(e + 8u, le);
            if (tag == 0x829Au && typ == 5u && val + 8u <= tiff_len) {
                uint32_t num = rd_tiff32(tiff + val, le);
                uint32_t den = rd_tiff32(tiff + val + 4u, le);
                if (den > 0u && num > 0u) {
                    out->exposure_time_sec = (double)num / (double)den;
                    out->has_exposure = true;
                }
            } else if (tag == 0x829Du && typ == 5u && val + 8u <= tiff_len) {
                uint32_t num = rd_tiff32(tiff + val, le);
                uint32_t den = rd_tiff32(tiff + val + 4u, le);
                if (den > 0u) out->f_number = (double)num / (double)den;
            } else if (tag == 0x8827u) {
                out->iso = (typ == 3u) ? (uint32_t)rd_tiff16(e + 8u, le) : val;
            } else if (tag == 0x9003u) {
                read_tiff_ascii_mem(tiff, tiff_len, le, cnt, e + 8u, dt_orig, sizeof(dt_orig));
            } else if (tag == 0x9204u && typ == 10u && val + 8u <= tiff_len) {
                int32_t num = (int32_t)rd_tiff32(tiff + val, le);
                int32_t den = (int32_t)rd_tiff32(tiff + val + 4u, le);
                if (den != 0) {
                    out->exposure_bias_ev = (double)num / (double)den;
                    out->has_bias = true;
                }
            } else if (tag == 0x920Au && typ == 5u && val + 8u <= tiff_len) {
                uint32_t num = rd_tiff32(tiff + val, le);
                uint32_t den = rd_tiff32(tiff + val + 4u, le);
                if (den > 0u && num > 0u) {
                    out->focal_length_mm = (double)num / (double)den;
                    out->has_focal_mm = true;
                }
            } else if (tag == 0x927Cu && cnt >= 26u && val + 14u <= tiff_len &&
                       memcmp(tiff + val, "Panasonic\0\0\0", 12) == 0) {
                uint16_t mc = rd_tiff16(tiff + val + 12u, le);
                for (uint16_t m = 0u; m < mc && val + 14u + (uint32_t)(m + 1u) * 12u <= tiff_len; ++m) {
                    const uint8_t *me = tiff + val + 14u + (uint32_t)m * 12u;
                    uint16_t mtag = rd_tiff16(me, le);
                    uint16_t mtyp = rd_tiff16(me + 2u, le);
                    if (mtag == 0x0045u && mtyp == 3u) {
                        out->mn_bracket_mode = rd_tiff16(me + 8u, le);
                        out->has_mn_bracket = true;
                    } else if (mtag == 0x002Bu) {
                        out->mn_sequence_num = (mtyp == 3u) ? (uint32_t)rd_tiff16(me + 8u, le) : rd_tiff32(me + 8u, le);
                    }
                }
            } else if (tag == 0x9291u) {
                read_tiff_ascii_mem(tiff, tiff_len, le, cnt, e + 8u, subsec, sizeof(subsec));
            } else if (tag == 0xA402u) {
                uint16_t em = (typ == 3u) ? rd_tiff16(e + 8u, le) : (uint16_t)val;
                if (em <= 16u) {
                    out->exposure_mode = em;
                    out->has_exposure_mode = true;
                }
            }
        }
    }

    if (dt_orig[0] != '\0') {
        int64_t t_ms = 0;
        if (parse_jpg_datetime_ms(dt_orig, subsec, &t_ms)) {
            out->capture_time_ms = t_ms;
            out->has_capture_time = true;
        }
    }

    if (out->has_exposure && out->exposure_time_sec > 0.0) {
        double iso_v = (out->iso > 0u) ? (double)out->iso : 100.0;
        double e = out->exposure_time_sec * (iso_v / 100.0);
        if (out->f_number > 0.1) e /= (out->f_number * out->f_number);
        out->computed_ev = approx_log2_pos(e);
    } else if (out->has_bias) {
        out->computed_ev = out->exposure_bias_ev;
    }

    /* IFD1 embedded grid thumbnail (~160x120) */
    uint32_t ifd1_off = rd_tiff32(tiff + ifd0_off + 2u + (uint32_t)n0 * 12u, le);
    if (ifd1_off > 0u && ifd1_off + 2u <= tiff_len) {
        uint16_t n1 = rd_tiff16(tiff + ifd1_off, le);
        uint32_t j_off = 0u, j_len = 0u, len_field_rel = 0u;
        for (uint16_t k = 0u; k < n1 && ifd1_off + 2u + (uint32_t)(k + 1u) * 12u <= tiff_len; ++k) {
            uint32_t erel = ifd1_off + 2u + (uint32_t)k * 12u;
            const uint8_t *e = tiff + erel;
            uint16_t tag = rd_tiff16(e, le);
            if (tag == 0x0201u) j_off = rd_tiff32(e + 8u, le);
            else if (tag == 0x0202u) {
                j_len = rd_tiff32(e + 8u, le);
                len_field_rel = erel + 8u;
            }
        }
        if (j_off > 0u && j_len > 32u && j_off + j_len <= tiff_len && len_field_rel > 0u) {
            out->has_ifd1_thumb = true;
            out->ifd1_thumb_off = tiff_file_off + j_off;
            out->ifd1_thumb_len = j_len;
            out->ifd1_thumb_cap = tiff_len - j_off;
            out->ifd1_len_field_off = tiff_file_off + len_field_rel;
        }
    }
}

static void parse_mpf_app2(const uint8_t *seg, uint32_t seg_payload_len,
                           uint32_t seg_payload_file_off, s9_jpeg_exif_t *out) {
    if (seg_payload_len < 64u || memcmp(seg, "MPF\0", 4) != 0) return;
    const uint8_t *mpf = seg + 4u;
    uint32_t mpf_len = seg_payload_len - 4u;
    uint32_t mpf_file_off = seg_payload_file_off + 4u;

    bool le = false;
    if (mpf[0] == 'I' && mpf[1] == 'I' && mpf[2] == 42 && mpf[3] == 0) le = true;
    else if (mpf[0] == 'M' && mpf[1] == 'M' && mpf[2] == 0 && mpf[3] == 42) le = false;
    else return;

    uint32_t ifd_off = rd_tiff32(mpf + 4u, le);
    if (ifd_off + 2u > mpf_len) return;
    uint16_t n = rd_tiff16(mpf + ifd_off, le);
    uint32_t num_imgs = 0u, entries_rel = 0u;
    for (uint16_t k = 0u; k < n && ifd_off + 2u + (uint32_t)(k + 1u) * 12u <= mpf_len; ++k) {
        const uint8_t *e = mpf + ifd_off + 2u + (uint32_t)k * 12u;
        uint16_t tag = rd_tiff16(e, le);
        if (tag == 0xB001u) num_imgs = rd_tiff32(e + 8u, le);
        else if (tag == 0xB002u) entries_rel = rd_tiff32(e + 8u, le);
    }
    if (num_imgs >= 2u && entries_rel > 0u && entries_rel + 32u <= mpf_len) {
        uint32_t img2_sz  = rd_tiff32(mpf + entries_rel + 16u + 4u, le);
        uint32_t img2_rel = rd_tiff32(mpf + entries_rel + 16u + 8u, le);
        if (img2_sz > 256u && img2_rel > 0u) {
            out->has_mpf = true;
            out->mpf_little_endian   = le;
            out->mpf_tiff_off        = mpf_file_off;
            out->mpf_entry0_size_off = mpf_file_off + entries_rel + 4u;
            out->mpf_entry1_size_off = mpf_file_off + entries_rel + 16u + 4u;
            out->mpf_entry1_off_off  = mpf_file_off + entries_rel + 16u + 8u;
            out->mp2_src_off         = mpf_file_off + img2_rel;
            out->mp2_src_size        = img2_sz;
        }
    }
}

void s9_jpeg_fuse_cfg_default(s9_jpeg_fuse_cfg_t *cfg) {
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->quality = 93u;
    cfg->deghost_strength = 1.0f;
    cfg->auto_align = true;
}

int s9_jpeg_probe_exif(s9_io_t *io, s9_jpeg_exif_t *out_exif) {
    if (!io || !io->read || !io->seek || !out_exif) return S9_ERR_INVALID_ARG;
    memset(out_exif, 0, sizeof(*out_exif));
    if (io->seek(io->ctx, 0, S9_SEEK_SET) != 0) return S9_ERR_IO;

    uint8_t hdr[4];
    if (io->read(io->ctx, hdr, 2u) != 2u || hdr[0] != 0xFFu || hdr[1] != 0xD8u) {
        return S9_ERR_FORMAT;
    }

    uint32_t file_pos = 2u;
    bool prefix_open = true;
    out_exif->prefix_end_off = 2u;

    const s9_alloc_t *al = s9_alloc_default();
    uint8_t *seg_buf = (uint8_t *)s9_malloc(al, 65536u);
    if (!seg_buf) return S9_ERR_OOM;

    int rc = S9_ERR_FORMAT;
    for (int iter = 0; iter < 64; ++iter) {
        uint8_t b = 0u;
        do {
            if (io->read(io->ctx, &b, 1u) != 1u) goto done;
            file_pos += 1u;
        } while (b != 0xFFu);
        do {
            if (io->read(io->ctx, &b, 1u) != 1u) goto done;
            file_pos += 1u;
        } while (b == 0xFFu);

        if (b == 0xD8u || b == 0x00u || (b >= 0xD0u && b <= 0xD7u)) continue;
        if (b == 0xD9u) break;

        uint8_t len_b[2];
        if (io->read(io->ctx, len_b, 2u) != 2u) goto done;
        file_pos += 2u;
        uint16_t seglen = rd_be16(len_b);
        if (seglen < 2u) goto done;
        uint32_t payload_len = (uint32_t)seglen - 2u;
        uint32_t payload_off = file_pos;

        if ((b >= 0xE0u && b <= 0xEFu) || b == 0xFEu) {
            if (b == 0xE1u || b == 0xE2u) {
                if (io->read(io->ctx, seg_buf, payload_len) != payload_len) goto done;
                if (b == 0xE1u && out_exif->ifd1_thumb_off == 0u) {
                    parse_exif_app1(seg_buf, payload_len, payload_off, out_exif);
                } else if (b == 0xE2u && !out_exif->has_mpf) {
                    parse_mpf_app2(seg_buf, payload_len, payload_off, out_exif);
                }
            } else {
                if (io->seek(io->ctx, (int64_t)(payload_off + payload_len), S9_SEEK_SET) != 0) goto done;
            }
            file_pos = payload_off + payload_len;
            if (prefix_open) {
                out_exif->prefix_end_off = file_pos;
            }
            continue;
        }

        prefix_open = false;
        if (b == 0xC0u) {
            if (payload_len < 9u || payload_len > 64u) goto done;
            if (io->read(io->ctx, seg_buf, payload_len) != payload_len) goto done;
            file_pos += payload_len;
            uint8_t prec = seg_buf[0];
            out_exif->height     = rd_be16(seg_buf + 1u);
            out_exif->width      = rd_be16(seg_buf + 3u);
            out_exif->components = seg_buf[5];
            if (prec != 8u || out_exif->components != 3u || out_exif->width == 0u || out_exif->height == 0u) {
                rc = S9_ERR_UNSUPPORTED_FORMAT;
                goto done;
            }
            out_exif->y_h_samp = (uint8_t)(seg_buf[7] >> 4);
            out_exif->y_v_samp = (uint8_t)(seg_buf[7] & 0x0Fu);
            rc = S9_OK;
            break;
        } else if (b >= 0xC1u && b <= 0xCFu && b != 0xC4u && b != 0xC8u && b != 0xCCu) {
            rc = S9_ERR_UNSUPPORTED_FORMAT;
            goto done;
        } else if (b == 0xDAu) {
            break;
        } else {
            if (io->seek(io->ctx, (int64_t)(payload_off + payload_len), S9_SEEK_SET) != 0) goto done;
            file_pos = payload_off + payload_len;
        }
    }

done:
    s9_free(al, seg_buf);
    return rc;
}

/* ---------------- Ultra HDR (ISO/IEC 21496-1 + GContainer XMP + MPF) Helpers ---------------- */

#define UHDR_XMP_NS             "http://ns.adobe.com/xap/1.0/"
#define UHDR_XMP_NS_LEN         29u /* includes NUL terminator */
#define UHDR_ISO_NS             "urn:iso:std:iso:ts:21496:-1"
#define UHDR_ISO_NS_LEN         28u /* includes NUL terminator */
#define UHDR_PRIMARY_XMP_CAP    991u /* 2+29+991 = 1022 (even; matches native S9 0x00C9A0..0x00CDA0 so MPF TIFF is 8B-aligned at 0x00CDA8) */
#define UHDR_GM_SCRATCH_OFF     0x80000u /* 512 KiB into 1 MiB DRAM scratch (below 992 KiB I/O buf) */
#define UHDR_GM_SCRATCH_MIN     0xC0000u /* Require >= 768 KiB DRAM scratch */
#define UHDR_GM_OUT_CAP_SCRATCH 98304u   /* 96 KiB compressed Gain Map JPEG cap in DRAM scratch */
#define UHDR_GM_OUT_CAP_HEAP    65536u   /* 64 KiB compressed Gain Map JPEG cap on host heap */

static size_t uhdr_append_str(char *dst, size_t cap, size_t pos, const char *s) {
    while (*s != '\0' && pos < cap) {
        dst[pos++] = *s++;
    }
    return pos;
}

static size_t uhdr_append_u32(char *dst, size_t cap, size_t pos, uint32_t v) {
    char tmp[12];
    size_t n = 0u;
    do {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v != 0u && n < sizeof(tmp));
    while (n > 0u && pos < cap) {
        dst[pos++] = tmp[--n];
    }
    return pos;
}

static size_t uhdr_append_milli(char *dst, size_t cap, size_t pos, uint32_t milli) {
    pos = uhdr_append_u32(dst, cap, pos, milli / 1000u);
    if (pos < cap) dst[pos++] = '.';
    uint32_t frac = milli % 1000u;
    if (pos < cap) dst[pos++] = (char)('0' + ((frac / 100u) % 10u));
    if (pos < cap) dst[pos++] = (char)('0' + ((frac / 10u) % 10u));
    if (pos < cap) dst[pos++] = (char)('0' + (frac % 10u));
    return pos;
}

static void uhdr_extract_xmp_about(const uint8_t *buf, size_t len, char out[48]) {
    out[0] = '\0';
    static const char k_needle[] = "rdf:about=\"";
    const size_t nlen = sizeof(k_needle) - 1u;
    if (!buf || len <= nlen) return;
    for (size_t i = 0u; i + nlen < len; ++i) {
        if (memcmp(buf + i, k_needle, nlen) == 0) {
            size_t s = i + nlen;
            size_t k = 0u;
            while (s + k < len && k < 47u) {
                char ch = (char)buf[s + k];
                if (ch == '"' || ch == '<' || ch == '>' || (uint8_t)ch < 0x20u) break;
                out[k++] = ch;
            }
            if (s + k < len && buf[s + k] == '"') {
                out[k] = '\0';
            } else {
                out[0] = '\0';
            }
            return;
        }
    }
}

/*
 * Write canonical GContainer + hdrgm:Version="1.0" Primary XMP wrapped in a Panasonic-compatible
 * <?xpacket ...?> envelope with <xmp:Rating>0</xmp:Rating> into a fixed-length buffer [0..cap).
 * Space padding goes inside the xpacket before <?xpacket end='w'?> so in-place patching never
 * changes the APP1 segment length and Lumix Lab / PTP XMP scanners parse it cleanly.
 */
static void uhdr_format_primary_xmp(char *dst, size_t cap,
                                    const char *about_opt,
                                    uint32_t primary_pad, uint32_t gm_len) {
    static const char k_xpacket_end[] = "<?xpacket end='w'?>";
    const size_t end_len = sizeof(k_xpacket_end) - 1u;
    const size_t body_cap = (cap > end_len) ? (cap - end_len) : 0u;
    size_t p = 0u;
    p = uhdr_append_str(dst, body_cap, p,
        "<?xpacket begin='\xEF\xBB\xBF' id='W5M0MpCehiHzreSzNTczkc9d'?>"
        "<x:xmpmeta xmlns:x=\"adobe:ns:meta/\">"
        "<rdf:RDF xmlns:rdf=\"http://www.w3.org/1999/02/22-rdf-syntax-ns#\">"
        "<rdf:Description rdf:about=\"");
    if (about_opt && about_opt[0] != '\0') {
        p = uhdr_append_str(dst, body_cap, p, about_opt);
    }
    p = uhdr_append_str(dst, body_cap, p,
        "\""
        " xmlns:xmp=\"http://ns.adobe.com/xap/1.0/\""
        " xmlns:dc=\"http://purl.org/dc/elements/1.1/\""
        " xmlns:hdrgm=\"http://ns.adobe.com/hdr-gain-map/1.0/\""
        " xmlns:Container=\"http://ns.google.com/photos/1.0/container/\""
        " xmlns:Item=\"http://ns.google.com/photos/1.0/container/item/\""
        " hdrgm:Version=\"1.0\">"
        "<xmp:Rating>0</xmp:Rating>"
        "<Container:Directory><rdf:Seq>"
        "<rdf:li rdf:parseType=\"Resource\">"
        "<Container:Item Item:Semantic=\"Primary\" Item:Mime=\"image/jpeg\"");
    if (primary_pad > 0u) {
        p = uhdr_append_str(dst, body_cap, p, " Item:Padding=\"");
        p = uhdr_append_u32(dst, body_cap, p, primary_pad);
        p = uhdr_append_str(dst, body_cap, p, "\"");
    }
    p = uhdr_append_str(dst, body_cap, p,
        "/></rdf:li>"
        "<rdf:li rdf:parseType=\"Resource\">"
        "<Container:Item Item:Semantic=\"GainMap\" Item:Mime=\"image/jpeg\" Item:Length=\"");
    p = uhdr_append_u32(dst, body_cap, p, gm_len);
    p = uhdr_append_str(dst, body_cap, p,
        "\"/></rdf:li>"
        "</rdf:Seq></Container:Directory>"
        "</rdf:Description></rdf:RDF></x:xmpmeta>");
    while (p < body_cap) dst[p++] = ' ';
    (void)uhdr_append_str(dst, cap, p, k_xpacket_end);
}

static size_t uhdr_format_gainmap_xmp(char *dst, size_t cap,
                                      uint32_t headroom_milli,
                                      uint32_t oplus_scale_milli) {
    size_t p = 0u;
    p = uhdr_append_str(dst, cap, p,
        "<x:xmpmeta xmlns:x=\"adobe:ns:meta/\" x:xmptk=\"Adobe XMP Core 5.1.2\">"
        "<rdf:RDF xmlns:rdf=\"http://www.w3.org/1999/02/22-rdf-syntax-ns#\">"
        "<rdf:Description rdf:about=\"\""
        " xmlns:hdrgm=\"http://ns.adobe.com/hdr-gain-map/1.0/\""
        " hdrgm:Version=\"1.0\""
        " hdrgm:GainMapMin=\"0\""
        " hdrgm:GainMapMax=\"");
    p = uhdr_append_milli(dst, cap, p, headroom_milli);
    p = uhdr_append_str(dst, cap, p,
        "\""
        " hdrgm:Gamma=\"1\""
        " hdrgm:OffsetSDR=\"0.015625\""
        " hdrgm:OffsetHDR=\"0.015625\""
        " hdrgm:HDRCapacityMin=\"0\""
        " hdrgm:HDRCapacityMax=\"");
    p = uhdr_append_milli(dst, cap, p, headroom_milli);
    p = uhdr_append_str(dst, cap, p,
        "\""
        " hdrgm:BaseRenditionIsHDR=\"False\""
        " hdrgm:OplusScale=\"");
    p = uhdr_append_milli(dst, cap, p, oplus_scale_milli);
    p = uhdr_append_str(dst, cap, p,
        "\"/>"
        "</rdf:RDF></x:xmpmeta>");
    return p;
}

static void uhdr_wr_be16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

static void uhdr_wr_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)((v >> 16) & 0xFFu);
    p[2] = (uint8_t)((v >> 8) & 0xFFu);
    p[3] = (uint8_t)(v & 0xFFu);
}

static void uhdr_wr_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static void uhdr_wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)(v >> 24);
}

static void uhdr_build_iso21496_primary_app2(uint8_t out[36]) {
    out[0] = 0xFFu; out[1] = 0xE2u;
    uhdr_wr_be16(out + 2u, (uint16_t)(2u + UHDR_ISO_NS_LEN + 4u)); /* 34 = 0x0022 */
    memcpy(out + 4u, UHDR_ISO_NS, UHDR_ISO_NS_LEN);
    uhdr_wr_be16(out + 32u, 0u); /* minimum_version = 0 */
    uhdr_wr_be16(out + 34u, 0u); /* writer_version  = 0 */
}

static void uhdr_build_iso21496_gainmap_app2(uint8_t out[93], uint32_t headroom_milli) {
    out[0] = 0xFFu; out[1] = 0xE2u;
    uhdr_wr_be16(out + 2u, (uint16_t)(2u + UHDR_ISO_NS_LEN + 61u)); /* 91 = 0x005B */
    memcpy(out + 4u, UHDR_ISO_NS, UHDR_ISO_NS_LEN);
    uint8_t *q = out + 4u + UHDR_ISO_NS_LEN;
    uhdr_wr_be16(q + 0u, 0u);              /* minimum_version = 0 */
    uhdr_wr_be16(q + 2u, 0u);              /* writer_version  = 0 */
    q[4] = 0x40u;                          /* single-channel (bit7=0), use_base_colour_space (bit6=1) */
    uhdr_wr_be32(q + 5u,  0u);             /* base_hdr_headroom_n = 0 */
    uhdr_wr_be32(q + 9u,  1u);             /* base_hdr_headroom_d = 1 */
    uhdr_wr_be32(q + 13u, headroom_milli); /* alternate_hdr_headroom_n */
    uhdr_wr_be32(q + 17u, 1000u);          /* alternate_hdr_headroom_d */
    /* Channel 0 (5 rational pairs = 40 bytes) */
    uhdr_wr_be32(q + 21u, 0u);             /* gain_map_min_n = 0 */
    uhdr_wr_be32(q + 25u, 1u);             /* gain_map_min_d = 1 */
    uhdr_wr_be32(q + 29u, headroom_milli); /* gain_map_max_n */
    uhdr_wr_be32(q + 33u, 1000u);          /* gain_map_max_d */
    uhdr_wr_be32(q + 37u, 1u);             /* gamma_n = 1 */
    uhdr_wr_be32(q + 41u, 1u);             /* gamma_d = 1 */
    uhdr_wr_be32(q + 45u, 1u);             /* base_offset_n = 1 */
    uhdr_wr_be32(q + 49u, 64u);            /* base_offset_d = 64 (0.015625) */
    uhdr_wr_be32(q + 53u, 1u);             /* alternate_offset_n = 1 */
    uhdr_wr_be32(q + 57u, 64u);            /* alternate_offset_d = 64 (0.015625) */
}

/* Build little-endian ('II') CIPA DC-007 APP2 MPF segment matching native DC-S9 for 2 or 3 images. */
static uint32_t uhdr_build_mpf_app2(uint8_t out[112], uint32_t num_entries,
                                    uint32_t attr0, uint32_t attr1, uint32_t attr2) {
    uint32_t tiff_len = 50u + 16u * num_entries;
    uint32_t seg_len  = 2u + 4u + tiff_len;
    memset(out, 0, 2u + seg_len);
    out[0] = 0xFFu; out[1] = 0xE2u;
    uhdr_wr_be16(out + 2u, (uint16_t)seg_len);
    out[4] = 'M'; out[5] = 'P'; out[6] = 'F'; out[7] = 0u;
    uint8_t *t = out + 8u; /* mpf_tiff_off = seg_start + 8 */
    t[0] = 'I'; t[1] = 'I'; t[2] = 42u; t[3] = 0u;
    uhdr_wr_le32(t + 4u, 8u); /* IFD0 at TIFF + 8 */
    uint8_t *ifd = t + 8u;
    uhdr_wr_le16(ifd + 0u, 3u); /* 3 tags */
    /* Tag 0xB000: MPFVersion "0100" */
    uhdr_wr_le16(ifd + 2u, 0xB000u); uhdr_wr_le16(ifd + 4u, 7u);
    uhdr_wr_le32(ifd + 6u, 4u);
    ifd[10] = '0'; ifd[11] = '1'; ifd[12] = '0'; ifd[13] = '0';
    /* Tag 0xB001: NumberOfImages */
    uhdr_wr_le16(ifd + 14u, 0xB001u); uhdr_wr_le16(ifd + 16u, 4u);
    uhdr_wr_le32(ifd + 18u, 1u);      uhdr_wr_le32(ifd + 22u, num_entries);
    /* Tag 0xB002: MPEntry array at TIFF + 50 */
    uhdr_wr_le16(ifd + 26u, 0xB002u); uhdr_wr_le16(ifd + 28u, 7u);
    uhdr_wr_le32(ifd + 30u, 16u * num_entries);
    uhdr_wr_le32(ifd + 34u, 50u);
    /* Next IFD offset = 0 */
    uhdr_wr_le32(ifd + 38u, 0u);
    uint32_t attrs[3] = { attr0, attr1, attr2 };
    for (uint32_t i = 0u; i < num_entries && i < 3u; ++i) {
        uhdr_wr_le32(t + 50u + 16u * i, attrs[i]);
    }
    /* Match native DC-S9: if E0 has Dependent Parent flag and E1 is Large Thumbnail, set dep1 = 2 */
    if (num_entries >= 3u && (attr0 & 0x80000000u) != 0u) {
        uhdr_wr_le16(t + 50u + 12u, 2u);
    }
    return 2u + seg_len;
}

void s9_jpeg_apply_mpf_patch_mem(uint8_t *first_chunk,
                                 size_t chunk_len,
                                 const s9_jpeg_mpf_patch_t *patch) {
    if (!first_chunk || !patch || !patch->valid) return;
    if ((size_t)patch->entry0_size_off + 4u <= chunk_len) {
        wr_tiff32(first_chunk + patch->entry0_size_off, patch->entry0_size_val, patch->little_endian);
    }
    if ((size_t)patch->entry1_size_off + 4u <= chunk_len) {
        wr_tiff32(first_chunk + patch->entry1_size_off, patch->entry1_size_val, patch->little_endian);
    }
    if ((size_t)patch->entry1_off_off + 4u <= chunk_len) {
        wr_tiff32(first_chunk + patch->entry1_off_off, patch->entry1_off_val, patch->little_endian);
    }
    if (patch->has_entry2) {
        if ((size_t)patch->entry2_size_off + 4u <= chunk_len) {
            wr_tiff32(first_chunk + patch->entry2_size_off, patch->entry2_size_val, patch->little_endian);
        }
        if ((size_t)patch->entry2_off_off + 4u <= chunk_len) {
            wr_tiff32(first_chunk + patch->entry2_off_off, patch->entry2_off_val, patch->little_endian);
        }
    }
    if (patch->has_xmp_gc && patch->xmp_body_cap > 0u &&
        (size_t)patch->xmp_body_off + (size_t)patch->xmp_body_cap <= chunk_len) {
        uhdr_format_primary_xmp((char *)(first_chunk + patch->xmp_body_off),
                                (size_t)patch->xmp_body_cap,
                                patch->xmp_about,
                                patch->xmp_primary_pad,
                                patch->xmp_gainmap_len);
    }
}

/* ---------------- Streaming Baseline JPEG Decoder ---------------- */

typedef struct jpeg_huff_dec {
    uint16_t fast_lut[256]; /* (len << 8) | sym for codes <= 8 bits; 0 if > 8 bits */
    int32_t  maxcode[18];
    int32_t  valoffset[18];
    uint8_t  huffval[256];
    bool     valid;
} jpeg_huff_dec_t;

typedef struct jpeg_huff_ac_dec {
    jpeg_huff_dec_t base;
    int16_t  fast_ac[1024]; /* 10-bit AC combined (signed_val<<8)|(r<<4)|tot_bits */
} jpeg_huff_ac_dec_t;

typedef struct jpeg_comp {
    uint8_t id;
    uint8_t h_samp;
    uint8_t v_samp;
    uint8_t qt_id;
    uint8_t dc_id;
    uint8_t ac_id;
    int32_t dc_pred;
} jpeg_comp_t;

#define JPEG_DEC_RBUF 4096U
#define JPEG_DEC_SCRATCH_RBUF_OFF 0xA0000u /* 640 KiB into 1 MiB DRAM scratch (3 x 64 KiB = 192 KiB) */
#define JPEG_DEC_SCRATCH_RBUF_SZ  0x10000u /* 64 KiB per decoder when DRAM scratch is available */

typedef struct jpeg_stream_dec {
    s9_io_t *io;
    int64_t  end_pos;       /* Optional sub-stream end offset (0 = unbounded) */
    uint8_t *rbuf;          /* Points to rbuf_inline or 64 KiB DRAM scratch read buffer */
    uint32_t rbuf_cap;
    uint8_t  rbuf_inline[JPEG_DEC_RBUF];
    uint32_t rpos;
    uint32_t rlen;
    uint64_t bitbuf;
    int      bitcnt;
    bool     hit_marker;
    uint8_t  pending_marker;
    bool     fast_chroma_dc; /* Fast Fuse: DC-only decode for non-anchor Cb/Cr blocks */

    uint32_t width;
    uint32_t height;
    uint8_t  max_h;
    uint8_t  max_v;
    uint32_t mcu_cols;
    uint32_t mcu_rows;
    uint16_t restart_interval;
    uint32_t mcus_until_restart;

    uint16_t qt_zz[4][64];
    jpeg_huff_dec_t    dc_huff[4];
    jpeg_huff_ac_dec_t ac_huff[4];
    jpeg_comp_t comps[3];
    int16_t  coef_buf[64];
} jpeg_stream_dec_t;

static void build_huff_dec(jpeg_huff_dec_t *h, int16_t *fast_ac,
                           const uint8_t bits[16], const uint8_t *vals, uint32_t nvals) {
    memset(h, 0, sizeof(*h));
    if (fast_ac) memset(fast_ac, 0, 1024u * sizeof(int16_t));
    memcpy(h->huffval, vals, nvals);
    uint32_t code = 0u;
    uint32_t p = 0u;
    for (int l = 1; l <= 16; ++l) {
        uint32_t cnt = bits[l - 1];
        if (cnt == 0u) {
            h->maxcode[l] = -1;
        } else {
            h->valoffset[l] = (int32_t)p - (int32_t)code;
            for (uint32_t i = 0u; i < cnt; ++i) {
                uint8_t sym = vals[p++];
                if (l <= 8) {
                    uint32_t pad = code << (8 - l);
                    uint32_t span = 1u << (8 - l);
                    uint16_t entry = (uint16_t)(((uint16_t)l << 8) | (uint16_t)sym);
                    for (uint32_t k = 0u; k < span; ++k) {
                        h->fast_lut[pad + k] = entry;
                    }
                }
                /* Populate 10-bit combined AC + signed-extend LUT (AC tables only) */
                if (fast_ac && l <= 10) {
                    int r = (sym >> 4) & 15;
                    int ssss = sym & 15;
                    if (ssss == 0 && (sym == 0x00u || sym == 0xF0u)) {
                        uint32_t pad10 = code << (10 - l);
                        uint32_t span10 = 1u << (10 - l);
                        int16_t ac_ent = (int16_t)((r << 4) | l);
                        for (uint32_t k = 0u; k < span10; ++k) {
                            fast_ac[pad10 + k] = ac_ent;
                        }
                    } else if (ssss >= 1 && ssss <= 7 && (l + ssss) <= 10) {
                        int tot = l + ssss;
                        uint32_t half = 1u << (ssss - 1);
                        for (uint32_t vb = 0u; vb < (1u << ssss); ++vb) {
                            int32_t sval = (vb < half) ? ((int32_t)vb + (-1 << ssss) + 1) : (int32_t)vb;
                            uint32_t pref = (code << ssss) | vb;
                            uint32_t pad10 = pref << (10 - tot);
                            uint32_t span10 = 1u << (10 - tot);
                            int16_t ac_ent = (int16_t)(((uint16_t)(uint8_t)(int8_t)sval << 8) |
                                                       ((uint16_t)r << 4) | (uint16_t)tot);
                            for (uint32_t k = 0u; k < span10; ++k) {
                                fast_ac[pad10 + k] = ac_ent;
                            }
                        }
                    }
                }
                code++;
            }
            h->maxcode[l] = (int32_t)(code - 1u);
        }
        code <<= 1;
    }
    h->valid = true;
}

static void jpeg_dec_set_rbuf(jpeg_stream_dec_t *d, uint8_t *buf, uint32_t cap) {
    if (!buf || cap < JPEG_DEC_RBUF) return;
    uint32_t rem = (d->rlen > d->rpos) ? (d->rlen - d->rpos) : 0u;
    if (rem > 0u) memcpy(buf, d->rbuf + d->rpos, rem);
    d->rbuf = buf;
    d->rbuf_cap = cap;
    d->rpos = 0u;
    d->rlen = rem;
}

static int dec_next_raw_byte(jpeg_stream_dec_t *d) {
    if (d->rpos >= d->rlen) {
        size_t req = d->rbuf_cap ? (size_t)d->rbuf_cap : (size_t)JPEG_DEC_RBUF;
        if (d->end_pos > 0 && d->io->tell) {
            int64_t cur = d->io->tell(d->io->ctx);
            if (cur >= d->end_pos) return -1;
            int64_t rem = d->end_pos - cur;
            if ((int64_t)req > rem) req = (size_t)rem;
        }
        size_t got = d->io->read(d->io->ctx, d->rbuf, req);
        if (got == 0u) return -1;
        d->rpos = 0u;
        d->rlen = (uint32_t)got;
    }
    return (int)d->rbuf[d->rpos++];
}

static void dec_fill_bits(jpeg_stream_dec_t *d, int min_bits) {
    /* 32-bit SWAR fast-path when next 4 bytes are in buffer and contain no 0xFF */
    while (d->bitcnt <= 32 && d->rpos + 4u <= d->rlen && !d->hit_marker) {
        const uint8_t *p = d->rbuf + d->rpos;
        uint32_t w32 = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                       ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
        if (((~w32 - 0x01010101u) & w32 & 0x80808080u) != 0u) break;
        d->bitbuf = (d->bitbuf << 32) | (uint64_t)w32;
        d->bitcnt += 32;
        d->rpos += 4u;
    }

    while (d->bitcnt < min_bits && !d->hit_marker) {
        int c = dec_next_raw_byte(d);
        if (c < 0) {
            d->hit_marker = true;
            break;
        }
        if (c == 0xFF) {
            int m = 0xFF;
            while (m == 0xFF) {
                m = dec_next_raw_byte(d);
                if (m < 0) {
                    d->hit_marker = true;
                    break;
                }
            }
            if (d->hit_marker) break;
            if (m == 0x00) {
                c = 0xFF;
            } else {
                d->hit_marker = true;
                d->pending_marker = (uint8_t)m;
                break;
            }
        }
        d->bitbuf = (d->bitbuf << 8) | (uint64_t)(uint8_t)c;
        d->bitcnt += 8;
    }
    if (d->hit_marker && d->bitcnt < min_bits) {
        int pad = min_bits - d->bitcnt;
        d->bitbuf <<= pad;
        d->bitcnt += pad;
    }
}

static int dec_huff_sym(jpeg_stream_dec_t *d, const jpeg_huff_dec_t *h) {
    if (d->bitcnt < 16) dec_fill_bits(d, 24);
    uint32_t peek8 = (uint32_t)((d->bitbuf >> (d->bitcnt - 8)) & 0xFFu);
    uint16_t fast = h->fast_lut[peek8];
    if (fast != 0u) {
        int len = (int)(fast >> 8);
        d->bitcnt -= len;
        return (int)(fast & 0xFFu);
    }
    int32_t code = (int32_t)peek8;
    d->bitcnt -= 8;
    for (int l = 9; l <= 16; ++l) {
        if (d->bitcnt < 1) dec_fill_bits(d, 8);
        d->bitcnt -= 1;
        code = (code << 1) | (int32_t)((d->bitbuf >> d->bitcnt) & 1u);
        if (code <= h->maxcode[l]) {
            return (int)h->huffval[(uint32_t)(code + h->valoffset[l]) & 0xFFu];
        }
    }
    return -1;
}

static int32_t dec_receive_extend(jpeg_stream_dec_t *d, int ssss) {
    if (ssss == 0) return 0;
    if (d->bitcnt < ssss) dec_fill_bits(d, 24);
    d->bitcnt -= ssss;
    int32_t v = (int32_t)((d->bitbuf >> d->bitcnt) & ((1u << ssss) - 1u));
    if (v < (1 << (ssss - 1))) {
        v += (-1 << ssss) + 1;
    }
    return v;
}

static void dec_handle_restart(jpeg_stream_dec_t *d) {
    d->bitcnt = 0;
    d->bitbuf = 0u;
    if (!d->hit_marker) {
        int c = 0;
        do { c = dec_next_raw_byte(d); } while (c >= 0 && c != 0xFF);
        while (c == 0xFF) c = dec_next_raw_byte(d);
    }
    d->hit_marker = false;
    d->pending_marker = 0u;
    d->comps[0].dc_pred = 0;
    d->comps[1].dc_pred = 0;
    d->comps[2].dc_pred = 0;
    d->mcus_until_restart = d->restart_interval;
}

static int dec_block_8x8(jpeg_stream_dec_t *d, jpeg_comp_t *c, uint8_t *out_rows, uint32_t stride) {
    const uint16_t *qt = d->qt_zz[c->qt_id & 3u];
    const jpeg_huff_dec_t    *hdc = &d->dc_huff[c->dc_id & 3u];
    const jpeg_huff_ac_dec_t *hac = &d->ac_huff[c->ac_id & 3u];

    uint64_t bitbuf = d->bitbuf;
    int      bitcnt = d->bitcnt;
    const uint8_t *rbuf = d->rbuf;
    size_t   rpos   = d->rpos;
    size_t   rlen   = d->rlen;

    #define SYNC_REFILL_24() do { \
        if (bitcnt < 16) { \
            if (rpos + 4u <= rlen && !d->hit_marker) { \
                uint32_t w32_; \
                memcpy(&w32_, rbuf + rpos, 4u); \
                w32_ = s9_bswap32(w32_); \
                if (((~w32_ - 0x01010101u) & w32_ & 0x80808080u) == 0u) { \
                    bitbuf = (bitbuf << 32) | (uint64_t)w32_; \
                    bitcnt += 32; \
                    rpos += 4u; \
                } else { \
                    d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt; \
                    dec_fill_bits(d, 24); \
                    rpos = d->rpos; rlen = d->rlen; bitbuf = d->bitbuf; bitcnt = d->bitcnt; \
                } \
            } else { \
                d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt; \
                dec_fill_bits(d, 24); \
                rpos = d->rpos; rlen = d->rlen; bitbuf = d->bitbuf; bitcnt = d->bitcnt; \
            } \
        } \
    } while (0)

    /* 1) Decode DC difference */
    SYNC_REFILL_24();
    int s;
    uint16_t fdc = hdc->fast_lut[(bitbuf >> (bitcnt - 8)) & 0xFFu];
    if (fdc != 0u) {
        bitcnt -= (int)(fdc >> 8);
        s = (int)(fdc & 0xFFu);
    } else {
        d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt;
        s = dec_huff_sym(d, hdc);
        rpos = d->rpos; rlen = d->rlen; bitbuf = d->bitbuf; bitcnt = d->bitcnt;
    }
    if (s < 0 || s > 15) { d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt; return S9_ERR_FORMAT; }
    if (s != 0) {
        SYNC_REFILL_24();
        bitcnt -= s;
        int32_t dv = (int32_t)((bitbuf >> bitcnt) & ((1u << s) - 1u));
        if (dv < (1 << (s - 1))) dv += (-1 << s) + 1;
        c->dc_pred += dv;
    }
    int16_t dc_deq = (int16_t)(c->dc_pred * (int32_t)qt[0]);

    /* 2) Fast-check immediate EOB before touching coef_buf or running IDCT! */
    SYNC_REFILL_24();
    int16_t ac0 = hac->fast_ac[(bitbuf >> (bitcnt - 10)) & 1023u];
    if (ac0 != 0 && (ac0 >> 8) == 0 && ((ac0 >> 4) & 15) == 0) {
        bitcnt -= (ac0 & 15);
        d->rpos   = rpos;
        d->bitbuf = bitbuf;
        d->bitcnt = bitcnt;
        uint8_t dc_px = clamp_u8(128 + (((int32_t)dc_deq + 4) >> 3));
        for (uint32_t r = 0u; r < 8u; ++r) {
#if S9_JPEG_NEON
            vst1_u8(out_rows + r * stride, vdup_n_u8(dc_px));
#else
            uint64_t pat = (uint64_t)dc_px * 0x0101010101010101ULL;
            memcpy(out_rows + r * stride, &pat, 8u);
#endif
        }
        return S9_OK;
    }

    int16_t *coef = d->coef_buf;
#if S9_JPEG_NEON
    {
        int16x8_t vz = vdupq_n_s16(0);
        vst1q_s16(coef +  0, vz); vst1q_s16(coef +  8, vz);
        vst1q_s16(coef + 16, vz); vst1q_s16(coef + 24, vz);
        vst1q_s16(coef + 32, vz); vst1q_s16(coef + 40, vz);
        vst1q_s16(coef + 48, vz); vst1q_s16(coef + 56, vz);
    }
    uint8_t zz_or = 0u;
#else
    memset(coef, 0, sizeof(d->coef_buf));
    uint8_t col_mask = 1u;
    uint8_t row_mask = 1u;
#endif
    coef[0] = dc_deq;

    /* 3) Register-cached 10-bit combined AC Huffman + value loop */
    for (int k = 1; k < 64; ++k) {
        SYNC_REFILL_24();
        int16_t ac_ent = hac->fast_ac[(bitbuf >> (bitcnt - 10)) & 1023u];
        if (ac_ent != 0) {
            bitcnt -= (ac_ent & 15);
            int32_t val = (int32_t)(ac_ent >> 8);
            int r = (ac_ent >> 4) & 15;
            if (val != 0) {
                k += r;
                if (k >= 64) { d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt; return S9_ERR_FORMAT; }
                uint8_t zz = k_zigzag[k];
#if S9_JPEG_NEON
                zz_or |= zz;
#else
                col_mask |= (uint8_t)(1u << (zz & 7u));
                row_mask |= (uint8_t)(1u << (zz >> 3));
#endif
                coef[zz] = (int16_t)(val * (int32_t)qt[k]);
                continue;
            }
            if (r == 15) {
                k += 15;
                continue;
            }
            break; /* EOB */
        }

        /* Fallback (>10 total bits) */
        d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt;
        int rs = dec_huff_sym(d, &hac->base);
        if (rs < 0) return S9_ERR_FORMAT;
        int r = rs >> 4;
        int ssss = rs & 15;
        if (ssss == 0) {
            rpos = d->rpos; rlen = d->rlen; bitbuf = d->bitbuf; bitcnt = d->bitcnt;
            if (r == 15) { k += 15; continue; }
            break;
        }
        k += r;
        if (k >= 64) return S9_ERR_FORMAT;
        int32_t ac = dec_receive_extend(d, ssss);
        rpos = d->rpos; rlen = d->rlen; bitbuf = d->bitbuf; bitcnt = d->bitcnt;
        uint8_t zz = k_zigzag[k];
#if S9_JPEG_NEON
        zz_or |= zz;
#else
        col_mask |= (uint8_t)(1u << (zz & 7u));
        row_mask |= (uint8_t)(1u << (zz >> 3));
#endif
        coef[zz] = (int16_t)(ac * (int32_t)qt[k]);
    }
    #undef SYNC_REFILL_24

    d->rpos   = rpos;
    d->bitbuf = bitbuf;
    d->bitcnt = bitcnt;
#if S9_JPEG_NEON
    jpeg_idct_8x8(coef, zz_or, out_rows, stride);
#else
    jpeg_idct_8x8(coef, col_mask, row_mask, out_rows, stride);
#endif
    return S9_OK;
}

/*
 * Fast Huffman-only 8x8 block skipper (updates c->dc_pred & advances bitstream
 * WITHOUT memset(coef) or 2D IDCT — ~15x faster than full decode for ROI seeking!).
 */
static int skip_block_8x8(jpeg_stream_dec_t *d, jpeg_comp_t *c) {
    const jpeg_huff_dec_t    *hdc = &d->dc_huff[c->dc_id & 3u];
    const jpeg_huff_ac_dec_t *hac = &d->ac_huff[c->ac_id & 3u];
    uint64_t bitbuf = d->bitbuf;
    int      bitcnt = d->bitcnt;
    const uint8_t *rbuf = d->rbuf;
    size_t   rpos   = d->rpos;
    size_t   rlen   = d->rlen;

    #define SKIP_REFILL_24() do { \
        if (bitcnt < 16) { \
            if (rpos + 4u <= rlen && !d->hit_marker) { \
                uint32_t w32_; \
                memcpy(&w32_, rbuf + rpos, 4u); \
                w32_ = s9_bswap32(w32_); \
                if (((~w32_ - 0x01010101u) & w32_ & 0x80808080u) == 0u) { \
                    bitbuf = (bitbuf << 32) | (uint64_t)w32_; \
                    bitcnt += 32; \
                    rpos += 4u; \
                } else { \
                    d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt; \
                    dec_fill_bits(d, 24); \
                    rpos = d->rpos; rlen = d->rlen; bitbuf = d->bitbuf; bitcnt = d->bitcnt; \
                } \
            } else { \
                d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt; \
                dec_fill_bits(d, 24); \
                rpos = d->rpos; rlen = d->rlen; bitbuf = d->bitbuf; bitcnt = d->bitcnt; \
            } \
        } \
    } while (0)

    SKIP_REFILL_24();
    int s;
    uint16_t fdc = hdc->fast_lut[(bitbuf >> (bitcnt - 8)) & 0xFFu];
    if (fdc != 0u) {
        bitcnt -= (int)(fdc >> 8);
        s = (int)(fdc & 0xFFu);
    } else {
        d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt;
        s = dec_huff_sym(d, hdc);
        rpos = d->rpos; rlen = d->rlen; bitbuf = d->bitbuf; bitcnt = d->bitcnt;
    }
    if (s < 0 || s > 15) { d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt; return S9_ERR_FORMAT; }
    if (s != 0) {
        SKIP_REFILL_24();
        bitcnt -= s;
        int32_t dv = (int32_t)((bitbuf >> bitcnt) & ((1u << s) - 1u));
        if (dv < (1 << (s - 1))) dv += (-1 << s) + 1;
        c->dc_pred += dv;
    }

    for (int k = 1; k < 64; ++k) {
        SKIP_REFILL_24();
        int16_t ac_ent = hac->fast_ac[(bitbuf >> (bitcnt - 10)) & 1023u];
        if (ac_ent != 0) {
            bitcnt -= (ac_ent & 15);
            int32_t val = (int32_t)(ac_ent >> 8);
            int r = (ac_ent >> 4) & 15;
            if (val != 0) {
                k += r;
                if (k >= 64) { d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt; return S9_ERR_FORMAT; }
                continue;
            }
            if (r == 15) { k += 15; continue; }
            break;
        }
        d->rpos = rpos; d->bitbuf = bitbuf; d->bitcnt = bitcnt;
        int rs = dec_huff_sym(d, &hac->base);
        if (rs < 0) return S9_ERR_FORMAT;
        int r = rs >> 4;
        int ssss = rs & 15;
        if (ssss == 0) {
            rpos = d->rpos; rlen = d->rlen; bitbuf = d->bitbuf; bitcnt = d->bitcnt;
            if (r == 15) { k += 15; continue; }
            break;
        }
        k += r;
        if (k >= 64) return S9_ERR_FORMAT;
        (void)dec_receive_extend(d, ssss);
        rpos = d->rpos; rlen = d->rlen; bitbuf = d->bitbuf; bitcnt = d->bitcnt;
    }
    #undef SKIP_REFILL_24

    d->rpos   = rpos;
    d->bitbuf = bitbuf;
    d->bitcnt = bitcnt;
    return S9_OK;
}

/* Fast DC-only 8x8 decode for non-anchor chroma in Fast Fuse (skips AC dequant + 2D IDCT). */
static int dec_block_dc_only(jpeg_stream_dec_t *d, jpeg_comp_t *c, uint8_t *out_rows, uint32_t stride) {
    int rc = skip_block_8x8(d, c);
    if (rc != S9_OK) return rc;
    int32_t dc_deq = c->dc_pred * (int32_t)d->qt_zz[c->qt_id & 3u][0];
    uint8_t dc_px = clamp_u8(128 + ((dc_deq + 4) >> 3));
    for (uint32_t r = 0u; r < 8u; ++r) {
#if S9_JPEG_NEON
        vst1_u8(out_rows + r * stride, vdup_n_u8(dc_px));
#else
        uint64_t pat = (uint64_t)dc_px * 0x0101010101010101ULL;
        memcpy(out_rows + r * stride, &pat, 8u);
#endif
    }
    return S9_OK;
}

static int jpeg_dec_open_at(jpeg_stream_dec_t *d, s9_io_t *io, int64_t start_off, int64_t max_bytes) {
    memset(d, 0, sizeof(*d));
    d->io = io;
    d->rbuf = d->rbuf_inline;
    d->rbuf_cap = JPEG_DEC_RBUF;
    d->end_pos = (max_bytes > 0) ? (start_off + max_bytes) : 0;
    if (io->seek(io->ctx, start_off, S9_SEEK_SET) != 0) return S9_ERR_IO;

    int b0 = dec_next_raw_byte(d), b1 = dec_next_raw_byte(d);
    if (b0 != 0xFF || b1 != 0xD8) return S9_ERR_FORMAT;

    /* Install ISO default Huffman tables in case a stream omits DHT */
    build_huff_dec(&d->dc_huff[0], NULL, k_bits_dc_lum, k_val_dc_lum, sizeof(k_val_dc_lum));
    build_huff_dec(&d->dc_huff[1], NULL, k_bits_dc_chr, k_val_dc_chr, sizeof(k_val_dc_chr));
    build_huff_dec(&d->ac_huff[0].base, d->ac_huff[0].fast_ac, k_bits_ac_lum, k_val_ac_lum, sizeof(k_val_ac_lum));
    build_huff_dec(&d->ac_huff[1].base, d->ac_huff[1].fast_ac, k_bits_ac_chr, k_val_ac_chr, sizeof(k_val_ac_chr));

    bool got_sof = false;
    for (;;) {
        int c = 0;
        do {
            c = dec_next_raw_byte(d);
            if (c < 0) return S9_ERR_FORMAT;
        } while (c != 0xFF);
        do {
            c = dec_next_raw_byte(d);
            if (c < 0) return S9_ERR_FORMAT;
        } while (c == 0xFF);

        if (c == 0xD8 || c == 0x00) continue;
        if (c == 0xD9) return S9_ERR_FORMAT;

        int lh = dec_next_raw_byte(d), ll = dec_next_raw_byte(d);
        if (lh < 0 || ll < 0) return S9_ERR_FORMAT;
        uint32_t rem = (uint32_t)(((lh << 8) | ll) - 2);

        if (c == 0xDB) { /* DQT */
            while (rem >= 65u) {
                int pq_tq = dec_next_raw_byte(d);
                rem -= 1u;
                if (pq_tq < 0) return S9_ERR_FORMAT;
                int pq = (pq_tq >> 4) & 15;
                int tq = pq_tq & 3;
                for (int k = 0; k < 64; ++k) {
                    int qv = dec_next_raw_byte(d);
                    rem -= 1u;
                    if (pq != 0) {
                        int qv2 = dec_next_raw_byte(d);
                        rem -= 1u;
                        qv = (qv << 8) | qv2;
                    }
                    d->qt_zz[tq][k] = (uint16_t)qv;
                }
            }
        } else if (c == 0xC4) { /* DHT */
            while (rem >= 17u) {
                int tc_th = dec_next_raw_byte(d);
                rem -= 1u;
                if (tc_th < 0) return S9_ERR_FORMAT;
                uint8_t bits[16];
                uint32_t sum = 0u;
                for (int i = 0; i < 16; ++i) {
                    bits[i] = (uint8_t)dec_next_raw_byte(d);
                    sum += bits[i];
                }
                rem -= 16u;
                if (sum > 256u || sum > rem) return S9_ERR_FORMAT;
                uint8_t vals[256];
                for (uint32_t i = 0u; i < sum; ++i) {
                    vals[i] = (uint8_t)dec_next_raw_byte(d);
                }
                rem -= sum;
                if ((tc_th >> 4) != 0) {
                    jpeg_huff_ac_dec_t *dst = &d->ac_huff[tc_th & 3];
                    build_huff_dec(&dst->base, dst->fast_ac, bits, vals, sum);
                } else {
                    build_huff_dec(&d->dc_huff[tc_th & 3], NULL, bits, vals, sum);
                }
            }
        } else if (c == 0xDD) { /* DRI */
            if (rem >= 2u) {
                int rh = dec_next_raw_byte(d), rl = dec_next_raw_byte(d);
                d->restart_interval = (uint16_t)((rh << 8) | rl);
                rem -= 2u;
            }
        } else if (c == 0xC0) { /* SOF0 */
            if (rem < 15u) return S9_ERR_FORMAT;
            int prec = dec_next_raw_byte(d);
            int hh = dec_next_raw_byte(d), hl = dec_next_raw_byte(d);
            int wh = dec_next_raw_byte(d), wl = dec_next_raw_byte(d);
            int nf = dec_next_raw_byte(d);
            rem -= 6u;
            d->height = (uint32_t)((hh << 8) | hl);
            d->width  = (uint32_t)((wh << 8) | wl);
            if (prec != 8 || nf != 3 || d->width == 0u || d->height == 0u) {
                return S9_ERR_UNSUPPORTED_FORMAT;
            }
            d->max_h = 1u; d->max_v = 1u;
            for (int i = 0; i < 3; ++i) {
                d->comps[i].id = (uint8_t)dec_next_raw_byte(d);
                int hv = dec_next_raw_byte(d);
                d->comps[i].h_samp = (uint8_t)(hv >> 4);
                d->comps[i].v_samp = (uint8_t)(hv & 15);
                d->comps[i].qt_id  = (uint8_t)dec_next_raw_byte(d);
                if (d->comps[i].h_samp > d->max_h) d->max_h = d->comps[i].h_samp;
                if (d->comps[i].v_samp > d->max_v) d->max_v = d->comps[i].v_samp;
                rem -= 3u;
            }
            /* Support 4:2:2 (2x1), 4:2:0 (2x2), and 4:4:4 (1x1) */
            if (!((d->max_h == 2u && (d->max_v == 1u || d->max_v == 2u)) ||
                  (d->max_h == 1u && d->max_v == 1u)) ||
                d->comps[1].h_samp != 1u || d->comps[1].v_samp != 1u ||
                d->comps[2].h_samp != 1u || d->comps[2].v_samp != 1u) {
                return S9_ERR_UNSUPPORTED_FORMAT;
            }
            uint32_t mw = (uint32_t)d->max_h * 8u;
            uint32_t mh = (uint32_t)d->max_v * 8u;
            d->mcu_cols = (d->width  + mw - 1u) / mw;
            d->mcu_rows = (d->height + mh - 1u) / mh;
            got_sof = true;
        } else if (c == 0xDA) { /* SOS */
            if (!got_sof || rem < 10u) return S9_ERR_FORMAT;
            int ns = dec_next_raw_byte(d);
            rem -= 1u;
            if (ns != 3) return S9_ERR_UNSUPPORTED_FORMAT;
            for (int i = 0; i < 3; ++i) {
                int cid = dec_next_raw_byte(d);
                int td_ta = dec_next_raw_byte(d);
                rem -= 2u;
                for (int k = 0; k < 3; ++k) {
                    if (d->comps[k].id == (uint8_t)cid) {
                        d->comps[k].dc_id = (uint8_t)((td_ta >> 4) & 3);
                        d->comps[k].ac_id = (uint8_t)(td_ta & 3);
                    }
                }
            }
            while (rem > 0u) { (void)dec_next_raw_byte(d); rem -= 1u; }
            d->mcus_until_restart = d->restart_interval;
            return S9_OK;
        }

        while (rem > 0u) {
            if (dec_next_raw_byte(d) < 0) return S9_ERR_FORMAT;
            rem -= 1u;
        }
    }
}

/*
 * Decode 8 pixel rows into a packed 4:2:2 planar strip:
 *   Y  : [8 * pitch_w]
 *   Cb : [8 * (pitch_w / 2)]
 *   Cr : [8 * (pitch_w / 2)]
 * Total bytes per 8-row strip = 16 * pitch_w (pitch_w rounded up to multiple of 16).
 * For 4:2:0 inputs (max_v == 2), decodes a 16-row MCU row and caches bottom 8 rows!
 */
typedef struct yuv422_strip8 {
    uint8_t *base;
    uint32_t pitch_w; /* multiple of 16 */
} yuv422_strip8_t;

static inline uint8_t *strip_y(const yuv422_strip8_t *s, uint32_t r) {
    return s->base + r * s->pitch_w;
}
static inline uint8_t *strip_cb(const yuv422_strip8_t *s, uint32_t r) {
    return s->base + 8u * s->pitch_w + r * (s->pitch_w >> 1);
}
static inline uint8_t *strip_cr(const yuv422_strip8_t *s, uint32_t r) {
    return s->base + 12u * s->pitch_w + r * (s->pitch_w >> 1);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static int jpeg_dec_read_strip8(jpeg_stream_dec_t *d, const yuv422_strip8_t *dst, const uint8_t *skip) {
    uint8_t blk_cb[64], blk_cr[64], blk_y[64];
    uint32_t step_x = (d->max_h == 2u) ? 16u : 8u;

    for (uint32_t mc = 0u; mc < d->mcu_cols; ++mc) {
        if (d->restart_interval > 0u) {
            if (d->mcus_until_restart == 0u) {
                dec_handle_restart(d);
            }
            d->mcus_until_restart -= 1u;
        }

        uint32_t x0 = mc * step_x;
        if (d->max_h == 2u && d->max_v == 1u) {
            if (skip && (skip[mc >> 3] & (1u << (mc & 7u)))) {
                if (skip_block_8x8(d, &d->comps[0]) != S9_OK ||
                    skip_block_8x8(d, &d->comps[0]) != S9_OK ||
                    skip_block_8x8(d, &d->comps[1]) != S9_OK ||
                    skip_block_8x8(d, &d->comps[2]) != S9_OK) return S9_ERR_FORMAT;
                continue;
            }
            /* Native Panasonic S9 4:2:2: Y0, Y1, Cb, Cr -> zero-copy into strip! */
            if (dec_block_8x8(d, &d->comps[0], strip_y(dst, 0u) + x0,       dst->pitch_w) != S9_OK) return S9_ERR_FORMAT;
            if (dec_block_8x8(d, &d->comps[0], strip_y(dst, 0u) + x0 + 8u,  dst->pitch_w) != S9_OK) return S9_ERR_FORMAT;
            if (d->fast_chroma_dc) {
                if (dec_block_dc_only(d, &d->comps[1], strip_cb(dst, 0u) + (x0 >> 1), dst->pitch_w >> 1) != S9_OK) return S9_ERR_FORMAT;
                if (dec_block_dc_only(d, &d->comps[2], strip_cr(dst, 0u) + (x0 >> 1), dst->pitch_w >> 1) != S9_OK) return S9_ERR_FORMAT;
            } else {
                if (dec_block_8x8(d, &d->comps[1], strip_cb(dst, 0u) + (x0 >> 1), dst->pitch_w >> 1) != S9_OK) return S9_ERR_FORMAT;
                if (dec_block_8x8(d, &d->comps[2], strip_cr(dst, 0u) + (x0 >> 1), dst->pitch_w >> 1) != S9_OK) return S9_ERR_FORMAT;
            }
        } else if (d->max_h == 1u && d->max_v == 1u) {
            /* 4:4:4 -> horizontally average chroma pairs into 4:2:2 */
            if (dec_block_8x8(d, &d->comps[0], blk_y, 8u) != S9_OK) return S9_ERR_FORMAT;
            if (dec_block_8x8(d, &d->comps[1], blk_cb, 8u) != S9_OK) return S9_ERR_FORMAT;
            if (dec_block_8x8(d, &d->comps[2], blk_cr, 8u) != S9_OK) return S9_ERR_FORMAT;
            for (uint32_t r = 0u; r < 8u; ++r) {
                memcpy(strip_y(dst, r) + x0, blk_y + r * 8u, 8u);
                uint8_t *dcb = strip_cb(dst, r) + (x0 >> 1);
                uint8_t *dcr = strip_cr(dst, r) + (x0 >> 1);
                for (uint32_t k = 0u; k < 4u; ++k) {
                    dcb[k] = (uint8_t)((blk_cb[r * 8u + 2u * k] + blk_cb[r * 8u + 2u * k + 1u] + 1u) >> 1);
                    dcr[k] = (uint8_t)((blk_cr[r * 8u + 2u * k] + blk_cr[r * 8u + 2u * k + 1u] + 1u) >> 1);
                }
            }
        } else {
            return S9_ERR_UNSUPPORTED_FORMAT;
        }
    }
    return S9_OK;
}

/* ---------------- Streaming Baseline 4:2:2 JPEG Encoder ---------------- */

typedef struct jpeg_huff_enc {
    uint16_t code[256];
    uint8_t  size[256];
} jpeg_huff_enc_t;

#define JPEG_ENC_WBUF 16384U

typedef struct jpeg_stream_enc {
    s9_io_t *io;
    uint8_t  wbuf[JPEG_ENC_WBUF];
    uint32_t wused;
    uint64_t bitbuf;
    int      bitcnt;
    bool     failed;

    uint16_t qt_zz[2][64];
    uint16_t qt_half[2][64];
    uint32_t qt_inv32[2][64];
    jpeg_huff_enc_t dc_enc[2];
    jpeg_huff_enc_t ac_enc[2];
    int32_t  dc_pred[3];
    uint8_t  mcu_y[8 * 16];
    uint8_t  mcu_cb[8 * 8];
    uint8_t  mcu_cr[8 * 8];
    int32_t  nat_buf[64];
    int16_t  quant_buf[64];
} jpeg_stream_enc_t;

static void build_huff_enc(jpeg_huff_enc_t *e, const uint8_t bits[16], const uint8_t *vals, uint32_t nvals) {
    memset(e, 0, sizeof(*e));
    uint32_t code = 0u, p = 0u;
    for (int l = 1; l <= 16; ++l) {
        for (uint32_t i = 0u; i < bits[l - 1] && p < nvals; ++i) {
            uint8_t sym = vals[p++];
            e->code[sym] = (uint16_t)code;
            e->size[sym] = (uint8_t)l;
            code++;
        }
        code <<= 1;
    }
}

static void enc_flush_wbuf(jpeg_stream_enc_t *e) {
    if (e->failed || e->wused == 0u) return;
    if (e->io->write(e->io->ctx, e->wbuf, e->wused) != e->wused) {
        e->failed = true;
    }
    e->wused = 0u;
}

static inline void enc_put_byte(jpeg_stream_enc_t *e, uint8_t b) {
    if (e->wused == JPEG_ENC_WBUF) enc_flush_wbuf(e);
    e->wbuf[e->wused++] = b;
}

static void enc_put_raw(jpeg_stream_enc_t *e, const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    for (size_t i = 0u; i < len; ++i) enc_put_byte(e, p[i]);
}

static inline int bit_mag_len(uint32_t v) {
    if (v == 0u) return 0;
#if defined(__GNUC__) || defined(__clang__)
    return 32 - __builtin_clz(v);
#elif defined(_MSC_VER)
    unsigned long idx = 0;
    _BitScanReverse(&idx, v);
    return (int)idx + 1;
#else
    int n = 0;
    while (v != 0u) { v >>= 1; n++; }
    return n;
#endif
}

#if defined(__GNUC__) || defined(__clang__)
#define S9_JPEG_NOINLINE __attribute__((noinline))
#else
#define S9_JPEG_NOINLINE
#endif

#if S9_JPEG_NEON && defined(__aarch64__)
static inline int32x4_t quantize_four(const int32_t *src, const uint16_t *half, const uint32_t *inv) {
    int32x4_t v = vld1q_s32(src);
    uint32x4_t mag = vaddw_u16(vreinterpretq_u32_s32(vabsq_s32(v)), vld1_u16(half));
    uint32x4_t recip = vld1q_u32(inv);
    uint64x2_t lo = vmull_u32(vget_low_u32(mag), vget_low_u32(recip));
    uint64x2_t hi = vmull_high_u32(mag, recip);
    int32x4_t q = vreinterpretq_s32_u32(vuzp2q_u32(vreinterpretq_u32_u64(lo), vreinterpretq_u32_u64(hi)));
    return vbslq_s32(vcltzq_s32(v), vnegq_s32(q), q);
}
#endif

static S9_JPEG_NOINLINE void enc_block_8x8(jpeg_stream_enc_t *e, const uint8_t *rows, uint32_t stride,
                          int comp_idx, int tbl_idx) {
    int32_t *nat = e->nat_buf;
    int16_t *quant = e->quant_buf;
    jpeg_fdct_8x8(rows, stride, nat);
    const uint16_t *qhalf = e->qt_half[tbl_idx];
    const uint32_t *qinv  = e->qt_inv32[tbl_idx];
    const jpeg_huff_enc_t *dh = &e->dc_enc[tbl_idx];
    const jpeg_huff_enc_t *ah = &e->ac_enc[tbl_idx];

    /* Keep coefficients contiguous; only the entropy coder needs zigzag order. */
#if S9_JPEG_NEON && defined(__aarch64__)
    uint8x16x4_t flags;
    for (int k = 0; k < 64; k += 16) {
        int16x8_t a = vcombine_s16(vmovn_s32(quantize_four(nat+k, qhalf+k, qinv+k)),
                                   vmovn_s32(quantize_four(nat+k+4, qhalf+k+4, qinv+k+4)));
        int16x8_t b = vcombine_s16(vmovn_s32(quantize_four(nat+k+8, qhalf+k+8, qinv+k+8)),
                                   vmovn_s32(quantize_four(nat+k+12, qhalf+k+12, qinv+k+12)));
        vst1q_s16(quant + k, a);
        vst1q_s16(quant + k + 8, b);
        flags.val[k / 16] = vcombine_u8(vmovn_u16(vtstq_s16(a, a)), vmovn_u16(vtstq_s16(b, b)));
    }
    /* One bit per nonzero coefficient, so long zero runs cost no scalar scans. */
    const uint8x8_t bits = {1, 2, 4, 8, 16, 32, 64, 128};
    uint64_t nz = 0;
    for (int k = 0; k < 64; k += 16) {
        uint8x16_t z = vqtbl4q_u8(flags, vld1q_u8(k_zigzag + k));
        nz |= (uint64_t)vaddv_u8(vand_u8(vget_low_u8(z), bits)) << k;
        nz |= (uint64_t)vaddv_u8(vand_u8(vget_high_u8(z), bits)) << (k + 8);
    }
#else
    uint64_t nz = 0;
    for (int k = 0; k < 64; ++k) {
        int i = k_zigzag[k];
        int32_t v = nat[i];
        uint32_t mag = (uint32_t)((v < 0) ? -v : v);
        uint32_t qv = (uint32_t)(((uint64_t)(mag + qhalf[i]) * (uint64_t)qinv[i]) >> 32);
        int16_t sv = (v < 0) ? (int16_t)(-(int32_t)qv) : (int16_t)qv;
        quant[i] = sv;
        if (sv != 0) nz |= UINT64_C(1) << k;
    }
#endif

    /*
     * Register-cached bit writer: keeps bitcnt in [0..31] across symbols so the
     * 32-bit zero-0xFF SWAR flush fires on >98% of emitted bytes instead of byte-by-byte!
     * Max symbol is 16 (Huffman) + 11 (AC value) = 27 bits -> 31 + 27 = 58 < 64 (zero overflow).
     */
    uint64_t bitbuf = e->bitbuf;
    int      bitcnt = e->bitcnt;
    uint8_t *wbuf   = e->wbuf;
    size_t   wused  = e->wused;

    #define ENC_PUT_FAST(BITS, NBITS) do { \
        int nb_ = (NBITS); \
        bitbuf = (bitbuf << nb_) | (uint64_t)(uint32_t)(BITS); \
        bitcnt += nb_; \
        if (bitcnt >= 32) { \
            bitcnt -= 32; \
            uint32_t w32_ = (uint32_t)(bitbuf >> bitcnt); \
            if (wused + 4u <= JPEG_ENC_WBUF && \
                (((~w32_ - 0x01010101u) & w32_ & 0x80808080u) == 0u)) { \
                uint32_t be_ = s9_bswap32(w32_); \
                memcpy(wbuf + wused, &be_, 4u); \
                wused += 4u; \
            } else { \
                e->wused = wused; \
                for (int sh_ = 24; sh_ >= 0; sh_ -= 8) { \
                    uint8_t b_ = (uint8_t)((w32_ >> sh_) & 0xFFu); \
                    enc_put_byte(e, b_); \
                    if (b_ == 0xFFu) enc_put_byte(e, 0x00u); \
                } \
                wused = e->wused; \
            } \
        } \
    } while (0)

    int32_t diff = (int32_t)quant[0] - e->dc_pred[comp_idx];
    e->dc_pred[comp_idx] = quant[0];
    if (diff == 0) {
        ENC_PUT_FAST(dh->code[0], dh->size[0]);
    } else {
        uint32_t mag = (uint32_t)((diff < 0) ? -diff : diff);
        int ssss = bit_mag_len(mag);
        uint32_t vbits = ((diff < 0) ? (uint32_t)(diff - 1) : (uint32_t)diff) & ((1u << ssss) - 1u);
        ENC_PUT_FAST(((uint32_t)dh->code[ssss] << ssss) | vbits, (int)dh->size[ssss] + ssss);
    }

    int last_nz = 0;
    for (nz &= ~UINT64_C(1); nz; nz &= nz - 1) {
#if defined(__GNUC__) || defined(__clang__)
        int k = __builtin_ctzll(nz);
#else
        int k = last_nz + 1;
        while (!(nz & (UINT64_C(1) << k))) ++k;
#endif
        int run = k - last_nz - 1;
        last_nz = k;
        int32_t ac = quant[k_zigzag[k]];
        while (run >= 16) {
            ENC_PUT_FAST(ah->code[0xF0], ah->size[0xF0]);
            run -= 16;
        }
        uint32_t amag = (uint32_t)((ac < 0) ? -ac : ac);
        int asz = bit_mag_len(amag);
        uint8_t rs = (uint8_t)((run << 4) | asz);
        uint32_t abits = ((ac < 0) ? (uint32_t)(ac - 1) : (uint32_t)ac) & ((1u << asz) - 1u);
        ENC_PUT_FAST(((uint32_t)ah->code[rs] << asz) | abits, (int)ah->size[rs] + asz);
    }
    if (last_nz < 63) {
        ENC_PUT_FAST(ah->code[0x00], ah->size[0x00]);
    }
    #undef ENC_PUT_FAST

    e->bitbuf = bitbuf;
    e->bitcnt = bitcnt;
    e->wused  = wused;
}

static void jpeg_enc_init_tables(jpeg_stream_enc_t *e, uint8_t quality) {
    uint32_t q = (quality < 1u) ? 1u : ((quality > 100u) ? 100u : quality);
    uint32_t scale = (q < 50u) ? (5000u / q) : (200u - q * 2u);

    for (int k = 0; k < 64; ++k) {
        uint32_t lq = ((uint32_t)k_std_lum_quant_nat[k_zigzag[k]] * scale + 50u) / 100u;
        uint32_t cq = ((uint32_t)k_std_chr_quant_nat[k_zigzag[k]] * scale + 50u) / 100u;
        if (lq < 1u) lq = 1u; else if (lq > 255u) lq = 255u;
        if (cq < 1u) cq = 1u; else if (cq > 255u) cq = 255u;
        e->qt_zz[0][k] = (uint16_t)lq;
        e->qt_zz[1][k] = (uint16_t)cq;
        int i = k_zigzag[k];
        e->qt_half[0][i] = (uint16_t)(lq >> 1);
        e->qt_half[1][i] = (uint16_t)(cq >> 1);
        e->qt_inv32[0][i] = (lq == 1u) ? 0xFFFFFFFFu : (uint32_t)(((1ull << 32) + (uint64_t)lq - 1ull) / (uint64_t)lq);
        e->qt_inv32[1][i] = (cq == 1u) ? 0xFFFFFFFFu : (uint32_t)(((1ull << 32) + (uint64_t)cq - 1ull) / (uint64_t)cq);
    }

    build_huff_enc(&e->dc_enc[0], k_bits_dc_lum, k_val_dc_lum, sizeof(k_val_dc_lum));
    build_huff_enc(&e->dc_enc[1], k_bits_dc_chr, k_val_dc_chr, sizeof(k_val_dc_chr));
    build_huff_enc(&e->ac_enc[0], k_bits_ac_lum, k_val_ac_lum, sizeof(k_val_ac_lum));
    build_huff_enc(&e->ac_enc[1], k_bits_ac_chr, k_val_ac_chr, sizeof(k_val_ac_chr));
}

static void jpeg_enc_write_frame_headers(jpeg_stream_enc_t *e, uint32_t width, uint32_t height) {
    /* DQT (both 8-bit tables in one 134-byte marker, matching Panasonic S9 layout) */
    uint8_t dqt_hdr[4] = {0xFFu, 0xDBu, 0x00u, 132u};
    enc_put_raw(e, dqt_hdr, 4u);
    enc_put_byte(e, 0x00u);
    for (int k = 0; k < 64; ++k) enc_put_byte(e, (uint8_t)e->qt_zz[0][k]);
    enc_put_byte(e, 0x01u);
    for (int k = 0; k < 64; ++k) enc_put_byte(e, (uint8_t)e->qt_zz[1][k]);

    /* SOF0 (Baseline 8-bit YCbCr 4:2:2: Y=2x1, Cb=1x1, Cr=1x1) */
    uint8_t sof[19] = {
        0xFFu, 0xC0u, 0x00u, 17u, 8u,
        (uint8_t)(height >> 8), (uint8_t)(height & 0xFFu),
        (uint8_t)(width  >> 8), (uint8_t)(width  & 0xFFu),
        3u,
        1u, 0x21u, 0u,
        2u, 0x11u, 1u,
        3u, 0x11u, 1u
    };
    enc_put_raw(e, sof, sizeof(sof));

    /* DHT (4 standard tables in one 420-byte marker, matching Panasonic S9 layout) */
    uint8_t dht_hdr[4] = {0xFFu, 0xC4u, 0x01u, 0xA2u};
    enc_put_raw(e, dht_hdr, 4u);
    enc_put_byte(e, 0x00u); enc_put_raw(e, k_bits_dc_lum, 16u); enc_put_raw(e, k_val_dc_lum, 12u);
    enc_put_byte(e, 0x10u); enc_put_raw(e, k_bits_ac_lum, 16u); enc_put_raw(e, k_val_ac_lum, 162u);
    enc_put_byte(e, 0x01u); enc_put_raw(e, k_bits_dc_chr, 16u); enc_put_raw(e, k_val_dc_chr, 12u);
    enc_put_byte(e, 0x11u); enc_put_raw(e, k_bits_ac_chr, 16u); enc_put_raw(e, k_val_ac_chr, 162u);

    /* SOS */
    uint8_t sos[14] = {
        0xFFu, 0xDAu, 0x00u, 12u, 3u,
        1u, 0x00u, 2u, 0x11u, 3u, 0x11u,
        0u, 63u, 0u
    };
    enc_put_raw(e, sos, sizeof(sos));
}

static void jpeg_enc_finish(jpeg_stream_enc_t *e) {
    while (e->bitcnt >= 8) {
        e->bitcnt -= 8;
        uint8_t b = (uint8_t)((e->bitbuf >> e->bitcnt) & 0xFFu);
        enc_put_byte(e, b);
        if (b == 0xFFu) enc_put_byte(e, 0x00u);
    }
    if (e->bitcnt > 0) {
        int pad = 8 - e->bitcnt;
        uint8_t b = (uint8_t)(((e->bitbuf << pad) | ((1u << pad) - 1u)) & 0xFFu);
        e->bitcnt = 0;
        enc_put_byte(e, b);
        if (b == 0xFFu) enc_put_byte(e, 0x00u);
    }
    enc_put_byte(e, 0xFFu);
    enc_put_byte(e, 0xD9u);
    enc_flush_wbuf(e);
}

/* ---------------- YCbCr <-> RGB & Mertens Exposure Fusion ---------------- */

static inline void ycbcr_to_rgb(uint8_t y, uint8_t cb, uint8_t cr,
                                uint8_t *r, uint8_t *g, uint8_t *b) {
    int32_t yy = (int32_t)y;
    int32_t cbb = (int32_t)cb - 128;
    int32_t crr = (int32_t)cr - 128;
    *r = clamp_u8(yy + ((91881 * crr + 32768) >> 16));
    *g = clamp_u8(yy - ((22554 * cbb + 46802 * crr + 32768) >> 16));
    *b = clamp_u8(yy + ((116130 * cbb + 32768) >> 16));
}

static inline void rgb_to_ycbcr(int32_t r, int32_t g, int32_t b,
                                uint8_t *y, uint8_t *cb, uint8_t *cr) {
    int32_t rc = (r < 0) ? 0 : ((r > 255) ? 255 : r);
    int32_t gc = (g < 0) ? 0 : ((g > 255) ? 255 : g);
    int32_t bc = (b < 0) ? 0 : ((b > 255) ? 255 : b);
    *y  = clamp_u8((19595 * rc + 38470 * gc +  7471 * bc + 32768) >> 16);
    *cb = clamp_u8(128 + ((-11056 * rc - 21712 * gc + 32768 * bc + 32768) >> 16));
    *cr = clamp_u8(128 + (( 32768 * rc - 27440 * gc -  5328 * bc + 32768) >> 16));
}

typedef struct mertens_luts {
    uint16_t exp_lut[256];
    uint32_t recip_q16[1024]; /* recip_q16[s] = (65536 + s/2) / s for division-free normalization */
    int16_t  cr_to_r[256];
    int16_t  cb_to_g[256];
    int16_t  cr_to_g[256];
    int16_t  cb_to_b[256];
    uint8_t  clamp_tbl[768];  /* clamp_tbl[256 + v] == clamp_u8(v) for v in [-256 .. +511] */
    uint8_t  exp_q8_64[64];   /* 64-entry Q8 Gaussian LUT for NEON vqtbl4_u8(x >> 2) */
} mertens_luts_t;

static void build_mertens_luts(mertens_luts_t *L) {
    for (int i = 0; i < 256; ++i) {
        double d = ((double)i / 255.0) - 0.52;
        double t = d * d * 10.3305785;
        double e = 1.0 / (1.0 + t + 0.5 * t * t + (1.0 / 6.0) * t * t * t + (1.0 / 24.0) * t * t * t * t);
        int32_t q = (int32_t)(e * 1024.0 + 0.5);
        if (q < 2) q = 2;
        if (q > 1024) q = 1024;
        L->exp_lut[i] = (uint16_t)q;

        int32_t c = i - 128;
        L->cr_to_r[i] = (int16_t)((91881 * c + 32768) >> 16);
        L->cb_to_g[i] = (int16_t)(-((22554 * c + 16384) >> 16));
        L->cr_to_g[i] = (int16_t)(-((46802 * c + 16384) >> 16));
        L->cb_to_b[i] = (int16_t)((116130 * c + 32768) >> 16);
    }
    for (int j = 0; j < 64; ++j) {
        uint32_t q8 = ((uint32_t)L->exp_lut[j * 4 + 2] + 2u) >> 2;
        if (q8 < 1u) q8 = 1u;
        if (q8 > 255u) q8 = 255u;
        L->exp_q8_64[j] = (uint8_t)q8;
    }
    L->recip_q16[0] = 65536u;
    for (uint32_t s = 1u; s < 1024u; ++s) {
        L->recip_q16[s] = (65536u + (s >> 1)) / s;
    }
    for (int idx = 0; idx < 768; ++idx) {
        int v = idx - 256;
        L->clamp_tbl[idx] = (v < 0) ? 0u : ((v > 255) ? 255u : (uint8_t)v);
    }
}

static inline uint32_t mertens_pixel_weight_q12(uint8_t r, uint8_t g, uint8_t b,
                                                int32_t lap_abs,
                                                bool is_anchor,
                                                const uint16_t exp_lut[256]) {
    /* 1) Well-exposedness E = E(r) * E(g) * E(b) in [1 .. 1024] */
    uint32_t er = exp_lut[r], eg = exp_lut[g], eb = exp_lut[b];
    uint32_t e_rgb = (((er * eg) >> 10) * eb) >> 10; /* 0..1024 */
    if (e_rgb < 1u) e_rgb = 1u;

    /* 2) Saturation S = max(R,G,B) - min(R,G,B) in [0..255] + floor 24 */
    uint8_t mx = r, mn = r;
    if (g > mx) mx = g; else if (g < mn) mn = g;
    if (b > mx) mx = b; else if (b < mn) mn = b;
    uint32_t sat = (uint32_t)(mx - mn) + 28u; /* 28..283 */

    /* 3) Contrast C = |Laplacian| + floor 20 */
    uint32_t con = (uint32_t)((lap_abs > 255) ? 255 : lap_abs) + 24u; /* 24..279 */

    /* Product scaled into Q12 (~1 .. 65535), with 1.22x anchor loyalty on 0 EV */
    uint32_t cs = (con * sat) >> 4; /* ~42 .. 4934 */
    uint32_t w = (cs * e_rgb) >> 7;
    if (is_anchor) {
        w = (w * 312u) >> 8; /* ~1.22x midtone loyalty to 0 EV LUT anchor */
    }
    return (w < 1u) ? 1u : w;
}

/* ---------------- 5-Level Pyramid Mertens on Small Thumbnail + Coarse Map ---------------- */

#define MERTENS_PYR_LEVELS 5
#define COARSE_MAX_W       80U
#define COARSE_MAX_H       60U

typedef struct coarse_mertens_field {
    uint32_t w;
    uint32_t h;
    uint8_t  weights[3][COARSE_MAX_W * COARSE_MAX_H]; /* Normalized [0..255], sum ~= 255 */
    uint8_t  exp_luma[2][64]; /* Empirical response LUT: (Y0 >> 2) -> expected Y_{k+1} */
    bool     exp_luma_valid;
    bool     valid;
    bool     motion; /* Plane 0 holds motion; its exposure weight is 255 - w1 - w2. */
} coarse_mertens_field_t;

static void pyr_downsample_u8(const uint8_t *src, uint32_t sw, uint32_t sh,
                              uint8_t *dst, uint32_t dw, uint32_t dh) {
    static const uint32_t k[5] = {1u, 4u, 6u, 4u, 1u}; /* sum = 16, 2D sum = 256 */
    for (uint32_t y = 0u; y < dh; ++y) {
        int32_t cy = (int32_t)(y * 2u);
        for (uint32_t x = 0u; x < dw; ++x) {
            int32_t cx = (int32_t)(x * 2u);
            uint32_t sum = 0u;
            for (int dy = -2; dy <= 2; ++dy) {
                int32_t sy = cy + dy;
                if (sy < 0) sy = 0; else if (sy >= (int32_t)sh) sy = (int32_t)sh - 1;
                const uint8_t *row = src + (uint32_t)sy * sw;
                uint32_t rsum = 0u;
                for (int dx = -2; dx <= 2; ++dx) {
                    int32_t sx = cx + dx;
                    if (sx < 0) sx = 0; else if (sx >= (int32_t)sw) sx = (int32_t)sw - 1;
                    rsum += (uint32_t)row[sx] * k[dx + 2];
                }
                sum += rsum * k[dy + 2];
            }
            dst[y * dw + x] = (uint8_t)((sum + 128u) >> 8);
        }
    }
}

static void pyr_upsample_u8(const uint8_t *src, uint32_t sw, uint32_t sh,
                            uint8_t *dst, uint32_t dw, uint32_t dh) {
    for (uint32_t y = 0u; y < dh; ++y) {
        int32_t gy_q8 = (int32_t)((((int64_t)y * 2 + 1) * (int64_t)sh * 128) / (int64_t)dh) - 128;
        if (gy_q8 < 0) gy_q8 = 0;
        uint32_t y0 = (uint32_t)(gy_q8 >> 8), fy = (uint32_t)(gy_q8 & 0xFF);
        if (y0 >= sh) y0 = sh - 1u;
        uint32_t y1 = (y0 + 1u < sh) ? (y0 + 1u) : (sh - 1u);
        for (uint32_t x = 0u; x < dw; ++x) {
            int32_t gx_q8 = (int32_t)((((int64_t)x * 2 + 1) * (int64_t)sw * 128) / (int64_t)dw) - 128;
            if (gx_q8 < 0) gx_q8 = 0;
            uint32_t x0 = (uint32_t)(gx_q8 >> 8), fx = (uint32_t)(gx_q8 & 0xFF);
            if (x0 >= sw) x0 = sw - 1u;
            uint32_t x1 = (x0 + 1u < sw) ? (x0 + 1u) : (sw - 1u);
            uint32_t top = (uint32_t)src[y0 * sw + x0] * (256u - fx) + (uint32_t)src[y0 * sw + x1] * fx;
            uint32_t bot = (uint32_t)src[y1 * sw + x0] * (256u - fx) + (uint32_t)src[y1 * sw + x1] * fx;
            dst[y * dw + x] = (uint8_t)((top * (256u - fy) + bot * fy + 32768u) >> 16);
        }
    }
}

static void pyr_downsample_i16(const int16_t *src, uint32_t sw, uint32_t sh,
                               int16_t *dst, uint32_t dw, uint32_t dh) {
    static const int32_t k[5] = {1, 4, 6, 4, 1};
    for (uint32_t y = 0u; y < dh; ++y) {
        int32_t cy = (int32_t)(y * 2u);
        for (uint32_t x = 0u; x < dw; ++x) {
            int32_t cx = (int32_t)(x * 2u);
            int32_t sum = 0;
            for (int dy = -2; dy <= 2; ++dy) {
                int32_t sy = cy + dy;
                if (sy < 0) sy = 0; else if (sy >= (int32_t)sh) sy = (int32_t)sh - 1;
                const int16_t *row = src + (uint32_t)sy * sw;
                int32_t rsum = 0;
                for (int dx = -2; dx <= 2; ++dx) {
                    int32_t sx = cx + dx;
                    if (sx < 0) sx = 0; else if (sx >= (int32_t)sw) sx = (int32_t)sw - 1;
                    rsum += (int32_t)row[sx] * k[dx + 2];
                }
                sum += rsum * k[dy + 2];
            }
            dst[y * dw + x] = (int16_t)((sum + 128) >> 8);
        }
    }
}

static void pyr_upsample_i16(const int16_t *src, uint32_t sw, uint32_t sh,
                             int16_t *dst, uint32_t dw, uint32_t dh) {
    for (uint32_t y = 0u; y < dh; ++y) {
        int32_t gy_q8 = (int32_t)((((int64_t)y * 2 + 1) * (int64_t)sh * 128) / (int64_t)dh) - 128;
        if (gy_q8 < 0) gy_q8 = 0;
        uint32_t y0 = (uint32_t)(gy_q8 >> 8);
        int32_t fy = gy_q8 & 0xFF;
        if (y0 >= sh) y0 = sh - 1u;
        uint32_t y1 = (y0 + 1u < sh) ? (y0 + 1u) : (sh - 1u);
        for (uint32_t x = 0u; x < dw; ++x) {
            int32_t gx_q8 = (int32_t)((((int64_t)x * 2 + 1) * (int64_t)sw * 128) / (int64_t)dw) - 128;
            if (gx_q8 < 0) gx_q8 = 0;
            uint32_t x0 = (uint32_t)(gx_q8 >> 8);
            int32_t fx = gx_q8 & 0xFF;
            if (x0 >= sw) x0 = sw - 1u;
            uint32_t x1 = (x0 + 1u < sw) ? (x0 + 1u) : (sw - 1u);
            int32_t top = (int32_t)src[y0 * sw + x0] * (256 - fx) + (int32_t)src[y0 * sw + x1] * fx;
            int32_t bot = (int32_t)src[y1 * sw + x0] * (256 - fx) + (int32_t)src[y1 * sw + x1] * fx;
            dst[y * dw + x] = (int16_t)((top * (256 - fy) + bot * fy + 32768) >> 16);
        }
    }
}

static int decode_small_jpeg_rgb(s9_io_t *io, int64_t off, int64_t len,
                                 const s9_alloc_t *alloc,
                                 uint8_t **out_rgb, uint32_t *out_w, uint32_t *out_h) {
    jpeg_stream_dec_t *dec = (jpeg_stream_dec_t *)s9_malloc(alloc, sizeof(*dec));
    if (!dec) return S9_ERR_OOM;
    int rc = jpeg_dec_open_at(dec, io, off, len);
    if (rc != S9_OK || dec->width > 320u || dec->height > 240u || dec->max_v != 1u) {
        s9_free(alloc, dec);
        return (rc != S9_OK) ? rc : S9_ERR_RANGE;
    }
    uint32_t w = dec->width, h = dec->height;
    uint32_t pw = (w + 15u) & ~15u;
    uint8_t *sbuf = (uint8_t *)s9_malloc(alloc, 16u * pw);
    uint8_t *rgb  = (uint8_t *)s9_malloc(alloc, w * h * 3u);
    if (!sbuf || !rgb) {
        s9_free(alloc, sbuf);
        s9_free(alloc, rgb);
        s9_free(alloc, dec);
        return S9_ERR_OOM;
    }
    yuv422_strip8_t st = { sbuf, pw };
    for (uint32_t mr = 0u; mr < dec->mcu_rows; ++mr) {
        rc = jpeg_dec_read_strip8(dec, &st, NULL);
        if (rc != S9_OK) break;
        for (uint32_t r = 0u; r < 8u && mr * 8u + r < h; ++r) {
            const uint8_t *yp  = strip_y(&st, r);
            const uint8_t *cbp = strip_cb(&st, r);
            const uint8_t *crp = strip_cr(&st, r);
            uint8_t *dst = rgb + (mr * 8u + r) * w * 3u;
            for (uint32_t x = 0u; x < w; ++x) {
                ycbcr_to_rgb(yp[x], cbp[x >> 1], crp[x >> 1], &dst[3u * x], &dst[3u * x + 1u], &dst[3u * x + 2u]);
            }
        }
    }
    s9_free(alloc, sbuf);
    s9_free(alloc, dec);
    if (rc != S9_OK) {
        s9_free(alloc, rgb);
        return rc;
    }
    *out_rgb = rgb;
    *out_w = w;
    *out_h = h;
    return S9_OK;
}

static uint64_t thumb_norm_grad_sad(const uint8_t *ref_rgb, const uint8_t *mov_rgb,
                                    uint32_t w, uint32_t h, int max_s,
                                    int dx, int dy, uint32_t scale_q8) {
    uint32_t x_lo = w / 6u + (uint32_t)max_s + 1u;
    uint32_t x_hi = w - w / 6u - (uint32_t)max_s - 1u;
    uint32_t y_lo = h / 6u + (uint32_t)max_s + 1u;
    uint32_t y_hi = h - h / 6u - (uint32_t)max_s - 1u;
    uint64_t sad = 0u;
    for (uint32_t y = y_lo; y < y_hi; ++y) {
        uint32_t my = (uint32_t)((int)y + dy);
        const uint8_t *rc = ref_rgb + (y * w) * 3u + 1u;
        const uint8_t *ru = rc - w * 3u, *rd = rc + w * 3u;
        const uint8_t *mc = mov_rgb + (my * w) * 3u + 1u;
        const uint8_t *mu = mc - w * 3u, *md = mc + w * 3u;
        for (uint32_t x = x_lo; x < x_hi; ++x) {
            uint32_t mx = (uint32_t)((int)x + dx);
            uint8_t rg = rc[x * 3u], mg = mc[mx * 3u];
            if (rg < 18u || rg > 236u || mg < 18u || mg > 236u) continue;
            int32_t r_gx = (int32_t)rc[(x + 1u) * 3u] - (int32_t)rc[(x - 1u) * 3u];
            int32_t r_gy = (int32_t)rd[x * 3u]        - (int32_t)ru[x * 3u];
            int32_t m_gx = (int32_t)mc[(mx + 1u) * 3u] - (int32_t)mc[(mx - 1u) * 3u];
            int32_t m_gy = (int32_t)md[mx * 3u]        - (int32_t)mu[mx * 3u];
            int32_t ex = r_gx * 256 - m_gx * (int32_t)scale_q8;
            int32_t ey = r_gy * 256 - m_gy * (int32_t)scale_q8;
            if (ex < 0) ex = -ex;
            if (ey < 0) ey = -ey;
            sad += (uint64_t)(ex + ey);
        }
    }
    return sad;
}

static void estimate_thumb_shift(const uint8_t *ref_rgb, const uint8_t *mov_rgb,
                                 uint32_t w, uint32_t h, int max_s,
                                 int32_t *out_dx_q8, int32_t *out_dy_q8) {
    /* MTB (Median Threshold Bitmap — Ward 2003, exposure-invariant!) on thumbnail green channel */
    uint16_t hist[256];
    uint32_t x0 = w / 6u, x1 = w - x0;
    uint32_t y0 = h / 6u, y1 = h - y0;
    uint32_t total = 0u;
    memset(hist, 0, sizeof(hist));
    for (uint32_t y = y0; y < y1; ++y) {
        for (uint32_t x = x0; x < x1; ++x) {
            hist[ref_rgb[(y * w + x) * 3u + 1u]]++;
            total++;
        }
    }
    uint32_t half = total >> 1, acc = 0u;
    int med_r = 128, med_m = 128;
    for (int i = 0; i < 256; ++i) { acc += hist[i]; if (acc >= half) { med_r = i; break; } }

    memset(hist, 0, sizeof(hist));
    for (uint32_t y = y0; y < y1; ++y) {
        for (uint32_t x = x0; x < x1; ++x) {
            hist[mov_rgb[(y * w + x) * 3u + 1u]]++;
        }
    }
    acc = 0u;
    for (int i = 0; i < 256; ++i) { acc += hist[i]; if (acc >= half) { med_m = i; break; } }

    /* Coarse step-2 search + +-1 fine refinement (~6x fewer MTB evaluations!) */
    uint32_t best_err = 0xFFFFFFFFu;
    int best_dx = 0, best_dy = 0;
    for (int pass = 0; pass < 2; ++pass) {
        int c_dx = best_dx, c_dy = best_dy;
        int rad  = (pass == 0) ? max_s : 1;
        int step = (pass == 0 && max_s >= 2) ? 2 : 1;
        for (int dy = c_dy - rad; dy <= c_dy + rad; dy += step) {
            if (dy < -max_s || dy > max_s) continue;
            for (int dx = c_dx - rad; dx <= c_dx + rad; dx += step) {
                if (dx < -max_s || dx > max_s) continue;
                uint32_t err = 0u;
                for (uint32_t y = y0 + (uint32_t)max_s; y + (uint32_t)max_s < y1; y += 2u) {
                    const uint8_t *rr = ref_rgb + (y * w) * 3u + 1u;
                    const uint8_t *mr = mov_rgb + ((uint32_t)((int)y + dy) * w) * 3u + 1u;
                    for (uint32_t x = x0 + (uint32_t)max_s; x + (uint32_t)max_s < x1; ++x) {
                        int rv = (int)rr[x * 3u] - med_r;
                        if (rv > -6 && rv < 6) continue;
                        int mv = (int)mr[(uint32_t)((int)x + dx) * 3u] - med_m;
                        if ((rv > 0) != (mv > 0)) err++;
                    }
                }
                if (err < best_err || (err == best_err && (dx * dx + dy * dy) < (best_dx * best_dx + best_dy * best_dy))) {
                    best_err = err;
                    best_dx = dx;
                    best_dy = dy;
                }
            }
        }
        if (step == 1) break;
    }

    /* Sub-pixel Q8 parabolic refinement on exposure-normalized 2D gradients */
    int32_t fx_q8 = 0, fy_q8 = 0;
    if (best_dx > -max_s && best_dx < max_s && best_dy > -max_s && best_dy < max_s) {
        uint32_t x_lo = w / 6u + (uint32_t)max_s + 1u, x_hi = w - w / 6u - (uint32_t)max_s - 1u;
        uint32_t y_lo = h / 6u + (uint32_t)max_s + 1u, y_hi = h - h / 6u - (uint32_t)max_s - 1u;
        uint64_t sum_rg = 1u, sum_mg = 1u;
        for (uint32_t y = y_lo; y < y_hi; y += 2u) {
            uint32_t my = (uint32_t)((int)y + best_dy);
            const uint8_t *rc = ref_rgb + (y * w) * 3u + 1u;
            const uint8_t *mc = mov_rgb + (my * w) * 3u + 1u;
            for (uint32_t x = x_lo; x < x_hi; ++x) {
                uint32_t mx = (uint32_t)((int)x + best_dx);
                uint8_t rg = rc[x * 3u], mg = mc[mx * 3u];
                if (rg < 18u || rg > 236u || mg < 18u || mg > 236u) continue;
                int32_t dg_r = (int32_t)rc[(x + 1u) * 3u] - (int32_t)rc[(x - 1u) * 3u];
                int32_t dg_m = (int32_t)mc[(mx + 1u) * 3u] - (int32_t)mc[(mx - 1u) * 3u];
                sum_rg += (uint64_t)(dg_r < 0 ? -dg_r : dg_r);
                sum_mg += (uint64_t)(dg_m < 0 ? -dg_m : dg_m);
            }
        }
        uint32_t sc_q8 = (uint32_t)((sum_rg * 256u) / sum_mg);
        if (sc_q8 < 64u) sc_q8 = 64u;
        if (sc_q8 > 1024u) sc_q8 = 1024u;

        /* 1-step gradient hill-climb in case MTB jumped 1 px on dark/moving scenes */
        int64_t c0  = (int64_t)thumb_norm_grad_sad(ref_rgb, mov_rgb, w, h, max_s, best_dx, best_dy, sc_q8);
        int64_t cxm = (int64_t)thumb_norm_grad_sad(ref_rgb, mov_rgb, w, h, max_s, best_dx - 1, best_dy, sc_q8);
        int64_t cxp = (int64_t)thumb_norm_grad_sad(ref_rgb, mov_rgb, w, h, max_s, best_dx + 1, best_dy, sc_q8);
        int64_t cym = (int64_t)thumb_norm_grad_sad(ref_rgb, mov_rgb, w, h, max_s, best_dx, best_dy - 1, sc_q8);
        int64_t cyp = (int64_t)thumb_norm_grad_sad(ref_rgb, mov_rgb, w, h, max_s, best_dx, best_dy + 1, sc_q8);
        bool moved = false;
        if (cxm < c0 && cxm <= cxp && best_dx - 1 > -max_s) { best_dx -= 1; moved = true; }
        else if (cxp < c0 && cxp < cxm && best_dx + 1 < max_s) { best_dx += 1; moved = true; }
        if (cym < c0 && cym <= cyp && best_dy - 1 > -max_s) { best_dy -= 1; moved = true; }
        else if (cyp < c0 && cyp < cym && best_dy + 1 < max_s) { best_dy += 1; moved = true; }
        if (moved) {
            c0  = (int64_t)thumb_norm_grad_sad(ref_rgb, mov_rgb, w, h, max_s, best_dx, best_dy, sc_q8);
            cxm = (int64_t)thumb_norm_grad_sad(ref_rgb, mov_rgb, w, h, max_s, best_dx - 1, best_dy, sc_q8);
            cxp = (int64_t)thumb_norm_grad_sad(ref_rgb, mov_rgb, w, h, max_s, best_dx + 1, best_dy, sc_q8);
            cym = (int64_t)thumb_norm_grad_sad(ref_rgb, mov_rgb, w, h, max_s, best_dx, best_dy - 1, sc_q8);
            cyp = (int64_t)thumb_norm_grad_sad(ref_rgb, mov_rgb, w, h, max_s, best_dx, best_dy + 1, sc_q8);
        }

        int64_t den_x = cxm - 2 * c0 + cxp;
        if (den_x > 0 && cxm >= c0 && cxp >= c0) {
            int64_t q = ((cxm - cxp) * 128) / den_x;
            if (q < -160) q = -160; else if (q > 160) q = 160;
            fx_q8 = (int32_t)q;
        }
        int64_t den_y = cym - 2 * c0 + cyp;
        if (den_y > 0 && cym >= c0 && cyp >= c0) {
            int64_t q = ((cym - cyp) * 128) / den_y;
            if (q < -160) q = -160; else if (q > 160) q = 160;
            fy_q8 = (int32_t)q;
        }
    }

    *out_dx_q8 = best_dx * 256 + fx_q8;
    *out_dy_q8 = best_dy * 256 + fy_q8;
}

/*
 * Decode ONLY Luma inside a 1:1 full-resolution central ROI [roi_x..+roi_w) x [roi_y..+roi_h)
 * (roi_x multiple of 16, roi_y multiple of 8), skipping IDCT on all other blocks & chroma!
 */
static S9_JPEG_NOINLINE int extract_fullres_luma_roi(s9_io_t *io,
                                                     int64_t start_off, int64_t max_len,
                                                     uint32_t roi_x, uint32_t roi_y,
                                                     uint32_t roi_w, uint32_t roi_h,
                                                     const s9_alloc_t *alloc,
                                                     uint8_t *out_luma) {
    jpeg_stream_dec_t *d = (jpeg_stream_dec_t *)s9_malloc(alloc, sizeof(*d));
    if (!d) return S9_ERR_OOM;
    int rc = jpeg_dec_open_at(d, io, start_off, max_len);
    if (rc != S9_OK) {
        s9_free(alloc, d);
        return rc;
    }

    uint32_t step_x = (d->max_h == 2u) ? 16u : 8u;
    uint32_t end_mr = (roi_y + roi_h) >> 3;
    if (end_mr > d->mcu_rows) end_mr = d->mcu_rows;

    for (uint32_t mr = 0u; mr < end_mr; ++mr) {
        uint32_t py = mr * 8u;
        bool in_y = (py >= roi_y && py < roi_y + roi_h);
        for (uint32_t mc = 0u; mc < d->mcu_cols; ++mc) {
            if (d->restart_interval > 0u) {
                if (d->mcus_until_restart == 0u) dec_handle_restart(d);
                d->mcus_until_restart -= 1u;
            }
            uint32_t px = mc * step_x;
            bool in_x = in_y && (px >= roi_x && px + step_x <= roi_x + roi_w);
            if (d->max_h == 2u && d->max_v == 1u) {
                if (in_x) {
                    uint8_t *dst = out_luma + (py - roi_y) * roi_w + (px - roi_x);
                    if (dec_block_8x8(d, &d->comps[0], dst,      roi_w) != S9_OK ||
                        dec_block_8x8(d, &d->comps[0], dst + 8u, roi_w) != S9_OK) { rc = S9_ERR_FORMAT; break; }
                } else {
                    if (skip_block_8x8(d, &d->comps[0]) != S9_OK ||
                        skip_block_8x8(d, &d->comps[0]) != S9_OK) { rc = S9_ERR_FORMAT; break; }
                }
                if (skip_block_8x8(d, &d->comps[1]) != S9_OK ||
                    skip_block_8x8(d, &d->comps[2]) != S9_OK) { rc = S9_ERR_FORMAT; break; }
            } else if (d->max_h == 1u && d->max_v == 1u) {
                if (in_x) {
                    uint8_t *dst = out_luma + (py - roi_y) * roi_w + (px - roi_x);
                    if (dec_block_8x8(d, &d->comps[0], dst, roi_w) != S9_OK) { rc = S9_ERR_FORMAT; break; }
                } else {
                    if (skip_block_8x8(d, &d->comps[0]) != S9_OK) { rc = S9_ERR_FORMAT; break; }
                }
                if (skip_block_8x8(d, &d->comps[1]) != S9_OK ||
                    skip_block_8x8(d, &d->comps[2]) != S9_OK) { rc = S9_ERR_FORMAT; break; }
            } else {
                rc = S9_ERR_UNSUPPORTED_FORMAT;
                break;
            }
        }
        if (rc != S9_OK) break;
    }

    s9_free(alloc, d);
    return rc;
}

static S9_JPEG_NOINLINE void select_best_roi_from_thumb(uint8_t *const th_rgb[3],
                                                        uint32_t tw, uint32_t th,
                                                        const s9_align_offset_t th_init[3],
                                                        uint32_t full_w, uint32_t full_h,
                                                        uint32_t roi_w, uint32_t roi_h,
                                                        uint32_t *out_rx, uint32_t *out_ry) {
    *out_rx = ((full_w - roi_w) >> 1) & ~15u;
    *out_ry = ((full_h - roi_h) >> 1) & ~7u;
    const uint8_t *th_rgb0 = th_rgb ? th_rgb[0] : NULL;
    if (!th_rgb0 || tw < 48u || th < 36u) return;

    /* Build coarse 16-bin empirical response LUTs so ROI selection avoids moving subjects! */
    uint8_t exp_g[2][16];
    bool have_motion_check = (th_rgb[1] != NULL && th_rgb[2] != NULL);
    memset(exp_g, 0, sizeof(exp_g));
    if (have_motion_check) {
        uint16_t hist[16 * 16]; /* 512 B stack: keeps frame well under 1024 B limit */
        for (int k = 1; k < 3; ++k) {
            memset(hist, 0, sizeof(hist));
            int32_t dx = th_init ? th_init[k].dx : 0;
            int32_t dy = th_init ? th_init[k].dy : 0;
            for (uint32_t y = 0u; y < th; y += 2u) {
                int32_t sy = (int32_t)y + dy;
                if (sy < 0 || sy >= (int32_t)th) continue;
                for (uint32_t x = 0u; x < tw; x += 2u) {
                    int32_t sx = (int32_t)x + dx;
                    if (sx < 0 || sx >= (int32_t)tw) continue;
                    unsigned r = th_rgb0[(y * tw + x) * 3u + 1u];
                    unsigned m = th_rgb[k][((uint32_t)sy * tw + (uint32_t)sx) * 3u + 1u];
                    hist[(r >> 4) * 16u + (m >> 4)]++;
                }
            }
            for (unsigned b = 0u; b < 16u; ++b) {
                const uint16_t *bins = hist + b * 16u;
                int sum = 0;
                for (unsigned j = 0u; j < 16u; ++j) sum += bins[j];
                if (sum < 4) { exp_g[k - 1][b] = 0u; continue; }
                unsigned j = 0u;
                while (j < 15u && sum > 2 * bins[j]) sum -= 2 * bins[j++];
                exp_g[k - 1][b] = (uint8_t)(16u * j + 8u);
            }
        }
    }

    uint32_t win_tw = (roi_w * tw + (full_w >> 1)) / full_w;
    uint32_t win_th = (roi_h * th + (full_h >> 1)) / full_h;
    if (win_tw < 8u) win_tw = 8u;
    if (win_th < 6u) win_th = 6u;
    uint32_t x_min = tw / 8u, x_max = tw - tw / 8u;
    uint32_t y_min = th / 8u, y_max = th - th / 8u;
    if (x_min + win_tw >= x_max || y_min + win_th >= y_max) return;

    uint64_t best_static_score = 0u, best_any_score = 0u;
    uint32_t best_st_tx = (tw - win_tw) >> 1, best_st_ty = (th - win_th) >> 1;
    uint32_t best_any_tx = best_st_tx, best_any_ty = best_st_ty;
    uint32_t step_x = (win_tw >> 1) ? (win_tw >> 1) : 4u;
    uint32_t step_y = (win_th >> 1) ? (win_th >> 1) : 3u;

    int32_t dx1 = th_init ? th_init[1].dx : 0, dy1 = th_init ? th_init[1].dy : 0;
    int32_t dx2 = th_init ? th_init[2].dx : 0, dy2 = th_init ? th_init[2].dy : 0;

    for (uint32_t ty = y_min; ty + win_th <= y_max; ty += step_y) {
        for (uint32_t tx = x_min; tx + win_tw <= x_max; tx += step_x) {
            uint64_t sgx = 0u, sgy = 0u, valid = 0u, mhits = 0u;
            for (uint32_t y = ty + 1u; y + 1u < ty + win_th; ++y) {
                const uint8_t *r0 = th_rgb0 + (size_t)y * tw * 3u;
                const uint8_t *ru = r0 - (size_t)tw * 3u;
                const uint8_t *rd = r0 + (size_t)tw * 3u;
                for (uint32_t x = tx + 1u; x + 1u < tx + win_tw; ++x) {
                    uint32_t g = r0[x * 3u + 1u];
                    if (g < 20u || g > 235u) continue;
                    int32_t gx = (int32_t)r0[(x + 1u) * 3u + 1u] - (int32_t)r0[(x - 1u) * 3u + 1u];
                    int32_t gy = (int32_t)rd[x * 3u + 1u]        - (int32_t)ru[x * 3u + 1u];
                    sgx += (uint64_t)(gx < 0 ? -gx : gx);
                    sgy += (uint64_t)(gy < 0 ? -gy : gy);
                    valid += 1u;

                    if (have_motion_check) {
                        bool moved = false;
                        uint8_t e1 = exp_g[0][g >> 4];
                        if (e1 != 0u) {
                            int32_t sx = (int32_t)x + dx1, sy = (int32_t)y + dy1;
                            if (sx >= 0 && sx < (int32_t)tw && sy >= 0 && sy < (int32_t)th) {
                                int32_t d = (int32_t)th_rgb[1][((uint32_t)sy * tw + (uint32_t)sx) * 3u + 1u] - (int32_t)e1;
                                if (d < -28 || d > 28) moved = true;
                            }
                        }
                        if (!moved) {
                            uint8_t e2 = exp_g[1][g >> 4];
                            if (e2 != 0u) {
                                int32_t sx = (int32_t)x + dx2, sy = (int32_t)y + dy2;
                                if (sx >= 0 && sx < (int32_t)tw && sy >= 0 && sy < (int32_t)th) {
                                    int32_t d = (int32_t)th_rgb[2][((uint32_t)sy * tw + (uint32_t)sx) * 3u + 1u] - (int32_t)e2;
                                    if (d < -28 || d > 28) moved = true;
                                }
                            }
                        }
                        if (moved) mhits += 1u;
                    }
                }
            }
            if (valid < (win_tw * win_th) / 4u) continue;
            uint64_t raw_score = (sgx < sgy) ? sgx : sgy;
            uint64_t mpct = have_motion_check ? ((mhits * 100u) / valid) : 0u;
            if (mpct <= 8u) {
                uint64_t st_score = raw_score * (100u - mpct * 8u);
                if (st_score > best_static_score) {
                    best_static_score = st_score;
                    best_st_tx = tx;
                    best_st_ty = ty;
                }
            }
            uint64_t any_score = raw_score * (100u - ((mpct < 95u) ? mpct : 95u));
            if (any_score > best_any_score) {
                best_any_score = any_score;
                best_any_tx = tx;
                best_any_ty = ty;
            }
        }
    }

    uint64_t best_score = (best_static_score > 0u) ? best_static_score : best_any_score;
    uint32_t best_tx = (best_static_score > 0u) ? best_st_tx : best_any_tx;
    uint32_t best_ty = (best_static_score > 0u) ? best_st_ty : best_any_ty;

    if (best_score > 0u) {
        uint32_t rx = (uint32_t)(((uint64_t)best_tx * full_w) / tw) & ~15u;
        uint32_t ry = (uint32_t)(((uint64_t)best_ty * full_h) / th) & ~7u;
        if (rx + roi_w > full_w - 16u) rx = (full_w - roi_w - 16u) & ~15u;
        if (ry + roi_h > full_h - 16u) ry = (full_h - roi_h - 16u) & ~7u;
        *out_rx = rx;
        *out_ry = ry;
    }
}

static uint64_t luma_patch_grad_sad(const uint8_t *ref_y, const uint8_t *mov_y,
                                    uint32_t w, uint32_t h, int margin,
                                    int dx, int dy, const int8_t phi[511]) {
    uint32_t x0 = (uint32_t)margin + 1u, x1 = w - (uint32_t)margin - 1u;
    uint32_t y0 = (uint32_t)margin + 1u, y1 = h - (uint32_t)margin - 1u;
    uint64_t sad = 0u;
    uint64_t valid = 0u;
    for (uint32_t y = y0; y < y1; y += 2u) {
        uint32_t my = (uint32_t)((int)y + dy);
        const uint8_t *rc = ref_y + y * w;
        const uint8_t *ru = rc - w, *rd = rc + w;
        const uint8_t *mc = mov_y + my * w;
        const uint8_t *mu = mc - w, *md = mc + w;
        for (uint32_t x = x0; x < x1; x += 2u) {
            uint32_t mx = (uint32_t)((int)x + dx);
            uint8_t rv = rc[x], mv = mc[mx];
            if (rv < 14u || rv > 242u || mv < 14u || mv > 242u) continue;
            int32_t rgx = (int32_t)rc[x + 1u] - (int32_t)rc[x - 1u];
            int32_t rgy = (int32_t)rd[x]      - (int32_t)ru[x];
            int32_t mgx = (int32_t)mc[mx + 1u] - (int32_t)mc[mx - 1u];
            int32_t mgy = (int32_t)md[mx]      - (int32_t)mu[mx];
            int32_t ex = (int32_t)phi[255 + rgx] - (int32_t)phi[255 + mgx];
            int32_t ey = (int32_t)phi[255 + rgy] - (int32_t)phi[255 + mgy];
            if (ex < 0) ex = -ex;
            if (ey < 0) ey = -ey;
            sad += (uint64_t)(ex + ey);
            valid += 1u;
        }
    }
    if (valid < 128u) return UINT64_MAX;
    return (sad << 10) / valid;
}

static void refine_jpeg_shifts_fullres(s9_io_t in_jpg[3],
                                       const s9_jpeg_exif_t ex[3],
                                       uint8_t *const th_rgb[3],
                                       uint32_t tw, uint32_t th,
                                       uint32_t full_w, uint32_t full_h,
                                       bool use_mpf2,
                                       const s9_alloc_t *alloc,
                                       s9_align_offset_t io_shifts[3]) {
    uint32_t src_w = full_w, src_h = full_h;
    int64_t offs[3] = {0, 0, 0};
    int64_t lens[3] = {0, 0, 0};
    if (use_mpf2) {
        if (!ex || !ex[0].has_mpf || !ex[1].has_mpf || !ex[2].has_mpf ||
            ex[0].mp2_src_size == 0u || ex[1].mp2_src_size == 0u || ex[2].mp2_src_size == 0u) {
            return;
        }
        jpeg_stream_dec_t *probe = (jpeg_stream_dec_t *)s9_malloc(alloc, sizeof(*probe));
        if (!probe) return;
        int prc = jpeg_dec_open_at(probe, &in_jpg[0], (int64_t)ex[0].mp2_src_off, (int64_t)ex[0].mp2_src_size);
        src_w = probe->width;
        src_h = probe->height;
        s9_free(alloc, probe);
        if (prc != S9_OK || src_w < 320u || src_h < 200u) return;
        for (int k = 0; k < 3; ++k) {
            offs[k] = (int64_t)ex[k].mp2_src_off;
            lens[k] = (int64_t)ex[k].mp2_src_size;
        }
    }

    const uint32_t roi_w = use_mpf2 ? 256u : 512u;
    const uint32_t roi_h = use_mpf2 ? 96u  : 144u;
    if (src_w < roi_w + 48u || src_h < roi_h + 48u) return;

    s9_align_offset_t th_init[3] = {{0, 0, 1.0f}, {0, 0, 1.0f}, {0, 0, 1.0f}};
    for (int k = 1; k < 3; ++k) {
        th_init[k].dx = (int32_t)(((int64_t)io_shifts[k].dx * (int64_t)tw) / (int64_t)full_w);
        th_init[k].dy = (int32_t)(((int64_t)io_shifts[k].dy * (int64_t)th) / (int64_t)full_h);
    }

    uint32_t roi_x = 0u, roi_y = 0u;
    select_best_roi_from_thumb(th_rgb, tw, th, th_init, src_w, src_h, roi_w, roi_h, &roi_x, &roi_y);
    size_t patch_sz = (size_t)roi_w * (size_t)roi_h;

    uint8_t *patches = (uint8_t *)s9_malloc(alloc, 3u * patch_sz);
    if (!patches) return;

    bool ok = true;
    for (int k = 0; k < 3; ++k) {
        if (extract_fullres_luma_roi(&in_jpg[k], offs[k], lens[k], roi_x, roi_y, roi_w, roi_h,
                                     alloc, patches + (size_t)k * patch_sz) != S9_OK) {
            ok = false;
            break;
        }
    }
    if (ok) {
        /* Saturating edge response phi(g) = 64*g / (|g|+12): invariant to non-linear LUT S-curves! */
        int8_t phi[511];
        for (int g = -255; g <= 255; ++g) {
            int ag = (g < 0) ? -g : g;
            phi[255 + g] = (int8_t)((g * 64) / (ag + 12));
        }

        const uint8_t *ref_p = patches;
        const int max_rad = use_mpf2 ? 12 : 24;
        const int seed_lim = use_mpf2 ? 8 : 20;
        const int margin  = use_mpf2 ? 22 : 44;
        for (int k = 1; k < 3; ++k) {
            const uint8_t *mov_p = patches + (size_t)k * patch_sz;
            int seed_dx = use_mpf2
                              ? (int)(((int64_t)io_shifts[k].dx * (int64_t)src_w) / (int64_t)full_w)
                              : io_shifts[k].dx;
            int seed_dy = use_mpf2
                              ? (int)(((int64_t)io_shifts[k].dy * (int64_t)src_h) / (int64_t)full_h)
                              : io_shifts[k].dy;
            if (seed_dx < -seed_lim) seed_dx = -seed_lim; else if (seed_dx > seed_lim) seed_dx = seed_lim;
            if (seed_dy < -seed_lim) seed_dy = -seed_lim; else if (seed_dy > seed_lim) seed_dy = seed_lim;

            int best_dx = seed_dx, best_dy = seed_dy;
            uint64_t best_cost = UINT64_MAX;
            static const int steps_full[3] = {4, 2, 1};
            static const int rads_full[3]  = {20, 4, 2};
            static const int steps_mpf[3]  = {2, 1, 1};
            static const int rads_mpf[3]   = {10, 2, 0};
            const int *steps = use_mpf2 ? steps_mpf : steps_full;
            const int *rads  = use_mpf2 ? rads_mpf  : rads_full;
            for (int p = 0; p < 3; ++p) {
                if (rads[p] == 0) continue;
                int cdx = best_dx, cdy = best_dy;
                int stp = steps[p], rad = rads[p];
                for (int dy = cdy - rad; dy <= cdy + rad; dy += stp) {
                    if (dy < seed_dy - max_rad || dy > seed_dy + max_rad) continue;
                    if (dy <= -margin || dy >= margin) continue;
                    for (int dx = cdx - rad; dx <= cdx + rad; dx += stp) {
                        if (dx < seed_dx - max_rad || dx > seed_dx + max_rad) continue;
                        if (dx <= -margin || dx >= margin) continue;
                        uint64_t c = luma_patch_grad_sad(ref_p, mov_p, roi_w, roi_h, margin, dx, dy, phi);
                        if (c < best_cost) {
                            best_cost = c;
                            best_dx = dx;
                            best_dy = dy;
                        }
                    }
                }
            }
            if (best_cost < UINT64_MAX) {
                if (use_mpf2) {
                    /* Sub-pixel Q8 parabolic fit in 1440x1080 MPF2 space -> ~1 px accuracy at 24MP! */
                    int32_t fx_q8 = 0, fy_q8 = 0;
                    if (best_dx - 1 > -margin && best_dx + 1 < margin &&
                        best_dy - 1 > -margin && best_dy + 1 < margin) {
                        int64_t c0  = (int64_t)best_cost;
                        int64_t cxm = (int64_t)luma_patch_grad_sad(ref_p, mov_p, roi_w, roi_h, margin, best_dx - 1, best_dy, phi);
                        int64_t cxp = (int64_t)luma_patch_grad_sad(ref_p, mov_p, roi_w, roi_h, margin, best_dx + 1, best_dy, phi);
                        int64_t cym = (int64_t)luma_patch_grad_sad(ref_p, mov_p, roi_w, roi_h, margin, best_dx, best_dy - 1, phi);
                        int64_t cyp = (int64_t)luma_patch_grad_sad(ref_p, mov_p, roi_w, roi_h, margin, best_dx, best_dy + 1, phi);
                        int64_t den_x = cxm - 2 * c0 + cxp;
                        if (den_x > 0 && cxm >= c0 && cxp >= c0) {
                            int64_t q = ((cxm - cxp) * 128) / den_x;
                            if (q < -140) q = -140; else if (q > 140) q = 140;
                            fx_q8 = (int32_t)q;
                        }
                        int64_t den_y = cym - 2 * c0 + cyp;
                        if (den_y > 0 && cym >= c0 && cyp >= c0) {
                            int64_t q = ((cym - cyp) * 128) / den_y;
                            if (q < -140) q = -140; else if (q > 140) q = 140;
                            fy_q8 = (int32_t)q;
                        }
                    }
                    int64_t dx_q8 = (int64_t)best_dx * 256 + fx_q8;
                    int64_t dy_q8 = (int64_t)best_dy * 256 + fy_q8;
                    int64_t den_w = (int64_t)src_w * 256;
                    int64_t den_h = (int64_t)src_h * 256;
                    int64_t nx = dx_q8 * (int64_t)full_w;
                    int64_t ny = dy_q8 * (int64_t)full_h;
                    io_shifts[k].dx = (int32_t)((nx >= 0) ? ((nx + (den_w >> 1)) / den_w) : -(((-nx) + (den_w >> 1)) / den_w));
                    io_shifts[k].dy = (int32_t)((ny >= 0) ? ((ny + (den_h >> 1)) / den_h) : -(((-ny) + (den_h >> 1)) / den_h));
                } else {
                    io_shifts[k].dx = best_dx;
                    io_shifts[k].dy = best_dy;
                }
            }
        }
    }

    s9_free(alloc, patches);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static void export_coarse_field(
    uint8_t *const w_pyr[3],
    const uint32_t lw[MERTENS_PYR_LEVELS],
    const uint32_t lh[MERTENS_PYR_LEVELS],
    const uint32_t loff[MERTENS_PYR_LEVELS],
    uint8_t *u8_up,
    coarse_mertens_field_t *out_coarse)
{
    int cl = (lw[1] <= COARSE_MAX_W && lh[1] <= COARSE_MAX_H) ? 1 : 2;
    uint32_t cw = lw[cl], ch = lh[cl];
    if (cw > COARSE_MAX_W || ch > COARSE_MAX_H) return;
    out_coarse->w = cw;
    out_coarse->h = ch;
    for (int k = 0; k < 3; ++k) {
        pyr_upsample_u8(w_pyr[k] + loff[cl + 1], lw[cl + 1], lh[cl + 1], u8_up, cw, ch);
        const uint8_t *wc = w_pyr[k] + loff[cl];
        for (uint32_t i = 0u; i < cw * ch; ++i) {
            out_coarse->weights[k][i] = (uint8_t)((115u * (uint32_t)wc[i] + 141u * (uint32_t)u8_up[i] + 128u) >> 8);
        }
    }
    for (uint32_t i = 0u; i < cw * ch; ++i) {
        uint32_t s = (uint32_t)out_coarse->weights[0][i] +
                     (uint32_t)out_coarse->weights[1][i] +
                     (uint32_t)out_coarse->weights[2][i];
        if (s == 0u) out_coarse->weights[0][i] = 255u;
        else if (s != 255u) {
            uint8_t w1 = (uint8_t)((out_coarse->weights[1][i] * 255u + (s >> 1)) / s);
            uint8_t w2 = (uint8_t)((out_coarse->weights[2][i] * 255u + (s >> 1)) / s);
            out_coarse->weights[1][i] = w1;
            out_coarse->weights[2][i] = w2;
            out_coarse->weights[0][i] = (uint8_t)(255u - ((uint32_t)w1 + (uint32_t)w2 <= 255u ? (w1 + w2) : 255u));
        }
    }
    out_coarse->valid = true;
}

#if defined(__clang__)
__attribute__((minsize))
#endif
static S9_JPEG_NOINLINE void detect_motion(uint8_t *const rgb[3], uint32_t w, uint32_t h,
                                           const s9_align_offset_t shifts[3], int threshold,
                                           coarse_mertens_field_t *cf, uint16_t *hist,
                                           uint8_t *mask) {
    /* Estimate the actual LUT response from aligned thumbnail pairs, not a fixed gamma. */
    uint32_t n = cf->w * cf->h;
    memset(mask, 0, n);
    for (int k = 1; k < 3; ++k) {
        uint8_t expected[16];
        memset(hist, 0, 16 * 32 * sizeof(*hist));
        for (int pass = 0; pass < 2; ++pass) {
            unsigned step = pass ? 1u : 2u;
            for (uint32_t y = 0; y < h; y += step) {
                uint32_t sy = y + shifts[k].dy;
                if (sy >= h) continue;
                for (uint32_t x = 0; x < w; x += step) {
                    uint32_t sx = x + shifts[k].dx;
                    if (sx >= w) continue;
                    unsigned r = rgb[0][3 * (y * w + x) + 1];
                    unsigned m = rgb[k][3 * (sy * w + sx) + 1];
                    if (!pass) {
                        hist[(r >> 4) * 32 + (m >> 3)]++;
                    } else {
                        int d = (int)m - expected[r >> 4];
                        if (d < 0) d = -d;
                        if (d <= threshold || expected[r >> 4] == 0) continue;
                        uint32_t i = (y * cf->h / h) * cf->w + x * cf->w / w;
                        mask[i] = clamp_u8(mask[i] + (d - threshold) * 2);
                    }
                }
            }
            if (pass) break;
            for (unsigned b = 0; b < 16; ++b) {
                const uint16_t *bins = hist + b * 32;
                int sum = 0;
                for (unsigned j = 0; j < 32; ++j) sum += bins[j];
                if (sum < 4) {
                    expected[b] = 0;
                    continue;
                }
                unsigned j = 0;
                while (j < 31 && sum > 2 * bins[j]) sum -= 2 * bins[j++];
                expected[b] = (uint8_t)(8 * j + 4);
            }
            /* Export smooth 64-entry empirical LUT (Y0>>2 -> expected Yk) for full-res deghosting */
            for (unsigned i = 0; i < 64u; ++i) {
                unsigned b = i >> 2;
                uint8_t e0 = expected[b];
                if (e0 == 0u) {
                    cf->exp_luma[k - 1][i] = 0u;
                } else {
                    unsigned sub = i & 3u;
                    if (sub < 2u && b > 0u && expected[b - 1u] != 0u) {
                        uint32_t w0 = sub + 2u, w1 = 2u - sub;
                        cf->exp_luma[k - 1][i] = (uint8_t)((e0 * w0 + expected[b - 1u] * w1 + 2u) >> 2);
                    } else if (sub > 2u && b < 15u && expected[b + 1u] != 0u) {
                        uint32_t w0 = 6u - sub, w1 = sub - 2u;
                        cf->exp_luma[k - 1][i] = (uint8_t)((e0 * w0 + expected[b + 1u] * w1 + 2u) >> 2);
                    } else {
                        cf->exp_luma[k - 1][i] = e0;
                    }
                }
            }
        }
    }
    cf->exp_luma_valid = true;
    for (uint32_t i = 0; i < n; ++i) {
        unsigned a = mask[i];
        a += mask[i >= cf->w ? i - cf->w : i];
        a += mask[i + cf->w < n ? i + cf->w : i];
        a += mask[i % cf->w ? i - 1 : i];
        a += mask[i % cf->w + 1 < cf->w ? i + 1 : i];
        cf->weights[0][i] = clamp_u8(((int)a - 300) / 2);
    }
    /* Expand coherent motion over the blurred boundary, not isolated noisy pixels. */
    for (uint32_t y = 0; y < cf->h; ++y) {
        for (uint32_t x = 0; x < cf->w; ++x) {
            uint32_t i = y * cf->w + x;
            uint8_t a = cf->weights[0][i];
            if (x && cf->weights[0][i - 1] > a) a = cf->weights[0][i - 1];
            if (x + 1 < cf->w && cf->weights[0][i + 1] > a) a = cf->weights[0][i + 1];
            mask[i] = a;
        }
    }
    for (uint32_t i = 0; i < n; ++i) {
        uint8_t a = mask[i];
        if (i >= cf->w && mask[i - cf->w] > a) a = mask[i - cf->w];
        if (i + cf->w < n && mask[i + cf->w] > a) a = mask[i + cf->w];
        cf->weights[0][i] = a;
    }
    /* Bridge low-contrast gaps inside a moving subject, stopping at reference edges. */
    uint8_t *guide = (uint8_t *)hist;
    for (uint32_t y = 0; y < cf->h; ++y) {
        for (uint32_t x = 0; x < cf->w; ++x) {
            uint32_t sx = x * w / cf->w, sy = y * h / cf->h;
            guide[y * cf->w + x] = rgb[0][3 * (sy * w + sx) + 1];
        }
    }
    for (unsigned pass = 0; pass < 4; ++pass) {
        const uint8_t *src = pass & 1 ? mask : cf->weights[0];
        uint8_t *dst = pass & 1 ? cf->weights[0] : mask;
        uint32_t step = (pass & 1) ? cf->w : 1;
        uint32_t limit = (pass & 1) ? cf->h : cf->w;
        for (uint32_t i = 0; i < n; ++i) {
            uint8_t a = src[i];
            if (a < 255) {
                uint32_t pos = (pass & 1) ? i / cf->w : i % cf->w;
                if (pos && src[i - step] > a && (unsigned)(guide[i] - guide[i - step] + 10) <= 20)
                    a = src[i - step];
                if (pos + 1 < limit && src[i + step] > a && (unsigned)(guide[i] - guide[i + step] + 10) <= 20)
                    a = src[i + step];
            }
            dst[i] = a;
        }
    }
    cf->motion = true;
}

/* Reuse the five-level thumbnail pyramid workspace for motion detection after collapse. */
#if defined(__clang__)
__attribute__((minsize))
#endif
static int mertens_fuse_small_rgb(uint8_t *const in_rgb[3],
                                  uint32_t w, uint32_t h,
                                  const s9_align_offset_t shifts_th[3],
                                  const uint16_t exp_lut[256],
                                  const s9_alloc_t *alloc,
                                  uint8_t *out_rgb,
                                  coarse_mertens_field_t *out_coarse, float deghost) {
    uint32_t lw[MERTENS_PYR_LEVELS], lh[MERTENS_PYR_LEVELS], loff[MERTENS_PYR_LEVELS];
    uint32_t total_px = 0u;
    lw[0] = w; lh[0] = h;
    for (int l = 0; l < MERTENS_PYR_LEVELS; ++l) {
        if (l > 0) {
            lw[l] = (lw[l - 1] + 1u) >> 1;
            lh[l] = (lh[l - 1] + 1u) >> 1;
            if (lw[l] < 2u) lw[l] = 2u;
            if (lh[l] < 2u) lh[l] = 2u;
        }
        loff[l] = total_px;
        total_px += lw[l] * lh[l];
    }

    /* Fixed-point Q4/u8 pyramid workspace (~210 KiB total instead of 590 KiB float!) */
    uint8_t *w_pyr[3] = {NULL, NULL, NULL};
    int16_t *i_pyr    = (int16_t *)s9_malloc(alloc, total_px * sizeof(int16_t));
    int16_t *out_pyr  = (int16_t *)s9_malloc(alloc, total_px * sizeof(int16_t));
    int16_t *up_tmp   = (int16_t *)s9_malloc(alloc, w * h * sizeof(int16_t));
    for (int k = 0; k < 3; ++k) {
        w_pyr[k] = (uint8_t *)s9_malloc(alloc, total_px);
    }
    if (!i_pyr || !out_pyr || !up_tmp || !w_pyr[0] || !w_pyr[1] || !w_pyr[2]) {
        for (int k = 0; k < 3; ++k) s9_free(alloc, w_pyr[k]);
        s9_free(alloc, i_pyr);
        s9_free(alloc, out_pyr);
        s9_free(alloc, up_tmp);
        return S9_ERR_OOM;
    }

    /* 1) Compute normalized Mertens weights [0..255] at level 0 and build Gaussian weight pyramids */
    for (uint32_t y = 0u; y < h; ++y) {
        for (uint32_t x = 0u; x < w; ++x) {
            uint32_t ws[3];
            uint32_t wsum = 0u;
            for (int k = 0; k < 3; ++k) {
                int32_t sx = (int32_t)x + shifts_th[k].dx;
                int32_t sy = (int32_t)y + shifts_th[k].dy;
                if (sx < 0) sx = 0; else if (sx >= (int32_t)w) sx = (int32_t)w - 1;
                if (sy < 0) sy = 0; else if (sy >= (int32_t)h) sy = (int32_t)h - 1;
                const uint8_t *p = in_rgb[k] + ((uint32_t)sy * w + (uint32_t)sx) * 3u;
                int32_t sxm = (sx > 0) ? sx - 1 : 0, sxp = (sx + 1 < (int32_t)w) ? sx + 1 : (int32_t)w - 1;
                int32_t sym = (sy > 0) ? sy - 1 : 0, syp = (sy + 1 < (int32_t)h) ? sy + 1 : (int32_t)h - 1;
                int32_t gc  = (int32_t)p[1];
                int32_t gl  = (int32_t)in_rgb[k][((uint32_t)sy  * w + (uint32_t)sxm) * 3u + 1u];
                int32_t gr  = (int32_t)in_rgb[k][((uint32_t)sy  * w + (uint32_t)sxp) * 3u + 1u];
                int32_t gu  = (int32_t)in_rgb[k][((uint32_t)sym * w + (uint32_t)sx)  * 3u + 1u];
                int32_t gd  = (int32_t)in_rgb[k][((uint32_t)syp * w + (uint32_t)sx)  * 3u + 1u];
                int32_t lap = 4 * gc - gl - gr - gu - gd;
                if (lap < 0) lap = -lap;
                ws[k] = mertens_pixel_weight_q12(p[0], p[1], p[2], lap, (k == 0), exp_lut);
                wsum += ws[k];
            }
            if (wsum == 0u) wsum = 1u;
            uint8_t w1 = (uint8_t)((ws[1] * 255u + (wsum >> 1)) / wsum);
            uint8_t w2 = (uint8_t)((ws[2] * 255u + (wsum >> 1)) / wsum);
            uint8_t w0 = (uint8_t)(255u - ((uint32_t)w1 + (uint32_t)w2 <= 255u ? (w1 + w2) : 255u));
            w_pyr[0][y * w + x] = w0;
            w_pyr[1][y * w + x] = w1;
            w_pyr[2][y * w + x] = w2;
        }
    }

    for (int k = 0; k < 3; ++k) {
        for (int l = 1; l < MERTENS_PYR_LEVELS; ++l) {
            pyr_downsample_u8(w_pyr[k] + loff[l - 1], lw[l - 1], lh[l - 1],
                              w_pyr[k] + loff[l],     lw[l],     lh[l]);
        }
    }
    /* Renormalize each pyramid level so w0+w1+w2 == 255 everywhere */
    for (uint32_t i = 0u; i < total_px; ++i) {
        uint32_t s = (uint32_t)w_pyr[0][i] + (uint32_t)w_pyr[1][i] + (uint32_t)w_pyr[2][i];
        if (s == 0u) {
            w_pyr[0][i] = 255u;
        } else if (s != 255u) {
            uint8_t w1 = (uint8_t)((w_pyr[1][i] * 255u + (s >> 1)) / s);
            uint8_t w2 = (uint8_t)((w_pyr[2][i] * 255u + (s >> 1)) / s);
            w_pyr[1][i] = w1;
            w_pyr[2][i] = w2;
            w_pyr[0][i] = (uint8_t)(255u - ((uint32_t)w1 + (uint32_t)w2 <= 255u ? (w1 + w2) : 255u));
        }
    }

    if (out_coarse) {
        export_coarse_field(w_pyr, lw, lh, loff, (uint8_t *)up_tmp, out_coarse);
    }

    /* 2) Q4 fixed-point Laplacian pyramid per RGB channel, weighted blend, and collapse */
    for (int ch_idx = 0; ch_idx < 3; ++ch_idx) {
        memset(out_pyr, 0, total_px * sizeof(int16_t));
        for (int k = 0; k < 3; ++k) {
            for (uint32_t y = 0u; y < h; ++y) {
                int32_t sy = (int32_t)y + shifts_th[k].dy;
                if (sy < 0) sy = 0; else if (sy >= (int32_t)h) sy = (int32_t)h - 1;
                for (uint32_t x = 0u; x < w; ++x) {
                    int32_t sx = (int32_t)x + shifts_th[k].dx;
                    if (sx < 0) sx = 0; else if (sx >= (int32_t)w) sx = (int32_t)w - 1;
                    i_pyr[y * w + x] = (int16_t)((int32_t)in_rgb[k][((uint32_t)sy * w + (uint32_t)sx) * 3u + (uint32_t)ch_idx] << 4);
                }
            }
            for (int l = 1; l < MERTENS_PYR_LEVELS; ++l) {
                pyr_downsample_i16(i_pyr + loff[l - 1], lw[l - 1], lh[l - 1],
                                   i_pyr + loff[l],     lw[l],     lh[l]);
            }
            for (int l = 0; l < MERTENS_PYR_LEVELS - 1; ++l) {
                pyr_upsample_i16(i_pyr + loff[l + 1], lw[l + 1], lh[l + 1], up_tmp, lw[l], lh[l]);
                int16_t *cur = i_pyr + loff[l];
                uint32_t n = lw[l] * lh[l];
                for (uint32_t i = 0u; i < n; ++i) cur[i] = (int16_t)(cur[i] - up_tmp[i]);
            }
            for (uint32_t i = 0u; i < total_px; ++i) {
                int32_t add = ((int32_t)w_pyr[k][i] * (int32_t)i_pyr[i] + 127) / 255;
                out_pyr[i] = (int16_t)(out_pyr[i] + add);
            }
        }
        for (int l = MERTENS_PYR_LEVELS - 2; l >= 0; --l) {
            pyr_upsample_i16(out_pyr + loff[l + 1], lw[l + 1], lh[l + 1], up_tmp, lw[l], lh[l]);
            int16_t *cur = out_pyr + loff[l];
            uint32_t n = lw[l] * lh[l];
            for (uint32_t i = 0u; i < n; ++i) cur[i] = (int16_t)(cur[i] + up_tmp[i]);
        }
        for (uint32_t i = 0u; i < w * h; ++i) {
            out_rgb[i * 3u + (uint32_t)ch_idx] = clamp_u8(((int32_t)out_pyr[i] + 8) >> 4);
        }
    }

    if (deghost > 0.01f && out_coarse && out_coarse->valid && w * h >= 512u) {
        detect_motion(in_rgb, w, h, shifts_th, deghost >= 1.5f ? 18 : 28,
                      out_coarse, (uint16_t *)i_pyr, w_pyr[0]);
        for (uint32_t y = 0; y < h; ++y) {
            for (uint32_t x = 0; x < w; ++x) {
                uint32_t i = (y * out_coarse->h / h) * out_coarse->w + x * out_coarse->w / w;
                unsigned a = out_coarse->weights[0][i];
                if (!a) continue;
                for (unsigned c = 0; c < 3; ++c) {
                    uint32_t j = (y * w + x) * 3 + c;
                    out_rgb[j] = (uint8_t)((a * in_rgb[0][j] + (255 - a) * out_rgb[j] + 127) / 255);
                }
            }
        }
    }
    for (int k = 0; k < 3; ++k) s9_free(alloc, w_pyr[k]);
    s9_free(alloc, i_pyr);
    s9_free(alloc, out_pyr);
    s9_free(alloc, up_tmp);
    return S9_OK;
}

typedef struct fixed_mem_sink {
    uint8_t *dst;
    size_t   cap;
    size_t   len;
    bool     overflow;
} fixed_mem_sink_t;

static size_t fixed_sink_write(void *ctx, const void *buf, size_t size) {
    fixed_mem_sink_t *s = (fixed_mem_sink_t *)ctx;
    if (s->overflow || s->len + size > s->cap) {
        s->overflow = true;
        return 0u;
    }
    memcpy(s->dst + s->len, buf, size);
    s->len += size;
    return size;
}

static size_t encode_rgb_to_mem_jpeg(const uint8_t *rgb, uint32_t w, uint32_t h,
                                     uint8_t quality, const s9_alloc_t *alloc,
                                     uint8_t *dst_buf, size_t dst_cap) {
    fixed_mem_sink_t sink = { dst_buf, dst_cap, 0u, false };
    s9_io_t mio;
    memset(&mio, 0, sizeof(mio));
    mio.ctx = &sink;
    mio.write = fixed_sink_write;

    jpeg_stream_enc_t *enc = (jpeg_stream_enc_t *)s9_malloc(alloc, sizeof(*enc));
    uint32_t pw = (w + 15u) & ~15u;
    uint8_t *sbuf = (uint8_t *)s9_malloc(alloc, 16u * pw);
    if (!enc || !sbuf) {
        s9_free(alloc, enc);
        s9_free(alloc, sbuf);
        return 0u;
    }
    memset(enc, 0, sizeof(*enc));
    enc->io = &mio;
    jpeg_enc_init_tables(enc, quality);
    enc_put_byte(enc, 0xFFu);
    enc_put_byte(enc, 0xD8u);
    jpeg_enc_write_frame_headers(enc, w, h);

    yuv422_strip8_t st = { sbuf, pw };
    uint32_t mcu_rows = (h + 7u) >> 3;
    uint32_t mcu_cols = pw >> 4;
    for (uint32_t mr = 0u; mr < mcu_rows; ++mr) {
        for (uint32_t r = 0u; r < 8u; ++r) {
            uint32_t sy = mr * 8u + r;
            if (sy >= h) sy = h - 1u;
            const uint8_t *srow = rgb + sy * w * 3u;
            uint8_t *yp  = strip_y(&st, r);
            uint8_t *cbp = strip_cb(&st, r);
            uint8_t *crp = strip_cr(&st, r);
            for (uint32_t x = 0u; x < pw; x += 2u) {
                uint32_t sx0 = (x < w) ? x : (w - 1u);
                uint32_t sx1 = (x + 1u < w) ? (x + 1u) : (w - 1u);
                uint8_t y0, cb0, cr0, y1, cb1, cr1;
                rgb_to_ycbcr(srow[sx0 * 3u], srow[sx0 * 3u + 1u], srow[sx0 * 3u + 2u], &y0, &cb0, &cr0);
                rgb_to_ycbcr(srow[sx1 * 3u], srow[sx1 * 3u + 1u], srow[sx1 * 3u + 2u], &y1, &cb1, &cr1);
                yp[x] = y0; yp[x + 1u] = y1;
                cbp[x >> 1] = (uint8_t)(((uint32_t)cb0 + (uint32_t)cb1 + 1u) >> 1);
                crp[x >> 1] = (uint8_t)(((uint32_t)cr0 + (uint32_t)cr1 + 1u) >> 1);
            }
        }
        for (uint32_t mc = 0u; mc < mcu_cols; ++mc) {
            uint32_t x0 = mc * 16u;
            enc_block_8x8(enc, strip_y(&st, 0u) + x0,       pw, 0, 0);
            enc_block_8x8(enc, strip_y(&st, 0u) + x0 + 8u,  pw, 0, 0);
            enc_block_8x8(enc, strip_cb(&st, 0u) + (x0 >> 1), pw >> 1, 1, 1);
            enc_block_8x8(enc, strip_cr(&st, 0u) + (x0 >> 1), pw >> 1, 2, 1);
        }
    }
    jpeg_enc_finish(enc);

    size_t written = (!enc->failed && !sink.overflow) ? sink.len : 0u;
    s9_free(alloc, enc);
    s9_free(alloc, sbuf);
    return written;
}

/* ---------------- Streaming Full-Resolution Guided Mertens Engine ---------------- */

static S9_JPEG_NOINLINE uint32_t sample_coarse_weights(const coarse_mertens_field_t *cf,
                                         uint32_t x, uint32_t y,
                                         uint32_t full_w, uint32_t full_h,
                                         uint32_t out_w[3]) {
    if (!cf || !cf->valid || cf->w < 2u || cf->h < 2u) {
        out_w[0] = 115u; out_w[1] = 70u; out_w[2] = 70u;
        return 0;
    }
    /* Fixed-point Q8 bilinear interpolation across coarse [cw x ch] grid */
    uint32_t gx_q8 = (uint32_t)(((uint64_t)x * (uint64_t)(cf->w - 1u) * 256ull) / (uint64_t)(full_w > 1u ? full_w - 1u : 1u));
    uint32_t gy_q8 = (uint32_t)(((uint64_t)y * (uint64_t)(cf->h - 1u) * 256ull) / (uint64_t)(full_h > 1u ? full_h - 1u : 1u));
    uint32_t x0 = gx_q8 >> 8, fx = gx_q8 & 0xFFu;
    uint32_t y0 = gy_q8 >> 8, fy = gy_q8 & 0xFFu;
    uint32_t x1 = (x0 + 1u < cf->w) ? (x0 + 1u) : x0;
    uint32_t y1 = (y0 + 1u < cf->h) ? (y0 + 1u) : y0;

    uint32_t i00 = y0 * cf->w + x0, i01 = y0 * cf->w + x1;
    uint32_t i10 = y1 * cf->w + x0, i11 = y1 * cf->w + x1;
    for (int k = 0; k < 3; ++k) {
        uint32_t top = cf->weights[k][i00] * (256u - fx) + cf->weights[k][i01] * fx;
        uint32_t bot = cf->weights[k][i10] * (256u - fx) + cf->weights[k][i11] * fx;
        out_w[k] = (top * (256u - fy) + bot * fy + 32768u) >> 16;
    }
    if (!cf->motion) return 0;
    uint32_t motion = out_w[0];
    out_w[0] = out_w[1] + out_w[2] < 255 ? 255 - out_w[1] - out_w[2] : 0;
    return motion;
}

typedef struct aligned_dec_stream {
    jpeg_stream_dec_t dec;
    int32_t  dx;
    int32_t  dy;
} aligned_dec_stream_t;

/* Normalize a coarse corner triplet to Q8 weights summing to exactly 256 (w0 = 256 - w1 - w2). */
static inline void norm_corner_q8(const uint32_t g[3], uint32_t *out_w1, uint32_t *out_w2) {
    uint32_t sum = g[0] + g[1] + g[2];
    if (sum == 0u) { *out_w1 = 0u; *out_w2 = 0u; return; }
    uint32_t w1 = (g[1] * 256u + (sum >> 1)) / sum;
    uint32_t w2 = (g[2] * 256u + (sum >> 1)) / sum;
    if (w1 + w2 > 256u) {
        if (w1 >= w2) w1 = 256u - w2;
        else          w2 = 256u - w1;
    }
    *out_w1 = w1;
    *out_w2 = w2;
}

#if S9_JPEG_NEON && defined(__aarch64__)
static inline float32x4_t jpeg_fast_rcp_f32(float32x4_t den) {
    float32x4_t r = vrecpeq_f32(den);
    return vmulq_f32(vrecpsq_f32(den, r), r);
}

static inline void neon_norm3_q8_u16(uint16x8_t w0, uint16x8_t w1, uint16x8_t w2,
                                     uint16x8_t *o0, uint16x8_t *o1, uint16x8_t *o2) {
    uint16x8_t sum = vmaxq_u16(vaddq_u16(vaddq_u16(w0, w1), w2), vdupq_n_u16(1u));
    float32x4_t f256 = vdupq_n_f32(256.0f);
    float32x4_t inv_lo = vmulq_f32(f256, jpeg_fast_rcp_f32(vcvtq_f32_u32(vmovl_u16(vget_low_u16(sum)))));
    float32x4_t inv_hi = vmulq_f32(f256, jpeg_fast_rcp_f32(vcvtq_f32_u32(vmovl_high_u16(sum))));
    uint16x8_t q1 = vcombine_u16(
        vmovn_u32(vcvtnq_u32_f32(vmulq_f32(vcvtq_f32_u32(vmovl_u16(vget_low_u16(w1))), inv_lo))),
        vmovn_u32(vcvtnq_u32_f32(vmulq_f32(vcvtq_f32_u32(vmovl_high_u16(w1)), inv_hi))));
    uint16x8_t q2 = vcombine_u16(
        vmovn_u32(vcvtnq_u32_f32(vmulq_f32(vcvtq_f32_u32(vmovl_u16(vget_low_u16(w2))), inv_lo))),
        vmovn_u32(vcvtnq_u32_f32(vmulq_f32(vcvtq_f32_u32(vmovl_high_u16(w2)), inv_hi))));
    uint16x8_t v256 = vdupq_n_u16(256u);
    q1 = vminq_u16(q1, v256);
    q2 = vminq_u16(q2, vqsubq_u16(v256, q1));
    *o1 = q1;
    *o2 = q2;
    *o0 = vqsubq_u16(v256, vaddq_u16(q1, q2));
}

static S9_JPEG_NOINLINE void fuse_mcu_16x8_neon_interior(const yuv422_strip8_t s[3],
                                                         const int32_t dxs[3],
                                                         uint32_t x_base,
                                                         const uint32_t gw_tl[3],
                                                         const uint32_t gw_tr[3],
                                                         const uint32_t gw_bl[3],
                                                         const uint32_t gw_br[3],
                                                         int32_t deghost_thr,
                                                         const uint8_t (*exp_luma)[64],
                                                         const mertens_luts_t *luts,
                                                         uint8_t *out_y,
                                                         uint8_t *out_cb,
                                                         uint8_t *out_cr) {
    static const uint16_t k_fx[2][8] = {
        {  16u,  16u,  48u,  48u,  80u,  80u, 112u, 112u },
        { 144u, 144u, 176u, 176u, 208u, 208u, 240u, 240u }
    };
    const uint8x16x4_t v_exp64 = vld1q_u8_x4(luts->exp_q8_64);
    const bool do_dg = (deghost_thr < 500);
    const bool do_lum_dg = (do_dg && exp_luma != NULL);
    const uint8x16x4_t v_el1 = do_lum_dg ? vld1q_u8_x4(exp_luma[0]) : v_exp64;
    const uint8x16x4_t v_el2 = do_lum_dg ? vld1q_u8_x4(exp_luma[1]) : v_exp64;
    const uint8_t lum_thr_u8 = (uint8_t)((deghost_thr + 6 < 250) ? (deghost_thr + 6) : 250);
    const uint32_t sx_row[3] = {
        (uint32_t)((int32_t)x_base + dxs[0]),
        (uint32_t)((int32_t)x_base + dxs[1]),
        (uint32_t)((int32_t)x_base + dxs[2])
    };
    const int16_t dg_lim_s = (int16_t)(deghost_thr * 2);
    const uint16x8_t v_256 = vdupq_n_u16(256u);

    uint32_t tl1, tl2, tr1, tr2, bl1, bl2, br1, br2;
    norm_corner_q8(gw_tl, &tl1, &tl2);
    norm_corner_q8(gw_tr, &tr1, &tr2);
    norm_corner_q8(gw_bl, &bl1, &bl2);
    norm_corner_q8(gw_br, &br1, &br2);

    for (uint32_t r = 0u; r < 8u; ++r) {
        uint32_t ru = (r > 0u) ? (r - 1u) : 0u;
        uint32_t rd = (r < 7u) ? (r + 1u) : 7u;
        uint32_t fy  = r * 32u + 16u;
        uint32_t ify = 256u - fy;

        uint16_t gl1 = (uint16_t)((tl1 * ify + bl1 * fy + 128u) >> 8);
        uint16_t gr1 = (uint16_t)((tr1 * ify + br1 * fy + 128u) >> 8);
        uint16_t gl2 = (uint16_t)((tl2 * ify + bl2 * fy + 128u) >> 8);
        uint16_t gr2 = (uint16_t)((tr2 * ify + br2 * fy + 128u) >> 8);

        for (uint32_t half = 0u; half < 2u; ++half) {
            uint32_t xoff = half * 8u;
            uint32_t coff = half * 4u;
            uint16x8_t yb0 = vdupq_n_u16(0u), yb1 = vdupq_n_u16(0u), yb2 = vdupq_n_u16(0u);
            int16x8_t  yd0 = vdupq_n_s16(0),  yd1 = vdupq_n_s16(0),  yd2 = vdupq_n_s16(0);
            uint16x8_t lw0 = vdupq_n_u16(1u), lw1 = vdupq_n_u16(1u), lw2 = vdupq_n_u16(1u);
            uint16x8_t gm1 = vdupq_n_u16(0u), gm2 = vdupq_n_u16(0u);
            int16x8_t rg0 = vdupq_n_s16(0), bg0 = vdupq_n_s16(0);
            uint16x8_t y0_ok = vdupq_n_u16(0u);
            uint8x8_t y0_idx = vdup_n_u8(0u), y0_lum_ok = vdup_n_u8(0u);
            uint16x4_t cb_u16[3], cr_u16[3];

            #pragma clang loop unroll(disable)
            for (int k = 0; k < 3; ++k) {
                const uint8_t *yr  = strip_y(&s[k], r)  + sx_row[k] + xoff;
                const uint8_t *yru = strip_y(&s[k], ru) + sx_row[k] + xoff;
                const uint8_t *yrd = strip_y(&s[k], rd) + sx_row[k] + xoff;
                const uint8_t *cbp = strip_cb(&s[k], r) + (sx_row[k] >> 1) + coff;
                const uint8_t *crp = strip_cr(&s[k], r) + (sx_row[k] >> 1) + coff;

                uint32_t cb4_raw, cr4_raw;
                __builtin_memcpy(&cb4_raw, cbp, 4u);
                __builtin_memcpy(&cr4_raw, crp, 4u);
                uint16x4_t cb4 = vget_low_u16(vmovl_u8(vreinterpret_u8_u32(vdup_n_u32(cb4_raw))));
                uint16x4_t cr4 = vget_low_u16(vmovl_u8(vreinterpret_u8_u32(vdup_n_u32(cr4_raw))));
                cb_u16[k] = cb4;
                cr_u16[k] = cr4;

                int16x4_t dcb4 = vsub_s16(vreinterpret_s16_u16(cb4), vdup_n_s16(128));
                int16x4_t dcr4 = vsub_s16(vreinterpret_s16_u16(cr4), vdup_n_s16(128));
                int16x4_t dr4  = vrshr_n_s16(vmul_n_s16(dcr4, 90), 6);
                int16x4_t dg4  = vneg_s16(vrshr_n_s16(vmla_n_s16(vmul_n_s16(dcb4, 22), dcr4, 46), 6));
                int16x4_t db4  = vrshr_n_s16(vmul_n_s16(dcb4, 113), 6);
                int16x8_t dr_h = vcombine_s16(vzip1_s16(dr4, dr4), vzip2_s16(dr4, dr4));
                int16x8_t dg_h = vcombine_s16(vzip1_s16(dg4, dg4), vzip2_s16(dg4, dg4));
                int16x8_t db_h = vcombine_s16(vzip1_s16(db4, db4), vzip2_s16(db4, db4));

                uint8x8_t yv8 = vld1_u8(yr);
                uint16x8_t nb = vaddq_u16(vaddl_u8(vld1_u8(yr - 1), vld1_u8(yr + 1)),
                                          vaddl_u8(vld1_u8(yru),    vld1_u8(yrd)));
                uint16x8_t y16 = vmovl_u8(yv8);
                uint16x8_t y4  = vshlq_n_u16(y16, 2);
                uint16x8_t ybk = vrshrq_n_u16(vaddq_u16(y4, nb), 3);
                int16x8_t  ydk = vsubq_s16(vreinterpretq_s16_u16(y16), vreinterpretq_s16_u16(ybk));
                uint16x8_t con = vaddq_u16(vminq_u16(vabdq_u16(y4, nb), vdupq_n_u16(255u)), vdupq_n_u16(24u));

                int16x8_t ys16 = vreinterpretq_s16_u16(y16);
                uint8x8_t rk8 = vqmovun_s16(vaddq_s16(ys16, dr_h));
                uint8x8_t gk8 = vqmovun_s16(vaddq_s16(ys16, dg_h));
                uint8x8_t bk8 = vqmovun_s16(vaddq_s16(ys16, db_h));

                uint8x8_t sat8 = vsub_u8(vmax_u8(rk8, vmax_u8(gk8, bk8)),
                                         vmin_u8(rk8, vmin_u8(gk8, bk8)));
                uint16x8_t sat = vaddw_u8(vdupq_n_u16(28u), sat8);

                uint8x8_t er8 = vqtbl4_u8(v_exp64, vshr_n_u8(rk8, 2));
                uint8x8_t eg8 = vqtbl4_u8(v_exp64, vshr_n_u8(gk8, 2));
                uint8x8_t eb8 = vqtbl4_u8(v_exp64, vshr_n_u8(bk8, 2));
                uint16x8_t egb  = vshrq_n_u16(vmull_u8(er8, eg8), 8);
                uint16x8_t ergb = vmaxq_u16(vshrq_n_u16(vmull_u8(vmovn_u16(egb), eb8), 6), vdupq_n_u16(1u));

                /* 8-wide 16-bit Mertens weight: cs in [168..19668], ergb<<4 in [16..16384] -> w in [1..9834] */
                int16x8_t cs_s16 = vreinterpretq_s16_u16(vmulq_u16(vshrq_n_u16(con, 1), vshrq_n_u16(sat, 1)));
                int16x8_t w_s16  = vqrdmulhq_s16(cs_s16, vreinterpretq_s16_u16(vshlq_n_u16(ergb, 4)));
                uint16x8_t wk    = vmaxq_u16(vreinterpretq_u16_s16(w_s16), vdupq_n_u16(1u));

                if (k == 0) {
                    /* 1.21875x anchor bias (312/256 = 1 + 7/32) */
                    wk = vaddq_u16(wk, vreinterpretq_u16_s16(vqrdmulhq_n_s16(vreinterpretq_s16_u16(wk), 7168)));
                    if (do_dg) {
                        rg0 = vreinterpretq_s16_u16(vsubl_u8(rk8, gk8));
                        bg0 = vreinterpretq_s16_u16(vsubl_u8(bk8, gk8));
                        y0_ok = vandq_u16(vcgeq_u16(y16, vdupq_n_u16(14u)),
                                          vcleq_u16(y16, vdupq_n_u16(242u)));
                        if (do_lum_dg) {
                            y0_idx = vshr_n_u8(yv8, 2);
                            y0_lum_ok = vand_u8(vcge_u8(yv8, vdup_n_u8(18u)),
                                                vcle_u8(yv8, vdup_n_u8(236u)));
                        }
                    }
                    yb0 = ybk; yd0 = ydk; lw0 = wk;
                } else {
                    uint16x8_t gm = vdupq_n_u16(0u);
                    if (do_dg) {
                        int16x8_t rgk = vreinterpretq_s16_u16(vsubl_u8(rk8, gk8));
                        int16x8_t bgk = vreinterpretq_s16_u16(vsubl_u8(bk8, gk8));
                        int16x8_t dchr = vaddq_s16(vabdq_s16(rgk, rg0), vabdq_s16(bgk, bg0));
                        gm = vandq_u16(y0_ok, vcgtq_s16(dchr, vdupq_n_s16(dg_lim_s)));
                        if (do_lum_dg) {
                            uint8x8_t ey = vqtbl4_u8((k == 1) ? v_el1 : v_el2, y0_idx);
                            uint8x8_t ey_ok = vand_u8(y0_lum_ok,
                                                      vand_u8(vcge_u8(ey, vdup_n_u8(18u)),
                                                              vcle_u8(ey, vdup_n_u8(236u))));
                            uint8x8_t lm8 = vand_u8(ey_ok, vcgt_u8(vabd_u8(yv8, ey), vdup_n_u8(lum_thr_u8)));
                            gm = vorrq_u16(gm, vreinterpretq_u16_s16(vmovl_s8(vreinterpret_s8_u8(lm8))));
                        }
                        wk = vbslq_u16(gm, vdupq_n_u16(1u), wk);
                    }
                    if (k == 1) {
                        yb1 = ybk; yd1 = ydk; lw1 = wk; gm1 = gm;
                    } else {
                        yb2 = ybk; yd2 = ydk; lw2 = wk; gm2 = gm;
                    }
                }
            }

            uint16x8_t nw0, nw1, nw2;
            neon_norm3_q8_u16(lw0, lw1, lw2, &nw0, &nw1, &nw2);

            uint16x8_t v_fx  = vld1q_u16(k_fx[half]);
            uint16x8_t v_ifx = vsubq_u16(v_256, v_fx);
            uint16x8_t g1 = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(v_ifx, gl1), v_fx, gr1), 8);
            uint16x8_t g2 = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(v_ifx, gl2), v_fx, gr2), 8);
            uint16x8_t g0 = vqsubq_u16(v_256, vaddq_u16(g1, g2));

            uint16x8_t bw0, bw1, bw2;
            if (do_dg && vmaxvq_u16(vorrq_u16(gm1, gm2)) != 0u) {
                g1 = vbslq_u16(gm1, vdupq_n_u16(1u), g1);
                g2 = vbslq_u16(gm2, vdupq_n_u16(1u), g2);
                bw0 = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(g0, 159u), nw0, 97u), 8);
                bw1 = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(g1, 159u), nw1, 97u), 8);
                bw2 = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(g2, 159u), nw2, 97u), 8);
                neon_norm3_q8_u16(bw0, bw1, bw2, &bw0, &bw1, &bw2);
            } else {
                /* Sum of g_k == 256 and sum of nw_k == 256 -> (159*g + 97*nw)>>8 already sums to 256! */
                bw1 = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(g1, 159u), nw1, 97u), 8);
                bw2 = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(g2, 159u), nw2, 97u), 8);
                bw1 = vminq_u16(bw1, v_256);
                bw2 = vminq_u16(bw2, vqsubq_u16(v_256, bw1));
                bw0 = vqsubq_u16(v_256, vaddq_u16(bw1, bw2));
            }

            /* Pure 8-wide 16-bit base + 1.125x detail luminance blend */
            uint16x8_t base = vrshrq_n_u16(
                vmlaq_u16(vmlaq_u16(vmulq_u16(bw0, yb0), bw1, yb1), bw2, yb2), 8);
            int16x8_t det = vmlaq_s16(
                vmlaq_s16(vmulq_s16(vreinterpretq_s16_u16(vshrq_n_u16(nw0, 1)), yd0),
                          vreinterpretq_s16_u16(vshrq_n_u16(nw1, 1)), yd1),
                vreinterpretq_s16_u16(vshrq_n_u16(nw2, 1)), yd2);
            int16x8_t det_boost = vrshrq_n_s16(vaddq_s16(det, vrshrq_n_s16(det, 3)), 7);
            vst1_u8(out_y + r * 16u + xoff, vqmovun_s16(vaddq_s16(vreinterpretq_s16_u16(base), det_boost)));

            /* Pure 4-wide 16-bit chroma blend (exact sum cw0+cw1+cw2 == 256) */
            uint16x4_t v_256_4 = vdup_n_u16(256u);
            uint16x4_t cw1 = vrshr_n_u16(vpadd_u16(vget_low_u16(bw1), vget_high_u16(bw1)), 1);
            uint16x4_t cw2 = vrshr_n_u16(vpadd_u16(vget_low_u16(bw2), vget_high_u16(bw2)), 1);
            cw2 = vmin_u16(cw2, vqsub_u16(v_256_4, cw1));
            uint16x4_t cw0 = vqsub_u16(v_256_4, vadd_u16(cw1, cw2));
            uint16x4_t scb = vrshr_n_u16(vmla_u16(vmla_u16(vmul_u16(cw0, cb_u16[0]), cw1, cb_u16[1]), cw2, cb_u16[2]), 8);
            uint16x4_t scr = vrshr_n_u16(vmla_u16(vmla_u16(vmul_u16(cw0, cr_u16[0]), cw1, cr_u16[1]), cw2, cr_u16[2]), 8);
            uint8x8_t ocb8 = vqmovn_u16(vcombine_u16(scb, vdup_n_u16(0u)));
            uint8x8_t ocr8 = vqmovn_u16(vcombine_u16(scr, vdup_n_u16(0u)));
            uint32_t cb_out4 = vget_lane_u32(vreinterpret_u32_u8(ocb8), 0);
            uint32_t cr_out4 = vget_lane_u32(vreinterpret_u32_u8(ocr8), 0);
            __builtin_memcpy(out_cb + r * 8u + coff, &cb_out4, 4u);
            __builtin_memcpy(out_cr + r * 8u + coff, &cr_out4, 4u);
        }
    }
}
#endif

#if S9_JPEG_NEON && defined(__aarch64__)
/* Pure-integer NEON coarse-guided fusion kernel for Fast Fuse mode (~7x faster than full Mertens). */
static S9_JPEG_NOINLINE void fuse_mcu_16x8_neon_fast(const yuv422_strip8_t s[3],
                                                     const int32_t dxs[3],
                                                     uint32_t x_base,
                                                     const uint32_t gw_tl[3],
                                                     const uint32_t gw_tr[3],
                                                     const uint32_t gw_bl[3],
                                                     const uint32_t gw_br[3],
                                                     int32_t deghost_thr,
                                                     const uint8_t (*exp_luma)[64],
                                                     uint8_t *out_y,
                                                     uint8_t *out_cb,
                                                     uint8_t *out_cr) {
    static const uint16_t k_fx_lo[8]  = {  8, 24, 40, 56, 72, 88, 104, 120 };
    static const uint16_t k_fx_hi[8]  = { 136, 152, 168, 184, 200, 216, 232, 248 };
    const uint16x8_t v_fx_lo  = vld1q_u16(k_fx_lo);
    const uint16x8_t v_fx_hi  = vld1q_u16(k_fx_hi);
    const uint16x8_t v_ifx_lo = vsubq_u16(vdupq_n_u16(256u), v_fx_lo);
    const uint16x8_t v_ifx_hi = vsubq_u16(vdupq_n_u16(256u), v_fx_hi);
    const uint16x8_t v_256    = vdupq_n_u16(256u);

    uint32_t tl1, tl2, tr1, tr2, bl1, bl2, br1, br2;
    norm_corner_q8(gw_tl, &tl1, &tl2);
    norm_corner_q8(gw_tr, &tr1, &tr2);
    norm_corner_q8(gw_bl, &bl1, &bl2);
    norm_corner_q8(gw_br, &br1, &br2);

    const bool do_lum_dg = (deghost_thr < 500 && exp_luma != NULL);
    uint8x16x4_t v_el1, v_el2;
    if (do_lum_dg) {
        v_el1 = vld1q_u8_x4(exp_luma[0]);
        v_el2 = vld1q_u8_x4(exp_luma[1]);
    }
    const uint8_t lum_thr_u8 = (uint8_t)((deghost_thr + 6 < 250) ? (deghost_thr + 6) : 250);

    const uint32_t sx0 = (uint32_t)((int32_t)x_base + dxs[0]);
    const uint32_t sx1 = (uint32_t)((int32_t)x_base + dxs[1]);
    const uint32_t sx2 = (uint32_t)((int32_t)x_base + dxs[2]);
    const uint32_t cx0 = sx0 >> 1, cx1 = sx1 >> 1, cx2 = sx2 >> 1;

    for (uint32_t r = 0u; r < 8u; ++r) {
        uint32_t fy  = r * 32u + 16u;
        uint32_t ify = 256u - fy;
        uint16_t l1 = (uint16_t)((tl1 * ify + bl1 * fy + 128u) >> 8);
        uint16_t r1 = (uint16_t)((tr1 * ify + br1 * fy + 128u) >> 8);
        uint16_t l2 = (uint16_t)((tl2 * ify + bl2 * fy + 128u) >> 8);
        uint16_t r2 = (uint16_t)((tr2 * ify + br2 * fy + 128u) >> 8);

        uint16x8_t w1_lo = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(v_ifx_lo, l1), v_fx_lo, r1), 8);
        uint16x8_t w1_hi = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(v_ifx_hi, l1), v_fx_hi, r1), 8);
        uint16x8_t w2_lo = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(v_ifx_lo, l2), v_fx_lo, r2), 8);
        uint16x8_t w2_hi = vrshrq_n_u16(vmlaq_n_u16(vmulq_n_u16(v_ifx_hi, l2), v_fx_hi, r2), 8);
        w2_lo = vminq_u16(w2_lo, vqsubq_u16(v_256, w1_lo));
        w2_hi = vminq_u16(w2_hi, vqsubq_u16(v_256, w1_hi));
        uint16x8_t w0_lo = vqsubq_u16(v_256, vaddq_u16(w1_lo, w2_lo));
        uint16x8_t w0_hi = vqsubq_u16(v_256, vaddq_u16(w1_hi, w2_hi));

        uint8x16_t y0 = vld1q_u8(strip_y(&s[0], r) + sx0);
        uint8x16_t y1 = vld1q_u8(strip_y(&s[1], r) + sx1);
        uint8x16_t y2 = vld1q_u8(strip_y(&s[2], r) + sx2);

        if (do_lum_dg) {
            uint8x16_t idx   = vshrq_n_u8(y0, 2);
            uint8x16_t y0_ok = vandq_u8(vcgeq_u8(y0, vdupq_n_u8(18u)), vcleq_u8(y0, vdupq_n_u8(236u)));
            uint8x16_t ey1   = vqtbl4q_u8(v_el1, idx);
            uint8x16_t ey2   = vqtbl4q_u8(v_el2, idx);
            uint8x16_t m1    = vandq_u8(vandq_u8(y0_ok, vandq_u8(vcgeq_u8(ey1, vdupq_n_u8(18u)), vcleq_u8(ey1, vdupq_n_u8(236u)))),
                                        vcgtq_u8(vabdq_u8(y1, ey1), vdupq_n_u8(lum_thr_u8)));
            uint8x16_t m2    = vandq_u8(vandq_u8(y0_ok, vandq_u8(vcgeq_u8(ey2, vdupq_n_u8(18u)), vcleq_u8(ey2, vdupq_n_u8(236u)))),
                                        vcgtq_u8(vabdq_u8(y2, ey2), vdupq_n_u8(lum_thr_u8)));
            uint16x8_t m1_lo = vreinterpretq_u16_s16(vmovl_s8(vreinterpret_s8_u8(vget_low_u8(m1))));
            uint16x8_t m1_hi = vreinterpretq_u16_s16(vmovl_high_s8(vreinterpretq_s8_u8(m1)));
            uint16x8_t m2_lo = vreinterpretq_u16_s16(vmovl_s8(vreinterpret_s8_u8(vget_low_u8(m2))));
            uint16x8_t m2_hi = vreinterpretq_u16_s16(vmovl_high_s8(vreinterpretq_s8_u8(m2)));
            w0_lo = vaddq_u16(w0_lo, vandq_u16(w1_lo, m1_lo));
            w0_hi = vaddq_u16(w0_hi, vandq_u16(w1_hi, m1_hi));
            w1_lo = vbicq_u16(w1_lo, m1_lo);
            w1_hi = vbicq_u16(w1_hi, m1_hi);
            w0_lo = vaddq_u16(w0_lo, vandq_u16(w2_lo, m2_lo));
            w0_hi = vaddq_u16(w0_hi, vandq_u16(w2_hi, m2_hi));
            w2_lo = vbicq_u16(w2_lo, m2_lo);
            w2_hi = vbicq_u16(w2_hi, m2_hi);
        }

        uint16x8_t sy_lo = vmlaq_u16(vmlaq_u16(vmulq_u16(w0_lo, vmovl_u8(vget_low_u8(y0))),
                                               w1_lo, vmovl_u8(vget_low_u8(y1))),
                                     w2_lo, vmovl_u8(vget_low_u8(y2)));
        uint16x8_t sy_hi = vmlaq_u16(vmlaq_u16(vmulq_u16(w0_hi, vmovl_high_u8(y0)),
                                               w1_hi, vmovl_high_u8(y1)),
                                     w2_hi, vmovl_high_u8(y2));
        vst1q_u8(out_y + r * 16u, vcombine_u8(vrshrn_n_u16(sy_lo, 8), vrshrn_n_u16(sy_hi, 8)));

        uint16x8_t cw1 = vrshrq_n_u16(vpaddq_u16(w1_lo, w1_hi), 1);
        uint16x8_t cw2 = vrshrq_n_u16(vpaddq_u16(w2_lo, w2_hi), 1);
        cw2 = vminq_u16(cw2, vqsubq_u16(v_256, cw1));
        uint16x8_t cw0 = vqsubq_u16(v_256, vaddq_u16(cw1, cw2));

        uint16x8_t scb = vmlaq_u16(vmlaq_u16(vmulq_u16(cw0, vmovl_u8(vld1_u8(strip_cb(&s[0], r) + cx0))),
                                             cw1, vmovl_u8(vld1_u8(strip_cb(&s[1], r) + cx1))),
                                   cw2, vmovl_u8(vld1_u8(strip_cb(&s[2], r) + cx2)));
        uint16x8_t scr = vmlaq_u16(vmlaq_u16(vmulq_u16(cw0, vmovl_u8(vld1_u8(strip_cr(&s[0], r) + cx0))),
                                             cw1, vmovl_u8(vld1_u8(strip_cr(&s[1], r) + cx1))),
                                   cw2, vmovl_u8(vld1_u8(strip_cr(&s[2], r) + cx2)));
        vst1_u8(out_cb + r * 8u, vrshrn_n_u16(scb, 8));
        vst1_u8(out_cr + r * 8u, vrshrn_n_u16(scr, 8));
    }
}
#endif

static S9_JPEG_NOINLINE void fuse_mcu_16x8_fast(const yuv422_strip8_t s[3],
                                                const int32_t dxs[3],
                                                uint32_t x_base,
                                                uint32_t w,
                                                const uint32_t gw_tl[3],
                                                const uint32_t gw_tr[3],
                                                const uint32_t gw_bl[3],
                                                const uint32_t gw_br[3],
                                                int32_t deghost_thr,
                                                const uint8_t (*exp_luma)[64],
                                                uint8_t *out_y,
                                                uint8_t *out_cb,
                                                uint8_t *out_cr) {
    bool interior_mcu = ((int32_t)x_base + dxs[0] >= 0 && (int32_t)x_base + 16 + dxs[0] <= (int32_t)w &&
                         (int32_t)x_base + dxs[1] >= 0 && (int32_t)x_base + 16 + dxs[1] <= (int32_t)w &&
                         (int32_t)x_base + dxs[2] >= 0 && (int32_t)x_base + 16 + dxs[2] <= (int32_t)w);
#if S9_JPEG_NEON && defined(__aarch64__)
    if (interior_mcu) {
        fuse_mcu_16x8_neon_fast(s, dxs, x_base, gw_tl, gw_tr, gw_bl, gw_br,
                                deghost_thr, exp_luma, out_y, out_cb, out_cr);
        return;
    }
#endif
    uint32_t tl1, tl2, tr1, tr2, bl1, bl2, br1, br2;
    norm_corner_q8(gw_tl, &tl1, &tl2);
    norm_corner_q8(gw_tr, &tr1, &tr2);
    norm_corner_q8(gw_bl, &bl1, &bl2);
    norm_corner_q8(gw_br, &br1, &br2);
    const bool do_lum_dg = (deghost_thr < 500 && exp_luma != NULL);
    const int32_t lum_thr = deghost_thr + 6;

    for (uint32_t r = 0u; r < 8u; ++r) {
        uint32_t fy = r * 32u + 16u, ify = 256u - fy;
        uint32_t l1 = (tl1 * ify + bl1 * fy + 128u) >> 8;
        uint32_t r1 = (tr1 * ify + br1 * fy + 128u) >> 8;
        uint32_t l2 = (tl2 * ify + bl2 * fy + 128u) >> 8;
        uint32_t r2 = (tr2 * ify + br2 * fy + 128u) >> 8;
        const uint8_t *yrs[3] = { strip_y(&s[0], r),  strip_y(&s[1], r),  strip_y(&s[2], r) };
        const uint8_t *cbs[3] = { strip_cb(&s[0], r), strip_cb(&s[1], r), strip_cb(&s[2], r) };
        const uint8_t *crs[3] = { strip_cr(&s[0], r), strip_cr(&s[1], r), strip_cr(&s[2], r) };

        for (uint32_t c = 0u; c < 16u; c += 2u) {
            uint32_t cw0 = 0u, cw1 = 0u, cw2 = 0u;
            uint8_t cbk[3], crk[3];
            int32_t sx_pair[3];
            for (int k = 0; k < 3; ++k) {
                int32_t sx0 = (int32_t)(x_base + c) + dxs[k];
                if (!interior_mcu) {
                    if (sx0 < 0) sx0 = 0; else if (sx0 >= (int32_t)w) sx0 = (int32_t)w - 1;
                }
                sx_pair[k] = sx0;
                uint32_t cx = (uint32_t)sx0 >> 1;
                cbk[k] = cbs[k][cx];
                crk[k] = crs[k][cx];
            }
            for (uint32_t sub = 0u; sub < 2u; ++sub) {
                uint32_t fx = (c + sub) * 16u + 8u, ifx = 256u - fx;
                uint32_t w1 = (l1 * ifx + r1 * fx + 128u) >> 8;
                uint32_t w2 = (l2 * ifx + r2 * fx + 128u) >> 8;
                if (w1 > 256u) w1 = 256u;
                if (w1 + w2 > 256u) w2 = 256u - w1;
                uint32_t w0 = 256u - w1 - w2;
                int32_t sx0 = sx_pair[0] + (int32_t)sub;
                int32_t sx1 = sx_pair[1] + (int32_t)sub;
                int32_t sx2 = sx_pair[2] + (int32_t)sub;
                if (!interior_mcu) {
                    if (sx0 >= (int32_t)w) sx0 = (int32_t)w - 1;
                    if (sx1 >= (int32_t)w) sx1 = (int32_t)w - 1;
                    if (sx2 >= (int32_t)w) sx2 = (int32_t)w - 1;
                }
                uint32_t y0 = yrs[0][sx0], y1 = yrs[1][sx1], y2 = yrs[2][sx2];
                if (do_lum_dg && y0 >= 18u && y0 <= 236u) {
                    uint8_t ey1 = exp_luma[0][y0 >> 2];
                    if (ey1 >= 18u && ey1 <= 236u) {
                        int32_t d = (int32_t)y1 - (int32_t)ey1;
                        if (d < -lum_thr || d > lum_thr) { w0 += w1; w1 = 0u; }
                    }
                    uint8_t ey2 = exp_luma[1][y0 >> 2];
                    if (ey2 >= 18u && ey2 <= 236u) {
                        int32_t d = (int32_t)y2 - (int32_t)ey2;
                        if (d < -lum_thr || d > lum_thr) { w0 += w2; w2 = 0u; }
                    }
                }
                out_y[r * 16u + c + sub] = (uint8_t)((w0 * y0 + w1 * y1 + w2 * y2 + 128u) >> 8);
                cw0 += w0; cw1 += w1; cw2 += w2;
            }
            out_cb[r * 8u + (c >> 1)] = (uint8_t)((cw0 * cbk[0] + cw1 * cbk[1] + cw2 * cbk[2] + 256u) >> 9);
            out_cr[r * 8u + (c >> 1)] = (uint8_t)((cw0 * crk[0] + cw1 * crk[1] + cw2 * crk[2] + 256u) >> 9);
        }
    }
}

static S9_JPEG_NOINLINE void fuse_mcu_16x8(const yuv422_strip8_t s[3],
                                           const int32_t dxs[3],
                                           uint32_t x_base,
                                           uint32_t w,
                                           const uint32_t gw_tl[3],
                                           const uint32_t gw_tr[3],
                                           const uint32_t gw_bl[3],
                                           const uint32_t gw_br[3],
                                           int32_t deghost_thr,
                                           const uint8_t (*exp_luma)[64],
                                           const mertens_luts_t *luts,
                                           uint8_t *out_y,
                                           uint8_t *out_cb,
                                           uint8_t *out_cr) {
    bool interior_mcu = ((int32_t)x_base + dxs[0] >= 1 && (int32_t)x_base + 16 + dxs[0] < (int32_t)w &&
                         (int32_t)x_base + dxs[1] >= 1 && (int32_t)x_base + 16 + dxs[1] < (int32_t)w &&
                         (int32_t)x_base + dxs[2] >= 1 && (int32_t)x_base + 16 + dxs[2] < (int32_t)w);
#if S9_JPEG_NEON && defined(__aarch64__)
    if (interior_mcu) {
        fuse_mcu_16x8_neon_interior(s, dxs, x_base, gw_tl, gw_tr, gw_bl, gw_br,
                                    deghost_thr, exp_luma, luts, out_y, out_cb, out_cr);
        return;
    }
#endif
    const uint16_t *exp_lut   = luts->exp_lut;
    const uint32_t *recip_q16 = luts->recip_q16;
    const uint8_t  *ctbl      = luts->clamp_tbl + 256;

    for (uint32_t r = 0u; r < 8u; ++r) {
        uint32_t ru = (r > 0u) ? (r - 1u) : 0u;
        uint32_t rd = (r < 7u) ? (r + 1u) : 7u;
        uint32_t fy = r * 32u + 16u;

        const uint8_t *yrs[3]  = { strip_y(&s[0], r),  strip_y(&s[1], r),  strip_y(&s[2], r)  };
        const uint8_t *yrus[3] = { strip_y(&s[0], ru), strip_y(&s[1], ru), strip_y(&s[2], ru) };
        const uint8_t *yrds[3] = { strip_y(&s[0], rd), strip_y(&s[1], rd), strip_y(&s[2], rd) };
        const uint8_t *cbs[3]  = { strip_cb(&s[0], r), strip_cb(&s[1], r), strip_cb(&s[2], r) };
        const uint8_t *crs[3]  = { strip_cr(&s[0], r), strip_cr(&s[1], r), strip_cr(&s[2], r) };

        for (uint32_t c = 0u; c < 16u; c += 2u) {
            uint32_t fx = c * 16u + 16u;
            uint32_t gw_base[3];
            for (int k = 0; k < 3; ++k) {
                uint32_t gt = gw_tl[k] * (256u - fx) + gw_tr[k] * fx;
                uint32_t gb = gw_bl[k] * (256u - fx) + gw_br[k] * fx;
                uint32_t g  = (gt * (256u - fy) + gb * fy + 32768u) >> 16;
                gw_base[k] = (g < 1u) ? 1u : g;
            }

            uint8_t cbk[3], crk[3];
            int32_t drk[3], dgk[3], dbk[3];
            int32_t sx_pair[3];
            for (int k = 0; k < 3; ++k) {
                int32_t sx0 = (int32_t)(x_base + c) + dxs[k];
                if (!interior_mcu) {
                    if (sx0 < 0) sx0 = 0;
                    else if (sx0 >= (int32_t)w) sx0 = (int32_t)w - 1;
                }
                sx_pair[k] = sx0;
                uint32_t cx = (uint32_t)sx0 >> 1;
                uint8_t ucb = cbs[k][cx], ucr = crs[k][cx];
                cbk[k] = ucb; crk[k] = ucr;
                drk[k] = luts->cr_to_r[ucr];
                dgk[k] = luts->cb_to_g[ucb] + luts->cr_to_g[ucr];
                dbk[k] = luts->cb_to_b[ucb];
            }

            uint32_t chr_bw[3] = {0u, 0u, 0u};
            for (uint32_t sub = 0u; sub < 2u; ++sub) {
                uint32_t gw[3] = { gw_base[0], gw_base[1], gw_base[2] };
                int32_t yc[3], yblur[3];
                uint8_t rk[3], gk[3], bk[3];
                uint32_t lw[3];

                for (int k = 0; k < 3; ++k) {
                    int32_t sx = sx_pair[k] + (int32_t)sub;
                    int32_t sxm, sxp;
                    if (interior_mcu) {
                        sxm = sx - 1;
                        sxp = sx + 1;
                    } else {
                        if (sx >= (int32_t)w) sx = (int32_t)w - 1;
                        sxm = (sx > 0) ? (sx - 1) : 0;
                        sxp = (sx + 1 < (int32_t)w) ? (sx + 1) : ((int32_t)w - 1);
                    }

                    const uint8_t *yr = yrs[k];
                    int32_t yv = yr[sx];
                    int32_t sum_nb = (int32_t)yr[sxm] + (int32_t)yr[sxp] +
                                     (int32_t)yrus[k][sx] + (int32_t)yrds[k][sx];
                    int32_t yb = (4 * yv + sum_nb + 4) >> 3;
                    int32_t lap = 4 * yv - sum_nb;
                    if (lap < 0) lap = -lap;

                    yc[k] = yv;
                    yblur[k] = yb;
                    rk[k] = ctbl[yv + drk[k]];
                    gk[k] = ctbl[yv + dgk[k]];
                    bk[k] = ctbl[yv + dbk[k]];
                    lw[k] = mertens_pixel_weight_q12(rk[k], gk[k], bk[k], lap, (k == 0), exp_lut);
                }

                if (deghost_thr < 500 && yc[0] >= 14 && yc[0] <= 242) {
                    int32_t rg0 = (int32_t)rk[0] - (int32_t)gk[0];
                    int32_t bg0 = (int32_t)bk[0] - (int32_t)gk[0];
                    int32_t lum_thr = deghost_thr + 6;
                    for (int k = 1; k < 3; ++k) {
                        int32_t dchr = ((int32_t)rk[k] - (int32_t)gk[k]) - rg0;
                        if (dchr < 0) dchr = -dchr;
                        int32_t dchb = ((int32_t)bk[k] - (int32_t)gk[k]) - bg0;
                        if (dchb < 0) dchb = -dchb;
                        bool ghost = (dchr + dchb > deghost_thr * 2);
                        if (!ghost && exp_luma && yc[0] >= 18 && yc[0] <= 236) {
                            uint8_t ey = exp_luma[k - 1][(uint32_t)yc[0] >> 2];
                            if (ey >= 18u && ey <= 236u) {
                                int32_t dl = yc[k] - (int32_t)ey;
                                if (dl < -lum_thr || dl > lum_thr) ghost = true;
                            }
                        }
                        if (ghost) {
                            lw[k] = 1u;
                            gw[k] = 1u;
                        }
                    }
                }

                uint32_t lsum = lw[0] + lw[1] + lw[2];
                int sh = (lsum >= 1024u) ? bit_mag_len(lsum >> 10) : 0;
                uint32_t s_idx = lsum >> sh;
                if (s_idx == 0u) s_idx = 1u;
                uint32_t linv = recip_q16[s_idx];
                uint32_t nw0 = (((lw[0] >> sh) * linv) + 128u) >> 8;
                uint32_t nw1 = (((lw[1] >> sh) * linv) + 128u) >> 8;
                uint32_t nw2 = (nw0 + nw1 < 256u) ? (256u - nw0 - nw1) : 0u;

                uint32_t bw0 = (gw[0] * 159u + nw0 * 97u + 128u) >> 8;
                uint32_t bw1 = (gw[1] * 159u + nw1 * 97u + 128u) >> 8;
                uint32_t bw2 = (gw[2] * 159u + nw2 * 97u + 128u) >> 8;
                uint32_t bsum = bw0 + bw1 + bw2;
                if (bsum == 0u) { bw0 = 256u; bsum = 256u; }
                else if (bsum >= 1024u) { bw0 >>= 1; bw1 >>= 1; bw2 >>= 1; bsum = bw0 + bw1 + bw2; }
                uint32_t binv = recip_q16[bsum];
                uint32_t nbw0 = (bw0 * binv + 128u) >> 8;
                uint32_t nbw1 = (bw1 * binv + 128u) >> 8;
                uint32_t nbw2 = (nbw0 + nbw1 < 256u) ? (256u - nbw0 - nbw1) : 0u;

                int32_t fy_base = ((int32_t)nbw0 * yblur[0] +
                                   (int32_t)nbw1 * yblur[1] +
                                   (int32_t)nbw2 * yblur[2] + 128) >> 8;
                int32_t fy_det  = ((int32_t)nw0 * (yc[0] - yblur[0]) +
                                   (int32_t)nw1 * (yc[1] - yblur[1]) +
                                   (int32_t)nw2 * (yc[2] - yblur[2])) >> 8;
                out_y[r * 16u + c + sub] = ctbl[fy_base + fy_det + (fy_det >> 3)];

                chr_bw[0] += nbw0;
                chr_bw[1] += nbw1;
                chr_bw[2] += nbw2;
            }

            if ((chr_bw[0] | chr_bw[1] | chr_bw[2]) == 0u) chr_bw[0] = 512u;
            out_cb[r * 8u + (c >> 1)] = (uint8_t)((chr_bw[0] * cbk[0] + chr_bw[1] * cbk[1] + chr_bw[2] * cbk[2] + 256u) >> 9);
            out_cr[r * 8u + (c >> 1)] = (uint8_t)((chr_bw[0] * crk[0] + chr_bw[1] * crk[1] + chr_bw[2] * crk[2] + 256u) >> 9);
        }
    }
}

/*
 * Bit-exact shifted MCU skip bitmap for source MCU row `mr_s` of frame `k` (dx_k, dy_k).
 * Marks source MCU `mc_s` skippable ONLY if every output MCU that can sample it (including
 * the +-1 px Laplacian halo and vertical carry row when dy_k % 8 != 0) has all 4 coarse
 * motion corners == 255u (and thus skips reading frames 1 & 2 completely).
 */
static void mark_unused_mcus(const coarse_mertens_field_t *coarse, uint32_t w, uint32_t h,
                             int32_t mr_s, int32_t mcu_rows, int32_t dx_k, int32_t dy_k,
                             uint8_t *skip) {
    memset(skip, 0, 64u);
    if (mr_s <= 0 || mr_s >= mcu_rows - 1) return; /* never skip clamped edge rows */

    int32_t y_out_lo = mr_s * 8 - dy_k;
    int32_t y_out_hi = mr_s * 8 + 7 - dy_k;
    if (y_out_lo < 0 || y_out_hi >= (int32_t)h) return;

    uint32_t mr_lo = (uint32_t)(y_out_lo >> 3);
    uint32_t mr_hi = (uint32_t)(y_out_hi >> 3);
    uint32_t y0 = mr_lo * 8u;
    uint32_t y1 = (mr_lo + 1u) * 8u;
    uint32_t y2 = (mr_hi + 1u) * 8u;
    if (y0 >= h) y0 = h - 1u;
    if (y1 >= h) y1 = h - 1u;
    if (y2 >= h) y2 = h - 1u;

    uint32_t cols = (w + 15u) / 16u;
    uint8_t bnd_ok[64]; /* bit `i` == 1 iff output boundary x = i*16 is 255 at y0, y1, y2 */
    memset(bnd_ok, 0, sizeof(bnd_ok));
    uint32_t weights[3];
    for (uint32_t i = 0u; i <= cols && i < 8u * sizeof(bnd_ok); ++i) {
        uint32_t x = (i == cols) ? (w - 1u) : (i * 16u);
        if (sample_coarse_weights(coarse, x, y0, w, h, weights) == 255u &&
            sample_coarse_weights(coarse, x, y1, w, h, weights) == 255u &&
            (y2 == y1 || sample_coarse_weights(coarse, x, y2, w, h, weights) == 255u)) {
            bnd_ok[i >> 3] |= (uint8_t)(1u << (i & 7u));
        }
    }

    for (uint32_t mc_s = 0u; mc_s < cols && mc_s < 8u * 64u; ++mc_s) {
        int32_t x_lo = (int32_t)(mc_s * 16u) - 1 - dx_k;
        int32_t x_hi = (int32_t)(mc_s * 16u) + 16 - dx_k;
        if (x_lo < 0 || x_hi >= (int32_t)w) continue; /* never skip clamped edge cols */
        uint32_t b_lo = (uint32_t)x_lo >> 4;
        uint32_t b_hi = ((uint32_t)x_hi >> 4) + 1u;
        if (b_hi > cols || b_hi >= 8u * sizeof(bnd_ok)) continue;
        bool all_255 = true;
        for (uint32_t b = b_lo; b <= b_hi; ++b) {
            if ((bnd_ok[b >> 3] & (uint8_t)(1u << (b & 7u))) == 0u) {
                all_255 = false;
                break;
            }
        }
        if (all_255) {
            skip[mc_s >> 3] |= (uint8_t)(1u << (mc_s & 7u));
        }
    }
}

static S9_JPEG_NOINLINE int decode_aligned_strip_row(aligned_dec_stream_t streams[3],
                                                     const int32_t rem_ys[3],
                                                     int32_t loaded_mcu[3],
                                                     uint8_t *const carry_buf[3],
                                                     uint8_t *const dst_buf[3],
                                                     uint8_t *const prev_buf[3],
                                                     uint32_t pw,
                                                     int32_t mcu_rows,
                                                     int32_t mr,
                                                     const coarse_mertens_field_t *coarse) {
    int rc = S9_OK;
    uint8_t skip[64];
    for (int k = 0; k < 3; ++k) {
        int32_t target_y = mr * 8 + streams[k].dy;
        int32_t m0 = (target_y >= 0) ? (target_y >> 3) : -(((-target_y) + 7) >> 3);
        int32_t rem = rem_ys[k];
        int32_t c0 = (m0 < 0) ? 0 : ((m0 >= mcu_rows) ? (mcu_rows - 1) : m0);
        int32_t c1 = (m0 + 1 < 0) ? 0 : ((m0 + 1 >= mcu_rows) ? (mcu_rows - 1) : (m0 + 1));

        jpeg_stream_dec_t *d = &streams[k].dec;
        bool can_selective = (k != 0 && streams[0].dx == 0 && streams[0].dy == 0 &&
                              coarse != NULL && coarse->motion &&
                              d->max_h == 2 && d->max_v == 1 && d->mcu_cols <= 8u * sizeof(skip) - 1u);

        yuv422_strip8_t ast = { dst_buf[k], pw };
        if (rem == 0) {
            if (loaded_mcu[k] >= c0) {
                if (prev_buf && prev_buf[k] != dst_buf[k]) {
                    memcpy(dst_buf[k], prev_buf[k], 16u * (size_t)pw);
                }
            } else {
                while (loaded_mcu[k] < c0) {
                    int32_t next_mr_s = loaded_mcu[k] + 1;
                    if (can_selective) {
                        mark_unused_mcus(coarse, d->width, d->height, next_mr_s, mcu_rows,
                                         streams[k].dx, streams[k].dy, skip);
                    }
                    rc = jpeg_dec_read_strip8(d, &ast, can_selective ? skip : NULL);
                    if (rc != S9_OK) break;
                    loaded_mcu[k] = next_mr_s;
                }
            }
        } else {
            uint32_t top_n = (uint32_t)(8 - rem);
            uint32_t bot_n = (uint32_t)rem;
            uint8_t *cy_base  = carry_buf[k];
            uint8_t *ccb_base = cy_base  + top_n * pw;
            uint8_t *ccr_base = ccb_base + top_n * (pw >> 1);

            while (loaded_mcu[k] < c0) {
                int32_t next_mr_s = loaded_mcu[k] + 1;
                if (can_selective) {
                    mark_unused_mcus(coarse, d->width, d->height, next_mr_s, mcu_rows,
                                     streams[k].dx, streams[k].dy, skip);
                }
                rc = jpeg_dec_read_strip8(d, &ast, can_selective ? skip : NULL);
                if (rc != S9_OK) break;
                loaded_mcu[k] = next_mr_s;
                if (loaded_mcu[k] == c0) {
                    for (uint32_t r = 0u; r < top_n; ++r) {
                        memcpy(cy_base  + r * pw,         strip_y(&ast, (uint32_t)rem + r),  pw);
                        memcpy(ccb_base + r * (pw >> 1),  strip_cb(&ast, (uint32_t)rem + r), pw >> 1);
                        memcpy(ccr_base + r * (pw >> 1),  strip_cr(&ast, (uint32_t)rem + r), pw >> 1);
                    }
                }
            }
            if (rc != S9_OK) break;

            if (c0 == c1) {
                for (uint32_t r = 0u; r < 8u; ++r) {
                    uint32_t sr = (r < top_n) ? r : (top_n - 1u);
                    memcpy(strip_y(&ast, r),  cy_base  + sr * pw,        pw);
                    memcpy(strip_cb(&ast, r), ccb_base + sr * (pw >> 1), pw >> 1);
                    memcpy(strip_cr(&ast, r), ccr_base + sr * (pw >> 1), pw >> 1);
                }
            } else {
                if (loaded_mcu[k] < c1) {
                    int32_t next_mr_s = loaded_mcu[k] + 1;
                    if (can_selective) {
                        mark_unused_mcus(coarse, d->width, d->height, next_mr_s, mcu_rows,
                                         streams[k].dx, streams[k].dy, skip);
                    }
                    rc = jpeg_dec_read_strip8(d, &ast, can_selective ? skip : NULL);
                    if (rc != S9_OK) break;
                    loaded_mcu[k] = c1;
                }
                uint8_t row_tmp[16];
                for (uint32_t x = 0u; x < pw; x += 16u) {
                    uint32_t chunk = (pw - x < 16u) ? (pw - x) : 16u;
                    uint32_t cchunk = chunk >> 1;
                    uint32_t cx = x >> 1;
                    uint8_t next_cy[6][16], next_cb[6][8], next_cr[6][8];
                    for (uint32_t r = 0u; r < top_n; ++r) {
                        memcpy(next_cy[r], strip_y(&ast, (uint32_t)rem + r) + x,   chunk);
                        memcpy(next_cb[r], strip_cb(&ast, (uint32_t)rem + r) + cx, cchunk);
                        memcpy(next_cr[r], strip_cr(&ast, (uint32_t)rem + r) + cx, cchunk);
                    }
                    for (int r = (int)bot_n - 1; r >= 0; --r) {
                        memcpy(row_tmp, strip_y(&ast, (uint32_t)r) + x, chunk);
                        memcpy(strip_y(&ast, top_n + (uint32_t)r) + x, row_tmp, chunk);
                        memcpy(row_tmp, strip_cb(&ast, (uint32_t)r) + cx, cchunk);
                        memcpy(strip_cb(&ast, top_n + (uint32_t)r) + cx, row_tmp, cchunk);
                        memcpy(row_tmp, strip_cr(&ast, (uint32_t)r) + cx, cchunk);
                        memcpy(strip_cr(&ast, top_n + (uint32_t)r) + cx, row_tmp, cchunk);
                    }
                    for (uint32_t r = 0u; r < top_n; ++r) {
                        memcpy(strip_y(&ast, r) + x,   cy_base  + r * pw + x,         chunk);
                        memcpy(strip_cb(&ast, r) + cx, ccb_base + r * (pw >> 1) + cx, cchunk);
                        memcpy(strip_cr(&ast, r) + cx, ccr_base + r * (pw >> 1) + cx, cchunk);
                        memcpy(cy_base  + r * pw + x,         next_cy[r], chunk);
                        memcpy(ccb_base + r * (pw >> 1) + cx, next_cb[r], cchunk);
                        memcpy(ccr_base + r * (pw >> 1) + cx, next_cr[r], cchunk);
                    }
                }
            }
        }
        if (rc != S9_OK) break;
    }
    return rc;
}

/* Interpolate at pixel centers; left and right are Q3 alpha values. */
static inline void blend_anchor_row(uint8_t *dst, const uint8_t *src, unsigned len,
                                    int left, int right) {
    int step = (right - left) * (16 / (int)len);
    int a = left * 32 + step;
    for (unsigned j = 0; j < len; ++j, a += 2 * step) {
        unsigned alpha = (unsigned)(a + 128) >> 8;
        dst[j] = (uint8_t)((alpha * src[j] + (255 - alpha) * dst[j] + 127) / 255);
    }
}

/* ---------------- Ultra HDR Single-Pass Streaming 1/8-Res Gain Map Encoder ---------------- */

static double uhdr_log2_pos(double x) {
    if (x <= 1e-12) return -40.0;
    union { double d; uint64_t u; } bits = { x };
    int e = (int)((bits.u >> 52) & 0x7FFull) - 1023;
    bits.u = (bits.u & 0x000FFFFFFFFFFFFFull) | 0x3FF0000000000000ull;
    double z  = (bits.d - 1.0) / (bits.d + 1.0);
    double z2 = z * z;
    double ln_m = 2.0 * z * (1.0 + z2 * (0.3333333333 + z2 * (0.2000000000 + z2 * 0.1428571429)));
    return (double)e + ln_m * 1.4426950408889634;
}

static double uhdr_exp2_val(double x) {
    if (x < -40.0) return 0.0;
    if (x >  40.0) x = 40.0;
    int n = (int)x;
    if ((double)n > x) n -= 1;
    double f = x - (double)n;
    double p = 1.0 + f * (0.69314718056 +
               f * (0.24022650696 +
               f * (0.05550410866 +
               f * (0.00961812911 +
               f * (0.00133335581 + f * 0.00015403530)))));
    union { double d; uint64_t u; } scale;
    scale.u = (uint64_t)(n + 1023) << 52;
    return p * scale.d;
}

typedef struct uhdr_mem_sink {
    uint8_t *buf;
    size_t   len;
    size_t   cap;
    bool     overflow;
} uhdr_mem_sink_t;

static size_t uhdr_mem_sink_write(void *ctx, const void *data, size_t size) {
    uhdr_mem_sink_t *s = (uhdr_mem_sink_t *)ctx;
    if (!s || !s->buf || s->overflow || size > s->cap - s->len) {
        if (s) s->overflow = true;
        return 0u;
    }
    memcpy(s->buf + s->len, data, size);
    s->len += size;
    return size;
}

typedef struct uhdr_gm_state {
    jpeg_stream_enc_t enc;
    s9_io_t           mem_io;
    uhdr_mem_sink_t   sink;
    uint8_t          *strip;      /* 8 * gm_pw bytes */
    uint32_t          gm_w;
    uint32_t          gm_pw;
    float             inv_headroom_255;
    float             dark_gain;
    float             knee_lin;   /* diffuse-white highlight knee in linear radiance */
    float             boost_scale;/* maps recovered -EV highlight excess up to HDR peak */
    float             spec_bonus; /* smooth clipped-specular peak extension */
    uint32_t          ref_lo;     /* 0 EV luma gate start */
    uint32_t          sdr_lo;     /* fused SDR luma gate start */
    int               dark_k;     /* 1 or 2 (underexposed -EV frame) */
    bool              from_scratch;
    float             srgb_lin[256];
    float             base_gain_ev[256]; /* smooth ProXDR-style lit-surface lift LUT (log2 gain) */
} uhdr_gm_state_t;

static S9_JPEG_NOINLINE void jpeg_enc_write_gray_headers(jpeg_stream_enc_t *e,
                                                         uint32_t width, uint32_t height,
                                                         uint32_t headroom_milli,
                                                         uint32_t oplus_scale_milli) {
    /* SOI */
    enc_put_byte(e, 0xFFu);
    enc_put_byte(e, 0xD8u);

    /* Secondary APP1 XMP (hdrgm + OPPO ProXDR OplusScale metadata) */
    char xmp_body[544];
    size_t xlen = uhdr_format_gainmap_xmp(xmp_body, sizeof(xmp_body),
                                          headroom_milli, oplus_scale_milli);
    uint8_t app1_hdr[4] = {0xFFu, 0xE1u, 0u, 0u};
    uhdr_wr_be16(app1_hdr + 2u, (uint16_t)(2u + UHDR_XMP_NS_LEN + xlen));
    enc_put_raw(e, app1_hdr, 4u);
    enc_put_raw(e, UHDR_XMP_NS, UHDR_XMP_NS_LEN);
    enc_put_raw(e, xmp_body, xlen);

    /* Secondary APP2 ISO/IEC 21496-1 Gain Map binary metadata */
    uint8_t iso_app2[93];
    uhdr_build_iso21496_gainmap_app2(iso_app2, headroom_milli);
    enc_put_raw(e, iso_app2, sizeof(iso_app2));

    /* DQT (1 luminance quantization table) */
    uint8_t dqt_hdr[4] = {0xFFu, 0xDBu, 0x00u, 67u};
    enc_put_raw(e, dqt_hdr, 4u);
    enc_put_byte(e, 0x00u);
    for (int k = 0; k < 64; ++k) enc_put_byte(e, (uint8_t)e->qt_zz[0][k]);

    /* SOF0 (Baseline 8-bit 1-component grayscale) */
    uint8_t sof[13] = {
        0xFFu, 0xC0u, 0x00u, 11u, 8u,
        (uint8_t)(height >> 8), (uint8_t)(height & 0xFFu),
        (uint8_t)(width  >> 8), (uint8_t)(width  & 0xFFu),
        1u,
        1u, 0x11u, 0u
    };
    enc_put_raw(e, sof, sizeof(sof));

    /* DHT (DC0 + AC0 luminance Huffman tables: 2 + 29 + 179 = 210 = 0x00D2) */
    uint8_t dht_hdr[4] = {0xFFu, 0xC4u, 0x00u, 0xD2u};
    enc_put_raw(e, dht_hdr, 4u);
    enc_put_byte(e, 0x00u); enc_put_raw(e, k_bits_dc_lum, 16u); enc_put_raw(e, k_val_dc_lum, 12u);
    enc_put_byte(e, 0x10u); enc_put_raw(e, k_bits_ac_lum, 16u); enc_put_raw(e, k_val_ac_lum, 162u);

    /* SOS (1 component) */
    uint8_t sos[10] = {
        0xFFu, 0xDAu, 0x00u, 8u, 1u,
        1u, 0x00u,
        0u, 63u, 0u
    };
    enc_put_raw(e, sos, sizeof(sos));
}

static uhdr_gm_state_t *uhdr_gm_create(uint32_t primary_w, uint32_t primary_h,
                                       int dark_k, double dark_ev, float headroom_override,
                                       const s9_smp_exec_t *smp_opt, const s9_alloc_t *al) {
    uint32_t mcu_cols = (primary_w + 15u) >> 4;
    uint32_t mcu_rows = (primary_h + 7u)  >> 3;
    uint32_t gm_w     = mcu_cols * 2u;
    uint32_t gm_h     = mcu_rows;
    uint32_t gm_pw    = (gm_w + 7u) & ~7u;
    if (gm_w == 0u || gm_h == 0u) return NULL;

    size_t st_sz    = (sizeof(uhdr_gm_state_t) + 63u) & ~(size_t)63u;
    size_t strip_sz = (8u * (size_t)gm_pw + 63u) & ~(size_t)63u;

    uhdr_gm_state_t *gm = NULL;
    uint8_t *strip_mem = NULL;
    uint8_t *out_mem   = NULL;
    size_t   out_cap   = 0u;
    bool     from_scr  = false;

    /* Prefer unused upper band [512 KiB .. 640 KiB) of camera DRAM scratch -> 0 heap bytes! */
    if (smp_opt && smp_opt->dram_scratch &&
        smp_opt->dram_scratch_bytes >= UHDR_GM_SCRATCH_MIN &&
        UHDR_GM_SCRATCH_OFF + st_sz + strip_sz + UHDR_GM_OUT_CAP_SCRATCH <= JPEG_DEC_SCRATCH_RBUF_OFF &&
        UHDR_GM_SCRATCH_OFF + st_sz + strip_sz + UHDR_GM_OUT_CAP_SCRATCH <= smp_opt->dram_scratch_bytes - 32768u) {
        uint8_t *base = smp_opt->dram_scratch + UHDR_GM_SCRATCH_OFF;
        gm        = (uhdr_gm_state_t *)base;
        strip_mem = base + st_sz;
        out_mem   = base + st_sz + strip_sz;
        out_cap   = UHDR_GM_OUT_CAP_SCRATCH;
        from_scr  = true;
    } else {
        gm        = (uhdr_gm_state_t *)s9_malloc(al, sizeof(uhdr_gm_state_t));
        strip_mem = (uint8_t *)s9_malloc(al, 8u * (size_t)gm_pw);
        out_mem   = (uint8_t *)s9_malloc(al, UHDR_GM_OUT_CAP_HEAP);
        out_cap   = UHDR_GM_OUT_CAP_HEAP;
        if (!gm || !strip_mem || !out_mem) {
            s9_free(al, gm);
            s9_free(al, strip_mem);
            s9_free(al, out_mem);
            return NULL;
        }
    }

    memset(gm, 0, sizeof(*gm));
    gm->from_scratch = from_scr;
    gm->strip  = strip_mem;
    gm->gm_w   = gm_w;
    gm->gm_pw  = gm_pw;
    gm->dark_k = (dark_k == 2) ? 2 : 1;

    if (dark_ev < 0.75) dark_ev = 0.75;
    else if (dark_ev > 3.5) dark_ev = 3.5;

    /*
     * Filmic highlight-safe HDR headroom + smooth lit-surface lift:
     *   - Standard (headroom_override == 0): 2.2 .. 2.4 EV (~4.6x .. 5.3x) clean textured HDR
     *   - Strong   (headroom_override >= 3.0): 2.65 EV (~6.3x, OPPO ProXDR sweet spot)
     * Soft asymptotic shoulder prevents GM=255 flat highlight clipping on iPhone XDR OLEDs.
     */
    bool strong_mode = (headroom_override >= 3.0f);
    double h_ev;
    if (headroom_override >= 0.5f) {
        h_ev = (headroom_override >= 3.0f) ? 2.65 : (double)headroom_override;
        if (h_ev > 2.8) h_ev = 2.8;
    } else {
        h_ev = dark_ev + 0.35;
        if (h_ev < 2.2) h_ev = 2.2;
        if (h_ev > 2.4) h_ev = 2.4;
    }
    if (h_ev < 1.0) h_ev = 1.0;
    else if (h_ev > 3.0) h_ev = 3.0;
    uint32_t h_milli = (uint32_t)(h_ev * 1000.0 + 0.5);
    gm->inv_headroom_255 = 255.0f / ((float)h_milli * 0.001f);
    gm->dark_gain        = (float)uhdr_exp2_val(dark_ev);

    double max_hdr_lin = uhdr_exp2_val(h_ev) * (strong_mode ? 0.78 : 0.70);
    gm->knee_lin    = strong_mode ? 0.34f : 0.44f;
    float denom     = gm->dark_gain - gm->knee_lin;
    if (denom < 0.35f) denom = 0.35f;
    gm->boost_scale = (float)((max_hdr_lin - 0.60) / (double)denom);
    if (gm->boost_scale < 0.85f) gm->boost_scale = 0.85f;
    gm->spec_bonus  = (float)(uhdr_exp2_val(h_ev) * (strong_mode ? 0.12 : 0.08));
    gm->ref_lo      = strong_mode ? 136u : 150u;
    gm->sdr_lo      = strong_mode ? 104u : 118u;

    /* Exact IEC 61966-2-1 sRGB EOTF LUT + smooth ProXDR perceptual lit-surface lift LUT */
    for (int v = 0; v < 256; ++v) {
        double s = (double)v / 255.0;
        if (s <= 0.04045) {
            gm->srgb_lin[v] = (float)(s / 12.92);
        } else {
            gm->srgb_lin[v] = (float)uhdr_exp2_val(2.4 * uhdr_log2_pos((s + 0.055) / 1.055));
        }

        float ev = 0.0f;
        if (v > 24) {
            float u  = (float)(v - 24) * (1.0f / 231.0f);
            float u2 = u * u;
            float u3 = u2 * u;
            float mid = (strong_mode ? 0.30f : 0.18f) * (u * (0.40f + 0.60f * u));
            float hi  = 0.0f;
            if (v > 108) {
                float w  = (float)(v - 108) * (1.0f / 147.0f);
                float ws = w * w * (3.0f - 2.0f * w);
                hi = (strong_mode ? 1.24f : 0.86f) * ws;
            }
            ev = mid + hi + (strong_mode ? 0.08f : 0.05f) * u3;
            float cap_ev = (float)h_ev * (strong_mode ? 0.66f : 0.58f);
            if (ev > cap_ev) ev = cap_ev;
        }
        gm->base_gain_ev[v] = ev;
    }

    gm->sink.buf      = out_mem;
    gm->sink.len      = 0u;
    gm->sink.cap      = out_cap;
    gm->sink.overflow = false;
    memset(&gm->mem_io, 0, sizeof(gm->mem_io));
    gm->mem_io.ctx   = &gm->sink;
    gm->mem_io.write = uhdr_mem_sink_write;

    gm->enc.io = &gm->mem_io;
    jpeg_enc_init_tables(&gm->enc, 84u);
    uint32_t oplus_scale_milli = (uint32_t)(uhdr_exp2_val((double)h_milli * 0.001) * 1000.0 + 0.5);
    jpeg_enc_write_gray_headers(&gm->enc, gm_w, gm_h, h_milli, oplus_scale_milli);
    return gm;
}

static void uhdr_gm_destroy(uhdr_gm_state_t *gm, const s9_alloc_t *al) {
    if (!gm) return;
    if (!gm->from_scratch) {
        s9_free(al, gm->sink.buf);
        s9_free(al, gm->strip);
        s9_free(al, gm);
    }
}

static inline void uhdr_gm_sample_mcu(uhdr_gm_state_t *gm,
                                      uint32_t mr, uint32_t mc,
                                      const yuv422_strip8_t s_arr[3],
                                      const int32_t dxs[3],
                                      uint32_t x_base, uint32_t w,
                                      const uint8_t *out_y,
                                      uint32_t motion_sum,
                                      int32_t deghost_thr,
                                      const uint8_t (*exp_luma)[64]) {
    uint8_t *dst_row = gm->strip + (mr & 7u) * gm->gm_pw;

    int dk = gm->dark_k;
    int32_t dx0 = dxs[0], dxd = dxs[dk];
    float base_mscale = (motion_sum == 0u) ? 1.0f
                      : ((motion_sum >= 1020u) ? 0.0f : (1.0f - (float)motion_sum * (1.0f / 1020.0f)));

    for (uint32_t sub_b = 0u; sub_b < 2u; ++sub_b) {
        uint32_t bx = sub_b * 8u;
        uint32_t sum_sdr = 0u, sum_ref = 0u, sum_dk = 0u;
        uint32_t max_ref = 0u, max_dk  = 0u, max_sdr = 0u;
        for (uint32_t r = 1u; r < 8u; r += 2u) {
            const uint8_t *oy = out_y + r * 16u + bx;
            const uint8_t *y0 = strip_y(&s_arr[0],  r);
            const uint8_t *yd = strip_y(&s_arr[dk], r);
            for (uint32_t c = 1u; c < 8u; c += 2u) {
                int32_t sx0 = (int32_t)(x_base + bx + c) + dx0;
                int32_t sxd = (int32_t)(x_base + bx + c) + dxd;
                if (sx0 < 0) sx0 = 0; else if (sx0 >= (int32_t)w) sx0 = (int32_t)w - 1;
                if (sxd < 0) sxd = 0; else if (sxd >= (int32_t)w) sxd = (int32_t)w - 1;
                uint32_t vs = oy[c];
                uint32_t vr = y0[sx0];
                uint32_t vd = yd[sxd];
                sum_sdr += vs;
                sum_ref += vr;
                sum_dk  += vd;
                if (vs > max_sdr) max_sdr = vs;
                if (vr > max_ref) max_ref = vr;
                if (vd > max_dk)  max_dk  = vd;
            }
        }
        uint32_t avg_sdr = (sum_sdr + 8u) >> 4;
        uint32_t avg_ref = (sum_ref + 8u) >> 4;
        uint32_t avg_dk  = (sum_dk  + 8u) >> 4;

        /* Blend mean + peak so crisp speculars, lamps, and sun glints stay punchy without haloing */
        uint32_t y_sdr     = (avg_sdr + max_sdr + 1u) >> 1;
        uint32_t y_ref_eff = (avg_ref + max_ref + 1u) >> 1;
        uint32_t y_dk_eff  = (avg_dk  + max_dk  + 1u) >> 1;

        float l_sdr = gm->srgb_lin[avg_sdr];
        float l_dk  = gm->srgb_lin[y_dk_eff] * gm->dark_gain;

        float mscale = base_mscale;
        if (deghost_thr < 500 && exp_luma && avg_ref >= 18u && avg_ref <= 236u) {
            uint8_t ey = exp_luma[dk - 1][avg_ref >> 2];
            if (ey >= 18u && ey <= 236u) {
                int32_t dl = (int32_t)avg_dk - (int32_t)ey;
                if (dl < 0) dl = -dl;
                if (dl > deghost_thr + 14) mscale = 0.0f;
            }
        }

        /*
         * Two-stage ProXDR + Physical -EV Gain Map:
         *   1) Base perceptual lift (base_gain_ev[y_sdr_lift]): ghost-free (depends only on
         *      already-deghosted fused SDR), anchors deep blacks at 0 EV while smoothly lifting
         *      lit surfaces & skies into the +0.7..+1.7 EV sweet spot that survives Xiaohongshu's
         *      +2.0 EV feed headroom cap.
         *   2) Real physical -EV highlight expansion: adds true recovered radiance on lamps,
         *      windows, and speculars up to full 2.8..3.0 EV headroom (gated by motion mask).
         */
        uint32_t y_lift = (3u * avg_sdr + max_sdr + 2u) >> 2;
        float log2_g = gm->base_gain_ev[y_lift];

        float t = 0.0f;
        uint32_t rlo = gm->ref_lo;
        uint32_t slo = gm->sdr_lo;
        if (y_ref_eff > rlo && y_sdr > slo && l_dk > gm->knee_lin && mscale > 0.0f) {
            float ur = (y_ref_eff >= 244u) ? 1.0f : ((float)(y_ref_eff - rlo) / (float)(244u - rlo));
            float us = (y_sdr >= 216u)     ? 1.0f : ((float)(y_sdr - slo)     / (float)(216u - slo));
            float tr = ur * ur * (3.0f - 2.0f * ur);
            float ts = us * us * (3.0f - 2.0f * us);
            t = tr * ts * mscale;
        }

        if (t > 0.0f) {
            float excess = l_dk - gm->knee_lin;
            float spec = 0.0f;
            if (y_dk_eff > 215u) {
                float u = (float)(y_dk_eff - 215u) * (1.0f / 40.0f);
                spec = u * u * gm->spec_bonus;
            }
            float l_hdr = l_sdr + t * (gm->boost_scale * excess + spec);
            if (l_hdr > l_sdr + 1e-4f) {
                double ratio = ((double)l_hdr + 0.015625) / ((double)l_sdr + 0.015625);
                float phys_ev = (float)uhdr_log2_pos(ratio);
                if (phys_ev > log2_g) {
                    log2_g = phys_ev;
                } else if (phys_ev > 0.0f) {
                    log2_g += 0.18f * phys_ev;
                }
            }
        }

        uint8_t gm_u8 = 0u;
        if (log2_g > 0.001f) {
            /* Filmic asymptotic shoulder above 75% headroom so bright clouds/lamps retain texture */
            float qf = log2_g * gm->inv_headroom_255;
            if (qf > 190.0f) {
                float ex = qf - 190.0f;
                qf = 190.0f + (64.0f * ex) / (ex + 64.0f);
            }
            int32_t q = (int32_t)(qf + 0.5f);
            if (q > 254) q = 254;
            if (q > 0) gm_u8 = (uint8_t)q;
        }
        dst_row[mc * 2u + sub_b] = gm_u8;
    }
}

static void uhdr_gm_flush_row(uhdr_gm_state_t *gm, int32_t mr, int32_t mcu_rows) {
    uint32_t r_in_band = (uint32_t)mr & 7u;
    uint8_t *row = gm->strip + r_in_band * gm->gm_pw;
    uint8_t last_px = row[gm->gm_w - 1u];
    for (uint32_t x = gm->gm_w; x < gm->gm_pw; ++x) row[x] = last_px;

    if (r_in_band == 7u || mr + 1 == mcu_rows) {
        for (uint32_t r = r_in_band + 1u; r < 8u; ++r) {
            memcpy(gm->strip + r * gm->gm_pw, row, gm->gm_pw);
        }
        for (uint32_t bx = 0u; bx < gm->gm_pw; bx += 8u) {
            enc_block_8x8(&gm->enc, gm->strip + bx, gm->gm_pw, 0, 0);
        }
    }
}

static S9_JPEG_NOINLINE void fuse_and_encode_strip_row(uint8_t *const slot_buf[3],
                                                       const int32_t dxs[3],
                                                       uint32_t pw,
                                                       uint32_t w,
                                                       uint32_t h,
                                                       uint32_t mcu_cols,
                                                       int32_t mr,
                                                       int32_t mcu_rows,
                                                       int32_t deghost_thr,
                                                       bool fast_fuse,
                                                       const coarse_mertens_field_t *coarse,
                                                       const mertens_luts_t *luts,
                                                       jpeg_stream_enc_t *enc,
                                                       uhdr_gm_state_t *gm) {
    yuv422_strip8_t s_arr[3] = {
        { slot_buf[0], pw },
        { slot_buf[1], pw },
        { slot_buf[2], pw }
    };
    uint8_t *out_y  = enc->mcu_y;
    uint8_t *out_cb = enc->mcu_cb;
    uint8_t *out_cr = enc->mcu_cr;
    const uint8_t (*exp_luma)[64] = (coarse && coarse->exp_luma_valid) ? coarse->exp_luma : NULL;

    uint32_t y_t = ((uint32_t)mr * 8u < h) ? ((uint32_t)mr * 8u) : (h - 1u);
    uint32_t y_b = ((uint32_t)mr * 8u + 8u < h) ? ((uint32_t)mr * 8u + 8u) : (h - 1u);
    uint32_t prev_gw_tr[3], prev_gw_br[3];
    uint32_t tr = sample_coarse_weights(coarse, 0u, y_t, w, h, prev_gw_tr);
    uint32_t br = sample_coarse_weights(coarse, 0u, y_b, w, h, prev_gw_br);

    for (uint32_t mc = 0u; mc < mcu_cols; ++mc) {
        uint32_t x_base = mc * 16u;
        uint32_t gw_tl[3] = { prev_gw_tr[0], prev_gw_tr[1], prev_gw_tr[2] };
        uint32_t gw_bl[3] = { prev_gw_br[0], prev_gw_br[1], prev_gw_br[2] };
        uint32_t gw_tr[3], gw_br[3];
        uint32_t x_r = (x_base + 16u < w) ? (x_base + 16u) : (w - 1u);
        uint32_t tl = tr, bl = br;
        tr = sample_coarse_weights(coarse, x_r, y_t, w, h, gw_tr);
        br = sample_coarse_weights(coarse, x_r, y_b, w, h, gw_br);
        for (int k = 0; k < 3; ++k) {
            prev_gw_tr[k] = gw_tr[k];
            prev_gw_br[k] = gw_br[k];
        }

        /* Fully moving MCUs need neither Mertens weights nor an intermediate copy. */
        if ((tl & tr & bl & br) == 255u && dxs[0] == 0) {
            const uint8_t *y = strip_y(s_arr, 0) + x_base;
            enc_block_8x8(enc, y, pw, 0, 0);
            enc_block_8x8(enc, y + 8, pw, 0, 0);
            enc_block_8x8(enc, strip_cb(s_arr, 0) + (x_base >> 1), pw >> 1, 1, 1);
            enc_block_8x8(enc, strip_cr(s_arr, 0) + (x_base >> 1), pw >> 1, 2, 1);
            if (gm) {
                uint8_t *dst_row = gm->strip + ((uint32_t)mr & 7u) * gm->gm_pw;
                for (uint32_t sub_b = 0u; sub_b < 2u; ++sub_b) {
                    uint32_t bx = sub_b * 8u, sum_s = 0u, max_s = 0u;
                    for (uint32_t r = 1u; r < 8u; r += 2u) {
                        const uint8_t *yr = strip_y(s_arr, r) + x_base + bx;
                        for (uint32_t c = 1u; c < 8u; c += 2u) {
                            uint32_t vs = yr[c];
                            sum_s += vs;
                            if (vs > max_s) max_s = vs;
                        }
                    }
                    uint32_t y_lift = (3u * ((sum_s + 8u) >> 4) + max_s + 2u) >> 2;
                    int32_t q = (int32_t)(gm->base_gain_ev[y_lift] * gm->inv_headroom_255 + 0.5f);
                    if (q > 255) q = 255;
                    dst_row[mc * 2u + sub_b] = (q > 0) ? (uint8_t)q : 0u;
                }
            }
            continue;
        }
        if (fast_fuse) {
            fuse_mcu_16x8_fast(s_arr, dxs, x_base, w, gw_tl, gw_tr, gw_bl, gw_br,
                               deghost_thr, exp_luma, out_y, out_cb, out_cr);
        } else {
            fuse_mcu_16x8(s_arr, dxs, x_base, w, gw_tl, gw_tr, gw_bl, gw_br,
                          deghost_thr, exp_luma, luts, out_y, out_cb, out_cr);
        }
        if ((tl | tr | bl | br) && dxs[0] == 0) {
            for (unsigned r = 0; r < 8; ++r) {
                unsigned fy = 2 * r + 1;
                int left = (int)(tl * (16 - fy) + bl * fy + 1) >> 1;
                int right = (int)(tr * (16 - fy) + br * fy + 1) >> 1;
                blend_anchor_row(out_y + r * 16, strip_y(s_arr, r) + x_base, 16, left, right);
                blend_anchor_row(out_cb + r * 8, strip_cb(s_arr, r) + (x_base >> 1), 8, left, right);
                blend_anchor_row(out_cr + r * 8, strip_cr(s_arr, r) + (x_base >> 1), 8, left, right);
            }
        }

        if (gm) {
            uhdr_gm_sample_mcu(gm, (uint32_t)mr, mc, s_arr, dxs, x_base, w, out_y,
                               tl + tr + bl + br, deghost_thr, exp_luma);
        }

        enc_block_8x8(enc, out_y,      16u, 0, 0);
        enc_block_8x8(enc, out_y + 8u, 16u, 0, 0);
        enc_block_8x8(enc, out_cb,      8u, 1, 1);
        enc_block_8x8(enc, out_cr,      8u, 2, 1);
    }

    if (gm) {
        uhdr_gm_flush_row(gm, mr, mcu_rows);
    }
}

typedef struct jpeg_smp_pipe_ctx {
    uint8_t *pp_buf[2][3];
    int32_t  dxs[3];
    uint32_t pw, w, h, mcu_cols;
    int32_t  mcu_rows, deghost_thr;
    bool     fast_fuse;
    const coarse_mertens_field_t *coarse;
    const mertens_luts_t *luts;
    jpeg_stream_enc_t *enc;
    uhdr_gm_state_t   *gm;
    volatile int32_t produced_mr;
    volatile int32_t stop_at_mr;
    volatile int32_t consumed_mr;
} jpeg_smp_pipe_ctx_t;

static void jpeg_smp_consumer_worker(void *vctx) {
    jpeg_smp_pipe_ctx_t *p = (jpeg_smp_pipe_ctx_t *)vctx;
    for (int32_t mr = 0; mr < p->mcu_rows; ++mr) {
        for (;;) {
            int32_t prod = s9_jpg_load_acq(&p->produced_mr);
            if (prod >= mr) break;
            int32_t stop = s9_jpg_load_acq(&p->stop_at_mr);
            if (stop >= 0 && mr >= stop) return;
            s9_jpg_cpu_relax();
        }
        fuse_and_encode_strip_row(p->pp_buf[mr & 1], p->dxs, p->pw, p->w, p->h,
                                  p->mcu_cols, mr, p->mcu_rows, p->deghost_thr, p->fast_fuse,
                                  p->coarse, p->luts, p->enc, p->gm);
        s9_jpg_store_rel(&p->consumed_mr, mr);
    }
}

/*
 * Fuse 3 Baseline 4:2:2 JPEGs (primary full-res OR MPF2 1440x1080) in a single
 * streaming pass (< 470 KiB heap at 6000x4000), with optional 2-core SMP pipeline!
 */
static int fuse_jpeg_substream(s9_io_t in_io[3],
                               const int64_t start_offs[3],
                               const int64_t max_lens[3],
                               s9_io_t *out_io,
                               bool write_soi,
                               uint8_t quality,
                               float deghost_strength,
                               bool fast_fuse,
                               const s9_align_offset_t shifts[3],
                               const coarse_mertens_field_t *coarse,
                               const mertens_luts_t *luts,
                               const s9_smp_exec_t *smp_opt,
                               s9_jpeg_progress_fn progress_cb,
                               void *progress_ctx,
                               uhdr_gm_state_t *gm,
                               const s9_alloc_t *alloc,
                               uint32_t *out_w,
                               uint32_t *out_h,
                               uint32_t *out_workers) {
    aligned_dec_stream_t *streams = (aligned_dec_stream_t *)s9_calloc(alloc, 3u, sizeof(*streams));
    jpeg_stream_enc_t *enc = (jpeg_stream_enc_t *)s9_malloc(alloc, sizeof(*enc));
    if (!streams || !enc) {
        s9_free(alloc, streams);
        s9_free(alloc, enc);
        return S9_ERR_OOM;
    }

    int rc = S9_OK;
    for (int k = 0; k < 3; ++k) {
        rc = jpeg_dec_open_at(&streams[k].dec, &in_io[k], start_offs[k], max_lens[k]);
        if (rc != S9_OK) break;
        streams[k].dx = shifts[k].dx;
        streams[k].dy = shifts[k].dy;
        streams[k].dec.fast_chroma_dc = (fast_fuse && k != 0);
        if (smp_opt != NULL && smp_opt->dram_scratch != NULL &&
            smp_opt->dram_scratch_bytes >= JPEG_DEC_SCRATCH_RBUF_OFF + 3u * JPEG_DEC_SCRATCH_RBUF_SZ) {
            jpeg_dec_set_rbuf(&streams[k].dec,
                              smp_opt->dram_scratch + JPEG_DEC_SCRATCH_RBUF_OFF + (size_t)k * JPEG_DEC_SCRATCH_RBUF_SZ,
                              JPEG_DEC_SCRATCH_RBUF_SZ);
        }
    }
    if (rc == S9_OK && (streams[0].dec.width != streams[1].dec.width ||
                        streams[0].dec.width != streams[2].dec.width ||
                        streams[0].dec.height != streams[1].dec.height ||
                        streams[0].dec.height != streams[2].dec.height)) {
        rc = S9_ERR_MISMATCH;
    }
    if (rc != S9_OK) {
        s9_free(alloc, streams);
        s9_free(alloc, enc);
        return rc;
    }

    uint32_t w = streams[0].dec.width;
    uint32_t h = streams[0].dec.height;
    uint32_t pw = (w + 15u) & ~15u;
    size_t strip_bytes = 16u * (size_t)pw;

    /*
     * Memory budget (W = 6016, strip_bytes = 96.2 KiB): 3 aligned 8-row strips (288 KiB) +
     * per-frame carry buffers for even-snapped dy (<= 6 rows = 72 KiB each, offloaded to
     * DRAM scratch [0..512 KiB) when available). Output is encoded MCU-by-MCU on stack.
     */
    uint8_t *aligned_buf[3] = {NULL, NULL, NULL};
    uint8_t *carry_buf[3]   = {NULL, NULL, NULL};
    bool     carry_from_scratch[3] = {false, false, false};
    int32_t  rem_ys[3]      = {0, 0, 0};
    int32_t  loaded_mcu[3]  = {-1, -1, -1};
    size_t   scratch_carry_off = (3u * strip_bytes + 63u) & ~(size_t)63u;
    size_t   scratch_carry_lim = (smp_opt && smp_opt->dram_scratch) ? smp_opt->dram_scratch_bytes : 0u;
    if (scratch_carry_lim > UHDR_GM_SCRATCH_OFF) {
        scratch_carry_lim = UHDR_GM_SCRATCH_OFF;
    }

    for (int k = 0; k < 3; ++k) {
        /* Snap dx & dy to even pixels (aligns 4:2:2 chroma pairs & bounds carry <= 6 rows!) */
        int32_t dx_even = (streams[k].dx >= 0) ? ((streams[k].dx + 1) & ~1) : -(((-streams[k].dx) + 1) & ~1);
        int32_t dy_even = (streams[k].dy >= 0) ? ((streams[k].dy + 1) & ~1) : -(((-streams[k].dy) + 1) & ~1);
        streams[k].dx = dx_even;
        streams[k].dy = dy_even;
        int32_t m0 = (dy_even >= 0) ? (dy_even >> 3) : -(((-dy_even) + 7) >> 3);
        rem_ys[k] = dy_even - m0 * 8; /* 0, 2, 4, or 6 */

        aligned_buf[k] = (uint8_t *)s9_malloc(alloc, strip_bytes);
        if (!aligned_buf[k]) { rc = S9_ERR_OOM; break; }
        if (rem_ys[k] > 0) {
            size_t carry_rows  = (size_t)(8 - rem_ys[k]);
            size_t carry_bytes = carry_rows * 2u * (size_t)pw;
            if (smp_opt != NULL && smp_opt->dram_scratch != NULL &&
                scratch_carry_off + carry_bytes <= scratch_carry_lim) {
                carry_buf[k] = smp_opt->dram_scratch + scratch_carry_off;
                carry_from_scratch[k] = true;
                scratch_carry_off += (carry_bytes + 63u) & ~(size_t)63u;
            } else {
                carry_buf[k] = (uint8_t *)s9_malloc(alloc, carry_bytes);
                if (!carry_buf[k]) { rc = S9_ERR_OOM; break; }
            }
        }
    }

    if (rc != S9_OK) {
        for (int k = 0; k < 3; ++k) {
            s9_free(alloc, aligned_buf[k]);
            if (!carry_from_scratch[k]) s9_free(alloc, carry_buf[k]);
        }
        s9_free(alloc, streams);
        s9_free(alloc, enc);
        return rc;
    }

    memset(enc, 0, sizeof(*enc));
    enc->io = out_io;
    jpeg_enc_init_tables(enc, quality);
    if (write_soi) {
        enc_put_byte(enc, 0xFFu);
        enc_put_byte(enc, 0xD8u);
    }
    jpeg_enc_write_frame_headers(enc, w, h);

    int32_t mcu_rows = (int32_t)streams[0].dec.mcu_rows;
    uint32_t mcu_cols = pw >> 4;
    int32_t deghost_thr = (deghost_strength <= 0.01f) ? 999
                        : ((deghost_strength >= 1.5f) ? 34 : 46);
    const int32_t dxs[3] = { streams[0].dx, streams[1].dx, streams[2].dx };
    uint32_t workers_used = 1u;

    /* Optional second ping-pong 3-strip slot for Dual-Core Producer (Decode) || Consumer (Mertens+FDCT+Encode) */
    uint8_t *pp1_buf[3] = { NULL, NULL, NULL };
    bool pp1_from_heap = false;
    bool can_smp = (smp_opt != NULL && smp_opt->spawn_helper != NULL &&
                    smp_opt->await_or_cancel != NULL && smp_opt->join_claimed != NULL &&
                    mcu_rows >= 4);
    if (can_smp) {
        if (smp_opt->dram_scratch != NULL && 3u * strip_bytes <= scratch_carry_lim) {
            pp1_buf[0] = smp_opt->dram_scratch;
            pp1_buf[1] = smp_opt->dram_scratch + strip_bytes;
            pp1_buf[2] = smp_opt->dram_scratch + 2u * strip_bytes;
        } else if (3u * strip_bytes <= 98304u) {
            uint8_t *hb = (uint8_t *)s9_malloc(alloc, 3u * strip_bytes);
            if (hb) {
                pp1_buf[0] = hb;
                pp1_buf[1] = hb + strip_bytes;
                pp1_buf[2] = hb + 2u * strip_bytes;
                pp1_from_heap = true;
            } else {
                can_smp = false;
            }
        } else {
            can_smp = false;
        }
    }

    bool ran_dual_core = false;
    if (can_smp) {
        jpeg_smp_pipe_ctx_t *pipe = (jpeg_smp_pipe_ctx_t *)s9_calloc(alloc, 1u, sizeof(*pipe));
        if (pipe) {
            for (int k = 0; k < 3; ++k) {
                pipe->pp_buf[0][k] = aligned_buf[k];
                pipe->pp_buf[1][k] = pp1_buf[k];
                pipe->dxs[k] = dxs[k];
            }
            pipe->pw = pw; pipe->w = w; pipe->h = h; pipe->mcu_cols = mcu_cols;
            pipe->mcu_rows = mcu_rows; pipe->deghost_thr = deghost_thr;
            pipe->fast_fuse = fast_fuse;
            pipe->coarse = coarse; pipe->luts = luts; pipe->enc = enc; pipe->gm = gm;
            pipe->produced_mr = -1;
            pipe->stop_at_mr  = -1;
            pipe->consumed_mr = -1;

            /* Decode mr = 0 into slot 0 BEFORE spawning so Core 1 has immediate work on wakeup! */
            rc = decode_aligned_strip_row(streams, rem_ys, loaded_mcu, carry_buf,
                                          pipe->pp_buf[0], NULL, pw, mcu_rows, 0, coarse);
            if (rc == S9_OK) {
                s9_jpg_store_rel(&pipe->produced_mr, 0);
                if (smp_opt->spawn_helper(smp_opt->exec_ctx, jpeg_smp_consumer_worker, pipe) == 0 &&
                    smp_opt->await_or_cancel(smp_opt->exec_ctx)) {
                    /* Core 1 claimed the pipeline and is actively fusing/encoding! */
                    ran_dual_core = true;
                    workers_used = 2u;
                    for (int32_t mr = 1; mr < mcu_rows; ++mr) {
                        /* Only mr-2 shares this slot. Let mr-1 encode while we decode mr. */
                        while (s9_jpg_load_acq(&pipe->consumed_mr) < mr - 2) {
                            s9_jpg_cpu_relax();
                        }
                        rc = decode_aligned_strip_row(streams, rem_ys, loaded_mcu, carry_buf,
                                                      pipe->pp_buf[mr & 1], pipe->pp_buf[(mr - 1) & 1],
                                                      pw, mcu_rows, mr, coarse);
                        if (rc != S9_OK) {
                            s9_jpg_store_rel(&pipe->stop_at_mr, mr);
                            break;
                        }
                        s9_jpg_store_rel(&pipe->produced_mr, mr);
                        if (progress_cb && ((mr & 15) == 0 || mr + 1 == mcu_rows)) {
                            uint32_t done_rows = (uint32_t)(mr + 1) * 8u;
                            if (done_rows > h) done_rows = h;
                            progress_cb(progress_ctx, done_rows, h);
                        }
                    }
                    smp_opt->join_claimed(smp_opt->exec_ctx);
                } else {
                    /* Helper unclaimed & atomically cancelled -> finish mr=0..mcu_rows-1 on Core 0 */
                    fuse_and_encode_strip_row(aligned_buf, dxs, pw, w, h, mcu_cols, 0, mcu_rows,
                                              deghost_thr, fast_fuse, coarse, luts, enc, gm);
                    if (progress_cb) {
                        uint32_t done_rows = (8u > h) ? h : 8u;
                        progress_cb(progress_ctx, done_rows, h);
                    }
                    for (int32_t mr = 1; mr < mcu_rows; ++mr) {
                        rc = decode_aligned_strip_row(streams, rem_ys, loaded_mcu, carry_buf,
                                                      aligned_buf, aligned_buf, pw, mcu_rows, mr, coarse);
                        if (rc != S9_OK) break;
                        fuse_and_encode_strip_row(aligned_buf, dxs, pw, w, h, mcu_cols, mr, mcu_rows,
                                                  deghost_thr, fast_fuse, coarse, luts, enc, gm);
                        if (progress_cb && ((mr & 15) == 0 || mr + 1 == mcu_rows)) {
                            uint32_t done_rows = (uint32_t)(mr + 1) * 8u;
                            if (done_rows > h) done_rows = h;
                            progress_cb(progress_ctx, done_rows, h);
                        }
                    }
                    ran_dual_core = true;
                }
            }
            s9_free(alloc, pipe);
        }
    }

    if (!ran_dual_core && rc == S9_OK) {
        for (int32_t mr = 0; mr < mcu_rows; ++mr) {
            rc = decode_aligned_strip_row(streams, rem_ys, loaded_mcu, carry_buf,
                                          aligned_buf, aligned_buf, pw, mcu_rows, mr, coarse);
            if (rc != S9_OK) break;
            fuse_and_encode_strip_row(aligned_buf, dxs, pw, w, h, mcu_cols, mr, mcu_rows,
                                      deghost_thr, fast_fuse, coarse, luts, enc, gm);
            if (progress_cb && ((mr & 15) == 0 || mr + 1 == mcu_rows)) {
                uint32_t done_rows = (uint32_t)(mr + 1) * 8u;
                if (done_rows > h) done_rows = h;
                progress_cb(progress_ctx, done_rows, h);
            }
        }
    }

    if (pp1_from_heap && pp1_buf[0]) {
        s9_free(alloc, pp1_buf[0]);
    }

    jpeg_enc_finish(enc);
    if (enc->failed && rc == S9_OK) rc = S9_ERR_IO;

    for (int k = 0; k < 3; ++k) {
        s9_free(alloc, aligned_buf[k]);
        if (!carry_from_scratch[k]) s9_free(alloc, carry_buf[k]);
    }
    s9_free(alloc, streams);
    s9_free(alloc, enc);
    if (out_w) *out_w = w;
    if (out_h) *out_h = h;
    if (out_workers) *out_workers = workers_used;
    return rc;
}

/* ---------------- Top-Level Panasonic S9 Multi-Picture LUT-JPEG Fuser ---------------- */

typedef struct uhdr_hdr_locs {
    uint32_t xmp_body_off;
    uint32_t xmp_body_cap;
    char     xmp_about[48];
    bool     mpf_preserved;
    bool     mpf_le;
    uint32_t mpf_tiff_off;
    uint32_t e0_sz_off;
    uint32_t e1_sz_off;
    uint32_t e1_off_off;
    uint32_t e2_sz_off;
    uint32_t e2_off_off;
} uhdr_hdr_locs_t;

static int uhdr_emit_primary_xmp(s9_io_t *out_jpg,
                                 const s9_alloc_t *al,
                                 uint32_t *io_out_pos,
                                 uhdr_hdr_locs_t *locs) {
    uint8_t *xmp_body = (uint8_t *)s9_malloc(al, UHDR_PRIMARY_XMP_CAP);
    if (!xmp_body) return S9_ERR_OOM;
    uhdr_format_primary_xmp((char *)xmp_body, UHDR_PRIMARY_XMP_CAP, locs->xmp_about, 0u, 0u);
    uint8_t xmp_hdr[33];
    xmp_hdr[0] = 0xFFu; xmp_hdr[1] = 0xE1u;
    uhdr_wr_be16(xmp_hdr + 2u, (uint16_t)(2u + 29u + UHDR_PRIMARY_XMP_CAP));
    memcpy(xmp_hdr + 4u, "http://ns.adobe.com/xap/1.0/", 29u);
    locs->xmp_body_off = *io_out_pos + 33u;
    locs->xmp_body_cap = UHDR_PRIMARY_XMP_CAP;
    int rc = S9_OK;
    if (out_jpg->write(out_jpg->ctx, xmp_hdr, 33u) != 33u ||
        out_jpg->write(out_jpg->ctx, xmp_body, UHDR_PRIMARY_XMP_CAP) != UHDR_PRIMARY_XMP_CAP) {
        rc = S9_ERR_IO;
    } else {
        *io_out_pos += 33u + UHDR_PRIMARY_XMP_CAP;
    }
    s9_free(al, xmp_body);
    return rc;
}

static int uhdr_emit_mpf_and_iso(s9_io_t *out_jpg,
                                 uint32_t *io_out_pos,
                                 uhdr_hdr_locs_t *locs) {
    uint8_t mpf_app2[112];
    uint32_t mpf_len = uhdr_build_mpf_app2(mpf_app2, 2u, 0x00030000u, 0x00000000u, 0x00000000u);
    locs->mpf_preserved = true;
    locs->mpf_le        = true;
    locs->mpf_tiff_off  = *io_out_pos + 8u;
    locs->e0_sz_off     = *io_out_pos + 62u;
    locs->e1_sz_off     = *io_out_pos + 78u;
    locs->e1_off_off    = *io_out_pos + 82u;
    if (out_jpg->write(out_jpg->ctx, mpf_app2, mpf_len) != mpf_len) return S9_ERR_IO;
    *io_out_pos += mpf_len;

    uint8_t iso_app2[36];
    uhdr_build_iso21496_primary_app2(iso_app2);
    if (out_jpg->write(out_jpg->ctx, iso_app2, 36u) != 36u) return S9_ERR_IO;
    *io_out_pos += 36u;
    return S9_OK;
}

static S9_JPEG_NOINLINE int uhdr_write_primary_prefix(s9_io_t *in0,
                                                      const s9_jpeg_exif_t *ex0,
                                                      const uint8_t *fused_thumb_jpg,
                                                      size_t fused_thumb_len,
                                                      s9_io_t *out_jpg,
                                                      const s9_alloc_t *al,
                                                      uint32_t *out_thumb_bytes,
                                                      uhdr_hdr_locs_t *locs) {
    memset(locs, 0, sizeof(*locs));
    uint32_t out_pos = 0u;
    int rc = S9_OK;
    /*
     * Hardware-verified (DC-S9 FW 0210 + Lumix Lab + iOS/Android/Xiaohongshu, P1023399.JPG):
     *   - 3-entry APP2 MPF (NumberOfImages=3) deadlocks Lumix Lab's Wi-Fi preview daemon.
     *   - 2-entry APP2 MPF (Entry0=Primary 0x00030000, Entry1=GainMap 0x00000000, omitting
     *     the redundant 1440x1080 MPF2 preview) + Primary APP2 ISO/IEC 21496-1 works cleanly
     *     in DC-S9 playback & Lumix Lab while enabling full native HDR excitation on iPhone,
     *     macOS, Android, Chrome, and Xiaohongshu!
     */
    bool xmp_emitted = false;

    uint8_t soi[2] = {0xFFu, 0xD8u};
    if (out_jpg->write(out_jpg->ctx, soi, 2u) != 2u) return S9_ERR_IO;
    out_pos = 2u;

    if (ex0->prefix_end_off > 2u && ex0->prefix_end_off <= 65536u) {
        uint8_t *hdr_buf = (uint8_t *)s9_malloc(al, ex0->prefix_end_off);
        if (!hdr_buf) return S9_ERR_OOM;
        if (in0->seek(in0->ctx, 0, S9_SEEK_SET) != 0 ||
            in0->read(in0->ctx, hdr_buf, ex0->prefix_end_off) != ex0->prefix_end_off) {
            rc = S9_ERR_IO;
        } else {
            if (fused_thumb_jpg && fused_thumb_len > 0u &&
                ex0->ifd1_thumb_off + fused_thumb_len <= ex0->prefix_end_off &&
                ex0->ifd1_len_field_off + 4u <= ex0->prefix_end_off) {
                bool le_exif = (hdr_buf[12] == 'I');
                memset(hdr_buf + ex0->ifd1_thumb_off, 0,
                       (ex0->ifd1_thumb_off + ex0->ifd1_thumb_cap <= ex0->prefix_end_off)
                           ? ex0->ifd1_thumb_cap : fused_thumb_len);
                memcpy(hdr_buf + ex0->ifd1_thumb_off, fused_thumb_jpg, fused_thumb_len);
                wr_tiff32(hdr_buf + ex0->ifd1_len_field_off, (uint32_t)fused_thumb_len, le_exif);
                if (out_thumb_bytes) *out_thumb_bytes = (uint32_t)fused_thumb_len;
            }
            uint32_t pos = 2u;
            while (rc == S9_OK && pos + 4u <= ex0->prefix_end_off && hdr_buf[pos] == 0xFFu) {
                uint8_t marker = hdr_buf[pos + 1u];
                uint16_t sl = rd_be16(hdr_buf + pos + 2u);
                if (sl < 2u || pos + 2u + (uint32_t)sl > ex0->prefix_end_off) break;
                uint32_t total = 2u + (uint32_t)sl;
                bool skip = false;
                if (marker == 0xE1u && sl >= 31u &&
                    memcmp(hdr_buf + pos + 4u, "http://ns.adobe.com/xap/1.0/", 29u) == 0) {
                    uhdr_extract_xmp_about(hdr_buf + pos + 33u, total - 33u, locs->xmp_about);
                    if (!xmp_emitted) {
                        rc = uhdr_emit_primary_xmp(out_jpg, al, &out_pos, locs);
                        xmp_emitted = true;
                    }
                    skip = true;
                } else if (marker == 0xE2u && sl >= 6u &&
                           memcmp(hdr_buf + pos + 4u, "MPF\0", 4u) == 0) {
                    if (!locs->mpf_preserved) {
                        if (!xmp_emitted) {
                            rc = uhdr_emit_primary_xmp(out_jpg, al, &out_pos, locs);
                            xmp_emitted = true;
                        }
                        if (rc == S9_OK) {
                            rc = uhdr_emit_mpf_and_iso(out_jpg, &out_pos, locs);
                        }
                    }
                    skip = true;
                } else if (marker == 0xE2u && sl >= 30u &&
                           memcmp(hdr_buf + pos + 4u, "urn:iso:std:iso:ts:21496:-1", 28u) == 0) {
                    skip = true;
                }
                if (rc == S9_OK && !skip) {
                    if (out_jpg->write(out_jpg->ctx, hdr_buf + pos, total) != total) {
                        rc = S9_ERR_IO;
                    } else {
                        out_pos += total;
                    }
                }
                pos += total;
            }
        }
        s9_free(al, hdr_buf);
        if (rc != S9_OK) return rc;
    } else if (ex0->prefix_end_off > 65536u) {
        /* Large >64 KiB APPn prefix: stream segment-by-segment, filtering existing XMP/MPF/ISO21496 */
        uint8_t *cbuf = (uint8_t *)s9_malloc(al, 8192u);
        if (!cbuf) return S9_ERR_OOM;
        uint32_t pos = 2u;
        while (rc == S9_OK && pos + 4u <= ex0->prefix_end_off) {
            uint8_t mh[4];
            if (in0->seek(in0->ctx, (int64_t)pos, S9_SEEK_SET) != 0 ||
                in0->read(in0->ctx, mh, 4u) != 4u || mh[0] != 0xFFu) {
                rc = S9_ERR_IO;
                break;
            }
            uint8_t marker = mh[1];
            uint16_t sl = rd_be16(mh + 2u);
            if (sl < 2u || pos + 2u + (uint32_t)sl > ex0->prefix_end_off) break;
            uint32_t payload_len = (uint32_t)sl - 2u;
            uint32_t total = 2u + (uint32_t)sl;
            uint32_t peek_n = (payload_len < 32u) ? payload_len : 32u;
            uint8_t peek[32];
            if (peek_n > 0u && in0->read(in0->ctx, peek, peek_n) != peek_n) {
                rc = S9_ERR_IO;
                break;
            }
            bool skip = false;
            if (marker == 0xE1u && peek_n >= 29u &&
                memcmp(peek, "http://ns.adobe.com/xap/1.0/", 29u) == 0) {
                uint32_t xrem = payload_len - peek_n;
                uint32_t xtake = (xrem > 512u) ? 512u : xrem;
                if (xtake > 0u && in0->read(in0->ctx, cbuf, xtake) == xtake) {
                    uhdr_extract_xmp_about(cbuf, xtake, locs->xmp_about);
                }
                if (!xmp_emitted) {
                    rc = uhdr_emit_primary_xmp(out_jpg, al, &out_pos, locs);
                    xmp_emitted = true;
                }
                skip = true;
            } else if (marker == 0xE2u && peek_n >= 4u &&
                       memcmp(peek, "MPF\0", 4u) == 0) {
                if (!locs->mpf_preserved) {
                    if (!xmp_emitted) {
                        rc = uhdr_emit_primary_xmp(out_jpg, al, &out_pos, locs);
                        xmp_emitted = true;
                    }
                    if (rc == S9_OK) {
                        rc = uhdr_emit_mpf_and_iso(out_jpg, &out_pos, locs);
                    }
                }
                skip = true;
            } else if (marker == 0xE2u && peek_n >= 28u &&
                       memcmp(peek, "urn:iso:std:iso:ts:21496:-1", 28u) == 0) {
                skip = true;
            }
            if (rc == S9_OK && !skip) {
                if (out_jpg->write(out_jpg->ctx, mh, 4u) != 4u ||
                    (peek_n > 0u && out_jpg->write(out_jpg->ctx, peek, peek_n) != peek_n)) {
                    rc = S9_ERR_IO;
                    break;
                }
                uint32_t rem = payload_len - peek_n;
                while (rc == S9_OK && rem > 0u) {
                    uint32_t chunk = (rem > 8192u) ? 8192u : rem;
                    if (in0->read(in0->ctx, cbuf, chunk) != chunk ||
                        out_jpg->write(out_jpg->ctx, cbuf, chunk) != chunk) {
                        rc = S9_ERR_IO;
                    }
                    rem -= chunk;
                }
                if (rc == S9_OK) out_pos += total;
            }
            pos += total;
        }
        s9_free(al, cbuf);
        if (rc != S9_OK) return rc;
    }

    /* 1) Primary APP1 XMP (GContainer + hdrgm) if not already emitted in-place */
    if (!xmp_emitted) {
        rc = uhdr_emit_primary_xmp(out_jpg, al, &out_pos, locs);
        if (rc != S9_OK) return rc;
    }

    /* 2) Synthesize 2-entry APP2 MPF (Primary + GainMap) + Primary APP2 ISO/IEC 21496-1 */
    if (!locs->mpf_preserved) {
        rc = uhdr_emit_mpf_and_iso(out_jpg, &out_pos, locs);
        if (rc != S9_OK) return rc;
    }
    return S9_OK;
}

static S9_JPEG_NOINLINE void jpeg_patch_seekable_output(s9_io_t *out_jpg,
                                                        const s9_jpeg_mpf_patch_t *patch,
                                                        const s9_alloc_t *al) {
    if (!out_jpg || !out_jpg->seek || !out_jpg->tell || !patch || !patch->valid) return;
    int64_t end_save = out_jpg->tell(out_jpg->ctx);
    uint8_t b4[4];
    wr_tiff32(b4, patch->entry0_size_val, patch->little_endian);
    if (out_jpg->seek(out_jpg->ctx, patch->entry0_size_off, S9_SEEK_SET) == 0) {
        (void)out_jpg->write(out_jpg->ctx, b4, 4u);
    }
    wr_tiff32(b4, patch->entry1_size_val, patch->little_endian);
    if (out_jpg->seek(out_jpg->ctx, patch->entry1_size_off, S9_SEEK_SET) == 0) {
        (void)out_jpg->write(out_jpg->ctx, b4, 4u);
    }
    wr_tiff32(b4, patch->entry1_off_val, patch->little_endian);
    if (out_jpg->seek(out_jpg->ctx, patch->entry1_off_off, S9_SEEK_SET) == 0) {
        (void)out_jpg->write(out_jpg->ctx, b4, 4u);
    }
    if (patch->has_entry2) {
        wr_tiff32(b4, patch->entry2_size_val, patch->little_endian);
        if (out_jpg->seek(out_jpg->ctx, patch->entry2_size_off, S9_SEEK_SET) == 0) {
            (void)out_jpg->write(out_jpg->ctx, b4, 4u);
        }
        wr_tiff32(b4, patch->entry2_off_val, patch->little_endian);
        if (out_jpg->seek(out_jpg->ctx, patch->entry2_off_off, S9_SEEK_SET) == 0) {
            (void)out_jpg->write(out_jpg->ctx, b4, 4u);
        }
    }
    if (patch->has_xmp_gc && patch->xmp_body_cap > 0u) {
        char *xmp_tmp = (char *)s9_malloc(al, patch->xmp_body_cap);
        if (xmp_tmp) {
            uhdr_format_primary_xmp(xmp_tmp, patch->xmp_body_cap,
                                    patch->xmp_about,
                                    patch->xmp_primary_pad,
                                    patch->xmp_gainmap_len);
            if (out_jpg->seek(out_jpg->ctx, patch->xmp_body_off, S9_SEEK_SET) == 0) {
                (void)out_jpg->write(out_jpg->ctx, xmp_tmp, patch->xmp_body_cap);
            }
            s9_free(al, xmp_tmp);
        }
    }
    (void)out_jpg->seek(out_jpg->ctx, end_save, S9_SEEK_SET);
}

int s9_jpeg_fuse_streams(s9_io_t in_jpg[3],
                         s9_io_t *out_jpg,
                         const s9_jpeg_fuse_cfg_t *cfg,
                         const s9_alloc_t *alloc,
                         s9_jpeg_fuse_stats_t *out_stats) {
    if (!in_jpg || !out_jpg || !out_jpg->write) return S9_ERR_INVALID_ARG;
    const s9_alloc_t *al = alloc ? alloc : s9_alloc_default();

    s9_jpeg_fuse_cfg_t c;
    if (cfg) c = *cfg; else s9_jpeg_fuse_cfg_default(&c);

    s9_jpeg_fuse_stats_t st;
    memset(&st, 0, sizeof(st));

    s9_jpeg_exif_t *ex = (s9_jpeg_exif_t *)s9_calloc(al, 3u, sizeof(*ex));
    if (!ex) return S9_ERR_OOM;
    for (int k = 0; k < 3; ++k) {
        int prc = s9_jpeg_probe_exif(&in_jpg[k], &ex[k]);
        if (prc != S9_OK) { s9_free(al, ex); return prc; }
    }
    if (ex[0].width != ex[1].width || ex[0].width != ex[2].width ||
        ex[0].height != ex[1].height || ex[0].height != ex[2].height) {
        s9_free(al, ex);
        return S9_ERR_MISMATCH;
    }

    st.width = ex[0].width;
    st.height = ex[0].height;

    mertens_luts_t *luts = (mertens_luts_t *)s9_malloc(al, sizeof(*luts));
    coarse_mertens_field_t *coarse = (coarse_mertens_field_t *)s9_calloc(al, 1u, sizeof(*coarse));
    if (!luts || !coarse) {
        s9_free(al, ex);
        s9_free(al, luts);
        s9_free(al, coarse);
        return S9_ERR_OOM;
    }
    build_mertens_luts(luts);

    /* Determine full-resolution shifts using aspect-crop-aware effective sensor pitch */
    uint32_t eff_w = (ex[0].height * 3u > ex[0].width * 2u)
                     ? ((ex[0].height * 3u) / 2u) : ex[0].width;
    bool have_caller_shifts = (c.shifts_opt != NULL);
    if (have_caller_shifts) {
        uint32_t ref_w = (c.ref_sensor_width > 0u) ? c.ref_sensor_width : eff_w;
        for (int k = 0; k < 3; ++k) {
            int64_t nx = (int64_t)c.shifts_opt[k].dx * (int64_t)eff_w;
            int64_t ny = (int64_t)c.shifts_opt[k].dy * (int64_t)eff_w;
            st.shifts[k].dx = (int32_t)((nx >= 0) ? ((nx + (int64_t)(ref_w >> 1)) / (int64_t)ref_w)
                                                  : -(((-nx) + (int64_t)(ref_w >> 1)) / (int64_t)ref_w));
            st.shifts[k].dy = (int32_t)((ny >= 0) ? ((ny + (int64_t)(ref_w >> 1)) / (int64_t)ref_w)
                                                  : -(((-ny) + (int64_t)(ref_w >> 1)) / (int64_t)ref_w));
        }
    }

    /*
     * Step 1: Decode & 5-level Pyramid-Fuse embedded 160x120 IFD1 thumbnails!
     *         Simultaneously builds `coarse` global Mertens weights AND produces
     *         the fused IFD1 grid thumbnail for APP1!
     */
    uint8_t *fused_thumb_jpg = NULL;
    size_t fused_thumb_len = 0u;
    if (ex[0].has_ifd1_thumb && ex[1].has_ifd1_thumb && ex[2].has_ifd1_thumb &&
        ex[0].ifd1_thumb_cap >= 4096u) {
        uint8_t *th_rgb[3] = {NULL, NULL, NULL};
        uint32_t tw = 0u, th = 0u;
        bool th_ok = true;
        for (int k = 0; k < 3; ++k) {
            uint32_t kw = 0u, kh = 0u;
            if (decode_small_jpeg_rgb(&in_jpg[k], ex[k].ifd1_thumb_off, ex[k].ifd1_thumb_len,
                                      al, &th_rgb[k], &kw, &kh) != S9_OK) {
                th_ok = false;
                break;
            }
            if (k == 0) { tw = kw; th = kh; }
            else if (kw != tw || kh != th) { th_ok = false; break; }
        }
        if (th_ok && tw >= 32u && th >= 24u) {
            s9_align_offset_t th_sh[3] = {{0, 0, 1.0f}, {0, 0, 1.0f}, {0, 0, 1.0f}};
            if (!have_caller_shifts && c.auto_align) {
                if (c.gyro_priors_opt != NULL) {
                    uint32_t ref_w = (c.ref_sensor_width > 0u) ? c.ref_sensor_width : eff_w;
                    for (int k = 1; k < 3; ++k) {
                        int64_t nx = (int64_t)c.gyro_priors_opt[k].dx * (int64_t)eff_w;
                        int64_t ny = (int64_t)c.gyro_priors_opt[k].dy * (int64_t)eff_w;
                        st.shifts[k].dx = (int32_t)((nx >= 0) ? ((nx + (int64_t)(ref_w >> 1)) / (int64_t)ref_w)
                                                              : -(((-nx) + (int64_t)(ref_w >> 1)) / (int64_t)ref_w));
                        st.shifts[k].dy = (int32_t)((ny >= 0) ? ((ny + (int64_t)(ref_w >> 1)) / (int64_t)ref_w)
                                                              : -(((-ny) + (int64_t)(ref_w >> 1)) / (int64_t)ref_w));
                    }
                } else {
                    int64_t den_w = (int64_t)tw * 256;
                    int64_t den_h = (int64_t)th * 256;
                    for (int k = 1; k < 3; ++k) {
                        int32_t dx_q8 = 0, dy_q8 = 0;
                        estimate_thumb_shift(th_rgb[0], th_rgb[k], tw, th, 4, &dx_q8, &dy_q8);
                        int64_t nx = (int64_t)dx_q8 * (int64_t)ex[0].width;
                        int64_t ny = (int64_t)dy_q8 * (int64_t)ex[0].height;
                        st.shifts[k].dx = (int32_t)((nx >= 0) ? ((nx + (den_w >> 1)) / den_w) : -(((-nx) + (den_w >> 1)) / den_w));
                        st.shifts[k].dy = (int32_t)((ny >= 0) ? ((ny + (den_h >> 1)) / den_h) : -(((-ny) + (den_h >> 1)) / den_h));
                    }
                }
                /* Default: 1:1 full-res static-ROI refinement; Fast Fuse: 16x-faster MPF2 (1440x1080) sub-pixel refinement */
                refine_jpeg_shifts_fullres(in_jpg, ex, th_rgb, tw, th, ex[0].width, ex[0].height,
                                           c.fast_fuse, al, st.shifts);
                for (int k = 1; k < 3; ++k) {
                    th_sh[k].dx = (int32_t)(((int64_t)st.shifts[k].dx * (int64_t)tw) / (int64_t)ex[0].width);
                    th_sh[k].dy = (int32_t)(((int64_t)st.shifts[k].dy * (int64_t)th) / (int64_t)ex[0].height);
                }
            } else if (have_caller_shifts) {
                for (int k = 1; k < 3; ++k) {
                    th_sh[k].dx = (int32_t)(((int64_t)st.shifts[k].dx * (int64_t)tw) / (int64_t)ex[0].width);
                    th_sh[k].dy = (int32_t)(((int64_t)st.shifts[k].dy * (int64_t)th) / (int64_t)ex[0].height);
                }
            }
            uint8_t *th_out_rgb = (uint8_t *)s9_malloc(al, tw * th * 3u);
            if (th_out_rgb) {
                if (mertens_fuse_small_rgb(th_rgb, tw, th, th_sh, luts->exp_lut, al, th_out_rgb, coarse, c.deghost_strength) == S9_OK) {
                    size_t cap = (ex[0].ifd1_thumb_cap < 18432u) ? ex[0].ifd1_thumb_cap : 18432u;
                    fused_thumb_jpg = (uint8_t *)s9_malloc(al, cap);
                    if (fused_thumb_jpg) {
                        fused_thumb_len = encode_rgb_to_mem_jpeg(th_out_rgb, tw, th, 82u, al, fused_thumb_jpg, cap);
                        if (fused_thumb_len == 0u) {
                            s9_free(al, fused_thumb_jpg);
                            fused_thumb_jpg = NULL;
                        }
                    }
                }
                s9_free(al, th_out_rgb);
            }
        }
        for (int k = 0; k < 3; ++k) s9_free(al, th_rgb[k]);
    } else if (ex[0].width <= 320u && ex[0].height <= 240u) {
        /* Direct small-image fusion (e.g. unit test synthetic JPEGs without EXIF IFD1) */
        uint8_t *sm_rgb[3] = {NULL, NULL, NULL};
        uint32_t sw = 0u, sh = 0u;
        bool sm_ok = true;
        for (int k = 0; k < 3; ++k) {
            uint32_t kw = 0u, kh = 0u;
            if (decode_small_jpeg_rgb(&in_jpg[k], 0, 0, al, &sm_rgb[k], &kw, &kh) != S9_OK) {
                sm_ok = false; break;
            }
            if (k == 0) { sw = kw; sh = kh; }
            else if (kw != sw || kh != sh) { sm_ok = false; break; }
        }
        if (sm_ok) {
            if (!have_caller_shifts && c.auto_align) {
                for (int k = 1; k < 3; ++k) {
                    int32_t dx_q8 = 0, dy_q8 = 0;
                    estimate_thumb_shift(sm_rgb[0], sm_rgb[k], sw, sh, 6, &dx_q8, &dy_q8);
                    st.shifts[k].dx = (dx_q8 >= 0) ? ((dx_q8 + 128) >> 8) : -(((-dx_q8) + 128) >> 8);
                    st.shifts[k].dy = (dy_q8 >= 0) ? ((dy_q8 + 128) >> 8) : -(((-dy_q8) + 128) >> 8);
                }
            }
            uint8_t *sm_out = (uint8_t *)s9_malloc(al, sw * sh * 3u);
            if (sm_out) {
                (void)mertens_fuse_small_rgb(sm_rgb, sw, sh, st.shifts, luts->exp_lut, al, sm_out, coarse, c.deghost_strength);
                s9_free(al, sm_out);
            }
        }
        for (int k = 0; k < 3; ++k) s9_free(al, sm_rgb[k]);
    }

    /*
     * Step 2: Write Primary JPEG prefix (SOI + APP1 EXIF + ICC + MPF, plus Ultra HDR
     *         GContainer XMP & ISO/IEC 21496-1 APP2 when `c.ultra_hdr` is enabled).
     */
    const bool has_mpf2 = (ex[0].has_mpf && ex[1].has_mpf && ex[2].has_mpf);
    uhdr_gm_state_t *gm = NULL;
    uhdr_hdr_locs_t uhdr_locs;
    memset(&uhdr_locs, 0, sizeof(uhdr_locs));

    int rc = S9_OK;
    if (c.ultra_hdr && out_jpg->tell != NULL) {
        /* Identify the underexposed (-EV) frame and its stop separation from 0 EV anchor */
        int dark_k = 1;
        double dark_ev = 2.0;
        if (ex[0].has_exposure || ex[0].has_bias) {
            double d1 = ex[0].computed_ev - ex[1].computed_ev;
            double d2 = ex[0].computed_ev - ex[2].computed_ev;
            if (d2 > d1 && d2 > 0.25) {
                dark_k = 2; dark_ev = d2;
            } else if (d1 > 0.25) {
                dark_k = 1; dark_ev = d1;
            }
        } else if (coarse->exp_luma_valid) {
            uint8_t y1 = coarse->exp_luma[0][32];
            uint8_t y2 = coarse->exp_luma[1][32];
            dark_k = (y2 < y1) ? 2 : 1;
            uint8_t yd = (dark_k == 2) ? y2 : y1;
            double l0 = (128.0 / 255.0); l0 = l0 * l0;
            double ld = ((double)yd / 255.0); ld = ld * ld;
            dark_ev = uhdr_log2_pos((l0 + 0.004) / (ld + 0.004));
        }
        if (dark_ev < 0.75) dark_ev = 0.75;
        if (dark_ev > 3.5)  dark_ev = 3.5;

        gm = uhdr_gm_create(ex[0].width, ex[0].height, dark_k, dark_ev,
                            c.hdr_headroom_ev, c.smp_opt, al);
        if (!gm) {
            rc = S9_ERR_OOM;
        } else {
            rc = uhdr_write_primary_prefix(&in_jpg[0], &ex[0], fused_thumb_jpg, fused_thumb_len,
                                           out_jpg, al, &st.thumb_bytes, &uhdr_locs);
        }
    } else if (ex[0].prefix_end_off <= 2u) {
        uint8_t soi[2] = {0xFFu, 0xD8u};
        if (out_jpg->write(out_jpg->ctx, soi, 2u) != 2u) rc = S9_ERR_IO;
    } else if (ex[0].prefix_end_off <= 65536u) {
        uint8_t *hdr_buf = (uint8_t *)s9_malloc(al, ex[0].prefix_end_off);
        if (!hdr_buf) {
            rc = S9_ERR_OOM;
        } else {
            if (in_jpg[0].seek(in_jpg[0].ctx, 0, S9_SEEK_SET) != 0 ||
                in_jpg[0].read(in_jpg[0].ctx, hdr_buf, ex[0].prefix_end_off) != ex[0].prefix_end_off) {
                rc = S9_ERR_IO;
            } else {
                if (fused_thumb_jpg && fused_thumb_len > 0u &&
                    ex[0].ifd1_thumb_off + fused_thumb_len <= ex[0].prefix_end_off &&
                    ex[0].ifd1_len_field_off + 4u <= ex[0].prefix_end_off) {
                    bool le_exif = (hdr_buf[12] == 'I');
                    memset(hdr_buf + ex[0].ifd1_thumb_off, 0,
                           (ex[0].ifd1_thumb_off + ex[0].ifd1_thumb_cap <= ex[0].prefix_end_off)
                               ? ex[0].ifd1_thumb_cap : fused_thumb_len);
                    memcpy(hdr_buf + ex[0].ifd1_thumb_off, fused_thumb_jpg, fused_thumb_len);
                    wr_tiff32(hdr_buf + ex[0].ifd1_len_field_off, (uint32_t)fused_thumb_len, le_exif);
                    st.thumb_bytes = (uint32_t)fused_thumb_len;
                }
                if (out_jpg->write(out_jpg->ctx, hdr_buf, ex[0].prefix_end_off) != ex[0].prefix_end_off) {
                    rc = S9_ERR_IO;
                }
            }
            s9_free(al, hdr_buf);
        }
    } else {
        /* Large >64KB APPn header: stream in 8KB chunks */
        uint8_t *cbuf = (uint8_t *)s9_malloc(al, 8192u);
        if (!cbuf) rc = S9_ERR_OOM;
        else {
            if (in_jpg[0].seek(in_jpg[0].ctx, 0, S9_SEEK_SET) != 0) rc = S9_ERR_IO;
            uint32_t rem = ex[0].prefix_end_off;
            while (rc == S9_OK && rem > 0u) {
                uint32_t chunk = (rem > 8192u) ? 8192u : rem;
                if (in_jpg[0].read(in_jpg[0].ctx, cbuf, chunk) != chunk ||
                    out_jpg->write(out_jpg->ctx, cbuf, chunk) != chunk) {
                    rc = S9_ERR_IO;
                }
                rem -= chunk;
            }
            s9_free(al, cbuf);
        }
    }

    s9_free(al, fused_thumb_jpg);
    fused_thumb_jpg = NULL;

    /*
     * Step 3: Stream-fuse full-resolution primary JPEGs (write_soi = false since SOI+APPn already written!)
     */
    st.smp_workers_used = 1u;
    if (rc == S9_OK) {
        int64_t p_starts[3] = {0, 0, 0};
        int64_t p_lens[3]   = {0, 0, 0};
        uint8_t enc_q = (c.fast_fuse && c.quality > 88u) ? 88u : c.quality;
        rc = fuse_jpeg_substream(in_jpg, p_starts, p_lens, out_jpg, false,
                                 enc_q, c.deghost_strength, c.fast_fuse, st.shifts,
                                 coarse, luts, c.smp_opt, c.progress_cb, c.progress_ctx,
                                 gm, al, NULL, NULL, &st.smp_workers_used);
        if (rc == S9_OK && gm) {
            jpeg_enc_finish(&gm->enc);
            if (gm->enc.failed || gm->sink.overflow || gm->sink.len < 64u) {
                rc = S9_ERR_IO;
            }
        }
    }

    if (rc == S9_OK && out_jpg->tell) {
        int64_t primary_end = out_jpg->tell(out_jpg->ctx);
        if (primary_end > 0) st.primary_bytes = (uint32_t)primary_end;
    }

    /*
     * Step 4: If Panasonic CIPA APP2 MPF Display Preview (~1440x1080) is present in
     *         all 3 source JPEGs, stream-fuse MPF Image #2 (or verbatim-copy anchor's
     *         MPF2 in Fast Fuse mode).
     */
    uint32_t mp2_start = 0u;
    uint32_t cur_end   = st.primary_bytes;
    static const uint8_t zpad[64] = {0};

    if (rc == S9_OK && has_mpf2 && !gm && st.primary_bytes > 0u) {
        uint8_t ff4[4] = {0xFFu, 0xFFu, 0xFFu, 0xFFu};
        if (out_jpg->write(out_jpg->ctx, ff4, 4u) != 4u) rc = S9_ERR_IO;
        uint32_t cur_off = st.primary_bytes + 4u;
        uint32_t aligned_off = (cur_off + 511u) & ~511u; /* Match native DC-S9 512B sector alignment for MPF2 */
        uint32_t pad_n = aligned_off - cur_off;
        while (rc == S9_OK && pad_n > 0u) {
            uint32_t take = (pad_n > 64u) ? 64u : pad_n;
            if (out_jpg->write(out_jpg->ctx, zpad, take) != take) rc = S9_ERR_IO;
            pad_n -= take;
        }

        mp2_start = aligned_off;
        if (rc == S9_OK && c.fast_fuse && ex[0].mp2_src_size > 0u) {
            uint8_t *cbuf = (uint8_t *)s9_malloc(al, 8192u);
            if (!cbuf) {
                rc = S9_ERR_OOM;
            } else {
                if (in_jpg[0].seek(in_jpg[0].ctx, ex[0].mp2_src_off, S9_SEEK_SET) != 0) {
                    rc = S9_ERR_IO;
                }
                uint32_t rem = ex[0].mp2_src_size;
                while (rc == S9_OK && rem > 0u) {
                    uint32_t chunk = (rem > 8192u) ? 8192u : rem;
                    if (in_jpg[0].read(in_jpg[0].ctx, cbuf, chunk) != chunk ||
                        out_jpg->write(out_jpg->ctx, cbuf, chunk) != chunk) {
                        rc = S9_ERR_IO;
                    }
                    rem -= chunk;
                }
                s9_free(al, cbuf);
            }
        } else if (rc == S9_OK) {
            int64_t m_starts[3] = { ex[0].mp2_src_off, ex[1].mp2_src_off, ex[2].mp2_src_off };
            int64_t m_lens[3]   = { ex[0].mp2_src_size, ex[1].mp2_src_size, ex[2].mp2_src_size };
            s9_align_offset_t mp_sh[3] = {{0, 0, 1.0f}, {0, 0, 1.0f}, {0, 0, 1.0f}};
            /* Scale shifts roughly by ~1440 / full_w (~1/4) */
            for (int k = 1; k < 3; ++k) {
                mp_sh[k].dx = (st.shifts[k].dx * 1440) / (int32_t)ex[0].width;
                mp_sh[k].dy = (st.shifts[k].dy * 1440) / (int32_t)ex[0].width;
            }

            /* Copy MPF2's SOI + APP1 header (e.g. 162 bytes on DC-S9) verbatim from anchor! */
            bool wrote_mp2_prefix = false;
            uint8_t *mp2_hdr = (uint8_t *)s9_malloc(al, 4096u);
            if (mp2_hdr && in_jpg[0].seek(in_jpg[0].ctx, ex[0].mp2_src_off, S9_SEEK_SET) == 0) {
                size_t got = in_jpg[0].read(in_jpg[0].ctx, mp2_hdr, 4096u);
                if (got >= 16u && mp2_hdr[0] == 0xFFu && mp2_hdr[1] == 0xD8u) {
                    size_t pos = 2u;
                    while (pos + 4u <= got && mp2_hdr[pos] == 0xFFu &&
                           ((mp2_hdr[pos + 1u] >= 0xE0u && mp2_hdr[pos + 1u] <= 0xEFu) || mp2_hdr[pos + 1u] == 0xFEu)) {
                        uint16_t sl = rd_be16(mp2_hdr + pos + 2u);
                        if (sl < 2u || pos + 2u + sl > got) break;
                        pos += 2u + (size_t)sl;
                    }
                    if (out_jpg->write(out_jpg->ctx, mp2_hdr, pos) == pos) {
                        wrote_mp2_prefix = true;
                    } else {
                        rc = S9_ERR_IO;
                    }
                }
            }
            s9_free(al, mp2_hdr);
            if (rc == S9_OK) {
                uint32_t mpf_w = 1u;
                rc = fuse_jpeg_substream(in_jpg, m_starts, m_lens, out_jpg, !wrote_mp2_prefix,
                                         90u, c.deghost_strength, false, mp_sh,
                                         coarse, luts, c.smp_opt, NULL, NULL,
                                         NULL, al, NULL, NULL, &mpf_w);
                if (mpf_w > st.smp_workers_used) st.smp_workers_used = mpf_w;
            }
        }

        if (rc == S9_OK && out_jpg->tell) {
            cur_end = (uint32_t)out_jpg->tell(out_jpg->ctx);
            st.mpf_preview_bytes = cur_end - mp2_start;
        }
    }

    /*
     * Step 5: Append Ultra HDR Gain Map (when enabled), pad EOF to 512B sector boundary,
     *         populate `st.mpf_patch`, and patch seekable output streams in-place.
     */
    uint32_t gm_start = 0u;
    if (rc == S9_OK && gm && st.primary_bytes > 0u) {
        /* Place Gain Map immediately after Primary EOI (Padding=0) for strict ISO 21496-1 / libultrahdr */
        gm_start = cur_end;
        if (out_jpg->write(out_jpg->ctx, gm->sink.buf, gm->sink.len) != gm->sink.len) {
            rc = S9_ERR_IO;
        } else {
            st.gainmap_bytes = (uint32_t)gm->sink.len;
            cur_end = gm_start + st.gainmap_bytes;
        }
    }

    if (rc == S9_OK && (has_mpf2 || gm) && st.primary_bytes > 0u && out_jpg->tell) {
        /* Keep Gain Map EOI (FF D9) flush at EOF for GContainer / libultrahdr compatibility;
         * only pad non-Ultra-HDR Panasonic MPF2 files to a 512-byte sector boundary. */
        if (!gm) {
            uint32_t rem512 = cur_end & 511u;
            if (rem512 != 0u) {
                uint32_t tail_pad = 512u - rem512;
                while (tail_pad > 0u) {
                    uint32_t take = (tail_pad > 64u) ? 64u : tail_pad;
                    if (out_jpg->write(out_jpg->ctx, zpad, take) != take) { rc = S9_ERR_IO; break; }
                    tail_pad -= take;
                }
            }
        }

        if (rc == S9_OK) {
            st.mpf_patch.valid = true;
            if (gm) {
                st.mpf_patch.little_endian   = uhdr_locs.mpf_le;
                st.mpf_patch.entry0_size_off = uhdr_locs.e0_sz_off;
                st.mpf_patch.entry0_size_val = st.primary_bytes;
                st.mpf_patch.entry1_size_off = uhdr_locs.e1_sz_off;
                st.mpf_patch.entry1_size_val = st.gainmap_bytes;
                st.mpf_patch.entry1_off_off  = uhdr_locs.e1_off_off;
                st.mpf_patch.entry1_off_val  = gm_start - uhdr_locs.mpf_tiff_off;
                st.mpf_patch.has_entry2      = false;
                st.mpf_patch.has_xmp_gc      = true;
                st.mpf_patch.xmp_body_off    = uhdr_locs.xmp_body_off;
                st.mpf_patch.xmp_body_cap    = uhdr_locs.xmp_body_cap;
                st.mpf_patch.xmp_primary_pad = gm_start - st.primary_bytes;
                st.mpf_patch.xmp_gainmap_len = st.gainmap_bytes;
                memcpy(st.mpf_patch.xmp_about, uhdr_locs.xmp_about, sizeof(st.mpf_patch.xmp_about));
            } else {
                st.mpf_patch.little_endian   = ex[0].mpf_little_endian;
                st.mpf_patch.entry0_size_off = ex[0].mpf_entry0_size_off;
                st.mpf_patch.entry0_size_val = st.primary_bytes;
                st.mpf_patch.entry1_size_off = ex[0].mpf_entry1_size_off;
                st.mpf_patch.entry1_size_val = st.mpf_preview_bytes;
                st.mpf_patch.entry1_off_off  = ex[0].mpf_entry1_off_off;
                st.mpf_patch.entry1_off_val  = mp2_start - ex[0].mpf_tiff_off;
                st.mpf_patch.has_entry2      = false;
                st.mpf_patch.has_xmp_gc      = false;
            }

            /* If output stream supports seek (PC / host), patch APP2 MPF + XMP immediately! */
            if (out_jpg->seek) {
                jpeg_patch_seekable_output(out_jpg, &st.mpf_patch, al);
            }
        }
    }

    uhdr_gm_destroy(gm, al);
    s9_free(al, ex);
    s9_free(al, luts);
    s9_free(al, coarse);
    if (out_stats) *out_stats = st;
    return rc;
}

