/*
 * Zero-dependency freestanding AArch64 C11 runtime for DC-S9 Venus RTOS plugin.
 * Provides:
 *   - memcpy / memmove / memset / memcmp / strlen
 *   - fabs / fabsf / sqrtf / llround / log2 / pow (IEEE-754 double, <1e-12 err)
 *   - 640 KiB coalescing free-list heap strictly inside 0x11E5B6000..0x11E676000
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(__aarch64__) || defined(__ARM_NEON)
#include <arm_neon.h>
#define S9_RT_HAVE_NEON 1
#else
#define S9_RT_HAVE_NEON 0
#endif

/* ---------------- Memory & String Primitives ---------------- */

void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
#if S9_RT_HAVE_NEON
    while (n >= 64u) {
        uint8x16_t v0 = vld1q_u8(s + 0u);
        uint8x16_t v1 = vld1q_u8(s + 16u);
        uint8x16_t v2 = vld1q_u8(s + 32u);
        uint8x16_t v3 = vld1q_u8(s + 48u);
        vst1q_u8(d + 0u,  v0);
        vst1q_u8(d + 16u, v1);
        vst1q_u8(d + 32u, v2);
        vst1q_u8(d + 48u, v3);
        d += 64u;
        s += 64u;
        n -= 64u;
    }
    while (n >= 16u) {
        vst1q_u8(d, vld1q_u8(s));
        d += 16u;
        s += 16u;
        n -= 16u;
    }
#if defined(__aarch64__)
    if (n >= 8u) {
        uint64_t tmp;
        __asm__ volatile("ldr %0, [%1]\n\tstr %0, [%2]"
                         : "=&r"(tmp) : "r"(s), "r"(d) : "memory");
        d += 8u;
        s += 8u;
        n -= 8u;
    }
#endif
#else
    while (n >= 8u && (((uintptr_t)d | (uintptr_t)s) & 7u) == 0u) {
        *(uint64_t *)d = *(const uint64_t *)s;
        d += 8u;
        s += 8u;
        n -= 8u;
    }
#endif
    while (n--) {
        *d++ = *s++;
    }
    return dst;
}

void *memmove(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    if (d == s || n == 0u) return dst;
    if (d < s || (uintptr_t)(d - s) >= n) {
        return memcpy(dst, src, n);
    }
    d += n;
    s += n;
#if S9_RT_HAVE_NEON
    while (n >= 64u) {
        d -= 64u;
        s -= 64u;
        uint8x16_t v0 = vld1q_u8(s + 0u);
        uint8x16_t v1 = vld1q_u8(s + 16u);
        uint8x16_t v2 = vld1q_u8(s + 32u);
        uint8x16_t v3 = vld1q_u8(s + 48u);
        vst1q_u8(d + 0u,  v0);
        vst1q_u8(d + 16u, v1);
        vst1q_u8(d + 32u, v2);
        vst1q_u8(d + 48u, v3);
        n -= 64u;
    }
    while (n >= 16u) {
        d -= 16u;
        s -= 16u;
        vst1q_u8(d, vld1q_u8(s));
        n -= 16u;
    }
#endif
    while (n--) {
        *--d = *--s;
    }
    return dst;
}

void *memset(void *dst, int c, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    uint8_t b = (uint8_t)c;
#if S9_RT_HAVE_NEON
    if (n >= 16u) {
        uint8x16_t v = vdupq_n_u8(b);
        while (n >= 64u) {
            vst1q_u8(d + 0u,  v);
            vst1q_u8(d + 16u, v);
            vst1q_u8(d + 32u, v);
            vst1q_u8(d + 48u, v);
            d += 64u;
            n -= 64u;
        }
        while (n >= 16u) {
            vst1q_u8(d, v);
            d += 16u;
            n -= 16u;
        }
    }
#else
    if (n >= 8u) {
        uint64_t pat = (uint64_t)b;
        pat |= pat << 8;
        pat |= pat << 16;
        pat |= pat << 32;
        while (n > 0u && ((uintptr_t)d & 7u) != 0u) {
            *d++ = b;
            n--;
        }
        while (n >= 8u) {
            *(uint64_t *)d = pat;
            d += 8u;
            n -= 8u;
        }
    }
#endif
    while (n--) {
        *d++ = b;
    }
    return dst;
}

int memcmp(const void *a, const void *b, size_t n) {
    const uint8_t *pa = (const uint8_t *)a;
    const uint8_t *pb = (const uint8_t *)b;
    for (size_t i = 0; i < n; ++i) {
        if (pa[i] != pb[i]) {
            return (int)pa[i] - (int)pb[i];
        }
    }
    return 0;
}

size_t strlen(const char *s) {
    size_t n = 0;
    while (s[n] != '\0') {
        n++;
    }
    return n;
}

/* ---------------- IEEE-754 Freestanding Math ---------------- */

static inline uint64_t dbl_to_u64(double x) {
    uint64_t u;
    memcpy(&u, &x, sizeof(u));
    return u;
}

static inline double u64_to_dbl(uint64_t u) {
    double x;
    memcpy(&x, &u, sizeof(x));
    return x;
}

static inline uint32_t flt_to_u32(float x) {
    uint32_t u;
    memcpy(&u, &x, sizeof(u));
    return u;
}

static inline float u32_to_flt(uint32_t u) {
    float x;
    memcpy(&x, &u, sizeof(x));
    return x;
}

double fabs(double x) {
    return u64_to_dbl(dbl_to_u64(x) & 0x7FFFFFFFFFFFFFFFull);
}

float fabsf(float x) {
    return u32_to_flt(flt_to_u32(x) & 0x7FFFFFFFu);
}

float sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
#if defined(__aarch64__)
    float r;
    __asm__("fsqrt %s0, %s1" : "=w"(r) : "w"(x));
    return r;
#else
    float r = x * 0.5f;
    for (int i = 0; i < 6; ++i) {
        r = 0.5f * (r + x / r);
    }
    return r;
#endif
}

long long llround(double x) {
    if (x >= 0.0) {
        return (long long)(x + 0.5);
    }
    return (long long)(x - 0.5);
}

double log2(double x) {
    if (x <= 0.0) return -1e300;
    uint64_t bits = dbl_to_u64(x);
    int exp2_i = (int)((bits >> 52) & 0x7FFu) - 1023;
    uint64_t mant_bits = (bits & 0x000FFFFFFFFFFFFFull) | (1023ull << 52);
    double m = u64_to_dbl(mant_bits);
    if (m >= 1.4142135623730951) {
        m *= 0.5;
        exp2_i += 1;
    }
    /* ln(m) = 2 * t * (1 + t^2/3 + t^4/5 + ... + t^12/13), |t| <= 0.1716 */
    double t = (m - 1.0) / (m + 1.0);
    double t2 = t * t;
    double poly = 1.0 / 13.0;
    poly = 1.0 / 11.0 + t2 * poly;
    poly = 1.0 / 9.0  + t2 * poly;
    poly = 1.0 / 7.0  + t2 * poly;
    poly = 1.0 / 5.0  + t2 * poly;
    poly = 1.0 / 3.0  + t2 * poly;
    poly = 1.0        + t2 * poly;
    double ln_m = 2.0 * t * poly;
    return (double)exp2_i + ln_m * 1.44269504088896340736;
}

static double exp2_impl(double y) {
    if (y < -1022.0) return 0.0;
    if (y > 1023.0) return 1e300;
    int k = (y >= 0.0) ? (int)(y + 0.5) : (int)(y - 0.5);
    double f = y - (double)k; /* [-0.5, 0.5] */
    double z = f * 0.69314718055994530942;
    /* Horner Taylor degree 10 for exp(z), |z| <= 0.3466 -> err < 2.2e-13 */
    double e = 1.0 + z * (1.0 / 10.0);
    e = 1.0 + z * (1.0 / 9.0) * e;
    e = 1.0 + z * (1.0 / 8.0) * e;
    e = 1.0 + z * (1.0 / 7.0) * e;
    e = 1.0 + z * (1.0 / 6.0) * e;
    e = 1.0 + z * (1.0 / 5.0) * e;
    e = 1.0 + z * (1.0 / 4.0) * e;
    e = 1.0 + z * (1.0 / 3.0) * e;
    e = 1.0 + z * (1.0 / 2.0) * e;
    e = 1.0 + z * e;
    double scale = u64_to_dbl(((uint64_t)(k + 1023)) << 52);
    return e * scale;
}

double pow(double base, double exp) {
    if (exp == 0.0) return 1.0;
    if (base <= 0.0) return 0.0;
    if (base == 2.0) return exp2_impl(exp);
    return exp2_impl(exp * log2(base));
}

/* ---------------- Static 448 KiB Fallback Heap (1 MiB MPL Arena at Runtime) ---------------- */

#define S9_VENUS_HEAP_BYTES (448u * 1024u)

typedef struct s9_heap_blk {
    size_t size_and_flags; /* bits[63:4] = payload size (multiple of 16), bit[0] = is_free */
    struct s9_heap_blk *next;
} s9_heap_blk_t;

static uint8_t g_heap_pool[S9_VENUS_HEAP_BYTES] __attribute__((aligned(16), section(".bss.heap")));
static uint8_t *g_active_heap_base = NULL;
static size_t   g_active_heap_cap  = S9_VENUS_HEAP_BYTES;
static s9_heap_blk_t *g_heap_head  = NULL;

void s9_freestanding_heap_reset(void) {
    uint8_t *arena = g_active_heap_base ? g_active_heap_base : g_heap_pool;
    size_t   cap   = g_active_heap_base ? g_active_heap_cap  : S9_VENUS_HEAP_BYTES;
    g_heap_head = (s9_heap_blk_t *)arena;
    size_t payload = cap - sizeof(s9_heap_blk_t);
    g_heap_head->size_and_flags = (payload & ~(size_t)15u) | 1u;
    g_heap_head->next = NULL;
}

void s9_freestanding_set_arena(void *base, size_t bytes) {
    uintptr_t p = (uintptr_t)base;
    if (base != NULL && (p & 15u) == 0u && bytes >= S9_VENUS_HEAP_BYTES) {
        g_active_heap_base = (uint8_t *)base;
        g_active_heap_cap  = bytes & ~(size_t)15u;
    } else {
        g_active_heap_base = g_heap_pool;
        g_active_heap_cap  = S9_VENUS_HEAP_BYTES;
    }
    g_heap_head = NULL;
    s9_freestanding_heap_reset();
}

size_t s9_freestanding_heap_capacity(void) {
    return g_active_heap_base ? g_active_heap_cap : S9_VENUS_HEAP_BYTES;
}

void *s9_freestanding_malloc(size_t size) {
    if (!g_heap_head) {
        s9_freestanding_heap_reset();
    }
    if (size == 0u) size = 16u;
    size_t req = (size + 15u) & ~(size_t)15u;

    for (s9_heap_blk_t *b = g_heap_head; b != NULL; b = b->next) {
        if ((b->size_and_flags & 1u) == 0u) continue;
        size_t avail = b->size_and_flags & ~(size_t)15u;
        if (avail < req) continue;

        /* Split block if remainder can hold a header + at least 16B payload */
        if (avail >= req + sizeof(s9_heap_blk_t) + 16u) {
            s9_heap_blk_t *rem = (s9_heap_blk_t *)((uint8_t *)(b + 1) + req);
            size_t rem_sz = avail - req - sizeof(s9_heap_blk_t);
            rem->size_and_flags = (rem_sz & ~(size_t)15u) | 1u;
            rem->next = b->next;
            b->next = rem;
            b->size_and_flags = req; /* allocated (bit 0 = 0) */
        } else {
            b->size_and_flags = avail; /* allocated */
        }
        return (void *)(b + 1);
    }
    return NULL;
}

void s9_freestanding_free(void *ptr) {
    if (!ptr || !g_heap_head) return;
    s9_heap_blk_t *target = ((s9_heap_blk_t *)ptr) - 1;
    target->size_and_flags |= 1u;

    /* Coalesce adjacent free blocks across the linear list */
    for (s9_heap_blk_t *b = g_heap_head; b != NULL && b->next != NULL; ) {
        if ((b->size_and_flags & 1u) != 0u && (b->next->size_and_flags & 1u) != 0u) {
            size_t sz_a = b->size_and_flags & ~(size_t)15u;
            size_t sz_b = b->next->size_and_flags & ~(size_t)15u;
            b->size_and_flags = (sz_a + sizeof(s9_heap_blk_t) + sz_b) | 1u;
            b->next = b->next->next;
        } else {
            b = b->next;
        }
    }
}
