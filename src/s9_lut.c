#include "s9hdr/s9hdr_lut.h"
#include "s9hdr/s9hdr.h"

#include <string.h>

/* ---------------- Small ASCII Helpers (Zero Libc Locale/Stdio) ---------------- */

static char ascii_upper(char c) {
    return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c;
}

static bool ascii_ieq_n(const char *a, size_t alen, const char *b_upper) {
    size_t blen = strlen(b_upper);
    if (alen != blen) return false;
    for (size_t i = 0u; i < alen; ++i) {
        if (ascii_upper(a[i]) != b_upper[i]) return false;
    }
    return true;
}

static int ascii_icmp(const char *a, const char *b) {
    for (;;) {
        unsigned char ca = (unsigned char)ascii_upper(*a);
        unsigned char cb = (unsigned char)ascii_upper(*b);
        if (ca != cb) return (int)ca - (int)cb;
        if (ca == 0u) return 0;
        a++;
        b++;
    }
}

static void copy_trimmed_quoted(char *dst, size_t cap, const char *src, size_t len) {
    if (!dst || cap == 0u) return;
    while (len > 0u && (*src == ' ' || *src == '\t')) { src++; len--; }
    while (len > 0u && (src[len - 1u] == ' ' || src[len - 1u] == '\t' ||
                        src[len - 1u] == '\r' || src[len - 1u] == '\n')) {
        len--;
    }
    if (len >= 2u &&
        ((src[0] == '"' && src[len - 1u] == '"') ||
         (src[0] == '\'' && src[len - 1u] == '\''))) {
        src++;
        len -= 2u;
    }
    if (len >= cap) len = cap - 1u;
    memcpy(dst, src, len);
    dst[len] = '\0';
}

/* Parse a finite float from ASCII; advances *pp past the token. Returns true on success. */
static bool parse_float_tok(const char **pp, const char *end, float *out_v) {
    const char *p = *pp;
    while (p < end && (*p == ' ' || *p == '\t')) p++;
    if (p >= end) return false;

    bool neg = false;
    if (*p == '-') { neg = true; p++; }
    else if (*p == '+') { p++; }

    uint64_t mant = 0u;
    int frac_digits = 0;
    int total_digits = 0;
    bool seen_dot = false;

    while (p < end) {
        char c = *p;
        if (c >= '0' && c <= '9') {
            total_digits++;
            if (mant < 100000000000000000ULL) { /* 17 significant digits */
                mant = mant * 10u + (uint64_t)(c - '0');
                if (seen_dot) frac_digits++;
            } else if (!seen_dot) {
                frac_digits--;
            }
            p++;
        } else if (c == '.' && !seen_dot) {
            seen_dot = true;
            p++;
        } else {
            break;
        }
    }
    if (total_digits == 0) return false;

    int exp10 = -frac_digits;
    if (p < end && (*p == 'e' || *p == 'E')) {
        const char *ep = p + 1;
        bool eneg = false;
        if (ep < end && *ep == '-') { eneg = true; ep++; }
        else if (ep < end && *ep == '+') { ep++; }
        int eval = 0;
        int edigits = 0;
        while (ep < end && *ep >= '0' && *ep <= '9') {
            if (eval < 1000) eval = eval * 10 + (*ep - '0');
            edigits++;
            ep++;
        }
        if (edigits > 0) {
            exp10 += eneg ? -eval : eval;
            p = ep;
        }
    }

    double val = (double)mant;
    if (exp10 > 0) {
        int e = exp10;
        if (e > 38) e = 38;
        while (e >= 8) { val *= 1e8; e -= 8; }
        while (e > 0)  { val *= 10.0; e--; }
    } else if (exp10 < 0) {
        int e = -exp10;
        if (e > 38) {
            val = 0.0;
        } else {
            while (e >= 8) { val *= 1e-8; e -= 8; }
            while (e > 0)  { val *= 0.1; e--; }
        }
    }
    if (neg) val = -val;
    /* Guard against float overflow to +-Inf (which would poison DOMAIN math with NaN) */
    if (val > 1.0e30) val = 1.0e30;
    else if (val < -1.0e30) val = -1.0e30;
    *out_v = (float)val;
    *pp = p;
    return true;
}

static bool parse_u32_tok(const char **pp, const char *end, uint32_t *out_v) {
    const char *p = *pp;
    while (p < end && (*p == ' ' || *p == '\t')) p++;
    if (p >= end || *p < '0' || *p > '9') return false;
    uint32_t v = 0u;
    while (p < end && *p >= '0' && *p <= '9') {
        if (v < 100000000u) v = v * 10u + (uint32_t)(*p - '0');
        p++;
    }
    *out_v = v;
    *pp = p;
    return true;
}

static float clamp01(float x) {
    /* NaN-safe clamp: !(x > 0.0f) catches NaN, -Inf, negative values, and -0.0f */
    if (!(x > 0.0f)) return 0.0f;
    if (x >= 1.0f) return 1.0f;
    return x;
}

/* ---------------- PhotoStyle Tag & Extension Helpers ---------------- */

static bool str_eq(const char *a, const char *b) {
    while (*a && *b) {
        if (*a != *b) return false;
        a++;
        b++;
    }
    return (*a == *b);
}

uint8_t s9_lut_parse_photostyle_tag(const char *tag, size_t len) {
    if (!tag || len == 0u) return (uint8_t)S9_PS_UNKNOWN;
    char norm[24];
    size_t n = 0u;
    for (size_t i = 0u; i < len && n + 1u < sizeof(norm); ++i) {
        char c = tag[i];
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) {
            norm[n++] = ascii_upper(c);
        }
    }
    norm[n] = '\0';
    if (n == 0u) return (uint8_t)S9_PS_UNKNOWN;

    if (str_eq(norm, "VLOG")) return (uint8_t)S9_PS_VLOG;
    if (str_eq(norm, "STD") || str_eq(norm, "STANDARD")) return (uint8_t)S9_PS_STD;
    if (str_eq(norm, "VIVID")) return (uint8_t)S9_PS_VIVID;
    if (str_eq(norm, "NAT") || str_eq(norm, "NATURAL")) return (uint8_t)S9_PS_NAT;
    if (str_eq(norm, "FLAT")) return (uint8_t)S9_PS_FLAT;
    if (str_eq(norm, "LANDSCAPE") || str_eq(norm, "SCENERY")) return (uint8_t)S9_PS_LANDSCAPE;
    if (str_eq(norm, "PORTRAIT")) return (uint8_t)S9_PS_PORTRAIT;
    if (str_eq(norm, "MONO") || str_eq(norm, "MONOCHROME")) return (uint8_t)S9_PS_MONO;
    if (str_eq(norm, "LMONO")) return (uint8_t)S9_PS_L_MONO;
    if (str_eq(norm, "LMONOD")) return (uint8_t)S9_PS_L_MONO_D;
    if (str_eq(norm, "LMONOS")) return (uint8_t)S9_PS_L_MONO_S;
    if (str_eq(norm, "LEICAMONO") || str_eq(norm, "LEICAMONOCHROME")) return (uint8_t)S9_PS_LEICA_MONO;
    if (str_eq(norm, "CINED2") || str_eq(norm, "CINELIKED2")) return (uint8_t)S9_PS_CINED2;
    if (str_eq(norm, "CINEV2") || str_eq(norm, "CINELIKEV2")) return (uint8_t)S9_PS_CINEV2;
    if (str_eq(norm, "LIKE709") || str_eq(norm, "709LIKE")) return (uint8_t)S9_PS_LIKE709;
    if (str_eq(norm, "LCLASSICNEO") || str_eq(norm, "CLASSICNEO")) return (uint8_t)S9_PS_L_CLASSIC_NEO;
    if (str_eq(norm, "ARRILOGC3") || str_eq(norm, "LOGC3")) return (uint8_t)S9_PS_ARRI_LOGC3;
    if (str_eq(norm, "REALTIMELUT") || str_eq(norm, "LUT")) return (uint8_t)S9_PS_REALTIME_LUT;
    return (uint8_t)S9_PS_UNKNOWN;
}

const char *s9_lut_photostyle_name(uint8_t ps_id) {
    switch ((s9_photostyle_id_t)ps_id) {
        case S9_PS_STD:           return "STD";
        case S9_PS_VIVID:         return "VIVID";
        case S9_PS_NAT:           return "NAT";
        case S9_PS_MONO:          return "MONO";
        case S9_PS_LANDSCAPE:     return "SCEN";
        case S9_PS_PORTRAIT:      return "PORT";
        case S9_PS_FLAT:          return "FLAT";
        case S9_PS_VLOG:          return "V-LOG";
        case S9_PS_L_MONO:        return "L.MONO";
        case S9_PS_L_MONO_D:      return "L.MONOD";
        case S9_PS_LIKE709:       return "709L";
        case S9_PS_CINED2:        return "CNED2";
        case S9_PS_CINEV2:        return "CNEV2";
        case S9_PS_L_MONO_S:      return "L.MONOS";
        case S9_PS_L_CLASSIC_NEO: return "CLNEO";
        case S9_PS_LEICA_MONO:    return "LEICA";
        case S9_PS_REALTIME_LUT:  return "RTLUT";
        case S9_PS_ARRI_LOGC3:    return "LOGC3";
        default:                  return "---";
    }
}

bool s9_lut_is_supported_ext(const char *filename) {
    if (!filename) return false;
    const char *dot = NULL;
    for (const char *p = filename; *p; ++p) {
        if (*p == '.') dot = p;
    }
    if (!dot || dot[1] == '\0') return false;
    size_t elen = strlen(dot + 1);
    return ascii_ieq_n(dot + 1, elen, "CUBE") ||
           ascii_ieq_n(dot + 1, elen, "CUB")  ||
           ascii_ieq_n(dot + 1, elen, "VLT");
}

/* ---------------- Streaming Line Parser (.cube / .cub / .vlt) ---------------- */

typedef struct lut_parse_state {
    s9_lut_meta_t *meta;
    float         *out_rgb;          /* NULL in header-only mode */
    size_t         out_cap_floats;
    size_t         expected_triplets;
    size_t         parsed_triplets;
    bool           header_only;
    bool           seen_data;
    int            err;
} lut_parse_state_t;

static void meta_init_defaults(s9_lut_meta_t *m) {
    memset(m, 0, sizeof(*m));
    m->base_ps_id = (uint8_t)S9_PS_UNKNOWN;
    m->domain_min[0] = m->domain_min[1] = m->domain_min[2] = 0.0f;
    m->domain_max[0] = m->domain_max[1] = m->domain_max[2] = 1.0f;
}

static void process_lut_line(lut_parse_state_t *st, const char *line, size_t len) {
    if (st->err != S9_OK) return;
    if (st->header_only && st->seen_data) return;

    while (len > 0u && (*line == ' ' || *line == '\t')) { line++; len--; }
    while (len > 0u && (line[len - 1u] == '\r' || line[len - 1u] == '\n' ||
                        line[len - 1u] == ' ' || line[len - 1u] == '\t')) {
        len--;
    }
    if (len == 0u) return;

    /* Special Panasonic metadata comment: #LUMIXPHOTOSTYLE <TAG> */
    if (line[0] == '#') {
        const char *p = line + 1;
        size_t rem = len - 1u;
        while (rem > 0u && (*p == ' ' || *p == '\t')) { p++; rem--; }
        size_t klen = 0u;
        while (klen < rem && p[klen] != ' ' && p[klen] != '\t' && p[klen] != ':' && p[klen] != '=') {
            klen++;
        }
        if (ascii_ieq_n(p, klen, "LUMIXPHOTOSTYLE") ||
            ascii_ieq_n(p, klen, "LUMIX_PHOTO_STYLE") ||
            ascii_ieq_n(p, klen, "PHOTOSTYLE")) {
            const char *v = p + klen;
            size_t vlen = rem - klen;
            while (vlen > 0u && (*v == ' ' || *v == '\t' || *v == ':' || *v == '=')) { v++; vlen--; }
            copy_trimmed_quoted(st->meta->base_ps_tag, sizeof(st->meta->base_ps_tag), v, vlen);
            st->meta->base_ps_id = s9_lut_parse_photostyle_tag(st->meta->base_ps_tag,
                                                               strlen(st->meta->base_ps_tag));
        }
        return;
    }

    const char *end = line + len;

    /* Numeric triplet row? Fast check: starts with digit, '-', '+', or '.' */
    char c0 = line[0];
    if ((c0 >= '0' && c0 <= '9') || c0 == '-' || c0 == '+' || c0 == '.') {
        st->seen_data = true;
        if (st->header_only) return;

        if (st->meta->lut_size == 0u) {
            /* Default VariCam .vlt size if header omitted LUT_3D_SIZE */
            if (st->meta->is_vlt) {
                st->meta->lut_size = 17u;
                st->expected_triplets = 17u * 17u * 17u;
            } else {
                st->err = S9_ERR_FORMAT;
                return;
            }
        }
        if (st->expected_triplets == 0u) {
            size_t n = st->meta->lut_size;
            st->expected_triplets = n * n * n;
        }
        if (st->expected_triplets * 3u > st->out_cap_floats) {
            st->err = S9_ERR_OOM;
            return;
        }
        if (st->parsed_triplets >= st->expected_triplets) {
            return; /* Ignore trailing padding lines if any */
        }

        const char *p = line;
        float rgb[3];
        if (!parse_float_tok(&p, end, &rgb[0]) ||
            !parse_float_tok(&p, end, &rgb[1]) ||
            !parse_float_tok(&p, end, &rgb[2])) {
            st->err = S9_ERR_FORMAT;
            return;
        }

        /* Auto-detect Panasonic VariCam .vlt 12-bit integer data (0..4095) */
        if (st->meta->is_vlt ||
            (st->parsed_triplets == 0u && !st->meta->has_domain &&
             (rgb[0] > 4.0f || rgb[1] > 4.0f || rgb[2] > 4.0f))) {
            st->meta->is_vlt = 1u;
            const float inv4095 = 1.0f / 4095.0f;
            rgb[0] *= inv4095;
            rgb[1] *= inv4095;
            rgb[2] *= inv4095;
        } else if (st->meta->has_domain) {
            for (int c = 0; c < 3; ++c) {
                float span = st->meta->domain_max[c] - st->meta->domain_min[c];
                if (span > 1e-6f) {
                    rgb[c] = (rgb[c] - st->meta->domain_min[c]) / span;
                }
            }
        }

        size_t off = st->parsed_triplets * 3u;
        st->out_rgb[off + 0u] = clamp01(rgb[0]);
        st->out_rgb[off + 1u] = clamp01(rgb[1]);
        st->out_rgb[off + 2u] = clamp01(rgb[2]);
        st->parsed_triplets++;
        return;
    }

    /* Keyword directive */
    size_t klen = 0u;
    while (klen < len && line[klen] != ' ' && line[klen] != '\t') klen++;
    const char *val = line + klen;
    size_t vlen = len - klen;
    while (vlen > 0u && (*val == ' ' || *val == '\t')) { val++; vlen--; }

    if (ascii_ieq_n(line, klen, "TITLE")) {
        copy_trimmed_quoted(st->meta->title, sizeof(st->meta->title), val, vlen);
    } else if (ascii_ieq_n(line, klen, "LUT_3D_SIZE")) {
        uint32_t sz = 0u;
        const char *p = val;
        if (!parse_u32_tok(&p, end, &sz) || sz < S9_LUT_MIN_SIZE || sz > S9_LUT_MAX_SIZE) {
            st->err = S9_ERR_UNSUPPORTED_FORMAT;
            return;
        }
        st->meta->lut_size = (uint8_t)sz;
        st->expected_triplets = (size_t)sz * (size_t)sz * (size_t)sz;
    } else if (ascii_ieq_n(line, klen, "LUT_1D_SIZE")) {
        /* 1D-only LUTs are not supported for 3D ISP injection */
        if (st->meta->lut_size == 0u) {
            st->err = S9_ERR_UNSUPPORTED_FORMAT;
        }
    } else if (ascii_ieq_n(line, klen, "LUT_3D_INPUT_RANGE")) {
        /* Panasonic VariCam .vlt marker */
        st->meta->is_vlt = 1u;
    } else if (ascii_ieq_n(line, klen, "DOMAIN_MIN")) {
        const char *p = val;
        float d[3];
        if (parse_float_tok(&p, end, &d[0]) &&
            parse_float_tok(&p, end, &d[1]) &&
            parse_float_tok(&p, end, &d[2])) {
            st->meta->domain_min[0] = d[0];
            st->meta->domain_min[1] = d[1];
            st->meta->domain_min[2] = d[2];
            st->meta->has_domain = 1u;
        }
    } else if (ascii_ieq_n(line, klen, "DOMAIN_MAX")) {
        const char *p = val;
        float d[3];
        if (parse_float_tok(&p, end, &d[0]) &&
            parse_float_tok(&p, end, &d[1]) &&
            parse_float_tok(&p, end, &d[2])) {
            st->meta->domain_max[0] = d[0];
            st->meta->domain_max[1] = d[1];
            st->meta->domain_max[2] = d[2];
            st->meta->has_domain = 1u;
        }
    }
}

static int parse_lut_mem_internal(const uint8_t *buf, size_t len,
                                  bool header_only,
                                  s9_lut_meta_t *out_meta,
                                  float *out_rgb, size_t out_rgb_cap_floats) {
    if (!buf || !out_meta) return S9_ERR_INVALID_ARG;
    if (!header_only && (!out_rgb || out_rgb_cap_floats == 0u)) return S9_ERR_INVALID_ARG;

    meta_init_defaults(out_meta);
    lut_parse_state_t st;
    memset(&st, 0, sizeof(st));
    st.meta = out_meta;
    st.out_rgb = out_rgb;
    st.out_cap_floats = out_rgb_cap_floats;
    st.header_only = header_only;
    st.err = S9_OK;

    /* Skip UTF-8 BOM if present */
    size_t pos = 0u;
    if (len >= 3u && buf[0] == 0xEFu && buf[1] == 0xBBu && buf[2] == 0xBFu) {
        pos = 3u;
    }

    while (pos < len && st.err == S9_OK) {
        size_t lstart = pos;
        while (pos < len && buf[pos] != '\n') pos++;
        size_t llen = pos - lstart;
        if (pos < len && buf[pos] == '\n') pos++;
        process_lut_line(&st, (const char *)(buf + lstart), llen);
        if (header_only && st.seen_data) break;
    }

    if (st.err != S9_OK) return st.err;
    if (out_meta->lut_size == 0u) {
        if (out_meta->is_vlt) out_meta->lut_size = 17u;
        else return S9_ERR_FORMAT;
    }
    if (!header_only && st.parsed_triplets != st.expected_triplets) {
        return S9_ERR_FORMAT;
    }
    return S9_OK;
}

int s9_lut_probe_header_mem(const uint8_t *buf, size_t len, s9_lut_meta_t *out_meta) {
    return parse_lut_mem_internal(buf, len, true, out_meta, NULL, 0u);
}

int s9_lut_parse_mem(const uint8_t *buf, size_t len,
                     s9_lut_meta_t *out_meta,
                     float *out_rgb, size_t out_rgb_cap_floats) {
    return parse_lut_mem_internal(buf, len, false, out_meta, out_rgb, out_rgb_cap_floats);
}

int s9_lut_probe_header_io(s9_io_t *io, s9_lut_meta_t *out_meta) {
    if (!io || !io->read || !out_meta) return S9_ERR_INVALID_ARG;
    uint8_t hdr[512];
    size_t got = io->read(io->ctx, hdr, sizeof(hdr));
    if (got == 0u) return S9_ERR_IO;
    return s9_lut_probe_header_mem(hdr, got, out_meta);
}

int s9_lut_parse_io(s9_io_t *io,
                    s9_lut_meta_t *out_meta,
                    float *out_rgb, size_t out_rgb_cap_floats) {
    if (!io || !io->read || !out_meta || !out_rgb || out_rgb_cap_floats == 0u) {
        return S9_ERR_INVALID_ARG;
    }

    meta_init_defaults(out_meta);
    lut_parse_state_t st;
    memset(&st, 0, sizeof(st));
    st.meta = out_meta;
    st.out_rgb = out_rgb;
    st.out_cap_floats = out_rgb_cap_floats;
    st.header_only = false;
    st.err = S9_OK;

    /* Stack-light streaming buffer (512 + 192 < 750 B -> satisfies -Wframe-larger-than=1024) */
    uint8_t chunk[512];
    char line_buf[192];
    size_t line_len = 0u;
    bool first_chunk = true;

    for (;;) {
        size_t got = io->read(io->ctx, chunk, sizeof(chunk));
        if (got == 0u) break;
        size_t i = 0u;
        if (first_chunk) {
            first_chunk = false;
            if (got >= 3u && chunk[0] == 0xEFu && chunk[1] == 0xBBu && chunk[2] == 0xBFu) {
                i = 3u;
            }
        }
        for (; i < got && st.err == S9_OK; ++i) {
            char c = (char)chunk[i];
            if (c == '\n') {
                process_lut_line(&st, line_buf, line_len);
                line_len = 0u;
            } else if (line_len + 1u < sizeof(line_buf)) {
                line_buf[line_len++] = c;
            }
        }
        if (st.err != S9_OK) return st.err;
    }
    if (line_len > 0u && st.err == S9_OK) {
        process_lut_line(&st, line_buf, line_len);
    }
    if (st.err != S9_OK) return st.err;
    if (out_meta->lut_size == 0u || st.parsed_triplets != st.expected_triplets) {
        return S9_ERR_FORMAT;
    }
    return S9_OK;
}

/* ---------------- Tetrahedral 3D LUT Evaluation & Resampling ---------------- */

static inline const float *cube_node(const float *cube, uint32_t n, uint32_t r, uint32_t g, uint32_t b) {
    return cube + (size_t)(((b * n + g) * n + r) * 3u);
}

void s9_lut_eval_tetrahedral(const float *cube_rgb, uint32_t n,
                             float r, float g, float b,
                             float out_rgb[3]) {
    if (!cube_rgb || n < 2u || !out_rgb) return;
    float scale = (float)(n - 1u);
    float rx = clamp01(r) * scale;
    float gx = clamp01(g) * scale;
    float bx = clamp01(b) * scale;

    uint32_t r0 = (uint32_t)rx;
    uint32_t g0 = (uint32_t)gx;
    uint32_t b0 = (uint32_t)bx;
    if (r0 >= n - 1u) r0 = n - 2u;
    if (g0 >= n - 1u) g0 = n - 2u;
    if (b0 >= n - 1u) b0 = n - 2u;

    uint32_t r1 = r0 + 1u;
    uint32_t g1 = g0 + 1u;
    uint32_t b1 = b0 + 1u;

    float dr = rx - (float)r0;
    float dg = gx - (float)g0;
    float db = bx - (float)b0;

    const float *c000 = cube_node(cube_rgb, n, r0, g0, b0);
    const float *c111 = cube_node(cube_rgb, n, r1, g1, b1);
    const float *ca;
    const float *cb;
    float w0, wa, wb, w1;

    /* 6-simplex tetrahedral decomposition of unit cube */
    if (dr >= dg) {
        if (dg >= db) {
            /* T1: dr >= dg >= db */
            ca = cube_node(cube_rgb, n, r1, g0, b0);
            cb = cube_node(cube_rgb, n, r1, g1, b0);
            w0 = 1.0f - dr; wa = dr - dg; wb = dg - db; w1 = db;
        } else if (dr >= db) {
            /* T2: dr >= db > dg */
            ca = cube_node(cube_rgb, n, r1, g0, b0);
            cb = cube_node(cube_rgb, n, r1, g0, b1);
            w0 = 1.0f - dr; wa = dr - db; wb = db - dg; w1 = dg;
        } else {
            /* T3: db > dr >= dg */
            ca = cube_node(cube_rgb, n, r0, g0, b1);
            cb = cube_node(cube_rgb, n, r1, g0, b1);
            w0 = 1.0f - db; wa = db - dr; wb = dr - dg; w1 = dg;
        }
    } else {
        if (db >= dg) {
            /* T4: db >= dg > dr */
            ca = cube_node(cube_rgb, n, r0, g0, b1);
            cb = cube_node(cube_rgb, n, r0, g1, b1);
            w0 = 1.0f - db; wa = db - dg; wb = dg - dr; w1 = dr;
        } else if (db >= dr) {
            /* T5: dg > db >= dr */
            ca = cube_node(cube_rgb, n, r0, g1, b0);
            cb = cube_node(cube_rgb, n, r0, g1, b1);
            w0 = 1.0f - dg; wa = dg - db; wb = db - dr; w1 = dr;
        } else {
            /* T6: dg > dr > db */
            ca = cube_node(cube_rgb, n, r0, g1, b0);
            cb = cube_node(cube_rgb, n, r1, g1, b0);
            w0 = 1.0f - dg; wa = dg - dr; wb = dr - db; w1 = db;
        }
    }

    for (int ch = 0; ch < 3; ++ch) {
        out_rgb[ch] = clamp01(w0 * c000[ch] + wa * ca[ch] + wb * cb[ch] + w1 * c111[ch]);
    }
}

void s9_lut_apply_opacity(float *cube_rgb, uint32_t n, uint8_t opacity_pct) {
    if (!cube_rgb || n < 2u || opacity_pct >= 100u) return;
    float alpha = (float)opacity_pct * 0.01f;
    float inv_a = 1.0f - alpha;
    float inv_n = 1.0f / (float)(n - 1u);

    for (uint32_t b = 0u; b < n; ++b) {
        float bf = (float)b * inv_n;
        for (uint32_t g = 0u; g < n; ++g) {
            float gf = (float)g * inv_n;
            for (uint32_t r = 0u; r < n; ++r) {
                float rf = (float)r * inv_n;
                float *p = cube_rgb + (size_t)(((b * n + g) * n + r) * 3u);
                p[0] = clamp01(inv_a * rf + alpha * p[0]);
                p[1] = clamp01(inv_a * gf + alpha * p[1]);
                p[2] = clamp01(inv_a * bf + alpha * p[2]);
            }
        }
    }
}

int s9_lut_compose(const float *lut1, uint32_t n1, uint8_t op1_pct,
                   const float *lut2, uint32_t n2, uint8_t op2_pct,
                   float *out_rgb, uint32_t out_n) {
    if (!out_rgb || out_n < S9_LUT_MIN_SIZE || out_n > S9_LUT_MAX_SIZE) {
        return S9_ERR_INVALID_ARG;
    }
    if (lut1 && (n1 < S9_LUT_MIN_SIZE || n1 > S9_LUT_MAX_SIZE)) return S9_ERR_INVALID_ARG;
    if (lut2 && (n2 < S9_LUT_MIN_SIZE || n2 > S9_LUT_MAX_SIZE)) return S9_ERR_INVALID_ARG;

    float a1 = (op1_pct >= 100u) ? 1.0f : ((float)op1_pct * 0.01f);
    float a2 = (op2_pct >= 100u) ? 1.0f : ((float)op2_pct * 0.01f);
    float inv_n = 1.0f / (float)(out_n - 1u);

    for (uint32_t b = 0u; b < out_n; ++b) {
        float bf = (float)b * inv_n;
        for (uint32_t g = 0u; g < out_n; ++g) {
            float gf = (float)g * inv_n;
            for (uint32_t r = 0u; r < out_n; ++r) {
                float cur[3] = { (float)r * inv_n, gf, bf };
                if (lut1 && op1_pct > 0u) {
                    float t[3];
                    s9_lut_eval_tetrahedral(lut1, n1, cur[0], cur[1], cur[2], t);
                    cur[0] = (1.0f - a1) * cur[0] + a1 * t[0];
                    cur[1] = (1.0f - a1) * cur[1] + a1 * t[1];
                    cur[2] = (1.0f - a1) * cur[2] + a1 * t[2];
                }
                if (lut2 && op2_pct > 0u) {
                    float t[3];
                    s9_lut_eval_tetrahedral(lut2, n2, cur[0], cur[1], cur[2], t);
                    cur[0] = (1.0f - a2) * cur[0] + a2 * t[0];
                    cur[1] = (1.0f - a2) * cur[1] + a2 * t[1];
                    cur[2] = (1.0f - a2) * cur[2] + a2 * t[2];
                }
                float *dst = out_rgb + (size_t)(((b * out_n + g) * out_n + r) * 3u);
                dst[0] = clamp01(cur[0]);
                dst[1] = clamp01(cur[1]);
                dst[2] = clamp01(cur[2]);
            }
        }
    }
    return S9_OK;
}

int s9_lut_resample_to_u16(const float *src_rgb, uint32_t src_n,
                           uint32_t dst_n, uint16_t max_val,
                           uint16_t *dst_u16) {
    if (!src_rgb || !dst_u16 || src_n < S9_LUT_MIN_SIZE || dst_n < S9_LUT_MIN_SIZE ||
        src_n > S9_LUT_MAX_SIZE || dst_n > S9_LUT_MAX_SIZE || max_val == 0u) {
        return S9_ERR_INVALID_ARG;
    }

    float scale = (float)max_val;
    if (src_n == dst_n) {
        size_t total = (size_t)dst_n * (size_t)dst_n * (size_t)dst_n * 3u;
        for (size_t i = 0u; i < total; ++i) {
            uint32_t q = (uint32_t)(clamp01(src_rgb[i]) * scale + 0.5f);
            if (q > max_val) q = max_val;
            dst_u16[i] = (uint16_t)q;
        }
        return S9_OK;
    }

    float inv_d = 1.0f / (float)(dst_n - 1u);
    for (uint32_t b = 0u; b < dst_n; ++b) {
        float bf = (float)b * inv_d;
        for (uint32_t g = 0u; g < dst_n; ++g) {
            float gf = (float)g * inv_d;
            for (uint32_t r = 0u; r < dst_n; ++r) {
                float rgb[3];
                s9_lut_eval_tetrahedral(src_rgb, src_n, (float)r * inv_d, gf, bf, rgb);
                uint16_t *dst = dst_u16 + (size_t)(((b * dst_n + g) * dst_n + r) * 3u);
                for (int c = 0; c < 3; ++c) {
                    uint32_t q = (uint32_t)(rgb[c] * scale + 0.5f);
                    if (q > max_val) q = max_val;
                    dst[c] = (uint16_t)q;
                }
            }
        }
    }
    return S9_OK;
}

int s9_lut_resample_to_venus_tdl17(const float *src_rgb, uint32_t src_n,
                                   uint32_t *dst_r, uint32_t *dst_g, uint32_t *dst_b) {
    if (!src_rgb || !dst_r || !dst_g || !dst_b ||
        src_n < S9_LUT_MIN_SIZE || src_n > S9_LUT_MAX_SIZE) {
        return S9_ERR_INVALID_ARG;
    }

    const uint32_t N = S9_LUT_VENUS_TDL_SIZE; /* 17 */
    const float inv_d = 1.0f / (float)(N - 1u);
    const double scale = (double)S9_LUT_VENUS_TDL_MAX_VAL; /* 2^21 - 1 = 2097151 */

    for (uint32_t b = 0u; b < N; ++b) {
        float bf = (float)b * inv_d;
        for (uint32_t g = 0u; g < N; ++g) {
            float gf = (float)g * inv_d;
            for (uint32_t r = 0u; r < N; ++r) {
                float rgb[3];
                if (src_n == N) {
                    const float *p = cube_node(src_rgb, N, r, g, b);
                    rgb[0] = clamp01(p[0]);
                    rgb[1] = clamp01(p[1]);
                    rgb[2] = clamp01(p[2]);
                } else {
                    s9_lut_eval_tetrahedral(src_rgb, src_n, (float)r * inv_d, gf, bf, rgb);
                }
                size_t idx = (size_t)((b * N + g) * N + r);
                uint32_t qr = (uint32_t)((double)rgb[0] * scale + 0.5);
                uint32_t qg = (uint32_t)((double)rgb[1] * scale + 0.5);
                uint32_t qb = (uint32_t)((double)rgb[2] * scale + 0.5);
                if (qr > S9_LUT_VENUS_TDL_MAX_VAL) qr = S9_LUT_VENUS_TDL_MAX_VAL;
                if (qg > S9_LUT_VENUS_TDL_MAX_VAL) qg = S9_LUT_VENUS_TDL_MAX_VAL;
                if (qb > S9_LUT_VENUS_TDL_MAX_VAL) qb = S9_LUT_VENUS_TDL_MAX_VAL;
                dst_r[idx] = qr;
                dst_g[idx] = qg;
                dst_b[idx] = qb;
            }
        }
    }
    return S9_OK;
}

/* ---------------- 1024-Slot SD LUT Catalog ---------------- */

void s9_lut_catalog_init(s9_lut_catalog_t *cat, s9_lut_entry_t *storage, uint16_t capacity) {
    if (!cat) return;
    cat->entries = storage;
    cat->capacity = storage ? capacity : 0u;
    cat->count = 0u;
}

static void derive_title_from_path(char *dst, size_t cap, const char *rel_path) {
    const char *base = rel_path;
    for (const char *p = rel_path; *p; ++p) {
        if (*p == '\\' || *p == '/') base = p + 1;
    }
    const char *dot = NULL;
    for (const char *p = base; *p; ++p) {
        if (*p == '.') dot = p;
    }
    size_t n = dot ? (size_t)(dot - base) : strlen(base);
    if (n >= cap) n = cap - 1u;
    memcpy(dst, base, n);
    dst[n] = '\0';
}

static bool is_safe_rel_lut_path(const char *p, size_t len) {
    if (!p || len == 0u) return false;
    /* Reject hidden dotfiles / macOS AppleDouble (._*) */
    if (p[0] == '.') return false;
    for (size_t i = 0u; i < len; ++i) {
        unsigned char c = (unsigned char)p[i];
        /* Reject control characters and drive-letter colons */
        if (c < 0x20u || c == 0x7Fu || c == ':') return false;
        /* Reject parent-directory traversal ("..") */
        if (c == '.' && i + 1u < len && p[i + 1u] == '.') return false;
        /* Reject dotfile segments after a slash */
        if ((c == '\\' || c == '/') && i + 1u < len && p[i + 1u] == '.') return false;
    }
    return true;
}

int s9_lut_catalog_add(s9_lut_catalog_t *cat,
                       const char *rel_path,
                       const char *title_opt,
                       uint8_t base_ps_id,
                       uint8_t lut_size,
                       uint8_t flags) {
    if (!cat || !cat->entries || !rel_path || !rel_path[0]) return S9_ERR_INVALID_ARG;
    if (cat->count >= cat->capacity) return S9_ERR_RANGE;

    /* Normalize leading slashes and validate length & path safety */
    while (*rel_path == '\\' || *rel_path == '/') rel_path++;
    size_t plen = strlen(rel_path);
    if (plen == 0u || plen >= S9_LUT_PATH_MAX) return S9_ERR_RANGE;
    if (!is_safe_rel_lut_path(rel_path, plen)) return S9_ERR_INVALID_ARG;

    /* Deduplicate (case-insensitive) */
    for (uint16_t i = 0u; i < cat->count; ++i) {
        if (ascii_icmp(cat->entries[i].rel_path, rel_path) == 0) {
            return S9_OK;
        }
    }

    s9_lut_entry_t *e = &cat->entries[cat->count++];
    memset(e, 0, sizeof(*e));
    for (size_t i = 0u; i < plen; ++i) {
        e->rel_path[i] = (rel_path[i] == '/') ? '\\' : rel_path[i];
    }
    e->rel_path[plen] = '\0';

    if (title_opt && title_opt[0]) {
        copy_trimmed_quoted(e->title, sizeof(e->title), title_opt, strlen(title_opt));
    } else {
        derive_title_from_path(e->title, sizeof(e->title), e->rel_path);
    }
    e->base_ps_id = base_ps_id;
    e->lut_size = lut_size;
    e->flags = (uint8_t)(flags | S9_LUT_FLAG_VALID);
    return S9_OK;
}

uint16_t s9_lut_catalog_parse_index(s9_lut_catalog_t *cat, const char *text, size_t len) {
    if (!cat || !cat->entries || !text || len == 0u) return 0u;
    uint16_t start_count = cat->count;
    size_t pos = 0u;

    /* Skip UTF-8 BOM */
    if (len >= 3u && (uint8_t)text[0] == 0xEFu && (uint8_t)text[1] == 0xBBu && (uint8_t)text[2] == 0xBFu) {
        pos = 3u;
    }

    while (pos < len && cat->count < cat->capacity) {
        size_t lstart = pos;
        while (pos < len && text[pos] != '\n') pos++;
        size_t llen = pos - lstart;
        if (pos < len && text[pos] == '\n') pos++;

        const char *ln = text + lstart;
        while (llen > 0u && (*ln == ' ' || *ln == '\t')) { ln++; llen--; }
        while (llen > 0u && (ln[llen - 1u] == '\r' || ln[llen - 1u] == '\n' ||
                             ln[llen - 1u] == ' ' || ln[llen - 1u] == '\t')) {
            llen--;
        }
        if (llen == 0u || ln[0] == '#' || ln[0] == ';') continue;

        /* Format: rel_path[|Title[|PSTAG]] */
        const char *sep1 = NULL;
        const char *sep2 = NULL;
        for (size_t i = 0u; i < llen; ++i) {
            if (ln[i] == '|') {
                if (!sep1) sep1 = ln + i;
                else if (!sep2) { sep2 = ln + i; break; }
            }
        }

        char pbuf[S9_LUT_PATH_MAX];
        char tbuf[S9_LUT_ENTRY_TITLE_MAX];
        uint8_t ps_id = (uint8_t)S9_PS_UNKNOWN;

        size_t plen = sep1 ? (size_t)(sep1 - ln) : llen;
        copy_trimmed_quoted(pbuf, sizeof(pbuf), ln, plen);
        if (!pbuf[0] || !s9_lut_is_supported_ext(pbuf)) continue;

        tbuf[0] = '\0';
        if (sep1) {
            const char *ts = sep1 + 1;
            size_t tlen = sep2 ? (size_t)(sep2 - ts) : (size_t)((ln + llen) - ts);
            copy_trimmed_quoted(tbuf, sizeof(tbuf), ts, tlen);
        }
        if (sep2) {
            const char *ps = sep2 + 1;
            size_t pslen = (size_t)((ln + llen) - ps);
            ps_id = s9_lut_parse_photostyle_tag(ps, pslen);
        }

        uint8_t fl = 0u;
        size_t pblen = strlen(pbuf);
        if (pblen >= 4u && ascii_ieq_n(pbuf + pblen - 4u, 4u, ".VLT")) {
            fl |= (uint8_t)S9_LUT_FLAG_VLT;
        }
        (void)s9_lut_catalog_add(cat, pbuf, tbuf[0] ? tbuf : NULL, ps_id, 0u, fl);
    }

    return (uint16_t)(cat->count - start_count);
}

static int catalog_entry_cmp(const s9_lut_entry_t *a, const s9_lut_entry_t *b) {
    /* Directories always sort ahead of LUT files */
    int da = ((a->flags & S9_LUT_FLAG_DIR) != 0u) ? 0 : 1;
    int db = ((b->flags & S9_LUT_FLAG_DIR) != 0u) ? 0 : 1;
    if (da != db) return da - db;
    return ascii_icmp(a->rel_path, b->rel_path);
}

void s9_lut_catalog_sort(s9_lut_catalog_t *cat) {
    if (!cat || !cat->entries || cat->count < 2u) return;
    /* In-place Shell sort (Knuth gaps, zero recursion, minimal stack) */
    uint16_t n = cat->count;
    uint16_t gap = 1u;
    while ((uint32_t)gap * 3u + 1u < (uint32_t)n) {
        gap = (uint16_t)(gap * 3u + 1u);
    }
    while (gap > 0u) {
        for (uint16_t i = gap; i < n; ++i) {
            s9_lut_entry_t tmp = cat->entries[i];
            uint16_t j = i;
            while (j >= gap && catalog_entry_cmp(&cat->entries[j - gap], &tmp) > 0) {
                cat->entries[j] = cat->entries[j - gap];
                j = (uint16_t)(j - gap);
            }
            cat->entries[j] = tmp;
        }
        gap = (uint16_t)(gap / 3u);
    }
}
