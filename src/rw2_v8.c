#include "rw2_v8_internal.h"

#include <string.h>
#if defined(_MSC_VER)
#include <intrin.h>
#endif

#define S9_V8_MAX_STRIPS   16u
#define S9_V8_MAX_SYMBOLS  17u
#define S9_V8_LUT_BITS     12u
#define S9_V8_LUT_SIZE     (1u << S9_V8_LUT_BITS)
#define S9_V8_IO_BUF_SIZE  4096u
#define S9_V8_INVALID_PAIR 0xFFFFFFFFu

static uint16_t v8_rd16le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t v8_rd32le(const uint8_t *p) {
#if defined(__aarch64__)
    uint32_t v;
    __asm__("ldr %w0, [%1]" : "=r"(v) : "r"(p));
    return v;
#elif defined(_MSC_VER) && (defined(_M_X64) || defined(_M_IX86) || defined(_M_ARM64))
    uint32_t v;
    memcpy(&v, p, sizeof(v));
    return v;
#else
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
#endif
}

static const uint8_t s9_bitrev8[256] = {
    0x00,0x80,0x40,0xC0,0x20,0xA0,0x60,0xE0,0x10,0x90,0x50,0xD0,0x30,0xB0,0x70,0xF0,
    0x08,0x88,0x48,0xC8,0x28,0xA8,0x68,0xE8,0x18,0x98,0x58,0xD8,0x38,0xB8,0x78,0xF8,
    0x04,0x84,0x44,0xC4,0x24,0xA4,0x64,0xE4,0x14,0x94,0x54,0xD4,0x34,0xB4,0x74,0xF4,
    0x0C,0x8C,0x4C,0xCC,0x2C,0xAC,0x6C,0xEC,0x1C,0x9C,0x5C,0xDC,0x3C,0xBC,0x7C,0xFC,
    0x02,0x82,0x42,0xC2,0x22,0xA2,0x62,0xE2,0x12,0x92,0x52,0xD2,0x32,0xB2,0x72,0xF2,
    0x0A,0x8A,0x4A,0xCA,0x2A,0xAA,0x6A,0xEA,0x1A,0x9A,0x5A,0xDA,0x3A,0xBA,0x7A,0xFA,
    0x06,0x86,0x46,0xC6,0x26,0xA6,0x66,0xE6,0x16,0x96,0x56,0xD6,0x36,0xB6,0x76,0xF6,
    0x0E,0x8E,0x4E,0xCE,0x2E,0xAE,0x6E,0xEE,0x1E,0x9E,0x5E,0xDE,0x3E,0xBE,0x7E,0xFE,
    0x01,0x81,0x41,0xC1,0x21,0xA1,0x61,0xE1,0x11,0x91,0x51,0xD1,0x31,0xB1,0x71,0xF1,
    0x09,0x89,0x49,0xC9,0x29,0xA9,0x69,0xE9,0x19,0x99,0x59,0xD9,0x39,0xB9,0x79,0xF9,
    0x05,0x85,0x45,0xC5,0x25,0xA5,0x65,0xE5,0x15,0x95,0x55,0xD5,0x35,0xB5,0x75,0xF5,
    0x0D,0x8D,0x4D,0xCD,0x2D,0xAD,0x6D,0xED,0x1D,0x9D,0x5D,0xDD,0x3D,0xBD,0x7D,0xFD,
    0x03,0x83,0x43,0xC3,0x23,0xA3,0x63,0xE3,0x13,0x93,0x53,0xD3,0x33,0xB3,0x73,0xF3,
    0x0B,0x8B,0x4B,0xCB,0x2B,0xAB,0x6B,0xEB,0x1B,0x9B,0x5B,0xDB,0x3B,0xBB,0x7B,0xFB,
    0x07,0x87,0x47,0xC7,0x27,0xA7,0x67,0xE7,0x17,0x97,0x57,0xD7,0x37,0xB7,0x77,0xF7,
    0x0F,0x8F,0x4F,0xCF,0x2F,0xAF,0x6F,0xEF,0x1F,0x9F,0x5F,0xDF,0x3F,0xBF,0x7F,0xFF
};

typedef struct s9_v8_symbol {
    uint8_t bitcount;
    uint8_t diff_cat;
    uint16_t shifted_code;
    uint16_t mask;
} s9_v8_symbol_t;

typedef struct s9_v8_strip {
    uint64_t file_offset;
    uint64_t byte_length;
    uint32_t x0;
    uint32_t y0;
    uint32_t width;
    uint32_t height;

    /* Streaming bit-reader state */
    uint64_t cur_file_pos;
    uint64_t bytes_left;
    uint8_t *io_buf;
    size_t buf_pos;
    size_t buf_len;
    uint64_t bit_acc;
    int nbits;
    int pad_bytes_used;

    uint16_t pred[4]; /* R, Gb, Gr, B */
} s9_v8_strip_t;

typedef struct s9_v8_decoder {
    s9_io_t *io;
    uint32_t raw_width;
    uint32_t raw_height;
    uint16_t init_pred[4];

    uint32_t num_symbols;
    s9_v8_symbol_t symbols[S9_V8_MAX_SYMBOLS];
    /* Low byte = code + residual length (0 invalid, 0xFF fallback); high byte = diff_cat. */
    uint16_t lut_packed[S9_V8_LUT_SIZE];

    uint32_t num_strips;
    uint32_t io_buf_cap;
    uint8_t *io_pool;
    uint32_t io_pool_bytes;
    s9_v8_strip_t strips[S9_V8_MAX_STRIPS];
    uint32_t active_x_lo;
    uint32_t active_x_hi;

    uint16_t *row_cache; /* 2 * raw_width uint16_t */
    uint32_t cached_pair_y;
} s9_v8_decoder_t;

static bool read_tag_blob(s9_io_t *io, int64_t file_size, uint32_t off, uint32_t bytes,
                          uint8_t *dst, size_t dst_cap) {
    if (off == 0 || bytes < 2 || bytes > dst_cap) return false;
    if ((uint64_t)off + (uint64_t)bytes > (uint64_t)file_size) return false;
    if (io->seek(io->ctx, (int64_t)off, S9_SEEK_SET) != 0) return false;
    return s9_io_read_exact(io, dst, bytes);
}

static void v8_reset_strip(s9_v8_strip_t *s, const uint16_t init_pred[4]) {
    s->cur_file_pos = s->file_offset;
    s->bytes_left = s->byte_length;
    s->buf_pos = 0;
    s->buf_len = 0;
    s->bit_acc = 0;
    s->nbits = 0;
    s->pad_bytes_used = 0;
    memcpy(s->pred, init_pred, sizeof(s->pred));
}

static void v8_reset_all(s9_v8_decoder_t *dec) {
    uint32_t active_n = 0;
    for (uint32_t i = 0; i < dec->num_strips; ++i) {
        s9_v8_strip_t *s = &dec->strips[i];
        v8_reset_strip(s, dec->init_pred);
        if (!(s->x0 + s->width <= dec->active_x_lo || s->x0 >= dec->active_x_hi)) {
            active_n++;
        }
    }
    if (dec->io_pool && dec->io_pool_bytes > 0 && active_n > 0) {
        uint32_t per = (dec->io_pool_bytes / active_n) & ~63u;
        if (per < 256u) per = dec->io_pool_bytes / active_n;
        dec->io_buf_cap = per;
        uint32_t slot = 0;
        for (uint32_t i = 0; i < dec->num_strips; ++i) {
            s9_v8_strip_t *s = &dec->strips[i];
            if (!(s->x0 + s->width <= dec->active_x_lo || s->x0 >= dec->active_x_hi)) {
                s->io_buf = dec->io_pool + (size_t)slot * (size_t)per;
                slot++;
            } else {
                s->io_buf = NULL;
            }
        }
    }
    dec->cached_pair_y = S9_V8_INVALID_PAIR;
}

static int v8_refill_io(s9_v8_decoder_t *dec, s9_v8_strip_t *s) {
    if (s->bytes_left == 0) {
        s->buf_pos = 0;
        s->buf_len = 0;
        return S9_OK;
    }
    size_t want = (s->bytes_left < dec->io_buf_cap) ? (size_t)s->bytes_left : (size_t)dec->io_buf_cap;
    if (dec->io->seek(dec->io->ctx, (int64_t)s->cur_file_pos, S9_SEEK_SET) != 0) {
        return S9_ERR_IO;
    }
    if (!s9_io_read_exact(dec->io, s->io_buf, want)) {
        return S9_ERR_IO;
    }
    s->cur_file_pos += want;
    s->bytes_left -= want;
    s->buf_pos = 0;
    s->buf_len = want;
    return S9_OK;
}

/*
 * Bit-reverse a little-endian 32-bit word: maps mem[0..3] = {b0,b1,b2,b3}
 * directly into (bitrev8[b0]<<24 | bitrev8[b1]<<16 | bitrev8[b2]<<8 | bitrev8[b3])
 * in a SINGLE 1-cycle RBIT instruction on AArch64 (and is its own inverse for encoding).
 */
static inline uint32_t v8_rbit32(uint32_t x) {
#if defined(__aarch64__)
    uint32_t r;
    __asm__("rbit %w0, %w1" : "=r"(r) : "r"(x));
    return r;
#else
    return ((uint32_t)s9_bitrev8[x & 0xFFu] << 24)
         | ((uint32_t)s9_bitrev8[(x >> 8) & 0xFFu] << 16)
         | ((uint32_t)s9_bitrev8[(x >> 16) & 0xFFu] << 8)
         | (uint32_t)s9_bitrev8[(x >> 24) & 0xFFu];
#endif
}

static inline int v8_ensure_bits(s9_v8_decoder_t *dec, s9_v8_strip_t *s, int needed) {
    while (s->nbits < needed) {
        if (s->buf_pos < s->buf_len) {
            /* Fast 32-bit bulk refill (single RBIT instruction on AArch64) */
            while (s->nbits <= 32 && s->buf_pos + 4u <= s->buf_len) {
                uint32_t raw4 = v8_rd32le(s->io_buf + s->buf_pos);
                s->bit_acc = (s->bit_acc << 32) | (uint64_t)v8_rbit32(raw4);
                s->nbits += 32;
                s->buf_pos += 4u;
            }
            while (s->nbits <= 56 && s->buf_pos < s->buf_len) {
                s->bit_acc = (s->bit_acc << 8) | (uint64_t)s9_bitrev8[s->io_buf[s->buf_pos++]];
                s->nbits += 8;
            }
        } else if (s->bytes_left > 0) {
            int rc = v8_refill_io(dec, s);
            if (rc != S9_OK) return rc;
        } else {
            /* Trailing zero padding past end of strip bitstream */
            if (s->pad_bytes_used >= 8) return S9_ERR_FORMAT;
            s->bit_acc <<= 8;
            s->nbits += 8;
            s->pad_bytes_used++;
        }
    }
    return S9_OK;
}

static int v8_decode_strip_row_pair(s9_v8_decoder_t *dec, s9_v8_strip_t *s) {
    uint16_t *row0 = dec->row_cache + s->x0;
    uint16_t *row1 = dec->row_cache + dec->raw_width + s->x0;
    uint32_t blocks = s->width >> 1;
    uint16_t first_pred[4] = {0, 0, 0, 0};

    const uint16_t *lut_packed = dec->lut_packed;
    const uint8_t *io_buf = s->io_buf;
    size_t buf_pos = s->buf_pos;
    size_t buf_len = s->buf_len;
    uint64_t bit_acc = s->bit_acc;
    int nbits = s->nbits;
    int32_t pred[4] = {
        (int32_t)s->pred[0], (int32_t)s->pred[1],
        (int32_t)s->pred[2], (int32_t)s->pred[3]
    };

    uint32_t bx = 0u;
    for (; bx < blocks; ++bx) {
        /*
         * Fast interior 2x2 block path (>99.5% of blocks):
         *   When bx >= 1 and >= 16 bytes remain in io_buf, all 4 channels can
         *   refill 32 bits inline without buffer-end checks, and any <=12-bit
         *   Huffman code + <=16-bit diff (<=28 bits total) fits inside nbits>=32
         *   with branchless cat==0..16 sign extension.
         */
        if (bx >= 1u && buf_pos + 16u <= buf_len) {
            while (bx < blocks && buf_pos + 16u <= buf_len) {
                uint64_t sv_acc = bit_acc;
                int sv_nbits = nbits;
                size_t sv_pos = buf_pos;
                int32_t p0 = pred[0], p1 = pred[1], p2 = pred[2], p3 = pred[3];

                #define V8_FAST_CHAN(PVAR, BAIL_LBL) do { \
                    if (nbits < 32) { \
                        bit_acc = (bit_acc << 32) | (uint64_t)v8_rbit32(v8_rd32le(io_buf + buf_pos)); \
                        nbits += 32; \
                        buf_pos += 4u; \
                    } \
                    uint16_t pk_ = lut_packed[(bit_acc >> (nbits - (int)S9_V8_LUT_BITS)) & (S9_V8_LUT_SIZE - 1u)]; \
                    uint32_t total_ = (uint32_t)(pk_ & 0xFFu); \
                    if ((uint32_t)(total_ - 1u) >= S9_V8_LUT_BITS + 16u) goto BAIL_LBL; \
                    uint32_t cat_ = (uint32_t)(pk_ >> 8); \
                    nbits -= (int)total_; \
                    uint32_t one_ = 1u << cat_; \
                    uint32_t msk_ = one_ - 1u; \
                    uint32_t raw_ = (uint32_t)(bit_acc >> nbits) & msk_; \
                    uint32_t hlf_ = one_ >> 1; \
                    int32_t d_ = (raw_ < hlf_) ? ((int32_t)raw_ - (int32_t)msk_) : (int32_t)raw_; \
                    (PVAR) += d_; \
                } while (0)

                V8_FAST_CHAN(p0, v8_slow_blk);
                V8_FAST_CHAN(p1, v8_slow_blk);
                V8_FAST_CHAN(p2, v8_slow_blk);
                V8_FAST_CHAN(p3, v8_slow_blk);
                #undef V8_FAST_CHAN

                if (((uint32_t)(p0 | p1 | p2 | p3)) > 65535u) {
                    if ((uint32_t)p0 > 65535u) p0 = (p0 < 0) ? 0 : 65535;
                    if ((uint32_t)p1 > 65535u) p1 = (p1 < 0) ? 0 : 65535;
                    if ((uint32_t)p2 > 65535u) p2 = (p2 < 0) ? 0 : 65535;
                    if ((uint32_t)p3 > 65535u) p3 = (p3 < 0) ? 0 : 65535;
                }

                pred[0] = p0; pred[1] = p1; pred[2] = p2; pred[3] = p3;
                row0[bx * 2u + 0u] = (uint16_t)p0;
                row1[bx * 2u + 0u] = (uint16_t)p1;
                row0[bx * 2u + 1u] = (uint16_t)p2;
                row1[bx * 2u + 1u] = (uint16_t)p3;
                bx++;
                continue;

            v8_slow_blk:
                bit_acc = sv_acc;
                nbits = sv_nbits;
                buf_pos = sv_pos;
                break;
            }
            if (bx >= blocks) break;
        }

        for (int k = 0; k < 4; ++k) {
            if (nbits < 32) {
                if (buf_pos + 4u <= buf_len) {
                    uint32_t raw4 = v8_rd32le(io_buf + buf_pos);
                    bit_acc = (bit_acc << 32) | (uint64_t)v8_rbit32(raw4);
                    nbits += 32;
                    buf_pos += 4u;
                } else {
                    s->bit_acc = bit_acc;
                    s->nbits = nbits;
                    s->buf_pos = buf_pos;
                    int rc = v8_ensure_bits(dec, s, 32);
                    if (rc != S9_OK) return rc;
                    bit_acc = s->bit_acc;
                    nbits = s->nbits;
                    buf_pos = s->buf_pos;
                    buf_len = s->buf_len;
                }
            }

            uint32_t top12 = (uint32_t)((bit_acc >> (nbits - (int)S9_V8_LUT_BITS)) & (S9_V8_LUT_SIZE - 1u));
            uint16_t pk = lut_packed[top12];
            uint8_t cat = (uint8_t)(pk >> 8);
            uint8_t cl = (uint8_t)((pk & 0xFFu) - cat);

            if (cl == 0xFFu) {
                /* Rare >12-bit symbol fallback (up to 16 bits) */
                uint16_t top16 = (uint16_t)((bit_acc >> (nbits - 16)) & 0xFFFFu);
                cl = 0;
                for (uint32_t i = 0; i < dec->num_symbols; ++i) {
                    if ((top16 & dec->symbols[i].mask) == dec->symbols[i].shifted_code) {
                        cl = dec->symbols[i].bitcount;
                        cat = dec->symbols[i].diff_cat;
                        break;
                    }
                }
            }
            if (cl == 0) {
                s->bit_acc = bit_acc;
                s->nbits = nbits;
                s->buf_pos = buf_pos;
                return S9_ERR_FORMAT;
            }

            nbits -= (int)cl;
            int32_t diff = 0;
            if (cat != 0) {
                if (nbits < (int)cat) {
                    s->bit_acc = bit_acc;
                    s->nbits = nbits;
                    s->buf_pos = buf_pos;
                    int rc = v8_ensure_bits(dec, s, (int)cat);
                    if (rc != S9_OK) return rc;
                    bit_acc = s->bit_acc;
                    nbits = s->nbits;
                    buf_pos = s->buf_pos;
                    buf_len = s->buf_len;
                }
                uint32_t mask = (1u << cat) - 1u;
                uint32_t raw_bits = (uint32_t)((bit_acc >> (nbits - (int)cat)) & mask);
                nbits -= (int)cat;
                /* Branchless baseline JPEG lossless sign extension */
                uint32_t half = 1u << (cat - 1u);
                diff = (raw_bits < half)
                           ? ((int32_t)raw_bits - (int32_t)mask)
                           : (int32_t)raw_bits;
            }

            int32_t nv = pred[k] + diff;
            if (nv < 0) nv = 0;
            else if (nv > 65535) nv = 65535;
            pred[k] = nv;
        }
        if (bx == 0) {
            first_pred[0] = (uint16_t)pred[0];
            first_pred[1] = (uint16_t)pred[1];
            first_pred[2] = (uint16_t)pred[2];
            first_pred[3] = (uint16_t)pred[3];
        }
        /* Column-major 2x2 Bayer order in V8 bitstream: (0,0)=R, (1,0)=Gb, (0,1)=Gr, (1,1)=B */
        row0[bx * 2u + 0u] = (uint16_t)pred[0];
        row1[bx * 2u + 0u] = (uint16_t)pred[1];
        row0[bx * 2u + 1u] = (uint16_t)pred[2];
        row1[bx * 2u + 1u] = (uint16_t)pred[3];
    }

    s->bit_acc = bit_acc;
    s->nbits = nbits;
    s->buf_pos = buf_pos;
    /* Reset predictor for next 2-row group to first 2x2 tile of this row pair */
    memcpy(s->pred, first_pred, sizeof(first_pred));
    return S9_OK;
}

int s9_v8_open(struct s9_v8_decoder **out_dec, s9_io_t *io,
               const s9_alloc_t *alloc, const s9_rw2_info_t *info) {
    if (!out_dec || !io || !alloc || !info) return S9_ERR_INVALID_ARG;
    *out_dec = NULL;

    const s9_rw2_v8_tags_t *vt = &info->v8;
    if (!vt->present || vt->strips_h == 0 || vt->strips_v == 0) {
        return S9_ERR_FORMAT;
    }
    uint32_t total_strips = (uint32_t)vt->strips_h * (uint32_t)vt->strips_v;
    if (total_strips == 0 || total_strips > S9_V8_MAX_STRIPS) {
        return S9_ERR_UNSUPPORTED_FORMAT;
    }
    if ((info->raw_width & 1u) != 0 || (info->raw_height & 1u) != 0) {
        return S9_ERR_FORMAT;
    }

    int64_t file_size = s9_io_size(io);
    if (file_size == 0) return S9_ERR_IO;
    if (file_size < 0) file_size = INT64_MAX;

    s9_v8_decoder_t *dec = (s9_v8_decoder_t *)s9_calloc(alloc, 1, sizeof(s9_v8_decoder_t));
    if (!dec) return S9_ERR_OOM;

    dec->io = io;
    dec->raw_width = info->raw_width;
    dec->raw_height = info->raw_height;
    dec->num_strips = total_strips;
    dec->active_x_lo = 0;
    dec->active_x_hi = info->raw_width;
    dec->cached_pair_y = S9_V8_INVALID_PAIR;
    /* Map R/G1/G2/B initial predictions into column-major [R, Gb, Gr, B] */
    dec->init_pred[0] = vt->init_pred[0];
    dec->init_pred[1] = vt->init_pred[2];
    dec->init_pred[2] = vt->init_pred[1];
    dec->init_pred[3] = vt->init_pred[3];

    /* 1. Parse Huffman/prefix table (IFD0 tag 0x0040) */
    uint8_t blob[256];
    if (!read_tag_blob(io, file_size, vt->huf_off, vt->huf_bytes, blob, sizeof(blob))) {
        s9_v8_close(dec, alloc);
        return S9_ERR_FORMAT;
    }
    uint16_t num_sym = v8_rd16le(blob);
    if (num_sym < 1 || num_sym > S9_V8_MAX_SYMBOLS ||
        (uint32_t)(2u + (uint32_t)num_sym * 4u) > vt->huf_bytes) {
        s9_v8_close(dec, alloc);
        return S9_ERR_FORMAT;
    }
    dec->num_symbols = num_sym;
    for (uint32_t i = 0; i < num_sym; ++i) {
        uint16_t len = v8_rd16le(blob + 2u + i * 4u);
        uint16_t code = v8_rd16le(blob + 4u + i * 4u);
        if (len < 1 || len > 16 || (len < 16 && code >= (1u << len))) {
            s9_v8_close(dec, alloc);
            return S9_ERR_FORMAT;
        }
        dec->symbols[i].bitcount = (uint8_t)len;
        dec->symbols[i].diff_cat = (uint8_t)i;
        dec->symbols[i].shifted_code = (uint16_t)(code << (16u - len));
        dec->symbols[i].mask = (uint16_t)(0xFFFFu << (16u - len));
    }

    /* Fill whole prefix ranges in reverse priority; calloc leaves invalid codes zero. */
    for (uint32_t i = num_sym; i-- > 0u;) {
        uint32_t first = dec->symbols[i].shifted_code >> (16u - S9_V8_LUT_BITS);
        uint32_t len = dec->symbols[i].bitcount;
        if (len > S9_V8_LUT_BITS) {
            dec->lut_packed[first] = 0xFFu;
        } else {
            uint32_t count = 1u << (S9_V8_LUT_BITS - len);
            /* Low byte includes the residual bits, so the next lookup can start immediately. */
            uint16_t packed = (uint16_t)((i << 8) | (len + i));
            for (uint32_t j = 0; j < count; ++j) dec->lut_packed[first + j] = packed;
        }
    }

    /* 2. Parse strip byte offsets (0x0044), line offsets (0x0045), bit sizes (0x0046), widths (0x0047), heights (0x0048) */
    uint8_t *tag_scratch = (uint8_t *)s9_malloc(alloc, 1024u);
    if (!tag_scratch) {
        s9_v8_close(dec, alloc);
        return S9_ERR_OOM;
    }
    uint8_t *b_off = tag_scratch + 0u;
    uint8_t *b_line = tag_scratch + 256u;
    uint8_t *b_bits = tag_scratch + 512u;
    uint8_t *b_w = tag_scratch + 768u;
    uint8_t *b_h = tag_scratch + 896u;
    if (!read_tag_blob(io, file_size, vt->off_tag_off, vt->off_tag_bytes, b_off, 256u) ||
        !read_tag_blob(io, file_size, vt->line_tag_off, vt->line_tag_bytes, b_line, 256u) ||
        !read_tag_blob(io, file_size, vt->bits_tag_off, vt->bits_tag_bytes, b_bits, 256u) ||
        !read_tag_blob(io, file_size, vt->w_tag_off, vt->w_tag_bytes, b_w, 128u) ||
        !read_tag_blob(io, file_size, vt->h_tag_off, vt->h_tag_bytes, b_h, 128u)) {
        s9_free(alloc, tag_scratch);
        s9_v8_close(dec, alloc);
        return S9_ERR_FORMAT;
    }

    if (v8_rd16le(b_off) < total_strips || v8_rd16le(b_line) < total_strips ||
        v8_rd16le(b_bits) < total_strips || v8_rd16le(b_w) < total_strips ||
        v8_rd16le(b_h) < total_strips) {
        s9_free(alloc, tag_scratch);
        s9_v8_close(dec, alloc);
        return S9_ERR_FORMAT;
    }
    if (2u + total_strips * 4u > vt->off_tag_bytes ||
        2u + total_strips * 4u > vt->line_tag_bytes ||
        2u + total_strips * 4u > vt->bits_tag_bytes ||
        2u + total_strips * 2u > vt->w_tag_bytes ||
        2u + total_strips * 2u > vt->h_tag_bytes) {
        s9_free(alloc, tag_scratch);
        s9_v8_close(dec, alloc);
        return S9_ERR_FORMAT;
    }

    uint64_t total_area = 0;
    for (uint32_t i = 0; i < total_strips; ++i) {
        s9_v8_strip_t *s = &dec->strips[i];
        uint32_t foff = v8_rd32le(b_off + 2u + i * 4u);
        uint32_t loff = v8_rd32le(b_line + 2u + i * 4u);
        uint32_t nbits = v8_rd32le(b_bits + 2u + i * 4u);
        uint16_t sw = v8_rd16le(b_w + 2u + i * 2u);
        uint16_t sh = v8_rd16le(b_h + 2u + i * 2u);

        s->file_offset = (uint64_t)foff;
        s->byte_length = ((uint64_t)nbits + 7u) / 8u;
        s->x0 = loff & 0xFFFFu;
        s->y0 = loff >> 16;
        s->width = sw;
        s->height = sh;

        if (s->width == 0 || s->height == 0 ||
            (s->x0 & 1u) != 0 || (s->y0 & 1u) != 0 ||
            (s->width & 1u) != 0 || (s->height & 1u) != 0 ||
            s->x0 + s->width > dec->raw_width ||
            s->y0 + s->height > dec->raw_height ||
            s->byte_length == 0 ||
            s->file_offset + s->byte_length > (uint64_t)file_size) {
            s9_free(alloc, tag_scratch);
            s9_v8_close(dec, alloc);
            return S9_ERR_FORMAT;
        }
        total_area += (uint64_t)s->width * (uint64_t)s->height;
    }
    s9_free(alloc, tag_scratch);

    /* Cap per-strip FILE_READ chunks at 64 KiB (0x10000): verified 0-error on DC-S9 FW 0210 */
    dec->io_pool_bytes = (total_strips <= 4u) ? 65536u : (total_strips * (uint32_t)S9_V8_IO_BUF_SIZE);
    dec->io_pool = (uint8_t *)s9_malloc(alloc, (size_t)dec->io_pool_bytes);
    if (!dec->io_pool) {
        s9_v8_close(dec, alloc);
        return S9_ERR_OOM;
    }

    if (total_area != (uint64_t)dec->raw_width * (uint64_t)dec->raw_height) {
        s9_v8_close(dec, alloc);
        return S9_ERR_FORMAT;
    }

    dec->row_cache = (uint16_t *)s9_malloc(alloc, (size_t)dec->raw_width * 2u * sizeof(uint16_t));
    if (!dec->row_cache) {
        s9_v8_close(dec, alloc);
        return S9_ERR_OOM;
    }

    v8_reset_all(dec);
    *out_dec = dec;
    return S9_OK;
}

void s9_v8_close(struct s9_v8_decoder *dec, const s9_alloc_t *alloc) {
    if (!dec) return;
    if (dec->io_pool) {
        s9_free(alloc, dec->io_pool);
        dec->io_pool = NULL;
    }
    for (uint32_t i = 0; i < S9_V8_MAX_STRIPS; ++i) {
        dec->strips[i].io_buf = NULL;
    }
    if (dec->row_cache) {
        s9_free(alloc, dec->row_cache);
        dec->row_cache = NULL;
    }
    s9_free(alloc, dec);
}

void s9_v8_set_x_window(struct s9_v8_decoder *dec, uint32_t x_lo, uint32_t x_hi) {
    if (!dec) return;
    if (x_hi == 0 || x_hi > dec->raw_width) x_hi = dec->raw_width;
    if (x_lo > x_hi) x_lo = 0;
    if (dec->active_x_lo != x_lo || dec->active_x_hi != x_hi) {
        dec->active_x_lo = x_lo;
        dec->active_x_hi = x_hi;
        v8_reset_all(dec);
    }
}

int s9_v8_read_row(struct s9_v8_decoder *dec, uint32_t raw_y,
                   uint32_t crop_left, uint32_t active_width, uint16_t *out_row) {
    if (!dec || !out_row || raw_y >= dec->raw_height) return S9_ERR_RANGE;

    uint32_t target_pair = raw_y & ~1u;
    if (dec->cached_pair_y != S9_V8_INVALID_PAIR && target_pair < dec->cached_pair_y) {
        /* Backward seek (e.g., new pass after alignment): rewind strip bitstreams */
        v8_reset_all(dec);
    }

    while (dec->cached_pair_y == S9_V8_INVALID_PAIR || dec->cached_pair_y < target_pair) {
        uint32_t next_pair = (dec->cached_pair_y == S9_V8_INVALID_PAIR) ? 0u : (dec->cached_pair_y + 2u);
        for (uint32_t i = 0; i < dec->num_strips; ++i) {
            s9_v8_strip_t *s = &dec->strips[i];
            if (s->x0 + s->width <= dec->active_x_lo || s->x0 >= dec->active_x_hi) {
                continue;
            }
            if (next_pair >= s->y0 && next_pair < s->y0 + s->height) {
                int rc = v8_decode_strip_row_pair(dec, s);
                if (rc != S9_OK) return rc;
            }
        }
        dec->cached_pair_y = next_pair;
    }

    const uint16_t *src = dec->row_cache + (size_t)(raw_y & 1u) * (size_t)dec->raw_width + crop_left;
    memcpy(out_row, src, (size_t)active_width * sizeof(uint16_t));
    return S9_OK;
}

/* =========================================================================
 * Streaming Panasonic V8 (RawFormat=8) lossless RW2 encoder
 * ========================================================================= */

#define S9_V8_STRIP_ALIGN  32u   /* Inter-strip alignment observed on DC-S9 FW 0210 */
#define S9_V8_EOF_ALIGN    1024u /* Final RW2 EOF alignment observed on DC-S9 FW 0210 */

static inline void v8_wr32le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

typedef struct s9_v8_rw2_writer {
    s9_io_t *out_io;
    uint32_t raw_width;
    uint32_t raw_height;
    uint16_t init_pred[4]; /* [R, Gb, Gr, B] */

    uint32_t off_tag_off;       /* IFD0 tag 0x0044 file offset */
    uint32_t bits_tag_off;      /* IFD0 tag 0x0046 file offset */
    uint32_t file_size_tag_off; /* IFD0[0x0064] -> subtag 0x0122 inline u32 offset */

    uint32_t num_symbols;
    uint8_t total_len[S9_V8_MAX_SYMBOLS];
    uint32_t prefix[S9_V8_MAX_SYMBOLS];

    uint32_t num_strips;
    s9_v8_strip_rect_t rects[S9_V8_MAX_STRIPS];
    uint32_t out_strip_offsets[S9_V8_MAX_STRIPS];
    uint32_t out_strip_bitlens[S9_V8_MAX_STRIPS];

    /* Optional precomputed patch layout for zero-seek sequential writers */
    bool has_prepatch;
    bool staged_strips_only;
    uint32_t first_strip_off;
    s9_v8_prepatch_t prepatch;

    /* Active strip bit-writer state */
    uint32_t active_strip;
    bool in_strip;
    uint64_t cur_out_pos;
    uint8_t *io_buf;
    size_t io_buf_cap;
    size_t buf_pos;
    uint64_t bit_acc;
    int nbits;
    uint64_t strip_total_bits;
    uint16_t pred[4];
} s9_v8_rw2_writer_t;

static int v8w_flush_buf(s9_v8_rw2_writer_t *w) {
    if (w->buf_pos == 0) return S9_OK;
    if (!s9_io_write_exact(w->out_io, w->io_buf, w->buf_pos)) {
        return S9_ERR_IO;
    }
    w->cur_out_pos += w->buf_pos;
    w->buf_pos = 0;
    return S9_OK;
}

static inline int v8w_put_bits(s9_v8_rw2_writer_t *w, uint32_t val, int count) {
    w->bit_acc = (w->bit_acc << count) | (uint64_t)(val & ((1u << count) - 1u));
    w->nbits += count;
    w->strip_total_bits += (uint64_t)count;
    while (w->nbits >= 8) {
        w->nbits -= 8;
        uint8_t b = (uint8_t)((w->bit_acc >> w->nbits) & 0xFFu);
        w->io_buf[w->buf_pos++] = s9_bitrev8[b];
        if (w->buf_pos == w->io_buf_cap) {
            int rc = v8w_flush_buf(w);
            if (rc != S9_OK) return rc;
        }
    }
    return S9_OK;
}

static int v8w_pad_to_align(s9_v8_rw2_writer_t *w, uint32_t align) {
    uint64_t rem = w->cur_out_pos % (uint64_t)align;
    if (rem == 0) return S9_OK;
    static const uint8_t zeros[128] = {0};
    size_t left = (size_t)((uint64_t)align - rem);
    while (left > 0) {
        size_t chunk = (left < sizeof(zeros)) ? left : sizeof(zeros);
        if (!s9_io_write_exact(w->out_io, zeros, chunk)) return S9_ERR_IO;
        w->cur_out_pos += chunk;
        left -= chunk;
    }
    return S9_OK;
}

static inline uint32_t v8_diff_category(uint32_t abs_diff) {
#if defined(__aarch64__)
    uint32_t lz;
    __asm__("clz %w0, %w1" : "=r"(lz) : "r"(abs_diff));
    return 32u - lz;
#elif defined(__GNUC__) || defined(__clang__)
    if (abs_diff == 0u) return 0u;
    return 32u - (uint32_t)__builtin_clz(abs_diff);
#elif defined(_MSC_VER)
    if (abs_diff == 0u) return 0u;
    unsigned long idx = 0;
    _BitScanReverse(&idx, abs_diff);
    return (uint32_t)idx + 1u;
#else
    if (abs_diff == 0u) return 0u;
    uint32_t cat = 0;
    while (abs_diff > 0) {
        abs_diff >>= 1;
        cat++;
    }
    return cat;
#endif
}

static void v8w_overlay_patch(uint8_t *buf, uint64_t chunk_start, size_t chunk_len,
                              uint64_t patch_start, const uint8_t *patch, size_t patch_len) {
    uint64_t chunk_end = chunk_start + (uint64_t)chunk_len;
    uint64_t patch_end = patch_start + (uint64_t)patch_len;
    if (patch_end <= chunk_start || patch_start >= chunk_end) return;
    uint64_t ov_start = (patch_start > chunk_start) ? patch_start : chunk_start;
    uint64_t ov_end = (patch_end < chunk_end) ? patch_end : chunk_end;
    memcpy(buf + (size_t)(ov_start - chunk_start),
           patch + (size_t)(ov_start - patch_start),
           (size_t)(ov_end - ov_start));
}

int s9_v8_rw2_writer_open(struct s9_v8_rw2_writer **out_w,
                          s9_io_t *out_io, s9_io_t *ref_io,
                          const s9_rw2_info_t *ref_info,
                          const s9_alloc_t *alloc) {
    return s9_v8_rw2_writer_open_ex(out_w, out_io, ref_io, ref_info, alloc, NULL);
}

static int v8_rw2_writer_open_impl(struct s9_v8_rw2_writer **out_w,
                                   s9_io_t *out_io, s9_io_t *ref_io,
                                   const s9_rw2_info_t *ref_info,
                                   const s9_alloc_t *alloc,
                                   const s9_v8_prepatch_t *prepatch,
                                   bool staged_strips_only) {
    if (!out_w || !out_io || !ref_io || !ref_info || !alloc) return S9_ERR_INVALID_ARG;
    *out_w = NULL;

    const s9_rw2_v8_tags_t *vt = &ref_info->v8;
    if (ref_info->packing != S9_RAW_PACK_PANA_V8 || !vt->present) {
        return S9_ERR_UNSUPPORTED_FORMAT;
    }
    uint32_t total_strips = (uint32_t)vt->strips_h * (uint32_t)vt->strips_v;
    if (total_strips == 0 || total_strips > S9_V8_MAX_STRIPS) {
        return S9_ERR_UNSUPPORTED_FORMAT;
    }

    int64_t ref_size = s9_io_size(ref_io);
    if (ref_size == 0) return S9_ERR_IO;
    if (ref_size < 0) ref_size = INT64_MAX;

    s9_v8_rw2_writer_t *w = (s9_v8_rw2_writer_t *)s9_calloc(alloc, 1, sizeof(s9_v8_rw2_writer_t));
    if (!w) return S9_ERR_OOM;

    w->out_io = out_io;
    w->raw_width = ref_info->raw_width;
    w->raw_height = ref_info->raw_height;
    w->num_strips = total_strips;
    w->off_tag_off = vt->off_tag_off;
    w->bits_tag_off = vt->bits_tag_off;
    w->file_size_tag_off = vt->file_size_tag_off;
    w->init_pred[0] = vt->init_pred[0];
    w->init_pred[1] = vt->init_pred[2];
    w->init_pred[2] = vt->init_pred[1];
    w->init_pred[3] = vt->init_pred[3];

    w->io_buf_cap = 32768u;
    w->io_buf = (uint8_t *)s9_malloc(alloc, w->io_buf_cap);
    if (!w->io_buf) {
        s9_v8_rw2_writer_close(w, alloc);
        return S9_ERR_OOM;
    }

    /* Read Huffman table (0x0040) reusing heap io_buf to keep RTOS stack tiny */
    uint8_t *blob = w->io_buf;
    if (!read_tag_blob(ref_io, ref_size, vt->huf_off, vt->huf_bytes, blob, 256u)) {
        s9_v8_rw2_writer_close(w, alloc);
        return S9_ERR_FORMAT;
    }
    uint16_t num_sym = v8_rd16le(blob);
    if (num_sym < 1 || num_sym > S9_V8_MAX_SYMBOLS ||
        (uint32_t)(2u + (uint32_t)num_sym * 4u) > vt->huf_bytes) {
        s9_v8_rw2_writer_close(w, alloc);
        return S9_ERR_FORMAT;
    }
    w->num_symbols = num_sym;
    for (uint32_t i = 0; i < num_sym; ++i) {
        uint16_t len = v8_rd16le(blob + 2u + i * 4u);
        uint16_t code = v8_rd16le(blob + 4u + i * 4u);
        if (len < 1 || len > 16 || (len < 16 && code >= (1u << len))) {
            s9_v8_rw2_writer_close(w, alloc);
            return S9_ERR_FORMAT;
        }
        w->total_len[i] = (uint8_t)(len + i);
        w->prefix[i] = (uint32_t)code << i;
    }

    /* Read strip offsets (0x0044), coordinates (0x0045), widths (0x0047), heights (0x0048) */
    uint8_t *b_off = w->io_buf + 0u;
    uint8_t *b_line = w->io_buf + 256u;
    uint8_t *b_w = w->io_buf + 512u;
    uint8_t *b_h = w->io_buf + 640u;
    if (!read_tag_blob(ref_io, ref_size, vt->off_tag_off, vt->off_tag_bytes, b_off, 256u) ||
        !read_tag_blob(ref_io, ref_size, vt->line_tag_off, vt->line_tag_bytes, b_line, 256u) ||
        !read_tag_blob(ref_io, ref_size, vt->w_tag_off, vt->w_tag_bytes, b_w, 128u) ||
        !read_tag_blob(ref_io, ref_size, vt->h_tag_off, vt->h_tag_bytes, b_h, 128u)) {
        s9_v8_rw2_writer_close(w, alloc);
        return S9_ERR_FORMAT;
    }
    if (v8_rd16le(b_off) < total_strips || v8_rd16le(b_line) < total_strips ||
        v8_rd16le(b_w) < total_strips || v8_rd16le(b_h) < total_strips) {
        s9_v8_rw2_writer_close(w, alloc);
        return S9_ERR_FORMAT;
    }

    uint64_t first_strip_off = (uint64_t)ref_size;
    for (uint32_t i = 0; i < total_strips; ++i) {
        uint32_t foff = v8_rd32le(b_off + 2u + i * 4u);
        uint32_t loff = v8_rd32le(b_line + 2u + i * 4u);
        w->rects[i].x0 = loff & 0xFFFFu;
        w->rects[i].y0 = loff >> 16;
        w->rects[i].width = v8_rd16le(b_w + 2u + i * 2u);
        w->rects[i].height = v8_rd16le(b_h + 2u + i * 2u);
        if ((uint64_t)foff < first_strip_off) {
            first_strip_off = (uint64_t)foff;
        }
    }
    if (first_strip_off == 0 || first_strip_off >= (uint64_t)ref_size || first_strip_off > 0xFFFFFFFFu) {
        s9_v8_rw2_writer_close(w, alloc);
        return S9_ERR_FORMAT;
    }
    w->first_strip_off = (uint32_t)first_strip_off;
    w->staged_strips_only = staged_strips_only;
    /* Ensure tags 0x0044 and 0x0046 reside inside the copied header prefix */
    if ((uint64_t)vt->off_tag_off + 2u + total_strips * 4u > first_strip_off ||
        (uint64_t)vt->bits_tag_off + 2u + total_strips * 4u > first_strip_off) {
        s9_v8_rw2_writer_close(w, alloc);
        return S9_ERR_FORMAT;
    }
    if (w->file_size_tag_off != 0 && (uint64_t)w->file_size_tag_off + 4u > first_strip_off) {
        w->file_size_tag_off = 0;
    }

    if (staged_strips_only) {
        /*
         * Single-pass staged mode: skip copying the header prefix into scratch_out_io.
         * Track virtual file offset starting at first_strip_off so strip offsets and
         * total_file_size match the final assembled RW2 byte-for-byte.
         */
        w->cur_out_pos = first_strip_off;
        *out_w = w;
        return S9_OK;
    }

    if (prepatch) {
        if (prepatch->num_strips != total_strips) {
            s9_v8_rw2_writer_close(w, alloc);
            return S9_ERR_INVALID_ARG;
        }
        w->has_prepatch = true;
        w->prepatch = *prepatch;
    }

    /* Keep patch overlays at the tail of w->io_buf so header copy uses zero large stack buffers */
    const size_t patch_tail_bytes = S9_V8_MAX_STRIPS * 8u;
    const size_t copy_cap = w->io_buf_cap - patch_tail_bytes;
    uint8_t *pre_off_patch = w->io_buf + copy_cap;
    uint8_t *pre_bits_patch = pre_off_patch + (S9_V8_MAX_STRIPS * 4u);
    uint8_t pre_fs_patch[4];
    size_t strip_patch_bytes = (size_t)total_strips * 4u;
    if (w->has_prepatch) {
        for (uint32_t i = 0; i < total_strips; ++i) {
            v8_wr32le(pre_off_patch + i * 4u, w->prepatch.strip_offsets[i]);
            v8_wr32le(pre_bits_patch + i * 4u, w->prepatch.strip_bitlens[i]);
        }
        v8_wr32le(pre_fs_patch, w->prepatch.total_file_size);
    }

    /* Stream-copy complete DC-S9 header prefix (IFD0, EXIF, MakerNote, JpgFromRaw, previews) */
    if (ref_io->seek(ref_io->ctx, 0, S9_SEEK_SET) != 0) {
        s9_v8_rw2_writer_close(w, alloc);
        return S9_ERR_IO;
    }
    if (out_io->seek && out_io->seek(out_io->ctx, 0, S9_SEEK_SET) != 0) {
        s9_v8_rw2_writer_close(w, alloc);
        return S9_ERR_IO;
    }
    uint64_t pos = 0;
    uint64_t left = first_strip_off;
    while (left > 0) {
        size_t chunk = (left < copy_cap) ? (size_t)left : copy_cap;
        if (!s9_io_read_exact(ref_io, w->io_buf, chunk)) {
            s9_v8_rw2_writer_close(w, alloc);
            return S9_ERR_IO;
        }
        if (w->has_prepatch) {
            v8w_overlay_patch(w->io_buf, pos, chunk,
                              (uint64_t)w->off_tag_off + 2u, pre_off_patch, strip_patch_bytes);
            v8w_overlay_patch(w->io_buf, pos, chunk,
                              (uint64_t)w->bits_tag_off + 2u, pre_bits_patch, strip_patch_bytes);
            if (w->file_size_tag_off != 0) {
                v8w_overlay_patch(w->io_buf, pos, chunk,
                                  (uint64_t)w->file_size_tag_off, pre_fs_patch, 4u);
            }
        }
        if (!s9_io_write_exact(out_io, w->io_buf, chunk)) {
            s9_v8_rw2_writer_close(w, alloc);
            return S9_ERR_IO;
        }
        pos += (uint64_t)chunk;
        left -= chunk;
    }
    w->cur_out_pos = first_strip_off;

    *out_w = w;
    return S9_OK;
}

int s9_v8_rw2_writer_open_ex(struct s9_v8_rw2_writer **out_w,
                             s9_io_t *out_io, s9_io_t *ref_io,
                             const s9_rw2_info_t *ref_info,
                             const s9_alloc_t *alloc,
                             const s9_v8_prepatch_t *prepatch) {
    return v8_rw2_writer_open_impl(out_w, out_io, ref_io, ref_info, alloc, prepatch, false);
}

int s9_v8_rw2_writer_open_staged(struct s9_v8_rw2_writer **out_w,
                                 s9_io_t *scratch_out_io, s9_io_t *ref_io,
                                 const s9_rw2_info_t *ref_info,
                                 const s9_alloc_t *alloc) {
    return v8_rw2_writer_open_impl(out_w, scratch_out_io, ref_io, ref_info, alloc, NULL, true);
}

int s9_v8_rw2_assemble_staged(s9_io_t *out_io, s9_io_t *ref_io,
                              const s9_rw2_info_t *ref_info,
                              s9_io_t *scratch_in_io,
                              const s9_v8_prepatch_t *layout,
                              const s9_alloc_t *alloc,
                              void (*progress_cb)(void *, const char *, uint32_t, uint32_t),
                              void *progress_ctx) {
    if (!out_io || !ref_io || !ref_info || !scratch_in_io || !layout || !alloc) {
        return S9_ERR_INVALID_ARG;
    }
    const s9_rw2_v8_tags_t *vt = &ref_info->v8;
    if (!vt->present || layout->num_strips == 0 || layout->num_strips > S9_V8_MAX_STRIPS) {
        return S9_ERR_INVALID_ARG;
    }
    if (layout->first_strip_off == 0 || layout->total_file_size < layout->first_strip_off) {
        return S9_ERR_INVALID_ARG;
    }

    size_t buf_cap = 65536u;
    uint8_t *buf = (uint8_t *)s9_malloc(alloc, buf_cap);
    if (!buf) {
        buf_cap = 16384u;
        buf = (uint8_t *)s9_malloc(alloc, buf_cap);
        if (!buf) return S9_ERR_OOM;
    }

    uint8_t pre_off_patch[S9_V8_MAX_STRIPS * 4u];
    uint8_t pre_bits_patch[S9_V8_MAX_STRIPS * 4u];
    uint8_t pre_fs_patch[4];
    size_t strip_patch_bytes = (size_t)layout->num_strips * 4u;
    for (uint32_t i = 0; i < layout->num_strips; ++i) {
        v8_wr32le(pre_off_patch + i * 4u, layout->strip_offsets[i]);
        v8_wr32le(pre_bits_patch + i * 4u, layout->strip_bitlens[i]);
    }
    v8_wr32le(pre_fs_patch, layout->total_file_size);

    uint32_t fs_tag_off = vt->file_size_tag_off;
    if (fs_tag_off != 0 && (uint64_t)fs_tag_off + 4u > (uint64_t)layout->first_strip_off) {
        fs_tag_off = 0;
    }

    int rc = S9_OK;
    if (ref_io->seek(ref_io->ctx, 0, S9_SEEK_SET) != 0) {
        rc = S9_ERR_IO;
        goto done;
    }
    if (out_io->seek && out_io->seek(out_io->ctx, 0, S9_SEEK_SET) != 0) {
        rc = S9_ERR_IO;
        goto done;
    }

    if (progress_cb) {
        progress_cb(progress_ctx, "WRITE", 0u, 4u);
    }

    /* Phase A: Stream patched 2.26 MB header prefix from ref_io -> out_io */
    uint64_t pos = 0;
    uint64_t left = (uint64_t)layout->first_strip_off;
    while (left > 0) {
        size_t chunk = (left < buf_cap) ? (size_t)left : buf_cap;
        if (!s9_io_read_exact(ref_io, buf, chunk)) {
            rc = S9_ERR_IO;
            goto done;
        }
        v8w_overlay_patch(buf, pos, chunk,
                          (uint64_t)vt->off_tag_off + 2u, pre_off_patch, strip_patch_bytes);
        v8w_overlay_patch(buf, pos, chunk,
                          (uint64_t)vt->bits_tag_off + 2u, pre_bits_patch, strip_patch_bytes);
        if (fs_tag_off != 0) {
            v8w_overlay_patch(buf, pos, chunk, (uint64_t)fs_tag_off, pre_fs_patch, 4u);
        }
        if (!s9_io_write_exact(out_io, buf, chunk)) {
            rc = S9_ERR_IO;
            goto done;
        }
        pos += (uint64_t)chunk;
        left -= (uint64_t)chunk;
    }

    /* Phase B: Stream staged V8 strips sequentially from scratch_in_io -> out_io */
    if (scratch_in_io->seek && scratch_in_io->seek(scratch_in_io->ctx, 0, S9_SEEK_SET) != 0) {
        rc = S9_ERR_IO;
        goto done;
    }
    uint64_t payload_total = (uint64_t)(layout->total_file_size - layout->first_strip_off);
    uint64_t payload_done = 0;
    uint32_t next_q = 1u;
    while (payload_done < payload_total) {
        uint64_t rem = payload_total - payload_done;
        size_t chunk = (rem < buf_cap) ? (size_t)rem : buf_cap;
        if (!s9_io_read_exact(scratch_in_io, buf, chunk) ||
            !s9_io_write_exact(out_io, buf, chunk)) {
            rc = S9_ERR_IO;
            goto done;
        }
        payload_done += (uint64_t)chunk;
        if (progress_cb && next_q <= 4u && payload_done * 4u >= payload_total * (uint64_t)next_q) {
            progress_cb(progress_ctx, "WRITE", next_q, 4u);
            next_q++;
        }
    }

done:
    s9_free(alloc, buf);
    return rc;
}

uint32_t s9_v8_rw2_writer_strip_count(const struct s9_v8_rw2_writer *w) {
    return w ? w->num_strips : 0u;
}

void s9_v8_rw2_writer_strip_rect(const struct s9_v8_rw2_writer *w, uint32_t idx,
                                 s9_v8_strip_rect_t *out_rect) {
    if (!w || !out_rect || idx >= w->num_strips) return;
    *out_rect = w->rects[idx];
}

int s9_v8_rw2_writer_begin_strip(struct s9_v8_rw2_writer *w, uint32_t idx) {
    if (!w || idx >= w->num_strips || w->in_strip) return S9_ERR_INVALID_ARG;
    if (idx > 0) {
        int rc = v8w_pad_to_align(w, S9_V8_STRIP_ALIGN);
        if (rc != S9_OK) return rc;
    }
    if (w->cur_out_pos > 0xFFFFFFFFu) return S9_ERR_RANGE;
    w->out_strip_offsets[idx] = (uint32_t)w->cur_out_pos;
    w->active_strip = idx;
    w->in_strip = true;
    w->buf_pos = 0;
    w->bit_acc = 0;
    w->nbits = 0;
    w->strip_total_bits = 0;
    memcpy(w->pred, w->init_pred, sizeof(w->pred));
    return S9_OK;
}

int s9_v8_rw2_writer_write_pair(struct s9_v8_rw2_writer *w,
                                const uint16_t *strip_row0,
                                const uint16_t *strip_row1) {
    if (!w || !w->in_strip || !strip_row0 || !strip_row1) return S9_ERR_INVALID_ARG;
    uint32_t blocks = w->rects[w->active_strip].width >> 1;
    uint16_t first_pred[4] = {0, 0, 0, 0};

    const uint8_t *total_len = w->total_len;
    const uint32_t *prefix = w->prefix;
    const uint32_t num_symbols = w->num_symbols;
    uint8_t *io_buf = w->io_buf;
    const size_t io_buf_cap = w->io_buf_cap;
    size_t buf_pos = w->buf_pos;
    uint64_t bit_acc = w->bit_acc;
    int nbits = w->nbits;
    uint16_t pred[4] = { w->pred[0], w->pred[1], w->pred[2], w->pred[3] };

    for (uint32_t bx = 0; bx < blocks; ++bx) {
        /*
         * Fast interior 2x2 block encoder (>99.5% of blocks):
         *   When bx >= 1, num_symbols >= 17 (covers all uint16 diffs 0..65535), and
         *   >= 16 bytes remain in io_buf, unroll all 4 Bayer channels with zero per-pixel
         *   bounds checks, zero per-pixel bit-count adds, and branchless category/payload.
         */
        if (bx >= 1u && num_symbols >= 17u && buf_pos + 16u <= io_buf_cap) {
            uint16_t p0 = pred[0], p1 = pred[1], p2 = pred[2], p3 = pred[3];
            while (bx < blocks && buf_pos + 16u <= io_buf_cap) {
                const uint16_t x0 = strip_row0[bx * 2u + 0u];
                const uint16_t x1 = strip_row1[bx * 2u + 0u];
                const uint16_t x2 = strip_row0[bx * 2u + 1u];
                const uint16_t x3 = strip_row1[bx * 2u + 1u];

                #define V8W_FAST_CHAN(PX, PVAR) do { \
                    int32_t diff_ = (int32_t)(PX) - (int32_t)(PVAR); \
                    (PVAR) = (PX); \
                    uint32_t ad_ = (diff_ < 0) ? (uint32_t)(-diff_) : (uint32_t)diff_; \
                    uint32_t cat_ = v8_diff_category(ad_); \
                    int tot_ = (int)total_len[cat_]; \
                    uint32_t neg_ = (uint32_t)(-(int32_t)(diff_ < 0)); \
                    uint32_t pay_ = (uint32_t)diff_ + (neg_ & ((1u << cat_) - 1u)); \
                    bit_acc = (bit_acc << tot_) | (uint64_t)(prefix[cat_] | pay_); \
                    nbits += tot_; \
                    if (nbits >= 32) { \
                        nbits -= 32; \
                        v8_wr32le(io_buf + buf_pos, v8_rbit32((uint32_t)(bit_acc >> nbits))); \
                        buf_pos += 4u; \
                    } \
                } while (0)

                V8W_FAST_CHAN(x0, p0);
                V8W_FAST_CHAN(x1, p1);
                V8W_FAST_CHAN(x2, p2);
                V8W_FAST_CHAN(x3, p3);
                #undef V8W_FAST_CHAN

                bx++;
            }
            pred[0] = p0; pred[1] = p1; pred[2] = p2; pred[3] = p3;
            if (bx >= blocks) break;
        }

        uint16_t px[4];
        px[0] = strip_row0[bx * 2u + 0u];
        px[1] = strip_row1[bx * 2u + 0u];
        px[2] = strip_row0[bx * 2u + 1u];
        px[3] = strip_row1[bx * 2u + 1u];

        for (int k = 0; k < 4; ++k) {
            int32_t diff = (int32_t)px[k] - (int32_t)pred[k];
            pred[k] = px[k];

            uint32_t ad = (diff < 0) ? (uint32_t)(-diff) : (uint32_t)diff;
            uint32_t cat = v8_diff_category(ad);
            if (cat >= num_symbols) {
                w->buf_pos = buf_pos;
                w->bit_acc = bit_acc;
                w->nbits = nbits;
                return S9_ERR_RANGE;
            }

            /*
             * Combine Huffman symbol (<=16 bits) + diff payload (<=16 bits) in one shift.
             * nbits < 32 before append -> nbits <= 63 after append (zero overflow).
             */
            int tot_bits = total_len[cat];
            uint32_t payload = (diff >= 0) ? (uint32_t)diff
                : (uint32_t)diff + ((1u << cat) - 1u);
            uint32_t combined = prefix[cat] | payload;

            bit_acc = (bit_acc << tot_bits) | (uint64_t)combined;
            nbits += tot_bits;

            if (nbits >= 32) {
                nbits -= 32;
                uint32_t top32 = (uint32_t)(bit_acc >> nbits);
                uint32_t le4 = v8_rbit32(top32);
                if (buf_pos + 4u > io_buf_cap) {
                    w->buf_pos = buf_pos;
                    int rc = v8w_flush_buf(w);
                    if (rc != S9_OK) {
                        w->bit_acc = bit_acc;
                        w->nbits = nbits;
                        return rc;
                    }
                    buf_pos = 0;
                }
                v8_wr32le(io_buf + buf_pos, le4);
                buf_pos += 4u;
            }
        }
        if (bx == 0) {
            first_pred[0] = pred[0];
            first_pred[1] = pred[1];
            first_pred[2] = pred[2];
            first_pred[3] = pred[3];
        }
    }

    w->buf_pos = buf_pos;
    w->bit_acc = bit_acc;
    w->nbits = nbits;
    memcpy(w->pred, first_pred, sizeof(first_pred));
    return S9_OK;
}

int s9_v8_rw2_writer_end_strip(struct s9_v8_rw2_writer *w) {
    if (!w || !w->in_strip) return S9_ERR_INVALID_ARG;

    /*
     * Venus Engine DC-S9 V8 hardware ASIC appends 2 all-zero Bayer row-pairs
     * (4 zero rows) at the end of every strip to flush its hardware pipeline.
     * Matching this makes our V8 bitstream 100% byte-identical to camera output.
     */
    uint32_t pairs_x = w->rects[w->active_strip].width / 2u;
    for (int extra_pair = 0; extra_pair < 2; ++extra_pair) {
        for (uint32_t bx = 0; bx < pairs_x; ++bx) {
            for (int k = 0; k < 4; ++k) {
                int32_t diff = -(int32_t)w->pred[k];
                w->pred[k] = 0u;
                uint32_t ad = (diff < 0) ? (uint32_t)(-diff) : (uint32_t)diff;
                uint32_t cat = v8_diff_category(ad);
                if (cat >= w->num_symbols) return S9_ERR_RANGE;
                int rc = v8w_put_bits(w, w->prefix[cat] >> cat, (int)(w->total_len[cat] - cat));
                if (rc != S9_OK) return rc;
                if (cat > 0) {
                    uint32_t payload = (uint32_t)(diff + (int32_t)((1u << cat) - 1u));
                    rc = v8w_put_bits(w, payload, (int)cat);
                    if (rc != S9_OK) return rc;
                }
            }
        }
    }

    w->strip_total_bits =
        ((w->cur_out_pos - (uint64_t)w->out_strip_offsets[w->active_strip]) + (uint64_t)w->buf_pos) * 8u +
        (uint64_t)w->nbits;
    if (w->strip_total_bits > 0xFFFFFFFFu) return S9_ERR_RANGE;
    w->out_strip_bitlens[w->active_strip] = (uint32_t)w->strip_total_bits;

    while (w->nbits >= 8) {
        w->nbits -= 8;
        uint8_t b = (uint8_t)((w->bit_acc >> w->nbits) & 0xFFu);
        if (w->buf_pos == w->io_buf_cap) {
            int rc_f = v8w_flush_buf(w);
            if (rc_f != S9_OK) return rc_f;
        }
        w->io_buf[w->buf_pos++] = s9_bitrev8[b];
    }
    if (w->nbits > 0) {
        if (w->buf_pos == w->io_buf_cap) {
            int rc_f = v8w_flush_buf(w);
            if (rc_f != S9_OK) return rc_f;
        }
        uint8_t b = (uint8_t)((w->bit_acc << (8 - w->nbits)) & 0xFFu);
        w->io_buf[w->buf_pos++] = s9_bitrev8[b];
        w->nbits = 0;
        w->bit_acc = 0;
    }
    int rc = v8w_flush_buf(w);
    if (rc != S9_OK) return rc;

    /* Match DC-S9 FW 0210 ASIC padding: 32-byte between strips, 1024-byte at EOF. */
    uint32_t pad_align = (w->active_strip + 1u < w->num_strips) ? S9_V8_STRIP_ALIGN : S9_V8_EOF_ALIGN;
    rc = v8w_pad_to_align(w, pad_align);
    if (rc != S9_OK) return rc;

    w->in_strip = false;
    return S9_OK;
}

int s9_v8_rw2_writer_finish(struct s9_v8_rw2_writer *w) {
    if (!w || w->in_strip) return S9_ERR_INVALID_ARG;
    if (w->cur_out_pos > 0xFFFFFFFFu) return S9_ERR_RANGE;

    /* Sequential zero-seek mode: verify prepatched header matched actual output */
    if (w->has_prepatch) {
        if ((uint32_t)w->cur_out_pos != w->prepatch.total_file_size) {
            return S9_ERR_IO;
        }
        for (uint32_t i = 0; i < w->num_strips; ++i) {
            if (w->out_strip_offsets[i] != w->prepatch.strip_offsets[i] ||
                w->out_strip_bitlens[i] != w->prepatch.strip_bitlens[i]) {
                return S9_ERR_IO;
            }
        }
        return S9_OK;
    }

    /* Staged strip-only pass or dry-run sink: layout is queried via s9_v8_rw2_writer_get_layout */
    if (w->staged_strips_only || !w->out_io->seek) {
        return S9_OK;
    }

    uint8_t patch[S9_V8_MAX_STRIPS * 4u];
    size_t patch_bytes = (size_t)w->num_strips * 4u;

    /* Patch IFD0 tag 0x0044 (StripByteOffsets) */
    for (uint32_t i = 0; i < w->num_strips; ++i) {
        v8_wr32le(patch + i * 4u, w->out_strip_offsets[i]);
    }
    if (w->out_io->seek(w->out_io->ctx, (int64_t)(w->off_tag_off + 2u), S9_SEEK_SET) != 0 ||
        !s9_io_write_exact(w->out_io, patch, patch_bytes)) {
        return S9_ERR_IO;
    }

    /* Patch IFD0 tag 0x0046 (StripDataSize in bits) */
    for (uint32_t i = 0; i < w->num_strips; ++i) {
        v8_wr32le(patch + i * 4u, w->out_strip_bitlens[i]);
    }
    if (w->out_io->seek(w->out_io->ctx, (int64_t)(w->bits_tag_off + 2u), S9_SEEK_SET) != 0 ||
        !s9_io_write_exact(w->out_io, patch, patch_bytes)) {
        return S9_ERR_IO;
    }

    /*
     * Patch IFD0[0x0064] -> subtag 0x0122 (exact total RW2 file size in bytes).
     * Required by DC-S9 in-camera RAW Processing to accept the rewritten RW2.
     */
    if (w->file_size_tag_off != 0) {
        uint8_t fs_le[4];
        v8_wr32le(fs_le, (uint32_t)w->cur_out_pos);
        if (w->out_io->seek(w->out_io->ctx, (int64_t)w->file_size_tag_off, S9_SEEK_SET) != 0 ||
            !s9_io_write_exact(w->out_io, fs_le, 4u)) {
            return S9_ERR_IO;
        }
    }

    return S9_OK;
}

void s9_v8_rw2_writer_get_layout(const struct s9_v8_rw2_writer *w,
                                 s9_v8_prepatch_t *out_layout) {
    if (!w || !out_layout) return;
    memset(out_layout, 0, sizeof(*out_layout));
    out_layout->num_strips = w->num_strips;
    out_layout->first_strip_off = w->first_strip_off;
    for (uint32_t i = 0; i < w->num_strips && i < 16u; ++i) {
        out_layout->strip_offsets[i] = w->out_strip_offsets[i];
        out_layout->strip_bitlens[i] = w->out_strip_bitlens[i];
    }
    out_layout->total_file_size = (uint32_t)w->cur_out_pos;
}

void s9_v8_rw2_writer_close(struct s9_v8_rw2_writer *w, const s9_alloc_t *alloc) {
    if (!w) return;
    if (w->io_buf) {
        s9_free(alloc, w->io_buf);
        w->io_buf = NULL;
    }
    s9_free(alloc, w);
}
