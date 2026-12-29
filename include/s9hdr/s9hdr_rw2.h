#ifndef S9HDR_RW2_H
#define S9HDR_RW2_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s9hdr_io.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum s9_cfa_pattern {
    S9_CFA_RGGB = 1, /* R G / G B (Sony IMX410 / DC-S9 native RGBG) */
    S9_CFA_GRBG = 2, /* G R / B G */
    S9_CFA_GBRG = 3, /* G B / R G */
    S9_CFA_BGGR = 4  /* B G / G R */
} s9_cfa_pattern_t;

typedef enum s9_raw_packing {
    S9_RAW_PACK_UNKNOWN = 0,
    S9_RAW_PACK_12LE    = 1, /* 12-bit LSB-first packed (2 px / 3 bytes) */
    S9_RAW_PACK_12BE    = 2, /* 12-bit MSB-first packed (2 px / 3 bytes) */
    S9_RAW_PACK_14LE    = 3, /* 14-bit LSB-first packed (4 px / 7 bytes) */
    S9_RAW_PACK_14BE    = 4, /* 14-bit MSB-first packed (4 px / 7 bytes) */
    S9_RAW_PACK_16LE    = 5, /* 16-bit LE uncompressed (1 px / 2 bytes) */
    S9_RAW_PACK_PANA_V6 = 6, /* Panasonic RawFormat 6/7 (Phase 2 real-sample decoder hook) */
    S9_RAW_PACK_PANA_V8 = 8  /* Panasonic RawFormat 8 stripe lossless (Phase 2 real-sample decoder hook) */
} s9_raw_packing_t;

typedef struct s9_rw2_v8_tags {
    bool present;
    uint16_t strips_h;
    uint16_t strips_v;
    uint16_t init_pred[4]; /* R, G1, G2, B (tags 0x003C..0x003F) */
    uint32_t huf_off;      /* tag 0x0040 */
    uint32_t huf_bytes;
    uint32_t off_tag_off;  /* tag 0x0044 */
    uint32_t off_tag_bytes;
    uint32_t line_tag_off; /* tag 0x0045 */
    uint32_t line_tag_bytes;
    uint32_t bits_tag_off; /* tag 0x0046 */
    uint32_t bits_tag_bytes;
    uint32_t w_tag_off;    /* tag 0x0047 */
    uint32_t w_tag_bytes;
    uint32_t h_tag_off;    /* tag 0x0048 */
    uint32_t h_tag_bytes;
    uint32_t file_size_tag_off; /* IFD0[0x0064] -> subtag 0x0122 inline u32 offset (0 if absent) */
} s9_rw2_v8_tags_t;

typedef struct s9_rw2_info {
    uint16_t magic;                /* 0x0055 (Panasonic RW2) or 0x002A (standard TIFF) */
    uint32_t raw_width;            /* Full sensor row width in pixels */
    uint32_t raw_height;           /* Full sensor height in pixels */
    uint32_t crop_top;             /* Active crop top border */
    uint32_t crop_left;            /* Active crop left border */
    uint32_t crop_bottom;          /* Active crop bottom border (exclusive) */
    uint32_t crop_right;           /* Active crop right border (exclusive) */
    uint32_t active_width;         /* Active width = crop_right - crop_left */
    uint32_t active_height;        /* Active height = crop_bottom - crop_top */

    uint16_t bits_per_sample;      /* 12 or 14 (IFD0 tag 0x000A) */
    uint16_t panasonic_raw_format; /* IFD0 tag 0x002D (0 if absent) */
    uint16_t compression;          /* IFD0 tag 0x000B / 0x0103 */
    s9_raw_packing_t packing;      /* Resolved row packing mode */
    s9_cfa_pattern_t cfa;          /* Bayer CFA pattern */
    uint16_t orientation;          /* TIFF Orientation (default 1) */

    uint16_t black_level[4];       /* Per-CFA 2x2 black level (defaults: 512 for 14-bit, 128 for 12-bit) */
    uint16_t white_level;          /* Sensor white level (defaults: 16319 for 14-bit, 4095 for 12-bit) */
    bool has_black_level_tag;
    bool has_white_level_tag;

    uint32_t wb_levels[3];         /* WBRedLevel, WBGreenLevel, WBBlueLevel */
    bool has_wb;

    /* Exposure & bracket metadata from ExifIFD (0x8769) + Panasonic MakerNote (0x927C) */
    double exposure_time_sec;      /* 0x829A */
    double f_number;               /* 0x829D */
    uint32_t iso;                  /* 0x8827 or IFD0 0x0017 */
    double exposure_bias_ev;       /* 0x9204 */
    uint16_t exposure_mode;        /* 0xA402: 0=Auto, 1=Manual, 2=Auto bracket */
    uint16_t mn_bracket_mode;      /* MakerNote 0x0045: 0=Off, >0=Bracket */
    uint32_t mn_sequence_num;      /* MakerNote 0x002B: 1-based burst sequence */
    int64_t capture_time_ms;       /* 0x9003 DateTimeOriginal + 0x9291 SubSecTimeOriginal (UTC-like epoch ms) */
    bool has_exposure_time;
    bool has_f_number;
    bool has_iso;
    bool has_exposure_bias;
    bool has_exposure_mode;
    bool has_mn_bracket;
    bool has_capture_time;

    /* Raw payload location */
    uint64_t raw_data_offset;
    uint64_t raw_data_bytes;
    uint32_t row_stride_bytes;
    uint32_t stripe_count;         /* For Panasonic V8 inspection */
    s9_rw2_v8_tags_t v8;           /* Panasonic V8 lossless stripe metadata */

    char make[32];
    char model[32];
    char pana_raw_version[8];
} s9_rw2_info_t;

struct s9_v8_decoder;

typedef struct s9_rw2_reader {
    s9_io_t *io;
    const s9_alloc_t *alloc;
    s9_rw2_info_t info;
    uint8_t *packed_row_buf;       /* Single packed-row scratch buffer (O(width) bytes) */
    size_t packed_row_buf_size;
    struct s9_v8_decoder *v8;      /* Streaming Panasonic V8 decoder (allocated only for RawFormat=8) */
} s9_rw2_reader_t;

/* Parse RW2 header, IFD0, and ExifIFD without loading raw pixels into memory. */
int s9_rw2_inspect(s9_io_t *io, s9_rw2_info_t *out_info);

/* Open a streaming row reader (allocates only a single packed-row scratch buffer). */
int s9_rw2_open(s9_rw2_reader_t *reader, s9_io_t *io, const s9_alloc_t *alloc);
void s9_rw2_close(s9_rw2_reader_t *reader);

/*
 * Unpack a single active-area row (0 <= active_y < info.active_height) into
 * out_row[info.active_width]. Seeking is O(1) for all fixed-stride packed modes.
 */
int s9_rw2_read_row(s9_rw2_reader_t *reader, uint32_t active_y, uint16_t *out_row);

/*
 * Unpack a full-sensor row (0 <= raw_y < info.raw_height) including optical-black
 * borders into out_row[info.raw_width]. Used by native DC-S9 V8 RW2 pass-through.
 */
int s9_rw2_read_raw_row(s9_rw2_reader_t *reader, uint32_t raw_y, uint16_t *out_row);

/* Return row byte length for a given packing mode and raw pixel width. */
uint32_t s9_rw2_row_stride_bytes(uint32_t raw_width, s9_raw_packing_t packing);
const char *s9_raw_packing_str(s9_raw_packing_t packing);
const char *s9_cfa_pattern_str(s9_cfa_pattern_t cfa);

/*
 * Pack a single 16-bit row into 12-bit / 14-bit / 16-bit RW2 packed bytes.
 * Used by synthetic RW2 generator and round-trip tests.
 */
int s9_rw2_pack_row(const uint16_t *in_row, uint32_t width, s9_raw_packing_t packing,
                    uint8_t *out_buf, size_t out_buf_size);

/*
 * Write a complete standards-compatible Panasonic RW2 file (magic 0x0055,
 * Panasonic IFD0 tags + ExifIFD + packed raw payload) by streaming rows from
 * a callback generator. Keeps generator RAM strictly O(width).
 */
typedef void (*s9_rw2_row_gen_fn)(uint32_t y, uint32_t width, uint16_t *out_row, void *user_ctx);

int s9_rw2_write_synthetic(s9_io_t *io, const s9_alloc_t *alloc,
                           const s9_rw2_info_t *meta,
                           s9_rw2_row_gen_fn row_gen, void *user_ctx);

#ifdef __cplusplus
}
#endif

#endif /* S9HDR_RW2_H */
