#ifndef S9HDR_LUT_H
#define S9HDR_LUT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s9hdr_io.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Crazy LUTs (Scheme A — 100% RAM-only SD /LUTS/ Hot-Injection) Core Engine.
 * Freestanding C11 (zero stdio/libc float-parser dependency):
 *   - Supports .cube / .cub (N = 2..65, e.g. 17^3 / 33^3 / 65^3) and Panasonic .vlt (17^3 12-bit)
 *   - Parses TITLE ('...' or "..."), #LUMIXPHOTOSTYLE <TAG>, DOMAIN_MIN / DOMAIN_MAX
 *   - Exact 6-tetrahedra barycentric 3D resampling to 33^3 u16 and Venus R2Y 17^3 21-bit TDL
 *   - Supports dual-LUT composition (LUT2(LUT1(rgb)) with independent 0..100% opacities)
 *   - Compact 1024-entry SD LUT catalog (64 bytes/entry = 64 KiB total)
 */

#define S9_LUT_MAX_SLOTS            1024u
#define S9_LUT_MIN_SIZE             2u
#define S9_LUT_MAX_SIZE             65u
#define S9_LUT_VENUS_TDL_SIZE       17u
#define S9_LUT_VENUS_TDL_NODES      (17u * 17u * 17u) /* 4913 */
#define S9_LUT_VENUS_TDL_MAX_VAL    ((1u << 21) - 1u) /* 0x1FFFFF (21-bit FS=2^21) */
#define S9_LUT_VENUS_CUBE33_SIZE    33u
#define S9_LUT_VENUS_CUBE33_NODES   (33u * 33u * 33u) /* 35937 */

#define S9_LUT_TITLE_MAX            64u
#define S9_LUT_PSTAG_MAX            16u
#define S9_LUT_PATH_MAX             64u   /* Up to ~20 UTF-8 Chinese chars or 63 ASCII chars */
#define S9_LUT_ENTRY_TITLE_MAX      60u   /* Exact 128 B s9_lut_entry_t (128 KiB for 1024) */

/* Known Panasonic DC-S9 PhotoStyle IDs (confirmed V-Log=0x0A, LUT=0x23, ARRI=0x25) */
typedef enum s9_photostyle_id {
    S9_PS_UNKNOWN        = 0xFFu,
    S9_PS_STD            = 0x01u,
    S9_PS_VIVID          = 0x02u,
    S9_PS_NAT            = 0x03u,
    S9_PS_MONO           = 0x04u,
    S9_PS_LANDSCAPE      = 0x05u,
    S9_PS_PORTRAIT       = 0x06u,
    S9_PS_FLAT           = 0x08u,
    S9_PS_VLOG           = 0x0Au,
    S9_PS_L_MONO         = 0x0Bu,
    S9_PS_L_MONO_D       = 0x0Cu,
    S9_PS_LIKE709        = 0x0Eu,
    S9_PS_CINED2         = 0x12u,
    S9_PS_CINEV2         = 0x13u,
    S9_PS_L_MONO_S       = 0x18u,
    S9_PS_L_CLASSIC_NEO  = 0x1Au,
    S9_PS_LEICA_MONO     = 0x1Eu,
    S9_PS_REALTIME_LUT   = 0x23u,
    S9_PS_ARRI_LOGC3     = 0x25u
} s9_photostyle_id_t;

typedef enum s9_lut_flags {
    S9_LUT_FLAG_VALID    = 0x01u,
    S9_LUT_FLAG_VLT      = 0x02u,
    S9_LUT_FLAG_FAVORITE = 0x04u,
    S9_LUT_FLAG_DIR      = 0x08u
} s9_lut_flags_t;

typedef struct s9_lut_meta {
    char     title[S9_LUT_TITLE_MAX];
    char     base_ps_tag[S9_LUT_PSTAG_MAX];
    uint8_t  base_ps_id;
    uint8_t  lut_size;
    uint8_t  is_vlt;
    uint8_t  has_domain;
    float    domain_min[3];
    float    domain_max[3];
} s9_lut_meta_t;

/* Compact 64-byte catalog row -> 1024 entries = 64 KiB */
typedef struct s9_lut_entry {
    char     rel_path[S9_LUT_PATH_MAX];      /* Relative to A:\LUTS\, e.g. "FJ3513.cub" */
    char     title[S9_LUT_ENTRY_TITLE_MAX];  /* Short OSD display title */
    uint8_t  base_ps_id;                     /* s9_photostyle_id_t */
    uint8_t  lut_size;                       /* 17, 33, 65, or 0 if not yet probed */
    uint8_t  flags;                          /* s9_lut_flags_t */
    uint8_t  reserved;
} s9_lut_entry_t;

typedef struct s9_lut_catalog {
    s9_lut_entry_t *entries; /* Caller-owned array of at least capacity entries */
    uint16_t        capacity;
    uint16_t        count;
} s9_lut_catalog_t;

/* Map #LUMIXPHOTOSTYLE tag string (case-insensitive, ignores '-', '_', spaces) -> ID */
uint8_t s9_lut_parse_photostyle_tag(const char *tag, size_t len);
const char *s9_lut_photostyle_name(uint8_t ps_id);

/* Check if filename ends with .cube, .cub, or .vlt (case-insensitive) */
bool s9_lut_is_supported_ext(const char *filename);

/* Fast metadata-only probe (first ~1-2 KiB of file) */
int s9_lut_probe_header_mem(const uint8_t *buf, size_t len, s9_lut_meta_t *out_meta);
int s9_lut_probe_header_io(s9_io_t *io, s9_lut_meta_t *out_meta);

/*
 * Full streaming 3D LUT parser (.cube / .cub / .vlt).
 * Outputs normalized [0.0 .. 1.0] RGB triplets in standard .cube R-fastest order:
 *   index(r, g, b) = ((b * N + g) * N + r) * 3
 * Caller supplies out_rgb with at least out_rgb_cap_floats >= N*N*N*3 floats
 * (for N=33: 107,811 floats = 431,244 bytes).
 */
int s9_lut_parse_mem(const uint8_t *buf, size_t len,
                     s9_lut_meta_t *out_meta,
                     float *out_rgb, size_t out_rgb_cap_floats);
int s9_lut_parse_io(s9_io_t *io,
                    s9_lut_meta_t *out_meta,
                    float *out_rgb, size_t out_rgb_cap_floats);

/* Exact 6-tetrahedra barycentric 3D LUT lookup for r,g,b in [0.0 .. 1.0] */
void s9_lut_eval_tetrahedral(const float *cube_rgb, uint32_t n,
                             float r, float g, float b,
                             float out_rgb[3]);

/* Blend cube in-place with identity cube at opacity_pct in [0 .. 100] */
void s9_lut_apply_opacity(float *cube_rgb, uint32_t n, uint8_t opacity_pct);

/*
 * Compose two 3D LUTs into out_rgb[out_n^3 * 3]:
 *   y = mix(x, LUT1(x), op1) -> z = mix(y, LUT2(y), op2)
 * out_rgb must not alias lut1 or lut2.
 */
int s9_lut_compose(const float *lut1, uint32_t n1, uint8_t op1_pct,
                   const float *lut2, uint32_t n2, uint8_t op2_pct,
                   float *out_rgb, uint32_t out_n);

/* Resample N^3 float cube -> dst_n^3 interleaved RGB uint16_t scaled to [0 .. max_val] */
int s9_lut_resample_to_u16(const float *src_rgb, uint32_t src_n,
                           uint32_t dst_n, uint16_t max_val,
                           uint16_t *dst_u16);

/*
 * Resample N^3 float cube -> Panasonic Venus R2Y hardware TDL 17^3 planar table:
 *   dst_r[4913], dst_g[4913], dst_b[4913], values in [0 .. (1<<21)-1]
 *   Node index order: ((b * 17 + g) * 17 + r).
 */
int s9_lut_resample_to_venus_tdl17(const float *src_rgb, uint32_t src_n,
                                   uint32_t *dst_r, uint32_t *dst_g, uint32_t *dst_b);

/* Catalog management (up to S9_LUT_MAX_SLOTS = 1024 entries) */
void s9_lut_catalog_init(s9_lut_catalog_t *cat, s9_lut_entry_t *storage, uint16_t capacity);
int  s9_lut_catalog_add(s9_lut_catalog_t *cat,
                        const char *rel_path,
                        const char *title_opt,
                        uint8_t base_ps_id,
                        uint8_t lut_size,
                        uint8_t flags);
/* Parse A:\LUTS\INDEX.TXT lines: "rel_path" or "rel_path|Title|PSTAG" */
uint16_t s9_lut_catalog_parse_index(s9_lut_catalog_t *cat, const char *text, size_t len);
/* Case-insensitive alphabetical sort by rel_path (in-place shell sort, O(N log^2 N), zero stack bloat) */
void s9_lut_catalog_sort(s9_lut_catalog_t *cat);

#ifdef __cplusplus
}
#endif

#endif /* S9HDR_LUT_H */
