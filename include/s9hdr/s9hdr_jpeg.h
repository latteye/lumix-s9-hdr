#ifndef S9HDR_JPEG_H
#define S9HDR_JPEG_H

#include "s9hdr_align.h"
#include "s9hdr_io.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*s9_jpeg_progress_fn)(void *user_ctx, uint32_t row_done, uint32_t total_rows);

typedef struct s9_jpeg_exif {
    uint32_t width;
    uint32_t height;
    uint8_t  components;
    uint8_t  y_h_samp;
    uint8_t  y_v_samp;
    bool     has_exposure;
    double   exposure_time_sec;
    double   f_number;
    uint32_t iso;
    bool     has_bias;
    double   exposure_bias_ev;
    double   computed_ev;
    bool     has_focal_mm;
    double   focal_length_mm;
    bool     has_exposure_mode;
    uint16_t exposure_mode;        /* 0xA402: 0=Auto, 1=Manual, 2=Auto bracket */
    bool     has_mn_bracket;
    uint16_t mn_bracket_mode;      /* MakerNote 0x0045: 0=Off, >0=Bracket */
    uint32_t mn_sequence_num;      /* MakerNote 0x002B: 1-based burst sequence */
    bool     has_capture_time;
    int64_t  capture_time_ms;      /* 0x9003 DateTimeOriginal + 0x9291 SubSecTimeOriginal */

    /* Embedded APP1 IFD1 grid thumbnail (~160x120) */
    bool     has_ifd1_thumb;
    uint32_t ifd1_thumb_off;      /* File offset of thumbnail SOI */
    uint32_t ifd1_thumb_len;      /* Original thumbnail byte length */
    uint32_t ifd1_thumb_cap;      /* Max bytes available inside APP1 without resizing APP1 */
    uint32_t ifd1_len_field_off;  /* File offset of 4-byte IFD1 tag 0x0202 value */

    /* Embedded APP2 CIPA MPF Display Preview (~1440x1080) */
    bool     has_mpf;
    bool     mpf_little_endian;
    uint32_t mpf_tiff_off;        /* File offset of MPF 'II*\0' / 'MM\0*' header */
    uint32_t mpf_entry0_size_off; /* File offset of MPEntry[0].size (u32) */
    uint32_t mpf_entry1_size_off; /* File offset of MPEntry[1].size (u32) */
    uint32_t mpf_entry1_off_off;  /* File offset of MPEntry[1].data_offset (u32, rel to mpf_tiff_off) */
    uint32_t mp2_src_off;         /* Source file offset of MPF image #2 SOI */
    uint32_t mp2_src_size;        /* Source byte length of MPF image #2 */

    uint32_t prefix_end_off;      /* End of APPn metadata segments (before first DQT/SOF/DHT) */
} s9_jpeg_exif_t;

/* Deferred MPF + Ultra HDR XMP GContainer header patch for sequential-only writers (seek == NULL) */
typedef struct s9_jpeg_mpf_patch {
    bool     valid;
    bool     little_endian;
    uint32_t entry0_size_off;
    uint32_t entry0_size_val;
    uint32_t entry1_size_off;
    uint32_t entry1_size_val;
    uint32_t entry1_off_off;
    uint32_t entry1_off_val;
    bool     has_entry2;
    uint32_t entry2_size_off;
    uint32_t entry2_size_val;
    uint32_t entry2_off_off;
    uint32_t entry2_off_val;
    bool     has_xmp_gc;
    uint32_t xmp_body_off;        /* Offset of Primary XMP XML payload inside first chunk */
    uint32_t xmp_body_cap;        /* Fixed byte capacity of Primary XMP XML payload */
    uint32_t xmp_primary_pad;     /* GContainer Primary Item:Padding (bytes before GainMap SOI) */
    uint32_t xmp_gainmap_len;     /* GContainer GainMap Item:Length (GainMap JPEG byte length) */
    char     xmp_about[48];       /* Preserved anchor rdf:about="..." (e.g. Panasonic uuid:...) */
} s9_jpeg_mpf_patch_t;

typedef struct s9_jpeg_fuse_cfg {
    uint8_t  quality;             /* 1..100 (default: 93) */
    float    deghost_strength;    /* 0.0 = off, 1.0 = normal, 2.0 = strong */
    bool     auto_align;          /* Estimate shifts when shifts_opt == NULL */
    const s9_align_offset_t *shifts_opt;      /* Optional exact precomputed shifts (in ref_sensor_width coords) */
    const s9_align_offset_t *gyro_priors_opt; /* Optional live IMU gyro priors to seed fine high-res search */
    uint32_t ref_sensor_width;    /* Sensor width for scaling shifts_opt/gyro_priors_opt (0 = JPEG width) */
    const s9_smp_exec_t *smp_opt; /* Optional dual-core SMP co-worker (Core 0: Decode; Core 1: Mertens+Encode) */
    s9_jpeg_progress_fn progress_cb;
    void    *progress_ctx;
    bool     fast_fuse;           /* Opt-in aggressive fast mode (default false) */
    bool     ultra_hdr;           /* Opt-in Ultra HDR (ISO/IEC 21496-1 + GContainer XMP + Gain Map, default false) */
    float    hdr_headroom_ev;     /* Optional HDR headroom override in EV (0.0 = auto from EV span, clamped 1.0..3.5) */
} s9_jpeg_fuse_cfg_t;

typedef struct s9_jpeg_fuse_stats {
    uint32_t width;
    uint32_t height;
    s9_align_offset_t shifts[3];
    uint32_t primary_bytes;
    uint32_t mpf_preview_bytes;
    uint32_t gainmap_bytes;
    uint32_t thumb_bytes;
    uint32_t smp_workers_used;
    s9_jpeg_mpf_patch_t mpf_patch;
} s9_jpeg_fuse_stats_t;

void s9_jpeg_fuse_cfg_default(s9_jpeg_fuse_cfg_t *cfg);

/* Probe JPEG dimensions, EXIF EV, IFD1 thumbnail, and Panasonic APP2 MPF preview */
int s9_jpeg_probe_exif(s9_io_t *io, s9_jpeg_exif_t *out_exif);

/* Apply deferred MPF header patch to an in-memory first-chunk buffer [0 .. buf_len) */
void s9_jpeg_apply_mpf_patch_mem(uint8_t *first_chunk,
                                 size_t chunk_len,
                                 const s9_jpeg_mpf_patch_t *patch);

/*
 * Stream-fuse 3 LUT-graded Panasonic/Baseline JPEGs (0 EV anchor = in_jpg[0],
 * -EV = in_jpg[1], +EV = in_jpg[2]) using Multi-Scale Laplacian Pyramid
 * Mertens Exposure Fusion:
 *   1. Fuses embedded 160x120 IFD1 thumbnail in-place inside APP1 + builds
 *      5-level global coarse Mertens pyramid weights (zero strip seams/halos).
 *   2. Streams full-resolution MCU strips (< 450 KiB peak heap at 6000x4000)
 *      with 2-scale local Laplacian detail preservation + motion de-ghosting.
 *   3. Fuses embedded 1440x1080 CIPA MPF Display Preview so LUMIX in-camera
 *      Playback (grid, instant view, magnify zoom) & LUMIX Lab work natively.
 */
int s9_jpeg_fuse_streams(s9_io_t in_jpg[3],
                         s9_io_t *out_jpg,
                         const s9_jpeg_fuse_cfg_t *cfg,
                         const s9_alloc_t *alloc,
                         s9_jpeg_fuse_stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* S9HDR_JPEG_H */
