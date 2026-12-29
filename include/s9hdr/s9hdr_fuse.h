#ifndef S9HDR_FUSE_H
#define S9HDR_FUSE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s9hdr_align.h"
#include "s9hdr_dng.h"
#include "s9hdr_io.h"
#include "s9hdr_rw2.h"

#ifdef __cplusplus
extern "C" {
#endif

#define S9_MAX_BRACKET_FRAMES 9u
#define S9_DEFAULT_BAND_ROWS  8u

typedef enum s9_output_format {
    S9_OUT_DNG_16 = 0, /* Standard 16-bit linear Bayer DNG 1.4 */
    S9_OUT_RW2_V8 = 1  /* Native Panasonic DC-S9 14-bit V8 lossless RW2 (in-camera RAW Processing + Real-Time LUT compatible) */
} s9_output_format_t;

typedef enum s9_rw2_tonemap {
    S9_TM_HIGHLIGHT_ROLLOFF = 0, /* 2x2 Bayer ratio-preserving C1 highlight shoulder into 14-bit (linear midtones, zero chroma shift) */
    S9_TM_LINEAR_SCALE      = 1  /* Pure linear scaling of [0..E_max] into 14-bit sensor white */
} s9_rw2_tonemap_t;

typedef struct s9_fuse_config {
    /*
     * Optional manual EV offsets relative to an arbitrary zero (length = frame_count).
     * When NULL, EV differences are automatically computed from each frame's EXIF
     * ExposureTime / FNumber / ISO (with ExposureBiasValue fallback).
     */
    const double *manual_ev;

    /*
     * Index of reference frame (-1 = auto-select median exposure frame).
     */
    int32_t ref_index;

    /* Output container format (default S9_OUT_DNG_16 in C API; CLI auto-selects .rw2 vs .dng). */
    s9_output_format_t output_format;

    /* Highlight mapping strategy when output_format == S9_OUT_RW2_V8. */
    s9_rw2_tonemap_t rw2_tonemap;

    /* Linear-to-shoulder knee as fraction of ref white for S9_TM_HIGHLIGHT_ROLLOFF (default 0.65f). */
    float rw2_shoulder;

    /*
     * Motion de-ghosting strength (0.0f = off, 1.0f = default balanced, >1.0f = stricter).
     * Compares non-reference frames against the non-clipped reference frame using photon + read noise
     * tolerances with zero extra full-frame RAM.
     */
    float deghost_strength;

    /*
     * Soft highlight saturation roll-off thresholds as a fraction of (white - black).
     * Defaults: sat_start = 0.90f, sat_end = 0.98f.
     */
    float sat_start;
    float sat_end;

    /*
     * Output streaming band height in rows (default S9_DEFAULT_BAND_ROWS = 8).
     * Controls output write coalescing vs. RAM footprint (~width * band_rows * 2 B).
     */
    uint32_t band_rows;

    /* Alignment strategy (none, gyro hint, or low-memory streaming block match). */
    s9_align_config_t align;

    /* Optional progress callback (NULL = disabled). */
    void (*progress_cb)(void *user_ctx, const char *stage, uint32_t step, uint32_t total);
    void *progress_ctx;

    /*
     * Optional single-pass scratch-file callbacks for non-seekable V8 RW2 output streams
     * (e.g. DC-S9 Venus RTOS). When both are set and output->seek == NULL, Pass 1 writes
     * encoded V8 strips to scratch_w once, then streams patched header + scratch_r to output
     * without re-decoding or re-fusing a second pass.
     */
    int (*scratch_open_write)(void *user_ctx, s9_io_t *out_scratch_w);
    int (*scratch_open_read)(void *user_ctx, s9_io_t *out_scratch_r);
    void *scratch_ctx;

    /* Optional dual-core SMP co-worker (Core 0: V8 decode; Core 1: NEON fuse + V8 encode). */
    const s9_smp_exec_t *smp_opt;

    /* Opt-in aggressive fast synthesis mode (default false). */
    bool fast_fuse;
} s9_fuse_config_t;

typedef struct s9_fuse_stats {
    uint32_t width;
    uint32_t height;
    size_t frame_count;
    size_t ref_index;
    s9_output_format_t output_format;
    double ev_offsets[S9_MAX_BRACKET_FRAMES];      /* Relative to ref frame (ref = 0.0 EV) */
    double exposure_ratios[S9_MAX_BRACKET_FRAMES]; /* 2^(ev_offsets[i]) */
    s9_align_offset_t offsets[S9_MAX_BRACKET_FRAMES];
    double baseline_exposure_ev;                   /* Written to DNG BaselineExposure */
    uint64_t all_clipped_pixels;                   /* Pixels saturated in every input frame */
    uint64_t deghosted_pixels;                     /* Pixels where motion rejection attenuated >= 1 frame */
    uint16_t out_min;
    uint16_t out_max;
    uint32_t smp_workers_used; /* 2 when dual-core pipeline active, 1 when single-core */
} s9_fuse_stats_t;

/* Fill s9_fuse_config_t with recommended DC-S9 defaults. */
void s9_fuse_config_default(s9_fuse_config_t *cfg);

/*
 * Run the full low-memory streaming HDR pipeline:
 *   1. Open all input RW2 streams and validate matching dimensions / CFA.
 *   2. Resolve relative EV offsets (manual or EXIF) and reference frame.
 *   3. Estimate Bayer-even translation shifts per configured alignment mode.
 *   4. Stream rows band-by-band through MLE SNR-weighted linear exposure fusion
 *      directly into a standard 16-bit linear Bayer DNG output stream.
 */
int s9_hdr_fuse_streams(s9_io_t *inputs, size_t frame_count,
                        s9_io_t *output_dng,
                        const s9_fuse_config_t *config,
                        const s9_alloc_t *alloc,
                        s9_fuse_stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* S9HDR_FUSE_H */
