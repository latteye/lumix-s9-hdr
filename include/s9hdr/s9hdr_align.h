#ifndef S9HDR_ALIGN_H
#define S9HDR_ALIGN_H

#include <stddef.h>
#include <stdint.h>

#include "s9hdr_io.h"
#include "s9hdr_rw2.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum s9_align_mode {
    S9_ALIGN_NONE        = 0, /* Zero shift (tripod / electronic-shutter fast AEB) */
    S9_ALIGN_GYRO_HINT   = 1, /* External/camera gyroscope translation hint, snapped to Bayer pitch */
    S9_ALIGN_BLOCK_MATCH = 2  /* Low-memory streaming downsampled green-channel block match */
} s9_align_mode_t;

typedef struct s9_align_offset {
    int32_t dx;       /* Horizontal shift in full-res Bayer pixels (always even) */
    int32_t dy;       /* Vertical shift in full-res Bayer pixels (always even) */
    float confidence; /* Normalized match confidence in [0, 1] */
} s9_align_offset_t;

typedef struct s9_align_config {
    s9_align_mode_t mode;
    int32_t max_shift_px; /* Maximum search radius in full-res pixels (default 32) */
    /* Optional per-frame gyro hints when mode == S9_ALIGN_GYRO_HINT (length = frame_count). */
    const s9_align_offset_t *gyro_hints;
    bool fast_mode; /* Reduced alignment height & search budget for fast_fuse mode (default false) */
} s9_align_config_t;

/*
 * Snap an arbitrary pixel offset to an even Bayer-grid offset so RGGB phase
 * is strictly preserved when sampling shifted frames.
 */
int32_t s9_align_snap_even(int32_t delta);

/*
 * Estimate Bayer-aligned translation offsets for every frame relative to ref_index.
 * For S9_ALIGN_BLOCK_MATCH, streams each frame into a compact downsampled green
 * thumbnail (<= 160x120 uint16_t = ~38 KB) rather than holding full images in RAM.
 */
int s9_align_estimate(s9_rw2_reader_t *readers, size_t frame_count, size_t ref_index,
                      const double *exposure_ratios,
                      const s9_align_config_t *config,
                      const s9_alloc_t *alloc,
                      s9_align_offset_t *out_offsets);

#ifdef __cplusplus
}
#endif

#endif /* S9HDR_ALIGN_H */
