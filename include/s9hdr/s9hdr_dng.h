#ifndef S9HDR_DNG_H
#define S9HDR_DNG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s9hdr_io.h"
#include "s9hdr_rw2.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct s9_dng_meta {
    uint32_t width;
    uint32_t height;
    s9_cfa_pattern_t cfa;
    uint16_t orientation;

    uint32_t black_level[4];     /* Default {0,0,0,0} for post-subtraction linear HDR DNG */
    uint32_t white_level;        /* Default 65535 for 16-bit linear HDR DNG */

    /* AsShotNeutral (R, G, B); default derived from WB levels or D65 neutral */
    double as_shot_neutral[3];
    /* BaselineExposure in EV (tag 0xC62A); compensates HDR highlight headroom */
    double baseline_exposure_ev;

    /* ColorMatrix1 (StdA / 2856K) and ColorMatrix2 (D65), row-major 3x3 XYZ->Camera */
    double color_matrix1[9];
    double color_matrix2[9];
    bool has_custom_matrices;

    /* Optional EXIF fields preserved from reference frame */
    double exposure_time_sec;
    double f_number;
    uint32_t iso;
    double exposure_bias_ev;
    bool has_exposure_time;
    bool has_f_number;
    bool has_iso;
    bool has_exposure_bias;

    char make[32];
    char model[32];
    char unique_camera_model[64];
    char software[64];
} s9_dng_meta_t;

typedef struct s9_dng_writer {
    s9_io_t *io;
    uint32_t width;
    uint32_t height;
    uint32_t rows_written;
    uint64_t pixel_data_offset;
    bool finalized;
} s9_dng_writer_t;

/* Populate s9_dng_meta_t with DC-S9 / IMX410 defaults and metadata from a reference RW2. */
void s9_dng_meta_init_from_rw2(s9_dng_meta_t *meta, const s9_rw2_info_t *ref_info,
                               double baseline_exposure_ev);

/* Write TIFF/DNG 1.4 header + IFD0 + ExifIFD, leaving stream positioned at pixel data. */
int s9_dng_begin(s9_dng_writer_t *writer, s9_io_t *io, const s9_dng_meta_t *meta);

/* Stream one or more consecutive 16-bit linear Bayer rows (little-endian uint16_t). */
int s9_dng_write_rows(s9_dng_writer_t *writer, const uint16_t *rows, uint32_t row_count);

/* Verify all expected rows were written. */
int s9_dng_finish(s9_dng_writer_t *writer);

#ifdef __cplusplus
}
#endif

#endif /* S9HDR_DNG_H */
