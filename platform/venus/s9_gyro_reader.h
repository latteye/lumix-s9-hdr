#ifndef S9_GYRO_READER_H
#define S9_GYRO_READER_H

#include "s9hdr/s9hdr_align.h"
#include "s9hdr/s9hdr_io.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct s9_gyro_camera_params {
    double focal_length_mm; /* Lens focal length in mm (e.g., 28.0, 50.0, 85.0) */
    double pixel_pitch_um;  /* Sensor pixel pitch in um (0 -> IMX410 default 5.9333 um) */
    double gyro_scale;      /* Unit scale to deg/s (0 -> 1.0 deg/s) */
    int    invert_x;        /* 1 to invert yaw -> dx sign for camera mount axis */
    int    invert_y;        /* 1 to invert pitch -> dy sign for camera mount axis */
} s9_gyro_camera_params_t;

/*
 * Parse a latent-venus S9GYRO / gyro_ibis_logger .GCSV stream in O(1) RAM and
 * integrate angular rate (gx, gy in deg/s) from ref_time_ms to each frame's
 * timestamp, outputting Bayer-even snapped pixel shifts in out_offsets[].
 *
 * Accepted CSV data row format:
 *   timestamp_ms,gx_dps,gy_dps[,gz_dps]
 * Lines beginning with '#', 't', 'T', or blank lines are skipped.
 */
int s9_gyro_estimate_shifts_gcsv(s9_io_t *gcsv_io,
                                 const double *frame_times_ms,
                                 size_t frame_count,
                                 size_t ref_index,
                                 const s9_gyro_camera_params_t *cam,
                                 s9_align_offset_t *out_offsets);

#ifdef __cplusplus
}
#endif

#endif /* S9_GYRO_READER_H */
