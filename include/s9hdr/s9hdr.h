#ifndef S9HDR_H
#define S9HDR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S9HDR_VERSION_MAJOR 0
#define S9HDR_VERSION_MINOR 3
#define S9HDR_VERSION_PATCH 0
#define S9HDR_VERSION_STRING "0.3.0"

/* Sony IMX410 / Panasonic DC-S9 calibrated defaults */
#define S9_IMX410_DEFAULT_WIDTH        6016u
#define S9_IMX410_DEFAULT_HEIGHT       4016u
#define S9_IMX410_BLACK_LEVEL_14BIT    512u
#define S9_IMX410_WHITE_LEVEL_14BIT    16319u
#define S9_IMX410_BLACK_LEVEL_12BIT    128u
#define S9_IMX410_WHITE_LEVEL_12BIT    4095u

typedef enum s9_status {
    S9_OK = 0,
    S9_ERR_INVALID_ARG = -1,
    S9_ERR_IO = -2,
    S9_ERR_OOM = -3,
    S9_ERR_FORMAT = -4,
    S9_ERR_UNSUPPORTED_FORMAT = -5,
    S9_ERR_MISMATCH = -6,
    S9_ERR_RANGE = -7
} s9_status_t;

const char *s9_status_str(s9_status_t status);

#ifdef __cplusplus
}
#endif

#include "s9hdr_io.h"
#include "s9hdr_rw2.h"
#include "s9hdr_align.h"
#include "s9hdr_dng.h"
#include "s9hdr_fuse.h"
#include "s9hdr_jpeg.h"
#include "s9hdr_lut.h"

#endif /* S9HDR_H */
