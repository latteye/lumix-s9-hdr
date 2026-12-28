#include "s9_gyro_reader.h"
#include "s9_venus_fw0210.h"
#include "s9hdr/s9hdr.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define S9_GYRO_PI 3.14159265358979323846

static bool parse_gcsv_line(const char *line, double *out_t, double *out_gx, double *out_gy) {
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0' || *line == '#' || *line == '\r' || *line == '\n') return false;
    if (!((*line >= '0' && *line <= '9') || *line == '-' || *line == '+' || *line == '.')) {
        return false;
    }

    char *end = NULL;
    double t = strtod(line, &end);
    if (end == line || *end != ',') return false;
    const char *p = end + 1;
    double gx = strtod(p, &end);
    if (end == p || *end != ',') return false;
    p = end + 1;
    double gy = strtod(p, &end);
    if (end == p) return false;

    *out_t = t;
    *out_gx = gx;
    *out_gy = gy;
    return true;
}

static void accumulate_interval(double t0, double t1, double v0, double v1,
                                double a, double b, double *accum) {
    double lo = (a < b) ? a : b;
    double hi = (a < b) ? b : a;
    double sign = (a <= b) ? 1.0 : -1.0;

    double seg_lo = (t0 > lo) ? t0 : lo;
    double seg_hi = (t1 < hi) ? t1 : hi;
    if (seg_hi <= seg_lo || t1 <= t0) return;

    double f0 = (seg_lo - t0) / (t1 - t0);
    double f1 = (seg_hi - t0) / (t1 - t0);
    double val0 = v0 + (v1 - v0) * f0;
    double val1 = v0 + (v1 - v0) * f1;
    double dt_sec = (seg_hi - seg_lo) * 0.001;
    *accum += sign * 0.5 * (val0 + val1) * dt_sec;
}

int s9_gyro_estimate_shifts_gcsv(s9_io_t *gcsv_io,
                                 const double *frame_times_ms,
                                 size_t frame_count,
                                 size_t ref_index,
                                 const s9_gyro_camera_params_t *cam,
                                 s9_align_offset_t *out_offsets) {
    if (!gcsv_io || !frame_times_ms || !cam || !out_offsets ||
        frame_count == 0 || frame_count > S9_MAX_BRACKET_FRAMES ||
        ref_index >= frame_count || cam->focal_length_mm <= 0.0) {
        return S9_ERR_INVALID_ARG;
    }

    if (gcsv_io->seek(gcsv_io->ctx, 0, S9_SEEK_SET) != 0) {
        return S9_ERR_IO;
    }

    double pitch_um = (cam->pixel_pitch_um > 0.0) ? cam->pixel_pitch_um : S9_IMX410_PIXEL_PITCH_UM;
    double scale = (cam->gyro_scale > 0.0) ? cam->gyro_scale : 1.0;
    double focal_px = (cam->focal_length_mm * 1000.0) / pitch_um;
    double sx_sign = cam->invert_x ? -1.0 : 1.0;
    double sy_sign = cam->invert_y ? -1.0 : 1.0;

    double deg_x[S9_MAX_BRACKET_FRAMES];
    double deg_y[S9_MAX_BRACKET_FRAMES];
    memset(deg_x, 0, sizeof(deg_x));
    memset(deg_y, 0, sizeof(deg_y));

    double t_ref = frame_times_ms[ref_index];
    bool have_prev = false;
    double prev_t = 0.0, prev_gx = 0.0, prev_gy = 0.0;
    double min_t = 1e30, max_t = -1e30;
    size_t sample_count = 0;

    /* Streaming 512-byte chunk line reader (zero heap allocation) */
    char chunk[512];
    char line[160];
    size_t line_len = 0;

    for (;;) {
        size_t got = gcsv_io->read(gcsv_io->ctx, chunk, sizeof(chunk));
        for (size_t i = 0; i < got; ++i) {
            char ch = chunk[i];
            if (ch == '\n' || ch == '\r') {
                if (line_len > 0) {
                    line[line_len] = '\0';
                    double t, gx, gy;
                    if (parse_gcsv_line(line, &t, &gx, &gy)) {
                        gx *= scale;
                        gy *= scale;
                        if (t < min_t) min_t = t;
                        if (t > max_t) max_t = t;
                        sample_count++;
                        if (have_prev && t > prev_t) {
                            for (size_t f = 0; f < frame_count; ++f) {
                                if (f == ref_index) continue;
                                accumulate_interval(prev_t, t, prev_gx, gx, t_ref, frame_times_ms[f], &deg_x[f]);
                                accumulate_interval(prev_t, t, prev_gy, gy, t_ref, frame_times_ms[f], &deg_y[f]);
                            }
                        }
                        prev_t = t;
                        prev_gx = gx;
                        prev_gy = gy;
                        have_prev = true;
                    }
                    line_len = 0;
                }
            } else if (line_len + 1u < sizeof(line)) {
                line[line_len++] = ch;
            }
        }
        if (got == 0) {
            if (line_len > 0) {
                line[line_len] = '\0';
                double t, gx, gy;
                if (parse_gcsv_line(line, &t, &gx, &gy)) {
                    gx *= scale;
                    gy *= scale;
                    if (t < min_t) min_t = t;
                    if (t > max_t) max_t = t;
                    sample_count++;
                    if (have_prev && t > prev_t) {
                        for (size_t f = 0; f < frame_count; ++f) {
                            if (f == ref_index) continue;
                            accumulate_interval(prev_t, t, prev_gx, gx, t_ref, frame_times_ms[f], &deg_x[f]);
                            accumulate_interval(prev_t, t, prev_gy, gy, t_ref, frame_times_ms[f], &deg_y[f]);
                        }
                    }
                }
            }
            break;
        }
    }

    if (sample_count < 2u) {
        return S9_ERR_FORMAT;
    }

    for (size_t f = 0; f < frame_count; ++f) {
        if (f == ref_index) {
            out_offsets[f].dx = 0;
            out_offsets[f].dy = 0;
            out_offsets[f].confidence = 1.0f;
            continue;
        }
        double rad_x = deg_x[f] * (S9_GYRO_PI / 180.0);
        double rad_y = deg_y[f] * (S9_GYRO_PI / 180.0);
        double px_x = sx_sign * focal_px * tan(rad_x);
        double px_y = sy_sign * focal_px * tan(rad_y);

        int32_t rx = (px_x >= 0.0) ? (int32_t)(px_x + 0.5) : (int32_t)(px_x - 0.5);
        int32_t ry = (px_y >= 0.0) ? (int32_t)(px_y + 0.5) : (int32_t)(px_y - 0.5);

        out_offsets[f].dx = s9_align_snap_even(rx);
        out_offsets[f].dy = s9_align_snap_even(ry);

        bool covered = (t_ref >= min_t && t_ref <= max_t &&
                        frame_times_ms[f] >= min_t && frame_times_ms[f] <= max_t);
        out_offsets[f].confidence = covered ? 0.95f : 0.30f;
    }

    return S9_OK;
}
