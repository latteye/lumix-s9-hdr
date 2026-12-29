#include "s9hdr/s9hdr.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Sony IMX410 / Panasonic S-series baseline XYZ->Camera matrices (StdA & D65). */
static const double g_imx410_cm1_stda[9] = {
     0.9642, -0.3401, -0.0882,
    -0.4050,  1.2130,  0.2145,
    -0.0621,  0.1512,  0.5920
};

static const double g_imx410_cm2_d65[9] = {
     0.8588, -0.2640, -0.0757,
    -0.4498,  1.2462,  0.2266,
    -0.0793,  0.1670,  0.6512
};

static void wr16le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void wr32le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void copy_str_safe(char *dst, size_t cap, const char *src) {
    if (!dst || cap == 0) return;
    if (!src) {
        dst[0] = '\0';
        return;
    }
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

void s9_dng_meta_init_from_rw2(s9_dng_meta_t *meta, const s9_rw2_info_t *ref_info,
                               double baseline_exposure_ev) {
    if (!meta) return;
    memset(meta, 0, sizeof(*meta));

    meta->white_level = 65535u;
    meta->orientation = 1u;
    meta->cfa = S9_CFA_RGGB;
    meta->baseline_exposure_ev = baseline_exposure_ev;
    memcpy(meta->color_matrix1, g_imx410_cm1_stda, sizeof(g_imx410_cm1_stda));
    memcpy(meta->color_matrix2, g_imx410_cm2_d65, sizeof(g_imx410_cm2_d65));
    meta->as_shot_neutral[0] = 0.49;
    meta->as_shot_neutral[1] = 1.00;
    meta->as_shot_neutral[2] = 0.62;
    copy_str_safe(meta->make, sizeof(meta->make), "Panasonic");
    copy_str_safe(meta->model, sizeof(meta->model), "DC-S9");
    copy_str_safe(meta->unique_camera_model, sizeof(meta->unique_camera_model), "Panasonic DC-S9");
    copy_str_safe(meta->software, sizeof(meta->software), "lumix-s9-hdr " S9HDR_VERSION_STRING);

    if (!ref_info) return;

    meta->width = ref_info->active_width;
    meta->height = ref_info->active_height;
    meta->cfa = ref_info->cfa;
    meta->orientation = (ref_info->orientation >= 1 && ref_info->orientation <= 8)
                            ? ref_info->orientation
                            : 1u;

    if (ref_info->has_wb && ref_info->wb_levels[0] > 0 && ref_info->wb_levels[1] > 0 && ref_info->wb_levels[2] > 0) {
        double g = (double)ref_info->wb_levels[1];
        meta->as_shot_neutral[0] = g / (double)ref_info->wb_levels[0];
        meta->as_shot_neutral[1] = 1.0;
        meta->as_shot_neutral[2] = g / (double)ref_info->wb_levels[2];
    }

    if (ref_info->make[0] != '\0') copy_str_safe(meta->make, sizeof(meta->make), ref_info->make);
    if (ref_info->model[0] != '\0') {
        copy_str_safe(meta->model, sizeof(meta->model), ref_info->model);
        snprintf(meta->unique_camera_model, sizeof(meta->unique_camera_model),
                 "%s %s", meta->make, meta->model);
    }

    meta->has_exposure_time = ref_info->has_exposure_time;
    meta->exposure_time_sec = ref_info->exposure_time_sec;
    meta->has_f_number = ref_info->has_f_number;
    meta->f_number = ref_info->f_number;
    meta->has_iso = ref_info->has_iso;
    meta->iso = ref_info->iso;
    meta->has_exposure_bias = ref_info->has_exposure_bias;
    meta->exposure_bias_ev = ref_info->exposure_bias_ev;
}

typedef struct dng_header_buf {
    uint8_t data[4096];
    uint32_t ifd_off;
    uint32_t entry_count;
    uint32_t ext_cursor;
    bool overflow;
} dng_header_buf_t;

static void dng_add_inline(dng_header_buf_t *b, uint16_t tag, uint16_t type, uint32_t count, uint32_t val) {
    uint32_t pos = b->ifd_off + 2u + b->entry_count * 12u;
    if (pos + 12u > sizeof(b->data)) {
        b->overflow = true;
        return;
    }
    uint8_t *e = b->data + pos;
    wr16le(e + 0, tag);
    wr16le(e + 2, type);
    wr32le(e + 4, count);
    wr32le(e + 8, val);
    b->entry_count += 1u;
}

static void dng_add_bytes(dng_header_buf_t *b, uint16_t tag, uint16_t type, uint32_t count,
                          const void *src, size_t nbytes) {
    uint32_t pos = b->ifd_off + 2u + b->entry_count * 12u;
    if (pos + 12u > sizeof(b->data)) {
        b->overflow = true;
        return;
    }
    uint8_t *e = b->data + pos;
    wr16le(e + 0, tag);
    wr16le(e + 2, type);
    wr32le(e + 4, count);
    if (nbytes <= 4u) {
        memset(e + 8, 0, 4u);
        memcpy(e + 8, src, nbytes);
    } else {
        uint32_t padded = (uint32_t)((nbytes + 3u) & ~3u);
        if (b->ext_cursor + padded > sizeof(b->data)) {
            b->overflow = true;
            return;
        }
        wr32le(e + 8, b->ext_cursor);
        memcpy(b->data + b->ext_cursor, src, nbytes);
        b->ext_cursor += padded;
    }
    b->entry_count += 1u;
}

static void enc_rat(uint32_t num, uint32_t den, uint8_t out[8]) {
    wr32le(out + 0, num);
    wr32le(out + 4, den);
}

static void enc_srat(int32_t num, int32_t den, uint8_t out[8]) {
    wr32le(out + 0, (uint32_t)num);
    wr32le(out + 4, (uint32_t)den);
}

static void cfa_to_dng_bytes(s9_cfa_pattern_t cfa, uint8_t out[4]) {
    switch (cfa) {
        case S9_CFA_RGGB: out[0] = 0; out[1] = 1; out[2] = 1; out[3] = 2; break;
        case S9_CFA_GRBG: out[0] = 1; out[1] = 0; out[2] = 2; out[3] = 1; break;
        case S9_CFA_GBRG: out[0] = 1; out[1] = 2; out[2] = 0; out[3] = 1; break;
        case S9_CFA_BGGR: out[0] = 2; out[1] = 1; out[2] = 1; out[3] = 0; break;
        default:          out[0] = 0; out[1] = 1; out[2] = 1; out[3] = 2; break;
    }
}

int s9_dng_begin(s9_dng_writer_t *writer, s9_io_t *io, const s9_dng_meta_t *meta) {
    if (!writer || !io || !meta || meta->width == 0 || meta->height == 0) {
        return S9_ERR_INVALID_ARG;
    }
    memset(writer, 0, sizeof(*writer));

    uint64_t strip_bytes64 = (uint64_t)meta->width * (uint64_t)meta->height * 2u;
    if (strip_bytes64 > 0xFFFFFFFFu) {
        return S9_ERR_RANGE;
    }

    const double *cm1 = meta->has_custom_matrices ? meta->color_matrix1 : g_imx410_cm1_stda;
    const double *cm2 = meta->has_custom_matrices ? meta->color_matrix2 : g_imx410_cm2_d65;
    const char *make = (meta->make[0] != '\0') ? meta->make : "Panasonic";
    const char *model = (meta->model[0] != '\0') ? meta->model : "DC-S9";
    const char *unique_model = (meta->unique_camera_model[0] != '\0') ? meta->unique_camera_model : "Panasonic DC-S9";
    const char *software = (meta->software[0] != '\0') ? meta->software : "lumix-s9-hdr " S9HDR_VERSION_STRING;

    bool write_exif = meta->has_exposure_time || meta->has_f_number || meta->has_iso || meta->has_exposure_bias;

    /* Reserve fixed region for IFD0 (up to 42 entries: 2 + 42*12 + 4 = 510 bytes) */
    const uint32_t ifd0_off = 8u;
    const uint32_t ext_start = 528u; /* 16-byte aligned */

    dng_header_buf_t b;
    memset(&b, 0, sizeof(b));
    b.data[0] = 'I';
    b.data[1] = 'I';
    wr16le(b.data + 2, 0x002Au); /* Standard TIFF/DNG magic */
    wr32le(b.data + 4, ifd0_off);
    b.ifd_off = ifd0_off;
    b.ext_cursor = ext_start;

    /* Placeholder index for StripOffsets and ExifIFD patched once layout is finalized */
    uint32_t strip_off_entry_idx = 0;
    uint32_t exif_off_entry_idx = 0;

    uint8_t rat72[8];
    enc_rat(72, 1, rat72);
    uint8_t dim2x2[4];
    wr16le(dim2x2 + 0, 2);
    wr16le(dim2x2 + 2, 2);
    uint8_t cfa_bytes[4];
    cfa_to_dng_bytes(meta->cfa, cfa_bytes);
    uint8_t dng_ver[4] = {1, 4, 0, 0};
    uint8_t cfa_plane_color[3] = {0, 1, 2};

    uint8_t bl_rat[32];
    for (int k = 0; k < 4; ++k) {
        enc_rat(meta->black_level[k], 1u, bl_rat + k * 8);
    }
    uint8_t def_scale[16];
    enc_rat(1, 1, def_scale + 0);
    enc_rat(1, 1, def_scale + 8);
    uint8_t crop_origin[8];
    wr32le(crop_origin + 0, 0);
    wr32le(crop_origin + 4, 0);
    uint8_t crop_size[8];
    wr32le(crop_size + 0, meta->width);
    wr32le(crop_size + 4, meta->height);

    uint8_t cm1_buf[72], cm2_buf[72];
    for (int k = 0; k < 9; ++k) {
        enc_srat((int32_t)llround(cm1[k] * 10000.0), 10000, cm1_buf + k * 8);
        enc_srat((int32_t)llround(cm2[k] * 10000.0), 10000, cm2_buf + k * 8);
    }

    uint8_t neutral_buf[24];
    for (int k = 0; k < 3; ++k) {
        double nv = meta->as_shot_neutral[k];
        if (nv <= 0.0) nv = 1.0;
        enc_rat((uint32_t)llround(nv * 100000.0), 100000u, neutral_buf + k * 8);
    }

    uint8_t base_exp_buf[8];
    enc_srat((int32_t)llround(meta->baseline_exposure_ev * 1000.0), 1000, base_exp_buf);

    uint8_t active_area[16];
    wr32le(active_area + 0, 0);
    wr32le(active_area + 4, 0);
    wr32le(active_area + 8, meta->height);
    wr32le(active_area + 12, meta->width);

    /* IFD0 tags in STRICTLY ASCENDING order (TIFF 6.0 / DNG 1.4 mandatory) */
    dng_add_inline(&b, 0x00FE, 4, 1, 0u); /* NewSubfileType = full-res image */
    dng_add_inline(&b, 0x0100, 4, 1, meta->width);
    dng_add_inline(&b, 0x0101, 4, 1, meta->height);
    dng_add_inline(&b, 0x0102, 3, 1, 16u); /* BitsPerSample = 16 */
    dng_add_inline(&b, 0x0103, 3, 1, 1u);  /* Compression = uncompressed */
    dng_add_inline(&b, 0x0106, 3, 1, 32803u); /* PhotometricInterpretation = CFA */
    dng_add_bytes(&b, 0x010F, 2, (uint32_t)strlen(make) + 1u, make, strlen(make) + 1u);
    dng_add_bytes(&b, 0x0110, 2, (uint32_t)strlen(model) + 1u, model, strlen(model) + 1u);

    strip_off_entry_idx = b.entry_count;
    dng_add_inline(&b, 0x0111, 4, 1, 0u); /* StripOffsets (patched below) */

    dng_add_inline(&b, 0x0112, 3, 1, (meta->orientation >= 1 && meta->orientation <= 8) ? meta->orientation : 1u);
    dng_add_inline(&b, 0x0115, 3, 1, 1u); /* SamplesPerPixel */
    dng_add_inline(&b, 0x0116, 4, 1, meta->height); /* RowsPerStrip */
    dng_add_inline(&b, 0x0117, 4, 1, (uint32_t)strip_bytes64); /* StripByteCounts */
    dng_add_bytes(&b, 0x011A, 5, 1, rat72, 8);
    dng_add_bytes(&b, 0x011B, 5, 1, rat72, 8);
    dng_add_inline(&b, 0x011C, 3, 1, 1u); /* PlanarConfiguration */
    dng_add_inline(&b, 0x0128, 3, 1, 2u); /* ResolutionUnit = inch */
    dng_add_bytes(&b, 0x0131, 2, (uint32_t)strlen(software) + 1u, software, strlen(software) + 1u);
    dng_add_bytes(&b, 0x828D, 3, 2, dim2x2, 4); /* CFARepeatPatternDim */
    dng_add_bytes(&b, 0x828E, 1, 4, cfa_bytes, 4); /* CFAPattern */

    if (write_exif) {
        exif_off_entry_idx = b.entry_count;
        dng_add_inline(&b, 0x8769, 4, 1, 0u); /* ExifIFD (patched below) */
    }

    dng_add_bytes(&b, 0xC612, 1, 4, dng_ver, 4); /* DNGVersion = 1.4.0.0 */
    dng_add_bytes(&b, 0xC613, 1, 4, dng_ver, 4); /* DNGBackwardVersion = 1.4.0.0 */
    dng_add_bytes(&b, 0xC614, 2, (uint32_t)strlen(unique_model) + 1u, unique_model, strlen(unique_model) + 1u);
    dng_add_bytes(&b, 0xC616, 1, 3, cfa_plane_color, 3); /* CFAPlaneColor */
    dng_add_inline(&b, 0xC617, 3, 1, 1u); /* CFALayout = rectangular */
    dng_add_bytes(&b, 0xC619, 3, 2, dim2x2, 4); /* BlackLevelRepeatDim */
    dng_add_bytes(&b, 0xC61A, 5, 4, bl_rat, 32); /* BlackLevel */
    dng_add_inline(&b, 0xC61D, 4, 1, (meta->white_level > 0) ? meta->white_level : 65535u); /* WhiteLevel */
    dng_add_bytes(&b, 0xC61E, 5, 2, def_scale, 16); /* DefaultScale */
    dng_add_bytes(&b, 0xC61F, 4, 2, crop_origin, 8); /* DefaultCropOrigin */
    dng_add_bytes(&b, 0xC620, 4, 2, crop_size, 8); /* DefaultCropSize */
    dng_add_bytes(&b, 0xC621, 10, 9, cm1_buf, 72); /* ColorMatrix1 */
    dng_add_bytes(&b, 0xC622, 10, 9, cm2_buf, 72); /* ColorMatrix2 */
    dng_add_bytes(&b, 0xC628, 5, 3, neutral_buf, 24); /* AsShotNeutral */
    dng_add_bytes(&b, 0xC62A, 10, 1, base_exp_buf, 8); /* BaselineExposure */
    dng_add_inline(&b, 0xC65A, 3, 1, 17u); /* CalibrationIlluminant1 = Standard Light A */
    dng_add_inline(&b, 0xC65B, 3, 1, 21u); /* CalibrationIlluminant2 = D65 */
    dng_add_bytes(&b, 0xC68D, 4, 4, active_area, 16); /* ActiveArea */

    if (b.overflow || (ifd0_off + 2u + b.entry_count * 12u + 4u) > ext_start) {
        return S9_ERR_FORMAT;
    }

    wr16le(b.data + ifd0_off, (uint16_t)b.entry_count);
    wr32le(b.data + ifd0_off + 2u + b.entry_count * 12u, 0u);

    /* Optional ExifIFD immediately after IFD0 external values */
    if (write_exif) {
        uint32_t exif_ifd_off = (b.ext_cursor + 3u) & ~3u;
        wr32le(b.data + ifd0_off + 2u + exif_off_entry_idx * 12u + 8u, exif_ifd_off);

        uint32_t exif_n = (meta->has_exposure_time ? 1u : 0u)
                        + (meta->has_f_number ? 1u : 0u)
                        + (meta->has_iso ? 1u : 0u)
                        + (meta->has_exposure_bias ? 1u : 0u);
        b.ifd_off = exif_ifd_off;
        b.entry_count = 0;
        b.ext_cursor = exif_ifd_off + 2u + exif_n * 12u + 4u;

        if (meta->has_exposure_time) {
            uint8_t rb[8];
            uint32_t den = (meta->exposure_time_sec >= 1.0) ? 10000u : 1000000u;
            uint32_t num = (uint32_t)llround(meta->exposure_time_sec * (double)den);
            if (num == 0) num = 1;
            enc_rat(num, den, rb);
            dng_add_bytes(&b, 0x829A, 5, 1, rb, 8);
        }
        if (meta->has_f_number) {
            uint8_t rb[8];
            enc_rat((uint32_t)llround(meta->f_number * 100.0), 100u, rb);
            dng_add_bytes(&b, 0x829D, 5, 1, rb, 8);
        }
        if (meta->has_iso) {
            dng_add_inline(&b, 0x8827, 3, 1, meta->iso);
        }
        if (meta->has_exposure_bias) {
            uint8_t rb[8];
            enc_srat((int32_t)llround(meta->exposure_bias_ev * 1000.0), 1000, rb);
            dng_add_bytes(&b, 0x9204, 10, 1, rb, 8);
        }
        if (b.overflow) return S9_ERR_FORMAT;
        wr16le(b.data + exif_ifd_off, (uint16_t)b.entry_count);
        wr32le(b.data + exif_ifd_off + 2u + b.entry_count * 12u, 0u);
    }

    uint32_t pixel_off = (b.ext_cursor + 15u) & ~15u;
    if (pixel_off > sizeof(b.data)) return S9_ERR_FORMAT;
    wr32le(b.data + ifd0_off + 2u + strip_off_entry_idx * 12u + 8u, pixel_off);

    if (io->seek(io->ctx, 0, S9_SEEK_SET) != 0) return S9_ERR_IO;
    if (!s9_io_write_exact(io, b.data, pixel_off)) return S9_ERR_IO;

    writer->io = io;
    writer->width = meta->width;
    writer->height = meta->height;
    writer->rows_written = 0;
    writer->pixel_data_offset = pixel_off;
    writer->finalized = false;
    return S9_OK;
}

int s9_dng_write_rows(s9_dng_writer_t *writer, const uint16_t *rows, uint32_t row_count) {
    if (!writer || !writer->io || !rows) return S9_ERR_INVALID_ARG;
    if (writer->rows_written + row_count > writer->height) return S9_ERR_RANGE;
    if (row_count == 0) return S9_OK;

    /* On little-endian targets (x86_64 and AArch64), uint16_t memory layout is natively LE. */
    size_t nbytes = (size_t)writer->width * (size_t)row_count * sizeof(uint16_t);
    if (!s9_io_write_exact(writer->io, rows, nbytes)) {
        return S9_ERR_IO;
    }
    writer->rows_written += row_count;
    return S9_OK;
}

int s9_dng_finish(s9_dng_writer_t *writer) {
    if (!writer) return S9_ERR_INVALID_ARG;
    if (writer->rows_written != writer->height) return S9_ERR_FORMAT;
    writer->finalized = true;
    return S9_OK;
}
