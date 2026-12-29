#include "s9hdr/s9hdr.h"
#include "rw2_v8_internal.h"

#include <math.h>
#include <string.h>

/* ---------------- Little-Endian Unaligned Helpers ---------------- */

static uint16_t rd16le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd32le(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static int32_t rds32le(const uint8_t *p) {
    return (int32_t)rd32le(p);
}

static void wr16le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

#ifndef S9_FREESTANDING
static void wr32le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}
#endif

static size_t tiff_type_size(uint16_t type) {
    switch (type) {
        case 1:  /* BYTE */
        case 2:  /* ASCII */
        case 6:  /* SBYTE */
        case 7:  /* UNDEFINED */
            return 1;
        case 3:  /* SHORT */
        case 8:  /* SSHORT */
            return 2;
        case 4:  /* LONG */
        case 9:  /* SLONG */
        case 11: /* FLOAT */
            return 4;
        case 5:  /* RATIONAL */
        case 10: /* SRATIONAL */
        case 12: /* DOUBLE */
            return 8;
        default:
            return 0;
    }
}

/* Read scalar integer value from a 12-byte TIFF IFD entry (inline or external). */
static bool read_ifd_u32(s9_io_t *io, int64_t file_size, uint16_t type, uint32_t count,
                         const uint8_t val_field[4], uint32_t index, uint32_t *out) {
    size_t esz = tiff_type_size(type);
    if (esz == 0 || index >= count) return false;
    uint64_t total_bytes = (uint64_t)esz * (uint64_t)count;
    uint8_t tmp[8] = {0};

    if (total_bytes <= 4) {
        memcpy(tmp, val_field + index * esz, esz);
    } else {
        uint32_t off = rd32le(val_field);
        uint64_t pos = (uint64_t)off + (uint64_t)index * esz;
        if (pos + esz > (uint64_t)file_size) return false;
        if (io->seek(io->ctx, (int64_t)pos, S9_SEEK_SET) != 0) return false;
        if (!s9_io_read_exact(io, tmp, esz)) return false;
    }

    switch (type) {
        case 1:
        case 7:
            *out = tmp[0];
            return true;
        case 3:
            *out = rd16le(tmp);
            return true;
        case 4:
            *out = rd32le(tmp);
            return true;
        case 5: {
            uint32_t num = rd32le(tmp);
            uint32_t den = rd32le(tmp + 4);
            if (den == 0) return false;
            *out = num / den;
            return true;
        }
        default:
            return false;
    }
}

static bool read_ifd_rational(s9_io_t *io, int64_t file_size, uint16_t type, uint32_t count,
                              const uint8_t val_field[4], double *out) {
    if (count < 1 || (type != 5 && type != 10)) return false;
    uint32_t off = rd32le(val_field);
    if ((uint64_t)off + 8 > (uint64_t)file_size) return false;
    uint8_t buf[8];
    if (io->seek(io->ctx, (int64_t)off, S9_SEEK_SET) != 0) return false;
    if (!s9_io_read_exact(io, buf, 8)) return false;
    if (type == 5) {
        uint32_t num = rd32le(buf);
        uint32_t den = rd32le(buf + 4);
        if (den == 0) return false;
        *out = (double)num / (double)den;
        return true;
    } else {
        int32_t num = rds32le(buf);
        int32_t den = rds32le(buf + 4);
        if (den == 0) return false;
        *out = (double)num / (double)den;
        return true;
    }
}

static void read_ifd_ascii(s9_io_t *io, int64_t file_size, uint32_t count,
                           const uint8_t val_field[4], char *dst, size_t dst_cap) {
    if (dst_cap == 0) return;
    dst[0] = '\0';
    if (count == 0) return;
    size_t n = (count < dst_cap - 1) ? (size_t)count : (dst_cap - 1);
    if (count <= 4) {
        memcpy(dst, val_field, n);
        dst[n] = '\0';
    } else {
        uint32_t off = rd32le(val_field);
        if ((uint64_t)off + n > (uint64_t)file_size) return;
        if (io->seek(io->ctx, (int64_t)off, S9_SEEK_SET) != 0) return;
        if (s9_io_read_exact(io, dst, n)) {
            dst[n] = '\0';
        }
    }
}

/* Adjust Bayer CFA pattern when active crop has odd left/top border. */
static s9_cfa_pattern_t shift_cfa_pattern(s9_cfa_pattern_t cfa, uint32_t crop_left, uint32_t crop_top) {
    /* Map each pattern to 2x2 color codes (0=R, 1=G, 2=B). */
    static const uint8_t map[5][4] = {
        {0, 1, 1, 2}, /* unused */
        {0, 1, 1, 2}, /* RGGB */
        {1, 0, 2, 1}, /* GRBG */
        {1, 2, 0, 1}, /* GBRG */
        {2, 1, 1, 0}  /* BGGR */
    };
    int idx = (cfa >= S9_CFA_RGGB && cfa <= S9_CFA_BGGR) ? (int)cfa : (int)S9_CFA_RGGB;
    uint32_t ox = crop_left & 1u;
    uint32_t oy = crop_top & 1u;
    if (ox == 0 && oy == 0) return (s9_cfa_pattern_t)idx;

    uint8_t shifted[4];
    for (uint32_t y = 0; y < 2; ++y) {
        for (uint32_t x = 0; x < 2; ++x) {
            uint32_t sx = (x + ox) & 1u;
            uint32_t sy = (y + oy) & 1u;
            shifted[y * 2 + x] = map[idx][sy * 2 + sx];
        }
    }
    for (int k = 1; k <= 4; ++k) {
        if (memcmp(shifted, map[k], 4) == 0) {
            return (s9_cfa_pattern_t)k;
        }
    }
    return S9_CFA_RGGB;
}

uint32_t s9_rw2_row_stride_bytes(uint32_t raw_width, s9_raw_packing_t packing) {
    switch (packing) {
        case S9_RAW_PACK_12LE:
        case S9_RAW_PACK_12BE:
            return (uint32_t)(((uint64_t)raw_width * 12u + 7u) / 8u);
        case S9_RAW_PACK_14LE:
        case S9_RAW_PACK_14BE:
            return (uint32_t)(((uint64_t)raw_width * 14u + 7u) / 8u);
        case S9_RAW_PACK_16LE:
            return raw_width * 2u;
        default:
            return 0;
    }
}

const char *s9_raw_packing_str(s9_raw_packing_t packing) {
    switch (packing) {
        case S9_RAW_PACK_12LE:    return "12-bit LSB packed (2px/3B)";
        case S9_RAW_PACK_12BE:    return "12-bit MSB packed (2px/3B)";
        case S9_RAW_PACK_14LE:    return "14-bit LSB packed (4px/7B)";
        case S9_RAW_PACK_14BE:    return "14-bit MSB packed (4px/7B)";
        case S9_RAW_PACK_16LE:    return "16-bit LE uncompressed";
        case S9_RAW_PACK_PANA_V6: return "Panasonic V6 block-packed (Phase 2 hook)";
        case S9_RAW_PACK_PANA_V8: return "Panasonic V8 lossless stripes";
        default:                  return "unknown";
    }
}

const char *s9_cfa_pattern_str(s9_cfa_pattern_t cfa) {
    switch (cfa) {
        case S9_CFA_RGGB: return "RGGB";
        case S9_CFA_GRBG: return "GRBG";
        case S9_CFA_GBRG: return "GBRG";
        case S9_CFA_BGGR: return "BGGR";
        default:          return "RGGB";
    }
}

static bool parse_exif_datetime_ms(const char *dt_str, const char *subsec_str, int64_t *out_ms) {
    /* Expect "YYYY:MM:DD HH:MM:SS" (19 chars) */
    if (!dt_str || !out_ms) return false;
    for (int i = 0; i < 19; ++i) {
        char c = dt_str[i];
        if (i == 4 || i == 7 || i == 13 || i == 16) {
            if (c != ':' && c != '-') return false;
        } else if (i == 10) {
            if (c != ' ' && c != 'T') return false;
        } else if (c < '0' || c > '9') {
            return false;
        }
    }
    int yr = (dt_str[0] - '0') * 1000 + (dt_str[1] - '0') * 100 + (dt_str[2] - '0') * 10 + (dt_str[3] - '0');
    int mo = (dt_str[5] - '0') * 10 + (dt_str[6] - '0');
    int dy = (dt_str[8] - '0') * 10 + (dt_str[9] - '0');
    int hh = (dt_str[11] - '0') * 10 + (dt_str[12] - '0');
    int mm = (dt_str[14] - '0') * 10 + (dt_str[15] - '0');
    int ss = (dt_str[17] - '0') * 10 + (dt_str[18] - '0');
    if (yr < 1970 || mo < 1 || mo > 12 || dy < 1 || dy > 31 || hh > 23 || mm > 59 || ss > 60) {
        return false;
    }
    /* Howard Hinnant civil-to-days (exact across month/year/leap boundaries) */
    int y = yr - (mo <= 2 ? 1 : 0);
    int era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153u * (unsigned)(mo + (mo > 2 ? -3 : 9)) + 2u) / 5u + (unsigned)dy - 1u;
    unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    int64_t days = (int64_t)era * 146097LL + (int64_t)doe - 719468LL;

    int sub_ms = 0;
    if (subsec_str) {
        int mul = 100;
        for (int i = 0; subsec_str[i] >= '0' && subsec_str[i] <= '9' && mul >= 1; ++i) {
            sub_ms += (subsec_str[i] - '0') * mul;
            mul /= 10;
        }
    }
    *out_ms = ((days * 86400LL + (int64_t)hh * 3600LL + (int64_t)mm * 60LL + (int64_t)ss) * 1000LL) + sub_ms;
    return true;
}

static void parse_exif_ifd(s9_io_t *io, int64_t file_size, uint32_t exif_offset, s9_rw2_info_t *info) {
    if (exif_offset == 0 || (uint64_t)exif_offset + 2 > (uint64_t)file_size) return;
    if (io->seek(io->ctx, (int64_t)exif_offset, S9_SEEK_SET) != 0) return;

    uint8_t cnt_buf[2];
    if (!s9_io_read_exact(io, cnt_buf, 2)) return;
    uint16_t count = rd16le(cnt_buf);
    if (count > 512) count = 512;

    char dt_orig[24] = {0};
    char subsec[8] = {0};
    uint32_t mn_off = 0, mn_cnt = 0;

    for (uint16_t i = 0; i < count; ++i) {
        int64_t entry_pos = (int64_t)exif_offset + 2 + (int64_t)i * 12;
        if (entry_pos + 12 > file_size) break;
        if (io->seek(io->ctx, entry_pos, S9_SEEK_SET) != 0) break;

        uint8_t ent[12];
        if (!s9_io_read_exact(io, ent, 12)) break;
        uint16_t tag = rd16le(ent);
        uint16_t type = rd16le(ent + 2);
        uint32_t cnt = rd32le(ent + 4);

        switch (tag) {
            case 0x829A: { /* ExposureTime */
                double v = 0.0;
                if (read_ifd_rational(io, file_size, type, cnt, ent + 8, &v) && v > 0.0) {
                    info->exposure_time_sec = v;
                    info->has_exposure_time = true;
                }
                break;
            }
            case 0x829D: { /* FNumber */
                double v = 0.0;
                if (read_ifd_rational(io, file_size, type, cnt, ent + 8, &v) && v > 0.0) {
                    info->f_number = v;
                    info->has_f_number = true;
                }
                break;
            }
            case 0x8827: { /* ISOSpeedRatings / PhotographicSensitivity */
                uint32_t v = 0;
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v) && v > 0) {
                    info->iso = v;
                    info->has_iso = true;
                }
                break;
            }
            case 0x9003: /* DateTimeOriginal */
                read_ifd_ascii(io, file_size, cnt, ent + 8, dt_orig, sizeof(dt_orig));
                break;
            case 0x9204: { /* ExposureBiasValue */
                double v = 0.0;
                if (read_ifd_rational(io, file_size, type, cnt, ent + 8, &v)) {
                    info->exposure_bias_ev = v;
                    info->has_exposure_bias = true;
                }
                break;
            }
            case 0x927C: /* MakerNote */
                if (cnt >= 26) {
                    mn_off = rd32le(ent + 8);
                    mn_cnt = cnt;
                }
                break;
            case 0x9291: /* SubSecTimeOriginal */
                read_ifd_ascii(io, file_size, cnt, ent + 8, subsec, sizeof(subsec));
                break;
            case 0xA402: { /* ExposureMode (0=Auto, 1=Manual, 2=Auto bracket) */
                uint32_t v = 0;
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v) && v <= 16u) {
                    info->exposure_mode = (uint16_t)v;
                    info->has_exposure_mode = true;
                }
                break;
            }
            default:
                break;
        }
    }

    if (dt_orig[0] != '\0') {
        int64_t t_ms = 0;
        if (parse_exif_datetime_ms(dt_orig, subsec, &t_ms)) {
            info->capture_time_ms = t_ms;
            info->has_capture_time = true;
        }
    }

    if (mn_off > 0 && (uint64_t)mn_off + 14 <= (uint64_t)file_size &&
        io->seek(io->ctx, (int64_t)mn_off, S9_SEEK_SET) == 0) {
        uint8_t mh[14];
        if (s9_io_read_exact(io, mh, 14) && memcmp(mh, "Panasonic\0\0\0", 12) == 0) {
            uint16_t mc = rd16le(mh + 12);
            if (mc > 256) mc = 256;
            for (uint16_t k = 0; k < mc; ++k) {
                uint64_t me_pos = (uint64_t)mn_off + 14u + (uint64_t)k * 12u;
                if (me_pos + 12u > (uint64_t)file_size || me_pos + 12u > (uint64_t)mn_off + mn_cnt) break;
                uint8_t me[12];
                if (io->seek(io->ctx, (int64_t)me_pos, S9_SEEK_SET) != 0 || !s9_io_read_exact(io, me, 12)) break;
                uint16_t mtag = rd16le(me);
                uint16_t mtyp = rd16le(me + 2);
                if (mtag == 0x0045 && mtyp == 3) {
                    info->mn_bracket_mode = rd16le(me + 8);
                    info->has_mn_bracket = true;
                } else if (mtag == 0x002B) {
                    info->mn_sequence_num = (mtyp == 3) ? (uint32_t)rd16le(me + 8) : rd32le(me + 8);
                }
            }
        }
    }
}

static void parse_pana_sub_ifd(s9_io_t *io, int64_t file_size, uint32_t sub_offset, s9_rw2_info_t *info) {
    if (sub_offset == 0 || (uint64_t)sub_offset + 2 > (uint64_t)file_size) return;
    if (io->seek(io->ctx, (int64_t)sub_offset, S9_SEEK_SET) != 0) return;

    uint8_t cnt_buf[2];
    if (!s9_io_read_exact(io, cnt_buf, 2)) return;
    uint16_t count = rd16le(cnt_buf);
    if (count > 256) count = 256;

    for (uint16_t i = 0; i < count; ++i) {
        int64_t entry_pos = (int64_t)sub_offset + 2 + (int64_t)i * 12;
        if (entry_pos + 12 > file_size) break;
        if (io->seek(io->ctx, entry_pos, S9_SEEK_SET) != 0) break;

        uint8_t ent[12];
        if (!s9_io_read_exact(io, ent, 12)) break;
        uint16_t tag = rd16le(ent);
        uint16_t type = rd16le(ent + 2);
        uint32_t cnt = rd32le(ent + 4);
        /* Panasonic DC-S9 stores exact total RW2 file size in subtag 0x0122 (LONG, count=1). */
        if (tag == 0x0122u && type == 4u && cnt == 1u) {
            info->v8.file_size_tag_off = (uint32_t)(entry_pos + 8);
        }
    }
}

int s9_rw2_inspect(s9_io_t *io, s9_rw2_info_t *out_info) {
    if (!io || !out_info) return S9_ERR_INVALID_ARG;
    memset(out_info, 0, sizeof(*out_info));

    int64_t file_size = s9_io_size(io);
    bool has_file_size = (file_size >= 0);
    if (has_file_size && file_size < 16) return S9_ERR_FORMAT;
    if (!has_file_size) file_size = INT64_MAX;

    if (io->seek(io->ctx, 0, S9_SEEK_SET) != 0) return S9_ERR_IO;
    uint8_t hdr[8];
    if (!s9_io_read_exact(io, hdr, 8)) return S9_ERR_IO;

    /* Little-endian TIFF/RW2 header: "II" + 0x0055 (RW2) or 0x002A (standard TIFF) */
    if (hdr[0] != 'I' || hdr[1] != 'I') return S9_ERR_FORMAT;
    uint16_t magic = rd16le(hdr + 2);
    if (magic != 0x0055u && magic != 0x002Au) return S9_ERR_FORMAT;
    uint32_t ifd0_off = rd32le(hdr + 4);
    if ((uint64_t)ifd0_off + 2 > (uint64_t)file_size) return S9_ERR_FORMAT;

    out_info->magic = magic;
    out_info->cfa = S9_CFA_RGGB;
    out_info->orientation = 1;

    if (io->seek(io->ctx, (int64_t)ifd0_off, S9_SEEK_SET) != 0) return S9_ERR_IO;
    uint8_t cnt_buf[2];
    if (!s9_io_read_exact(io, cnt_buf, 2)) return S9_ERR_IO;
    uint16_t entry_count = rd16le(cnt_buf);
    if (entry_count == 0 || entry_count > 1024) return S9_ERR_FORMAT;

    uint32_t exif_ifd_off = 0;
    uint32_t pana_sub_ifd_off = 0;
    uint64_t strip_offset = 0;
    uint64_t strip_bytes = 0;
    uint64_t pana_raw_offset = 0;
    uint32_t red_bal = 0, blue_bal = 0;
    uint32_t black_rgb[3] = {0, 0, 0};
    bool has_pana_black[3] = {false, false, false};
    uint32_t lin_limit[3] = {0, 0, 0};

    for (uint16_t i = 0; i < entry_count; ++i) {
        int64_t entry_pos = (int64_t)ifd0_off + 2 + (int64_t)i * 12;
        if (entry_pos + 12 > file_size) break;
        if (io->seek(io->ctx, entry_pos, S9_SEEK_SET) != 0) return S9_ERR_IO;

        uint8_t ent[12];
        if (!s9_io_read_exact(io, ent, 12)) return S9_ERR_IO;
        uint16_t tag = rd16le(ent);
        uint16_t type = rd16le(ent + 2);
        uint32_t cnt = rd32le(ent + 4);
        uint32_t v = 0;

        switch (tag) {
            case 0x0001: /* PanasonicRawVersion */
                read_ifd_ascii(io, file_size, cnt, ent + 8, out_info->pana_raw_version, sizeof(out_info->pana_raw_version));
                break;
            case 0x0002: /* SensorWidth */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->raw_width = v;
                break;
            case 0x0003: /* SensorHeight */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->raw_height = v;
                break;
            case 0x0004: /* SensorTopBorder */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->crop_top = v;
                break;
            case 0x0005: /* SensorLeftBorder */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->crop_left = v;
                break;
            case 0x0006: /* SensorBottomBorder */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->crop_bottom = v;
                break;
            case 0x0007: /* SensorRightBorder */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->crop_right = v;
                break;
            case 0x0009: /* CFAPattern */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v) && v >= 1 && v <= 4) {
                    out_info->cfa = (s9_cfa_pattern_t)v;
                }
                break;
            case 0x000A: /* BitsPerSample (Panasonic IFD0 tag 10) */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    out_info->bits_per_sample = (uint16_t)v;
                }
                break;
            case 0x000B: /* Panasonic Compression */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    out_info->compression = (uint16_t)v;
                }
                break;
            case 0x000E: /* LinearityLimitRed */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) lin_limit[0] = v;
                break;
            case 0x000F: /* LinearityLimitGreen */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) lin_limit[1] = v;
                break;
            case 0x0010: /* LinearityLimitBlue */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) lin_limit[2] = v;
                break;
            case 0x0011: /* RedBalance */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) red_bal = v;
                break;
            case 0x0012: /* BlueBalance */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) blue_bal = v;
                break;
            case 0x0017: /* ISO (Panasonic IFD0) */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v) && v > 0 && !out_info->has_iso) {
                    out_info->iso = v;
                    out_info->has_iso = true;
                }
                break;
            case 0x001C: /* BlackLevelRed */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    black_rgb[0] = v;
                    has_pana_black[0] = true;
                }
                break;
            case 0x001D: /* BlackLevelGreen */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    black_rgb[1] = v;
                    has_pana_black[1] = true;
                }
                break;
            case 0x001E: /* BlackLevelBlue */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    black_rgb[2] = v;
                    has_pana_black[2] = true;
                }
                break;
            case 0x0024: /* WBRedLevel */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    out_info->wb_levels[0] = v;
                    out_info->has_wb = true;
                }
                break;
            case 0x0025: /* WBGreenLevel */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    out_info->wb_levels[1] = v;
                    out_info->has_wb = true;
                }
                break;
            case 0x0026: /* WBBlueLevel */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    out_info->wb_levels[2] = v;
                    out_info->has_wb = true;
                }
                break;
            case 0x002D: /* RawFormat */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    out_info->panasonic_raw_format = (uint16_t)v;
                }
                break;
            case 0x003C: /* V8 InitPredRed */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->v8.init_pred[0] = (uint16_t)v;
                break;
            case 0x003D: /* V8 InitPredGreen1 */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->v8.init_pred[1] = (uint16_t)v;
                break;
            case 0x003E: /* V8 InitPredGreen2 */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->v8.init_pred[2] = (uint16_t)v;
                break;
            case 0x003F: /* V8 InitPredBlue */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->v8.init_pred[3] = (uint16_t)v;
                break;
            case 0x0040: /* V8 Huffman/prefix table blob */
                out_info->v8.huf_off = rd32le(ent + 8);
                out_info->v8.huf_bytes = cnt * (uint32_t)tiff_type_size(type);
                break;
            case 0x0042: /* V8 NumberOfStripsH */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->v8.strips_h = (uint16_t)v;
                break;
            case 0x0043: /* V8 NumberOfStripsV */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) out_info->v8.strips_v = (uint16_t)v;
                break;
            case 0x0044: /* V8 StripByteOffsets */
                out_info->v8.off_tag_off = rd32le(ent + 8);
                out_info->v8.off_tag_bytes = cnt * (uint32_t)tiff_type_size(type);
                break;
            case 0x0045: /* V8 StripLineOffsets */
                out_info->v8.line_tag_off = rd32le(ent + 8);
                out_info->v8.line_tag_bytes = cnt * (uint32_t)tiff_type_size(type);
                break;
            case 0x0046: /* V8 StripDataSize (in bits) */
                out_info->v8.bits_tag_off = rd32le(ent + 8);
                out_info->v8.bits_tag_bytes = cnt * (uint32_t)tiff_type_size(type);
                break;
            case 0x0047: /* V8 StripWidths */
                out_info->v8.w_tag_off = rd32le(ent + 8);
                out_info->v8.w_tag_bytes = cnt * (uint32_t)tiff_type_size(type);
                break;
            case 0x0048: /* V8 StripHeights */
                out_info->v8.h_tag_off = rd32le(ent + 8);
                out_info->v8.h_tag_bytes = cnt * (uint32_t)tiff_type_size(type);
                break;
            case 0x0064: /* Panasonic CameraIFD / file-metadata sub-IFD */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    pana_sub_ifd_off = v;
                }
                break;
            case 0x0100: /* Standard TIFF ImageWidth fallback */
                if (out_info->raw_width == 0 && read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    out_info->raw_width = v;
                }
                break;
            case 0x0101: /* Standard TIFF ImageLength fallback */
                if (out_info->raw_height == 0 && read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    out_info->raw_height = v;
                }
                break;
            case 0x0102: /* Standard TIFF BitsPerSample fallback */
                if (out_info->bits_per_sample == 0 && read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    out_info->bits_per_sample = (uint16_t)v;
                }
                break;
            case 0x0103: /* Standard TIFF Compression */
                if (out_info->compression == 0 && read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    out_info->compression = (uint16_t)v;
                }
                break;
            case 0x010F: /* Make */
                read_ifd_ascii(io, file_size, cnt, ent + 8, out_info->make, sizeof(out_info->make));
                break;
            case 0x0110: /* Model */
                read_ifd_ascii(io, file_size, cnt, ent + 8, out_info->model, sizeof(out_info->model));
                break;
            case 0x0111: /* StripOffsets */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    strip_offset = v;
                }
                break;
            case 0x0112: /* Orientation */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v) && v >= 1 && v <= 8) {
                    out_info->orientation = (uint16_t)v;
                }
                break;
            case 0x0117: /* StripByteCounts */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    strip_bytes = v;
                }
                break;
            case 0x0118: /* Panasonic RawDataOffset */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    pana_raw_offset = v;
                }
                break;
            case 0x011C: /* Panasonic V8 StripeOffsets (record count for inspection) */
                if (cnt > 0 && out_info->stripe_count == 0) {
                    out_info->stripe_count = cnt;
                }
                break;
            case 0x8769: /* ExifIFD */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v)) {
                    exif_ifd_off = v;
                }
                break;
            case 0xC61A: { /* DNG BlackLevel */
                uint32_t bl[4] = {0, 0, 0, 0};
                if (cnt >= 4) {
                    bool ok = true;
                    for (uint32_t k = 0; k < 4; ++k) {
                        ok = ok && read_ifd_u32(io, file_size, type, cnt, ent + 8, k, &bl[k]);
                    }
                    if (ok) {
                        for (uint32_t k = 0; k < 4; ++k) out_info->black_level[k] = (uint16_t)bl[k];
                        out_info->has_black_level_tag = true;
                    }
                } else if (cnt == 1 && read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &bl[0])) {
                    for (uint32_t k = 0; k < 4; ++k) out_info->black_level[k] = (uint16_t)bl[0];
                    out_info->has_black_level_tag = true;
                }
                break;
            }
            case 0xC61D: /* DNG WhiteLevel */
                if (read_ifd_u32(io, file_size, type, cnt, ent + 8, 0, &v) && v > 0) {
                    out_info->white_level = (uint16_t)v;
                    out_info->has_white_level_tag = true;
                }
                break;
            default:
                break;
        }
    }

    if (exif_ifd_off > 0) {
        parse_exif_ifd(io, file_size, exif_ifd_off, out_info);
    }
    if (pana_sub_ifd_off > 0) {
        parse_pana_sub_ifd(io, file_size, pana_sub_ifd_off, out_info);
    }

    if (out_info->raw_width == 0 || out_info->raw_height == 0) {
        return S9_ERR_FORMAT;
    }

    /* Resolve active crop window */
    if (out_info->crop_right == 0 || out_info->crop_right > out_info->raw_width) {
        out_info->crop_right = out_info->raw_width;
    }
    if (out_info->crop_bottom == 0 || out_info->crop_bottom > out_info->raw_height) {
        out_info->crop_bottom = out_info->raw_height;
    }
    if (out_info->crop_left >= out_info->crop_right || out_info->crop_top >= out_info->crop_bottom) {
        return S9_ERR_FORMAT;
    }
    out_info->active_width = out_info->crop_right - out_info->crop_left;
    out_info->active_height = out_info->crop_bottom - out_info->crop_top;
    out_info->cfa = shift_cfa_pattern(out_info->cfa, out_info->crop_left, out_info->crop_top);

    /* Resolve bits per sample (default 14 for DC-S9) */
    if (out_info->bits_per_sample == 0) {
        out_info->bits_per_sample = 14;
    }

    /* Resolve black levels */
    if (!out_info->has_black_level_tag) {
        if (has_pana_black[0] && has_pana_black[1] && has_pana_black[2]) {
            /* Map RGB black levels into 2x2 Bayer order according to active CFA */
            static const uint8_t cfa_rgb[5][4] = {
                {0, 1, 1, 2},
                {0, 1, 1, 2}, /* RGGB */
                {1, 0, 2, 1}, /* GRBG */
                {1, 2, 0, 1}, /* GBRG */
                {2, 1, 1, 0}  /* BGGR */
            };
            int cidx = (int)out_info->cfa;
            for (int k = 0; k < 4; ++k) {
                out_info->black_level[k] = (uint16_t)black_rgb[cfa_rgb[cidx][k]];
            }
            out_info->has_black_level_tag = true;
        } else {
            uint16_t def_bl = (out_info->bits_per_sample <= 12)
                                  ? (uint16_t)S9_IMX410_BLACK_LEVEL_12BIT
                                  : (uint16_t)S9_IMX410_BLACK_LEVEL_14BIT;
            for (int k = 0; k < 4; ++k) out_info->black_level[k] = def_bl;
        }
    }

    /* Resolve white level */
    if (!out_info->has_white_level_tag) {
        uint32_t min_lin = 0;
        for (int k = 0; k < 3; ++k) {
            if (lin_limit[k] > 0 && (min_lin == 0 || lin_limit[k] < min_lin)) {
                min_lin = lin_limit[k];
            }
        }
        if (min_lin > 0) {
            out_info->white_level = (uint16_t)min_lin;
            out_info->has_white_level_tag = true;
        } else {
            out_info->white_level = (out_info->bits_per_sample <= 12)
                                        ? (uint16_t)S9_IMX410_WHITE_LEVEL_12BIT
                                        : (uint16_t)S9_IMX410_WHITE_LEVEL_14BIT;
        }
    }

    /* Fallback WB from RedBalance/BlueBalance if WB*Level absent */
    if (!out_info->has_wb && red_bal > 0 && blue_bal > 0) {
        out_info->wb_levels[0] = red_bal;
        out_info->wb_levels[1] = 256;
        out_info->wb_levels[2] = blue_bal;
        out_info->has_wb = true;
    }

    /* Resolve raw data offset & size (prefer Panasonic 0x0118 RawDataOffset when present) */
    if (pana_raw_offset > 0) {
        out_info->raw_data_offset = pana_raw_offset;
        out_info->raw_data_bytes = (strip_bytes > 0 && strip_offset == pana_raw_offset)
                                       ? strip_bytes
                                       : (has_file_size ? ((uint64_t)file_size - pana_raw_offset) : 0u);
    } else if (strip_offset > 0) {
        out_info->raw_data_offset = strip_offset;
        out_info->raw_data_bytes = (strip_bytes > 0)
                                       ? strip_bytes
                                       : (has_file_size ? ((uint64_t)file_size - strip_offset) : 0u);
    } else {
        return S9_ERR_FORMAT;
    }

    if (has_file_size && out_info->raw_data_offset > (uint64_t)file_size) {
        return S9_ERR_FORMAT;
    }

    /* Resolve raw packing mode */
    if (out_info->panasonic_raw_format == 8) {
        out_info->packing = S9_RAW_PACK_PANA_V8;
        if (out_info->v8.strips_h > 0 && out_info->v8.strips_v > 0 &&
            out_info->v8.huf_off > 0 && out_info->v8.off_tag_off > 0) {
            out_info->v8.present = true;
            out_info->stripe_count = (uint32_t)out_info->v8.strips_h * (uint32_t)out_info->v8.strips_v;
        }
    } else if (out_info->panasonic_raw_format == 6 || out_info->panasonic_raw_format == 7) {
        out_info->packing = S9_RAW_PACK_PANA_V6;
    } else {
        uint64_t need_12 = (uint64_t)s9_rw2_row_stride_bytes(out_info->raw_width, S9_RAW_PACK_12LE) * out_info->raw_height;
        uint64_t need_14 = (uint64_t)s9_rw2_row_stride_bytes(out_info->raw_width, S9_RAW_PACK_14LE) * out_info->raw_height;
        uint64_t need_16 = (uint64_t)s9_rw2_row_stride_bytes(out_info->raw_width, S9_RAW_PACK_16LE) * out_info->raw_height;

        if (out_info->panasonic_raw_format == 1 || out_info->panasonic_raw_format == 2 || out_info->panasonic_raw_format == 3) {
            if (out_info->bits_per_sample == 12) {
                out_info->packing = (out_info->raw_data_bytes >= need_16 && out_info->raw_data_bytes == need_16)
                                        ? S9_RAW_PACK_16LE
                                        : S9_RAW_PACK_12LE;
            } else if (out_info->bits_per_sample == 14) {
                out_info->packing = (out_info->raw_data_bytes >= need_16 && out_info->raw_data_bytes == need_16)
                                        ? S9_RAW_PACK_16LE
                                        : S9_RAW_PACK_14LE;
            } else {
                out_info->packing = S9_RAW_PACK_16LE;
            }
        } else {
            /* Heuristic based on bits_per_sample & payload byte count */
            if (out_info->bits_per_sample == 12 && out_info->raw_data_bytes == need_12) {
                out_info->packing = S9_RAW_PACK_12LE;
            } else if (out_info->bits_per_sample == 14 && out_info->raw_data_bytes == need_14) {
                out_info->packing = S9_RAW_PACK_14LE;
            } else if (out_info->raw_data_bytes >= need_16) {
                out_info->packing = S9_RAW_PACK_16LE;
            } else if (out_info->bits_per_sample == 14 && out_info->raw_data_bytes >= need_14) {
                out_info->packing = S9_RAW_PACK_14LE;
            } else if (out_info->bits_per_sample == 12 && out_info->raw_data_bytes >= need_12) {
                out_info->packing = S9_RAW_PACK_12LE;
            } else {
                out_info->packing = S9_RAW_PACK_UNKNOWN;
            }
        }
    }

    out_info->row_stride_bytes = s9_rw2_row_stride_bytes(out_info->raw_width, out_info->packing);
    if (out_info->make[0] == '\0') memcpy(out_info->make, "Panasonic", 10);
    if (out_info->model[0] == '\0') memcpy(out_info->model, "DC-S9", 6);

    return S9_OK;
}

int s9_rw2_open(s9_rw2_reader_t *reader, s9_io_t *io, const s9_alloc_t *alloc) {
    if (!reader || !io) return S9_ERR_INVALID_ARG;
    memset(reader, 0, sizeof(*reader));
    reader->io = io;
    reader->alloc = alloc ? alloc : s9_alloc_default();

    int rc = s9_rw2_inspect(io, &reader->info);
    if (rc != S9_OK) return rc;

    if (reader->info.packing == S9_RAW_PACK_PANA_V8) {
        return s9_v8_open(&reader->v8, io, reader->alloc, &reader->info);
    }

    if (reader->info.packing == S9_RAW_PACK_PANA_V6 ||
        reader->info.packing == S9_RAW_PACK_UNKNOWN) {
        return S9_ERR_UNSUPPORTED_FORMAT;
    }

    int64_t file_size = s9_io_size(io);
    uint64_t needed = reader->info.raw_data_offset +
                      (uint64_t)reader->info.row_stride_bytes * (uint64_t)reader->info.raw_height;
    if (file_size >= 0 && needed > (uint64_t)file_size) {
        return S9_ERR_FORMAT;
    }

    reader->packed_row_buf_size = reader->info.row_stride_bytes;
    reader->packed_row_buf = (uint8_t *)s9_malloc(reader->alloc, reader->packed_row_buf_size);
    if (!reader->packed_row_buf) {
        return S9_ERR_OOM;
    }
    return S9_OK;
}

void s9_rw2_close(s9_rw2_reader_t *reader) {
    if (!reader) return;
    if (reader->v8) {
        s9_v8_close(reader->v8, reader->alloc);
    }
    if (reader->packed_row_buf) {
        s9_free(reader->alloc, reader->packed_row_buf);
    }
    memset(reader, 0, sizeof(*reader));
}

/* ---------------- Row Unpacking & Packing ---------------- */

static void unpack_row_12le(const uint8_t *src, uint32_t raw_width,
                            uint32_t crop_left, uint32_t active_width, uint16_t *dst) {
    for (uint32_t i = 0; i < active_width; ++i) {
        uint32_t x = crop_left + i;
        uint32_t base = (x >> 1) * 3u;
        if ((x & 1u) == 0u) {
            dst[i] = (uint16_t)((uint16_t)src[base] | (((uint16_t)src[base + 1] & 0x0Fu) << 8));
        } else {
            dst[i] = (uint16_t)(((uint16_t)src[base + 1] >> 4) | ((uint16_t)src[base + 2] << 4));
        }
    }
    (void)raw_width;
}

static void unpack_row_12be(const uint8_t *src, uint32_t raw_width,
                            uint32_t crop_left, uint32_t active_width, uint16_t *dst) {
    for (uint32_t i = 0; i < active_width; ++i) {
        uint32_t x = crop_left + i;
        uint32_t base = (x >> 1) * 3u;
        if ((x & 1u) == 0u) {
            dst[i] = (uint16_t)(((uint16_t)src[base] << 4) | ((uint16_t)src[base + 1] >> 4));
        } else {
            dst[i] = (uint16_t)((((uint16_t)src[base + 1] & 0x0Fu) << 8) | (uint16_t)src[base + 2]);
        }
    }
    (void)raw_width;
}

static void unpack_row_14le(const uint8_t *src, uint32_t raw_width,
                            uint32_t crop_left, uint32_t active_width, uint16_t *dst) {
    /* Fast path when crop_left is a multiple of 4 (true for DC-S9: crop_left = 0 or 4) */
    uint32_t i = 0;
    if ((crop_left & 3u) == 0u) {
        uint32_t x = crop_left;
        const uint8_t *p = src + (x >> 2) * 7u;
        for (; i + 4u <= active_width; i += 4u, p += 7u) {
            uint64_t v = (uint64_t)p[0]
                       | ((uint64_t)p[1] << 8)
                       | ((uint64_t)p[2] << 16)
                       | ((uint64_t)p[3] << 24)
                       | ((uint64_t)p[4] << 32)
                       | ((uint64_t)p[5] << 40)
                       | ((uint64_t)p[6] << 48);
            dst[i + 0] = (uint16_t)(v & 0x3FFFu);
            dst[i + 1] = (uint16_t)((v >> 14) & 0x3FFFu);
            dst[i + 2] = (uint16_t)((v >> 28) & 0x3FFFu);
            dst[i + 3] = (uint16_t)((v >> 42) & 0x3FFFu);
        }
    }
    /* Tail or unaligned crop_left */
    uint32_t stride = s9_rw2_row_stride_bytes(raw_width, S9_RAW_PACK_14LE);
    for (; i < active_width; ++i) {
        uint32_t x = crop_left + i;
        uint32_t bit_pos = x * 14u;
        uint32_t byte_pos = bit_pos >> 3;
        uint32_t bit_off = bit_pos & 7u;
        uint32_t v = (uint32_t)src[byte_pos];
        if (byte_pos + 1u < stride) v |= ((uint32_t)src[byte_pos + 1u] << 8);
        if (byte_pos + 2u < stride) v |= ((uint32_t)src[byte_pos + 2u] << 16);
        dst[i] = (uint16_t)((v >> bit_off) & 0x3FFFu);
    }
}

static void unpack_row_14be(const uint8_t *src, uint32_t raw_width,
                            uint32_t crop_left, uint32_t active_width, uint16_t *dst) {
    uint32_t stride = s9_rw2_row_stride_bytes(raw_width, S9_RAW_PACK_14BE);
    for (uint32_t i = 0; i < active_width; ++i) {
        uint32_t x = crop_left + i;
        uint32_t bit_pos = x * 14u;
        uint32_t byte_pos = bit_pos >> 3;
        uint32_t bit_off = bit_pos & 7u;
        uint32_t v = ((uint32_t)src[byte_pos] << 16);
        if (byte_pos + 1u < stride) v |= ((uint32_t)src[byte_pos + 1u] << 8);
        if (byte_pos + 2u < stride) v |= (uint32_t)src[byte_pos + 2u];
        dst[i] = (uint16_t)((v >> (24u - 14u - bit_off)) & 0x3FFFu);
    }
}

static void unpack_row_16le(const uint8_t *src, uint32_t crop_left, uint32_t active_width,
                            uint16_t mask, uint16_t *dst) {
    const uint8_t *p = src + crop_left * 2u;
    for (uint32_t i = 0; i < active_width; ++i) {
        dst[i] = (uint16_t)(rd16le(p + i * 2u) & mask);
    }
}

static int read_row_slice(s9_rw2_reader_t *reader, uint32_t raw_y,
                          uint32_t x_start, uint32_t width, uint16_t *out_row) {
    if (!reader || !reader->io || !out_row) return S9_ERR_INVALID_ARG;
    if (raw_y >= reader->info.raw_height || x_start + width > reader->info.raw_width) {
        return S9_ERR_RANGE;
    }

    if (reader->info.packing == S9_RAW_PACK_PANA_V8) {
        if (!reader->v8) return S9_ERR_INVALID_ARG;
        return s9_v8_read_row(reader->v8, raw_y, x_start, width, out_row);
    }

    if (!reader->packed_row_buf) return S9_ERR_INVALID_ARG;
    uint64_t row_off = reader->info.raw_data_offset +
                       (uint64_t)raw_y * (uint64_t)reader->info.row_stride_bytes;
    if (reader->io->seek(reader->io->ctx, (int64_t)row_off, S9_SEEK_SET) != 0) {
        return S9_ERR_IO;
    }
    if (!s9_io_read_exact(reader->io, reader->packed_row_buf, reader->info.row_stride_bytes)) {
        return S9_ERR_IO;
    }

    uint16_t mask = (reader->info.bits_per_sample >= 16)
                        ? 0xFFFFu
                        : (uint16_t)((1u << reader->info.bits_per_sample) - 1u);

    switch (reader->info.packing) {
        case S9_RAW_PACK_12LE:
            unpack_row_12le(reader->packed_row_buf, reader->info.raw_width,
                            x_start, width, out_row);
            return S9_OK;
        case S9_RAW_PACK_12BE:
            unpack_row_12be(reader->packed_row_buf, reader->info.raw_width,
                            x_start, width, out_row);
            return S9_OK;
        case S9_RAW_PACK_14LE:
            unpack_row_14le(reader->packed_row_buf, reader->info.raw_width,
                            x_start, width, out_row);
            return S9_OK;
        case S9_RAW_PACK_14BE:
            unpack_row_14be(reader->packed_row_buf, reader->info.raw_width,
                            x_start, width, out_row);
            return S9_OK;
        case S9_RAW_PACK_16LE:
            unpack_row_16le(reader->packed_row_buf, x_start,
                            width, mask, out_row);
            return S9_OK;
        default:
            return S9_ERR_UNSUPPORTED_FORMAT;
    }
}

int s9_rw2_read_row(s9_rw2_reader_t *reader, uint32_t active_y, uint16_t *out_row) {
    if (!reader) return S9_ERR_INVALID_ARG;
    if (active_y >= reader->info.active_height) return S9_ERR_RANGE;
    return read_row_slice(reader, reader->info.crop_top + active_y,
                          reader->info.crop_left, reader->info.active_width, out_row);
}

int s9_rw2_read_raw_row(s9_rw2_reader_t *reader, uint32_t raw_y, uint16_t *out_row) {
    if (!reader) return S9_ERR_INVALID_ARG;
    return read_row_slice(reader, raw_y, 0u, reader->info.raw_width, out_row);
}

int s9_rw2_pack_row(const uint16_t *in_row, uint32_t width, s9_raw_packing_t packing,
                    uint8_t *out_buf, size_t out_buf_size) {
    if (!in_row || !out_buf) return S9_ERR_INVALID_ARG;
    uint32_t stride = s9_rw2_row_stride_bytes(width, packing);
    if (stride == 0) return S9_ERR_UNSUPPORTED_FORMAT;
    if (out_buf_size < stride) return S9_ERR_RANGE;

    memset(out_buf, 0, stride);
    switch (packing) {
        case S9_RAW_PACK_12LE:
            for (uint32_t x = 0; x < width; x += 2u) {
                uint16_t p0 = (uint16_t)(in_row[x] & 0x0FFFu);
                uint16_t p1 = (x + 1u < width) ? (uint16_t)(in_row[x + 1u] & 0x0FFFu) : 0u;
                uint32_t base = (x >> 1) * 3u;
                out_buf[base + 0] = (uint8_t)(p0 & 0xFFu);
                out_buf[base + 1] = (uint8_t)(((p0 >> 8) & 0x0Fu) | ((p1 & 0x0Fu) << 4));
                if (base + 2u < stride) {
                    out_buf[base + 2] = (uint8_t)((p1 >> 4) & 0xFFu);
                }
            }
            return S9_OK;

        case S9_RAW_PACK_12BE:
            for (uint32_t x = 0; x < width; x += 2u) {
                uint16_t p0 = (uint16_t)(in_row[x] & 0x0FFFu);
                uint16_t p1 = (x + 1u < width) ? (uint16_t)(in_row[x + 1u] & 0x0FFFu) : 0u;
                uint32_t base = (x >> 1) * 3u;
                out_buf[base + 0] = (uint8_t)((p0 >> 4) & 0xFFu);
                out_buf[base + 1] = (uint8_t)(((p0 & 0x0Fu) << 4) | ((p1 >> 8) & 0x0Fu));
                if (base + 2u < stride) {
                    out_buf[base + 2] = (uint8_t)(p1 & 0xFFu);
                }
            }
            return S9_OK;

        case S9_RAW_PACK_14LE:
            for (uint32_t x = 0; x < width; x += 4u) {
                uint64_t p0 = (uint64_t)(in_row[x] & 0x3FFFu);
                uint64_t p1 = (x + 1u < width) ? (uint64_t)(in_row[x + 1u] & 0x3FFFu) : 0u;
                uint64_t p2 = (x + 2u < width) ? (uint64_t)(in_row[x + 2u] & 0x3FFFu) : 0u;
                uint64_t p3 = (x + 3u < width) ? (uint64_t)(in_row[x + 3u] & 0x3FFFu) : 0u;
                uint64_t acc = p0 | (p1 << 14) | (p2 << 28) | (p3 << 42);
                uint32_t base = (x >> 2) * 7u;
                for (uint32_t b = 0; b < 7u && base + b < stride; ++b) {
                    out_buf[base + b] = (uint8_t)((acc >> (b * 8u)) & 0xFFu);
                }
            }
            return S9_OK;

        case S9_RAW_PACK_14BE:
            for (uint32_t x = 0; x < width; x += 4u) {
                uint64_t p0 = (uint64_t)(in_row[x] & 0x3FFFu);
                uint64_t p1 = (x + 1u < width) ? (uint64_t)(in_row[x + 1u] & 0x3FFFu) : 0u;
                uint64_t p2 = (x + 2u < width) ? (uint64_t)(in_row[x + 2u] & 0x3FFFu) : 0u;
                uint64_t p3 = (x + 3u < width) ? (uint64_t)(in_row[x + 3u] & 0x3FFFu) : 0u;
                uint64_t acc = (p0 << 42) | (p1 << 28) | (p2 << 14) | p3;
                uint32_t base = (x >> 2) * 7u;
                for (uint32_t b = 0; b < 7u && base + b < stride; ++b) {
                    out_buf[base + b] = (uint8_t)((acc >> (48u - b * 8u)) & 0xFFu);
                }
            }
            return S9_OK;

        case S9_RAW_PACK_16LE:
            for (uint32_t x = 0; x < width; ++x) {
                wr16le(out_buf + x * 2u, in_row[x]);
            }
            return S9_OK;

        default:
            return S9_ERR_UNSUPPORTED_FORMAT;
    }
}

/* ---------------- Synthetic Panasonic RW2 Writer ---------------- */
#ifndef S9_FREESTANDING

typedef struct rw2_ifd_builder {
    uint8_t buf[4096];
    uint32_t entry_count;
    uint32_t ifd_start;
    uint32_t data_cursor;
} rw2_ifd_builder_t;

static void ifd_add_inline(rw2_ifd_builder_t *b, uint16_t tag, uint16_t type, uint32_t count, uint32_t val) {
    uint8_t *e = b->buf + b->ifd_start + 2u + b->entry_count * 12u;
    wr16le(e + 0, tag);
    wr16le(e + 2, type);
    wr32le(e + 4, count);
    wr32le(e + 8, val);
    b->entry_count += 1;
}

static void ifd_add_bytes(rw2_ifd_builder_t *b, uint16_t tag, uint16_t type, uint32_t count, const void *src, size_t nbytes) {
    uint8_t *e = b->buf + b->ifd_start + 2u + b->entry_count * 12u;
    wr16le(e + 0, tag);
    wr16le(e + 2, type);
    wr32le(e + 4, count);
    if (nbytes <= 4u) {
        memset(e + 8, 0, 4u);
        memcpy(e + 8, src, nbytes);
    } else {
        uint32_t off = b->data_cursor;
        wr32le(e + 8, off);
        memcpy(b->buf + off, src, nbytes);
        b->data_cursor += (uint32_t)((nbytes + 3u) & ~3u);
    }
    b->entry_count += 1;
}

static void encode_rational_pos(double v, uint8_t out[8]) {
    uint32_t den = 1000000u;
    if (v >= 1.0) den = 10000u;
    double scaled = v * (double)den;
    if (scaled < 1.0) scaled = 1.0;
    if (scaled > 4294967295.0) scaled = 4294967295.0;
    wr32le(out + 0, (uint32_t)llround(scaled));
    wr32le(out + 4, den);
}

static void encode_srational(double v, uint8_t out[8]) {
    int32_t den = 1000;
    int32_t num = (int32_t)llround(v * (double)den);
    wr32le(out + 0, (uint32_t)num);
    wr32le(out + 4, (uint32_t)den);
}

int s9_rw2_write_synthetic(s9_io_t *io, const s9_alloc_t *alloc,
                           const s9_rw2_info_t *meta,
                           s9_rw2_row_gen_fn row_gen, void *user_ctx) {
    if (!io || !meta || !row_gen || meta->raw_width == 0 || meta->raw_height == 0) {
        return S9_ERR_INVALID_ARG;
    }
    const s9_alloc_t *a = alloc ? alloc : s9_alloc_default();

    s9_raw_packing_t packing = meta->packing;
    if (packing == S9_RAW_PACK_UNKNOWN) {
        packing = (meta->bits_per_sample <= 12) ? S9_RAW_PACK_12LE : S9_RAW_PACK_14LE;
    }
    uint32_t stride = s9_rw2_row_stride_bytes(meta->raw_width, packing);
    if (stride == 0) return S9_ERR_UNSUPPORTED_FORMAT;

    uint32_t crop_left = meta->crop_left;
    uint32_t crop_top = meta->crop_top;
    uint32_t crop_right = (meta->crop_right > 0) ? meta->crop_right : meta->raw_width;
    uint32_t crop_bottom = (meta->crop_bottom > 0) ? meta->crop_bottom : meta->raw_height;
    uint16_t bits = (meta->bits_per_sample > 0) ? meta->bits_per_sample : 14u;
    uint16_t white = (meta->white_level > 0)
                         ? meta->white_level
                         : ((bits <= 12) ? (uint16_t)S9_IMX410_WHITE_LEVEL_12BIT : (uint16_t)S9_IMX410_WHITE_LEVEL_14BIT);
    uint16_t bl_r = meta->black_level[0];
    uint16_t bl_g = meta->black_level[1];
    uint16_t bl_b = meta->black_level[3];
    if (!meta->has_black_level_tag && bl_r == 0 && bl_g == 0 && bl_b == 0) {
        uint16_t def_bl = (bits <= 12) ? (uint16_t)S9_IMX410_BLACK_LEVEL_12BIT : (uint16_t)S9_IMX410_BLACK_LEVEL_14BIT;
        bl_r = bl_g = bl_b = def_bl;
    }

    uint32_t wb_r = meta->has_wb ? meta->wb_levels[0] : 520u;
    uint32_t wb_g = meta->has_wb ? meta->wb_levels[1] : 256u;
    uint32_t wb_b = meta->has_wb ? meta->wb_levels[2] : 410u;

    const char *make = (meta->make[0] != '\0') ? meta->make : "Panasonic";
    const char *model = (meta->model[0] != '\0') ? meta->model : "DC-S9";
    uint16_t orient = (meta->orientation >= 1 && meta->orientation <= 8) ? meta->orientation : 1u;
    uint16_t cfa = (meta->cfa >= S9_CFA_RGGB && meta->cfa <= S9_CFA_BGGR) ? (uint16_t)meta->cfa : (uint16_t)S9_CFA_RGGB;

    /* Layout:
     *   0x0000: TIFF/RW2 header (8 bytes)
     *   0x0008: IFD0 (29 entries -> 2 + 29*12 + 4 = 354 bytes -> ends at 0x016A)
     *   0x0180: IFD0 external values (Make, Model)
     *   0x0200: ExifIFD (4 entries -> 2 + 4*12 + 4 = 54 bytes) + Exif rationals
     *   0x0280: Raw pixel data (16-byte aligned)
     */
    const uint32_t raw_offset = 0x0280u;
    const uint32_t exif_offset = 0x0200u;
    uint64_t raw_bytes64 = (uint64_t)stride * (uint64_t)meta->raw_height;
    if (raw_bytes64 > 0xFFFFFFFFu) return S9_ERR_RANGE;

    rw2_ifd_builder_t b;
    memset(&b, 0, sizeof(b));
    b.buf[0] = 'I';
    b.buf[1] = 'I';
    wr16le(b.buf + 2, 0x0055u); /* Panasonic RW2 magic */
    wr32le(b.buf + 4, 8u);

    b.ifd_start = 8u;
    b.data_cursor = 0x0180u;

    /* Strictly ascending tag order */
    ifd_add_bytes(&b, 0x0001, 7, 4, "0400", 4);
    ifd_add_inline(&b, 0x0002, 3, 1, meta->raw_width);
    ifd_add_inline(&b, 0x0003, 3, 1, meta->raw_height);
    ifd_add_inline(&b, 0x0004, 3, 1, crop_top);
    ifd_add_inline(&b, 0x0005, 3, 1, crop_left);
    ifd_add_inline(&b, 0x0006, 3, 1, crop_bottom);
    ifd_add_inline(&b, 0x0007, 3, 1, crop_right);
    ifd_add_inline(&b, 0x0008, 3, 1, 1u);
    ifd_add_inline(&b, 0x0009, 3, 1, cfa);
    ifd_add_inline(&b, 0x000A, 3, 1, bits);
    ifd_add_inline(&b, 0x000E, 3, 1, white);
    ifd_add_inline(&b, 0x000F, 3, 1, white);
    ifd_add_inline(&b, 0x0010, 3, 1, white);
    ifd_add_inline(&b, 0x0017, 3, 1, meta->has_iso ? meta->iso : 100u);
    ifd_add_inline(&b, 0x001C, 3, 1, bl_r);
    ifd_add_inline(&b, 0x001D, 3, 1, bl_g);
    ifd_add_inline(&b, 0x001E, 3, 1, bl_b);
    ifd_add_inline(&b, 0x0024, 3, 1, wb_r);
    ifd_add_inline(&b, 0x0025, 3, 1, wb_g);
    ifd_add_inline(&b, 0x0026, 3, 1, wb_b);
    ifd_add_inline(&b, 0x002D, 3, 1, 1u); /* Uncompressed packed */
    ifd_add_bytes(&b, 0x010F, 2, (uint32_t)strlen(make) + 1u, make, strlen(make) + 1u);
    ifd_add_bytes(&b, 0x0110, 2, (uint32_t)strlen(model) + 1u, model, strlen(model) + 1u);
    ifd_add_inline(&b, 0x0111, 4, 1, raw_offset);
    ifd_add_inline(&b, 0x0112, 3, 1, orient);
    ifd_add_inline(&b, 0x0116, 4, 1, meta->raw_height);
    ifd_add_inline(&b, 0x0117, 4, 1, (uint32_t)raw_bytes64);
    ifd_add_inline(&b, 0x0118, 4, 1, raw_offset);
    ifd_add_inline(&b, 0x8769, 4, 1, exif_offset);

    wr16le(b.buf + b.ifd_start, (uint16_t)b.entry_count);
    wr32le(b.buf + b.ifd_start + 2u + b.entry_count * 12u, 0u); /* next IFD = 0 */

    /* Build ExifIFD at 0x01C0 */
    b.ifd_start = exif_offset;
    b.entry_count = 0;
    b.data_cursor = exif_offset + 2u + 4u * 12u + 4u; /* 0x01F6 */

    uint8_t rat_exp[8], rat_fn[8], rat_bias[8];
    encode_rational_pos(meta->has_exposure_time ? meta->exposure_time_sec : 0.01, rat_exp);
    encode_rational_pos(meta->has_f_number ? meta->f_number : 2.8, rat_fn);
    encode_srational(meta->has_exposure_bias ? meta->exposure_bias_ev : 0.0, rat_bias);

    ifd_add_bytes(&b, 0x829A, 5, 1, rat_exp, 8);
    ifd_add_bytes(&b, 0x829D, 5, 1, rat_fn, 8);
    ifd_add_inline(&b, 0x8827, 3, 1, meta->has_iso ? meta->iso : 100u);
    ifd_add_bytes(&b, 0x9204, 10, 1, rat_bias, 8);

    wr16le(b.buf + b.ifd_start, (uint16_t)b.entry_count);
    wr32le(b.buf + b.ifd_start + 2u + b.entry_count * 12u, 0u);

    if (io->seek(io->ctx, 0, S9_SEEK_SET) != 0) return S9_ERR_IO;
    if (!s9_io_write_exact(io, b.buf, raw_offset)) return S9_ERR_IO;

    /* Stream row generation -> pack -> write (O(width) RAM) */
    uint16_t *raw_row = (uint16_t *)s9_malloc(a, (size_t)meta->raw_width * sizeof(uint16_t));
    uint8_t *packed = (uint8_t *)s9_malloc(a, stride);
    if (!raw_row || !packed) {
        s9_free(a, raw_row);
        s9_free(a, packed);
        return S9_ERR_OOM;
    }

    int rc = S9_OK;
    for (uint32_t y = 0; y < meta->raw_height; ++y) {
        row_gen(y, meta->raw_width, raw_row, user_ctx);
        rc = s9_rw2_pack_row(raw_row, meta->raw_width, packing, packed, stride);
        if (rc != S9_OK) break;
        if (!s9_io_write_exact(io, packed, stride)) {
            rc = S9_ERR_IO;
            break;
        }
    }

    s9_free(a, raw_row);
    s9_free(a, packed);
    return rc;
}
#endif /* !S9_FREESTANDING */
