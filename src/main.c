#define _CRT_SECURE_NO_WARNINGS
#include "s9hdr/s9hdr.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <sys/stat.h>
#include <unistd.h>
#endif

static bool cli_same_physical_file(const char *path_a, const char *path_b) {
    if (!path_a || !path_b) return false;
#ifdef _WIN32
    HANDLE ha = CreateFileA(path_a, 0, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                            NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    HANDLE hb = CreateFileA(path_b, 0, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                            NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (ha != INVALID_HANDLE_VALUE && hb != INVALID_HANDLE_VALUE) {
        BY_HANDLE_FILE_INFORMATION ia, ib;
        bool same = (GetFileInformationByHandle(ha, &ia) &&
                     GetFileInformationByHandle(hb, &ib) &&
                     ia.dwVolumeSerialNumber == ib.dwVolumeSerialNumber &&
                     ia.nFileIndexHigh == ib.nFileIndexHigh &&
                     ia.nFileIndexLow == ib.nFileIndexLow);
        CloseHandle(ha);
        CloseHandle(hb);
        return same;
    }
    if (ha != INVALID_HANDLE_VALUE) CloseHandle(ha);
    if (hb != INVALID_HANDLE_VALUE) CloseHandle(hb);

    char fa[1024], fb[1024];
    if (_fullpath(fa, path_a, sizeof(fa)) && _fullpath(fb, path_b, sizeof(fb))) {
        return _stricmp(fa, fb) == 0;
    }
    return _stricmp(path_a, path_b) == 0;
#else
    struct stat sa, sb;
    if (stat(path_a, &sa) == 0 && stat(path_b, &sb) == 0) {
        return (sa.st_dev == sb.st_dev && sa.st_ino == sb.st_ino);
    }
    return strcmp(path_a, path_b) == 0;
#endif
}

static int cli_atomic_replace_file(const char *tmp_path, const char *dst_path) {
#ifdef _WIN32
    if (MoveFileExA(tmp_path, dst_path, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
        return 0;
    }
    return -1;
#else
    return rename(tmp_path, dst_path);
#endif
}

static void print_usage(void) {
    printf(
        "s9hdr %s - Low-memory pure-C HDR RAW merger for Panasonic LUMIX DC-S9\n"
        "\n"
        "Usage:\n"
        "  s9hdr inspect <file.rw2>\n"
        "      Inspect RW2 IFD0 / ExifIFD metadata, dimensions, packing, and EV tags.\n"
        "\n"
        "  s9hdr fuse -o <out.rw2|out.dng> [options] <in0.rw2> <in1.rw2> [...]\n"
        "      Stream-merge bracketed RW2 frames into a native DC-S9 V8 RW2 (default for .rw2)\n"
        "      or 16-bit linear Bayer HDR DNG (.dng).\n"
        "      Options:\n"
        "        -o <path>              Output path (.rw2 or .dng, required)\n"
        "        --format <rw2|dng>     Explicit output format (default: inferred from -o)\n"
        "        --ev <e0,e1,...>       Manual EV offsets (default: auto from EXIF)\n"
        "        --ref <index>          Reference frame index (default: median EV)\n"
        "        --align <mode>         none | block | gyro (default: none)\n"
        "        --max-shift <px>       Max block-match shift in pixels (default: 32)\n"
        "        --shifts <dx:dy,...>   Per-frame gyro hints for --align gyro\n"
        "        --deghost <float>      Motion de-ghosting strength, 0=off (default: 1.0)\n"
        "        --tonemap <mode>       RW2 14-bit map: rolloff | linear (default: rolloff)\n"
        "        --shoulder <float>     RW2 highlight shoulder [0.35..0.90] (default: 0.65)\n"
        "        --sat-start <float>    Highlight weight start (default: 0.90)\n"
        "        --sat-end <float>      Highlight weight end (default: 0.98)\n"
        "        --band-rows <n>        Streaming output band rows (default: 8)\n"
        "        --mem-report           Print exact allocator peak heap usage\n"
        "\n"
        "  s9hdr gen-synth [options]\n"
        "      Generate synthetic DC-S9 bracketed RW2 test frames.\n"
        "      Options:\n"
        "        --out-prefix <prefix>  Output prefix (default: synth_s9)\n"
        "        --bits <12|14>         Sensor bit depth (default: 14)\n"
        "        --width <w>            Sensor width, even (default: 256)\n"
        "        --height <h>           Sensor height, even (default: 160)\n"
        "        --ev <e0,e1,...>       Comma-separated EV offsets (default: -2,0,2)\n"
        "        --shift <dx:dy>        Apply shift to non-reference frames (default: 0:0)\n",
        S9HDR_VERSION_STRING
    );
}

static int parse_csv_doubles(const char *s, double *out, size_t max_n, size_t *out_n) {
    size_t count = 0;
    const char *p = s;
    while (*p != '\0') {
        if (count >= max_n) return -1;
        char *end = NULL;
        double v = strtod(p, &end);
        if (end == p) return -1;
        out[count++] = v;
        if (*end == ',') {
            p = end + 1;
        } else if (*end == '\0') {
            break;
        } else {
            return -1;
        }
    }
    *out_n = count;
    return (count > 0) ? 0 : -1;
}

static int parse_csv_shifts(const char *s, s9_align_offset_t *out, size_t max_n, size_t *out_n) {
    size_t count = 0;
    const char *p = s;
    while (*p != '\0') {
        if (count >= max_n) return -1;
        char *end1 = NULL;
        long dx = strtol(p, &end1, 10);
        if (end1 == p || *end1 != ':') return -1;
        char *end2 = NULL;
        long dy = strtol(end1 + 1, &end2, 10);
        if (end2 == end1 + 1) return -1;
        out[count].dx = (int32_t)dx;
        out[count].dy = (int32_t)dy;
        out[count].confidence = 1.0f;
        count++;
        if (*end2 == ',') {
            p = end2 + 1;
        } else if (*end2 == '\0') {
            break;
        } else {
            return -1;
        }
    }
    *out_n = count;
    return (count > 0) ? 0 : -1;
}

static int cmd_inspect(const char *path) {
    s9_io_t io;
    if (s9_io_stdio_open_read(path, &io) != S9_OK) {
        fprintf(stderr, "error: cannot open '%s'\n", path);
        return 1;
    }
    s9_rw2_info_t info;
    int rc = s9_rw2_inspect(&io, &info);
    s9_io_close(&io);
    if (rc != S9_OK) {
        fprintf(stderr, "error: failed to inspect '%s': %s (%d)\n", path, s9_status_str((s9_status_t)rc), rc);
        return 1;
    }

    printf("File:            %s\n", path);
    printf("Header Magic:    0x%04X (%s)\n", info.magic, (info.magic == 0x0055u) ? "Panasonic RW2" : "TIFF");
    printf("Camera:          %s %s\n", info.make, info.model);
    if (info.pana_raw_version[0] != '\0') {
        printf("PanaRawVersion:  %s\n", info.pana_raw_version);
    }
    printf("Sensor Size:     %u x %u\n", info.raw_width, info.raw_height);
    printf("Active Crop:     [%u, %u) x [%u, %u) -> %u x %u\n",
           info.crop_left, info.crop_right, info.crop_top, info.crop_bottom,
           info.active_width, info.active_height);
    printf("Bits/Sample:     %u\n", info.bits_per_sample);
    printf("RawFormat(0x2D): %u\n", info.panasonic_raw_format);
    printf("Packing:         %s\n", s9_raw_packing_str(info.packing));
    if (info.stripe_count > 0) {
        printf("Stripes(0x11C):  %u\n", info.stripe_count);
    }
    printf("CFA Pattern:     %s (Orientation=%u)\n", s9_cfa_pattern_str(info.cfa), info.orientation);
    printf("Black Level:     [%u, %u, %u, %u]%s\n",
           info.black_level[0], info.black_level[1], info.black_level[2], info.black_level[3],
           info.has_black_level_tag ? "" : " (DC-S9 default)");
    printf("White Level:     %u%s\n",
           info.white_level, info.has_white_level_tag ? "" : " (DC-S9 default)");
    if (info.has_wb) {
        printf("WB Levels (RGB): %u, %u, %u\n", info.wb_levels[0], info.wb_levels[1], info.wb_levels[2]);
    }
    printf("Exposure:        shutter=%s", info.has_exposure_time ? "" : "N/A");
    if (info.has_exposure_time) printf("%.6fs", info.exposure_time_sec);
    printf("  f/=");
    if (info.has_f_number) printf("%.2f", info.f_number); else printf("N/A");
    printf("  ISO=");
    if (info.has_iso) printf("%u", info.iso); else printf("N/A");
    printf("  bias=");
    if (info.has_exposure_bias) printf("%+.2f EV", info.exposure_bias_ev); else printf("N/A");
    printf("\n");
    printf("Raw Payload:     offset=%llu  bytes=%llu  row_stride=%u\n",
           (unsigned long long)info.raw_data_offset,
           (unsigned long long)info.raw_data_bytes,
           info.row_stride_bytes);
    return 0;
}

typedef struct synth_scene_ctx {
    uint32_t width;
    uint32_t height;
    double gain;
    uint16_t black;
    uint16_t white;
    int32_t shift_x;
    int32_t shift_y;
    uint32_t seed;
} synth_scene_ctx_t;

static uint32_t lcg_next(uint32_t *state) {
    *state = (*state * 1664525u) + 1013904223u;
    return *state;
}

static void synth_row_gen(uint32_t y, uint32_t width, uint16_t *out_row, void *user_ctx) {
    synth_scene_ctx_t *sc = (synth_scene_ctx_t *)user_ctx;
    double span = (double)(sc->white - sc->black);
    uint32_t rng = sc->seed ^ (y * 2654435761u);

    for (uint32_t x = 0; x < width; ++x) {
        int32_t sx = (int32_t)x - sc->shift_x;
        int32_t sy = (int32_t)y - sc->shift_y;
        if (sx < 0) sx = 0;
        if (sx >= (int32_t)width) sx = (int32_t)width - 1;
        if (sy < 0) sy = 0;
        if (sy >= (int32_t)sc->height) sy = (int32_t)sc->height - 1;

        double nx = (double)sx / (double)(width > 1 ? width - 1 : 1);
        double ny = (double)sy / (double)(sc->height > 1 ? sc->height - 1 : 1);

        /*
         * Synthetic HDR scene spanning 8+ stops:
         *  - Top band: smooth exponential gradient from 0.002 to 3.2x ref white
         *  - Middle band: high-contrast textured checker + color patches (for alignment)
         *  - Bottom-right disk: bright specular sun at 3.5x ref white
         */
        double base_e;
        if (ny < 0.35) {
            base_e = 0.002 * pow(1600.0, nx);
        } else if (ny < 0.72) {
            int cx = (sx / 16) & 1;
            int cy = (sy / 16) & 1;
            base_e = ((cx ^ cy) ? 0.30 : 0.06) + 0.04 * sin((double)sx * 0.15) * cos((double)sy * 0.15);
        } else {
            double dx = nx - 0.75;
            double dy = ny - 0.85;
            if (dx * dx + dy * dy < 0.008) {
                base_e = 3.5;
            } else {
                base_e = 0.005 + 0.15 * nx;
            }
        }

        /* Bayer RGGB color tint */
        uint32_t c = ((y & 1u) << 1) | (x & 1u);
        double ch_mult = (c == 0) ? 1.05 : ((c == 3) ? 0.88 : 1.00);
        double signal = base_e * ch_mult * span * sc->gain;

        /* Mild deterministic read noise */
        int32_t n = (int32_t)(lcg_next(&rng) >> 29) - 4;
        double adu = (double)sc->black + signal + (double)n;
        if (adu < 0.0) adu = 0.0;
        if (adu > (double)sc->white) adu = (double)sc->white;
        out_row[x] = (uint16_t)(adu + 0.5);
    }
}

static int cmd_gen_synth(int argc, char **argv) {
    const char *prefix = "synth_s9";
    uint16_t bits = 14;
    uint32_t width = 256;
    uint32_t height = 160;
    double evs[S9_MAX_BRACKET_FRAMES] = {-2.0, 0.0, 2.0};
    size_t ev_count = 3;
    int32_t shift_x = 0, shift_y = 0;

    for (int i = 0; i < argc; ++i) {
        if (strcmp(argv[i], "--out-prefix") == 0 && i + 1 < argc) {
            prefix = argv[++i];
        } else if (strcmp(argv[i], "--bits") == 0 && i + 1 < argc) {
            bits = (uint16_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--width") == 0 && i + 1 < argc) {
            width = (uint32_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--height") == 0 && i + 1 < argc) {
            height = (uint32_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--ev") == 0 && i + 1 < argc) {
            if (parse_csv_doubles(argv[++i], evs, S9_MAX_BRACKET_FRAMES, &ev_count) != 0) {
                fprintf(stderr, "error: invalid --ev list\n");
                return 1;
            }
        } else if (strcmp(argv[i], "--shift") == 0 && i + 1 < argc) {
            s9_align_offset_t tmp[1];
            size_t cnt = 0;
            if (parse_csv_shifts(argv[++i], tmp, 1, &cnt) != 0) {
                fprintf(stderr, "error: invalid --shift dx:dy\n");
                return 1;
            }
            shift_x = s9_align_snap_even(tmp[0].dx);
            shift_y = s9_align_snap_even(tmp[0].dy);
        } else {
            fprintf(stderr, "error: unknown option '%s'\n", argv[i]);
            return 1;
        }
    }

    if ((bits != 12 && bits != 14) || width < 16 || height < 16 || (width & 1u) || (height & 1u)) {
        fprintf(stderr, "error: bits must be 12 or 14, width/height must be even >= 16\n");
        return 1;
    }

    uint16_t bl = (bits == 12) ? (uint16_t)S9_IMX410_BLACK_LEVEL_12BIT : (uint16_t)S9_IMX410_BLACK_LEVEL_14BIT;
    uint16_t wl = (bits == 12) ? (uint16_t)S9_IMX410_WHITE_LEVEL_12BIT : (uint16_t)S9_IMX410_WHITE_LEVEL_14BIT;

    for (size_t k = 0; k < ev_count; ++k) {
        char path[512];
        snprintf(path, sizeof(path), "%s_ev%+.1f.rw2", prefix, evs[k]);
        s9_io_t io;
        if (s9_io_stdio_open_write(path, &io) != S9_OK) {
            fprintf(stderr, "error: cannot create '%s'\n", path);
            return 1;
        }

        s9_rw2_info_t meta;
        memset(&meta, 0, sizeof(meta));
        meta.raw_width = width;
        meta.raw_height = height;
        meta.bits_per_sample = bits;
        meta.packing = (bits == 12) ? S9_RAW_PACK_12LE : S9_RAW_PACK_14LE;
        meta.cfa = S9_CFA_RGGB;
        meta.orientation = 1;
        for (int c = 0; c < 4; ++c) meta.black_level[c] = bl;
        meta.has_black_level_tag = true;
        meta.white_level = wl;
        meta.has_white_level_tag = true;
        meta.wb_levels[0] = 524;
        meta.wb_levels[1] = 256;
        meta.wb_levels[2] = 408;
        meta.has_wb = true;
        meta.exposure_time_sec = 0.01 * pow(2.0, evs[k]);
        meta.has_exposure_time = true;
        meta.f_number = 2.8;
        meta.has_f_number = true;
        meta.iso = 100;
        meta.has_iso = true;
        meta.exposure_bias_ev = evs[k];
        meta.has_exposure_bias = true;

        synth_scene_ctx_t sc;
        sc.width = width;
        sc.height = height;
        sc.gain = pow(2.0, evs[k]);
        sc.black = bl;
        sc.white = wl;
        sc.shift_x = (fabs(evs[k]) > 1e-6) ? shift_x : 0;
        sc.shift_y = (fabs(evs[k]) > 1e-6) ? shift_y : 0;
        sc.seed = 0x12345u + (uint32_t)k * 9973u;

        int rc = s9_rw2_write_synthetic(&io, NULL, &meta, synth_row_gen, &sc);
        s9_io_close(&io);
        if (rc != S9_OK) {
            fprintf(stderr, "error: failed writing '%s': %s\n", path, s9_status_str((s9_status_t)rc));
            return 1;
        }
        printf("Generated %s (%ux%u, %u-bit, EV %+.1f, shift %+d:%+d)\n",
               path, width, height, bits, evs[k], sc.shift_x, sc.shift_y);
    }
    return 0;
}

static bool ends_with_ci(const char *s, const char *suffix) {
    size_t ls = strlen(s);
    size_t lf = strlen(suffix);
    if (lf > ls) return false;
    const char *p = s + (ls - lf);
    for (size_t i = 0; i < lf; ++i) {
        char a = p[i];
        char b = suffix[i];
        if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
        if (b >= 'A' && b <= 'Z') b = (char)(b - 'A' + 'a');
        if (a != b) return false;
    }
    return true;
}

static int cmd_fuse(int argc, char **argv) {
    const char *out_path = NULL;
    const char *in_paths[S9_MAX_BRACKET_FRAMES];
    size_t in_count = 0;

    double manual_ev[S9_MAX_BRACKET_FRAMES];
    size_t ev_count = 0;
    bool has_manual_ev = false;

    s9_align_offset_t gyro_hints[S9_MAX_BRACKET_FRAMES];
    size_t shift_count = 0;
    bool has_shifts = false;

    bool mem_report = false;
    bool explicit_format = false;

    s9_fuse_config_t cfg;
    s9_fuse_config_default(&cfg);

    for (int i = 0; i < argc; ++i) {
        if (strcmp(argv[i], "-o") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--format") == 0 && i + 1 < argc) {
            const char *f = argv[++i];
            if (strcmp(f, "rw2") == 0 || strcmp(f, "RW2") == 0) {
                cfg.output_format = S9_OUT_RW2_V8;
            } else if (strcmp(f, "dng") == 0 || strcmp(f, "DNG") == 0) {
                cfg.output_format = S9_OUT_DNG_16;
            } else {
                fprintf(stderr, "error: unknown --format '%s' (expected rw2 or dng)\n", f);
                return 1;
            }
            explicit_format = true;
        } else if (strcmp(argv[i], "--ev") == 0 && i + 1 < argc) {
            if (parse_csv_doubles(argv[++i], manual_ev, S9_MAX_BRACKET_FRAMES, &ev_count) != 0) {
                fprintf(stderr, "error: invalid --ev values\n");
                return 1;
            }
            has_manual_ev = true;
        } else if (strcmp(argv[i], "--ref") == 0 && i + 1 < argc) {
            cfg.ref_index = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--align") == 0 && i + 1 < argc) {
            const char *m = argv[++i];
            if (strcmp(m, "none") == 0) cfg.align.mode = S9_ALIGN_NONE;
            else if (strcmp(m, "block") == 0) cfg.align.mode = S9_ALIGN_BLOCK_MATCH;
            else if (strcmp(m, "gyro") == 0) cfg.align.mode = S9_ALIGN_GYRO_HINT;
            else {
                fprintf(stderr, "error: unknown --align mode '%s'\n", m);
                return 1;
            }
        } else if (strcmp(argv[i], "--max-shift") == 0 && i + 1 < argc) {
            cfg.align.max_shift_px = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--shifts") == 0 && i + 1 < argc) {
            if (parse_csv_shifts(argv[++i], gyro_hints, S9_MAX_BRACKET_FRAMES, &shift_count) != 0) {
                fprintf(stderr, "error: invalid --shifts list (expected dx:dy,...)\n");
                return 1;
            }
            has_shifts = true;
        } else if (strcmp(argv[i], "--deghost") == 0 && i + 1 < argc) {
            cfg.deghost_strength = (float)atof(argv[++i]);
        } else if (strcmp(argv[i], "--tonemap") == 0 && i + 1 < argc) {
            const char *tm = argv[++i];
            if (strcmp(tm, "rolloff") == 0) cfg.rw2_tonemap = S9_TM_HIGHLIGHT_ROLLOFF;
            else if (strcmp(tm, "linear") == 0) cfg.rw2_tonemap = S9_TM_LINEAR_SCALE;
            else {
                fprintf(stderr, "error: unknown --tonemap '%s' (expected rolloff or linear)\n", tm);
                return 1;
            }
        } else if (strcmp(argv[i], "--shoulder") == 0 && i + 1 < argc) {
            cfg.rw2_shoulder = (float)atof(argv[++i]);
        } else if (strcmp(argv[i], "--sat-start") == 0 && i + 1 < argc) {
            cfg.sat_start = (float)atof(argv[++i]);
        } else if (strcmp(argv[i], "--sat-end") == 0 && i + 1 < argc) {
            cfg.sat_end = (float)atof(argv[++i]);
        } else if (strcmp(argv[i], "--band-rows") == 0 && i + 1 < argc) {
            cfg.band_rows = (uint32_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--mem-report") == 0) {
            mem_report = true;
        } else if (argv[i][0] == '-') {
            fprintf(stderr, "error: unknown option '%s'\n", argv[i]);
            return 1;
        } else {
            if (in_count >= S9_MAX_BRACKET_FRAMES) {
                fprintf(stderr, "error: maximum %u input frames supported\n", S9_MAX_BRACKET_FRAMES);
                return 1;
            }
            in_paths[in_count++] = argv[i];
        }
    }

    if (!out_path || in_count == 0) {
        fprintf(stderr, "error: -o <out.rw2|out.dng> and at least one input RW2 file are required\n");
        return 1;
    }
    if (!explicit_format) {
        if (ends_with_ci(out_path, ".rw2")) {
            cfg.output_format = S9_OUT_RW2_V8;
        } else {
            cfg.output_format = S9_OUT_DNG_16;
        }
    }
    if (has_manual_ev) {
        if (ev_count != in_count) {
            fprintf(stderr, "error: --ev count (%zu) must match input frame count (%zu)\n", ev_count, in_count);
            return 1;
        }
        cfg.manual_ev = manual_ev;
    }
    if (cfg.align.mode == S9_ALIGN_GYRO_HINT) {
        if (!has_shifts || shift_count != in_count) {
            fprintf(stderr, "error: --align gyro requires --shifts matching input frame count\n");
            return 1;
        }
        cfg.align.gyro_hints = gyro_hints;
    }

    /* P1 safety guard: reject -o pointing to any input file BEFORE opening anything for write */
    for (size_t i = 0; i < in_count; ++i) {
        if (cli_same_physical_file(out_path, in_paths[i])) {
            fprintf(stderr, "error: output path '%s' refers to the same file as input #%zu ('%s')\n",
                    out_path, i, in_paths[i]);
            return 1;
        }
    }

    size_t out_len = strlen(out_path);
    if (out_len == 0u || out_len + 16u > 1024u) {
        fprintf(stderr, "error: output path too long\n");
        return 1;
    }
    char tmp_out_path[1024];
    snprintf(tmp_out_path, sizeof(tmp_out_path), "%s.s9hdr.tmp", out_path);
    for (size_t i = 0; i < in_count; ++i) {
        if (cli_same_physical_file(tmp_out_path, in_paths[i])) {
            fprintf(stderr, "error: temporary output path '%s' collides with input #%zu\n", tmp_out_path, i);
            return 1;
        }
    }

    s9_io_t in_ios[S9_MAX_BRACKET_FRAMES];
    memset(in_ios, 0, sizeof(in_ios));
    for (size_t i = 0; i < in_count; ++i) {
        if (s9_io_stdio_open_read(in_paths[i], &in_ios[i]) != S9_OK) {
            fprintf(stderr, "error: cannot open input '%s'\n", in_paths[i]);
            for (size_t j = 0; j < i; ++j) s9_io_close(&in_ios[j]);
            return 1;
        }
    }

    s9_io_t out_io;
    if (s9_io_stdio_open_write(tmp_out_path, &out_io) != S9_OK) {
        fprintf(stderr, "error: cannot create temporary output '%s'\n", tmp_out_path);
        for (size_t i = 0; i < in_count; ++i) s9_io_close(&in_ios[i]);
        return 1;
    }

    s9_alloc_tracker_t tracker;
    s9_alloc_t tracked_alloc;
    s9_alloc_tracker_init(&tracker, s9_alloc_default(), &tracked_alloc);

    if (ends_with_ci(out_path, ".jpg") || ends_with_ci(out_path, ".jpeg")) {
        if (in_count != 3u) {
            fprintf(stderr, "error: JPEG Mertens fusion requires 3 input JPEGs (0EV, -EV, +EV)\n");
            s9_io_close(&out_io);
            (void)remove(tmp_out_path);
            for (size_t i = 0; i < in_count; ++i) s9_io_close(&in_ios[i]);
            return 1;
        }
        s9_jpeg_fuse_cfg_t jcfg;
        s9_jpeg_fuse_cfg_default(&jcfg);
        jcfg.deghost_strength = cfg.deghost_strength;
        jcfg.auto_align = (cfg.align.mode != S9_ALIGN_NONE);
        if (has_shifts && shift_count >= 3u) {
            jcfg.shifts_opt = gyro_hints;
        }
        s9_jpeg_fuse_stats_t jst;
        int rc = s9_jpeg_fuse_streams(in_ios, &out_io, &jcfg, &tracked_alloc, &jst);
        int close_rc = s9_io_close(&out_io);
        for (size_t i = 0; i < in_count; ++i) s9_io_close(&in_ios[i]);
        if (rc != S9_OK || close_rc != 0) {
            (void)remove(tmp_out_path);
            fprintf(stderr, "error: JPEG HDR fuse failed: %s\n", s9_status_str((s9_status_t)rc));
            return 1;
        }
        if (cli_atomic_replace_file(tmp_out_path, out_path) != 0) {
            (void)remove(tmp_out_path);
            fprintf(stderr, "error: failed to commit output '%s'\n", out_path);
            return 1;
        }
        printf("HDR LUT-JPEG written: %s (%u x %u, Mertens Pyramid + MPF=%u B + Thumb=%u B)\n",
               out_path, jst.width, jst.height, jst.mpf_preview_bytes, jst.thumb_bytes);
        printf("  Shifts: (%+d,%+d), (%+d,%+d), (%+d,%+d)\n",
               jst.shifts[0].dx, jst.shifts[0].dy,
               jst.shifts[1].dx, jst.shifts[1].dy,
               jst.shifts[2].dx, jst.shifts[2].dy);
        if (mem_report) {
            printf("Heap memory:     peak=%zu bytes (%.2f KiB), active_after=%zu bytes, allocs=%zu\n",
                   tracker.peak_bytes, (double)tracker.peak_bytes / 1024.0,
                   tracker.current_bytes, tracker.total_allocs);
        }
        return 0;
    }

    s9_fuse_stats_t stats;
    int rc = s9_hdr_fuse_streams(in_ios, in_count, &out_io, &cfg, &tracked_alloc, &stats);

    int close_rc = s9_io_close(&out_io);
    for (size_t i = 0; i < in_count; ++i) {
        s9_io_close(&in_ios[i]);
    }

    if (rc != S9_OK || close_rc != 0) {
        (void)remove(tmp_out_path);
        fprintf(stderr, "error: HDR fusion failed: %s (%d)\n", s9_status_str((s9_status_t)rc), rc);
        if (rc == S9_ERR_UNSUPPORTED_FORMAT) {
            fprintf(stderr, "hint: run 's9hdr inspect <file.rw2>' to check RawFormat (0x002D). "
                            "Phase 2 will add verified Panasonic V6/V8 real-sample decoders.\n");
        }
        return 1;
    }

    if (cli_atomic_replace_file(tmp_out_path, out_path) != 0) {
        (void)remove(tmp_out_path);
        fprintf(stderr, "error: failed to commit output '%s'\n", out_path);
        return 1;
    }

    if (stats.output_format == S9_OUT_RW2_V8) {
        printf("HDR RW2 written: %s (%u x %u, Panasonic V8 14-bit lossless, S9 LUT-ready)\n",
               out_path, stats.width, stats.height);
    } else {
        printf("HDR DNG written: %s (%u x %u, 16-bit linear Bayer CFA)\n",
               out_path, stats.width, stats.height);
    }
    printf("Reference frame: #%zu (%s)\n", stats.ref_index, in_paths[stats.ref_index]);
    for (size_t i = 0; i < stats.frame_count; ++i) {
        printf("  Frame #%zu: EV=%+.2f (ratio=%.3fx)  shift=(%+d, %+d) conf=%.2f  [%s]\n",
               i, stats.ev_offsets[i], stats.exposure_ratios[i],
               stats.offsets[i].dx, stats.offsets[i].dy, stats.offsets[i].confidence,
               in_paths[i]);
    }
    printf("BaselineExposure: %+.3f EV  |  Output range: [%u..%u]  |  All-clipped: %llu  |  Deghosted: %llu\n",
           stats.baseline_exposure_ev, stats.out_min, stats.out_max,
           (unsigned long long)stats.all_clipped_pixels,
           (unsigned long long)stats.deghosted_pixels);
    if (mem_report) {
        printf("Heap memory:     peak=%zu bytes (%.2f KiB), active_after=%zu bytes, allocs=%zu\n",
               tracker.peak_bytes, (double)tracker.peak_bytes / 1024.0,
               tracker.current_bytes, tracker.total_allocs);
    }
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        print_usage();
        return 1;
    }
    if (strcmp(argv[1], "inspect") == 0) {
        if (argc != 3) {
            fprintf(stderr, "usage: s9hdr inspect <file.rw2>\n");
            return 1;
        }
        return cmd_inspect(argv[2]);
    }
    if (strcmp(argv[1], "fuse") == 0) {
        return cmd_fuse(argc - 2, argv + 2);
    }
    if (strcmp(argv[1], "gen-synth") == 0) {
        return cmd_gen_synth(argc - 2, argv + 2);
    }
    if (strcmp(argv[1], "-h") == 0 || strcmp(argv[1], "--help") == 0) {
        print_usage();
        return 0;
    }
    fprintf(stderr, "error: unknown command '%s'\n", argv[1]);
    print_usage();
    return 1;
}
