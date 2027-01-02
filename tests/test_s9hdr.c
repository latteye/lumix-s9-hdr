#include "s9hdr/s9hdr.h"
#include "s9_venus_fw0210.h"
#include "s9_venus_io.h"
#include "s9_gyro_reader.h"
#include "s9_hdr_menu.h"
#include "s9_crazy_lut.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if defined(_WIN32)
#include <windows.h>
#include <process.h>
#endif

static int g_failures = 0;

#define CHECK(cond, msg)                                                              \
    do {                                                                              \
        if (!(cond)) {                                                                \
            fprintf(stderr, "  FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));       \
            g_failures++;                                                             \
            return;                                                                   \
        }                                                                             \
    } while (0)

static uint16_t rd16le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd32le(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

/* ---------------- Strict DNG 1.4 Structural Validator ---------------- */

typedef struct dng_parsed_check {
    uint32_t width;
    uint32_t height;
    uint32_t bits;
    uint32_t photometric;
    uint32_t strip_offset;
    uint32_t strip_bytes;
    uint32_t white_level;
    double baseline_ev;
    uint32_t required_mask;
} dng_parsed_check_t;

static bool validate_dng_buffer(const uint8_t *buf, size_t size,
                                uint32_t expected_w, uint32_t expected_h,
                                dng_parsed_check_t *out) {
    if (!buf || size < 64) return false;
    if (buf[0] != 'I' || buf[1] != 'I' || rd16le(buf + 2) != 0x002Au) return false;
    uint32_t ifd0 = rd32le(buf + 4);
    if ((size_t)ifd0 + 2 > size) return false;
    uint16_t count = rd16le(buf + ifd0);
    if (count < 25 || (size_t)ifd0 + 2 + (size_t)count * 12 + 4 > size) return false;

    memset(out, 0, sizeof(*out));
    uint32_t prev_tag = 0;
    bool has_prev = false;

    for (uint16_t i = 0; i < count; ++i) {
        const uint8_t *e = buf + ifd0 + 2 + (size_t)i * 12;
        uint16_t tag = rd16le(e);
        uint16_t type = rd16le(e + 2);
        uint32_t cnt = rd32le(e + 4);
        uint32_t val = rd32le(e + 8);

        /* TIFF 6.0 requires strictly ascending tag IDs in every IFD */
        if (has_prev && tag <= prev_tag) {
            fprintf(stderr, "  DNG error: non-ascending IFD0 tag 0x%04X after 0x%04X\n", tag, prev_tag);
            return false;
        }
        prev_tag = tag;
        has_prev = true;

        switch (tag) {
            case 0x0100: out->width = val; out->required_mask |= (1u << 0); break;
            case 0x0101: out->height = val; out->required_mask |= (1u << 1); break;
            case 0x0102: out->bits = rd16le(e + 8); out->required_mask |= (1u << 2); break;
            case 0x0103: if (rd16le(e + 8) != 1u) return false; out->required_mask |= (1u << 3); break;
            case 0x0106: out->photometric = rd16le(e + 8); out->required_mask |= (1u << 4); break;
            case 0x0111: out->strip_offset = val; out->required_mask |= (1u << 5); break;
            case 0x0117: out->strip_bytes = val; out->required_mask |= (1u << 6); break;
            case 0x828D: if (cnt != 2) return false; out->required_mask |= (1u << 7); break;
            case 0x828E: if (cnt != 4) return false; out->required_mask |= (1u << 8); break;
            case 0xC612:
                if (e[8] != 1 || e[9] != 4 || e[10] != 0 || e[11] != 0) return false;
                out->required_mask |= (1u << 9);
                break;
            case 0xC61A: if (cnt != 4) return false; out->required_mask |= (1u << 10); break;
            case 0xC61D: out->white_level = val; out->required_mask |= (1u << 11); break;
            case 0xC621: if (cnt != 9 || type != 10) return false; out->required_mask |= (1u << 12); break;
            case 0xC622: if (cnt != 9 || type != 10) return false; out->required_mask |= (1u << 13); break;
            case 0xC628: if (cnt != 3 || type != 5) return false; out->required_mask |= (1u << 14); break;
            case 0xC62A: {
                if (type != 10 || (size_t)val + 8 > size) return false;
                int32_t num = (int32_t)rd32le(buf + val);
                int32_t den = (int32_t)rd32le(buf + val + 4);
                if (den == 0) return false;
                out->baseline_ev = (double)num / (double)den;
                out->required_mask |= (1u << 15);
                break;
            }
            case 0xC65A: out->required_mask |= (1u << 16); break;
            case 0xC65B: out->required_mask |= (1u << 17); break;
            case 0xC68D: if (cnt != 4) return false; out->required_mask |= (1u << 18); break;
            case 0x8769: {
                /* Verify ExifIFD is also valid & strictly ascending */
                if ((size_t)val + 2 > size) return false;
                uint16_t ec = rd16le(buf + val);
                if ((size_t)val + 2 + (size_t)ec * 12 + 4 > size) return false;
                uint32_t ep = 0;
                for (uint16_t j = 0; j < ec; ++j) {
                    uint16_t et = rd16le(buf + val + 2 + (size_t)j * 12);
                    if (j > 0 && et <= ep) return false;
                    ep = et;
                }
                break;
            }
            default:
                break;
        }
    }

    uint32_t expect_mask = (1u << 19) - 1u;
    if (out->required_mask != expect_mask) return false;
    if (out->width != expected_w || out->height != expected_h) return false;
    if (out->bits != 16u || out->photometric != 32803u || out->white_level != 65535u) return false;
    if (out->strip_bytes != expected_w * expected_h * 2u) return false;
    if ((size_t)out->strip_offset + (size_t)out->strip_bytes != size) return false;
    return true;
}

/* ---------------- Test 1: RW2 12/14/16-bit Round-Trip ---------------- */

typedef struct pattern_ctx {
    uint16_t max_val;
} pattern_ctx_t;

static void pattern_row_gen(uint32_t y, uint32_t width, uint16_t *out_row, void *user_ctx) {
    pattern_ctx_t *pc = (pattern_ctx_t *)user_ctx;
    for (uint32_t x = 0; x < width; ++x) {
        uint32_t v = (x * 73u + y * 197u + (x ^ y) * 13u) & (uint32_t)pc->max_val;
        out_row[x] = (uint16_t)v;
    }
}

static void test_rw2_pack_unpack_roundtrip(void) {
    printf("[TEST] RW2 12/14/16-bit packed round-trip + active crop...\n");
    const s9_raw_packing_t modes[] = {
        S9_RAW_PACK_12LE, S9_RAW_PACK_14LE, S9_RAW_PACK_16LE
    };
    const uint16_t bit_depths[] = {12, 14, 14};

    for (size_t m = 0; m < 3; ++m) {
        s9_rw2_info_t meta;
        memset(&meta, 0, sizeof(meta));
        /* Non-multiple-of-4 width + real DC-S9-like 4px border crop */
        meta.raw_width = 74;
        meta.raw_height = 28;
        meta.crop_left = 4;
        meta.crop_top = 4;
        meta.crop_right = 70;
        meta.crop_bottom = 24;
        meta.bits_per_sample = bit_depths[m];
        meta.packing = modes[m];
        meta.cfa = S9_CFA_RGGB;
        meta.orientation = 6;
        uint16_t bl = (bit_depths[m] == 12) ? 128 : 512;
        uint16_t wl = (bit_depths[m] == 12) ? 4095 : 16319;
        for (int c = 0; c < 4; ++c) meta.black_level[c] = bl;
        meta.has_black_level_tag = true;
        meta.white_level = wl;
        meta.has_white_level_tag = true;
        meta.wb_levels[0] = 520; meta.wb_levels[1] = 256; meta.wb_levels[2] = 412;
        meta.has_wb = true;
        meta.exposure_time_sec = 0.005;
        meta.has_exposure_time = true;
        meta.f_number = 4.0;
        meta.has_f_number = true;
        meta.iso = 200;
        meta.has_iso = true;
        meta.exposure_bias_ev = -1.5;
        meta.has_exposure_bias = true;

        s9_mem_io_state_t mem;
        s9_io_t io;
        CHECK(s9_io_mem_open_write(&mem, NULL, 4096, &io) == S9_OK, "mem open write");

        pattern_ctx_t pc;
        pc.max_val = (uint16_t)((1u << bit_depths[m]) - 1u);
        CHECK(s9_rw2_write_synthetic(&io, NULL, &meta, pattern_row_gen, &pc) == S9_OK, "write synthetic rw2");

        s9_io_t rio;
        s9_mem_io_state_t rmem;
        CHECK(s9_io_mem_open_read(&rmem, mem.data, mem.size, &rio) == S9_OK, "mem open read");

        s9_rw2_reader_t reader;
        CHECK(s9_rw2_open(&reader, &rio, NULL) == S9_OK, "rw2 open");
        CHECK(reader.info.magic == 0x0055u, "rw2 magic 0x0055");
        CHECK(strcmp(reader.info.make, "Panasonic") == 0, "rw2 make == Panasonic");
        CHECK(strcmp(reader.info.model, "DC-S9") == 0, "rw2 model == DC-S9");
        CHECK(reader.info.active_width == 66u && reader.info.active_height == 20u, "active crop size");
        CHECK(reader.info.bits_per_sample == bit_depths[m], "bits per sample");
        CHECK(reader.info.black_level[0] == bl && reader.info.white_level == wl, "black/white level");
        CHECK(reader.info.has_exposure_time && fabs(reader.info.exposure_time_sec - 0.005) < 1e-5, "exif exposure");
        CHECK(reader.info.has_iso && reader.info.iso == 200u, "exif iso");
        CHECK(reader.info.has_exposure_bias && fabs(reader.info.exposure_bias_ev - (-1.5)) < 1e-3, "exif bias");

        uint16_t got[66];
        uint16_t expected_full[74];
        for (uint32_t y = 0; y < 20u; ++y) {
            CHECK(s9_rw2_read_row(&reader, y, got) == S9_OK, "read row");
            pattern_row_gen(y + 4u, 74u, expected_full, &pc);
            for (uint32_t x = 0; x < 66u; ++x) {
                CHECK(got[x] == expected_full[x + 4u], "pixel bit-exact match");
            }
        }

        s9_rw2_close(&reader);
        s9_io_mem_destroy(&mem);
    }

    /* Also verify BE 12-bit and 14-bit row pack/unpack symmetry */
    uint16_t src12[15], dst12[15];
    uint8_t packed[32];
    for (uint32_t i = 0; i < 15; ++i) src12[i] = (uint16_t)((i * 271u + 17u) & 0x0FFFu);
    CHECK(s9_rw2_pack_row(src12, 15, S9_RAW_PACK_12BE, packed, sizeof(packed)) == S9_OK, "pack 12be");
    /* Verify directly via manual MSB decode */
    for (uint32_t i = 0; i < 15; ++i) {
        uint32_t b = (i >> 1) * 3u;
        dst12[i] = ((i & 1u) == 0u)
                       ? (uint16_t)(((uint16_t)packed[b] << 4) | (packed[b + 1] >> 4))
                       : (uint16_t)((((uint16_t)packed[b + 1] & 0x0Fu) << 8) | packed[b + 2]);
        CHECK(dst12[i] == src12[i], "12be exact match");
    }
}

/* ---------------- Test 2: HDR Dynamic Range, SNR & Zero Overflow ---------------- */

typedef struct dr_scene_ctx {
    double gain;
    uint16_t black;
    uint16_t white;
    uint32_t noise_amp;
    uint32_t seed;
} dr_scene_ctx_t;

/*
 * 4 vertical quadrants (width=64, height=32):
 *   x in [0..15]:  Deep shadow   (E = 0.008 * span_ref) + read noise
 *   x in [16..31]: Midtone       (E = 0.250 * span_ref)
 *   x in [32..47]: Bright HDR    (E = 2.500 * span_ref -> clips 0 EV & +2 EV, clean in -2 EV)
 *   x in [48..63]: Extreme Sun   (E = 8.000 * span_ref -> clips ALL frames, must clamp to 65535)
 */
static double dr_zone_irradiance(uint32_t x) {
    if (x < 16u) return 0.008;
    if (x < 32u) return 0.250;
    if (x < 48u) return 2.500;
    return 8.000;
}

static void dr_scene_gen(uint32_t y, uint32_t width, uint16_t *out_row, void *user_ctx) {
    dr_scene_ctx_t *sc = (dr_scene_ctx_t *)user_ctx;
    double span = (double)(sc->white - sc->black);
    uint32_t rng = sc->seed ^ (y * 2654435761u);

    for (uint32_t x = 0; x < width; ++x) {
        double e = dr_zone_irradiance(x);
        double sig = e * span * sc->gain;
        double noise = 0.0;
        if (x < 16u && sc->noise_amp > 0) {
            rng = rng * 1664525u + 1013904223u;
            int32_t r = (int32_t)((rng >> 16) % (2u * sc->noise_amp + 1u)) - (int32_t)sc->noise_amp;
            noise = (double)r;
        }
        double adu = (double)sc->black + sig + noise;
        if (adu < 0.0) adu = 0.0;
        if (adu > (double)sc->white) adu = (double)sc->white;
        out_row[x] = (uint16_t)(adu + 0.5);
    }
}

static void run_hdr_dr_case(uint16_t bits) {
    const uint32_t w = 64, h = 32;
    const double evs[3] = {-2.0, 0.0, 2.0};
    uint16_t bl = (bits == 12) ? 128 : 512;
    uint16_t wl = (bits == 12) ? 4095 : 16319;
    uint32_t noise_amp = (bits == 12) ? 6 : 24;

    s9_mem_io_state_t in_mem[3];
    s9_io_t in_ios[3];
    for (int k = 0; k < 3; ++k) {
        s9_io_t wio;
        CHECK(s9_io_mem_open_write(&in_mem[k], NULL, 8192, &wio) == S9_OK, "open synth mem");

        s9_rw2_info_t meta;
        memset(&meta, 0, sizeof(meta));
        meta.raw_width = w;
        meta.raw_height = h;
        meta.bits_per_sample = bits;
        meta.packing = (bits == 12) ? S9_RAW_PACK_12LE : S9_RAW_PACK_14LE;
        meta.cfa = S9_CFA_RGGB;
        for (int c = 0; c < 4; ++c) meta.black_level[c] = bl;
        meta.has_black_level_tag = true;
        meta.white_level = wl;
        meta.has_white_level_tag = true;
        meta.exposure_time_sec = 0.01 * pow(2.0, evs[k]);
        meta.has_exposure_time = true;
        meta.f_number = 2.8;
        meta.has_f_number = true;
        meta.iso = 100;
        meta.has_iso = true;

        dr_scene_ctx_t sc;
        sc.gain = pow(2.0, evs[k]);
        sc.black = bl;
        sc.white = wl;
        sc.noise_amp = noise_amp;
        sc.seed = 0x9999u + (uint32_t)k * 31337u;
        CHECK(s9_rw2_write_synthetic(&wio, NULL, &meta, dr_scene_gen, &sc) == S9_OK, "write dr rw2");
        CHECK(s9_io_mem_open_read(&in_mem[k], in_mem[k].data, in_mem[k].size, &in_ios[k]) == S9_OK, "reopen read");
        /* Preserve ownership for cleanup */
        in_mem[k].owns_buffer = true;
    }

    s9_mem_io_state_t out_mem;
    s9_io_t out_io;
    CHECK(s9_io_mem_open_write(&out_mem, NULL, 16384, &out_io) == S9_OK, "open out dng mem");

    s9_fuse_config_t cfg;
    s9_fuse_config_default(&cfg);
    s9_fuse_stats_t stats;
    CHECK(s9_hdr_fuse_streams(in_ios, 3, &out_io, &cfg, NULL, &stats) == S9_OK, "hdr fuse streams");

    /* Verify EXIF auto-EV worked */
    CHECK(stats.ref_index == 1u, "auto ref index = 1 (0 EV)");
    CHECK(fabs(stats.ev_offsets[0] - (-2.0)) < 1e-3, "auto ev[0] == -2.0");
    CHECK(fabs(stats.ev_offsets[1] - 0.0) < 1e-3, "auto ev[1] == 0.0");
    CHECK(fabs(stats.ev_offsets[2] - 2.0) < 1e-3, "auto ev[2] == +2.0");
    CHECK(fabs(stats.baseline_exposure_ev - 2.0) < 1e-2, "baseline_exposure_ev == +2.0");
    CHECK(stats.all_clipped_pixels == (uint64_t)(16u * h), "exact all-clipped sun pixel count");

    /* Validate DNG binary structure */
    dng_parsed_check_t dchk;
    CHECK(validate_dng_buffer(out_mem.data, out_mem.size, w, h, &dchk), "strict DNG 1.4 validation");
    CHECK(fabs(dchk.baseline_ev - 2.0) < 1e-2, "DNG BaselineExposure tag == +2.0");

    /* Check radiometric values in each of the 4 quadrants (E_max = 4.0 * span_ref) */
    const uint8_t *pix_bytes = out_mem.data + dchk.strip_offset;
    double shadow_mse = 0.0, mid_err = 0.0, hi_err = 0.0;
    uint32_t shadow_n = 0, mid_n = 0, hi_n = 0;

    for (uint32_t y = 0; y < h; ++y) {
        for (uint32_t x = 0; x < w; ++x) {
            uint16_t v = rd16le(pix_bytes + ((size_t)y * w + x) * 2u);
            double expected = (dr_zone_irradiance(x) / 4.0) * 65535.0;
            if (x < 16u) {
                double d = (double)v - expected;
                shadow_mse += d * d;
                shadow_n++;
            } else if (x < 32u) {
                mid_err += fabs((double)v - expected);
                mid_n++;
            } else if (x < 48u) {
                hi_err += fabs((double)v - expected);
                hi_n++;
            } else {
                CHECK(v == 65535u, "all-clipped sun clamps cleanly to 65535 with zero overflow");
            }
        }
    }

    double shadow_rmse = sqrt(shadow_mse / (double)shadow_n);
    double single_0ev_shadow_rmse = ((double)noise_amp / sqrt(3.0)) * (65535.0 / (4.0 * (double)(wl - bl)));
    CHECK(shadow_rmse < single_0ev_shadow_rmse * 0.55, "shadow RMSE significantly improved via +2 EV frame");
    CHECK((mid_err / (double)mid_n) < 25.0, "midtone linear accuracy");
    CHECK((hi_err / (double)hi_n) < 40.0, "highlight (+2.5x) recovered cleanly from -2 EV frame");

    for (int k = 0; k < 3; ++k) s9_io_mem_destroy(&in_mem[k]);
    s9_io_mem_destroy(&out_mem);
}

static void test_hdr_fusion_14bit_and_12bit(void) {
    printf("[TEST] 14-bit & 12-bit HDR dynamic range, SNR gain, zero overflow & DNG validation...\n");
    run_hdr_dr_case(14);
    run_hdr_dr_case(12);
}

/* ---------------- Test 3: Block-Match & Gyro Alignment ---------------- */

typedef struct align_scene_ctx {
    uint32_t w;
    uint32_t h;
    double gain;
    int32_t shift_x;
    int32_t shift_y;
} align_scene_ctx_t;

static void align_scene_gen(uint32_t y, uint32_t width, uint16_t *out_row, void *user_ctx) {
    align_scene_ctx_t *sc = (align_scene_ctx_t *)user_ctx;
    double span = 16319.0 - 512.0;
    for (uint32_t x = 0; x < width; ++x) {
        int32_t sx = (int32_t)x - sc->shift_x;
        int32_t sy = (int32_t)y - sc->shift_y;
        if (sx < 0) sx = 0;
        if (sx >= (int32_t)width) sx = (int32_t)width - 1;
        if (sy < 0) sy = 0;
        if (sy >= (int32_t)sc->h) sy = (int32_t)sc->h - 1;

        /* Rich non-periodic texture so translation has a unique global SAD minimum */
        double e = 0.08;
        if (sx >= 30 && sx < 70 && sy >= 24 && sy < 60) e += 0.28;
        if (sx >= 56 && sx < 92 && sy >= 44 && sy < 80) e += 0.18;
        double dx = (double)sx - 44.0;
        double dy = (double)sy - 68.0;
        if (dx * dx + dy * dy < 160.0) e += 0.35;
        e += 0.05 * sin((double)sx * 0.23) * cos((double)sy * 0.19);

        double adu = 512.0 + e * span * sc->gain;
        if (adu > 16319.0) adu = 16319.0;
        out_row[x] = (uint16_t)(adu + 0.5);
    }
}

static void test_alignment_block_and_gyro(void) {
    printf("[TEST] Low-memory block-match alignment & gyro Bayer-even snapping...\n");
    const uint32_t w = 128, h = 96;
    const int32_t true_dx = 4;
    const int32_t true_dy = -2;

    s9_mem_io_state_t in_mem[2];
    s9_io_t in_ios[2];
    const double evs[2] = {0.0, -2.0};
    const int32_t sxs[2] = {0, true_dx};
    const int32_t sys[2] = {0, true_dy};

    for (int k = 0; k < 2; ++k) {
        s9_io_t wio;
        CHECK(s9_io_mem_open_write(&in_mem[k], NULL, 16384, &wio) == S9_OK, "mem write");
        s9_rw2_info_t meta;
        memset(&meta, 0, sizeof(meta));
        meta.raw_width = w;
        meta.raw_height = h;
        meta.bits_per_sample = 14;
        meta.packing = S9_RAW_PACK_14LE;
        meta.cfa = S9_CFA_RGGB;
        for (int c = 0; c < 4; ++c) meta.black_level[c] = 512;
        meta.has_black_level_tag = true;
        meta.white_level = 16319;
        meta.has_white_level_tag = true;

        align_scene_ctx_t sc = {w, h, pow(2.0, evs[k]), sxs[k], sys[k]};
        CHECK(s9_rw2_write_synthetic(&wio, NULL, &meta, align_scene_gen, &sc) == S9_OK, "write shifted rw2");
        CHECK(s9_io_mem_open_read(&in_mem[k], in_mem[k].data, in_mem[k].size, &in_ios[k]) == S9_OK, "open read");
        in_mem[k].owns_buffer = true;
    }

    s9_mem_io_state_t out_mem;
    s9_io_t out_io;
    CHECK(s9_io_mem_open_write(&out_mem, NULL, 32768, &out_io) == S9_OK, "out mem");

    s9_fuse_config_t cfg;
    s9_fuse_config_default(&cfg);
    cfg.manual_ev = evs;
    cfg.ref_index = 0;
    cfg.align.mode = S9_ALIGN_BLOCK_MATCH;
    cfg.align.max_shift_px = 16;

    s9_fuse_stats_t stats;
    CHECK(s9_hdr_fuse_streams(in_ios, 2, &out_io, &cfg, NULL, &stats) == S9_OK, "fuse with block align");
    /* Frame 1 was drawn shifted by (+4, -2), so sampling frame 1 at (x+4, y-2) aligns to frame 0 */
    CHECK(stats.offsets[1].dx == true_dx && stats.offsets[1].dy == true_dy, "block-match exact (+4, -2) recovery");
    CHECK((stats.offsets[1].dx & 1) == 0 && (stats.offsets[1].dy & 1) == 0, "Bayer-even offset");

    /* Fast-fuse RAW alignment (auto-enables align.fast_mode) recovers exact (+4, -2) */
    s9_io_mem_destroy(&out_mem);
    CHECK(s9_io_mem_open_write(&out_mem, NULL, 32768, &out_io) == S9_OK, "out mem fast align");
    cfg.fast_fuse = true;
    CHECK(s9_hdr_fuse_streams(in_ios, 2, &out_io, &cfg, NULL, &stats) == S9_OK, "fuse with fast_fuse block align");
    CHECK(stats.offsets[1].dx == true_dx && stats.offsets[1].dy == true_dy, "fast_fuse block-match exact (+4, -2) recovery");
    cfg.fast_fuse = false;

    /* Verify gyro hint snapping enforces even Bayer pitch */
    CHECK(s9_align_snap_even(5) == 6, "snap odd positive");
    CHECK(s9_align_snap_even(-3) == -4, "snap odd negative");
    CHECK(s9_align_snap_even(0) == 0, "snap zero");

    s9_io_mem_destroy(&out_mem);
    CHECK(s9_io_mem_open_write(&out_mem, NULL, 32768, &out_io) == S9_OK, "out mem gyro");
    s9_align_offset_t hints[2] = {{0, 0, 1.0f}, {5, -3, 0.9f}};
    cfg.align.mode = S9_ALIGN_GYRO_HINT;
    cfg.align.gyro_hints = hints;
    CHECK(s9_hdr_fuse_streams(in_ios, 2, &out_io, &cfg, NULL, &stats) == S9_OK, "fuse with gyro align");
    CHECK(stats.offsets[1].dx == 6 && stats.offsets[1].dy == -4, "gyro hint snapped to even Bayer pitch");

    for (int k = 0; k < 2; ++k) s9_io_mem_destroy(&in_mem[k]);
    s9_io_mem_destroy(&out_mem);
}

/* ---------------- Test 4: Peak Heap Memory Budget at Full S9 6016 Width ---------------- */

static void fullwidth_row_gen(uint32_t y, uint32_t width, uint16_t *out_row, void *user_ctx) {
    double gain = *(const double *)user_ctx;
    double span = 16319.0 - 512.0;
    for (uint32_t x = 0; x < width; ++x) {
        double e = 0.02 + 2.2 * ((double)x / (double)width);
        double adu = 512.0 + e * span * gain;
        if (adu > 16319.0) adu = 16319.0;
        out_row[x] = (uint16_t)(adu + 0.5);
    }
    (void)y;
}

static void test_peak_memory_full_s9_width(void) {
    printf("[TEST] Peak heap memory & zero-leak check at full DC-S9 6016-pixel width...\n");
    /*
     * Memory usage of row/band streaming is O(width) and independent of image height.
     * Testing 3-frame 6016 x 32 14-bit RW2 fusion + block alignment exercises exact
     * full-sensor row strides (10,528 B packed + 12,032 B unpacked per frame).
     */
    const uint32_t w = S9_IMX410_DEFAULT_WIDTH; /* 6016 */
    const uint32_t h = 32;
    const double evs[3] = {-2.0, 0.0, 2.0};

    s9_mem_io_state_t in_mem[3];
    s9_io_t in_ios[3];
    for (int k = 0; k < 3; ++k) {
        s9_io_t wio;
        CHECK(s9_io_mem_open_write(&in_mem[k], NULL, 400000, &wio) == S9_OK, "alloc test input");
        s9_rw2_info_t meta;
        memset(&meta, 0, sizeof(meta));
        meta.raw_width = w;
        meta.raw_height = h;
        meta.bits_per_sample = 14;
        meta.packing = S9_RAW_PACK_14LE;
        meta.cfa = S9_CFA_RGGB;
        for (int c = 0; c < 4; ++c) meta.black_level[c] = 512;
        meta.has_black_level_tag = true;
        meta.white_level = 16319;
        meta.has_white_level_tag = true;
        double gain = pow(2.0, evs[k]);
        CHECK(s9_rw2_write_synthetic(&wio, NULL, &meta, fullwidth_row_gen, &gain) == S9_OK, "write 6016w rw2");
        CHECK(s9_io_mem_open_read(&in_mem[k], in_mem[k].data, in_mem[k].size, &in_ios[k]) == S9_OK, "read 6016w");
        in_mem[k].owns_buffer = true;
    }

    /* Output stream uses untracked allocator so tracker measures ONLY the HDR engine heap */
    s9_mem_io_state_t out_mem;
    s9_io_t out_io;
    CHECK(s9_io_mem_open_write(&out_mem, s9_alloc_default(), 450000, &out_io) == S9_OK, "out 6016w");

    s9_alloc_tracker_t tracker;
    s9_alloc_t tracked_alloc;
    s9_alloc_tracker_init(&tracker, s9_alloc_default(), &tracked_alloc);

    s9_fuse_config_t cfg;
    s9_fuse_config_default(&cfg);
    cfg.manual_ev = evs;
    cfg.band_rows = 8;
    cfg.align.mode = S9_ALIGN_BLOCK_MATCH;
    cfg.align.max_shift_px = 16;

    s9_fuse_stats_t stats;
    CHECK(s9_hdr_fuse_streams(in_ios, 3, &out_io, &cfg, &tracked_alloc, &stats) == S9_OK, "fuse 6016w");

    printf("       -> 6016px 3-frame peak heap = %zu bytes (%.2f KiB), leaked = %zu bytes\n",
           tracker.peak_bytes, (double)tracker.peak_bytes / 1024.0, tracker.current_bytes);

    CHECK(tracker.current_bytes == 0u && tracker.active_allocs == 0u, "zero memory leaks");
    CHECK(tracker.peak_bytes < 512u * 1024u, "peak heap strictly under 512 KiB at full 6016 width");

    dng_parsed_check_t dchk;
    CHECK(validate_dng_buffer(out_mem.data, out_mem.size, w, h, &dchk), "6016w DNG valid");

    for (int k = 0; k < 3; ++k) s9_io_mem_destroy(&in_mem[k]);
    s9_io_mem_destroy(&out_mem);
}

/* ---------------- Test 5: Panasonic V8 (RawFormat=8) Streaming Decoder ---------------- */

typedef struct v8_bitwriter {
    uint8_t *buf;
    size_t cap;
    size_t pos;
    uint64_t acc;
    int nbits;
    uint32_t total_bits;
} v8_bitwriter_t;

static uint8_t v8_rev8(uint8_t b) {
    uint8_t r = 0;
    for (int i = 0; i < 8; ++i) {
        r = (uint8_t)((r << 1) | ((b >> i) & 1u));
    }
    return r;
}

static void v8_bw_put(v8_bitwriter_t *bw, uint32_t val, int len) {
    bw->acc = (bw->acc << len) | (uint64_t)(val & ((1u << len) - 1u));
    bw->nbits += len;
    bw->total_bits += (uint32_t)len;
    while (bw->nbits >= 8) {
        bw->nbits -= 8;
        uint8_t byte = (uint8_t)((bw->acc >> bw->nbits) & 0xFFu);
        if (bw->pos < bw->cap) bw->buf[bw->pos++] = v8_rev8(byte);
    }
}

static void v8_bw_flush(v8_bitwriter_t *bw) {
    if (bw->nbits > 0) {
        uint8_t byte = (uint8_t)((bw->acc << (8 - bw->nbits)) & 0xFFu);
        if (bw->pos < bw->cap) bw->buf[bw->pos++] = v8_rev8(byte);
        bw->nbits = 0;
    }
}

static void v8_put_diff(v8_bitwriter_t *bw, int32_t diff,
                        const uint16_t sym_len[17], const uint16_t sym_code[17]) {
    if (diff == 0) {
        v8_bw_put(bw, sym_code[0], sym_len[0]);
        return;
    }
    int32_t mag = (diff < 0) ? -diff : diff;
    int cat = 0;
    while (mag > 0) {
        cat++;
        mag >>= 1;
    }
    v8_bw_put(bw, sym_code[cat], sym_len[cat]);
    uint32_t bits = (diff < 0) ? (uint32_t)(diff + ((1 << cat) - 1)) : (uint32_t)diff;
    v8_bw_put(bw, bits, cat);
}

static void wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void test_rw2_v8_streaming_decoder(void) {
    printf("[TEST] Panasonic V8 (RawFormat=8) 2-strip streaming decode, crop & rewind...\n");
    /* Exact DC-S9 FW 0210 tag 0x0040 Huffman table */
    static const uint16_t sym_len[17]  = {6, 7, 6, 5, 4, 3, 3, 2, 3, 3, 4, 5, 6, 8, 8, 12, 12};
    static const uint16_t sym_code[17] = {62, 126, 61, 28, 12, 4, 2, 0, 3, 5, 13, 29, 60, 254, 255, 4094, 4095};

    const uint32_t w = 32, h = 12;
    const uint32_t sw[2] = {18, 14}; /* Asymmetric 2 horizontal strips like DC-S9 (3168 + 2848) */
    const uint32_t sx[2] = {0, 18};
    uint16_t truth[12 * 32];
    for (uint32_t y = 0; y < h; ++y) {
        for (uint32_t x = 0; x < w; ++x) {
            uint32_t base = 512u + ((x * 371u + y * 913u) % 15000u);
            truth[y * w + x] = (uint16_t)base;
        }
    }

    uint8_t strip_bytes[2][4096];
    uint32_t strip_nbits[2] = {0, 0};
    uint32_t strip_nbytes[2] = {0, 0};

    for (int s = 0; s < 2; ++s) {
        v8_bitwriter_t bw;
        memset(&bw, 0, sizeof(bw));
        bw.buf = strip_bytes[s];
        bw.cap = sizeof(strip_bytes[s]);
        uint16_t pred[4] = {0, 0, 0, 0};
        for (uint32_t y = 0; y < h; y += 2u) {
            uint16_t first_pred[4] = {0, 0, 0, 0};
            for (uint32_t bx = 0; bx < sw[s] / 2u; ++bx) {
                uint32_t x0 = sx[s] + bx * 2u;
                uint16_t vals[4] = {
                    truth[(y + 0u) * w + (x0 + 0u)],
                    truth[(y + 1u) * w + (x0 + 0u)],
                    truth[(y + 0u) * w + (x0 + 1u)],
                    truth[(y + 1u) * w + (x0 + 1u)]
                };
                for (int k = 0; k < 4; ++k) {
                    v8_put_diff(&bw, (int32_t)vals[k] - (int32_t)pred[k], sym_len, sym_code);
                    pred[k] = vals[k];
                }
                if (bx == 0) memcpy(first_pred, pred, sizeof(first_pred));
            }
            memcpy(pred, first_pred, sizeof(first_pred));
        }
        v8_bw_flush(&bw);
        strip_nbits[s] = bw.total_bits;
        strip_nbytes[s] = (uint32_t)bw.pos;
    }

    /* Assemble minimal Panasonic V8 RW2 buffer in memory */
    uint8_t file_buf[16384];
    memset(file_buf, 0, sizeof(file_buf));
    file_buf[0] = 'I';
    file_buf[1] = 'I';
    wr16(file_buf + 2, 0x0055u);
    wr32(file_buf + 4, 8u);

    const uint32_t off_huf  = 0x0200u; /* 70B */
    const uint32_t off_s44  = 0x0260u; /* 10B: cnt=2 + 2*u32 */
    const uint32_t off_s45  = 0x0280u; /* 10B */
    const uint32_t off_s46  = 0x02A0u; /* 10B */
    const uint32_t off_s47  = 0x02C0u; /* 6B: cnt=2 + 2*u16 */
    const uint32_t off_s48  = 0x02E0u; /* 6B */
    const uint32_t off_raw0 = 0x0400u;
    const uint32_t off_raw1 = (off_raw0 + strip_nbytes[0] + 15u) & ~15u;
    const uint32_t total_sz = off_raw1 + strip_nbytes[1];

    wr16(file_buf + off_huf, 17u);
    for (int i = 0; i < 17; ++i) {
        wr16(file_buf + off_huf + 2 + i * 4, sym_len[i]);
        wr16(file_buf + off_huf + 4 + i * 4, sym_code[i]);
    }
    wr16(file_buf + off_s44, 2u); wr32(file_buf + off_s44 + 2, off_raw0); wr32(file_buf + off_s44 + 6, off_raw1);
    wr16(file_buf + off_s45, 2u); wr32(file_buf + off_s45 + 2, sx[0]);    wr32(file_buf + off_s45 + 6, sx[1]);
    wr16(file_buf + off_s46, 2u); wr32(file_buf + off_s46 + 2, strip_nbits[0]); wr32(file_buf + off_s46 + 6, strip_nbits[1]);
    wr16(file_buf + off_s47, 2u); wr16(file_buf + off_s47 + 2, (uint16_t)sw[0]); wr16(file_buf + off_s47 + 4, (uint16_t)sw[1]);
    wr16(file_buf + off_s48, 2u); wr16(file_buf + off_s48 + 2, (uint16_t)h);     wr16(file_buf + off_s48 + 4, (uint16_t)h);
    memcpy(file_buf + off_raw0, strip_bytes[0], strip_nbytes[0]);
    memcpy(file_buf + off_raw1, strip_bytes[1], strip_nbytes[1]);

    /* Write IFD0 entries */
    struct { uint16_t tag, type; uint32_t cnt, val; } ents[] = {
        {0x0002, 3, 1, w},
        {0x0003, 3, 1, h},
        {0x0004, 3, 1, 2},     /* crop_top = 2 */
        {0x0005, 3, 1, 4},     /* crop_left = 4 */
        {0x0006, 3, 1, h - 2}, /* crop_bottom = 10 */
        {0x0007, 3, 1, w - 4}, /* crop_right = 28 */
        {0x0009, 3, 1, 1},     /* RGGB */
        {0x000A, 3, 1, 14},    /* 14-bit */
        {0x002D, 3, 1, 8},     /* RawFormat = 8 (V8) */
        {0x0040, 7, 70, off_huf},
        {0x0042, 3, 1, 2},     /* strips_h = 2 */
        {0x0043, 3, 1, 1},     /* strips_v = 1 */
        {0x0044, 7, 10, off_s44},
        {0x0045, 7, 10, off_s45},
        {0x0046, 7, 10, off_s46},
        {0x0047, 7, 6,  off_s47},
        {0x0048, 7, 6,  off_s48},
        {0x0118, 4, 1,  off_raw0}
    };
    uint16_t nent = (uint16_t)(sizeof(ents) / sizeof(ents[0]));
    wr16(file_buf + 8, nent);
    for (uint16_t i = 0; i < nent; ++i) {
        uint8_t *e = file_buf + 10 + i * 12;
        wr16(e + 0, ents[i].tag);
        wr16(e + 2, ents[i].type);
        wr32(e + 4, ents[i].cnt);
        wr32(e + 8, ents[i].val);
    }

    s9_mem_io_state_t mem;
    s9_io_t io;
    CHECK(s9_io_mem_open_read(&mem, file_buf, total_sz, &io) == S9_OK, "v8 mem open");

    s9_alloc_tracker_t tracker;
    s9_alloc_t tracked;
    s9_alloc_tracker_init(&tracker, s9_alloc_default(), &tracked);

    s9_rw2_reader_t reader;
    CHECK(s9_rw2_open(&reader, &io, &tracked) == S9_OK, "v8 reader open");
    CHECK(reader.info.packing == S9_RAW_PACK_PANA_V8, "v8 packing resolved");
    CHECK(reader.info.stripe_count == 2u, "v8 stripe count == 2");
    CHECK(reader.info.active_width == w - 8u && reader.info.active_height == h - 4u, "v8 active crop");

    uint16_t row[32];
    /* Pass 1: forward streaming */
    for (uint32_t ay = 0; ay < reader.info.active_height; ++ay) {
        CHECK(s9_rw2_read_row(&reader, ay, row) == S9_OK, "v8 read row forward");
        for (uint32_t ax = 0; ax < reader.info.active_width; ++ax) {
            CHECK(row[ax] == truth[(ay + 2u) * w + (ax + 4u)], "v8 pixel exact match");
        }
    }
    /* Pass 2: backward rewind seek (simulating align -> fuse re-read) */
    CHECK(s9_rw2_read_row(&reader, 1u, row) == S9_OK, "v8 read row after rewind");
    for (uint32_t ax = 0; ax < reader.info.active_width; ++ax) {
        CHECK(row[ax] == truth[3u * w + (ax + 4u)], "v8 pixel exact match after rewind");
    }

    s9_rw2_close(&reader);
    CHECK(tracker.current_bytes == 0u && tracker.active_allocs == 0u, "v8 zero leaks");
}

/* ---------------- Test 6: V8 RW2 Encoder Round-Trip, De-Ghosting & Chroma-Safe Highlight Rolloff ---------------- */

static uint32_t build_synth_v8_rw2_buf(uint8_t *file_buf, size_t cap,
                                       uint32_t w, uint32_t h,
                                       const uint16_t *pixels, double ev_bias) {
    static const uint16_t sym_len[17]  = {6, 7, 6, 5, 4, 3, 3, 2, 3, 3, 4, 5, 6, 8, 8, 12, 12};
    static const uint16_t sym_code[17] = {62, 126, 61, 28, 12, 4, 2, 0, 3, 5, 13, 29, 60, 254, 255, 4094, 4095};
    const uint32_t sw[2] = {w / 2u + 2u, w / 2u - 2u};
    const uint32_t sx[2] = {0u, w / 2u + 2u};

    uint8_t strip_bytes[2][16384];
    uint32_t strip_nbits[2] = {0, 0};
    uint32_t strip_nbytes[2] = {0, 0};

    for (int s = 0; s < 2; ++s) {
        v8_bitwriter_t bw;
        memset(&bw, 0, sizeof(bw));
        bw.buf = strip_bytes[s];
        bw.cap = sizeof(strip_bytes[s]);
        uint16_t pred[4] = {0, 0, 0, 0};
        for (uint32_t y = 0; y < h; y += 2u) {
            uint16_t first_pred[4] = {0, 0, 0, 0};
            for (uint32_t bx = 0; bx < sw[s] / 2u; ++bx) {
                uint32_t x0 = sx[s] + bx * 2u;
                uint16_t vals[4] = {
                    pixels[(y + 0u) * w + (x0 + 0u)],
                    pixels[(y + 1u) * w + (x0 + 0u)],
                    pixels[(y + 0u) * w + (x0 + 1u)],
                    pixels[(y + 1u) * w + (x0 + 1u)]
                };
                for (int k = 0; k < 4; ++k) {
                    v8_put_diff(&bw, (int32_t)vals[k] - (int32_t)pred[k], sym_len, sym_code);
                    pred[k] = vals[k];
                }
                if (bx == 0) memcpy(first_pred, pred, sizeof(first_pred));
            }
            memcpy(pred, first_pred, sizeof(first_pred));
        }
        v8_bw_flush(&bw);
        strip_nbits[s] = bw.total_bits;
        strip_nbytes[s] = (uint32_t)bw.pos;
    }

    memset(file_buf, 0, cap);
    file_buf[0] = 'I';
    file_buf[1] = 'I';
    wr16(file_buf + 2, 0x0055u);
    wr32(file_buf + 4, 8u);

    const uint32_t off_huf  = 0x0200u;
    const uint32_t off_s44  = 0x0260u;
    const uint32_t off_s45  = 0x0280u;
    const uint32_t off_s46  = 0x02A0u;
    const uint32_t off_s47  = 0x02C0u;
    const uint32_t off_s48  = 0x02E0u;
    const uint32_t off_sub64 = 0x0300u;
    const uint32_t off_raw0 = 0x0400u;
    const uint32_t off_raw1 = (off_raw0 + strip_nbytes[0] + 31u) & ~31u;
    const uint32_t total_sz = (off_raw1 + strip_nbytes[1] + 1023u) & ~1023u;
    if (total_sz > cap) return 0;

    wr16(file_buf + off_huf, 17u);
    for (int i = 0; i < 17; ++i) {
        wr16(file_buf + off_huf + 2 + i * 4, sym_len[i]);
        wr16(file_buf + off_huf + 4 + i * 4, sym_code[i]);
    }
    wr16(file_buf + off_s44, 2u); wr32(file_buf + off_s44 + 2, off_raw0); wr32(file_buf + off_s44 + 6, off_raw1);
    wr16(file_buf + off_s45, 2u); wr32(file_buf + off_s45 + 2, sx[0]);    wr32(file_buf + off_s45 + 6, sx[1]);
    wr16(file_buf + off_s46, 2u); wr32(file_buf + off_s46 + 2, strip_nbits[0]); wr32(file_buf + off_s46 + 6, strip_nbits[1]);
    wr16(file_buf + off_s47, 2u); wr16(file_buf + off_s47 + 2, (uint16_t)sw[0]); wr16(file_buf + off_s47 + 4, (uint16_t)sw[1]);
    wr16(file_buf + off_s48, 2u); wr16(file_buf + off_s48 + 2, (uint16_t)h);     wr16(file_buf + off_s48 + 4, (uint16_t)h);
    /* Panasonic sub-IFD 0x0064 with subtag 0x0122 storing exact total file size */
    wr16(file_buf + off_sub64, 1u);
    wr16(file_buf + off_sub64 + 2, 0x0122u);
    wr16(file_buf + off_sub64 + 4, 4u);
    wr32(file_buf + off_sub64 + 6, 1u);
    wr32(file_buf + off_sub64 + 10, total_sz);
    memcpy(file_buf + off_raw0, strip_bytes[0], strip_nbytes[0]);
    memcpy(file_buf + off_raw1, strip_bytes[1], strip_nbytes[1]);

    (void)ev_bias;
    struct { uint16_t tag, type; uint32_t cnt, val; } ents[] = {
        {0x0002, 3, 1, w},
        {0x0003, 3, 1, h},
        {0x0004, 3, 1, 2},     /* crop_top */
        {0x0005, 3, 1, 4},     /* crop_left */
        {0x0006, 3, 1, h - 2}, /* crop_bottom */
        {0x0007, 3, 1, w - 4}, /* crop_right */
        {0x0009, 3, 1, 1},     /* RGGB */
        {0x000A, 3, 1, 14},    /* 14-bit */
        {0x001C, 3, 1, 512},
        {0x001D, 3, 1, 512},
        {0x001E, 3, 1, 512},
        {0x002D, 3, 1, 8},
        {0x0040, 7, 70, off_huf},
        {0x0042, 3, 1, 2},
        {0x0043, 3, 1, 1},
        {0x0044, 7, 10, off_s44},
        {0x0045, 7, 10, off_s45},
        {0x0046, 7, 10, off_s46},
        {0x0047, 7, 6,  off_s47},
        {0x0048, 7, 6,  off_s48},
        {0x0064, 4, 1,  off_sub64},
        {0x0118, 4, 1,  off_raw0}
    };
    uint16_t nent = (uint16_t)(sizeof(ents) / sizeof(ents[0]));
    wr16(file_buf + 8, nent);
    for (uint16_t i = 0; i < nent; ++i) {
        uint8_t *e = file_buf + 10 + i * 12;
        wr16(e + 0, ents[i].tag);
        wr16(e + 2, ents[i].type);
        wr32(e + 4, ents[i].cnt);
        wr32(e + 8, ents[i].val);
    }
    return total_sz;
}

static int test_scratch_open_w(void *ctx, s9_io_t *out_w) {
    s9_mem_io_state_t *st = (s9_mem_io_state_t *)ctx;
    int rc = s9_io_mem_open_write(st, s9_alloc_default(), 32768, out_w);
    if (rc == S9_OK) out_w->seek = NULL;
    return rc;
}

static int test_scratch_open_r(void *ctx, s9_io_t *out_r) {
    s9_mem_io_state_t *st = (s9_mem_io_state_t *)ctx;
    /* Re-open same backing buffer for sequential read */
    static s9_mem_io_state_t r_st;
    return s9_io_mem_open_read(&r_st, st->data, st->size, out_r);
}

#if defined(_WIN32)
typedef struct win32_smp_test {
    HANDLE hThread;
    s9_smp_worker_fn fn;
    void *task_ctx;
    volatile LONG claimed;
} win32_smp_test_t;

static unsigned __stdcall win32_smp_thread_proc(void *arg) {
    win32_smp_test_t *w = (win32_smp_test_t *)arg;
    InterlockedExchange(&w->claimed, 1);
    w->fn(w->task_ctx);
    return 0;
}

static int win32_smp_spawn(void *exec_ctx, s9_smp_worker_fn fn, void *task_ctx) {
    win32_smp_test_t *w = (win32_smp_test_t *)exec_ctx;
    w->fn = fn;
    w->task_ctx = task_ctx;
    w->claimed = 0;
    uintptr_t th = _beginthreadex(NULL, 0, win32_smp_thread_proc, w, 0, NULL);
    if (th == 0) return -1;
    w->hThread = (HANDLE)th;
    return 0;
}

static bool win32_smp_await(void *exec_ctx) {
    win32_smp_test_t *w = (win32_smp_test_t *)exec_ctx;
    for (int i = 0; i < 1000; ++i) {
        if (InterlockedCompareExchange(&w->claimed, 1, 1) == 1) return true;
        Sleep(1);
    }
    return false;
}

static void win32_smp_join(void *exec_ctx) {
    win32_smp_test_t *w = (win32_smp_test_t *)exec_ctx;
    if (w->hThread) {
        WaitForSingleObject(w->hThread, INFINITE);
        CloseHandle(w->hThread);
        w->hThread = NULL;
    }
}
#endif

static void test_rw2_v8_encoder_and_hdr_fusion(void) {
    printf("[TEST] V8 RW2 encoder round-trip, de-ghosting & chroma-safe highlight rolloff...\n");
    const uint32_t w = 48, h = 24;
    const double evs[3] = {-2.0, 0.0, 2.0};
    const double span = 16319.0 - 512.0;

    uint16_t frame_pix[3][48 * 24];
    for (int k = 0; k < 3; ++k) {
        double gain = pow(2.0, evs[k]);
        for (uint32_t y = 0; y < h; ++y) {
            for (uint32_t x = 0; x < w; ++x) {
                /* Distinct optical-black border marker outside [4..44) x [2..22) */
                if (y < 2 || y >= h - 2 || x < 4 || x >= w - 4) {
                    frame_pix[k][y * w + x] = (uint16_t)(500u + ((x + y * 3u) & 31u));
                    continue;
                }
                uint32_t c = (((y - 2u) & 1u) << 1) | ((x - 4u) & 1u);
                double e;
                if (x >= 28 && x < 40 && y >= 6 && y < 18) {
                    /* Warm bright highlight patch: 2.8x ref white with R:G:B = 1.0 : 0.75 : 0.50 */
                    double ch = (c == 0) ? 1.00 : ((c == 3) ? 0.50 : 0.75);
                    e = 2.8 * ch;
                } else if (x >= 10 && x < 20 && y >= 8 && y < 16) {
                    /* Midtone region with a moving bright ghost injected ONLY in +2 EV frame */
                    e = (k == 2) ? 0.22 : 0.08;
                } else {
                    e = 0.04;
                }
                double adu = 512.0 + e * span * gain;
                if (adu > 16319.0) adu = 16319.0;
                frame_pix[k][y * w + x] = (uint16_t)(adu + 0.5);
            }
        }
    }

    static uint8_t v8_bufs[3][32768];
    uint32_t v8_sz[3];
    s9_mem_io_state_t in_mem[3];
    s9_io_t in_ios[3];
    for (int k = 0; k < 3; ++k) {
        v8_sz[k] = build_synth_v8_rw2_buf(v8_bufs[k], sizeof(v8_bufs[k]), w, h, frame_pix[k], evs[k]);
        CHECK(v8_sz[k] > 0, "build synth v8 rw2");
        CHECK(s9_io_mem_open_read(&in_mem[k], v8_bufs[k], v8_sz[k], &in_ios[k]) == S9_OK, "open v8 read");
    }

    /* Part A: 1-frame V8 -> V8 identity round-trip must be 100% bit-exact */
    s9_mem_io_state_t rt_mem;
    s9_io_t rt_io;
    CHECK(s9_io_mem_open_write(&rt_mem, NULL, 32768, &rt_io) == S9_OK, "rt out mem");
    s9_fuse_config_t rt_cfg;
    s9_fuse_config_default(&rt_cfg);
    rt_cfg.output_format = S9_OUT_RW2_V8;
    rt_cfg.deghost_strength = 0.0f;
    CHECK(s9_hdr_fuse_streams(&in_ios[1], 1, &rt_io, &rt_cfg, NULL, NULL) == S9_OK, "1-frame v8 round-trip");

    s9_mem_io_state_t rt_rd_mem;
    s9_io_t rt_rd_io;
    CHECK(s9_io_mem_open_read(&rt_rd_mem, rt_mem.data, rt_mem.size, &rt_rd_io) == S9_OK, "open rt rw2");
    s9_rw2_reader_t rt_reader;
    CHECK(s9_rw2_open(&rt_reader, &rt_rd_io, NULL) == S9_OK, "parse rt rw2");
    uint16_t raw_row[48];
    for (uint32_t y = 0; y < h; ++y) {
        CHECK(s9_rw2_read_raw_row(&rt_reader, y, raw_row) == S9_OK, "read rt raw row");
        for (uint32_t x = 0; x < w; ++x) {
            CHECK(raw_row[x] == frame_pix[1][y * w + x], "1-frame v8 pixel bit-exact");
        }
    }
    s9_rw2_close(&rt_reader);
    s9_io_mem_destroy(&rt_mem);

    /* Part B: 3-frame V8 -> V8 HDR fusion with de-ghosting + 2x2 quad chroma-safe rolloff */
    s9_mem_io_state_t out_mem;
    s9_io_t out_io;
    CHECK(s9_io_mem_open_write(&out_mem, s9_alloc_default(), 32768, &out_io) == S9_OK, "v8 hdr out mem");

    s9_alloc_tracker_t tracker;
    s9_alloc_t tracked;
    s9_alloc_tracker_init(&tracker, s9_alloc_default(), &tracked);

    s9_fuse_config_t cfg;
    s9_fuse_config_default(&cfg);
    cfg.output_format = S9_OUT_RW2_V8;
    cfg.rw2_tonemap = S9_TM_HIGHLIGHT_ROLLOFF;
    cfg.rw2_shoulder = 0.65f;
    cfg.deghost_strength = 1.0f;
    cfg.manual_ev = evs;

    s9_fuse_stats_t stats;
    CHECK(s9_hdr_fuse_streams(in_ios, 3, &out_io, &cfg, &tracked, &stats) == S9_OK, "3-frame v8->v8 hdr fuse");
    CHECK(stats.output_format == S9_OUT_RW2_V8, "output_format == V8 RW2");
    CHECK(stats.deghosted_pixels > 40u, "ghost region detected & gated");
    CHECK(tracker.current_bytes == 0u && tracker.active_allocs == 0u, "v8->v8 zero leaks");

    /* Re-open fused V8 RW2 and verify borders, de-ghosting, and highlight R:G:B ratio preservation */
    s9_mem_io_state_t fused_rd_mem;
    s9_io_t fused_rd_io;
    CHECK(s9_io_mem_open_read(&fused_rd_mem, out_mem.data, out_mem.size, &fused_rd_io) == S9_OK, "open fused rw2");
    s9_rw2_reader_t fr;
    CHECK(s9_rw2_open(&fr, &fused_rd_io, NULL) == S9_OK, "parse fused v8 rw2");
    CHECK(fr.info.v8.file_size_tag_off == 0x030Au, "IFD0[0x0064] -> 0x0122 offset discovered");
    CHECK((out_mem.size % 1024u) == 0u, "fused V8 RW2 EOF is 1024-byte aligned");
    {
        uint32_t patched_sz = (uint32_t)out_mem.data[0x030Au] |
                              ((uint32_t)out_mem.data[0x030Bu] << 8) |
                              ((uint32_t)out_mem.data[0x030Cu] << 16) |
                              ((uint32_t)out_mem.data[0x030Du] << 24);
        CHECK(patched_sz == (uint32_t)out_mem.size, "subtag 0x0122 patched to exact output file size");
        uint32_t s0_off = (uint32_t)out_mem.data[0x0262u] | ((uint32_t)out_mem.data[0x0263u] << 8) |
                          ((uint32_t)out_mem.data[0x0264u] << 16) | ((uint32_t)out_mem.data[0x0265u] << 24);
        uint32_t s1_off = (uint32_t)out_mem.data[0x0266u] | ((uint32_t)out_mem.data[0x0267u] << 8) |
                          ((uint32_t)out_mem.data[0x0268u] << 16) | ((uint32_t)out_mem.data[0x0269u] << 24);
        uint32_t s0_bits = (uint32_t)out_mem.data[0x02A2u] | ((uint32_t)out_mem.data[0x02A3u] << 8) |
                           ((uint32_t)out_mem.data[0x02A4u] << 16) | ((uint32_t)out_mem.data[0x02A5u] << 24);
        uint32_t expected_s1 = (s0_off + (s0_bits + 7u) / 8u + 31u) & ~31u;
        CHECK(s1_off == expected_s1, "inter-strip offset is 32-byte aligned");
    }

    uint16_t r0[48], r1[48];
    /* Optical-black row 0 must match ref frame bit-for-bit */
    CHECK(s9_rw2_read_raw_row(&fr, 0, r0) == S9_OK, "read fused border row");
    for (uint32_t x = 0; x < w; ++x) {
        CHECK(r0[x] == frame_pix[1][x], "optical-black border preserved");
    }

    /* Ghost patch at (x=14, y=12): should stay close to 0.08 * span + 512 (~1777), NOT +2 EV ghost (~3989) */
    CHECK(s9_rw2_read_raw_row(&fr, 12, r0) == S9_OK, "read fused ghost row");
    double ghost_e = ((double)r0[14] - 512.0) / span;
    CHECK(fabs(ghost_e - 0.08) * span < 2.0, "strong motion leaves at most rounding noise");

    /* Warm highlight 2x2 quad at (x=32, y=10..11): must NOT clip and must preserve G/R=0.75, B/R=0.50 */
    CHECK(s9_rw2_read_raw_row(&fr, 10, r0) == S9_OK, "read fused hl row 10");
    CHECK(s9_rw2_read_raw_row(&fr, 11, r1) == S9_OK, "read fused hl row 11");
    double hr = (double)r0[32] - 512.0;
    double hg = (double)r0[33] - 512.0;
    double hb = (double)r1[33] - 512.0;
    CHECK(r0[32] > 14000u && r0[32] < 16319u, "highlight rolled off below white_level without clipping");
    CHECK(fabs((hg / hr) - 0.75) < 0.005, "2x2 quad preserves G/R highlight chroma ratio");
    CHECK(fabs((hb / hr) - 0.50) < 0.005, "2x2 quad preserves B/R highlight chroma ratio");

    s9_rw2_close(&fr);

    /* Part C: Zero-seek sequential two-pass writer (WRITE_FILE + APPEND_FILE) must be BIT-IDENTICAL */
    {
        s9_mem_io_state_t seq_mem;
        s9_io_t seq_io;
        CHECK(s9_io_mem_open_write(&seq_mem, s9_alloc_default(), 32768, &seq_io) == S9_OK, "seq out mem");
        seq_io.seek = NULL; /* Force zero-seek two-pass V8 path */

        s9_alloc_tracker_t seq_tracker;
        s9_alloc_t seq_tracked;
        s9_alloc_tracker_init(&seq_tracker, s9_alloc_default(), &seq_tracked);

        s9_fuse_stats_t seq_stats;
        CHECK(s9_hdr_fuse_streams(in_ios, 3, &seq_io, &cfg, &seq_tracked, &seq_stats) == S9_OK,
              "zero-seek 2-pass v8->v8 hdr fuse");
        CHECK(seq_tracker.current_bytes == 0u && seq_tracker.active_allocs == 0u,
              "zero-seek 2-pass zero leaks");
        CHECK(seq_mem.size == out_mem.size, "zero-seek V8 RW2 size matches random-access");
        CHECK(memcmp(seq_mem.data, out_mem.data, out_mem.size) == 0,
              "zero-seek V8 RW2 is BIT-IDENTICAL to random-access output");
        s9_io_mem_destroy(&seq_mem);
    }

    /* Part D: Staged single-pass V8 writer (scratch temp file + zero-seek out) must be BIT-IDENTICAL */
    {
        s9_mem_io_state_t stg_out_mem;
        s9_mem_io_state_t stg_tmp_mem;
        memset(&stg_tmp_mem, 0, sizeof(stg_tmp_mem));
        s9_io_t stg_io;
        CHECK(s9_io_mem_open_write(&stg_out_mem, s9_alloc_default(), 32768, &stg_io) == S9_OK, "staged out mem");
        stg_io.seek = NULL;

        s9_fuse_config_t stg_cfg = cfg;
        stg_cfg.scratch_open_write = test_scratch_open_w;
        stg_cfg.scratch_open_read = test_scratch_open_r;
        stg_cfg.scratch_ctx = &stg_tmp_mem;

        s9_alloc_tracker_t stg_tracker;
        s9_alloc_t stg_tracked;
        s9_alloc_tracker_init(&stg_tracker, s9_alloc_default(), &stg_tracked);

        s9_fuse_stats_t stg_stats;
        CHECK(s9_hdr_fuse_streams(in_ios, 3, &stg_io, &stg_cfg, &stg_tracked, &stg_stats) == S9_OK,
              "staged 1-pass v8->v8 hdr fuse");
        CHECK(stg_tracker.current_bytes == 0u && stg_tracker.active_allocs == 0u,
              "staged 1-pass zero leaks");
        CHECK(stg_out_mem.size == out_mem.size, "staged 1-pass V8 RW2 size matches random-access");
        CHECK(memcmp(stg_out_mem.data, out_mem.data, out_mem.size) == 0,
              "staged 1-pass V8 RW2 is BIT-IDENTICAL to random-access output");
        s9_io_mem_destroy(&stg_tmp_mem);
        s9_io_mem_destroy(&stg_out_mem);
    }

#if defined(_WIN32)
    /* Part E: Real 2-thread Dual-Core SMP Producer-Consumer V8 RW2 pipeline must be BIT-IDENTICAL */
    {
        uint8_t *smp_scratch = (uint8_t *)malloc(1024u * 1024u);
        CHECK(smp_scratch != NULL, "alloc 1 MiB SMP scratch");
        win32_smp_test_t wsmp;
        memset(&wsmp, 0, sizeof(wsmp));
        s9_smp_exec_t smp_exec;
        memset(&smp_exec, 0, sizeof(smp_exec));
        smp_exec.exec_ctx = &wsmp;
        smp_exec.spawn_helper = win32_smp_spawn;
        smp_exec.await_or_cancel = win32_smp_await;
        smp_exec.join_claimed = win32_smp_join;
        smp_exec.dram_scratch = smp_scratch;
        smp_exec.dram_scratch_bytes = 1024u * 1024u;

        s9_mem_io_state_t smp_out_mem;
        s9_mem_io_state_t smp_tmp_mem;
        memset(&smp_tmp_mem, 0, sizeof(smp_tmp_mem));
        s9_io_t smp_io;
        CHECK(s9_io_mem_open_write(&smp_out_mem, s9_alloc_default(), 32768, &smp_io) == S9_OK, "smp out mem");
        smp_io.seek = NULL;

        s9_fuse_config_t smp_cfg = cfg;
        smp_cfg.scratch_open_write = test_scratch_open_w;
        smp_cfg.scratch_open_read = test_scratch_open_r;
        smp_cfg.scratch_ctx = &smp_tmp_mem;
        smp_cfg.smp_opt = &smp_exec;

        s9_fuse_stats_t smp_stats;
        CHECK(s9_hdr_fuse_streams(in_ios, 3, &smp_io, &smp_cfg, NULL, &smp_stats) == S9_OK,
              "2-thread SMP v8->v8 hdr fuse");
        CHECK(smp_stats.smp_workers_used == 2u, "RW2 SMP engaged both producer & consumer threads");
        CHECK(smp_out_mem.size == out_mem.size &&
              memcmp(smp_out_mem.data, out_mem.data, out_mem.size) == 0,
              "2-thread SMP V8 RW2 is 100% BIT-IDENTICAL to single-core output");
        s9_io_mem_destroy(&smp_tmp_mem);
        s9_io_mem_destroy(&smp_out_mem);
        free(smp_scratch);
    }
#endif

    s9_io_mem_destroy(&out_mem);
}

/* ---------------- Test 7: Phase 3 Venus FW 0210 Platform, OSD Menu, Gyro & Cleanup ---------------- */

typedef struct mock_rtos_file {
    const uint8_t *data;
    size_t len;
    size_t pos;
    uint32_t open_count;
    uint8_t written[2048];
    size_t written_len;
    uint32_t write_calls;
    uint32_t append_calls;
} mock_rtos_file_t;

static int32_t mock_write_file(void *ctx, const char *path, const void *buf, uint32_t size) {
    (void)path;
    mock_rtos_file_t *m = (mock_rtos_file_t *)ctx;
    if (size > sizeof(m->written)) return -1;
    memcpy(m->written, buf, size);
    m->written_len = size;
    m->write_calls++;
    return (int32_t)size;
}

static int32_t mock_append_file(void *ctx, const char *path, const void *buf, uint32_t size) {
    (void)path;
    mock_rtos_file_t *m = (mock_rtos_file_t *)ctx;
    if (m->written_len + size > sizeof(m->written)) return -1;
    memcpy(m->written + m->written_len, buf, size);
    m->written_len += size;
    m->append_calls++;
    return (int32_t)size;
}

typedef struct mock_rtos_handle {
    mock_rtos_file_t *file;
    size_t pos;
} mock_rtos_handle_t;

static uint32_t mock_open(void *u, void *obj, const char *path, uint32_t mode) {
    mock_rtos_file_t *m = (mock_rtos_file_t *)u;
    (void)path;
    (void)mode;
    m->open_count++;
    mock_rtos_handle_t h;
    h.file = m;
    h.pos = 0;
    memcpy(obj, &h, sizeof(h));
    return 0U;
}

static uint32_t mock_read(void *u, void *obj, void *buf, uint32_t bytes, uint32_t *out_read) {
    (void)u;
    mock_rtos_handle_t h;
    memcpy(&h, obj, sizeof(h));
    mock_rtos_file_t *m = h.file;
    if (h.pos >= m->len) {
        *out_read = 0U;
        return S9_FW0210_FILE_EOF_STATUS;
    }
    size_t avail = m->len - h.pos;
    size_t take = (bytes < avail) ? (size_t)bytes : avail;
    memcpy(buf, m->data + h.pos, take);
    h.pos += take;
    m->pos = h.pos;
    memcpy(obj, &h, sizeof(h));
    *out_read = (uint32_t)take;
    return (take < bytes) ? S9_FW0210_FILE_EOF_STATUS : 0U;
}

static uint32_t mock_close(void *u, void *obj) {
    (void)u;
    (void)obj;
    return 0U;
}

static void test_venus_fw0210_platform_and_menu(void) {
    printf("[TEST] Phase 3 Venus FW 0210 guards, RTOS I/O, S9GYRO, Auto HDR menu & cleanup...\n");

    /* 1) FW 0210 EEPROM forbidden zone & RAM safety guards */
    CHECK(s9_venus_verify_fw0210_anchor(S9_FW0210_P09_ANCHOR_VALUE), "FW 0210 P09 anchor valid");
    CHECK(!s9_venus_verify_fw0210_anchor(0x12345678ULL), "wrong anchor rejected");
    CHECK(!s9_venus_addr_is_safe_ram(S9_FW0210_EEPROM_FORBID_START, 64), "EEPROM start rejected");
    CHECK(!s9_venus_addr_is_safe_ram(S9_FW0210_EEPROM_FORBID_END - 16, 32), "EEPROM overlap rejected");
    CHECK(s9_venus_addr_is_safe_ram(0x110000000ULL, 262144), "writable RAM accepted");
    CHECK(s9_venus_addr_is_safe_ram(s9_venus_ram_to_osd_dma(0x110000000ULL), 960 * 640 * 4), "OSD DMA alias accepted");

    /* 2) RTOS FILE_OPEN/FILE_READ/FILE_CLOSE adapter with EOF 0x8000000B and rewind fallback */
    static const uint8_t payload[] = "PANASONIC_DC_S9_FW0210_HDR";
    mock_rtos_file_t mf;
    memset(&mf, 0, sizeof(mf));
    mf.data = payload;
    mf.len = sizeof(payload) - 1u;
    s9_venus_fs_ops_t ops;
    memset(&ops, 0, sizeof(ops));
    ops.user_ctx = &mf;
    ops.file_open = mock_open;
    ops.file_read = mock_read;
    ops.file_close = mock_close;
    ops.write_file = mock_write_file;
    ops.append_file = mock_append_file;

    s9_venus_file_ctx_t fctx;
    s9_io_t vio;
    CHECK(s9_venus_io_open(&fctx, &ops, "A:\\DCIM\\102_PANA\\P1022946.RW2", S9_VENUS_MODE_READ, &vio) == S9_OK,
          "venus io open");
    uint8_t rbuf[64];
    size_t got = vio.read(vio.ctx, rbuf, sizeof(rbuf));
    CHECK(got == sizeof(payload) - 1u && memcmp(rbuf, payload, got) == 0, "venus io read to EOF 0x8000000B");
    CHECK(vio.seek(vio.ctx, 10, S9_SEEK_SET) == 0, "venus io rewind seek fallback");
    got = vio.read(vio.ctx, rbuf, 5);
    CHECK(mf.open_count == 2u, "rewind lazily opened second/reopened RTOS handle on read");
    CHECK(got == 5u && memcmp(rbuf, "DC_S9", 5) == 0, "venus io read after rewind");
    s9_io_close(&vio);

    /* 2a) 2-slot interleaved strip streaming + DMA buffer + O(1) cached s9_io_size() */
    {
        const size_t big_sz = 1024u * 1024u; /* 1 MiB synthetic two-strip file */
        uint8_t *big_file = (uint8_t *)malloc(big_sz);
        uint8_t *dma_stage = (uint8_t *)malloc(32768u);
        CHECK(big_file != NULL && dma_stage != NULL, "alloc 1MiB strip test");
        for (size_t i = 0; i < big_sz; ++i) big_file[i] = (uint8_t)((i * 131u + 7u) & 0xFFu);

        mock_rtos_file_t mf2;
        memset(&mf2, 0, sizeof(mf2));
        mf2.data = big_file;
        mf2.len = big_sz;
        s9_venus_io_stats_t st2;
        memset(&st2, 0, sizeof(st2));
        s9_venus_fs_ops_t ops2 = ops;
        ops2.user_ctx = &mf2;
        ops2.dma_buf = dma_stage;
        ops2.dma_cap = 32768u;
        ops2.stats = &st2;

        s9_venus_file_ctx_t fc2;
        s9_io_t io2;
        CHECK(s9_venus_io_open(&fc2, &ops2, "A:\\S9HDR_IN\\1.RW2", S9_VENUS_MODE_READ, &io2) == S9_OK,
              "2-slot open");
        /* Without native file_size/file_seek, s9_io_size must NOT wastefully scan to EOF */
        CHECK(s9_io_size(&io2) == -1, "zero-seek s9_io_size returns -1 without scanning EOF");
        CHECK(st2.reads == 0u, "zero-seek s9_io_size performs 0 FILE_READ calls");

        /* Small header reads at start of file coalesce into 1 DMA read-ahead fill */
        uint8_t hdr_probe[16];
        CHECK(io2.seek(io2.ctx, 0, S9_SEEK_SET) == 0 && s9_io_read_exact(&io2, hdr_probe, 8u), "hdr read 1");
        CHECK(io2.seek(io2.ctx, 64, S9_SEEK_SET) == 0 && s9_io_read_exact(&io2, hdr_probe, 12u), "hdr read 2");
        CHECK(io2.seek(io2.ctx, 16, S9_SEEK_SET) == 0 && s9_io_read_exact(&io2, hdr_probe, 16u), "hdr back-seek in cache");
        CHECK(memcmp(hdr_probe, big_file + 16, 16u) == 0, "dma read-ahead data exact");
        CHECK(st2.reads == 1u && st2.opens == 1u, "all 3 small header reads served by 1 FILE_READ");

        /* Sequential 8 KiB streaming reads through Strip 0 (0x20000) then Strip 1 (0x90000)
         * using a single RTOS handle slot (preserving FW 0210's 6-handle system limit). */
        uint8_t tmp[8192];
        for (uint32_t it = 0; it < 20u; ++it) {
            uint64_t o0 = 0x20000u + (uint64_t)it * 8192u;
            CHECK(io2.seek(io2.ctx, (int64_t)o0, S9_SEEK_SET) == 0, "seek strip 0");
            CHECK(s9_io_read_exact(&io2, tmp, sizeof(tmp)), "read strip 0");
            CHECK(memcmp(tmp, big_file + o0, sizeof(tmp)) == 0, "strip 0 data exact");
        }
        for (uint32_t it = 0; it < 20u; ++it) {
            uint64_t o1 = 0x90000u + (uint64_t)it * 8192u;
            CHECK(io2.seek(io2.ctx, (int64_t)o1, S9_SEEK_SET) == 0, "seek strip 1");
            CHECK(s9_io_read_exact(&io2, tmp, sizeof(tmp)), "read strip 1");
            CHECK(memcmp(tmp, big_file + o1, sizeof(tmp)) == 0, "strip 1 data exact");
        }
        CHECK(st2.opens == 1u, "1-slot streaming needed exactly 1 open across 40 strip reads");
        CHECK(st2.slot_hits >= 38u, "1-slot streaming hit on >= 38/40 strip reads");
        s9_io_close(&io2);
        free(dma_stage);
        free(big_file);
    }

    /* 2b) Buffered sequential writer: first chunk -> WRITE_FILE, subsequent chunks -> APPEND_FILE */
    s9_venus_seq_writer_t sw_ctx;
    s9_io_t sw_io;
    uint8_t sw_buf[512];
    uint8_t big_pat[1200];
    for (size_t i = 0; i < sizeof(big_pat); ++i) big_pat[i] = (uint8_t)((i * 37u + 11u) & 0xFFu);
    CHECK(s9_venus_io_open_seq_writer(&sw_ctx, &ops, "A:\\S9HDR_OUT.RW2", sw_buf, sizeof(sw_buf), &sw_io) == S9_OK,
          "venus seq writer open");
    CHECK(sw_io.seek == NULL, "venus seq writer has seek == NULL");
    CHECK(s9_io_write_exact(&sw_io, big_pat, 700u), "venus seq writer write 1");
    CHECK(s9_io_write_exact(&sw_io, big_pat + 700u, 500u), "venus seq writer write 2");
    CHECK(s9_io_close(&sw_io) == S9_OK, "venus seq writer close flush");
    CHECK(mf.write_calls == 1u && mf.append_calls == 2u, "seq writer used WRITE_FILE once then APPEND_FILE twice");
    CHECK(mf.written_len == sizeof(big_pat) && memcmp(mf.written, big_pat, sizeof(big_pat)) == 0,
          "seq writer output bytes exact");

    /* 3) S9GYRO .GCSV streaming integration -> Bayer-even pixel shifts */
    const char *gcsv =
        "# S9GYRO v1\n"
        "timestamp_ms,gx_dps,gy_dps,gz_dps\n"
        "0.0,0.20,-0.10,0.0\n"
        "50.0,0.20,-0.10,0.0\n"
        "100.0,0.20,-0.10,0.0\n"
        "200.0,0.20,-0.10,0.0\n";
    s9_mem_io_state_t gmem;
    s9_io_t gio;
    CHECK(s9_io_mem_open_read(&gmem, (const uint8_t *)gcsv, strlen(gcsv), &gio) == S9_OK, "gcsv mem open");
    double ftimes[3] = {50.0, 100.0, 150.0}; /* ref=frame 1 (100ms) -> -50ms and +50ms */
    s9_gyro_camera_params_t cam = {50.0, 0.0, 1.0, 0, 0}; /* 50mm lens, IMX410 5.933um pitch */
    s9_align_offset_t goff[3];
    CHECK(s9_gyro_estimate_shifts_gcsv(&gio, ftimes, 3, 1, &cam, goff) == S9_OK, "gyro parse");
    /* 0.20 deg/s * 0.05s = 0.01 deg = 1.7453e-4 rad -> * (50000/5.9333 = 8427 px) = ~1.47 px -> snaps to +2 */
    CHECK(goff[1].dx == 0 && goff[1].dy == 0, "gyro ref shift is 0");
    CHECK(goff[2].dx == 2 && goff[0].dx == -2, "gyro symmetric +/-2 Bayer-even shift");
    CHECK((goff[2].dx & 1) == 0 && (goff[2].dy & 1) == 0, "gyro Bayer-even invariant");

    /* 4) G100D/S5M2 menu state machine, conservative v0.1.0 defaults, Auto-HDR trigger, CRC-32 & OSD */
    s9_hdr_menu_state_t mst;
    s9_hdr_menu_init(&mst);
    CHECK(mst.cfg.mode == S9_HDR_MODE_OFF && mst.cfg.save_originals == 1u &&
          mst.cfg.keep_rw2 == 1u && mst.cfg.raw14_en == 1u &&
          mst.cfg.auto_aeb == 0u && mst.cfg.align_pref == S9_HDR_ALIGN_BLOCK,
          "v0.1.0 conservative defaults: HDR_MODE=OFF, SAVE_ORIGINALS=1, AUTO_AEB=0, BLOCK");

    /* Smartphone-style quick toggle cycles OFF -> AUTO -> ON -> OFF */
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_QUICK) && mst.cfg.mode == S9_HDR_MODE_AUTO, "quick -> AUTO");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_QUICK) && mst.cfg.mode == S9_HDR_MODE_ON, "quick -> ON");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_QUICK) && mst.cfg.mode == S9_HDR_MODE_OFF, "quick -> OFF");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_QUICK) && mst.cfg.mode == S9_HDR_MODE_AUTO, "quick -> AUTO again");

    /* Auto-HDR trigger check */
    s9_scene_meter_t flat_scene = {0.2f, 0.5f, 7.5f};
    s9_scene_meter_t window_scene = {5.5f, 8.0f, 11.4f};
    uint8_t ev_step = 0;
    CHECK(!s9_auto_hdr_should_trigger(&mst.cfg, &flat_scene, &ev_step), "flat scene does not trigger AUTO HDR");
    CHECK(s9_auto_hdr_should_trigger(&mst.cfg, &window_scene, &ev_step) && ev_step == 2u,
          "high-contrast window scene triggers AUTO HDR +/-2 EV");

    /* A:\S9HDR.CFG save/load + corruption detection */
    mst.cfg.ev_step = S9_HDR_EV_3;
    mst.cfg.align_pref = S9_HDR_ALIGN_GYRO;
    s9_mem_io_state_t cfg_mem;
    s9_io_t cfg_io;
    CHECK(s9_io_mem_open_write(&cfg_mem, NULL, 64, &cfg_io) == S9_OK, "cfg mem write");
    CHECK(s9_hdr_cfg_save(&cfg_io, &mst.cfg) == S9_OK, "cfg save");

    s9_mem_io_state_t cfg_rd_mem;
    s9_io_t cfg_rd_io;
    CHECK(s9_io_mem_open_read(&cfg_rd_mem, cfg_mem.data, cfg_mem.size, &cfg_rd_io) == S9_OK, "cfg mem read");
    s9_hdr_cfg_t loaded;
    CHECK(s9_hdr_cfg_load(&cfg_rd_io, &loaded) == S9_OK, "cfg load");
    CHECK(loaded.ev_step == S9_HDR_EV_3 && loaded.align_pref == S9_HDR_ALIGN_GYRO && loaded.save_originals == 1u,
          "cfg round-trip exact");
    /* Corrupt one byte -> CRC-32 must reject and fall back to conservative defaults */
    cfg_mem.data[6] ^= 0xFFu;
    CHECK(s9_hdr_cfg_load(&cfg_rd_io, &loaded) == S9_ERR_FORMAT, "corrupted cfg rejected by CRC-32");
    CHECK(loaded.mode == S9_HDR_MODE_OFF && loaded.save_originals == 1u && loaded.auto_aeb == 0u,
          "corrupted cfg falls back to conservative defaults");
    s9_io_mem_destroy(&cfg_mem);

    /* Burst cleanup plan: keep ONLY fused P1022946.RW2 + LUT P1022946.JPG */
    const char *rw2s[3] = {
        "A:\\DCIM\\102_PANA\\P1022946.RW2",
        "A:\\DCIM\\102_PANA\\P1022947.RW2",
        "A:\\DCIM\\102_PANA\\P1022948.RW2"
    };
    const char *jpgs[3] = {
        "A:\\DCIM\\102_PANA\\P1022946.JPG",
        "A:\\DCIM\\102_PANA\\P1022947.JPG",
        "A:\\DCIM\\102_PANA\\P1022948.JPG"
    };
    s9_burst_cleanup_plan_t plan;
    CHECK(s9_hdr_plan_burst_cleanup(rw2s, jpgs, 3, 0, false, &plan) == S9_OK, "cleanup plan");
    CHECK(strcmp(plan.final_rw2_path, rw2s[0]) == 0, "replaces ref 0 EV RW2");
    CHECK(strcmp(plan.kept_lut_jpg_path, jpgs[0]) == 0, "keeps ref 0 EV LUT JPG");
    CHECK(plan.delete_count == 4u, "deletes 4 intermediate bracket files (2 RW2 + 2 JPG)");

    /* OSD Layer 0 ABGR8888 render smoke check + 13-row 2-page S5M2 menu + Auto-AEB + Fast Fuse + Ultra HDR + Crazy LUTs */
    mst.menu_open = true;
    mst.auto_triggered = true;
    mst.cursor = 0U;
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_UP) && mst.cursor == 11U, "12-row 2-page HDR menu wraps 0 -> 11");
    /* Row 10 (ULTRA HDR): defaults OFF, toggles ON/OFF, persists in binary cfg */
    mst.cursor = 10U;
    CHECK(mst.cfg.ultra_hdr == 0U, "ultra_hdr defaults OFF");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.ultra_hdr == 1U, "ultra_hdr toggles ON");
    {
        s9_mem_io_state_t umem;
        s9_io_t uio;
        CHECK(s9_io_mem_open_write(&umem, s9_alloc_default(), 64, &uio) == S9_OK, "open ultra_hdr cfg mem");
        CHECK(s9_hdr_cfg_save(&uio, &mst.cfg) == S9_OK, "save ultra_hdr=1 cfg");
        s9_hdr_cfg_t uload;
        s9_hdr_cfg_default(&uload);
        CHECK(s9_hdr_cfg_load(&uio, &uload) == S9_OK && uload.ultra_hdr == 1U, "load ultra_hdr=1 persisted");
        s9_io_mem_destroy(&umem);
    }
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.ultra_hdr == 2U, "ultra_hdr cycles to STRONG (2)");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.ultra_hdr == 0U, "ultra_hdr cycles back OFF (0)");
    /* Row 9 (FAST FUSE / 极速合成): defaults OFF, toggles ON/OFF, persists in binary cfg, wires fuse config */
    mst.cursor = 9U;
    CHECK(mst.cfg.fast_fuse == 0U, "fast_fuse defaults OFF");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.fast_fuse == 1U, "fast_fuse toggles ON");
    {
        s9_fuse_config_t fcfg_fast;
        s9_hdr_cfg_to_fuse_config(&mst.cfg, &fcfg_fast);
        CHECK(fcfg_fast.fast_fuse && fcfg_fast.align.fast_mode, "fast_fuse wires fuse_config & align.fast_mode");
        s9_mem_io_state_t fmem;
        s9_io_t fio;
        CHECK(s9_io_mem_open_write(&fmem, s9_alloc_default(), 64, &fio) == S9_OK, "open fast_fuse cfg mem");
        CHECK(s9_hdr_cfg_save(&fio, &mst.cfg) == S9_OK, "save fast_fuse=1 cfg");
        s9_hdr_cfg_t fload;
        s9_hdr_cfg_default(&fload);
        CHECK(s9_hdr_cfg_load(&fio, &fload) == S9_OK && fload.fast_fuse == 1U, "load fast_fuse=1 persisted");
        s9_io_mem_destroy(&fmem);
    }
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.fast_fuse == 0U, "fast_fuse toggles back OFF");
    /* Row 2 (AUTO AEB LINK): conservative default OFF; SET latches calibration & enables auto_aeb */
    mst.cursor = 2U;
    CHECK(mst.cfg.auto_aeb == 0U, "auto_aeb defaults OFF in v0.1.0");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_OK) && mst.aeb_learn_requested && mst.cfg.auto_aeb == 1U,
          "SET on Row 2 latches AEB learn and enables auto_aeb");
    mst.aeb_learn_requested = false;
    /* Navigate to Row 3 (14-BIT RAW) and verify toggle + binary CRC-32 persistence */
    mst.cursor = 3U;
    CHECK(mst.cfg.raw14_en == 1U, "raw14_en defaults ON (True 14-bit)");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.raw14_en == 0U, "raw14_en toggles OFF (12-BIT)");
    {
        s9_mem_io_state_t cmem;
        s9_io_t cio;
        CHECK(s9_io_mem_open_write(&cmem, s9_alloc_default(), 64, &cio) == S9_OK, "open cfg mem");
        CHECK(s9_hdr_cfg_save(&cio, &mst.cfg) == S9_OK, "save raw14=0 cfg");
        s9_hdr_cfg_t loaded2;
        s9_hdr_cfg_default(&loaded2);
        CHECK(s9_hdr_cfg_load(&cio, &loaded2) == S9_OK &&
              loaded2.raw14_en == 0U && loaded2.auto_aeb == 1U,
              "load raw14=0 persisted");
        s9_io_mem_destroy(&cmem);
    }
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.raw14_en == 1U, "raw14_en toggles back ON");
    /* Navigate to Row 4 (KEEP HDR RW2) and toggle ON -> OFF -> ON */
    mst.cursor = 4U;
    CHECK(mst.cfg.keep_rw2 == 1U, "keep_rw2 defaults ON");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.keep_rw2 == 0U, "keep_rw2 toggles OFF (JPG ONLY)");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.keep_rw2 == 1U, "keep_rw2 toggles back ON");
    /* Navigate to Row 1 (3-Shot Range EV) and step AUTO -> +/-1 -> +/-2 EV */
    mst.cursor = 1U;
    mst.cfg.ev_step = S9_HDR_EV_AUTO;
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.ev_step == S9_HDR_EV_1, "EV step -> +/-1 EV");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.cfg.ev_step == S9_HDR_EV_2, "EV step -> +/-2 EV");

    /* P0-1: Verify s9_hdr_validate_bracket_evs rejects casual asymmetric shots & accepts symmetric AEB */
    {
        /* Casual single shots: 1/60s (-5.907 EV), 1/125s (-6.966 EV), 1/500s (-8.966 EV) -> asymmetric 2.00 vs 1.06 EV! */
        const double casual3[3] = {-8.965784, -6.965784, -5.906891};
        const double micro3[3]  = {-6.15, -6.00, -5.85};
        const double flat3[3]   = {0.0, 0.0, 0.0};
        const double sym1[3]    = {-1.0, 0.0, +1.0};
        const double sym2[3]    = {-2.0, 0.0, +2.0};
        const double sym13[3]   = {-7.965784, -5.906891, -3.906891}; /* 1/250s, 1/60s, 1/15s (~2.00 / 2.06 EV) */
        CHECK(!s9_hdr_validate_bracket_evs(casual3, S9_HDR_EV_AUTO), "P0-1 rejects 1/60s, 1/125s, 1/500s casual shots");
        CHECK(!s9_hdr_validate_bracket_evs(micro3,  S9_HDR_EV_AUTO), "P0-1 rejects 0.15 EV micro drift");
        CHECK(!s9_hdr_validate_bracket_evs(flat3,   S9_HDR_EV_AUTO), "P0-1 rejects flat 0 EV");
        CHECK(s9_hdr_validate_bracket_evs(sym1, S9_HDR_EV_2) &&
              s9_hdr_validate_bracket_evs(sym2, S9_HDR_EV_AUTO),
              "P0-1 accepts real +/-1 EV camera AEB even when menu EV_STEP is +/-2 EV");
        CHECK(s9_hdr_validate_bracket_evs(sym13, S9_HDR_EV_AUTO), "P0-1 accepts 1/3-stop camera quantized +/-2 EV AEB");
    }

    /* Verify s9_hdr_select_bracket_trio picks LUMIX 0/-/+ trio for +/-1 EV or +/-2 EV from a 5-shot burst */
    {
        const double burst5[5] = {0.0, -1.0, +1.0, -2.0, +2.0};
        size_t sel[3] = {0, 0, 0};
        double man_ev[3] = {0.0, 0.0, 0.0};
        bool use_man = true;
        CHECK(s9_hdr_select_bracket_trio(burst5, 5, S9_HDR_EV_1, sel, man_ev, &use_man) == S9_OK, "select +/-1 EV");
        CHECK(!use_man && sel[0] == 0u && sel[1] == 1u && sel[2] == 2u, "picked (0, -1, +1) from 5-shot AEB");
        CHECK(s9_hdr_select_bracket_trio(burst5, 5, S9_HDR_EV_2, sel, man_ev, &use_man) == S9_OK, "select +/-2 EV");
        CHECK(!use_man && sel[0] == 0u && sel[1] == 3u && sel[2] == 4u, "picked (0, -2, +2) from 5-shot AEB");

        const double flat3[3] = {0.0, 0.0, 0.0};
        CHECK(s9_hdr_select_bracket_trio(flat3, 3, S9_HDR_EV_3, sel, man_ev, &use_man) == S9_OK, "flat 3-shot +/-3 EV");
        CHECK(use_man && fabs(man_ev[0]) < 1e-6 && fabs(man_ev[1] + 3.0) < 1e-6 && fabs(man_ev[2] - 3.0) < 1e-6,
              "synthesizes LUMIX [0, -3, +3] EV when EXIF EVs are flat");
    }

    uint32_t *fb = (uint32_t *)calloc((size_t)S9_FW0210_OSD_WIDTH * S9_FW0210_OSD_HEIGHT, sizeof(uint32_t));
    CHECK(fb != NULL, "alloc osd fb");
    if (fb) {
        s9_hdr_osd_render(fb, S9_FW0210_OSD_WIDTH, S9_FW0210_OSD_HEIGHT, &mst);
        /* Top amber bar at (140, 120) and LUMIX red active camera tab at (90, 140) in GPU ABGR8888 (0xAABBGGRR)! */
        CHECK(fb[120u * S9_FW0210_OSD_WIDTH + 140u] == 0xFF00A9F2U, "OSD LUMIX amber accent bar (ABGR8888)");
        CHECK(fb[140u * S9_FW0210_OSD_WIDTH + 90u] == 0xFF2C20D4U, "OSD LUMIX red camera tab (ABGR8888)");
        /* Verify 18x18 Chinese glyph rendering on menu header ("拍摄菜单 > 机内HDR合成") */
        uint32_t cjk_lit = 0u;
        for (uint32_t tx = 160u; tx < 380u; ++tx) {
            for (uint32_t ty = 134u; ty < 154u; ++ty) {
                if (fb[ty * S9_FW0210_OSD_WIDTH + tx] == 0xFFFFFFFFU) cjk_lit++;
            }
        }
        CHECK(cjk_lit >= 80u, "18x18 Chinese menu title/row glyphs rendered crisply");
        /* Outside panel (0, 0) stays fully transparent */
        CHECK(fb[0] == 0x00000000U, "OSD outside panel stays transparent");

        /* Closed-menu HUD check: dual RW2 HDR + JPG HDR progress bars */
        mst.menu_open = false;
        mst.busy = S9_HDR_FUSING;
        mst.rw2_active = 1u;
        mst.jpg_active = 1u;
        mst.rw2_pct = 100u;
        mst.jpg_pct = 55u;
        mst.progress_pct = 62u;
        s9_hdr_osd_render(fb, S9_FW0210_OSD_WIDTH, S9_FW0210_OSD_HEIGHT, &mst);
        CHECK(fb[120u * S9_FW0210_OSD_WIDTH + 140u] == 0x00000000U, "menu panel hidden during HUD-only mode");
        CHECK((fb[66u * S9_FW0210_OSD_WIDTH + 800u] >> 24) >= 0xD0U, "top row (RW2 HDR) visible in dual HUD pill");
        CHECK((fb[114u * S9_FW0210_OSD_WIDTH + 800u] >> 24) >= 0xD0U, "second row (JPG HDR) visible in dual HUD pill");

        /* Dirty-rect HUD renderer updates rows 56..130 cleanly without touching rows outside [y0, y1) */
        mst.rw2_active = 0u;
        mst.jpg_active = 1u;
        mst.jpg_pct = 88u;
        uint32_t dy0 = 0u, dy1 = 0u;
        fb[150u * S9_FW0210_OSD_WIDTH + 100u] = 0x12345678U;
        s9_hdr_osd_render_hud_only(fb, S9_FW0210_OSD_WIDTH, S9_FW0210_OSD_HEIGHT, &mst, &dy0, &dy1);
        CHECK(dy0 == 56u && dy1 == 130u, "HUD dirty rect spans rows [56..130)");
        CHECK(fb[114u * S9_FW0210_OSD_WIDTH + 800u] == 0x00000000U, "switching dual->single HUD clears lower rows cleanly");
        CHECK(fb[150u * S9_FW0210_OSD_WIDTH + 100u] == 0x12345678U, "HUD dirty-rect render leaves row 150 untouched");

        /* P1-4 / P1-5 HUD states: S9_HDR_CLEAN_WARN & cfg_save_failed render amber/red alert pills cleanly */
        mst.busy = S9_HDR_CLEAN_WARN;
        s9_hdr_osd_render_hud_only(fb, S9_FW0210_OSD_WIDTH, S9_FW0210_OSD_HEIGHT, &mst, &dy0, &dy1);
        CHECK((fb[66u * S9_FW0210_OSD_WIDTH + 800u] >> 24) >= 0xD0U, "S9_HDR_CLEAN_WARN HUD pill visible");
        mst.busy = S9_HDR_IDLE;
        mst.cfg_save_failed = true;
        s9_hdr_osd_render_hud_only(fb, S9_FW0210_OSD_WIDTH, S9_FW0210_OSD_HEIGHT, &mst, &dy0, &dy1);
        CHECK((fb[66u * S9_FW0210_OSD_WIDTH + 800u] >> 24) >= 0xD0U, "cfg_save_failed HUD pill visible");
        mst.cfg_save_failed = false;
        free(fb);
    }

    /* 5) Verify 4-way DMA cache + 8 KiB streaming across 3 concurrent files causes 0 re-opens & 0 discard! */
    {
        size_t fsz = 128u * 1024u;
        uint8_t *fbuf = (uint8_t *)malloc(fsz);
        uint8_t *dma128 = (uint8_t *)calloc(1, 131072u);
        CHECK(fbuf != NULL && dma128 != NULL, "alloc 3-file interleaved test bufs");
        for (size_t i = 0; i < fsz; ++i) fbuf[i] = (uint8_t)((i * 73u + 19u) & 0xFFu);

        mock_rtos_file_t mf3;
        memset(&mf3, 0, sizeof(mf3));
        mf3.data = fbuf;
        mf3.len = fsz;

        s9_venus_io_stats_t st3;
        memset(&st3, 0, sizeof(st3));
        s9_venus_fs_ops_t ops3 = ops;
        ops3.user_ctx = &mf3;
        ops3.dma_buf  = dma128;
        ops3.dma_cap  = 131072u;
        ops3.stats    = &st3;

        s9_venus_file_ctx_t fc[3];
        s9_io_t fios[3];
        for (int k = 0; k < 3; ++k) {
            CHECK(s9_venus_io_open(&fc[k], &ops3, "A:\\TEST.JPG", S9_VENUS_MODE_READ, &fios[k]) == S9_OK, "open 3x");
        }
        /* Interleaved small EXIF probes across all 3 files */
        uint8_t tiny[32];
        for (int step = 0; step < 4; ++step) {
            for (int k = 0; k < 3; ++k) {
                CHECK(fios[k].seek(fios[k].ctx, step * 64, S9_SEEK_SET) == 0, "seek tiny");
                CHECK(s9_io_read_exact(&fios[k], tiny, sizeof(tiny)), "read tiny");
                CHECK(memcmp(tiny, fbuf + step * 64, sizeof(tiny)) == 0, "tiny exact");
            }
        }
        /* Followed by interleaved 8 KiB streaming across all 3 files */
        uint8_t chunk8k[8192];
        for (int blk = 0; blk < 10; ++blk) {
            int64_t off = 16384 + blk * 8192;
            for (int k = 0; k < 3; ++k) {
                if (blk == 0) CHECK(fios[k].seek(fios[k].ctx, off, S9_SEEK_SET) == 0, "seek scan start");
                CHECK(s9_io_read_exact(&fios[k], chunk8k, sizeof(chunk8k)), "read 8k");
                CHECK(memcmp(chunk8k, fbuf + off, sizeof(chunk8k)) == 0, "8k exact");
            }
        }
        CHECK(st3.opens == 3u, "3 interleaved files opened ONCE each (0 thrash re-opens!)");
        CHECK(st3.discard_bytes == 0u, "0 bytes discarded across 3 interleaved 8 KiB streams!");
        for (int k = 0; k < 3; ++k) s9_io_close(&fios[k]);
        free(dma128);
        free(fbuf);
    }
}

static void test_jpeg_fine_align_and_smp(void) {
#if defined(_WIN32)
    const char *jpaths[3] = {
        "C:\\Users\\latte\\Downloads\\S9HDR\\P1022946.jpg",
        "C:\\Users\\latte\\Downloads\\S9HDR\\P1022947.jpg",
        "C:\\Users\\latte\\Downloads\\S9HDR\\P1022948.jpg",
    };
    FILE *fp_chk = fopen(jpaths[0], "rb");
    if (!fp_chk) return;
    fclose(fp_chk);

    printf("[TEST] Pure-JPG 1:1 handheld fine alignment + 2-thread Dual-Core SMP bit-exactness...\n");

    s9_io_t jio1[3], jio2[3];
    for (int i = 0; i < 3; ++i) {
        CHECK(s9_io_stdio_open_read(jpaths[i], &jio1[i]) == S9_OK, "open real S9 JPG (1-core)");
        CHECK(s9_io_stdio_open_read(jpaths[i], &jio2[i]) == S9_OK, "open real S9 JPG (2-core)");
    }

    /* Check Exif FocalLength (0x920A) + P0-1 ExposureMode (0xA402) & Timestamp on real S9 JPEG */
    s9_jpeg_exif_t jex;
    CHECK(s9_jpeg_probe_exif(&jio1[0], &jex) == S9_OK, "probe real S9 JPG exif");
    CHECK(jex.has_exposure_mode && jex.exposure_mode == 2u, "real S9 AEB JPG has ExposureMode==2 (Auto bracket)");
    CHECK(jex.has_capture_time && jex.capture_time_ms > 0, "real S9 AEB JPG has millisecond capture timestamp");
    CHECK(jio1[0].seek(jio1[0].ctx, 0, S9_SEEK_SET) == 0, "rewind jio1[0]");

    s9_mem_io_state_t out1, out2;
    s9_io_t oio1, oio2;
    CHECK(s9_io_mem_open_write(&out1, s9_alloc_default(), 8u * 1024u * 1024u, &oio1) == S9_OK, "open out1");
    CHECK(s9_io_mem_open_write(&out2, s9_alloc_default(), 8u * 1024u * 1024u, &oio2) == S9_OK, "open out2");

    s9_alloc_tracker_t tr1, tr2;
    s9_alloc_t ta1, ta2;
    s9_alloc_tracker_init(&tr1, s9_alloc_default(), &ta1);
    s9_alloc_tracker_init(&tr2, s9_alloc_default(), &ta2);

    s9_jpeg_fuse_cfg_t jcfg1;
    s9_jpeg_fuse_cfg_default(&jcfg1);
    jcfg1.quality = 93u;
    jcfg1.auto_align = true;

    s9_jpeg_fuse_stats_t st1, st2;
    CHECK(s9_jpeg_fuse_streams(jio1, &oio1, &jcfg1, &ta1, &st1) == S9_OK, "1-core pure-JPG fuse");
    printf("  -> Real S9 P1022946..2948 1:1 JPG shifts: f0=(%d,%d) f1=(%d,%d) f2=(%d,%d) | peak_heap=%zu B\n",
           st1.shifts[0].dx, st1.shifts[0].dy,
           st1.shifts[1].dx, st1.shifts[1].dy,
           st1.shifts[2].dx, st1.shifts[2].dy,
           tr1.peak_bytes);
    CHECK(tr1.current_bytes == 0u && tr1.peak_bytes < 464u * 1024u,
          "Pure-JPG 1:1 fine align stays strictly under 464 KiB camera heap");
    CHECK(abs(st1.shifts[2].dy) >= 4 || abs(st1.shifts[1].dy) >= 4,
          "Pure-JPG 1:1 central ROI gradient search recovers real handheld shift");

    uint8_t *smp_scratch = (uint8_t *)malloc(1024u * 1024u);
    CHECK(smp_scratch != NULL, "alloc 1 MiB JPG SMP scratch");
    win32_smp_test_t wsmp;
    memset(&wsmp, 0, sizeof(wsmp));
    s9_smp_exec_t smp_exec;
    memset(&smp_exec, 0, sizeof(smp_exec));
    smp_exec.exec_ctx = &wsmp;
    smp_exec.spawn_helper = win32_smp_spawn;
    smp_exec.await_or_cancel = win32_smp_await;
    smp_exec.join_claimed = win32_smp_join;
    smp_exec.dram_scratch = smp_scratch;
    smp_exec.dram_scratch_bytes = 1024u * 1024u;

    s9_jpeg_fuse_cfg_t jcfg2 = jcfg1;
    jcfg2.smp_opt = &smp_exec;
    CHECK(s9_jpeg_fuse_streams(jio2, &oio2, &jcfg2, &ta2, &st2) == S9_OK, "2-core SMP pure-JPG fuse");
    CHECK(st2.smp_workers_used == 2u, "JPEG SMP engaged both producer & consumer threads");
    printf("  -> 2-core SMP peak_heap=%zu B\n", tr2.peak_bytes);
    CHECK(tr2.current_bytes == 0u && tr2.peak_bytes < 464u * 1024u,
          "2-core SMP pure-JPG fuse offloads carry rows to DRAM scratch (< 464 KiB heap!)");
    CHECK(out1.size == out2.size && memcmp(out1.data, out2.data, out1.size) == 0,
          "2-thread Dual-Core SMP 6000x4000 JPEG is 100% BIT-IDENTICAL to single-core!");

    /* Worst-case regression for real-camera RC=-3 OOM: BOTH f1 & f2 have dy=+1 (6+6 carry rows!) */
    s9_align_offset_t worst_sh[3] = { {0, 0, 1.0f}, {-6, 1, 1.0f}, {-11, 1, 1.0f} };
    s9_mem_io_state_t out3;
    s9_io_t oio3;
    CHECK(s9_io_mem_open_write(&out3, s9_alloc_default(), 8u * 1024u * 1024u, &oio3) == S9_OK, "open out3 mem");
    s9_alloc_tracker_t tr3;
    s9_alloc_t ta3;
    s9_alloc_tracker_init(&tr3, s9_alloc_default(), &ta3);
    s9_jpeg_fuse_cfg_t jcfg3 = jcfg2;
    jcfg3.shifts_opt = worst_sh;
    s9_jpeg_fuse_stats_t st3;
    CHECK(s9_jpeg_fuse_streams(jio2, &oio3, &jcfg3, &ta3, &st3) == S9_OK,
          "Worst-case dy=(+1,+1) 6+6 carry rows fuse succeeds");
    printf("  -> Worst-case dy=(+1,+1) 6000x4000 peak_heap=%zu B (was 541760 B > 475136 B!)\n", tr3.peak_bytes);
    CHECK(tr3.current_bytes == 0u && tr3.peak_bytes < 464u * 1024u,
          "Worst-case dy=(+1,+1) stays strictly under 464 KiB heap");
    s9_io_mem_destroy(&out3);

    /* Fast Fuse (fast_fuse=true) single-core vs 2-core SMP bit-exactness + verbatim MPF2 copy */
    s9_mem_io_state_t out_f1, out_f2;
    s9_io_t oio_f1, oio_f2;
    CHECK(s9_io_mem_open_write(&out_f1, s9_alloc_default(), 8u * 1024u * 1024u, &oio_f1) == S9_OK, "open out_f1");
    CHECK(s9_io_mem_open_write(&out_f2, s9_alloc_default(), 8u * 1024u * 1024u, &oio_f2) == S9_OK, "open out_f2");
    s9_alloc_tracker_t tr_f;
    s9_alloc_t ta_f;
    s9_alloc_tracker_init(&tr_f, s9_alloc_default(), &ta_f);
    s9_jpeg_fuse_cfg_t jcfg_f1 = jcfg1;
    jcfg_f1.fast_fuse = true;
    s9_jpeg_fuse_cfg_t jcfg_f2 = jcfg2;
    jcfg_f2.fast_fuse = true;
    s9_jpeg_fuse_stats_t st_f1, st_f2;
    CHECK(s9_jpeg_fuse_streams(jio1, &oio_f1, &jcfg_f1, s9_alloc_default(), &st_f1) == S9_OK, "1-core fast_fuse JPG");
    CHECK(s9_jpeg_fuse_streams(jio2, &oio_f2, &jcfg_f2, &ta_f, &st_f2) == S9_OK, "2-core SMP fast_fuse JPG");
    CHECK(st_f2.smp_workers_used == 2u && st_f2.mpf_preview_bytes > 0u, "fast_fuse SMP + verbatim MPF2 copy");
    CHECK(tr_f.current_bytes == 0u && tr_f.peak_bytes < 464u * 1024u, "fast_fuse SMP peak heap < 464 KiB");
    CHECK(out_f1.size == out_f2.size && memcmp(out_f1.data, out_f2.data, out_f1.size) == 0,
          "fast_fuse 2-core SMP JPEG is 100% BIT-IDENTICAL to 1-core!");
    printf("  -> fast_fuse 2-core SMP shifts: f1=(%d,%d) f2=(%d,%d) | primary=%u B | peak_heap=%zu B\n",
           st_f2.shifts[1].dx, st_f2.shifts[1].dy, st_f2.shifts[2].dx, st_f2.shifts[2].dy,
           st_f2.primary_bytes, tr_f.peak_bytes);
    s9_io_mem_destroy(&out_f1);
    s9_io_mem_destroy(&out_f2);

    /* Ultra HDR (ISO/IEC 21496-1 + GContainer XMP + Lumix-Lab-safe 2-entry MPF + 1/8-res Gain Map) */
    {
        s9_mem_io_state_t out_u1, out_u2;
        s9_io_t oio_u1, oio_u2;
        CHECK(s9_io_mem_open_write(&out_u1, s9_alloc_default(), 8u * 1024u * 1024u, &oio_u1) == S9_OK, "open out_u1");
        CHECK(s9_io_mem_open_write(&out_u2, s9_alloc_default(), 8u * 1024u * 1024u, &oio_u2) == S9_OK, "open out_u2");
        s9_alloc_tracker_t tr_u;
        s9_alloc_t ta_u;
        s9_alloc_tracker_init(&tr_u, s9_alloc_default(), &ta_u);
        s9_jpeg_fuse_cfg_t jcfg_u1 = jcfg1;
        jcfg_u1.ultra_hdr = true;
        s9_jpeg_fuse_cfg_t jcfg_u2 = jcfg2;
        jcfg_u2.ultra_hdr = true;
        s9_jpeg_fuse_stats_t st_u1, st_u2;
        CHECK(s9_jpeg_fuse_streams(jio1, &oio_u1, &jcfg_u1, s9_alloc_default(), &st_u1) == S9_OK, "1-core Ultra HDR JPG");
        CHECK(s9_jpeg_fuse_streams(jio2, &oio_u2, &jcfg_u2, &ta_u, &st_u2) == S9_OK, "2-core SMP Ultra HDR JPG");
        CHECK(st_u2.gainmap_bytes > 500u && st_u2.mpf_preview_bytes == 0u,
              "Ultra HDR emits Gain Map and omits redundant MPF2 preview (2-entry MPF)");
        CHECK(tr_u.current_bytes == 0u && tr_u.peak_bytes < 464u * 1024u, "Ultra HDR SMP peak heap < 464 KiB");
        CHECK(out_u1.size == out_u2.size && memcmp(out_u1.data, out_u2.data, out_u1.size) == 0,
              "Ultra HDR 2-core SMP JPEG is 100% BIT-IDENTICAL to 1-core!");
        /* Structural check: Lumix-Lab-safe 2-entry MPF (Primary + GainMap), Primary ISO 21496-1 APP2, flush Gain Map */
        size_t gm_off = out_u2.size - (size_t)st_u2.gainmap_bytes;
        CHECK(gm_off == (size_t)st_u2.primary_bytes &&
              out_u2.data[gm_off - 2u] == 0xFFu && out_u2.data[gm_off - 1u] == 0xD9u &&
              out_u2.data[gm_off] == 0xFFu && out_u2.data[gm_off + 1u] == 0xD8u &&
              out_u2.data[out_u2.size - 2u] == 0xFFu && out_u2.data[out_u2.size - 1u] == 0xD9u,
              "Ultra HDR Gain Map immediately follows Primary EOI with valid SOI/EOI");
        bool has_gcont = false, has_xpacket = false, has_rating = false;
        bool has_iso_pri = false, has_iso_gm = false, has_hdrgm = false, has_oplus = false;
        size_t pos_mpf = 0u;
        for (size_t p = 0; p + 28u < 65536u && p + 28u < out_u2.size; ++p) {
            if (memcmp(out_u2.data + p, "Item:Semantic=\"GainMap\"", 23u) == 0) has_gcont = true;
            if (memcmp(out_u2.data + p, "<?xpacket end='w'?>", 19u) == 0) has_xpacket = true;
            if (memcmp(out_u2.data + p, "<xmp:Rating>0</xmp:Rating>", 26u) == 0) has_rating = true;
            if (pos_mpf == 0u && memcmp(out_u2.data + p, "MPF\0II*\0", 8u) == 0) pos_mpf = p;
            if (memcmp(out_u2.data + p, "urn:iso:std:iso:ts:21496:-1", 27u) == 0) has_iso_pri = true;
        }
        CHECK(has_xpacket && has_rating, "Ultra HDR primary XMP preserves <?xpacket> + <xmp:Rating>0</xmp:Rating>");
        CHECK(pos_mpf > 0u && has_iso_pri,
              "Ultra HDR emits 2-entry APP2 MPF + Primary APP2 ISO/IEC 21496-1");
        size_t tiff_off = pos_mpf + 4u;
        uint32_t e1_attr = (uint32_t)out_u2.data[tiff_off + 66u] |
                           ((uint32_t)out_u2.data[tiff_off + 67u] << 8) |
                           ((uint32_t)out_u2.data[tiff_off + 68u] << 16) |
                           ((uint32_t)out_u2.data[tiff_off + 69u] << 24);
        uint32_t e1_sz   = (uint32_t)out_u2.data[tiff_off + 70u] |
                           ((uint32_t)out_u2.data[tiff_off + 71u] << 8) |
                           ((uint32_t)out_u2.data[tiff_off + 72u] << 16) |
                           ((uint32_t)out_u2.data[tiff_off + 73u] << 24);
        uint32_t e1_off  = (uint32_t)out_u2.data[tiff_off + 74u] |
                           ((uint32_t)out_u2.data[tiff_off + 75u] << 8) |
                           ((uint32_t)out_u2.data[tiff_off + 76u] << 16) |
                           ((uint32_t)out_u2.data[tiff_off + 77u] << 24);
        CHECK(out_u2.data[tiff_off + 30u] == 2u && out_u2.data[tiff_off + 31u] == 0u &&
              e1_attr == 0u && e1_sz == st_u2.gainmap_bytes && tiff_off + (size_t)e1_off == gm_off,
              "Ultra HDR 2-entry MPF Entry1 points directly to Gain Map with attr=0");
        for (size_t p = gm_off; p + 28u < out_u2.size; ++p) {
            if (memcmp(out_u2.data + p, "urn:iso:std:iso:ts:21496:-1", 27u) == 0) has_iso_gm = true;
            if (memcmp(out_u2.data + p, "hdrgm:Version", 13u) == 0) has_hdrgm = true;
            if (memcmp(out_u2.data + p, "hdrgm:OplusScale=\"", 18u) == 0) has_oplus = true;
        }
        CHECK(has_gcont && has_iso_gm && has_hdrgm && has_oplus,
              "Ultra HDR contains GContainer XMP + GainMap ISO 21496-1 APP2 + hdrgm/OplusScale XMP");
        printf("  -> Ultra HDR 2-core SMP: total=%zu B | gm=%u B | preview=%u B | peak_heap=%zu B\n",
               out_u2.size, st_u2.gainmap_bytes, st_u2.mpf_preview_bytes, tr_u.peak_bytes);
        s9_io_mem_destroy(&out_u1);
        s9_io_mem_destroy(&out_u2);
    }

    free(smp_scratch);
    s9_io_mem_destroy(&out1);
    s9_io_mem_destroy(&out2);
    for (int i = 0; i < 3; ++i) {
        s9_io_close(&jio1[i]);
        s9_io_close(&jio2[i]);
    }
#endif
}

static void test_crazy_luts_engine(void) {
    printf("[TEST] Crazy LUTs .cube/.cub/.vlt parser, tetrahedral resampler & 1024-slot catalog\n");

    /* 1. Synthetic 2^3 .cube with single-quoted title, #LUMIXPHOTOSTYLE, and R<->B channel swap */
    const char *cube_swap =
        "#LUMIXPHOTOSTYLE V-Log\r\n"
        "TITLE 'Test Swap'\r\n"
        "LUT_3D_SIZE 2\r\n"
        "DOMAIN_MIN 0.0 0.0 0.0\r\n"
        "DOMAIN_MAX 1.0 1.0 1.0\r\n"
        "\r\n"
        "0.0 0.0 0.0\r\n"
        "0.0 0.0 1.0\r\n"
        "0.0 1.0 0.0\r\n"
        "0.0 1.0 1.0\r\n"
        "1.0 0.0 0.0\r\n"
        "1.0 0.0 1.0\r\n"
        "1.0 1.0 0.0\r\n"
        "1.0 1.0 1.0\r\n";

    s9_lut_meta_t meta;
    float rgb2[2 * 2 * 2 * 3];
    CHECK(s9_lut_probe_header_mem((const uint8_t *)cube_swap, strlen(cube_swap), &meta) == S9_OK,
          "LUT header probe succeeds");
    CHECK(strcmp(meta.title, "Test Swap") == 0, "Single-quoted TITLE parsed");
    CHECK(meta.base_ps_id == (uint8_t)S9_PS_VLOG, "#LUMIXPHOTOSTYLE V-Log -> S9_PS_VLOG");
    CHECK(meta.lut_size == 2u, "LUT_3D_SIZE 2 parsed");

    CHECK(s9_lut_parse_mem((const uint8_t *)cube_swap, strlen(cube_swap),
                           &meta, rgb2, 2u * 2u * 2u * 3u) == S9_OK,
          "Full .cube mem parse succeeds");

    /* Verify all 6 tetrahedra on exact linear R<->B swap */
    const float test_pts[6][3] = {
        { 0.8f, 0.5f, 0.2f }, /* T1: r>=g>=b */
        { 0.8f, 0.2f, 0.5f }, /* T2: r>=b>g  */
        { 0.5f, 0.2f, 0.8f }, /* T3: b>r>=g  */
        { 0.2f, 0.5f, 0.8f }, /* T4: b>=g>r  */
        { 0.2f, 0.8f, 0.5f }, /* T5: g>b>=r  */
        { 0.5f, 0.8f, 0.2f }  /* T6: g>r>b   */
    };
    bool all_tet_ok = true;
    for (int t = 0; t < 6; ++t) {
        float out[3];
        s9_lut_eval_tetrahedral(rgb2, 2u, test_pts[t][0], test_pts[t][1], test_pts[t][2], out);
        if (fabsf(out[0] - test_pts[t][2]) > 1e-5f ||
            fabsf(out[1] - test_pts[t][1]) > 1e-5f ||
            fabsf(out[2] - test_pts[t][0]) > 1e-5f) {
            all_tet_ok = false;
        }
    }
    CHECK(all_tet_ok, "6-simplex tetrahedral eval exact across all 6 simplices");

    /* 2. Dual-LUT composition: Swap(Swap(x)) at 100% == Identity, and 50% opacity check */
    float *comp17 = (float *)malloc(S9_LUT_VENUS_TDL_NODES * 3u * sizeof(float));
    uint32_t *tdl_r = (uint32_t *)malloc(S9_LUT_VENUS_TDL_NODES * sizeof(uint32_t));
    uint32_t *tdl_g = (uint32_t *)malloc(S9_LUT_VENUS_TDL_NODES * sizeof(uint32_t));
    uint32_t *tdl_b = (uint32_t *)malloc(S9_LUT_VENUS_TDL_NODES * sizeof(uint32_t));
    CHECK(comp17 && tdl_r && tdl_g && tdl_b, "LUT test buffers allocated");
    if (comp17 && tdl_r && tdl_g && tdl_b) {
        CHECK(s9_lut_compose(rgb2, 2u, 100u, rgb2, 2u, 100u, comp17, 17u) == S9_OK,
              "Dual-LUT compose succeeds");
        CHECK(s9_lut_resample_to_venus_tdl17(comp17, 17u, tdl_r, tdl_g, tdl_b) == S9_OK,
              "Venus 17^3 TDL resample succeeds");
        /* Node (r=16, g=8, b=0) should be exact identity: R=2^21-1, G=~2^20, B=0 */
        size_t idx = (0u * 17u + 8u) * 17u + 16u;
        CHECK(tdl_r[idx] == S9_LUT_VENUS_TDL_MAX_VAL &&
              tdl_b[idx] == 0u &&
              tdl_g[idx] >= 1048575u && tdl_g[idx] <= 1048576u,
              "Swap(Swap(x)) -> Venus 21-bit TDL identity exact");

        /* Opacity 50% on Swap: (1, 0, 0) -> (0.5, 0, 0.5) */
        float rgb2_op[2 * 2 * 2 * 3];
        memcpy(rgb2_op, rgb2, sizeof(rgb2));
        s9_lut_apply_opacity(rgb2_op, 2u, 50u);
        float mid[3];
        s9_lut_eval_tetrahedral(rgb2_op, 2u, 1.0f, 0.0f, 0.0f, mid);
        CHECK(fabsf(mid[0] - 0.5f) < 1e-5f && fabsf(mid[1]) < 1e-5f && fabsf(mid[2] - 0.5f) < 1e-5f,
              "50% opacity blends cleanly with identity");
    }

    /* 3. Panasonic VariCam .vlt 12-bit integer format (0..4095) */
    const char *vlt_mini =
        "LUT_3D_SIZE 2\n"
        "LUT_3D_INPUT_RANGE 0 4095\n"
        "0 0 0\n4095 0 0\n0 4095 0\n4095 4095 0\n"
        "0 0 4095\n4095 0 4095\n0 4095 4095\n4095 4095 4095\n";
    float vlt_rgb[2 * 2 * 2 * 3];
    CHECK(s9_lut_parse_mem((const uint8_t *)vlt_mini, strlen(vlt_mini), &meta, vlt_rgb, 24u) == S9_OK,
          "Panasonic .vlt 12-bit integer parse succeeds");
    CHECK(meta.is_vlt == 1u && fabsf(vlt_rgb[23] - 1.0f) < 1e-5f && fabsf(vlt_rgb[0]) < 1e-5f,
          ".vlt normalized to [0..1]");

    /* 4. 1024-slot SD catalog: capacity, dedup, INDEX.TXT parsing, and sorting */
    s9_lut_entry_t *entries = (s9_lut_entry_t *)malloc(S9_LUT_MAX_SLOTS * sizeof(s9_lut_entry_t));
    CHECK(entries != NULL && sizeof(s9_lut_entry_t) == 128u, "Catalog entry is exact 128 bytes (128 KiB for 1024)");
    if (entries) {
        s9_lut_catalog_t cat;
        s9_lut_catalog_init(&cat, entries, S9_LUT_MAX_SLOTS);
        const char *idx_txt =
            "# Crazy LUTs index\r\n"
            "FILM/KD2383.cub|Kodak 2383|VLOG\r\n"
            "FJ3513.cub|Fuji 3513|STD\r\n"
            "FJ3513.CUB|Duplicate Ignored|STD\r\n"
            "README.txt|Skipped Non-LUT|STD\r\n"
            "VARICAM.vlt||LOGC3\r\n";
        uint16_t added = s9_lut_catalog_parse_index(&cat, idx_txt, strlen(idx_txt));
        CHECK(added == 3u && cat.count == 3u, "INDEX.TXT parsed 3 unique supported LUTs");
        s9_lut_catalog_sort(&cat);
        CHECK(strcmp(cat.entries[0].rel_path, "FILM\\KD2383.cub") == 0 &&
              cat.entries[0].base_ps_id == (uint8_t)S9_PS_VLOG,
              "Catalog normalized slash & sorted alphabetically");
        CHECK(strcmp(cat.entries[1].rel_path, "FJ3513.cub") == 0 &&
              strcmp(cat.entries[2].title, "VARICAM") == 0 &&
              (cat.entries[2].flags & S9_LUT_FLAG_VLT) != 0u,
              "Catalog derived .vlt title and flag");

        /* Fill remaining slots up to 1024 */
        char fname[32];
        for (uint32_t i = cat.count; i < S9_LUT_MAX_SLOTS; ++i) {
            snprintf(fname, sizeof(fname), "LUT_%04u.cube", i);
            CHECK(s9_lut_catalog_add(&cat, fname, NULL, (uint8_t)S9_PS_VLOG, 33u, 0u) == S9_OK,
                  "Catalog accepts up to 1024 entries");
        }
        CHECK(cat.count == 1024u, "Catalog reached full 1024 slots");
        CHECK(s9_lut_catalog_add(&cat, "OVERFLOW.cube", NULL, 0u, 33u, 0u) == S9_ERR_RANGE,
              "Catalog rejects 1025th entry with S9_ERR_RANGE");
        free(entries);
    }

#ifdef _WIN32
    /* 5. Real user .cub file streaming test (if present in Downloads\LUTS) */
    {
        s9_io_t fio;
        if (s9_io_stdio_open_read("C:\\Users\\latte\\Downloads\\LUTS\\FJ3513.cub", &fio) == S9_OK) {
            float *cube33 = (float *)malloc(S9_LUT_VENUS_CUBE33_NODES * 3u * sizeof(float));
            uint16_t *u16_33 = (uint16_t *)malloc(S9_LUT_VENUS_CUBE33_NODES * 3u * sizeof(uint16_t));
            CHECK(cube33 != NULL && u16_33 != NULL, "33^3 real .cub buffers allocated");
            if (cube33 && u16_33 && tdl_r && tdl_g && tdl_b) {
                CHECK(s9_lut_parse_io(&fio, &meta, cube33, S9_LUT_VENUS_CUBE33_NODES * 3u) == S9_OK,
                      "Real FJ3513.cub streaming parse succeeded");
                CHECK(strcmp(meta.title, "Fuji 3513") == 0 && meta.lut_size == 33u,
                      "Real FJ3513.cub title='Fuji 3513' size=33");
                CHECK(s9_lut_resample_to_u16(cube33, 33u, 33u, 65535u, u16_33) == S9_OK,
                      "Real FJ3513.cub -> 33^3 u16 succeeded");
                CHECK(s9_lut_resample_to_venus_tdl17(cube33, 33u, tdl_r, tdl_g, tdl_b) == S9_OK,
                      "Real FJ3513.cub -> Venus 17^3 21-bit TDL succeeded");
                printf("  -> Real FJ3513.cub verified: title='%s', N=%u, TDL[0]=(%u,%u,%u)\n",
                       meta.title, meta.lut_size, tdl_r[0], tdl_g[0], tdl_b[0]);
            }
            free(cube33);
            free(u16_33);
            s9_io_close(&fio);
        }
    }
#endif

    free(comp17);
    free(tdl_r);
    free(tdl_g);
    free(tdl_b);
}

static void test_crazy_lut_manager_and_browser(void) {
    printf("[Test] Crazy LUTs RAM manager, hook dispatch, DFS parser, and Tab 1 browser...\n");

    uint8_t *pool = (uint8_t *)malloc(S9_FW0210_CRAZY_LUT_BYTES);
    uint8_t *scratch = (uint8_t *)malloc(0x100000u);
    CHECK(pool != NULL && scratch != NULL, "Allocated Crazy LUT test buffers");

    s9_crazy_lut_reset_runtime(&g_crazy_lut);
    CHECK(s9_crazy_lut_init(&g_crazy_lut, pool, S9_FW0210_CRAZY_LUT_BYTES) == S9_OK,
          "s9_crazy_lut_init succeeded in 512 KiB pool");
    CHECK(g_crazy_lut.initialized && g_crazy_lut.catalog.capacity == S9_LUT_MAX_SLOTS,
          "Catalog initialized for 1024 slots");

    /* Build a small valid 2x2x2 .cube in memory */
    const char *cube_good =
        "TITLE \"Test Warm\"\n"
        "LUT_3D_SIZE 2\n"
        "0.0 0.0 0.0\n"
        "1.0 0.1 0.0\n"
        "0.0 1.0 0.0\n"
        "1.0 1.0 0.0\n"
        "0.0 0.0 0.9\n"
        "1.0 0.1 0.9\n"
        "0.0 1.0 0.9\n"
        "1.0 1.0 0.9\n";

    /* Load into ch 0 (AUTO slot = 0) and ch 1 (explicit slot 7) */
    CHECK(s9_crazy_lut_load_from_memory(&g_crazy_lut, 0u, (const uint8_t *)cube_good,
                                        strlen(cube_good), "warm.cube", 0, scratch, 0x100000u) == S9_OK,
          "Loaded valid .cube into LUT1 (AUTO slot)");
    s9_crazy_lut_set_target_slot(&g_crazy_lut, 1u, 7u);
    CHECK(s9_crazy_lut_load_from_memory(&g_crazy_lut, 1u, (const uint8_t *)cube_good,
                                        strlen(cube_good), "warm2.cube", 1, scratch, 0x100000u) == S9_OK,
          "Loaded valid .cube into LUT2 (slot 7)");

    /* Hook dispatch: verified from 0x11CB63F30 — user LUT slots passed to 0x11CB69730/0x11CB69770
       are 1-based 1..39 (Sample LUTs use lut_type == 2). */
    s9_fw0210_lut_obj_t *loaded_s1 = (s9_fw0210_lut_obj_t *)s9_crazy_lut_dispatch_load(&g_crazy_lut, 0u, 1u);
    CHECK(loaded_s1 != NULL && s9_crazy_lut_effective_slot(&g_crazy_lut, 0u) == 1u,
          "Unpinned AUTO LUT1 intercepts user slot 1");
    s9_fw0210_lut_obj_t *loaded0 = (s9_fw0210_lut_obj_t *)s9_crazy_lut_dispatch_load(&g_crazy_lut, 0u, 3u);
    CHECK(loaded0 != NULL, "Unpinned AUTO LUT1 intercepts user slot 3");
    CHECK(loaded0->slot == S9_CRAZY_LUT_OBJ_IMMORTAL_SLOT && loaded0->grid_size == 33u,
          "Injected object has immortal slot=0xFE and grid_size=33");
    CHECK(s9_crazy_lut_effective_slot(&g_crazy_lut, 0u) == 3u, "AUTO LUT1 tracked effective_slot=3");
    CHECK(loaded0->rgb[S9_CRAZY_LUT_RGB_COUNT - 3u] == 65535u,
          "Injected 33^3 cube white corner R == 65535");

    /* Pinned AUTO slot (auto_bound_slot=4) overrides ONLY slot 4, keeping other 38 built-in NAND slots intact! */
    g_crazy_lut.ch[0].auto_bound_slot = 4u;
    CHECK(s9_crazy_lut_dispatch_load(&g_crazy_lut, 0u, 4u) == g_crazy_lut.ch[0].obj,
          "Pinned AUTO LUT1 intercepts bound slot 4");
    CHECK(s9_crazy_lut_dispatch_load(&g_crazy_lut, 0u, 2u) == NULL,
          "Pinned AUTO LUT1 leaves built-in NAND slot 2 untouched");
    g_crazy_lut.ch[0].auto_bound_slot = 0u;

    /* Explicit LUT2 (slot 7) overrides cleanly; Sample LUT (lut_type == 2) passes through */
    CHECK(s9_crazy_lut_dispatch_load(&g_crazy_lut, 0u, 7u) == g_crazy_lut.ch[1].obj,
          "Explicit LUT2 intercepts user slot 7");
    CHECK(s9_crazy_lut_dispatch_load(&g_crazy_lut, 2u, 1u) == NULL,
          "Sample LUT (lut_type=2) passes through to stock FW");

    /* Generation hook returns non-zero gen for active slots and 0 (passthrough) for inactive */
    uint32_t g7 = s9_crazy_lut_dispatch_gen(&g_crazy_lut, 7u);
    CHECK(g7 >= 1u && g7 <= 255u, "Gen hook returns non-zero generation for user slot 7");
    CHECK(s9_crazy_lut_dispatch_gen(&g_crazy_lut, 12u) != 0u,
          "Unpinned AUTO LUT1 dynamically tracks user slot 12");

    /* Atomic failure safety: corrupt .cube must NOT destroy previously active LUT1 */
    const char *cube_bad = "LUT_3D_SIZE 33\nnot_a_number\n";
    CHECK(s9_crazy_lut_load_from_memory(&g_crazy_lut, 0u, (const uint8_t *)cube_bad,
                                        strlen(cube_bad), "bad.cube", 2, scratch, 0x100000u) != S9_OK,
          "Corrupt .cube cleanly rejected");
    CHECK(g_crazy_lut.ch[0].active && strcmp(g_crazy_lut.ch[0].active_filename, "warm.cube") == 0,
          "Previous LUT1 remains intact after failed load");

    /* Unloading LUT1 restores stock passthrough for slot 3 while LUT2 stays active on slot 7 */
    s9_crazy_lut_unload(&g_crazy_lut, 0u);
    CHECK(s9_crazy_lut_dispatch_load(&g_crazy_lut, 0u, 3u) == NULL,
          "Unloaded LUT1 passes user slot 3 to stock FW");
    CHECK(s9_crazy_lut_dispatch_gen(&g_crazy_lut, 12u) == 0u,
          "Unloaded user slot 12 passes through gen hook");
    CHECK(s9_crazy_lut_dispatch_load(&g_crazy_lut, 0u, 7u) == g_crazy_lut.ch[1].obj,
          "LUT2 still active on user slot 7");
    s9_crazy_lut_unload(&g_crazy_lut, 1u);

    /* DFS_FindFirst 0x438 entry extractor: ASCII + UTF-16LE + sorting */
    uint8_t dfs_entry[S9_FW0210_DFS_FIND_ENTRY_BYTES];
    char extracted[S9_LUT_PATH_MAX];
    memset(dfs_entry, 0, sizeof(dfs_entry));
    memcpy(dfs_entry + 0x00, "FJ3513.cub", 10u);
    CHECK(s9_crazy_lut_extract_dfs_name(dfs_entry, extracted, sizeof(extracted)) &&
          strcmp(extracted, "FJ3513.cub") == 0,
          "DFS extractor parsed ASCII filename at +0x00");

    memset(dfs_entry, 0, sizeof(dfs_entry));
    const char *u16_src = "Velvia50.cube";
    for (size_t i = 0; u16_src[i] != '\0'; ++i) {
        dfs_entry[0x10u + i * 2u] = (uint8_t)u16_src[i];
        dfs_entry[0x10u + i * 2u + 1u] = 0u;
    }
    CHECK(s9_crazy_lut_extract_dfs_name(dfs_entry, extracted, sizeof(extracted)) &&
          strcmp(extracted, "Velvia50.cube") == 0,
          "DFS extractor parsed UTF-16LE filename");

    /* DFS directory extraction (FAT ATTR_DIRECTORY = 0x10) */
    memset(dfs_entry, 0, sizeof(dfs_entry));
    memcpy(dfs_entry + 0x00, "FujiFilm", 8u);
    dfs_entry[S9_FW0210_DFS_FIND_ATTR_OFF] = 0x10u;
    bool dfs_is_dir = false;
    CHECK(s9_crazy_lut_extract_dfs_entry(dfs_entry, extracted, sizeof(extracted), &dfs_is_dir) &&
          dfs_is_dir && strcmp(extracted, "FujiFilm") == 0,
          "DFS extractor parsed subdirectory (attr=0x10) cleanly");
    CHECK(!s9_crazy_lut_extract_dfs_name(dfs_entry, extracted, sizeof(extracted)),
          "Legacy DFS filename extractor still skips directories");

    /* Chinese UTF-8 filename & Chinese UTF-8 subdirectory extraction */
    {
        const char *cn_dir = "\xE8\x83\xB6\xE7\x89\x87\xE6\xA8\xA1\xE6\x8B\x9F"; /* 胶片模拟 */
        memset(dfs_entry, 0, sizeof(dfs_entry));
        memcpy(dfs_entry + 0x00, cn_dir, strlen(cn_dir));
        dfs_entry[S9_FW0210_DFS_FIND_ATTR_OFF] = 0x10u;
        dfs_is_dir = false;
        CHECK(s9_crazy_lut_extract_dfs_entry(dfs_entry, extracted, sizeof(extracted), &dfs_is_dir) &&
              dfs_is_dir && strcmp(extracted, cn_dir) == 0,
              "DFS extractor parsed UTF-8 Chinese subdirectory name");

        const char *cn_lut = "\xE5\xAF\x8C\xE5\xA3\xAB\xE8\xB4\x9F\xE7\x89\x87.cube"; /* 富士负片.cube */
        memset(dfs_entry, 0, sizeof(dfs_entry));
        memcpy(dfs_entry + 0x00, cn_lut, strlen(cn_lut));
        dfs_is_dir = true;
        CHECK(s9_crazy_lut_extract_dfs_entry(dfs_entry, extracted, sizeof(extracted), &dfs_is_dir) &&
              !dfs_is_dir && strcmp(extracted, cn_lut) == 0,
              "DFS extractor parsed UTF-8 Chinese .cube filename");

        /* UTF-16LE Chinese .cube filename -> UTF-8 conversion */
        memset(dfs_entry, 0, sizeof(dfs_entry));
        const uint16_t cn_u16[] = { 0x5BCCu, 0x58EBu, '.', 'c', 'u', 'b', 'e', 0u }; /* 富士.cube */
        for (size_t i = 0u; cn_u16[i] != 0u; ++i) {
            dfs_entry[i * 2u]     = (uint8_t)(cn_u16[i] & 0xFFu);
            dfs_entry[i * 2u + 1u] = (uint8_t)(cn_u16[i] >> 8);
        }
        dfs_is_dir = true;
        CHECK(s9_crazy_lut_extract_dfs_entry(dfs_entry, extracted, sizeof(extracted), &dfs_is_dir) &&
              !dfs_is_dir && strcmp(extracted, "\xE5\xAF\x8C\xE5\xA3\xAB.cube") == 0,
              "DFS extractor converted UTF-16LE Chinese .cube filename to UTF-8");
    }

    /* External S9FT v2 (24x24) font registration & O(1) Chinese glyph rendering */
    {
        uint8_t mini_font[16u + 72u];
        memset(mini_font, 0, sizeof(mini_font));
        mini_font[0] = 'S'; mini_font[1] = '9'; mini_font[2] = 'F'; mini_font[3] = 'T';
        mini_font[4] = 2u;  mini_font[6] = 24u; mini_font[8] = 24u;
        mini_font[10] = 0xCCu; mini_font[11] = 0x5Bu; /* first_cp = 0x5BCC (富) */
        mini_font[12] = 1u;                           /* count = 1 */
        memset(mini_font + 16u, 0xFF, 72u);           /* solid 24x24 test glyph */
        s9_hdr_osd_set_ext_font(mini_font, sizeof(mini_font));
        s9_hdr_osd_set_ext_font(NULL, 0u);
    }

    /* Favorites FAVORITE.TXT parse / toggle / serialize round-trip */
    {
        const char *fav_txt = "# header\r\nFuji/Alpha.cub\r\n\xE5\xBE\x95\xE5\x8D\xA1\\Test.cube\r\n../evil.cube\r\n";
        CHECK(s9_crazy_lut_fav_parse(&g_crazy_lut, fav_txt, strlen(fav_txt)) == 2u,
              "FAVORITE.TXT parser loaded 2 valid entries and rejected traversal");
        CHECK(s9_crazy_lut_is_fav(&g_crazy_lut, "Fuji\\Alpha.cub"),
              "FAVORITE.TXT normalized slashes and matched case-insensitively");
        CHECK(s9_crazy_lut_fav_toggle(&g_crazy_lut, "Fuji\\Alpha.cub") == -1 && g_crazy_lut.fav_count == 1u,
              "Toggle removed existing favorite");
        CHECK(s9_crazy_lut_fav_toggle(&g_crazy_lut, "Alpha.cub") == +1 && g_crazy_lut.fav_count == 2u,
              "Toggle added new favorite");
        char fmt[512];
        size_t flen = s9_crazy_lut_fav_format(&g_crazy_lut, fmt, sizeof(fmt));
        CHECK(flen > 0u && strstr(fmt, "Alpha.cub\r\n") != NULL,
              "FAVORITE.TXT formatter serialized favorites cleanly");
        g_crazy_lut.fav_count = 0u;
    }

    /* Populate directory + 25 LUT entries out of order and verify dirs sort ahead of files */
    g_crazy_lut.catalog.count = 0u;
    CHECK(s9_lut_catalog_add(&g_crazy_lut.catalog, "zeta.cube", "Zeta", 0u, 33u, 0u) == S9_OK,
          "Add zeta");
    CHECK(s9_lut_catalog_add(&g_crazy_lut.catalog, "Fuji", "Fuji", 0u, 0u, S9_LUT_FLAG_DIR) == S9_OK,
          "Add Fuji subdir");
    CHECK(s9_lut_catalog_add(&g_crazy_lut.catalog, "Alpha.cub", "Alpha", 0u, 33u, 0u) == S9_OK,
          "Add Alpha");
    for (uint32_t i = 2u; i < 25u; ++i) {
        char fn[32];
        snprintf(fn, sizeof(fn), "Film_%02u.vlt", i);
        CHECK(s9_lut_catalog_add(&g_crazy_lut.catalog, fn, NULL, 0u, 17u, S9_LUT_FLAG_VLT) == S9_OK,
              "Add Film entry");
    }
    s9_lut_catalog_sort(&g_crazy_lut.catalog);
    CHECK((g_crazy_lut.catalog.entries[0].flags & S9_LUT_FLAG_DIR) != 0u &&
          strcmp(g_crazy_lut.catalog.entries[0].rel_path, "Fuji") == 0 &&
          strcmp(g_crazy_lut.catalog.entries[1].rel_path, "Alpha.cub") == 0 &&
          strcmp(g_crazy_lut.catalog.entries[25].rel_path, "zeta.cube") == 0,
          "Catalog Shell-sort orders directories first, then filenames case-insensitively");

    /* Independent Left Floating Sidebar + Multi-Level Directory + Live Preview + Native LUT Handoff */
    s9_hdr_menu_state_t mst;
    s9_hdr_menu_init(&mst);
    /* Verify strict decoupling: DEL+Q opens pure HDR menu; LUT key inside HDR menu does nothing */
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_MENU) && mst.menu_open &&
          mst.active_tab == (uint8_t)S9_MENU_TAB_HDR,
          "DEL+Q (S9_KEY_MENU) opens pure HDR menu");
    CHECK(!s9_hdr_menu_handle_key(&mst, S9_KEY_LUT_NATIVE) && mst.active_tab == (uint8_t)S9_MENU_TAB_HDR,
          "LUT key inside HDR menu does NOT switch to LUT sidebar");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_BACK) && !mst.menu_open,
          "BACK closes HDR menu");

    /* Long-press LUT opens Left Floating Sidebar directly and captures pre-open snapshot */
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_OPEN_LUT) && mst.menu_open &&
          mst.active_tab == (uint8_t)S9_MENU_TAB_LUT && mst.lut_snapshot_valid,
          "S9_KEY_OPEN_LUT opens Left Floating LUT Sidebar and captures snapshot");
    /* LEFT at root LUTS\ stays inside LUT sidebar (never jumps to HDR menu!) */
    CHECK(!s9_hdr_menu_handle_key(&mst, S9_KEY_LEFT) && mst.active_tab == (uint8_t)S9_MENU_TAB_LUT,
          "LEFT at root stays in LUT sidebar (strictly decoupled from HDR)");
    /* Root row 0 = [★ 收藏], row 1 = [OFF], row 2 = [目录] Fuji, row 3 = Alpha.cub */
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_DOWN) && mst.lut_cursor == 1u && mst.lut_preview_requested,
          "Row 1 ([OFF]) queues stock LUT preview");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_DOWN) && mst.lut_cursor == 2u && !mst.lut_preview_requested,
          "Moving onto [目录] Fuji (row 2) does NOT trigger LUT preview flicker");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && mst.lut_dir_enter_requested &&
          strcmp(mst.lut_dir_target, "Fuji") == 0,
          "RIGHT on [目录] Fuji requests entering subdirectory");
    mst.lut_dir_enter_requested = false;
    /* Verify directory push/pop stack preserves cursor & scroll cleanly */
    CHECK(s9_crazy_lut_enter_dir(&g_crazy_lut, "Fuji", mst.lut_cursor, mst.lut_scroll, NULL, NULL, 0u) &&
          g_crazy_lut.dir_depth == 1u && strcmp(g_crazy_lut.cur_dir, "Fuji") == 0,
          "Enter subdirectory pushes dir_depth=1 and cur_dir='Fuji'");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_LEFT) && mst.lut_dir_leave_requested,
          "LEFT inside subdir requests returning to parent directory");
    mst.lut_dir_leave_requested = false;
    uint16_t popped_cur = 0u, popped_scr = 0u;
    CHECK(s9_crazy_lut_leave_dir(&g_crazy_lut, &popped_cur, &popped_scr, NULL, NULL, 0u) &&
          g_crazy_lut.dir_depth == 0u && g_crazy_lut.cur_dir[0] == '\0' && popped_cur == 2u,
          "Leave subdirectory restores root cur_dir='' and saved cursor=2");

    /* Step down onto Alpha.cub (row 3) -> queues live preview & toggles favorite */
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_DOWN) && mst.lut_cursor == 3u &&
          mst.lut_preview_requested && mst.lut_apply_idx == 1,
          "DOWN onto Alpha.cub (row 3) queues debounced real-time preview for catalog_idx=1");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_FAV_TOGGLE) && mst.lut_fav_save_requested &&
          mst.lut_status == 4u && s9_crazy_lut_is_fav(&g_crazy_lut, "Alpha.cub"),
          "Long-press SET / Q adds Alpha.cub to Favorites and requests FAVORITE.TXT save");
    mst.lut_fav_save_requested = false;

    /* Render Large-Font Left Floating Sidebar on 960x640: right 54% full-height Live View is 100% transparent! */
    uint32_t *fb = (uint32_t *)calloc(960u * 640u, sizeof(uint32_t));
    CHECK(fb != NULL, "Allocated 960x640 OSD framebuffer");
    s9_hdr_osd_render(fb, 960u, 640u, &mst);
    CHECK(fb[320u * 960u + 700u] == 0x00000000u,
          "Right 54% full-height Live Viewfinder is 100% transparent (alpha=0)");
    CHECK(fb[20u * 960u + 140u] == S9_OSD_RGBA(0xF2, 0xA9, 0x00, 0xFF),
          "Left floating sidebar top amber accent stripe rendered at y=20");
    free(fb);

    /* Enter virtual [★ 收藏] view at row 0 -> preview & leave cleanly */
    mst.lut_cursor = 0u;
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_RIGHT) && g_crazy_lut.in_fav_view == 1u &&
          mst.lut_preview_requested && mst.lut_apply_idx == -2 &&
          strcmp(mst.lut_apply_rel_path, "Alpha.cub") == 0,
          "RIGHT on row 0 ([★ 收藏]) enters virtual Favorites view and previews Alpha.cub");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_LUT_NATIVE) && mst.lut_commit_requested &&
          mst.lut_open_native_requested && !mst.menu_open && !mst.lut_snapshot_valid &&
          mst.lut_apply_idx == -2 && strcmp(mst.lut_apply_rel_path, "Alpha.cub") == 0,
          "Short-press LUT inside Favorites commits favorite and hands off to native Panasonic LUT UI");
    g_crazy_lut.in_fav_view = 0u;

    /* SET also commits highlighted LUT and closes sidebar back to shooting */
    s9_hdr_menu_init(&mst);
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_OPEN_LUT) &&
          s9_hdr_menu_handle_key(&mst, S9_KEY_DOWN) &&
          s9_hdr_menu_handle_key(&mst, S9_KEY_DOWN) &&
          s9_hdr_menu_handle_key(&mst, S9_KEY_DOWN) &&
          s9_hdr_menu_handle_key(&mst, S9_KEY_OK) && mst.lut_commit_requested &&
          !mst.lut_open_native_requested && !mst.menu_open && mst.lut_apply_idx == 1,
          "SET on LUT file (row 3) commits choice and closes sidebar without native LUT handoff");

    /* Security hardening: path-traversal / dotfile / colon rejection & NaN/Inf float safety */
    CHECK(s9_lut_catalog_add(&g_crazy_lut.catalog, "..\\S9HDR.DAT", NULL, 0u, 33u, 0u) == S9_ERR_INVALID_ARG,
          "Catalog rejects ..\\ path traversal");
    CHECK(s9_lut_catalog_add(&g_crazy_lut.catalog, "sub/../../x.cube", NULL, 0u, 33u, 0u) == S9_ERR_INVALID_ARG,
          "Catalog rejects nested .. traversal");
    CHECK(s9_lut_catalog_add(&g_crazy_lut.catalog, "A:evil.cube", NULL, 0u, 33u, 0u) == S9_ERR_INVALID_ARG,
          "Catalog rejects drive-letter colon");
    CHECK(s9_lut_catalog_add(&g_crazy_lut.catalog, "._mac.cube", NULL, 0u, 33u, 0u) == S9_ERR_INVALID_ARG,
          "Catalog rejects macOS AppleDouble dotfile");
    {
        const char *cube_extreme =
            "LUT_3D_SIZE 2\n"
            "DOMAIN_MIN -1e500 -1e500 -1e500\n"
            "DOMAIN_MAX  1e500  1e500  1e500\n"
            "0 0 0\n1e500 0 0\n0 1e500 0\n1 1 0\n"
            "0 0 1\n1 0 1\n0 1 1\n1 1 1\n";
        s9_lut_meta_t m_ext;
        float ext_buf[2u * 2u * 2u * 3u];
        CHECK(s9_lut_parse_mem((const uint8_t *)cube_extreme, strlen(cube_extreme),
                               &m_ext, ext_buf, 2u * 2u * 2u * 3u) == S9_OK,
              "Extreme exponent .cube parses without Inf/NaN poisoning");
        float out_nan[3] = { -1.0f, -1.0f, -1.0f };
        volatile float z = 0.0f;
        float nan_val = z / z;
        s9_lut_eval_tetrahedral(ext_buf, 2u, nan_val, nan_val, nan_val, out_nan);
        CHECK(out_nan[0] >= 0.0f && out_nan[0] <= 1.0f &&
              out_nan[1] >= 0.0f && out_nan[1] <= 1.0f &&
              out_nan[2] >= 0.0f && out_nan[2] <= 1.0f,
              "NaN input to tetrahedral LUT evaluator clamps safely to [0,1]");
    }

    /* Long-press LUT (S9_KEY_OPEN_LUT) + BACK cancels preview and requests snapshot restore */
    s9_hdr_menu_init(&mst);
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_OPEN_LUT) && mst.menu_open &&
          mst.active_tab == (uint8_t)S9_MENU_TAB_LUT && mst.lut_snapshot_valid,
          "S9_KEY_OPEN_LUT opens bottom bar and snapshots pre-open LUT");
    CHECK(s9_hdr_menu_handle_key(&mst, S9_KEY_BACK) && !mst.menu_open &&
          mst.lut_cancel_requested && mst.active_tab == (uint8_t)S9_MENU_TAB_HDR,
          "BACK closes bottom bar and triggers cancel-restore to pre-open LUT");

    /* Backup-sync guard must sanitize caller-supplied stack/temp LUT table copies before 0x11C8C4950 writes backup */
    {
        uint8_t *fake_tbl = (uint8_t *)calloc(1u, 3u * (size_t)S9_FW0210_UI_LUT_ROW_STRIDE + 64u);
        CHECK(fake_tbl != NULL, "alloc fake_tbl");
        if (fake_tbl) {
            uint16_t *row1_name = (uint16_t *)(fake_tbl + S9_FW0210_LUT_BACKUP_NAME_OFF +
                                               1u * (size_t)S9_FW0210_UI_LUT_ROW_STRIDE);
            row1_name[0] = 'B'; row1_name[1] = 'l'; row1_name[2] = 'o'; row1_name[3] = 'o'; row1_name[4] = 'm'; row1_name[5] = 0u;
            memset(g_crazy_lut.saved_name_utf16, 0, sizeof(g_crazy_lut.saved_name_utf16));
            g_crazy_lut.saved_name_utf16[0] = 'S'; g_crazy_lut.saved_name_utf16[1] = 't';
            g_crazy_lut.saved_name_utf16[2] = 'k'; g_crazy_lut.saved_name_utf16[3] = 0u;
            g_crazy_lut.name_override_ui_row = 1u;
            g_crazy_lut.name_override_active = 1u;
            s9_crazy_lut_sync_pre_c(fake_tbl);
            CHECK(row1_name[0] == 'S' && row1_name[1] == 't' && row1_name[2] == 'k' && row1_name[3] == 0u,
                  "s9_crazy_lut_sync_pre_c sanitizes caller's temp LUT table buffer before backup copy");
            g_crazy_lut.name_override_active = 0u;
            free(fake_tbl);
        }
    }

    /* Clean up global manager state so subsequent tests start fresh */
    s9_crazy_lut_reset_runtime(&g_crazy_lut);
    free(scratch);
    free(pool);
}

int main(void) {
    test_rw2_pack_unpack_roundtrip();
    test_hdr_fusion_14bit_and_12bit();
    test_alignment_block_and_gyro();
    test_peak_memory_full_s9_width();
    test_rw2_v8_streaming_decoder();
    test_rw2_v8_encoder_and_hdr_fusion();
    test_venus_fw0210_platform_and_menu();
    test_jpeg_fine_align_and_smp();
    test_crazy_luts_engine();
    test_crazy_lut_manager_and_browser();

    if (g_failures == 0) {
        printf("\nALL TESTS PASSED.\n");
        return 0;
    }
    fprintf(stderr, "\n%d TEST FAILURE(S).\n", g_failures);
    return 1;
}
