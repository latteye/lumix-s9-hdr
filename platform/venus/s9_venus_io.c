#include "s9_venus_io.h"
#include "s9hdr/s9hdr.h"

#include <string.h>

bool s9_venus_verify_fw0210_anchor(uint64_t observed_anchor_word) {
    return observed_anchor_word == S9_FW0210_P09_ANCHOR_VALUE;
}

static uint32_t venus_slot_open(s9_venus_file_ctx_t *f, s9_venus_handle_slot_t *s) {
    memset(s->file_obj, 0, sizeof(s->file_obj));
    uint32_t st = f->ops->file_open(f->ops->user_ctx, s->file_obj, f->path, f->mode);
    if (st == 0U) {
        s->is_open = true;
        s->phys_pos = 0;
        if (f->ops->stats) f->ops->stats->opens += 1u;
    } else {
        s->is_open = false;
        s->phys_pos = 0;
    }
    return st;
}

static uint32_t venus_slot_close(s9_venus_file_ctx_t *f, s9_venus_handle_slot_t *s) {
    if (!s->is_open) return 0U;
    uint32_t st = 0U;
    if (f->ops && f->ops->file_close) {
        st = f->ops->file_close(f->ops->user_ctx, s->file_obj);
    }
    s->is_open = false;
    s->phys_pos = 0;
    return st;
}

/*
 * Low-level read from a specific slot.
 * When ops->dma_buf is supplied, EVERY FILE_READ lands exclusively inside the
 * 64-byte-aligned static DMA buffer (never touching stack or unaligned heap!).
 */
#define S9_VENUS_DMA_WAYS 4U

typedef struct s9_venus_dma_cache {
    const uint8_t *buf;
    const s9_venus_file_ctx_t *owner;
    int64_t off;
    size_t len;
    uint32_t last_use;
} s9_venus_dma_cache_t;

static s9_venus_dma_cache_t g_venus_dma_ways[S9_VENUS_DMA_WAYS];
static uint32_t g_venus_dma_clock;

static void venus_dma_cache_invalidate_buf(const uint8_t *buf, size_t len) {
    uintptr_t b0 = (uintptr_t)buf;
    uintptr_t b1 = b0 + len;
    for (uint32_t w = 0u; w < S9_VENUS_DMA_WAYS; ++w) {
        if (g_venus_dma_ways[w].owner != NULL && g_venus_dma_ways[w].buf != NULL) {
            uintptr_t c0 = (uintptr_t)g_venus_dma_ways[w].buf;
            uintptr_t c1 = c0 + g_venus_dma_ways[w].len;
            if (b0 < c1 && c0 < b1) {
                g_venus_dma_ways[w].owner = NULL;
                g_venus_dma_ways[w].len = 0;
            }
        }
    }
}

static void venus_dma_cache_invalidate_file(const s9_venus_file_ctx_t *f) {
    for (uint32_t w = 0u; w < S9_VENUS_DMA_WAYS; ++w) {
        if (g_venus_dma_ways[w].owner == f) {
            g_venus_dma_ways[w].owner = NULL;
            g_venus_dma_ways[w].len = 0;
        }
    }
}

static uint64_t venus_hash_mix(uint64_t h, const uint8_t *p, size_t n) {
    size_t i = 0;
    while (i + 8u <= n) {
        uint64_t w = (uint64_t)p[i]
                   | ((uint64_t)p[i + 1u] << 8)
                   | ((uint64_t)p[i + 2u] << 16)
                   | ((uint64_t)p[i + 3u] << 24)
                   | ((uint64_t)p[i + 4u] << 32)
                   | ((uint64_t)p[i + 5u] << 40)
                   | ((uint64_t)p[i + 6u] << 48)
                   | ((uint64_t)p[i + 7u] << 56);
        h = (h ^ w) * 0x9E3779B97F4A7C15ULL;
        h ^= (h >> 31);
        i += 8u;
    }
    while (i < n) {
        h = (h ^ (uint64_t)p[i++]) * 0x9E3779B97F4A7C15ULL;
        h ^= (h >> 31);
    }
    return h;
}

static size_t venus_slot_read_raw(s9_venus_file_ctx_t *f,
                                  s9_venus_handle_slot_t *s,
                                  void *dst,
                                  size_t nbytes,
                                  bool is_discard,
                                  bool *out_eof,
                                  bool *out_err) {
    if (out_eof) *out_eof = false;
    if (out_err) *out_err = false;
    if (!f || !s || !s->is_open || !f->ops || !f->ops->file_read) {
        if (out_err) *out_err = true;
        return 0;
    }

    uint8_t *out = (uint8_t *)dst;
    uint8_t local_skip[256];
    bool use_dma = (f->ops->dma_buf != NULL && f->ops->dma_cap >= 256u);
    /* Use top half of large dma_buf for bulk streaming so 4-way header cache in bottom 64KB stays intact */
    uint8_t *raw_dma = f->ops->dma_buf;
    size_t   raw_cap = f->ops->dma_cap;
    if (use_dma && raw_cap >= 131072u) {
        raw_dma += 65536u;
        raw_cap -= 65536u;
    }
    if (use_dma) venus_dma_cache_invalidate_buf(raw_dma, raw_cap);
    size_t max_chunk = use_dma ? raw_cap : (out ? 0x100000u : sizeof(local_skip));

    size_t total = 0;
    while (total < nbytes) {
        size_t rem = nbytes - total;
        uint32_t chunk = (rem > max_chunk) ? (uint32_t)max_chunk : (uint32_t)rem;
        void *target_buf = use_dma ? (void *)raw_dma : (out ? (void *)(out + total) : (void *)local_skip);
        uint32_t got = 0;
        uint64_t t0 = (f->ops->stats && f->ops->now_ticks) ? f->ops->now_ticks() : 0u;
        uint32_t st = f->ops->file_read(f->ops->user_ctx, s->file_obj, target_buf, chunk, &got);
        if (f->ops->stats) {
            if (f->ops->now_ticks) {
                f->ops->stats->read_ticks += (f->ops->now_ticks() - t0);
            }
            f->ops->stats->reads += 1u;
            f->ops->stats->bytes_read += (uint64_t)got;
            if (is_discard) f->ops->stats->discard_bytes += (uint64_t)got;
        }
        if (got > 0u && out && use_dma) {
            memcpy(out + total, raw_dma, got);
        }
        if (got > 0u && out && !is_discard) {
            f->read_hash = venus_hash_mix(f->read_hash, out + total, got);
        }
        total += (size_t)got;
        s->phys_pos += (int64_t)got;

        if (st == S9_FW0210_FILE_EOF_STATUS) {
            if (out_eof) *out_eof = true;
            break;
        }
        if (st != 0U) {
            if (out_err) *out_err = true;
            break;
        }
        if (got < chunk) {
            if (got == 0u && out_eof) *out_eof = true;
            break;
        }
    }
    return total;
}

static int venus_slot_advance_to(s9_venus_file_ctx_t *f, s9_venus_handle_slot_t *s, int64_t target) {
    if (s->phys_pos == target) return 0;
    if (s->phys_pos > target) return -1;
    while (s->phys_pos < target) {
        int64_t diff = target - s->phys_pos;
        size_t want = (diff > (int64_t)0x100000) ? (size_t)0x100000 : (size_t)diff;
        bool eof = false, err = false;
        size_t got = venus_slot_read_raw(f, s, NULL, want, true, &eof, &err);
        if (err) return -1;
        if (eof || got == 0u) {
            return (s->phys_pos == target) ? 0 : -1;
        }
    }
    return 0;
}

/*
 * Ensure an open handle slot is positioned at f->pos for reading.
 * Uses a 2-slot LRU handle cache when ops->file_seek == NULL so two interleaved
 * V8 strips stream simultaneously with 0 backward reopens and 0 discard reads.
 */
static s9_venus_handle_slot_t *venus_prepare_read_slot(s9_venus_file_ctx_t *f) {
    int64_t target = f->pos;

    /* Native seek fast-path */
    if (f->ops->file_seek) {
        s9_venus_handle_slot_t *s = &f->slots[0];
        if (!s->is_open) return NULL;
        if (s->phys_pos != target) {
            if (f->ops->file_seek(f->ops->user_ctx, s->file_obj, target, S9_SEEK_SET) != 0U) {
                return NULL;
            }
            s->phys_pos = target;
        }
        return s;
    }

    /* 1. Exact position hit across any open slot */
    for (uint32_t k = 0; k < S9_VENUS_HANDLE_SLOTS; ++k) {
        if (f->slots[k].is_open && f->slots[k].phys_pos == target) {
            f->active_slot = k;
            f->slots[k].last_use = ++f->use_clock;
            if (f->ops->stats) f->ops->stats->slot_hits += 1u;
            return &f->slots[k];
        }
    }

    if (f->ops->stats) f->ops->stats->slot_misses += 1u;

    /* 2. Inspect slots: find closest forward slot, any free slot, any dead EOF slot, and LRU slot */
    int best_fwd = -1;
    int64_t best_gap = INT64_MAX;
    int free_slot = -1;
    int eof_slot = -1;
    int lru_slot = 0;
    uint32_t lru_clock = UINT32_MAX;

    for (uint32_t k = 0; k < S9_VENUS_HANDLE_SLOTS; ++k) {
        if (!f->slots[k].is_open) {
            if (free_slot < 0) free_slot = (int)k;
            continue;
        }
        if (f->cached_size >= 0 && f->slots[k].phys_pos >= f->cached_size && eof_slot < 0) {
            eof_slot = (int)k;
        }
        if (f->slots[k].last_use < lru_clock) {
            lru_clock = f->slots[k].last_use;
            lru_slot = (int)k;
        }
        if (f->slots[k].phys_pos < target) {
            int64_t gap = target - f->slots[k].phys_pos;
            if (gap < best_gap) {
                best_gap = gap;
                best_fwd = (int)k;
            }
        }
    }

    /*
     * Preserve an already-active strip (>= 64 KiB into the file) when jumping far
     * (> 256 KiB) ahead: prefer reusing a dead EOF slot first, else lazily open a
     * second handle slot (falling back gracefully if RTOS rejects extra opens).
     */
    bool far_jump_from_strip = (best_fwd >= 0 &&
                                f->slots[best_fwd].phys_pos >= 65536 &&
                                best_gap > 262144);
    if (far_jump_from_strip && eof_slot >= 0 && f->ops->file_open && f->ops->file_close) {
        s9_venus_handle_slot_t *es = &f->slots[eof_slot];
        venus_slot_close(f, es);
        if (venus_slot_open(f, es) == 0U) {
            if (venus_slot_advance_to(f, es, target) == 0) {
                f->active_slot = (uint32_t)eof_slot;
                es->last_use = ++f->use_clock;
                return es;
            }
            venus_slot_close(f, es);
            return NULL;
        }
    }

    bool want_new_slot = (free_slot >= 0) &&
                         ((best_fwd < 0 && eof_slot < 0) || far_jump_from_strip);
    if (want_new_slot && f->ops->file_open) {
        s9_venus_handle_slot_t *ns = &f->slots[free_slot];
        if (venus_slot_open(f, ns) == 0U) {
            if (venus_slot_advance_to(f, ns, target) == 0) {
                f->active_slot = (uint32_t)free_slot;
                ns->last_use = ++f->use_clock;
                return ns;
            }
            venus_slot_close(f, ns);
            return NULL;
        }
        /* Handle pool full -> fall through and reuse an existing slot */
    }

    /* 3. Advance closest forward slot */
    if (best_fwd >= 0) {
        s9_venus_handle_slot_t *fs = &f->slots[best_fwd];
        if (venus_slot_advance_to(f, fs, target) != 0) {
            return NULL;
        }
        f->active_slot = (uint32_t)best_fwd;
        fs->last_use = ++f->use_clock;
        return fs;
    }

    /* 4. Reopen a dead EOF slot (preferred) or LRU slot at offset 0 and advance forward */
    if (!f->ops->file_open || !f->ops->file_close) return NULL;
    int victim = (eof_slot >= 0) ? eof_slot : lru_slot;
    s9_venus_handle_slot_t *rs = &f->slots[victim];
    venus_slot_close(f, rs);
    if (venus_slot_open(f, rs) != 0U) {
        return NULL;
    }
    if (venus_slot_advance_to(f, rs, target) != 0) {
        return NULL;
    }
    f->active_slot = (uint32_t)victim;
    rs->last_use = ++f->use_clock;
    return rs;
}

static size_t venus_io_read(void *ctx, void *dst, size_t nbytes) {
    s9_venus_file_ctx_t *f = (s9_venus_file_ctx_t *)ctx;
    if (!f || !f->is_open || !f->ops || !f->ops->file_read) return 0;
    if (nbytes == 0u) return 0;

    /* Fast path: serve small header/IFD reads out of 4-way DMA read-ahead cache */
    if (f->ops->dma_buf != NULL) {
        for (uint32_t w = 0u; w < S9_VENUS_DMA_WAYS; ++w) {
            s9_venus_dma_cache_t *cw = &g_venus_dma_ways[w];
            if (cw->owner == f && cw->buf != NULL &&
                f->pos >= cw->off &&
                (uint64_t)(f->pos - cw->off) + (uint64_t)nbytes <= (uint64_t)cw->len) {
                size_t off = (size_t)(f->pos - cw->off);
                memcpy(dst, cw->buf + off, nbytes);
                f->pos += (int64_t)nbytes;
                cw->last_use = ++g_venus_dma_clock;
                if (f->ops->stats) f->ops->stats->slot_hits += 1u;
                return nbytes;
            }
        }
    }

    s9_venus_handle_slot_t *s = venus_prepare_read_slot(f);
    if (!s) return 0;

    /*
     * Coalesce tiny header/EXIF/IFD tag reads (<= 512 B) into a per-file DMA read-ahead way
     * so 3+ interleaved files never evict each other or over-advance bulk streaming buffers!
     */
    if (f->ops->dma_buf != NULL && f->ops->dma_cap >= 16384u && nbytes <= 512u) {
        uint32_t ways = (f->ops->dma_cap >= 65536u) ? S9_VENUS_DMA_WAYS : 1u;
        uint32_t way_bytes = (ways > 1u) ? 16384u : (uint32_t)((f->ops->dma_cap >= 32768u) ? 32768u : f->ops->dma_cap);
        uint32_t pick = 0u;
        for (uint32_t w = 0u; w < ways; ++w) {
            if (g_venus_dma_ways[w].owner == f || g_venus_dma_ways[w].owner == NULL) {
                pick = w;
                break;
            }
            if (g_venus_dma_ways[w].last_use < g_venus_dma_ways[pick].last_use) {
                pick = w;
            }
        }
        uint8_t *way_buf = f->ops->dma_buf + (size_t)pick * (size_t)way_bytes;
        venus_dma_cache_invalidate_buf(way_buf, way_bytes);
        uint32_t got = 0;
        uint64_t t0 = (f->ops->stats && f->ops->now_ticks) ? f->ops->now_ticks() : 0u;
        uint32_t st = f->ops->file_read(f->ops->user_ctx, s->file_obj, way_buf, way_bytes, &got);
        if (f->ops->stats) {
            if (f->ops->now_ticks) {
                f->ops->stats->read_ticks += (f->ops->now_ticks() - t0);
            }
            f->ops->stats->reads += 1u;
            f->ops->stats->bytes_read += (uint64_t)got;
        }
        int64_t start_pos = s->phys_pos;
        s->phys_pos += (int64_t)got;
        if (st == S9_FW0210_FILE_EOF_STATUS || (st == 0U && got < way_bytes)) {
            if (f->cached_size < 0 || s->phys_pos > f->cached_size) {
                f->cached_size = s->phys_pos;
            }
        }
        if (got == 0u) return 0;
        g_venus_dma_ways[pick].buf = way_buf;
        g_venus_dma_ways[pick].owner = f;
        g_venus_dma_ways[pick].off = start_pos;
        g_venus_dma_ways[pick].len = (size_t)got;
        g_venus_dma_ways[pick].last_use = ++g_venus_dma_clock;
        size_t take = (nbytes < (size_t)got) ? nbytes : (size_t)got;
        memcpy(dst, way_buf, take);
        f->pos += (int64_t)take;
        return take;
    }

    size_t got = venus_slot_read_raw(f, s, dst, nbytes, false, NULL, NULL);
    f->pos += (int64_t)got;
    return got;
}

static size_t venus_io_write(void *ctx, const void *src, size_t nbytes) {
    s9_venus_file_ctx_t *f = (s9_venus_file_ctx_t *)ctx;
    if (!f || !f->is_open || !f->ops || !f->ops->file_write) return 0;
    s9_venus_handle_slot_t *s = &f->slots[0];
    if (!s->is_open) return 0;

    const uint8_t *in = (const uint8_t *)src;
    size_t total = 0;
    while (total < nbytes) {
        uint32_t chunk = (nbytes - total > 0x100000U) ? 0x100000U : (uint32_t)(nbytes - total);
        uint32_t put = 0;
        uint32_t st = f->ops->file_write(f->ops->user_ctx, s->file_obj, in + total, chunk, &put);
        if (st != 0U) {
            break;
        }
        total += (size_t)put;
        s->phys_pos += (int64_t)put;
        f->pos += (int64_t)put;
        if (f->pos > f->cached_size) {
            f->cached_size = f->pos;
        }
        if (put < chunk) {
            break;
        }
    }
    return total;
}

static int venus_io_seek(void *ctx, int64_t offset, s9_seek_whence_t whence) {
    s9_venus_file_ctx_t *f = (s9_venus_file_ctx_t *)ctx;
    if (!f || !f->is_open || !f->ops) return -1;

    int64_t target = 0;
    if (whence == S9_SEEK_SET) {
        target = offset;
    } else if (whence == S9_SEEK_CUR) {
        target = f->pos + offset;
    } else if (whence == S9_SEEK_END) {
        if (f->cached_size < 0) {
            s9_venus_handle_slot_t *s = &f->slots[f->active_slot];
            if (!s->is_open) s = &f->slots[0];
            if (f->ops->file_size) {
                f->cached_size = f->ops->file_size(f->ops->user_ctx, s->file_obj);
            }
            /*
             * When neither file_size nor native file_seek exists (DC-S9 FW 0210),
             * DO NOT scan 27 MB to EOF just to measure file length — return -1 so
             * parsers treat file size as unknown and validate reads via exact EOF checks.
             */
        }
        if (f->cached_size < 0) return -1;
        target = f->cached_size + offset;
    } else {
        return -1;
    }
    if (target < 0) return -1;

    if (f->ops->file_seek) {
        s9_venus_handle_slot_t *s = &f->slots[0];
        if (!s->is_open) return -1;
        if (f->ops->file_seek(f->ops->user_ctx, s->file_obj, target, S9_SEEK_SET) != 0U) {
            return -1;
        }
        s->phys_pos = target;
        f->pos = target;
        return 0;
    }

    /*
     * Sequential-only read mode (file_seek == NULL): lazy seek!
     * Just record the logical target; venus_prepare_read_slot() will resolve it
     * on the next actual read, making repeated s9_io_size() probes O(1) / 0 reads.
     */
    if (f->mode != S9_VENUS_MODE_READ) {
        return -1;
    }
    f->pos = target;
    return 0;
}

static int64_t venus_io_tell(void *ctx) {
    s9_venus_file_ctx_t *f = (s9_venus_file_ctx_t *)ctx;
    if (!f || !f->is_open) return -1;
    if (f->ops && f->ops->file_tell && f->slots[0].is_open) {
        return f->ops->file_tell(f->ops->user_ctx, f->slots[0].file_obj);
    }
    return f->pos;
}

static int venus_io_close(void *ctx) {
    s9_venus_file_ctx_t *f = (s9_venus_file_ctx_t *)ctx;
    if (!f || !f->is_open) return 0;
    venus_dma_cache_invalidate_file(f);
    int rc = 0;
    for (uint32_t k = 0; k < S9_VENUS_HANDLE_SLOTS; ++k) {
        if (venus_slot_close(f, &f->slots[k]) != 0U) {
            rc = -1;
        }
    }
    f->is_open = false;
    return rc;
}

int s9_venus_io_open(s9_venus_file_ctx_t *fctx,
                     const s9_venus_fs_ops_t *ops,
                     const char *path,
                     uint32_t mode,
                     s9_io_t *out_io) {
    if (!fctx || !ops || !ops->file_open || !path || !out_io) {
        return S9_ERR_INVALID_ARG;
    }
    size_t plen = strlen(path);
    if (plen == 0 || plen >= sizeof(fctx->path)) {
        return S9_ERR_INVALID_ARG;
    }

    venus_dma_cache_invalidate_file(fctx);
    memset(fctx, 0, sizeof(*fctx));
    fctx->ops = ops;
    memcpy(fctx->path, path, plen + 1u);
    fctx->mode = mode;
    fctx->pos = 0;
    fctx->cached_size = -1;
    fctx->active_slot = 0u;
    fctx->use_clock = 1u;

    uint32_t st = venus_slot_open(fctx, &fctx->slots[0]);
    if (st != 0U) {
        return S9_ERR_IO;
    }
    fctx->slots[0].last_use = fctx->use_clock;
    fctx->is_open = true;

    memset(out_io, 0, sizeof(*out_io));
    out_io->ctx = fctx;
    out_io->read = venus_io_read;
    out_io->write = venus_io_write;
    out_io->seek = venus_io_seek;
    out_io->tell = venus_io_tell;
    out_io->close = venus_io_close;
    return S9_OK;
}

static int venus_seq_flush(s9_venus_seq_writer_t *w) {
    if (!w || w->failed) return -1;
    if (w->buf_used == 0) return 0;

    int32_t wr = 0;
    uint64_t t0 = (w->ops && w->ops->stats && w->ops->now_ticks) ? w->ops->now_ticks() : 0u;
    if (!w->created) {
        if (!w->ops || !w->ops->write_file) {
            w->failed = true;
            return -1;
        }
        wr = w->ops->write_file(w->ops->user_ctx, w->path, w->buf, (uint32_t)w->buf_used);
        if ((wr < 0 || (size_t)wr != w->buf_used) && w->alt_path[0] != '\0') {
            size_t alen = strlen(w->alt_path);
            if (alen < sizeof(w->path)) {
                memcpy(w->path, w->alt_path, alen + 1u);
                w->alt_path[0] = '\0';
                wr = w->ops->write_file(w->ops->user_ctx, w->path, w->buf, (uint32_t)w->buf_used);
            }
        }
        w->created = true;
        if (w->ops->stats) {
            if (w->ops->now_ticks) w->ops->stats->write_ticks += (w->ops->now_ticks() - t0);
            w->ops->stats->write_calls += 1u;
        }
    } else {
        if (!w->ops || !w->ops->append_file) {
            w->failed = true;
            return -1;
        }
        wr = w->ops->append_file(w->ops->user_ctx, w->path, w->buf, (uint32_t)w->buf_used);
        if (w->ops->stats) {
            if (w->ops->now_ticks) w->ops->stats->write_ticks += (w->ops->now_ticks() - t0);
            w->ops->stats->append_calls += 1u;
        }
    }
    if (w->ops->stats) {
        w->ops->stats->last_wr_ret = wr;
        w->ops->stats->last_wr_req = (uint32_t)w->buf_used;
    }
    if (wr < 0 || (size_t)wr != w->buf_used) {
        w->failed = true;
        return -1;
    }
    w->write_hash = venus_hash_mix(w->write_hash, w->buf, w->buf_used);
    if (w->ops->stats) w->ops->stats->bytes_written += (uint64_t)w->buf_used;
    w->total_written += (int64_t)w->buf_used;
    w->buf_used = 0;
    return 0;
}

static size_t venus_seq_write(void *ctx, const void *src, size_t nbytes) {
    s9_venus_seq_writer_t *w = (s9_venus_seq_writer_t *)ctx;
    if (!w || !w->is_open || w->failed) return 0;
    const uint8_t *in = (const uint8_t *)src;
    size_t done = 0;
    while (done < nbytes) {
        size_t space = w->buf_cap - w->buf_used;
        size_t take = (nbytes - done < space) ? (nbytes - done) : space;
        memcpy(w->buf + w->buf_used, in + done, take);
        w->buf_used += take;
        done += take;
        if (w->buf_used == w->buf_cap) {
            if (venus_seq_flush(w) != 0) {
                return 0;
            }
        }
    }
    return done;
}

static int64_t venus_seq_tell(void *ctx) {
    s9_venus_seq_writer_t *w = (s9_venus_seq_writer_t *)ctx;
    if (!w || !w->is_open) return -1;
    return w->total_written + (int64_t)w->buf_used;
}

static int venus_seq_close(void *ctx) {
    s9_venus_seq_writer_t *w = (s9_venus_seq_writer_t *)ctx;
    if (!w || !w->is_open) return 0;
    int rc = venus_seq_flush(w);
    w->is_open = false;
    return (rc == 0 && !w->failed) ? 0 : -1;
}

int s9_venus_io_open_seq_writer(s9_venus_seq_writer_t *wctx,
                                const s9_venus_fs_ops_t *ops,
                                const char *path,
                                uint8_t *buf,
                                size_t buf_cap,
                                s9_io_t *out_io) {
    if (!wctx || !ops || !ops->write_file || !ops->append_file ||
        !path || !buf || buf_cap < 512u || !out_io) {
        return S9_ERR_INVALID_ARG;
    }
    size_t plen = strlen(path);
    if (plen == 0 || plen >= sizeof(wctx->path)) {
        return S9_ERR_INVALID_ARG;
    }
    memset(wctx, 0, sizeof(*wctx));
    wctx->ops = ops;
    memcpy(wctx->path, path, plen + 1u);
    wctx->buf = buf;
    wctx->buf_cap = buf_cap;
    wctx->is_open = true;

    memset(out_io, 0, sizeof(*out_io));
    out_io->ctx = wctx;
    out_io->write = venus_seq_write;
    out_io->seek = NULL; /* Explicitly sequential-only -> triggers 2-pass V8 writer */
    out_io->tell = venus_seq_tell;
    out_io->close = venus_seq_close;
    return S9_OK;
}

#ifdef S9_TARGET_VENUS_AARCH64
extern void s9_aarch64_dcache_civac_range(const void *addr, size_t len);
/*
 * Verified DC-S9 FW 0210 RTOS signatures (from wlxz-v/latent-venus):
 *   FILE_OPEN(obj_0x28, path, flags=2, mode=0) -> >=0 ok, <0 error
 *   FILE_READ(obj_0x28, buf, size)             -> bytes read (>=0), or 0x8000000B at EOF
 *   FILE_CLOSE(obj_0x28)                       -> 0 ok
 *   WRITE_FILE(path, buf, len)                 -> bytes written
 *   APPEND_FILE(path, buf, len)                -> bytes written
 *   CARD_READ(path, buf, max_len)              -> bytes read or <0
 */
typedef int32_t (*fw_file_open_fn)(void *file_obj, const char *path, uint32_t flags, uint32_t mode);
typedef int32_t (*fw_file_read_fn)(void *file_obj, void *buf, uint32_t bytes);
typedef int32_t (*fw_file_close_fn)(void *file_obj);
typedef int32_t (*fw_write_file_fn)(const char *path, const void *buf, uint32_t bytes);
typedef int32_t (*fw_append_file_fn)(const char *path, const void *buf, uint32_t bytes);
typedef int32_t (*fw_card_read_fn)(const char *path, void *buf, uint32_t max_bytes);
typedef int32_t (*fw_parse_mount_fn)(const char *path, uint64_t *out_mount, const char **out_subpath);
typedef uint32_t (*fw_dfs_remove_fn)(uint64_t mount_h, const char *subpath,
                                     uint32_t f0, uint32_t f1, uint64_t extra);
typedef uint32_t (*fw_dfs_rename_fn)(uint64_t mount_h, const char *old_subpath,
                                     const char *new_subpath, uint64_t extra);

static bool fw0210_dfs_remove_ready(void) {
    uint32_t pm1 = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_PARSE_MOUNT_ADDR + 4ULL);
    uint32_t rm1 = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_DFS_REMOVE_ADDR + 4ULL);
    uint32_t rm2 = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_DFS_REMOVE_ADDR + 8ULL);
    return (pm1 == S9_FW0210_PARSE_MOUNT_INSN1 &&
            rm1 == S9_FW0210_DFS_REMOVE_INSN1 &&
            rm2 == S9_FW0210_DFS_REMOVE_INSN2);
}

static bool fw0210_dfs_rename_ready(void) {
    uint32_t pm1 = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_PARSE_MOUNT_ADDR + 4ULL);
    uint32_t rn1 = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_DFS_RENAME_ADDR + 4ULL);
    uint32_t rn2 = *(volatile const uint32_t *)(uintptr_t)(S9_FW0210_DFS_RENAME_ADDR + 8ULL);
    return (pm1 == S9_FW0210_PARSE_MOUNT_INSN1 &&
            rn1 == S9_FW0210_DFS_RENAME_INSN1 &&
            rn2 == S9_FW0210_DFS_RENAME_INSN2);
}

static uint32_t fw0210_delete_thunk(void *u, const char *path) {
    (void)u;
    if (!path || !path[0] || !fw0210_dfs_remove_ready()) return 0x80000010U;
    uint64_t mount_h = 0ULL;
    const char *subpath = NULL;
    int32_t pm = ((fw_parse_mount_fn)(uintptr_t)S9_FW0210_PARSE_MOUNT_ADDR)(path, &mount_h, &subpath);
    if (pm < 0 || subpath == NULL) return 0x80000010U;
    uint32_t rc = ((fw_dfs_remove_fn)(uintptr_t)S9_FW0210_DFS_REMOVE_ADDR)(mount_h, subpath, 0U, 0U, 0ULL);
    return (rc & 0xFFFFU);
}

static uint32_t fw0210_rename_thunk(void *u, const char *old_path, const char *new_path) {
    (void)u;
    if (!old_path || !old_path[0] || !new_path || !new_path[0] || !fw0210_dfs_rename_ready()) {
        return 0x80000010U;
    }
    uint64_t m_old = 0ULL, m_new = 0ULL;
    const char *sub_old = NULL;
    const char *sub_new = NULL;
    fw_parse_mount_fn parse_fn = (fw_parse_mount_fn)(uintptr_t)S9_FW0210_PARSE_MOUNT_ADDR;
    if (parse_fn(old_path, &m_old, &sub_old) < 0 || sub_old == NULL) return 0x80000010U;
    if (parse_fn(new_path, &m_new, &sub_new) < 0 || sub_new == NULL) return 0x80000010U;
    if (m_old != m_new) return 0x80000010U;
    fw_dfs_rename_fn ren_fn = (fw_dfs_rename_fn)(uintptr_t)S9_FW0210_DFS_RENAME_ADDR;
    uint32_t rc = ren_fn(m_old, sub_old, sub_new, 0ULL) & 0xFFFFU;
    if (rc == S9_FW0210_DFS_ERR_EXIST && fw0210_dfs_remove_ready()) {
        /* Match SMC_dcf.c (0x11F0DD0EC): remove preexisting target then retry rename */
        (void)((fw_dfs_remove_fn)(uintptr_t)S9_FW0210_DFS_REMOVE_ADDR)(m_old, sub_new, 1U, 0U, 0ULL);
        rc = ren_fn(m_old, sub_old, sub_new, 0ULL) & 0xFFFFU;
    }
    return rc;
}

static uint32_t fw0210_open_thunk(void *u, void *obj, const char *path, uint32_t mode) {
    (void)u;
    uint32_t flags = (mode == S9_VENUS_MODE_READ) ? 2U : 1U;
    int32_t r = ((fw_file_open_fn)(uintptr_t)S9_FW0210_FILE_OPEN_ADDR)(obj, path, flags, 0U);
    return (r < 0) ? (uint32_t)r : 0U;
}

static uint32_t fw0210_read_thunk(void *u, void *obj, void *buf, uint32_t bytes, uint32_t *out_read) {
    (void)u;
    /* Clean+invalidate before AND after FILE_READ to prevent stale/speculative
     * Cortex-A53 L1/L2 D-cache lines colliding with SDHC DMA into buf. */
    s9_aarch64_dcache_civac_range(buf, (size_t)bytes);
    int32_t r = ((fw_file_read_fn)(uintptr_t)S9_FW0210_FILE_READ_ADDR)(obj, buf, bytes);
    if (r < 0) {
        if (out_read) *out_read = 0U;
        return (uint32_t)r;
    }
    s9_aarch64_dcache_civac_range(buf, (size_t)(uint32_t)r);
    if (out_read) *out_read = (uint32_t)r;
    return 0U;
}

static uint32_t fw0210_close_thunk(void *u, void *obj) {
    (void)u;
    int32_t r = ((fw_file_close_fn)(uintptr_t)S9_FW0210_FILE_CLOSE_ADDR)(obj);
    return (r < 0) ? (uint32_t)r : 0U;
}

static int32_t fw0210_write_file_thunk(void *u, const char *path, const void *buf, uint32_t bytes) {
    (void)u;
    s9_aarch64_dcache_civac_range(buf, (size_t)bytes);
    return ((fw_write_file_fn)(uintptr_t)S9_FW0210_WRITE_FILE_ADDR)(path, buf, bytes);
}

static int32_t fw0210_append_file_thunk(void *u, const char *path, const void *buf, uint32_t bytes) {
    (void)u;
    s9_aarch64_dcache_civac_range(buf, (size_t)bytes);
    return ((fw_append_file_fn)(uintptr_t)S9_FW0210_APPEND_FILE_ADDR)(path, buf, bytes);
}

static int32_t fw0210_card_read_thunk(void *u, const char *path, void *buf, uint32_t max_bytes) {
    (void)u;
    s9_aarch64_dcache_civac_range(buf, (size_t)max_bytes);
    int32_t r = ((fw_card_read_fn)(uintptr_t)S9_FW0210_CARD_READ_ADDR)(path, buf, max_bytes);
    if (r > 0) {
        s9_aarch64_dcache_civac_range(buf, (size_t)(uint32_t)r);
    }
    return r;
}
#endif

void s9_venus_fs_ops_fw0210(s9_venus_fs_ops_t *out_ops) {
    if (!out_ops) return;
    memset(out_ops, 0, sizeof(*out_ops));
#ifdef S9_TARGET_VENUS_AARCH64
    out_ops->file_open = fw0210_open_thunk;
    out_ops->file_read = fw0210_read_thunk;
    out_ops->file_close = fw0210_close_thunk;
    out_ops->file_delete = fw0210_delete_thunk;
    out_ops->file_rename = fw0210_rename_thunk;
    out_ops->write_file = fw0210_write_file_thunk;
    out_ops->append_file = fw0210_append_file_thunk;
    out_ops->card_read = fw0210_card_read_thunk;
#endif
}
