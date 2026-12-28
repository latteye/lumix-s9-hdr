#define _CRT_SECURE_NO_WARNINGS
#include "s9hdr/s9hdr.h"

#ifndef S9_FREESTANDING
#include <stdio.h>
#include <stdlib.h>
#endif
#include <string.h>

const char *s9_status_str(s9_status_t status) {
    switch (status) {
        case S9_OK: return "ok";
        case S9_ERR_INVALID_ARG: return "invalid argument";
        case S9_ERR_IO: return "I/O error";
        case S9_ERR_OOM: return "out of memory";
        case S9_ERR_FORMAT: return "invalid format";
        case S9_ERR_UNSUPPORTED_FORMAT: return "unsupported raw format";
        case S9_ERR_MISMATCH: return "frame parameter mismatch";
        case S9_ERR_RANGE: return "value out of range";
        default: return "unknown error";
    }
}

/* ---------------- Default & Tracking Allocator ---------------- */

static void *default_alloc_fn(void *ctx, size_t size) {
    (void)ctx;
#ifdef S9_FREESTANDING
    extern void *s9_freestanding_malloc(size_t size);
    return s9_freestanding_malloc(size);
#else
    return malloc(size);
#endif
}

static void default_free_fn(void *ctx, void *ptr) {
    (void)ctx;
#ifdef S9_FREESTANDING
    extern void s9_freestanding_free(void *ptr);
    s9_freestanding_free(ptr);
#else
    free(ptr);
#endif
}

static const s9_alloc_t g_default_alloc = {
    NULL,
    default_alloc_fn,
    default_free_fn
};

const s9_alloc_t *s9_alloc_default(void) {
    return &g_default_alloc;
}

typedef struct s9_track_header {
    size_t size;
    size_t magic;
} s9_track_header_t;

#define S9_TRACK_MAGIC ((size_t)0x53394844u)

static void *tracker_alloc_fn(void *ctx, size_t size) {
    s9_alloc_tracker_t *tr = (s9_alloc_tracker_t *)ctx;
    const s9_alloc_t *backing = (tr && tr->backing) ? tr->backing : &g_default_alloc;
    if (size > SIZE_MAX - sizeof(s9_track_header_t)) {
        return NULL;
    }
    s9_track_header_t *hdr = (s9_track_header_t *)backing->alloc(backing->ctx, sizeof(s9_track_header_t) + size);
    if (!hdr) {
        return NULL;
    }
    hdr->size = size;
    hdr->magic = S9_TRACK_MAGIC;
    tr->current_bytes += size;
    if (tr->current_bytes > tr->peak_bytes) {
        tr->peak_bytes = tr->current_bytes;
    }
    tr->total_allocs += 1;
    tr->active_allocs += 1;
    return (void *)(hdr + 1);
}

static void tracker_free_fn(void *ctx, void *ptr) {
    if (!ptr) {
        return;
    }
    s9_alloc_tracker_t *tr = (s9_alloc_tracker_t *)ctx;
    const s9_alloc_t *backing = (tr && tr->backing) ? tr->backing : &g_default_alloc;
    s9_track_header_t *hdr = ((s9_track_header_t *)ptr) - 1;
    if (hdr->magic == S9_TRACK_MAGIC) {
        if (tr->current_bytes >= hdr->size) {
            tr->current_bytes -= hdr->size;
        } else {
            tr->current_bytes = 0;
        }
        if (tr->active_allocs > 0) {
            tr->active_allocs -= 1;
        }
        hdr->magic = 0;
    }
    backing->free(backing->ctx, hdr);
}

void s9_alloc_tracker_init(s9_alloc_tracker_t *tracker, const s9_alloc_t *backing, s9_alloc_t *out_alloc) {
    memset(tracker, 0, sizeof(*tracker));
    tracker->backing = backing ? backing : &g_default_alloc;
    out_alloc->ctx = tracker;
    out_alloc->alloc = tracker_alloc_fn;
    out_alloc->free = tracker_free_fn;
}

void *s9_malloc(const s9_alloc_t *alloc, size_t size) {
    const s9_alloc_t *a = alloc ? alloc : &g_default_alloc;
    if (size == 0) {
        size = 1;
    }
    return a->alloc(a->ctx, size);
}

void *s9_calloc(const s9_alloc_t *alloc, size_t count, size_t elem_size) {
    if (count != 0 && elem_size > SIZE_MAX / count) {
        return NULL;
    }
    size_t total = count * elem_size;
    void *p = s9_malloc(alloc, total);
    if (p && total > 0) {
        memset(p, 0, total);
    }
    return p;
}

void s9_free(const s9_alloc_t *alloc, void *ptr) {
    if (!ptr) {
        return;
    }
    const s9_alloc_t *a = alloc ? alloc : &g_default_alloc;
    a->free(a->ctx, ptr);
}

/* ---------------- Stdio FILE* I/O Backend ---------------- */

#ifndef S9_FREESTANDING
static size_t stdio_read(void *ctx, void *buf, size_t size) {
    return fread(buf, 1, size, (FILE *)ctx);
}

static size_t stdio_write(void *ctx, const void *buf, size_t size) {
    return fwrite(buf, 1, size, (FILE *)ctx);
}

static int stdio_seek(void *ctx, int64_t offset, s9_seek_whence_t whence) {
    int origin = SEEK_SET;
    if (whence == S9_SEEK_CUR) origin = SEEK_CUR;
    else if (whence == S9_SEEK_END) origin = SEEK_END;
#if defined(_WIN32)
    return _fseeki64((FILE *)ctx, offset, origin);
#else
    return fseeko((FILE *)ctx, (off_t)offset, origin);
#endif
}

static int64_t stdio_tell(void *ctx) {
#if defined(_WIN32)
    return (int64_t)_ftelli64((FILE *)ctx);
#else
    return (int64_t)ftello((FILE *)ctx);
#endif
}

static int stdio_close(void *ctx) {
    if (!ctx) return 0;
    return fclose((FILE *)ctx);
}

static int stdio_open_mode(const char *path, const char *mode, s9_io_t *out_io) {
    if (!path || !out_io) return S9_ERR_INVALID_ARG;
    FILE *fp = fopen(path, mode);
    if (!fp) return S9_ERR_IO;
    out_io->ctx = fp;
    out_io->read = stdio_read;
    out_io->write = stdio_write;
    out_io->seek = stdio_seek;
    out_io->tell = stdio_tell;
    out_io->close = stdio_close;
    return S9_OK;
}

int s9_io_stdio_open_read(const char *path, s9_io_t *out_io) {
    return stdio_open_mode(path, "rb", out_io);
}

int s9_io_stdio_open_write(const char *path, s9_io_t *out_io) {
    return stdio_open_mode(path, "wb+", out_io);
}
#endif /* !S9_FREESTANDING */

int s9_io_close(s9_io_t *io) {
    if (!io) return S9_OK;
    int rc = 0;
    if (io->close && io->ctx) {
        rc = io->close(io->ctx);
    }
    memset(io, 0, sizeof(*io));
    return (rc == 0) ? S9_OK : S9_ERR_IO;
}

bool s9_io_read_exact(s9_io_t *io, void *buf, size_t size) {
    if (!io || !io->read) return false;
    if (size == 0) return true;
    return io->read(io->ctx, buf, size) == size;
}

bool s9_io_write_exact(s9_io_t *io, const void *buf, size_t size) {
    if (!io || !io->write) return false;
    if (size == 0) return true;
    return io->write(io->ctx, buf, size) == size;
}

int64_t s9_io_size(s9_io_t *io) {
    if (!io || !io->seek || !io->tell) return -1;
    int64_t cur = io->tell(io->ctx);
    if (cur < 0) return -1;
    if (io->seek(io->ctx, 0, S9_SEEK_END) != 0) return -1;
    int64_t end = io->tell(io->ctx);
    (void)io->seek(io->ctx, cur, S9_SEEK_SET);
    return end;
}

/* ---------------- Memory Buffer I/O Backend ---------------- */

static size_t mem_read(void *ctx, void *buf, size_t size) {
    s9_mem_io_state_t *st = (s9_mem_io_state_t *)ctx;
    if (st->pos >= st->size) return 0;
    size_t avail = st->size - st->pos;
    size_t n = (size < avail) ? size : avail;
    memcpy(buf, st->data + st->pos, n);
    st->pos += n;
    return n;
}

static size_t mem_write(void *ctx, const void *buf, size_t size) {
    s9_mem_io_state_t *st = (s9_mem_io_state_t *)ctx;
    if (!st->writable) return 0;
    if (size == 0) return 0;
    if (st->pos > SIZE_MAX - size) return 0;
    size_t needed = st->pos + size;
    if (needed > st->capacity) {
        size_t new_cap = (st->capacity > 0) ? st->capacity : 4096;
        while (new_cap < needed) {
            if (new_cap > SIZE_MAX / 2) {
                new_cap = needed;
                break;
            }
            new_cap *= 2;
        }
        uint8_t *new_buf = (uint8_t *)s9_malloc(st->alloc, new_cap);
        if (!new_buf) return 0;
        if (st->data && st->size > 0) {
            memcpy(new_buf, st->data, st->size);
        }
        if (st->owns_buffer && st->data) {
            s9_free(st->alloc, st->data);
        }
        st->data = new_buf;
        st->capacity = new_cap;
        st->owns_buffer = true;
    }
    memcpy(st->data + st->pos, buf, size);
    st->pos += size;
    if (st->pos > st->size) {
        st->size = st->pos;
    }
    return size;
}

static int mem_seek(void *ctx, int64_t offset, s9_seek_whence_t whence) {
    s9_mem_io_state_t *st = (s9_mem_io_state_t *)ctx;
    int64_t base = 0;
    if (whence == S9_SEEK_CUR) base = (int64_t)st->pos;
    else if (whence == S9_SEEK_END) base = (int64_t)st->size;
    int64_t target = base + offset;
    if (target < 0) return -1;
    if (!st->writable && (uint64_t)target > (uint64_t)st->size) return -1;
    st->pos = (size_t)target;
    return 0;
}

static int64_t mem_tell(void *ctx) {
    s9_mem_io_state_t *st = (s9_mem_io_state_t *)ctx;
    return (int64_t)st->pos;
}

static int mem_close(void *ctx) {
    (void)ctx;
    return 0;
}

int s9_io_mem_open_read(s9_mem_io_state_t *state, const uint8_t *data, size_t size, s9_io_t *out_io) {
    if (!state || !out_io || (!data && size > 0)) return S9_ERR_INVALID_ARG;
    memset(state, 0, sizeof(*state));
    state->data = (uint8_t *)data;
    state->size = size;
    state->capacity = size;
    state->writable = false;
    state->owns_buffer = false;

    out_io->ctx = state;
    out_io->read = mem_read;
    out_io->write = mem_write;
    out_io->seek = mem_seek;
    out_io->tell = mem_tell;
    out_io->close = mem_close;
    return S9_OK;
}

int s9_io_mem_open_write(s9_mem_io_state_t *state, const s9_alloc_t *alloc, size_t initial_cap, s9_io_t *out_io) {
    if (!state || !out_io) return S9_ERR_INVALID_ARG;
    memset(state, 0, sizeof(*state));
    state->alloc = alloc ? alloc : s9_alloc_default();
    state->writable = true;
    state->owns_buffer = true;
    if (initial_cap > 0) {
        state->data = (uint8_t *)s9_malloc(state->alloc, initial_cap);
        if (!state->data) return S9_ERR_OOM;
        state->capacity = initial_cap;
    }

    out_io->ctx = state;
    out_io->read = mem_read;
    out_io->write = mem_write;
    out_io->seek = mem_seek;
    out_io->tell = mem_tell;
    out_io->close = mem_close;
    return S9_OK;
}

void s9_io_mem_destroy(s9_mem_io_state_t *state) {
    if (!state) return;
    if (state->owns_buffer && state->data) {
        s9_free(state->alloc, state->data);
    }
    memset(state, 0, sizeof(*state));
}
