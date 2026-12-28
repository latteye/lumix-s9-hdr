#ifndef S9HDR_IO_H
#define S9HDR_IO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum s9_seek_whence {
    S9_SEEK_SET = 0,
    S9_SEEK_CUR = 1,
    S9_SEEK_END = 2
} s9_seek_whence_t;

/*
 * Replaceable file/stream I/O interface.
 * PC builds use stdio (FILE*); on-camera DC-S9 builds can bind Venus RTOS file APIs
 * without touching any core parsing, alignment, fusion, or DNG code.
 */
typedef struct s9_io {
    void *ctx;
    size_t (*read)(void *ctx, void *buf, size_t size);
    size_t (*write)(void *ctx, const void *buf, size_t size);
    int (*seek)(void *ctx, int64_t offset, s9_seek_whence_t whence);
    int64_t (*tell)(void *ctx);
    int (*close)(void *ctx);
} s9_io_t;

/*
 * Replaceable heap allocator interface.
 * PC builds use malloc/free or the tracking allocator; on-camera DC-S9 builds can
 * bind firmware ALLOC(0x11CA5EEE0) / FREE.
 */
typedef struct s9_alloc {
    void *ctx;
    void *(*alloc)(void *ctx, size_t size);
    void (*free)(void *ctx, void *ptr);
} s9_alloc_t;

/* Peak-memory tracking wrapper for verifying low-memory RTOS budgets. */
typedef struct s9_alloc_tracker {
    size_t current_bytes;
    size_t peak_bytes;
    size_t total_allocs;
    size_t active_allocs;
    const s9_alloc_t *backing;
} s9_alloc_tracker_t;

const s9_alloc_t *s9_alloc_default(void);
void s9_alloc_tracker_init(s9_alloc_tracker_t *tracker, const s9_alloc_t *backing, s9_alloc_t *out_alloc);

void *s9_malloc(const s9_alloc_t *alloc, size_t size);
void *s9_calloc(const s9_alloc_t *alloc, size_t count, size_t elem_size);
void s9_free(const s9_alloc_t *alloc, void *ptr);

/* Standard stdio FILE* backed I/O helpers (PC / Linux / host). */
int s9_io_stdio_open_read(const char *path, s9_io_t *out_io);
int s9_io_stdio_open_write(const char *path, s9_io_t *out_io);
int s9_io_close(s9_io_t *io);

/* Read/write exact byte count helpers; return true on full transfer. */
bool s9_io_read_exact(s9_io_t *io, void *buf, size_t size);
bool s9_io_write_exact(s9_io_t *io, const void *buf, size_t size);
int64_t s9_io_size(s9_io_t *io);

/* In-memory growable or fixed buffer I/O (handy for unit tests / embedded buffers). */
typedef struct s9_mem_io_state {
    uint8_t *data;
    size_t size;
    size_t capacity;
    size_t pos;
    bool writable;
    bool owns_buffer;
    const s9_alloc_t *alloc;
} s9_mem_io_state_t;

int s9_io_mem_open_read(s9_mem_io_state_t *state, const uint8_t *data, size_t size, s9_io_t *out_io);
int s9_io_mem_open_write(s9_mem_io_state_t *state, const s9_alloc_t *alloc, size_t initial_cap, s9_io_t *out_io);
void s9_io_mem_destroy(s9_mem_io_state_t *state);

/*
 * Zero-dependency dual-core SMP co-worker interface.
 * Core 0 (caller) owns all file I/O & OSD callbacks; Core 1 executes pure CPU/NEON
 * compute on cacheable RAM buffers. If Core 1 does not claim the task within
 * `wait_budget_ticks`, `cancel_helper` atomically cancels it (returning true if
 * cancelled before Core 1 claimed it, false if Core 1 already claimed it), so even
 * a single-threaded FIFO job queue can NEVER deadlock or touch popped stack memory.
 */
typedef void (*s9_smp_worker_fn)(void *task_ctx);

typedef struct s9_smp_exec {
    void *exec_ctx;
    int (*spawn_helper)(void *exec_ctx, s9_smp_worker_fn fn, void *task_ctx);
    /* Wait briefly for Core 1 to claim; if unclaimed, atomically cancel. Returns true if Core 1 claimed & is running! */
    bool (*await_or_cancel)(void *exec_ctx);
    /* Wait until a claimed Core 1 worker has exited `fn(task_ctx)` */
    void (*join_claimed)(void *exec_ctx);
    /* Optional DRAM scratch buffer (e.g. upper slice of 25 MiB ram_stage_buf) for zero-heap ping-pong strips */
    uint8_t *dram_scratch;
    size_t   dram_scratch_bytes;
} s9_smp_exec_t;

#ifdef __cplusplus
}
#endif

#endif /* S9HDR_IO_H */
