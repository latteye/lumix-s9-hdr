#ifndef S9_VENUS_IO_H
#define S9_VENUS_IO_H

#include "s9hdr/s9hdr_io.h"
#include "s9_venus_fw0210.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Injectable RTOS filesystem & allocator operations table.
 * - On real DC-S9 AArch64 targets (S9_TARGET_VENUS_AARCH64),
 *   s9_venus_fs_ops_fw0210() returns bindings to the verified FW 0210 symbols.
 * - On host PC builds, unit tests supply a mock vtable to validate EOF handling
 *   (0x8000000B), seek/rewind behavior, and safe allocator wrappers.
 */
typedef struct s9_venus_io_stats {
    uint64_t opens;
    uint64_t reads;
    uint64_t bytes_read;
    uint64_t discard_bytes;
    uint64_t slot_hits;
    uint64_t slot_misses;
    uint64_t write_calls;
    uint64_t append_calls;
    uint64_t bytes_written;
    uint64_t read_ticks;
    uint64_t write_ticks;
    int32_t  last_wr_ret;
    uint32_t last_wr_req;
} s9_venus_io_stats_t;

typedef struct s9_venus_fs_ops {
    void *user_ctx;
    uint32_t (*file_open)(void *user_ctx, void *file_obj, const char *path, uint32_t mode);
    uint32_t (*file_read)(void *user_ctx, void *file_obj, void *buf, uint32_t bytes, uint32_t *out_read);
    uint32_t (*file_write)(void *user_ctx, void *file_obj, const void *buf, uint32_t bytes, uint32_t *out_written);
    uint32_t (*file_seek)(void *user_ctx, void *file_obj, int64_t offset, int whence);
    int64_t  (*file_tell)(void *user_ctx, void *file_obj);
    int64_t  (*file_size)(void *user_ctx, void *file_obj);
    uint32_t (*file_close)(void *user_ctx, void *file_obj);
    uint32_t (*file_delete)(void *user_ctx, const char *path);
    uint32_t (*file_rename)(void *user_ctx, const char *old_path, const char *new_path);
    /* Verified FW 0210 whole-chunk create/append APIs (0x11CB245C0 / 0x11CB24620) */
    int32_t  (*write_file)(void *user_ctx, const char *path, const void *buf, uint32_t bytes);
    int32_t  (*append_file)(void *user_ctx, const char *path, const void *buf, uint32_t bytes);
    int32_t  (*card_read)(void *user_ctx, const char *path, void *buf, uint32_t max_bytes);
    /* Optional 64-byte-aligned static DMA staging buffer for FILE_READ (never DMA into stack!) */
    uint8_t *dma_buf;
    size_t   dma_cap;
    /* Optional monotonic hardware tick source (CNTVCT_EL0) for I/O vs CPU profiling */
    uint64_t (*now_ticks)(void);
    /* Optional telemetry counters */
    s9_venus_io_stats_t *stats;
} s9_venus_fs_ops_t;

#define S9_VENUS_MODE_READ   0U
#define S9_VENUS_MODE_WRITE  1U
/* DC-S9 FW 0210 RTOS enforces a 6 simultaneous open-file limit (returns 0x8000000F on the 7th).
 * With 1 slot per input file: 3 inputs + 1 scratch read + 1 WRITE/APPEND = max 5 handles (<= 6). */
#define S9_VENUS_HANDLE_SLOTS 1U

typedef struct s9_venus_handle_slot {
    /* 64-byte isolated cache line (>= S9_FW0210_FILE_OBJ_SIZE 0x28) */
    _Alignas(64) uint64_t file_obj[8];
    int64_t  phys_pos;
    uint32_t last_use;
    bool     is_open;
} s9_venus_handle_slot_t;

typedef struct s9_venus_file_ctx {
    const s9_venus_fs_ops_t *ops;
    s9_venus_handle_slot_t slots[S9_VENUS_HANDLE_SLOTS];
    uint32_t active_slot;
    uint32_t use_clock;
    char path[128];
    uint32_t mode;
    int64_t pos;         /* Logical stream position */
    int64_t cached_size; /* Cached file size (-1 until discovered) */
    uint64_t read_hash;  /* Fast 64-bit integrity hash over non-discarded reads */
    bool is_open;
} s9_venus_file_ctx_t;

/*
 * Buffered sequential-only writer backed exclusively by FW 0210's verified
 * WRITE_FILE (first flush) + APPEND_FILE (subsequent flushes).
 * Exposes out_io->seek == NULL so s9_hdr_fuse_streams() automatically runs
 * the zero-seek two-pass V8 RW2 writer.
 */
typedef struct s9_venus_seq_writer {
    const s9_venus_fs_ops_t *ops;
    char path[128];
    char alt_path[128]; /* Optional automatic fallback path if first WRITE_FILE fails */
    uint8_t *buf;
    size_t buf_cap;
    size_t buf_used;
    int64_t total_written;
    uint64_t write_hash; /* Fast 64-bit integrity hash over flushed bytes */
    bool created;
    bool failed;
    bool is_open;
} s9_venus_seq_writer_t;

/*
 * Check that the running firmware matches DC-S9 FW 0210 before installing hooks.
 * On non-AArch64 host builds, validates against an injected anchor word.
 */
bool s9_venus_verify_fw0210_anchor(uint64_t observed_anchor_word);

/* Open a Venus RTOS file as an s9_io_t stream (usable directly with s9_hdr_fuse_streams) */
int s9_venus_io_open(s9_venus_file_ctx_t *fctx,
                     const s9_venus_fs_ops_t *ops,
                     const char *path,
                     uint32_t mode,
                     s9_io_t *out_io);

/* Open a sequential-only buffered writer using WRITE_FILE + APPEND_FILE */
int s9_venus_io_open_seq_writer(s9_venus_seq_writer_t *wctx,
                                const s9_venus_fs_ops_t *ops,
                                const char *path,
                                uint8_t *buf,
                                size_t buf_cap,
                                s9_io_t *out_io);

/* Return real FW 0210 ops on S9_TARGET_VENUS_AARCH64 (NULL-filled stub on PC host) */
void s9_venus_fs_ops_fw0210(s9_venus_fs_ops_t *out_ops);

#ifdef __cplusplus
}
#endif

#endif /* S9_VENUS_IO_H */
