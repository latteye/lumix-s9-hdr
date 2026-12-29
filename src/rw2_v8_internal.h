#ifndef S9HDR_RW2_V8_INTERNAL_H
#define S9HDR_RW2_V8_INTERNAL_H

#include "s9hdr/s9hdr.h"

struct s9_v8_decoder;
struct s9_v8_rw2_writer;

int s9_v8_open(struct s9_v8_decoder **out_dec, s9_io_t *io,
               const s9_alloc_t *alloc, const s9_rw2_info_t *info);
void s9_v8_close(struct s9_v8_decoder *dec, const s9_alloc_t *alloc);
void s9_v8_set_x_window(struct s9_v8_decoder *dec, uint32_t x_lo, uint32_t x_hi);
int s9_v8_read_row(struct s9_v8_decoder *dec, uint32_t raw_y,
                   uint32_t crop_left, uint32_t active_width, uint16_t *out_row);

typedef struct s9_v8_strip_rect {
    uint32_t x0;
    uint32_t y0;
    uint32_t width;
    uint32_t height;
} s9_v8_strip_rect_t;

typedef struct s9_v8_prepatch {
    uint32_t num_strips;
    uint32_t first_strip_off;
    uint32_t strip_offsets[16];
    uint32_t strip_bitlens[16];
    uint32_t total_file_size;
} s9_v8_prepatch_t;

int s9_v8_rw2_writer_open(struct s9_v8_rw2_writer **out_w,
                          s9_io_t *out_io, s9_io_t *ref_io,
                          const s9_rw2_info_t *ref_info,
                          const s9_alloc_t *alloc);
int s9_v8_rw2_writer_open_ex(struct s9_v8_rw2_writer **out_w,
                             s9_io_t *out_io, s9_io_t *ref_io,
                             const s9_rw2_info_t *ref_info,
                             const s9_alloc_t *alloc,
                             const s9_v8_prepatch_t *prepatch);
int s9_v8_rw2_writer_open_staged(struct s9_v8_rw2_writer **out_w,
                                 s9_io_t *scratch_out_io, s9_io_t *ref_io,
                                 const s9_rw2_info_t *ref_info,
                                 const s9_alloc_t *alloc);
int s9_v8_rw2_assemble_staged(s9_io_t *out_io, s9_io_t *ref_io,
                              const s9_rw2_info_t *ref_info,
                              s9_io_t *scratch_in_io,
                              const s9_v8_prepatch_t *layout,
                              const s9_alloc_t *alloc,
                              void (*progress_cb)(void *, const char *, uint32_t, uint32_t),
                              void *progress_ctx);
uint32_t s9_v8_rw2_writer_strip_count(const struct s9_v8_rw2_writer *w);
void s9_v8_rw2_writer_strip_rect(const struct s9_v8_rw2_writer *w, uint32_t idx,
                                 s9_v8_strip_rect_t *out_rect);
int s9_v8_rw2_writer_begin_strip(struct s9_v8_rw2_writer *w, uint32_t idx);
int s9_v8_rw2_writer_write_pair(struct s9_v8_rw2_writer *w,
                                const uint16_t *strip_row0,
                                const uint16_t *strip_row1);
int s9_v8_rw2_writer_end_strip(struct s9_v8_rw2_writer *w);
int s9_v8_rw2_writer_finish(struct s9_v8_rw2_writer *w);
void s9_v8_rw2_writer_get_layout(const struct s9_v8_rw2_writer *w,
                                 s9_v8_prepatch_t *out_layout);
void s9_v8_rw2_writer_close(struct s9_v8_rw2_writer *w, const s9_alloc_t *alloc);

#endif /* S9HDR_RW2_V8_INTERNAL_H */
