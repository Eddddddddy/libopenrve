// SPDX-License-Identifier: MIT
#ifndef ORVE_PIXELS_H
#define ORVE_PIXELS_H
#include "core/internal.h"

enum { ORVE_MAX_VIEWS = 6 };
typedef struct { uint32_t bus, pitch, last; } orve_region;

typedef struct {
    orve_packet packet;
    openrve_buf *buffers[ORVE_MAX_VIEWS];
    unsigned count;
} orve_pixel_job;

int orve_resolve(orve_pixel_job *job, openrve_view v, uint32_t bytes,
                 uint32_t rows, int table, orve_region *out);
int orve_overlap(orve_region a, orve_region b);
void orve_list_put(openrve_ctx *ctx, openrve_buf *list);
int orve_dispatch(openrve_ctx *ctx, orve_pixel_job *job, openrve_fence **out);
int orve_pixels_pack(const openrve_pixels *r, orve_pixel_job *job);
int orve_dispatch_many(openrve_ctx *ctx, orve_packet *packet, openrve_buf *const *buffers,
                       unsigned count, openrve_batch *owner, openrve_fence **out);
void orve_batch_done(openrve_batch *batch);
#endif
