// SPDX-License-Identifier: MIT
#include "pixels.h"
#include <stdlib.h>
#include <string.h>

struct openrve_fence {
    openrve_ctx *ctx;
    openrve_batch *owner;
    unsigned count;
    orve_ticket ticket;
    openrve_buf *buffers[];
};

static int pixels(openrve_ctx *ctx, const openrve_pixels *r, openrve_fence **out)
{
    if (!ctx) return -EINVAL;
    orve_pixel_job job;
    int rc = orve_pixels_pack(r, &job);
    if (rc) return rc;
    if (r->op == OPENRVE_HIST) {
        /* Validate both views before clearing a caller's table. */
        rc = orve_check_buffers(ctx, job.buffers, job.count);
        if (rc) return rc;
        /* The bin table is both input and output. Start each call at zero. */
        void *bins;
        size_t bytes = 256 * sizeof(uint32_t);
        rc = openrve_buf_begin(r->dst.buf, r->dst.offset, bytes, &bins);
        if (rc) return rc;
        memset(bins, 0, bytes);
        rc = openrve_buf_end(r->dst.buf, r->dst.offset, bytes);
        if (rc) return rc;
    }
    return orve_dispatch(ctx, &job, out);
}

/* A job owns one reference per view while the fence is outstanding.
 * A NULL output selects synchronous submission. */
int orve_dispatch(openrve_ctx *ctx, orve_pixel_job *job, openrve_fence **out)
{
    return orve_dispatch_many(ctx, &job->packet, job->buffers, job->count, NULL, out);
}

int orve_dispatch_many(openrve_ctx *ctx, orve_packet *packet, openrve_buf *const *buffers,
                       unsigned count, openrve_batch *owner, openrve_fence **out)
{
    openrve_fence *f = out ? malloc(sizeof(*f) + count*sizeof(*buffers)) : NULL;
    if (out && !f) return -ENOMEM;
    int rc = orve_submit(ctx, packet, buffers, count, f ? &f->ticket : NULL);
    if (rc || !f) {
        free(f);
        return rc;
    }
    orve_retain(ctx);
    f->ctx = ctx;
    f->owner = owner;
    f->count = count;
    for (unsigned i = 0; i < f->count; ++i) {
        f->buffers[i] = buffers[i];
        atomic_fetch_add(&f->buffers[i]->refs, 1);
    }
    *out = f;
    return 0;
}

int openrve_pixels_run(openrve_ctx *ctx, const openrve_pixels *request)
{
    return pixels(ctx, request, NULL);
}

int openrve_pixels_submit(openrve_ctx *ctx, const openrve_pixels *request,
                          openrve_fence **out)
{
    if (!out) return -EINVAL;
    *out = NULL;
    return pixels(ctx, request, out);
}

int openrve_fence_fd(const openrve_fence *f)
{
    if (!f) return -EINVAL;
    return f->ticket.fd >= 0 ? f->ticket.fd : -ENOENT;
}

int openrve_fence_wait(openrve_fence *f, int ms)
{
    if (!f || ms < -1) return -EINVAL;
    if (f->ticket.fd < 0) return -ENOENT;
    int done = 0;
    int rc = orve_wait(f->ctx, &f->ticket, ms, &done);
    if (done) {
        for (unsigned i = 0; i < f->count; ++i) {
            openrve_buf *b = f->buffers[i];
            if (b->command_list) orve_list_put(f->ctx, b);
            else openrve_buf_free(b);
        }
        if (f->owner) orve_batch_done(f->owner);
        openrve_close(f->ctx);
    }
    return rc;
}

int openrve_fence_destroy(openrve_fence *f)
{
    if (!f) return 0;
    if (f->ticket.fd >= 0) return -EBUSY;
    free(f);
    return 0;
}
