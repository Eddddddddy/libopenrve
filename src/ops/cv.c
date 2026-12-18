// SPDX-License-Identifier: MIT
#include "cv.h"
#include <string.h>

/* Slots own idle pages only. Taking a page transfers its sole reference.
 * Grow lazily so contexts that never use linked jobs consume no extra CMA. */
static int list_take(openrve_ctx *ctx, size_t size, openrve_buf **out)
{
    for (unsigned i = 0; i < ORVE_LIST_SLOTS; ++i) {
        *out = atomic_exchange(&ctx->lists[i], NULL);
        if (*out) return 0;
    }
    int rc = openrve_buf_alloc(ctx, size, out);
    if (!rc) (*out)->command_list = 1;
    return rc;
}

void orve_list_put(openrve_ctx *ctx, openrve_buf *list)
{
    if (!atomic_load(&list->retired)) {
        for (unsigned i = 0; i < ORVE_LIST_SLOTS; ++i) {
            openrve_buf *empty = NULL;
            if (atomic_compare_exchange_strong(&ctx->lists[i], &empty, list)) return;
        }
    }
    /* Overflow pages are uncached. A retired page stays on the session list. */
    openrve_buf_free(list);
}

static int execute(openrve_ctx *ctx, const openrve_cv *r, openrve_fence **out)
{
    if (!ctx || !r) return -EINVAL;
    orve_cv_job job;
    openrve_buf *list = NULL;
    int rc;
    if (r->op == OPENRVE_MAG_AND_ANG || r->op == OPENRVE_CANNY ||
        (r->op == OPENRVE_INTEG && r->params.integral == OPENRVE_SQSUM)) {
        /* Keep executable DMA addresses private, never in user scratch. */
        size_t scratch;
        rc = openrve_cv_scratch_size(r, &scratch);
        if (rc) return rc;
        rc = list_take(ctx, sizeof(job.nodes), &list);
        if (rc) return rc;
    }
    rc = orve_cv_pack(r, list, &job);
    if (!rc && list) rc = orve_check_buffers(ctx, job.job.buffers, job.job.count);
    if (!rc && list) {
        size_t bytes = job.job.packet.word[9]*sizeof(job.nodes[0]);
        void *p;
        rc = openrve_buf_begin(list, 0, bytes, &p);
        if (!rc) {
            memcpy(p, job.nodes, bytes);
            rc = openrve_buf_end(list, 0, bytes);
        }
    }
    if (!rc) rc = orve_dispatch(ctx, &job.job, out);
    if (list) {
        if (out && !rc) openrve_buf_free(list); /* fence holds the remaining ref */
        else orve_list_put(ctx, list);
    }
    return rc;
}

int openrve_cv_run(openrve_ctx *ctx, const openrve_cv *r)
{
    return execute(ctx, r, NULL);
}

int openrve_cv_submit(openrve_ctx *ctx, const openrve_cv *r, openrve_fence **out)
{
    if (!out) return -EINVAL;
    *out = NULL;
    return execute(ctx, r, out);
}
