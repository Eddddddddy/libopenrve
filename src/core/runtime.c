// SPDX-License-Identifier: MIT
#include "internal.h"
#include <stdlib.h>

/* Allocations may outlive their context, including reuse of its address. */
static _Atomic uint64_t next_session = 1;

int openrve_open(openrve_ctx **out)
{
    if (!out) return -EINVAL;
    *out = NULL;
    openrve_ctx *ctx = calloc(1, sizeof(*ctx));
    if (!ctx) return -ENOMEM;
    atomic_init(&ctx->refs, 1);
    ctx->session = atomic_fetch_add_explicit(&next_session, 1, memory_order_relaxed);
    for (unsigned i = 0; i < ORVE_LIST_SLOTS; ++i)
        atomic_init(&ctx->lists[i], NULL);
    ctx->device = ctx->heap = -1;
    int rc = pthread_mutex_init(&ctx->lock, NULL);
    if (rc) {
        free(ctx);
        return -rc;
    }
    rc = orve_device_open(ctx);
    if (rc) {
        openrve_close(ctx);
        return rc;
    }
    *out = ctx;
    return 0;
}

int openrve_get_info(openrve_ctx *ctx, openrve_info *info)
{
    if (!ctx || !info) return -EINVAL;
    *info = ctx->info;
    return 0;
}

void orve_retain(openrve_ctx *ctx)
{
    atomic_fetch_add_explicit(&ctx->refs, 1, memory_order_relaxed);
}

void openrve_close(openrve_ctx *ctx)
{
    if (!ctx) return;
    if (atomic_fetch_sub_explicit(&ctx->refs, 1, memory_order_acq_rel) != 1) return;
    orve_device_close(ctx);
    for (unsigned i = 0; i < ORVE_LIST_SLOTS; ++i)
        openrve_buf_free(atomic_load(&ctx->lists[i]));
    while (ctx->retired) {
        openrve_buf *b = ctx->retired;
        ctx->retired = b->next;
        openrve_buf_free(b);
    }
    pthread_mutex_destroy(&ctx->lock);
    free(ctx);
}

int orve_submit(openrve_ctx *ctx, orve_packet *packet,
                openrve_buf *const *buffers, unsigned count, orve_ticket *fence)
{
    pthread_mutex_lock(&ctx->lock);
    int rc = orve_check_buffers(ctx, buffers, count);
    int uncertain = 0;
    if (!rc) rc = orve_execute(ctx, packet, fence, &uncertain);
    if (uncertain) {
        /* A missing completion token can leave DMA active. Hold each distinct
         * allocation until the session closes, even if the caller releases it. */
        for (unsigned i = 0; i < count; ++i) {
            openrve_buf *b = buffers[i];
            if (atomic_exchange(&b->retired, 1)) continue;
            atomic_fetch_add(&b->refs, 1);
            b->next = ctx->retired;
            ctx->retired = b;
        }
    }
    pthread_mutex_unlock(&ctx->lock);
    return rc;
}
