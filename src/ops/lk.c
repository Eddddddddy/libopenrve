// SPDX-License-Identifier: MIT
#include "lk.h"
#include "pixels.h"
#include <stdlib.h>
#include <string.h>

struct openrve_lk {
    pthread_mutex_t lock;
    openrve_ctx *ctx;
    openrve_buf *buf;
    orve_layout l;
    int external;
    uint32_t requested[2][OPENRVE_LEVELS];
    openrve_buf *images[2][OPENRVE_LEVELS];
    unsigned ready, pending;
    orve_ticket fence;
    openrve_track scratch[];
};

static int create(openrve_ctx *ctx, const openrve_lk_config *cfg, openrve_lk **out,
                  int external)
{
    if (!out) return -EINVAL;
    *out = NULL;
    if (!ctx) return -EINVAL;
    orve_layout layout;
    int rc = orve_plan(cfg, &layout);
    if (rc) return rc;
    openrve_lk *lk = calloc(1, sizeof(*lk) + layout.capacity * sizeof(openrve_track));
    if (!lk) return -ENOMEM;
    if (external) {
        uint32_t prefix = layout.table[0];
        for (unsigned i = 0; i < TABLES; ++i) {
            layout.table[i] -= prefix;
            layout.guard[i] -= prefix;
        }
        layout.bytes -= prefix;
        memcpy(lk->requested, cfg->stride, sizeof lk->requested);
        lk->external = 1;
    }
    lk->l = layout;
    lk->fence.fd = -1;
    rc = pthread_mutex_init(&lk->lock, NULL);
    if (rc) {
        free(lk);
        return -rc;
    }
    rc = openrve_buf_alloc(ctx, layout.bytes, &lk->buf);
    if (rc) {
        pthread_mutex_destroy(&lk->lock);
        free(lk);
        return rc;
    }
    lk->ctx = ctx;
    orve_retain(ctx);
    *out = lk;
    return 0;
}

int openrve_lk_create(openrve_ctx *ctx, const openrve_lk_config *cfg, openrve_lk **out)
{
    return create(ctx, cfg, out, 0);
}

int openrve_lk_create_external(openrve_ctx *ctx, const openrve_lk_config *cfg,
                               openrve_lk **out)
{
    return create(ctx, cfg, out, 1);
}

static int bind_slot(openrve_lk *lk, unsigned slot, const openrve_view *p, size_t n)
{
    if (!lk->external) return -ENOTSUP;
    if (lk->fence.fd >= 0) return -EBUSY;
    orve_layout *l = &lk->l;
    if (!p || slot > 1 || n != l->last+1) return -EINVAL;
    orve_pixel_job check = {0};
    orve_region regions[OPENRVE_LEVELS];
    for (unsigned i=0; i<n; ++i) {
        unsigned w = (l->width+(1u<<i)-1)>>i, h = (l->height+(1u<<i)-1)>>i;
        int rc = orve_resolve(&check,p[i],w,h,0,&regions[i]);
        if (rc) return rc;
        if (lk->requested[slot][i] && lk->requested[slot][i]!=regions[i].pitch)
            return -EINVAL;
    }
    int rc = orve_check_buffers(lk->ctx,check.buffers,check.count);
    if (rc) return rc;
    /* Take the complete new set before dropping any old references. */
    for (unsigned i=0; i<n; ++i) atomic_fetch_add(&p[i].buf->refs,1);
    for (unsigned i=0; i<n; ++i) {
        openrve_buf_free(lk->images[slot][i]);
        lk->images[slot][i] = p[i].buf;
        l->pitch[slot][i] = regions[i].pitch;
        l->external_bus[slot][i] = regions[i].bus;
    }
    lk->ready |= 1u<<slot;
    return 0;
}

int openrve_lk_bind(openrve_lk *lk, unsigned slot, const openrve_view *p, size_t n)
{
    if (!lk) return -EINVAL;
    pthread_mutex_lock(&lk->lock);
    int rc = bind_slot(lk,slot,p,n);
    pthread_mutex_unlock(&lk->lock);
    return rc;
}

int openrve_lk_destroy(openrve_lk *lk)
{
    if (!lk) return 0;
    pthread_mutex_lock(&lk->lock);
    int pending = lk->fence.fd >= 0;
    pthread_mutex_unlock(&lk->lock);
    if (pending) return -EBUSY;
    for (unsigned s=0; s<2; ++s)
        for (unsigned i=0; i<=lk->l.last; ++i)
            openrve_buf_free(lk->images[s][i]);
    openrve_buf_free(lk->buf);
    openrve_close(lk->ctx);
    pthread_mutex_destroy(&lk->lock);
    free(lk);
    return 0;
}

static int upload(openrve_lk *lk, unsigned s, const openrve_plane *p, size_t count)
{
    const orve_layout *l = &lk->l;
    if (lk->fence.fd >= 0) return -EBUSY;
    if (lk->external) return -ENOTSUP;
    if (s > 1 || !p || count != l->last + 1) return -EINVAL;
    for (unsigned i = 0; i < count; ++i) {
        unsigned width = l->width >> i, height = l->height >> i;
        if (!p[i].data || p[i].pitch < width || p[i].bytes < width ||
            height - 1 > (p[i].bytes - width) / p[i].pitch) return -EINVAL;
    }
    uint32_t start = l->slot[s], len = (s ? l->table[0] : l->slot[1]) - start;
    void *base;
    int rc = openrve_buf_begin(lk->buf, start, len, &base);
    if (rc) return rc;
    lk->ready &= ~(1u << s);
    for (unsigned i = 0; i < count; ++i) {
        uint8_t *dst = (uint8_t *)base + (l->offset[s][i] - start);
        unsigned w = l->width >> i, h = l->height >> i, pitch = l->pitch[s][i];
        if (p[i].pitch == w && pitch == w) {
            memcpy(dst, p[i].data, w * h);
        } else {
            for (unsigned y = 0; y < h; ++y) {
                memcpy(dst + y * pitch, p[i].data + y * p[i].pitch, w);
                memset(dst + y * pitch + w, 0, pitch - w);
            }
        }
        if ((h << i) < l->height) memset(dst + h * pitch, 0, pitch);
    }
    rc = openrve_buf_end(lk->buf, start, len);
    if (!rc) lk->ready |= 1u << s;
    return rc;
}

int openrve_lk_upload(openrve_lk *lk, unsigned slot, const openrve_plane *p, size_t count)
{
    if (!lk) return -EINVAL;
    pthread_mutex_lock(&lk->lock);
    int rc = upload(lk, slot, p, count);
    pthread_mutex_unlock(&lk->lock);
    return rc;
}

static int inside(const orve_layout *l, openrve_point p)
{
    return (uint32_t)p.x < l->width * 128 && (uint32_t)p.y < l->height * 128;
}

static int tables_begin(openrve_lk *lk, uint8_t *table[TABLES])
{
    const orve_layout *l = &lk->l;
    uint32_t start = l->table[0];
    void *ptr;
    int rc = openrve_buf_begin(lk->buf, start, l->bytes - start, &ptr);
    if (rc) return rc;
    for (unsigned i = 0; i < TABLES; ++i)
        table[i] = (uint8_t *)ptr + (l->table[i] - start);
    return 0;
}

static int tables_end(openrve_lk *lk)
{
    uint32_t start = lk->l.table[0];
    return openrve_buf_end(lk->buf, start, lk->l.bytes - start);
}

static int dispatch(openrve_lk *lk, const openrve_lk_request *r, int async)
{
    if (lk->fence.fd >= 0) return -EBUSY;
    const orve_layout *l = &lk->l;
    orve_packet packet;
    int rc = orve_pack(l, lk->buf->bus, lk->buf->size, r, &packet);
    if (rc) return rc;
    if (!r->points || (r->use_init_flow && !r->initial)) return -EINVAL;
    if (lk->ready != 3) return -ENODATA;
    openrve_buf *buffers[1+2*OPENRVE_LEVELS] = {lk->buf};
    unsigned used = 1;
    if (lk->external) {
        for (unsigned s=0; s<2; ++s)
            for (unsigned i=0; i<=l->last; ++i)
                buffers[used++] = lk->images[s][i];
        rc = orve_check_buffers(lk->ctx,buffers,used);
        if (rc) return rc;
    }
    const openrve_point *init = r->use_init_flow ? r->initial : r->points;
    for (unsigned i = 0; i < r->count; ++i)
        if (!inside(l, r->points[i]) || !inside(l, init[i])) return -ERANGE;

    uint8_t *t[TABLES];
    rc = tables_begin(lk, t);
    if (rc) return rc;
    size_t n = r->count * sizeof(openrve_point);
    memcpy(t[PREV], r->points, n);
    memcpy(t[NEXT], init, n);
    memset(t[STATUS], 0xff, r->count);
    memset(t[ERROR_Q7], 0xff, 2 * r->count);
    for (unsigned i = 0; i < TABLES; ++i)
        memset(lk->buf->map + l->guard[i], 0xa5, ORVE_LINE);
    rc = tables_end(lk);
    if (rc) return rc;
    rc = orve_submit(lk->ctx, &packet, buffers, used, async ? &lk->fence : NULL);
    if (!rc && async) lk->pending = r->count;
    return rc;
}

static int collect(openrve_lk *lk, unsigned count, openrve_track *dst)
{
    uint8_t *t[TABLES];
    int rc = tables_begin(lk, t);
    if (rc) return rc;
    for (unsigned i = 0; i < TABLES; ++i) {
        const uint8_t *guard = lk->buf->map + lk->l.guard[i];
        for (unsigned j = 0; j < ORVE_LINE; ++j)
            if (guard[j] != 0xa5) rc = -EOVERFLOW;
    }
    for (unsigned i = 0; !rc && i < count; ++i) {
        openrve_track *v = &lk->scratch[i];
        v->status = t[STATUS][i];
        if (v->status > 1) rc = -EIO;
        memcpy(&v->point, t[NEXT] + i * sizeof(v->point), sizeof(v->point));
        memcpy(&v->error, t[ERROR_Q7] + i * sizeof(v->error), sizeof(v->error));
    }
    int end = tables_end(lk);
    if (rc || end) return rc ? rc : end;
    if (dst) memcpy(dst, lk->scratch, count * sizeof(*dst));
    return 0;
}

int openrve_lk_run(openrve_lk *lk, const openrve_lk_request *r,
                   openrve_track *dst, size_t capacity)
{
    if (!lk || !r || !dst || capacity < r->count) return -EINVAL;
    pthread_mutex_lock(&lk->lock);
    int rc = dispatch(lk, r, 0);
    if (!rc) rc = collect(lk, r->count, dst);
    pthread_mutex_unlock(&lk->lock);
    return rc;
}

int openrve_lk_submit(openrve_lk *lk, const openrve_lk_request *r)
{
    if (!lk || !r) return -EINVAL;
    pthread_mutex_lock(&lk->lock);
    int rc = dispatch(lk, r, 1);
    pthread_mutex_unlock(&lk->lock);
    return rc;
}

int openrve_lk_fence_fd(openrve_lk *lk)
{
    if (!lk) return -EINVAL;
    pthread_mutex_lock(&lk->lock);
    int fd = lk->fence.fd;
    pthread_mutex_unlock(&lk->lock);
    return fd < 0 ? -ENOENT : fd;
}

int openrve_lk_wait(openrve_lk *lk, int ms, openrve_track *dst, size_t capacity)
{
    if (!lk || ms < -1) return -EINVAL;
    pthread_mutex_lock(&lk->lock);
    int rc;
    if (lk->fence.fd < 0) rc = -ENOENT;
    else if (dst && capacity < lk->pending) rc = -EINVAL;
    else {
        int completed = 0;
        rc = orve_wait(lk->ctx, &lk->fence, ms, &completed);
        if (completed) {
            if (!rc) rc = collect(lk, lk->pending, dst);
            lk->pending = 0;
        }
    }
    pthread_mutex_unlock(&lk->lock);
    return rc;
}
