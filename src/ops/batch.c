// SPDX-License-Identifier: MIT
#include "cv.h"
#include "feature.h"
#include <stdlib.h>
#include <string.h>

enum { MAX_BUFFERS = OPENRVE_BATCH_MAX_NODES * ORVE_MAX_VIEWS };
typedef uint32_t node[ORVE_NODE_WORDS];
_Static_assert(sizeof(node)==304 && OPENRVE_BATCH_MAX_NODES*sizeof(node)<=4096,
               "command page capacity");

struct openrve_batch {
    openrve_ctx *ctx;
    atomic_uint refs, busy;
    unsigned count, used;
    uint32_t config[OPENRVE_BATCH_MAX_NODES][32];
    openrve_buf *buffers[MAX_BUFFERS+1]; /* last slot is for the private page */
};

int openrve_batch_create(openrve_ctx *ctx, openrve_batch **out)
{
    if (!out) return -EINVAL;
    *out = NULL;
    if (!ctx) return -EINVAL;
    openrve_batch *b = calloc(1,sizeof(*b));
    if (!b) return -ENOMEM;
    atomic_init(&b->refs,1);
    atomic_init(&b->busy,0);
    orve_retain(ctx);
    b->ctx = ctx;
    *out = b;
    return 0;
}

void openrve_batch_destroy(openrve_batch *b)
{
    if (!b || atomic_fetch_sub(&b->refs,1)!=1) return;
    while (b->used) openrve_buf_free(b->buffers[--b->used]);
    openrve_close(b->ctx);
    free(b);
}

void orve_batch_done(openrve_batch *b)
{
    atomic_store(&b->busy,0);
    openrve_batch_destroy(b);
}

static int append(openrve_batch *b, const orve_pixel_job *job, const orve_cv_job *linked)
{
    if (!b) return -EINVAL;
    if (atomic_load(&b->busy)) return -EBUSY;
    unsigned n = linked ? job->packet.word[9] : 1;
    if (n > OPENRVE_BATCH_MAX_NODES-b->count) return -E2BIG;
    int rc = orve_check_buffers(b->ctx,job->buffers,job->count);
    if (rc) return rc;
    for (unsigned i=0; i<job->count; ++i) {
        openrve_buf *buf = job->buffers[i];
        unsigned j=0;
        while (j<b->used && b->buffers[j]!=buf) ++j;
        if (j==b->used) {
            atomic_fetch_add(&buf->refs,1);
            b->buffers[b->used++] = buf;
        }
    }
    for (unsigned i=0; i<n; ++i) {
        const uint32_t *p = linked ? linked->nodes[i]+4 : job->packet.word+22;
        memcpy(b->config[b->count++],p,sizeof(b->config[0]));
    }
    return 0;
}

int openrve_batch_add_pixels(openrve_batch *b, const openrve_pixels *r)
{
    if (!b || !r) return -EINVAL;
    orve_pixel_job job;
    int rc = orve_pixels_pack(r,&job);
    if (rc) return rc;
    if (r->op==OPENRVE_HIST) {
        /* Zero the bins at the point of use, even when an earlier node
         * reads the same bytes. The clear requires no host mapping. */
        if (atomic_load(&b->busy)) return -EBUSY;
        if (b->count+2 > OPENRVE_BATCH_MAX_NODES) return -E2BIG;
        openrve_pixels zero = {.op=OPENRVE_DMA,.width=1024,.height=1,.dst=r->dst,
                               .params.dma.mode=OPENRVE_FILL8};
        orve_pixel_job clear;
        rc = orve_pixels_pack(&zero,&clear);
        if (rc) return rc;
        rc = append(b,&job,NULL);
        if (rc) return rc;
        memcpy(b->config[b->count],b->config[b->count-1],sizeof b->config[0]);
        memcpy(b->config[b->count-1],clear.packet.word+22,sizeof b->config[0]);
        ++b->count;
        return 0;
    }
    return append(b,&job,NULL);
}

int openrve_batch_add_cv(openrve_batch *b, const openrve_cv *r)
{
    orve_cv_job cv;
    int rc = orve_cv_nodes(r,&cv);
    return rc ? rc : append(b,&cv.job,cv.job.packet.word[11] ? &cv : NULL);
}

int openrve_batch_add_feature(openrve_batch *b, const openrve_feature *r)
{
    if (!b || !r) return -EINVAL;
    if (r->op!=OPENRVE_LBP && r->op!=OPENRVE_SAD && r->op!=OPENRVE_CCL)
        return -ENOTSUP;
    orve_feature_job f;
    int rc = orve_feature_pack(r,&f);
    return rc ? rc : append(b,&f.job,NULL);
}

int openrve_batch_add_transform(openrve_batch *b, const openrve_transform *r)
{
    orve_pixel_job job;
    int rc = orve_transform_pack(r,&job);
    return rc ? rc : append(b,&job,NULL);
}

int openrve_batch_add_bg(openrve_batch *b, const openrve_bg *r)
{
    orve_pixel_job job;
    int rc = orve_bg_pack(r,&job);
    return rc ? rc : append(b,&job,NULL);
}

static int write_list(openrve_batch *b, openrve_buf *page, orve_packet *packet)
{
    size_t bytes = b->count*sizeof(node);
    void *mapping;
    int rc = openrve_buf_begin(page,0,bytes,&mapping);
    if (rc) return rc;
    node *list = mapping;
    memset(mapping,0,bytes);
    for (unsigned i=0; i<b->count; ++i) {
        uint32_t base = page->bus + i*sizeof(node);
        list[i][0] = base + sizeof(node);
        list[i][1] = (i<<16) | (i+1==b->count ? 6u : 4u);
        list[i][2] = base+16;
        list[i][3] = base+144;
        memcpy(list[i]+4,b->config[i],sizeof b->config[i]);
    }
    packet->word[8] = page->bus;
    packet->word[9] = b->count;
    packet->word[10] = packet->word[11] = 1;
    return openrve_buf_end(page,0,bytes);
}

static int execute(openrve_batch *b, openrve_fence **out)
{
    if (!b || !b->count) return -EINVAL;
    if (atomic_exchange(&b->busy,1)) return -EBUSY;
    atomic_fetch_add(&b->refs,1);
    openrve_buf *page = NULL;
    orve_packet packet = {0};
    int rc = orve_check_buffers(b->ctx,b->buffers,b->used);
    if (!rc) rc = orve_list_take(b->ctx,&page);
    if (!rc) rc = write_list(b,page,&packet);
    if (!rc) {
        b->buffers[b->used] = page;
        rc = orve_dispatch_many(b->ctx,&packet,b->buffers,b->used+1,b,out);
    }
    if (!rc && out) {
        openrve_buf_free(page); /* fence now owns page and execution reference */
    } else {
        if (page) orve_list_put(b->ctx,page);
        orve_batch_done(b);
    }
    return rc;
}

int openrve_batch_run(openrve_batch *b)
{
    return execute(b,NULL);
}

int openrve_batch_submit(openrve_batch *b, openrve_fence **out)
{
    if (!out) return -EINVAL;
    *out = NULL;
    return execute(b,out);
}

int openrve_pyramid_scratch_size(const openrve_pyramid *r, size_t *bytes)
{
    if (!bytes) return -EINVAL;
    *bytes = 0;
    if (!r || !r->width || !r->height || r->width>4096 || r->height>4096 ||
        r->max_level>=OPENRVE_LEVELS) return -EINVAL;
    if (!r->max_level) return 0;
    if (r->width>=2048) return -ERANGE;
    unsigned mask = (1u<<r->max_level)-1;
    if ((r->width | r->height) & mask) return -EINVAL;
    *bytes = ((r->width+15u)&~15u)*r->height;
    return 0;
}

int openrve_batch_add_pyramid(openrve_batch *b, const openrve_pyramid *r)
{
    size_t size;
    if (!b) return -EINVAL;
    if (atomic_load(&b->busy)) return -EBUSY;
    int rc = openrve_pyramid_scratch_size(r,&size);
    if (rc) return rc;
    orve_pixel_job check = {0};
    orve_region v[OPENRVE_LEVELS+2];
    rc = orve_resolve(&check,r->src,r->width,r->height,0,&v[0]);
    if (rc) return rc;
    unsigned alias = 0;
    for (unsigned i=0; i<=r->max_level; ++i) {
        rc = orve_resolve(&check,r->level[i],r->width>>i,r->height>>i,0,&v[i+1]);
        if (rc) return rc;
        if (!i && v[0].bus==v[1].bus && v[0].pitch==v[1].pitch) {
            alias = 1;
            continue;
        }
        for (unsigned j=0; j<=i; ++j)
            if (orve_overlap(v[i+1],v[j])) return -EINVAL;
    }
    if (size) {
        if (r->scratch.stride) return -EINVAL;
        orve_region tmp;
        rc = orve_resolve(&check,r->scratch,16,(uint32_t)(size/16),0,&tmp);
        if (rc) return rc;
        for (unsigned i=0; i<=r->max_level+1; ++i)
            if (orve_overlap(v[i],tmp)) return -EINVAL;
    } else if (alias) return -EINVAL;
    rc = orve_check_buffers(b->ctx,check.buffers,check.count);
    if (rc) return rc;
    if (b->count+1-alias+2*r->max_level>OPENRVE_BATCH_MAX_NODES) return -E2BIG;
    unsigned used = b->used, count = b->count;
    if (!alias) {
        openrve_pixels copy = {.op=OPENRVE_DMA,.src=r->src,.dst=r->level[0],
                               .width=r->width,.height=r->height};
        rc = openrve_batch_add_pixels(b,&copy);
    }
    for (unsigned i=0; !rc && i<r->max_level; ++i) {
        openrve_cv blur = {.op=OPENRVE_FILTER,.width=r->width>>i,.height=r->height>>i,
            .src={r->level[i]},.dst={r->scratch},.params.filter={OPENRVE_U8,8},
            .kernel={5,{1,4,6,4,1, 4,16,24,16,4, 6,24,36,24,6,
                        4,16,24,16,4, 1,4,6,4,1}}};
        openrve_pixels sub = {.op=OPENRVE_DMA,.width=blur.width,.height=blur.height,
            .src=r->scratch,.dst=r->level[i+1],.params.dma={OPENRVE_EXTRACT,2,1,2,0}};
        rc = openrve_batch_add_cv(b,&blur);
        if (!rc) rc = openrve_batch_add_pixels(b,&sub);
    }
    if (rc) {
        b->count = count;
        while (b->used>used) openrve_buf_free(b->buffers[--b->used]);
    }
    return rc;
}

static int pyramid(openrve_ctx *ctx, const openrve_pyramid *r, openrve_fence **out)
{
    openrve_batch *b;
    int rc = openrve_batch_create(ctx,&b);
    if (rc) return rc;
    rc = openrve_batch_add_pyramid(b,r);
    if (!rc) rc = execute(b,out);
    openrve_batch_destroy(b);
    return rc;
}

int openrve_pyramid_run(openrve_ctx *ctx, const openrve_pyramid *r)
{
    return pyramid(ctx,r,NULL);
}

int openrve_pyramid_submit(openrve_ctx *ctx, const openrve_pyramid *r, openrve_fence **out)
{
    if (!out) return -EINVAL;
    *out = NULL;
    return pyramid(ctx,r,out);
}
