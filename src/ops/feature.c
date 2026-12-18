// SPDX-License-Identifier: MIT
#include "feature.h"
#include <string.h>

static int metadata(openrve_view view, size_t size, uint32_t state[2], int write)
{
    size_t offset=view.offset+size-16;
    void *ptr;
    int rc=openrve_buf_begin(view.buf,offset,16,&ptr);
    if (rc) return rc;
    if (write) memcpy(ptr,state,2*sizeof(*state));
    else memcpy(state,ptr,2*sizeof(*state));
    return openrve_buf_end(view.buf,offset,16);
}

static int prepare(const openrve_feature *r, orve_feature_job *job)
{
    uint32_t state[2]={0};
    int rc;
    if (r->op==OPENRVE_ST_CORNER)
        rc=metadata(r->aux,job->sizes.aux,state,0);
    else if (r->op==OPENRVE_GMM && !r->params.gmm.reset) {
        rc=metadata(r->scratch,job->sizes.scratch,state,0);
        if (rc) return rc;
        if (state[1]>1) return -ERANGE;
        if (state[1]) {
            uint32_t *w=job->job.packet.word;
            uint32_t first=w[32];
            w[32]=w[46];
            w[46]=first;
            job->next_bank=0;
        }
    } else return 0;
    return rc ? rc : orve_feature_counter(r,job,state[0]);
}

static int complete(const openrve_feature *r, const orve_feature_job *job)
{
    const uint32_t *w=job->job.packet.word;
    uint32_t pixels=r->width*r->height, n;
    switch (r->op) {
    case OPENRVE_NCC: {
        void *p;
        int rc=openrve_buf_begin(r->dst.buf,r->dst.offset,32,&p);
        if (rc) return rc;
        memcpy(p,w+38,24);
        memset((uint8_t *)p+24,0,8);
        return openrve_buf_end(r->dst.buf,r->dst.offset,32);
    }
    case OPENRVE_ST_CANDIDATES:
        n=w[41];
        if (n>pixels) return -EOVERFLOW;
        break;
    case OPENRVE_ST_CORNER:
    case OPENRVE_ST_SORTED:
        n=w[43];
        if (n>r->params.st.limit) return -EOVERFLOW;
        break;
    case OPENRVE_GMM:
        if (w[45]>=pixels*r->params.gmm.components) return -EOVERFLOW;
        n=w[45]+1;
        return metadata(r->scratch,job->sizes.scratch,(uint32_t[2]){n,job->next_bank},1);
    default: return 0;
    }
    return metadata(r->dst,job->sizes.dst,(uint32_t[2]){n,0},1);
}

int openrve_feature_run(openrve_ctx *ctx, const openrve_feature *r)
{
    if (!ctx) return -EINVAL;
    orve_feature_job f;
    int rc=orve_feature_pack(r,&f);
    if (!rc) rc=orve_check_buffers(ctx,f.job.buffers,f.job.count);
    if (!rc) rc=prepare(r,&f);
    if (!rc) rc=orve_dispatch(ctx,&f.job,NULL);
    return rc ? rc : complete(r,&f);
}

int openrve_feature_submit(openrve_ctx *ctx, const openrve_feature *r, openrve_fence **out)
{
    if (!out) return -EINVAL;
    *out=NULL;
    if (!ctx || !r) return -EINVAL;
    /* END copies registers to userspace at submission in async mode.
     * A later fence cannot make that stale copy into a valid result. */
    if (r->op==OPENRVE_NCC || r->op==OPENRVE_GMM || r->op==OPENRVE_ST_CANDIDATES ||
        r->op==OPENRVE_ST_CORNER || r->op==OPENRVE_ST_SORTED) return -ENOTSUP;
    orve_feature_job f;
    int rc=orve_feature_pack(r,&f);
    return rc ? rc : orve_dispatch(ctx,&f.job,out);
}

static uint32_t load32(const uint8_t *p)
{
    uint32_t word;
    memcpy(&word,p,sizeof word);
    return word;
}

static uint16_t load16(const uint8_t *p)
{
    uint16_t half;
    memcpy(&half,p,sizeof half);
    return half;
}

int openrve_corners_read(openrve_view table, openrve_corner *points,
                          size_t capacity, size_t *count)
{
    if (!count || table.stride || table.offset%16 || (!points && capacity)) return -EINVAL;
    *count=0;
    void *ptr;
    int rc=openrve_buf_begin(table.buf,table.offset,ORVE_CORNER_BYTES,&ptr);
    if (rc) return rc;
    const uint8_t *p=ptr;
    uint32_t n=load32(p+ORVE_CORNER_BYTES-16);
    if (n>OPENRVE_MAX_CORNERS) rc=-EOVERFLOW;
    else {
        /* Check the whole table before exposing any partial output. */
        for (uint32_t i=0;i<n;++i)
            if (load32(p+4*i)>>30) { rc=-EIO; break; }
        if (!rc && n>capacity) rc=-ENOSPC;
    }
    if (!rc) for (uint32_t i=0;i<n;++i) {
        uint32_t v=load32(p+4*i);
        points[i]=(openrve_corner){v&2047u,(v>>11)&2047u,(uint8_t)(v>>22)};
    }
    int end=openrve_buf_end(table.buf,table.offset,ORVE_CORNER_BYTES);
    if (end) return end;
    if (!rc || rc==-ENOSPC) *count=n;
    return rc;
}

int openrve_regions_read(openrve_view table, openrve_region *regions,
                          size_t capacity, size_t *count, uint32_t *area_threshold)
{
    if (!count || table.stride || table.offset%16 || (!regions && capacity)) return -EINVAL;
    *count=0;
    void *ptr;
    int rc=openrve_buf_begin(table.buf,table.offset,ORVE_REGION_BYTES,&ptr);
    if (rc) return rc;
    const uint8_t *p=ptr;
    uint32_t threshold=load32(p);
    size_t n=0;
    for (unsigned i=1;i<=OPENRVE_MAX_REGIONS;++i)
        n+=load32(p+12*i)!=0;
    if (p[4] || p[5]!=n) rc=-EIO;
    else if (n>capacity) rc=-ENOSPC;
    else {
        size_t k=0;
        for (unsigned i=1;i<=OPENRVE_MAX_REGIONS;++i) {
            const uint8_t *q=p+12*i;
            uint32_t area=load32(q);
            if (area) regions[k++]=(openrve_region){area,load16(q+4),load16(q+6),
                                                    load16(q+8),load16(q+10),(uint8_t)i};
        }
    }
    int end=openrve_buf_end(table.buf,table.offset,ORVE_REGION_BYTES);
    if (end) return end;
    if (!rc || rc==-ENOSPC) {
        *count=n;
        if (area_threshold) *area_threshold=threshold;
    }
    return rc;
}
