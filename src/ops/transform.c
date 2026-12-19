// SPDX-License-Identifier: MIT
#include "cv.h"

static int threshold(const openrve_transform *r, uint32_t *w)
{
    openrve_depth src = r->params.threshold.input, dst = r->params.threshold.output;
    int sign = src == OPENRVE_S16;
    int neg = dst == OPENRVE_S8;
    int32_t low = r->params.threshold.low, high = r->params.threshold.high;
    if ((!sign && src != OPENRVE_U16) || (neg ? !sign : dst != OPENRVE_U8) ||
        r->params.threshold.preserve_middle > 1 || low > high ||
        low < (sign ? INT16_MIN : 0) || high > (sign ? INT16_MAX : UINT16_MAX))
        return -EINVAL;
    w[22] = 20;
    w[38] = 1u | (sign ? 2u : 0u) | (neg ? 8u : 0u);
    w[39] = r->params.threshold.preserve_middle ? 5 : 7;
    for (unsigned i = 0; i < 3; ++i) {
        int32_t x = r->params.threshold.value[i];
        if (x < (neg ? -128 : 0) || x > (neg ? 127 : 255)) return -EINVAL;
        w[40+i] = (uint8_t)x;
    }
    w[43] = (uint32_t)low;
    w[44] = (uint32_t)high;
    return 0;
}

int orve_transform_pack(const openrve_transform *r, orve_pixel_job *job)
{
    if (!r || !job || !r->width || !r->height || r->width > 4096 || r->height > 4096)
        return -EINVAL;
    if (r->op == OPENRVE_NORM_GRAD) {
        openrve_cv g = {.op=OPENRVE_SOBEL, .width=r->width, .height=r->height,
            .src={r->src}, .dst={r->dst[0],r->dst[1]}, .kernel=r->params.gradient.kernel,
            .params.sobel={OPENRVE_S8,r->params.gradient.shift,r->params.gradient.axes}};
        orve_cv_job cv;
        int rc = orve_cv_pack(&g, NULL, &cv);
        if (rc) return rc;
        *job = cv.job;
        job->packet.word[38] |= 2; /* normalized gradients use the 5x5 field */
        return 0;
    }
    *job = (orve_pixel_job){0};
    uint32_t *w = job->packet.word;
    w[18] = 1;
    w[27] = (r->width-1) | ((r->height-1)<<16);
    if (r->op == OPENRVE_CAST) {
        uint32_t n = r->params.cast.numerator, d = r->params.cast.denominator;
        int32_t bias = r->params.cast.bias;
        if ((unsigned)r->params.cast.mode > OPENRVE_U16_U8 || n > 255 ||
            !d || d > 65535 || bias < -128 || bias > 127) return -EINVAL;
        w[22] = 18;
        openrve_cast_mode mode = r->params.cast.mode;
        /* w42 is both the lower clip and an additive offset. Cancel
         * the offset in w45 to preserve zero for signed/absolute output.
         * ABS acts on the rounded signed value, including negative ties. */
        int32_t lower = mode == OPENRVE_S16_S8 ? -128 :
                        mode == OPENRVE_S16_ABS_U8 ? -255 : 0;
        w[38] = mode == OPENRVE_U16_U8 ? 1u : mode == OPENRVE_S16_S8 ? 11u : 3u;
        w[39] = mode;
        w[41] = UINT16_MAX;
        w[42] = (uint32_t)lower;
        w[43] = mode == OPENRVE_S16_S8 ? 127 : UINT8_MAX;
        w[44] = (uint32_t)((((uint64_t)n << 24) + d/2) / d);
        w[45] = (uint32_t)(mode == OPENRVE_S16_BIAS_U8 ? bias : -lower);
    } else if (r->op == OPENRVE_THRESH16) {
        int rc = threshold(r, w);
        if (rc) return rc;
    } else return -EINVAL;
    orve_region a, b;
    int rc = orve_resolve(job, r->src, 2*r->width, r->height, 0, &a);
    if (!rc) rc = orve_resolve(job, r->dst[0], r->width, r->height, 0, &b);
    if (rc) return rc;
    if (orve_overlap(a,b)) return -EINVAL;
    w[28] = a.pitch | (b.pitch<<16);
    w[30] = a.bus;
    w[34] = b.bus;
    return 0;
}

int openrve_bg_model_size(const openrve_bg *r, size_t *bytes)
{
    if (!bytes) return -EINVAL;
    *bytes = 0;
    if (!r || !r->width || !r->height || r->width > 4096 || r->height > 4096)
        return -EINVAL;
    uint32_t row = 14*r->width;
    uint32_t pitch = r->model.stride ? r->model.stride : ((row+15)&~15u);
    if (pitch < row || (pitch & 15) || pitch > UINT16_MAX) return -EINVAL;
    *bytes = pitch*r->height;
    return 0;
}

int orve_bg_pack(const openrve_bg *r, orve_pixel_job *job)
{
    size_t size;
    int rc = openrve_bg_model_size(r, &size);
    if (rc || !job || (unsigned)r->op > OPENRVE_BG_UPDATE ||
        r->frames < 10 || r->frames > 100 || r->diff_min < 5 ||
        r->diff_max > 15 || r->diff_min > r->diff_max || r->reset > 1)
        return -EINVAL;
    int update = r->op == OPENRVE_BG_UPDATE;
    if (update && (r->reset || !r->fast_rate || r->fast_rate > 10 || r->alpha > 255))
        return -EINVAL;
    *job = (orve_pixel_job){0};
    orve_region v[4] = {{0}};
    openrve_view plane[] = {r->src,r->model,r->foreground,r->background};
    for (unsigned i = 0; i < (update ? 4u : 2u); ++i) {
        uint32_t bytes = i == 1 ? (uint32_t)(size/r->height) : r->width;
        rc = orve_resolve(job, plane[i], bytes, r->height, 0, &v[i]);
        if (rc) return rc;
        for (unsigned k = 0; k < i; ++k)
            if (orve_overlap(v[k],v[i])) return -EINVAL;
    }
    uint32_t *w = job->packet.word;
    w[18] = 1;
    w[22] = 1;
    w[27] = (r->width-1) | ((r->height-1)<<16);
    w[28] = v[0].pitch | (v[2].pitch<<16);
    /* Model writes are dense even for odd widths. Read the same stream
     * on the next frame. Alignment padding is capacity at the end. */
    w[29] = 14*r->width | (v[3].pitch<<16);
    w[30] = v[0].bus;
    w[31] = w[46] = v[1].bus;
    w[34] = v[2].bus;
    w[35] = v[3].bus;
    w[38] = update ? 0 : (1u | (r->reset<<1));
    w[39] = r->diff_max | (r->diff_min<<8);
    if (update) w[39] |= (r->fast_rate<<16) | (r->alpha<<24);
    w[40] = r->frames | ((r->frames/10)<<8);
    return 0;
}

static int execute(openrve_ctx *ctx, const openrve_transform *t,
                   const openrve_bg *bg, openrve_fence **f)
{
    if (!ctx) return -EINVAL;
    orve_pixel_job job;
    int rc = t ? orve_transform_pack(t,&job) : orve_bg_pack(bg,&job);
    return rc ? rc : orve_dispatch(ctx,&job,f);
}

int openrve_transform_run(openrve_ctx *ctx, const openrve_transform *r)
{
    return execute(ctx,r,NULL,NULL);
}

int openrve_transform_submit(openrve_ctx *ctx, const openrve_transform *r, openrve_fence **out)
{
    if (!out) return -EINVAL;
    *out = NULL;
    return execute(ctx,r,NULL,out);
}

int openrve_bg_run(openrve_ctx *ctx, const openrve_bg *r)
{
    return execute(ctx,NULL,r,NULL);
}

int openrve_bg_submit(openrve_ctx *ctx, const openrve_bg *r, openrve_fence **out)
{
    if (!out) return -EINVAL;
    *out = NULL;
    return execute(ctx,NULL,r,out);
}
