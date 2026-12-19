// SPDX-License-Identifier: MIT
#include "cv.h"
#include <string.h>

static uint32_t align16(uint32_t x) { return (x + 15u) & ~15u; }

static uint32_t canny_plane(uint32_t w, uint32_t h)
{
    uint32_t pitch = align16((w + 3) / 4);
    return align16((pitch > w ? pitch : w) * h);
}

int openrve_cv_scratch_size(const openrve_cv *r, size_t *bytes)
{
    if (!bytes) return -EINVAL;
    *bytes = 0;
    if (!r || (unsigned)r->op > OPENRVE_ORD_STAT_FILTER ||
        !r->width || r->width > 4096 || !r->height || r->height > 4096)
        return -EINVAL;
    uint32_t w = r->width, h = r->height;
    /* Wide Filter and Sobel jobs timed out or truncated on RV1106G2.
     * Canny shares a gradient stage. Its width limit is provisional. */
    if ((r->op == OPENRVE_FILTER || r->op == OPENRVE_SOBEL ||
         r->op == OPENRVE_CANNY) && w >= 2048)
        return -ERANGE;
    if ((r->op == OPENRVE_INTEG || r->op == OPENRVE_MAG_AND_ANG) && w > 2048)
        return -ERANGE;
    switch (r->op) {
    case OPENRVE_MAG_AND_ANG:
        *bytes = 2 * align16(2*w) * h;
        break;
    case OPENRVE_CANNY:
        /* A two-bit state plane and space for up to one XY pair per pixel. */
        *bytes = canny_plane(w,h) + align16(4*w*h + 16);
        break;
    case OPENRVE_INTEG:
        *bytes = align16(6*h);
        break;
    default:
        break;
    }
    return 0;
}

/* Resolve reads first, then reject all overlaps involving writes.
 * r->src and r->dst can be different slices of one contiguous arena. */
typedef struct {
    orve_region range[ORVE_MAX_VIEWS];
    orve_pixel_job *job;
} views;

static int bind_view(views *v, openrve_view view, uint32_t width, uint32_t rows,
                     int write, orve_region *result)
{
    unsigned n = v->job->count;
    int rc = orve_resolve(v->job, view, width, rows, 0, result);
    if (rc) return rc;
    if (write)
        for (unsigned i = 0; i < n; ++i)
            if (orve_overlap(v->range[i], *result)) return -EINVAL;
    v->range[n] = *result;
    return 0;
}

static void planes(uint32_t *w, const orve_region in[3], const orve_region out[3])
{
    w[28] = in[0].pitch | (out[0].pitch << 16);
    w[29] = in[1].pitch | (out[1].pitch << 16);
    for (unsigned i = 0; i < 3; ++i) {
        w[30+i] = in[i].bus;
        w[34+i] = out[i].bus;
    }
}

static int color_planes(views *v, const openrve_view p[3], unsigned format,
                        int write, uint32_t w, uint32_t h, orve_region a[3])
{
    if (format < 2 && ((w & 1) || (!format && (h & 1)))) return -EINVAL;
    int rc = bind_view(v, p[0], format == 2 ? 3*w : w, h, write, &a[0]);
    if (rc || format == 2) return rc;
    rc = bind_view(v, p[1], w, format == 0 ? h/2 : h, write, &a[1]);
    if (rc || format != 3) return rc;
    rc = bind_view(v, p[2], w, h, write, &a[2]);
    if (rc) return rc;
    return a[0].pitch == a[2].pitch ? 0 : -EINVAL;
}

static int convert(const openrve_cv *r, views *v, uint32_t *w)
{
    openrve_conversion c = r->params.csc;
    unsigned src = c.from, dst = c.to, matrix = c.matrix;
    if (src > OPENRVE_RGB_PLANAR || dst > OPENRVE_HSV_PLANAR ||
        matrix > OPENRVE_BT709_FULL) return -EINVAL;
    unsigned rgb = src >= OPENRVE_RGB24, hsv = dst >= OPENRVE_HSV24;
    if ((rgb && !hsv && dst >= OPENRVE_RGB24) || (!rgb && dst < OPENRVE_RGB24))
        return -EINVAL;
    if (hsv) dst -= 2;
    orve_region a[3] = {0}, b[3] = {0};
    int rc = color_planes(v, r->src, src, 0, r->width, r->height, a);
    if (rc) return rc;
    rc = color_planes(v, r->dst, dst, 1, r->width, r->height, b);
    if (rc) return rc;
    planes(w, a, b);
    w[22] = 11;
    w[38] = src | (dst << 4) | (hsv << 8) | (rgb << 9) | (matrix * 0x11000u);
    return 0;
}

/* Scatter a compact 3x3 into the central nine positions of a 5x5.
 * The outer nonzero taps select the wide filter datapath. */
static int kernel_words(const openrve_kernel *k, uint32_t *w)
{
    unsigned side = k->size;
    if (side != 3 && side != 5) return -EINVAL;
    for (unsigned y = 0; y < side; ++y) {
        for (unsigned x = 0; x < side; ++x) {
            unsigned i = 5*y + x + (side == 3 ? 6 : 0);
            uint32_t c = (uint8_t)k->coeff[y*side+x];
            w[41+i/4] |= c << (8*(i%4));
            if (c && side == 5 && (!x || x == 4 || !y || y == 4)) w[38] |= 2;
        }
    }
    return 0;
}

static int scalar(const openrve_cv *r, uint32_t *w, unsigned *bytes, unsigned *axes)
{
    *bytes = 1;
    *axes = OPENRVE_X;
    switch (r->op) {
    case OPENRVE_FILTER:
    case OPENRVE_SOBEL: {
        int sobel = r->op == OPENRVE_SOBEL;
        unsigned depth = sobel ? r->params.sobel.depth : r->params.filter.depth;
        unsigned shift = sobel ? r->params.sobel.shift : r->params.filter.shift;
        if (sobel) *axes = r->params.sobel.axes;
        if (depth > OPENRVE_S16 || shift > UINT8_MAX || *axes > OPENRVE_Y)
            return -EINVAL;
        *bytes = depth >= OPENRVE_U16 ? 2 : 1;
        w[22] = sobel ? 9 : 8;
        w[38] = (shift << 8) | (sobel ? *axes << 2 : 0);
        w[39] = depth;
        return kernel_words(&r->kernel, w);
    }
    case OPENRVE_ERODE:
    case OPENRVE_DILATE:
        if (!r->params.footprint || r->params.footprint >> 25) return -EINVAL;
        w[22] = 16;
        w[38] = r->op == OPENRVE_ERODE;
        w[39] = r->params.footprint;
        break;
    case OPENRVE_INTEG:
        if ((unsigned)r->params.integral > OPENRVE_COMBINED) return -EINVAL;
        *bytes = r->params.integral == OPENRVE_SUM ? 4 : 8;
        w[22] = 6;
        w[38] = r->params.integral;
        break;
    case OPENRVE_ORD_STAT_FILTER:
        if ((unsigned)r->params.rank > OPENRVE_MIN) return -EINVAL;
        w[22] = 21;
        /* Hardware order is min, median, max. Preserve public enum values. */
        w[38] = r->params.rank == OPENRVE_MIN ? 0 : (uint32_t)r->params.rank+1;
        break;
    case OPENRVE_MAG_AND_ANG:
        *axes = OPENRVE_XY;
        *bytes = 2;
        break;
    case OPENRVE_CANNY:
        if (r->params.canny.high > UINT16_MAX ||
            r->params.canny.low > r->params.canny.high) return -EINVAL;
        break;
    default:
        return -EINVAL;
    }
    return 0;
}

/* In linked mode the ioctl packet contains only a list pointer and
 * count. Each entry holds registers 22..53 followed by readback space. */
static int linked(const openrve_cv *r, views *v, openrve_buf *list,
                  const orve_region in[3], const orve_region dst[3],
                  uint32_t scratch, orve_cv_job *out)
{
    int mag = r->op == OPENRVE_MAG_AND_ANG;
    int sq = r->op == OPENRVE_INTEG;
    unsigned n = mag || sq ? 2 : 3;
    orve_region commands = {0};
    uint32_t step = sizeof(out->nodes[0]);
    int rc;
    if (list) {
        rc = bind_view(v, (openrve_view){.buf=list}, step*n, 1, 1, &commands);
        if (rc) return rc;
    }
    uint32_t *top = out->job.packet.word;
    uint32_t shape = top[27];
    /* The first SQSUM after another integral mode can be shifted one
     * sample. Replay into the same destination before signaling the fence. */
    if (sq) for (unsigned i = 0; i < n; ++i)
        memcpy(out->nodes[i]+4, top+22, 32*sizeof(*top));
    memset(top, 0, sizeof(out->job.packet.word));
    top[8] = commands.bus;
    top[9] = n;
    top[10] = top[11] = 1;
    uint32_t pitch = mag ? align16(2*r->width) : align16((r->width+3)/4);
    uint32_t second = scratch + (mag ? pitch*r->height : canny_plane(r->width,r->height));
    for (unsigned i = 0; i < n; ++i) {
        uint32_t *node = out->nodes[i];
        uint32_t base = commands.bus + i*step;
        node[0] = base + step;
        node[1] = (i << 16) | (i+1 == n ? 6u : 4u);
        node[2] = base + 16;
        node[3] = base + 144;
        if (sq) continue;
        uint32_t w[ORVE_WORDS] = {0};
        w[27] = shape;
        if (!mag || !i) {
            rc = kernel_words(&r->kernel, w);
            if (rc) return rc;
            w[38] = 2; /* linked stages always consume the 5x5 field */
            w[39] = OPENRVE_S16;
        }
        if (mag) {
            orve_region g[3] = {{scratch,pitch,0}, {second,pitch,0}, {0}};
            w[22] = i ? 14 : 9;
            planes(w, i ? g : in, i ? dst : g);
        } else {
            w[22] = 2;
            w[28] = (i ? pitch : in[0].pitch) | ((i == 2 ? dst[0].pitch : pitch) << 16);
            /* The secondary linear block contributes a 16-bit size tag,
             * never a bound. Validate the full allocation independently. */
            uint32_t stack_bytes = 4*r->width*r->height + 16;
            w[29] = pitch | ((stack_bytes & 65535u) << 16);
            w[30] = i ? scratch : in[0].bus;
            w[31] = scratch;
            w[34] = i == 2 ? dst[0].bus : scratch;
            w[35] = second;
            w[38] |= (5u << 16) | ((i+1) << 24);
            w[40] = r->params.canny.low | (r->params.canny.high << 16);
        }
        memcpy(node+4, w+22, 32*sizeof(*w));
    }
    return 0;
}

static int encode(const openrve_cv *r, openrve_buf *list, orve_cv_job *out)
{
    if (!out) return -EINVAL;
    size_t size;
    int rc = openrve_cv_scratch_size(r, &size);
    if (rc) return rc;
    *out = (orve_cv_job){0};
    views v = {.job=&out->job};
    uint32_t *w = out->job.packet.word;
    w[18] = 1;
    w[27] = (r->width-1) | ((r->height-1) << 16);
    if (r->op == OPENRVE_CSC) return convert(r, &v, w);
    unsigned bytes, axes;
    rc = scalar(r, w, &bytes, &axes);
    if (rc) return rc;
    orve_region src[3] = {0}, dst[3] = {0}, scratch = {0};
    rc = bind_view(&v, r->src[0], r->width, r->height, 0, &src[0]);
    if (rc) return rc;
    if (axes != OPENRVE_Y) {
        rc = bind_view(&v, r->dst[0], bytes*r->width, r->height, 1, &dst[0]);
        if (rc) return rc;
    }
    if (axes != OPENRVE_X) {
        unsigned second = r->op == OPENRVE_MAG_AND_ANG ? 1 : bytes;
        rc = bind_view(&v, r->dst[1], second*r->width, r->height, 1, &dst[1]);
        if (rc) return rc;
    }
    if (size) {
        if (r->scratch.stride) return -EINVAL;
        rc = bind_view(&v, r->scratch, 16, (uint32_t)(size/16), 1, &scratch);
        if (rc) return rc;
    }
    if (r->op == OPENRVE_MAG_AND_ANG || r->op == OPENRVE_CANNY)
        return linked(r, &v, list, src, dst, scratch.bus, out);
    planes(w, src, dst);
    if (r->op == OPENRVE_INTEG) {
        w[29] = 6*r->height;
        w[31] = scratch.bus;
        if (r->params.integral == OPENRVE_SQSUM)
            return linked(r, &v, list, src, dst, scratch.bus, out);
    }
    return 0;
}

int orve_cv_pack(const openrve_cv *r, openrve_buf *list, orve_cv_job *out)
{
    int rc = encode(r, list, out);
    if (!rc && !list && out->job.packet.word[11]) return -EINVAL;
    return rc;
}

/* The batch builder relocates every node header at execution time. */
int orve_cv_nodes(const openrve_cv *r, orve_cv_job *out)
{
    return encode(r, NULL, out);
}
