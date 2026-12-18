// SPDX-License-Identifier: MIT
#include "pixels.h"

/* A view always covers complete DMA rows, including final row padding. */
int orve_resolve(orve_pixel_job *job, openrve_view v, uint32_t bytes,
                 uint32_t rows, int table, orve_region *out)
{
    openrve_buf *b = v.buf;
    if (job->count >= ORVE_MAX_VIEWS || !b || (v.offset & 15)) return -EINVAL;
    uint32_t pitch = v.stride ? v.stride : ((bytes + 15) & ~15u);
    if (pitch < bytes || pitch > UINT16_MAX || (pitch & 15) ||
        (table && pitch != bytes)) return -EINVAL;

    uint64_t size = (uint64_t)pitch * rows;
    if (v.offset >= b->size || size > b->size - v.offset) return -ERANGE;
    uint64_t bus = (uint64_t)b->bus + v.offset;
    if (!b->bus || (bus & 15) || bus + size - 1 > UINT32_MAX) return -ERANGE;
    *out = (orve_region){(uint32_t)bus, pitch, (uint32_t)(bus + size - 1)};
    job->buffers[job->count++] = b;
    return 0;
}

int orve_overlap(orve_region input, orve_region dst)
{
    return input.bus && input.bus <= dst.last && dst.bus <= input.last;
}

static int dma_fields(const openrve_dma_options *d, uint32_t *w,
                      uint32_t *width, uint32_t *height)
{
    switch (d->mode) {
    case OPENRVE_COPY:
        return 0;
    case OPENRVE_EXTRACT: {
        uint32_t s = d->segment;
        if ((s != 2 && s != 3 && s != 4 && s != 8 && s != 16) ||
            !d->take || d->take >= s || !d->row_step || d->row_step > 255 ||
            *width % s || *height % d->row_step) return -EINVAL;
        *width = *width / s * d->take;
        *height /= d->row_step;
        w[38] = 1;
        w[41] = s | (d->take << 8) | (d->row_step << 16);
        return 0;
    }
    case OPENRVE_FILL3:
    case OPENRVE_FILL8:
        if (d->mode == OPENRVE_FILL3 && d->pattern > 0xffffffu) return -EINVAL;
        w[38] = d->mode == OPENRVE_FILL3 ? 2 : 3;
        w[39] = (uint32_t)d->pattern;
        w[40] = (uint32_t)(d->pattern >> 32);
        return 0;
    default:
        return -EINVAL;
    }
}

int orve_pixels_pack(const openrve_pixels *r, orve_pixel_job *job)
{
    if (!r || !job || !r->width || !r->height ||
        r->width > 4096 || r->height > 4096) return -EINVAL;

    *job = (orve_pixel_job){0};
    uint32_t *w = job->packet.word;
    uint32_t dst_bytes = r->width, dst_rows = r->height;
    uint32_t aux_bytes = 0, aux_rows = 0;
    int fill = 0, rc;
    w[18] = 1;
    w[27] = (r->width - 1) | ((r->height - 1) << 16);

    switch (r->op) {
    case OPENRVE_DMA:
        w[22] = 10;
        rc = dma_fields(&r->params.dma, w, &dst_bytes, &dst_rows);
        if (rc) return rc;
        fill = r->params.dma.mode == OPENRVE_FILL3 || r->params.dma.mode == OPENRVE_FILL8;
        break;
    case OPENRVE_HIST:
        w[22] = 12;
        dst_bytes = 256 * sizeof(uint32_t);
        dst_rows = 1;
        break;
    case OPENRVE_MAP:
        w[22] = 15;
        if ((unsigned)r->params.map > OPENRVE_MAP_U16) return -EINVAL;
        /* RV1106G2 mode 2 emits U8. Mode 1 copies both bytes of each
         * 16-bit entry verbatim, independent of its signed interpretation. */
        w[38] = r->params.map == OPENRVE_MAP_U8 ? 0 : 1;
        aux_bytes = w[38] ? 512 : 256;
        aux_rows = 1;
        if (w[38]) dst_bytes *= 2;
        break;
    case OPENRVE_THRESH: {
        const openrve_threshold *t = &r->params.thresh;
        if (t->replace > 7 || t->low > t->high || t->high > 255) return -EINVAL;
        w[22] = 20;
        w[39] = t->replace;
        for (unsigned i = 0; i < 3; ++i) {
            if (t->value[i] > 255) return -EINVAL;
            w[40+i] = t->value[i];
        }
        w[43] = t->low;
        w[44] = t->high;
        break;
    }
    case OPENRVE_ADD:
    case OPENRVE_SUB:
    case OPENRVE_AND:
    case OPENRVE_OR:
    case OPENRVE_XOR:
        w[22] = 13;
        aux_bytes = r->width;
        aux_rows = r->height;
        if (r->op == OPENRVE_ADD) {
            if (r->params.add.a > 65535 || r->params.add.b > 65535) return -EINVAL;
            w[38] = 5;
            w[39] = r->params.add.a | (r->params.add.b << 16);
        } else if (r->op == OPENRVE_SUB) {
            if ((unsigned)r->params.sub > OPENRVE_HALF_DIFF) return -EINVAL;
            w[38] = r->params.sub == OPENRVE_ABSDIFF ? 3 : 4;
        } else {
            w[38] = r->op == OPENRVE_AND ? 0 : r->op == OPENRVE_OR ? 1 : 2;
        }
        break;
    default:
        return -EINVAL;
    }

    orve_region src = {0}, aux = {0}, dst;
    if (!fill) {
        rc = orve_resolve(job, r->src, r->width, r->height, 0, &src);
        if (rc) return rc;
    }
    if (aux_bytes) {
        rc = orve_resolve(job, r->aux, aux_bytes, aux_rows, r->op == OPENRVE_MAP, &aux);
        if (rc) return rc;
    }
    rc = orve_resolve(job, r->dst, dst_bytes, dst_rows, r->op == OPENRVE_HIST, &dst);
    if (rc) return rc;
    if (orve_overlap(src, dst) || orve_overlap(aux, dst)) return -EINVAL;
    if (r->op == OPENRVE_HIST) aux = dst;
    w[28] = src.pitch | (dst.pitch << 16);
    w[29] = aux.pitch;
    w[30] = src.bus;
    w[31] = aux.bus;
    w[34] = dst.bus;
    return 0;
}
