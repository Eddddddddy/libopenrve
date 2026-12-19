// SPDX-License-Identifier: MIT
#include "lk.h"
#include <string.h>

static uint32_t align_up(uint32_t n, uint32_t a)
{
    return (n + a - 1) & ~(a - 1);
}

/* Worst case: 8 planes x 65520 x 4096 plus small aligned tables, < 2^32.
 * Keep an extra edge sample for odd dimensions at reduced levels. */
int orve_plan(const openrve_lk_config *cfg, orve_layout *l)
{
    if (!cfg || !l || cfg->max_level >= OPENRVE_LEVELS ||
        !cfg->capacity || cfg->capacity > OPENRVE_MAX_POINTS ||
        cfg->width > 4096 || cfg->height > 4096 ||
        !(cfg->width >> cfg->max_level) || !(cfg->height >> cfg->max_level))
        return -EINVAL;

    *l = (orve_layout){.width = cfg->width, .height = cfg->height,
                       .last = cfg->max_level, .capacity = cfg->capacity};
    uint32_t cursor = 0;
    for (unsigned s = 0; s < 2; ++s) {
        l->slot[s] = cursor;
        for (unsigned i = 0; i <= l->last; ++i) {
            uint32_t w = (l->width + (1u << i) - 1) >> i;
            uint32_t h = (l->height + (1u << i) - 1) >> i;
            uint32_t p = cfg->stride[s][i];
            if (!p) p = align_up(w, 16);
            if (p < w || p % 16 || p > UINT16_MAX) return -EINVAL;
            l->pitch[s][i] = p;
            l->offset[s][i] = cursor;
            cursor = align_up(cursor + p * h, ORVE_LINE);
        }
    }
    const unsigned sample[TABLES] = {8, 8, 1, 2};
    for (unsigned t = 0; t < TABLES; ++t) {
        l->table[t] = cursor;
        cursor = align_up(cursor + sample[t] * l->capacity, ORVE_LINE);
        l->guard[t] = cursor;
        cursor += ORVE_LINE;
    }
    l->bytes = cursor;
    return 0;
}

int orve_pack(const orve_layout *l, uint32_t bus, uint32_t length,
              const openrve_lk_request *r, orve_packet *packet)
{
    if (!l || !r || !packet || r->prev_slot > 1 || !r->count ||
        r->count > l->capacity || !r->max_iter || r->max_iter > 20 ||
        r->eps > 2047 || r->min_eig > 255 || r->use_init_flow > 1)
        return -EINVAL;
    if (!bus || bus % ORVE_LINE || l->bytes > length ||
        length - 1 > UINT32_MAX - bus) return -ERANGE;

    uint32_t *w = packet->word;
    memset(packet, 0, sizeof(*packet));
    w[18] = 1;
    w[22] = 5;
    w[27] = (l->width - 1) | ((l->height - 1) << 16);
    unsigned a = r->prev_slot, b = a ^ 1;
    static const unsigned stride_word[] = {28, 29, 45, 46};
    for (unsigned i = 0; i <= l->last; ++i) {
        /* Pair by level even for short pyramids. Table sizes are never pitches. */
        w[stride_word[i]] = l->pitch[a][i] | (l->pitch[b][i] << 16);
        w[30+i] = l->external_bus[a][i] ? l->external_bus[a][i] : bus + l->offset[a][i];
        w[39+i] = l->external_bus[b][i] ? l->external_bus[b][i] : bus + l->offset[b][i];
    }
    w[34] = bus + l->table[NEXT];
    w[35] = bus + l->table[STATUS];
    w[36] = bus + l->table[ERROR_Q7];
    w[38] = bus + l->table[PREV];
    w[43] = r->eps | (r->max_iter << 11) | (r->min_eig << 16) | (l->last << 24);
    w[44] = 0x21u | (r->count << 8) | (r->use_init_flow << 24);
    w[47] = w[34];
    return 0;
}
