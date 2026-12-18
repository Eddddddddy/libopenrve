// SPDX-License-Identifier: MIT
/* Interpret only command words. This test model makes explicit hypotheses
 * for rounding, threshold equality, fill order and interval extraction. */
#include "check.h"
#include "pixel_model.h"
#include <string.h>

static uint8_t binary(const uint32_t *w, unsigned a, unsigned b)
{
    switch (w[38]) {
    case 0: return a & b;
    case 1: return a | b;
    case 2: return a ^ b;
    case 3: return a < b ? b-a : a-b;
    case 4: return (uint8_t)(((a-b) & 511u) >> 1);
    case 5: {
        unsigned sum = a * (w[39] & 65535u) + b * (w[39] >> 16);
        return (uint8_t)(sum >> 16);
    }
    default: CHECK(0); return 0;
    }
}

void test_pixel_model(const uint32_t *w, test_resolve resolve)
{
    unsigned width = (w[27] & 4095) + 1, height = (w[27] >> 16) + 1;
    unsigned in = w[28] & 65535, out = w[28] >> 16, mode = w[38];
    CHECK(w[18]==1 && out && w[34]);
    unsigned step = w[22]==10 && mode==1 ? (w[41]>>16)&255 : 1;
    CHECK(step);
    for (unsigned y=0; y<height; y+=step) {
        uint8_t *a = in ? resolve(w[30]+in*y, in) : NULL;
        uint8_t *b = w[29] ? resolve(w[31]+(w[22]==13 ? w[29]*y : 0), w[29]) : NULL;
        uint8_t *d = resolve(w[34]+(w[22]==12 ? 0 : out*(y/step)),out);
        if (w[22]==10) {
            if (!mode) memcpy(d,a,width);
            else if (mode==1) {
                unsigned group = w[41]&255, keep = (w[41]>>8)&255;
                CHECK(group && keep);
                for (unsigned x=0;x<width;x+=group) {
                    memcpy(d,a+x,keep);
                    d+=keep;
                }
            } else {
                CHECK(!a && (mode==2 || mode==3));
                for (unsigned x=0;x<width;++x) {
                    unsigned k = x % (mode==2 ? 3 : 8);
                    d[x]=(uint8_t)(w[39+k/4] >> (8*(k%4)));
                }
            }
            continue;
        }
        CHECK(a);
        for (unsigned x=0;x<width;++x) {
            unsigned v = a[x];
            switch (w[22]) {
            case 12: {
                CHECK(b==d && w[29]==1024 && out==1024);
                uint32_t n;
                memcpy(&n,b+4*v,4);
                ++n;
                memcpy(d+4*v,&n,4);
                break;
            }
            case 13: d[x]=binary(w,v,b[x]); break;
            case 15:
                CHECK(mode<=1 && w[29]==(mode ? 512u : 256u));
                if (mode) memcpy(d+2*x,b+2*v,2);
                else d[x]=b[v];
                break;
            case 20: {
                unsigned k = (v>w[43]) + (v>w[44]);
                d[x] = (w[39] & (1u<<k)) ? w[40+k] : v;
                break;
            }
            default: CHECK(0);
            }
        }
    }
}
