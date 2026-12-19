// SPDX-License-Identifier: MIT
#include "extension_reference.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static uint8_t clip(int x, int sign)
{
    int lo = sign ? -128 : 0, hi = sign ? 127 : 255;
    return (uint8_t)(x<lo ? lo : x>hi ? hi : x);
}

uint8_t ref_reduce(const openrve_transform *r, uint16_t raw)
{
    int x = raw>=32768 ? (int)raw-65536 : raw;
    if (r->op==OPENRVE_CAST) {
        openrve_cast_mode mode = r->params.cast.mode;
        if (mode==OPENRVE_U16_U8) x=raw;
        double ratio = (double)r->params.cast.numerator/r->params.cast.denominator;
        uint32_t q = (uint32_t)(ratio*16777216.0+0.5);
        int y = (int)floor((double)x*q/16777216.0+0.5);
        if (mode==OPENRVE_S16_ABS_U8) y=abs(y);
        if (mode==OPENRVE_S16_BIAS_U8) y+=r->params.cast.bias;
        return clip(y,mode==OPENRVE_S16_S8);
    }
    if (r->params.threshold.input==OPENRVE_U16) x=raw;
    unsigned band = (x>r->params.threshold.low)+(x>r->params.threshold.high);
    if (band!=1 || !r->params.threshold.preserve_middle)
        x=r->params.threshold.value[band];
    return (uint8_t)x;
}

int ref_transform(const openrve_transform *r, cv_plane src, cv_plane dst[2])
{
    if (r->op==OPENRVE_NORM_GRAD) {
        openrve_cv op={.op=OPENRVE_SOBEL,.width=r->width,.height=r->height,
            .kernel=r->params.gradient.kernel,
            .params.sobel={OPENRVE_S8,r->params.gradient.shift,r->params.gradient.axes}};
        return cv_reference(&op,&src,dst);
    }
    for (unsigned y=0;y<r->height;++y) for (unsigned x=0;x<r->width;++x) {
        uint16_t sample;
        memcpy(&sample,src.p+src.stride*y+2*x,sizeof sample);
        dst[0].p[y*dst[0].stride+x]=ref_reduce(r,sample);
    }
    return 0;
}

static int border(int x,int width)
{
    return x<0 ? 0 : x>=width ? width-1 : x;
}

/* Evaluate the separable binomial response directly at even centers. */
void ref_downsample(cv_plane src, unsigned w, unsigned h, cv_plane dst)
{
    static const int weight[]={1,4,6,4,1};
    for (int y=0;y<(int)h;y+=2) for (int x=0;x<(int)w;x+=2) {
        unsigned sum=0;
        for (int j=-2;j<=2;++j) for (int i=-2;i<=2;++i)
            sum+=weight[j+2]*weight[i+2]*src.p[border(y+j,h)*src.stride+border(x+i,w)];
        dst.p[y/2*dst.stride+x/2]=(uint8_t)(sum/256);
    }
}

/* Two hypotheses per pixel, a stable mode and a replacement candidate.
 * This scalar baseline does not interpret hardware-private model bytes. */
void ref_background(const openrve_bg *r, ref_codebook *s, uint8_t sample,
                    uint8_t *foreground, uint8_t *background)
{
    if (r->reset) {
        *s=(ref_codebook){0};
        *foreground=*background=0;
        return;
    }
    if (!s->stable && !s->age) *s=(ref_codebook){sample,sample,0,1};
    int outside=abs(sample-s->mean)>(int)(s->stable ? r->diff_max : r->diff_min);
    if (outside) {
        if (!s->age || abs(sample-s->candidate)>(int)r->diff_min) {
            s->candidate=sample;
            s->age=0;
        }
        /* Update alone did not replace a trained background even after
         * 258 consecutive frames of a different constant input. */
        ++s->age;
        if (r->op==OPENRVE_BG_MATCH && s->age>=r->frames) {
            s->mean=s->candidate;
            s->age=0;
            outside=0;
        }
    } else {
        s->age=0;
        int weight=r->op==OPENRVE_BG_UPDATE ? (int)r->alpha : 256/(int)r->frames;
        s->mean+=((int)sample-s->mean)*weight/256;
    }
    if (outside && r->op==OPENRVE_BG_UPDATE)
        s->candidate+=(sample-s->candidate)/(int)r->fast_rate;
    s->stable=!outside;
    *foreground=outside ? 255 : 0;
    *background=(uint8_t)s->mean;
}
