// SPDX-License-Identifier: MIT
#include "cv_reference.h"
#include <errno.h>
#include <stdlib.h>
#include <string.h>

/* Scalar comparison models. See docs/phase2-hardware.md for residuals. */
static int clamp(int v, int low, int high)
{
    return v < low ? low : v > high ? high : v;
}

static uint8_t *row(cv_plane a, unsigned y) { return a.p + y*a.stride; }

static int sample(const openrve_cv *r, cv_plane a, int x, int y)
{
    x = clamp(x, 0, (int)r->width-1);
    y = clamp(y, 0, (int)r->height-1);
    return row(a,(unsigned)y)[x];
}

static int dot(const openrve_cv *r, cv_plane a, int x, int y, int transpose)
{
    int s = (int)r->kernel.size, sum = 0;
    for (int j = 0; j < s; ++j)
        for (int i = 0; i < s; ++i)
            sum += sample(r,a,x+i-s/2,y+j-s/2) * r->kernel.coeff[transpose ? i*s+j : j*s+i];
    return sum;
}

static void store(uint8_t *dst, unsigned x, int value, openrve_depth depth, unsigned shift)
{
    static const int low[] = {0,-128,0,-32768}, high[] = {255,127,65535,32767};
    /* Floor division by 2^shift, including negative odd accumulators. */
    unsigned u = value<0 ? (unsigned)(-1-value) : (unsigned)value;
    int q = shift>=31 ? 0 : (int)(u>>shift);
    int n = clamp(value<0 ? -1-q : q, low[depth], high[depth]);
    if (depth < OPENRVE_U16) dst[x] = (uint8_t)n;
    else {
        uint16_t v = (uint16_t)n;
        memcpy(dst+2*x,&v,2);
    }
}

static uint8_t order(const openrve_cv *r, cv_plane a, int x, int y)
{
    int values[25], n = 0;
    int rank = r->op == OPENRVE_ORD_STAT_FILTER;
    for (int j = -2; j <= 2; ++j) for (int i = -2; i <= 2; ++i) {
        if (rank ? (abs(i)>1 || abs(j)>1) :
            !(r->params.footprint & (1u << ((j+2)*5+i+2)))) continue;
        if (!rank && ((unsigned)(x+i)>=r->width || (unsigned)(y+j)>=r->height)) continue;
        int v = sample(r,a,x+i,y+j), k = n++;
        if (!rank) {
            if (r->op == OPENRVE_ERODE && !(v & 1)) return 0;
            if (r->op == OPENRVE_DILATE && (v & 1)) return 255;
            continue;
        }
        while (k && values[k-1] > v) {
            values[k] = values[k-1];
            --k;
        }
        values[k] = v;
    }
    if (!rank) return r->op == OPENRVE_ERODE ? 255 : 0;
    if (r->params.rank == OPENRVE_MEDIAN) return (uint8_t)values[n/2];
    int max = r->params.rank == OPENRVE_MAX;
    return (uint8_t)values[max ? n-1 : 0];
}

static int integral(const openrve_cv *r, cv_plane a, cv_plane d)
{
    unsigned w = r->width;
    if (r->params.integral == OPENRVE_SUM) {
        for (unsigned y = 0; y < r->height; ++y) {
            uint32_t sum = 0;
            for (unsigned x = 0; x < w; ++x) {
                uint32_t above = 0;
                if (y) memcpy(&above,row(d,y-1)+4*x,4);
                sum += row(a,y)[x];
                uint32_t v = above + sum;
                memcpy(row(d,y)+4*x,&v,4);
            }
        }
        return 0;
    }
    uint64_t *col = calloc(2*w,sizeof(*col));
    if (!col) return -ENOMEM;
    for (unsigned y = 0; y < r->height; ++y) {
        uint64_t sum = 0, squares = 0;
        for (unsigned x = 0; x < w; ++x) {
            unsigned value = row(a,y)[x];
            sum += value;
            squares += value*value;
            col[x] += sum;
            col[w+x] += squares;
            /* Low 28 bits carry the sum, high 36 the sum of squares. */
            uint64_t v = col[w+x];
            if (r->params.integral == OPENRVE_COMBINED)
                v = (v << 28) | (col[x] & 0xfffffff);
            memcpy(row(d,y)+8*x,&v,8);
        }
    }
    free(col);
    return 0;
}

/* 0 = background, 1 = weak, 2 = strong. Flood in eight directions. */
int cv_hysteresis(uint8_t *labels, unsigned w, unsigned h)
{
    unsigned *queue = malloc(w*h*sizeof(*queue));
    if (!queue) return -ENOMEM;
    unsigned end = 0;
    for (unsigned i = 0; i < w*h; ++i)
        if (labels[i] == 2) queue[end++] = i;
    for (unsigned head = 0; head < end; ++head) {
        unsigned k = queue[head];
        int x = (int)(k%w), y = (int)(k/w);
        for (int v = y-1; v <= y+1; ++v) for (int u = x-1; u <= x+1; ++u) {
            if ((unsigned)v >= h || (unsigned)u >= w) continue;
            unsigned i = (unsigned)v*w+(unsigned)u;
            if (labels[i] == 1) {
                labels[i] = 2;
                queue[end++] = i;
            }
        }
    }
    for (unsigned i = 0; i < w*h; ++i) labels[i] = labels[i] == 2 ? 255 : 0;
    free(queue);
    return 0;
}

static int edge(const openrve_cv *r, cv_plane a, cv_plane *d)
{
    unsigned w = r->width, h = r->height;
    unsigned *m = NULL;
    uint8_t *labels = NULL;
    if (r->op == OPENRVE_CANNY) {
        m = malloc(w*h*sizeof(*m));
        labels = malloc(w*h);
        if (!m || !labels) { free(m); free(labels); return -ENOMEM; }
    }
    for (unsigned y = 0; y < h; ++y) for (unsigned x = 0; x < w; ++x) {
        int gx = clamp(dot(r,a,x,y,0),-32768,32767);
        int gy = clamp(dot(r,a,x,y,1),-32768,32767);
        /* The two measured slopes share a truncated Q13 constant. */
        int xq = abs(gx), yq = abs(gy)*8192;
        int direction = yq <= 3393*xq ? 0 : yq >= 19777*xq ? 2 : 1;
        if (gx<0) direction=4-direction;
        if (gy<0) direction=(8-direction)%8;
        int mag = abs(gx)+abs(gy);
        if (r->op == OPENRVE_MAG_AND_ANG) {
            store(row(d[0],y),x,mag,OPENRVE_U16,0);
            row(d[1],y)[x] = (uint8_t)direction;
        } else {
            m[y*w+x] = mag;
            labels[y*w+x] = (uint8_t)(direction%4);
        }
    }
    if (r->op == OPENRVE_CANNY) {
        const int dx[]={1,1,0,1}, dy[]={0,1,1,-1};
        for (int y = 0; y < (int)h; ++y) for (int x = 0; x < (int)w; ++x) {
            int k = y*(int)w+x;
            int u=dx[labels[k]], v=dy[labels[k]], delta=v*(int)w+u;
            unsigned prev=(unsigned)(x-u)<w && (unsigned)(y-v)<h ? m[k-delta] : 0;
            unsigned next=(unsigned)(x+u)<w && (unsigned)(y+v)<h ? m[k+delta] : 0;
            labels[k] = 0;
            if (m[k]>prev && (u && v ? m[k]>next : m[k]>=next) && m[k]>r->params.canny.low)
                labels[k] = m[k] > r->params.canny.high ? 2 : 1;
        }
        int rc=cv_hysteresis(labels,w,h);
        if (rc) { free(m); free(labels); return rc; }
        for (unsigned y = 0; y < h; ++y) memcpy(row(d[0],y),labels+y*w,w);
    }
    free(m);
    free(labels);
    return 0;
}

/* Signed Q8 products, round to nearest with ties toward +infinity. */
static int q8(int v)
{
    return v>=-128 ? (v+128)/256 : -((127-v)/256);
}

static void hsv(int c[3])
{
    int b=c[0], g=c[1], r=c[2];
    int v=r>g?r:g, lo=r<g?r:g;
    if (b>v) v=b;
    if (b<lo) lo=b;
    int d=v-lo;
    int n=v==r ? g-b : v==g ? b-r+2*d : r-g+4*d;
    c[0]=d ? (uint8_t)q8(n*((65536+3*d)/(6*d))) : 0;
    c[1]=v ? q8(d*((65280+v/2)/v)) : 0;
    c[2]=v;
}

static void convert(const openrve_cv *r, const cv_plane *a, cv_plane *d)
{
    /* Fitted independently with constant-luma chroma sweeps and B/G/R ramps. */
    static const int inverse[][4]={{351,179,86,444},{394,117,47,464},
                                  {409,208,100,516},{459,136,55,541}};
    static const int direct[][3][3]={
        {{25,129,66},{-18,-94,112},{112,-75,-38}},
        {{16,157,47},{-10,-102,112},{112,-87,-26}},
        {{29,150,77},{-21,-107,128},{128,-85,-43}},
        {{18,183,54},{-12,-116,128},{128,-99,-29}}
    };
    openrve_conversion c=r->params.csc;
    unsigned from=c.from, to=c.to;
    int full=c.matrix>=OPENRVE_BT601_FULL;
    const int *t=inverse[c.matrix];
    for (unsigned y=0;y<r->height;++y) for (unsigned x=0;x<r->width;++x) {
        int rgb[3];
        if (from<2) {
            const uint8_t *vu=row(a[1],from?y:y/2)+(x&~1u);
            int v=vu[0]-128, u=vu[1]-128, l=row(a[0],y)[x];
            l=full ? 298*(l-16) : 256*l;
            rgb[0]=q8(l+t[3]*u);
            rgb[1]=q8(l-t[1]*v-t[2]*u);
            rgb[2]=q8(l+t[0]*v);
            for (int i=0;i<3;++i) rgb[i]=clamp(rgb[i],full?0:16,full?255:235);
        } else {
            for (unsigned i=0;i<3;++i)
                rgb[i]=from==OPENRVE_BGR24 ? row(a[0],y)[3*x+i] : row(a[i],y)[x];
        }
        if (to<2) {
            unsigned n=(!(x%2) && (to || !(y%2))) ? 3 : 1;
            for (unsigned i=0;i<n;++i) {
                const int *p=direct[c.matrix][i];
                int z=q8(p[0]*rgb[0]+p[1]*rgb[1]+p[2]*rgb[2])+(i?128:full?0:16);
                uint8_t val=(uint8_t)clamp(z,full?0:16,full?255:i?240:235);
                if (!i) row(d[0],y)[x]=val;
                else row(d[1],to?y:y/2)[x+i-1]=val;
            }
        } else {
            if (to>=OPENRVE_HSV24) hsv(rgb);
            for (unsigned i=0;i<3;++i) {
                if (to%2) row(d[i],y)[x]=(uint8_t)rgb[i];
                else row(d[0],y)[3*x+i]=(uint8_t)rgb[i];
            }
        }
    }
}

int cv_reference(const openrve_cv *r, const cv_plane *src, cv_plane *dst)
{
    if (r->op==OPENRVE_CSC) { convert(r,src,dst); return 0; }
    if (r->op==OPENRVE_INTEG) return integral(r,*src,*dst);
    if (r->op==OPENRVE_MAG_AND_ANG || r->op==OPENRVE_CANNY)
        return edge(r,*src,dst);
    for (unsigned y=0; y<r->height; ++y) for (unsigned x=0; x<r->width; ++x) {
        if (r->op==OPENRVE_FILTER)
            store(row(dst[0],y),x,dot(r,*src,x,y,0),r->params.filter.depth,r->params.filter.shift);
        else if (r->op==OPENRVE_SOBEL) {
            for (unsigned i=0;i<2;++i)
                if (!r->params.sobel.axes || (unsigned)r->params.sobel.axes==i+1)
                    store(row(dst[i],y),x,dot(r,*src,x,y,i),r->params.sobel.depth,r->params.sobel.shift);
        } else row(dst[0],y)[x] = order(r,*src,x,y);
    }
    return 0;
}
