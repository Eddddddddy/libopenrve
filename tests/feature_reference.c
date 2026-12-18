// SPDX-License-Identifier: MIT
/* Scalar references only. Border, rounding and learning policies are explicit
 * hypotheses for differential tests, independent of the command encoder. */
#include "feature_reference.h"
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

void ref_lbp(ref_plane a, int absolute, int threshold, uint8_t *out, unsigned pitch)
{
    const int dx[]={-1,-1,0,1,1,1,0,-1}, dy[]={0,1,1,1,0,-1,-1,-1};
    for (unsigned y=0;y<a.height;++y) {
        for (unsigned x=0;x<a.width;++x) {
            uint8_t code=0;
            for (int i=0;i<8;++i) {
                unsigned u=x+dx[i],v=y+dy[i];
                if (u>=a.width) u=x;
                if (v>=a.height) v=y;
                int d=a.data[v*a.stride+u]-a.data[y*a.stride+x];
                if ((absolute ? abs(d) : d)>=threshold) code|=1u<<i;
            }
            out[y*pitch+x]=code;
        }
    }
}

void ref_sad(ref_plane a, ref_plane b, const openrve_feature *r, void *values,
             unsigned pitch, uint8_t *mask, unsigned mask_pitch)
{
    unsigned k=r->params.sad.block;
    for (unsigned y=0;y<a.height/k;++y)
        for (unsigned x=0;x<a.width/k;++x) {
            uint16_t sum=0;
            for (unsigned i=y*k;i<(y+1)*k;++i)
                for (unsigned j=x*k;j<(x+1)*k;++j)
                    sum+=abs(a.data[i*a.stride+j]-b.data[i*b.stride+j]);
            if (r->params.sad.depth==OPENRVE_U8) sum>>=8;
            uint8_t *v=values;
            if (v && r->params.sad.depth==OPENRVE_U16) memcpy(v+y*pitch+2*x,&sum,2);
            else if (v) v[y*pitch+x]=(uint8_t)sum;
            if (mask) mask[y*mask_pitch+x]=(uint8_t)(sum>r->params.sad.threshold ?
                                                    r->params.sad.high : r->params.sad.low);
        }
}

openrve_ncc_stats ref_ncc(ref_plane a, ref_plane b)
{
    openrve_ncc_stats s={0};
    for (unsigned y=0;y<a.height;++y)
        for (unsigned x=0;x<a.width;++x) {
            unsigned u=a.data[y*a.stride+x], v=b.data[y*b.stride+x];
            s.dot+=u*v;
            s.energy_a+=u*u;
            s.energy_b+=v*v;
        }
    return s;
}

double ref_correlation(openrve_ncc_stats s)
{
    return s.energy_a && s.energy_b ? s.dot/sqrt((double)s.energy_a*s.energy_b) : NAN;
}

/* Breadth-first search, dense labels. Increase area only if the table fills. */
int ref_regions(ref_plane a, unsigned connectivity, unsigned *min_area, unsigned step,
                uint8_t *labels, openrve_region *regions, unsigned capacity)
{
    unsigned w=a.width, h=a.height;
    unsigned *queue=malloc(sizeof(*queue)*w*h);
    if (!queue) return -ENOMEM;
    int result;
    for (;;) {
        memset(labels,0,w*h);
        unsigned count=0;
        for (unsigned start=0;start<w*h;++start) {
            unsigned x=start%w,y=start/w;
            if (labels[start] || !a.data[y*a.stride+x]) continue;
            openrve_region r={0,x,x,y,y,0};
            queue[0]=start;
            labels[start]=255;
            unsigned tail=1;
            while (r.area<tail) {
                unsigned pos=queue[r.area++];
                x=pos%w; y=pos/w;
                if (x<r.left) r.left=x;
                if (x>r.right) r.right=x;
                if (y<r.top) r.top=y;
                if (y>r.bottom) r.bottom=y;
                for (int j=-1;j<=1;++j) for (int i=-1;i<=1;++i) {
                    if (connectivity==4 && i && j) continue;
                    unsigned nx=x+i, ny=y+j;
                    if (nx>=w || ny>=h) continue;
                    unsigned idx=ny*w+nx;
                    if (!labels[idx] && a.data[ny*a.stride+nx]) {
                        labels[idx]=255;
                        queue[tail++]=idx;
                    }
                }
            }
            if (r.area<=*min_area) continue;
            if (count==capacity || count==OPENRVE_MAX_REGIONS) { ++count; break; }
            r.label=(uint8_t)(count+1);
            regions[count++]=r;
            for (unsigned i=0;i<tail;++i) labels[queue[i]]=r.label;
        }
        if (count<=capacity && count<=OPENRVE_MAX_REGIONS) {
            for (unsigned i=0;i<w*h;++i) if (labels[i]==255) labels[i]=0;
            result=(int)count;
            break;
        }
        if (!step) { result=-ENOSPC; break; }
        *min_area+=step;
    }
    free(queue);
    return result;
}

/* Shi-Tomasi: sum outer products of 3x3 Sobel gradients in a 3x3 window. */
static unsigned mirror(int x, int length)
{
    if (x<0) return (unsigned)-x;
    return (unsigned)(x>=length ? 2*length-x-2 : x);
}

typedef struct { int x,y; } gradient;

static double score(const gradient *g, unsigned w, unsigned h, int x, int y)
{
    double xx=0,xy=0,yy=0;
    for (int j=-1;j<=1;++j) for (int i=-1;i<=1;++i) {
        gradient q=g[mirror(y+j,h)*w+mirror(x+i,w)];
        xx+=q.x*q.x;
        xy+=q.x*q.y;
        yy+=q.y*q.y;
    }
    return (xx+yy-hypot(xx-yy,2*xy))*0.5;
}

size_t ref_candidates(ref_plane a, unsigned quality, openrve_corner *points)
{
    unsigned w=a.width, h=a.height;
    if (w<3 || h<3) return 0;
    double *strength=malloc(w*h*sizeof(*strength)), peak=0;
    gradient *g=malloc(w*h*sizeof(*g));
    if (!strength || !g) { free(g); free(strength); return SIZE_MAX; }
    for (int y=0;y<(int)h;++y) for (int x=0;x<(int)w;++x) {
        const uint8_t *top=a.data+mirror(y-1,h)*a.stride;
        const uint8_t *mid=a.data+y*a.stride;
        const uint8_t *bot=a.data+mirror(y+1,h)*a.stride;
        unsigned l=mirror(x-1,w),r=mirror(x+1,w);
        g[y*w+x]=(gradient){top[r]+2*mid[r]+bot[r]-top[l]-2*mid[l]-bot[l],
                            bot[l]+2*bot[x]+bot[r]-top[l]-2*top[x]-top[r]};
    }
    for (unsigned y=0;y<h;++y) for (unsigned x=0;x<w;++x) {
        double v=score(g,w,h,x,y);
        strength[y*w+x]=v;
        if (v>peak) peak=v;
    }
    free(g);
    /* Floating point reference. The device quantizes the tensor internally. */
    if (peak>0) for (unsigned i=0;i<w*h;++i)
        strength[i]=fmin(255,floor(strength[i]*256/peak));
    size_t n=0;
    for (unsigned y=1;y+1<h;++y) for (unsigned x=1;x+1<w;++x) {
        unsigned index=y*w+x;
        double v=strength[index];
        if (v<=quality) continue;
        int keep=1;
        for (int j=-1;j<=1;++j) for (int i=-1;i<=1;++i)
            if (strength[index+j*w+i]>v) keep=0;
        if (keep) points[n++]=(openrve_corner){x,y,(uint8_t)v};
    }
    free(strength);
    return n;
}

static int strongest_first(const void *a, const void *b)
{
    const openrve_corner *u=a,*v=b;
    if (u->score!=v->score) return v->score-u->score;
    return u->y!=v->y ? v->y-u->y : v->x-u->x;
}

size_t ref_select(openrve_corner *points, size_t n, unsigned limit, unsigned distance)
{
    qsort(points,n,sizeof(*points),strongest_first);
    size_t k=0;
    for (size_t i=0;i<n && k<limit;++i) {
        size_t j=0;
        for (;j<k;++j) {
            int x=points[i].x-points[j].x, y=points[i].y-points[j].y;
            if ((unsigned)(x*x+y*y)<distance*distance) break;
        }
        if (j==k) points[k++]=points[i];
    }
    return k;
}

/* One pixel, shared scalar variance per component. Preserve slot identity
 * across frames and rank background components by weight. */
unsigned ref_gmm(const openrve_gmm_params *p, ref_gaussian *m, const uint8_t *sample,
                 uint8_t *fg, uint8_t *bg)
{
    unsigned k=p->components, ch=p->channels, hit=k, weakest=0, order[32];
    double best=INFINITY;
    if (p->reset) memset(m,0,k*sizeof(*m));
    for (unsigned i=0;i<k;++i) {
        if (m[i].weight<m[weakest].weight) weakest=i;
        if (!m[i].weight) continue;
        double d=0;
        for (unsigned j=0;j<ch;++j) {
            double t=sample[j]-m[i].mean[j];
            d+=t*t;
        }
        d/=ch;
        if (d<=p->sensitivity*m[i].variance && d<best) { hit=i; best=d; }
    }
    int matched=hit<k;
    if (!matched) hit=weakest;
    double total=0;
    for (unsigned i=0;i<k;++i) {
        ref_gaussian *g=&m[i];
        if (i!=hit) g->weight=fmax(0,g->weight-p->decrement);
        else if (!matched) {
            for (unsigned j=0;j<ch;++j) g->mean[j]=sample[j];
            g->variance=p->initial_variance;
            g->weight=p->initial_weight;
        } else {
            double rate=p->increment/fmax(1,g->weight+p->increment);
            for (unsigned j=0;j<ch;++j) g->mean[j]+=rate*(sample[j]-g->mean[j]);
            g->variance=fmin(p->max_variance,fmax(p->min_variance,
                        g->variance+rate*(best-g->variance)));
            g->weight=fmin(1023,g->weight+p->increment);
        }
        total+=g->weight;
        unsigned pos=i;
        while (pos && m[order[pos-1]].weight<g->weight) {
            order[pos]=order[pos-1];
            --pos;
        }
        order[pos]=i;
    }
    double acc=0;
    *fg=255;
    for (unsigned i=0;i<k;++i) {
        const ref_gaussian *g=&m[order[i]];
        if (matched && order[i]==hit && g->weight>=p->weight_threshold &&
            best<=p->variance_threshold*g->variance) *fg=0;
        acc+=g->weight;
        if (acc*1024>=p->background_ratio*total) break;
    }
    if (p->background)
        for (unsigned j=0;j<ch;++j) bg[j]=(uint8_t)lround(m[order[0]].mean[j]);
    return hit;
}
