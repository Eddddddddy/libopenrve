// SPDX-License-Identifier: MIT
#include "feature.h"

enum { SRC, AUX, DST, EXTRA, WORK, VIEWS };
typedef struct {
    uint32_t bytes, rows;
    int image, write;
} plane;
typedef struct { plane v[VIEWS]; } layout;

static uint32_t align16(uint32_t n) { return (n+15u)&~15u; }
static uint32_t pair(uint32_t lo, uint32_t hi) { return (lo&65535u)|(hi<<16); }

static plane linear(uint32_t n, int write)
{
    return (plane){align16(n),1,0,write};
}

static int gmm_valid(const openrve_gmm_params *p)
{
    return (p->channels==1 || p->channels==3) && p->components && p->components<=32 &&
        p->reset<=1 && p->background<=1 && p->initial_weight<=1023 &&
        p->increment<=1023 && p->decrement<=1023 && p->weight_threshold<=1023 &&
        p->background_ratio<=1023 && p->min_variance<=p->initial_variance &&
        p->initial_variance<=p->max_variance && p->max_variance<=1023 &&
        p->sensitivity<=255 && p->variance_threshold<=255;
}

static int plan(const openrve_feature *r, layout *l, openrve_feature_sizes *s)
{
    if (!r || !r->width || r->width>4096 || !r->height || r->height>4096)
        return -EINVAL;
    uint32_t w=r->width, h=r->height, pixels=w*h;
    uint32_t src_pitch=r->src.stride;
    plane *v=l->v;
    v[SRC]=(plane){w,h,1,0};
    switch (r->op) {
    case OPENRVE_LBP: {
        int t=r->params.lbp.threshold;
        if (r->params.lbp.mode==OPENRVE_LBP_SIGNED) {
            if (t < -128 || t>127) return -EINVAL;
        } else if (r->params.lbp.mode!=OPENRVE_LBP_ABSOLUTE || t<0 || t>255)
            return -EINVAL;
        v[DST]=(plane){w,h,1,1};
        break;
    }
    case OPENRVE_SAD: {
        unsigned b=r->params.sad.block, mode=r->params.sad.output;
        openrve_depth depth=r->params.sad.depth;
        if ((b!=4 && b!=8 && b!=16) || w%b || h%b || mode>OPENRVE_SAD_MASK ||
            (depth!=OPENRVE_U8 && depth!=OPENRVE_U16) ||
            (mode==OPENRVE_SAD_MASK && depth!=OPENRVE_U8) ||
            r->params.sad.threshold>65535 || r->params.sad.low>255 ||
            r->params.sad.high>255) return -EINVAL;
        v[AUX]=v[SRC];
        if (mode!=OPENRVE_SAD_MASK)
            v[DST]=(plane){(w/b)*(depth==OPENRVE_U16 ? 2u : 1u),h/b,1,1};
        if (mode!=OPENRVE_SAD_VALUES) v[EXTRA]=(plane){w/b,h/b,1,1};
        break;
    }
    case OPENRVE_NCC:
        v[AUX]=v[SRC];
        v[DST]=linear(32,1);
        break;
    case OPENRVE_CCL:
        if ((r->params.ccl.connectivity!=4 && r->params.ccl.connectivity!=8) ||
            r->params.ccl.min_area>65535 || r->params.ccl.step>65535) return -EINVAL;
        v[SRC].write=1;
        v[DST]=linear(ORVE_REGION_BYTES,1);
        v[WORK]=linear(pixels,1);
        break;
    case OPENRVE_ST_CANDIDATES:
    case OPENRVE_ST_CORNER:
    case OPENRVE_ST_SORTED:
        if (w>2048 || h>2048) return -ERANGE; /* 11-bit coordinates */
        if (r->op!=OPENRVE_ST_CORNER && r->params.st.quality>255) return -EINVAL;
        /* Reserve a word per pixel plus a private count trailer. The register
         * size fields are truncated tags, not bounds for candidate DMA. */
        if (r->op==OPENRVE_ST_CANDIDATES) {
            v[DST]=linear(4*pixels+16,1);
            break;
        }
        if (!r->params.st.limit || r->params.st.limit>OPENRVE_MAX_CORNERS ||
            r->params.st.distance>65535) return -EINVAL;
        if (r->op==OPENRVE_ST_CORNER) v[AUX]=linear(4*pixels+16,0);
        v[DST]=linear(ORVE_CORNER_BYTES,1);
        if (src_pitch>65535) return -ERANGE;
        /* Sorted mode writes a 16-bit map even for sparse inputs.
         * Allow a full packed word per candidate before the sort buffers. */
        uint32_t span=(src_pitch ? src_pitch : align16(w))*h;
        v[WORK]=linear((span>4*pixels ? span : 4*pixels)+6400,1);
        break;
    case OPENRVE_GMM: {
        const openrve_gmm_params *p=&r->params.gmm;
        if (!gmm_valid(p)) return -EINVAL;
        v[SRC].bytes=p->channels*w;
        v[DST]=(plane){w,h,1,1};
        v[EXTRA]=(plane){p->channels*w,h,1,1};
        /* Hardware walks tags consecutively, even across unaligned rows. */
        v[AUX]=w%16 ? linear(pixels,1) : (plane){w,h,1,1};
        if (r->aux.stride && r->aux.stride!=w) return -EINVAL;
        /* A growing model stream can overtake unread data in-place. */
        uint32_t bank=align16(pixels*p->components*(p->channels==1 ? 4u : 7u));
        if (bank>(UINT32_MAX-16)/2) return -EOVERFLOW;
        v[WORK]=linear(2*bank+16,1);
        break;
    }
    default: return -EINVAL;
    }
    const uint32_t pitches[]={src_pitch,r->aux.stride,r->dst.stride,r->extra.stride,r->scratch.stride};
    size_t bytes[VIEWS]={0};
    for (unsigned i=0;i<VIEWS;++i) {
        if (!v[i].bytes) continue;
        if (!v[i].image) {
            if (pitches[i]) return -EINVAL;
            bytes[i]=v[i].bytes;
        } else {
            uint32_t p=pitches[i] ? pitches[i] : align16(v[i].bytes);
            if (p<v[i].bytes || p>65535 || p%16) return -EINVAL;
            bytes[i]=(size_t)p*v[i].rows;
        }
    }
    *s=(openrve_feature_sizes){bytes[SRC],bytes[AUX],bytes[DST],bytes[EXTRA],bytes[WORK]};
    return 0;
}

int openrve_feature_query(const openrve_feature *r, openrve_feature_sizes *s)
{
    if (!s) return -EINVAL;
    *s=(openrve_feature_sizes){0};
    layout l={0};
    return plan(r,&l,s);
}

static int resolve(const openrve_feature *r, const layout *l, orve_pixel_job *job,
                   orve_region regions[VIEWS])
{
    const openrve_view views[]={r->src,r->aux,r->dst,r->extra,r->scratch};
    for (unsigned i=0;i<VIEWS;++i) {
        plane v=l->v[i];
        if (!v.bytes) continue;
        int rc=orve_resolve(job,views[i],v.image ? v.bytes : 16,
                            v.image ? v.rows : v.bytes/16,0,&regions[i]);
        if (rc) return rc;
        for (unsigned j=0;j<i;++j)
            if ((v.write || l->v[j].write) && orve_overlap(regions[i],regions[j]))
                return -EINVAL;
    }
    return 0;
}

static void gmm_words(uint32_t *w, const openrve_gmm_params *p)
{
    w[38]=0x600u | (p->channels==3 ? 2u : 0u) | p->reset<<2 |
          p->background<<3 | (p->components-1)<<4;
    w[39]=pair(p->increment,p->decrement);
    w[40]=pair(p->weight_threshold,p->variance_threshold);
    w[41]=pair(p->sensitivity,p->background_ratio);
    w[42]=pair(p->min_variance,p->max_variance);
    w[43]=pair(p->initial_weight,p->initial_variance);
}

int orve_feature_pack(const openrve_feature *r, orve_feature_job *out)
{
    if (!out) return -EINVAL;
    *out=(orve_feature_job){0};
    layout l={0};
    int rc=plan(r,&l,&out->sizes);
    if (rc) return rc;
    orve_region v[VIEWS]={0};
    rc=resolve(r,&l,&out->job,v);
    if (rc) return rc;
    uint32_t *w=out->job.packet.word;
    uint32_t src=v[SRC].bus, dst=v[DST].bus, other=v[AUX].bus, work=v[WORK].bus;
    uint32_t pitch=v[SRC].pitch;
    w[18]=1;
    w[27]=pair(r->width-1,r->height-1);
    w[28]=pitch;
    w[30]=src;
    w[34]=dst;
    switch (r->op) {
    case OPENRVE_LBP:
        w[22]=7;
        w[28]|=v[DST].pitch<<16;
        w[38]=(unsigned)r->params.lbp.mode | (uint32_t)(uint8_t)r->params.lbp.threshold<<8;
        break;
    case OPENRVE_SAD:
        w[22]=19;
        w[28]|=v[DST].pitch<<16;
        w[29]=pair(v[AUX].pitch,v[EXTRA].pitch);
        w[31]=other;
        w[35]=v[EXTRA].bus;
        w[38]=(unsigned)r->params.sad.output | (r->params.sad.depth==OPENRVE_U16 ? 4u : 0u) |
              (r->params.sad.block==4 ? 0u : r->params.sad.block==8 ? 16u : 32u);
        w[39]=r->params.sad.threshold;
        w[40]=pair(r->params.sad.low,r->params.sad.high);
        break;
    case OPENRVE_NCC:
        w[22]=17;
        w[28]|=32u<<16;
        w[29]=v[AUX].pitch;
        w[31]=other;
        break;
    case OPENRVE_CCL:
        w[22]=3;
        w[28]|=l.v[WORK].bytes<<16;
        w[29]=pair(l.v[WORK].bytes,pitch);
        w[31]=w[34]=work;
        w[35]=src;
        w[36]=dst;
        w[38]=r->params.ccl.connectivity==8;
        w[39]=pair(r->params.ccl.min_area,r->params.ccl.step);
        break;
    case OPENRVE_ST_CANDIDATES:
        w[22]=4;
        w[28]|=l.v[DST].bytes<<16;
        w[39]=r->params.st.quality;
        break;
    case OPENRVE_ST_CORNER:
    case OPENRVE_ST_SORTED: {
        int sorted=r->op==OPENRVE_ST_SORTED;
        uint32_t span=pitch*r->height;
        w[22]=4;
        if (!sorted) {
            w[27]=(l.v[AUX].bytes-1)&4095;
            w[30]=other;
            w[31]=src;
        }
        w[28]=pair(sorted ? pitch : l.v[AUX].bytes,span);
        w[29]=pair(sorted ? 0 : pitch,3200);
        w[34]=work;
        w[35]=work+l.v[WORK].bytes-6400;
        w[36]=dst;
        w[38]=sorted ? 2 : 1;
        if (sorted) w[39]=r->params.st.quality;
        w[40]=pair(r->params.st.limit,r->params.st.distance);
        w[44]=w[35]+3200;
        break;
    }
    case OPENRVE_GMM:
        w[22]=0;
        w[28]|=v[DST].pitch<<16;
        w[29]=v[EXTRA].pitch<<16;
        w[32]=work;
        w[46]=work+(l.v[WORK].bytes-16)/2;
        out->next_bank=1;
        w[33]=w[36]=other;
        w[35]=v[EXTRA].bus;
        gmm_words(w,&r->params.gmm);
        break;
    default: return -EINVAL;
    }
    return 0;
}

int orve_feature_counter(const openrve_feature *r, orve_feature_job *job, uint32_t count)
{
    uint32_t pixels=r->width*r->height;
    uint32_t *w=job->job.packet.word;
    if (r->op==OPENRVE_ST_CORNER) {
        if (count>pixels) return -ERANGE;
        w[42]=count;
    } else if (r->op==OPENRVE_GMM) {
        if (count>pixels*r->params.gmm.components) return -ERANGE;
        w[44]=count ? count-1 : 0;
    } else return -EINVAL;
    return 0;
}
