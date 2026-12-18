// SPDX-License-Identifier: MIT
#include "ops/pixels.h"
#include "check.h"
#include "pixel_model.h"
#include <string.h>

/* Compare a request-based scalar reference to an independently decoded
 * descriptor, including every untouched byte of padding and surrounding data. */
enum { BASE=0x10000000, A=64, B=0x20000, D=0x40000, SIZE=0x80000 };
static uint8_t mem[SIZE], ref[SIZE];
static openrve_buf arena={.bus=BASE,.size=SIZE};
static unsigned cases, outputs;

static uint8_t *address(uint32_t p, size_t n)
{
    CHECK(p>=BASE && p-BASE<SIZE && n<=SIZE-(p-BASE));
    return mem+(p-BASE);
}

static void reference(const openrve_pixels *r)
{
    const openrve_dma_options *dma=&r->params.dma;
    const openrve_threshold *t=&r->params.thresh;
    unsigned width=r->width,height=r->height;
    if (r->op==OPENRVE_DMA && dma->mode==OPENRVE_EXTRACT) {
        width=width/dma->segment*dma->take;
        height/=dma->row_step;
    }
    uint32_t bins[256]={0};
    outputs+=width*height;
    for (unsigned y=0;y<height;++y) for (unsigned x=0;x<width;++x) {
        unsigned a=ref[A+y*r->src.stride+x], b=ref[B+y*r->aux.stride+x];
        uint8_t *dst=ref+D+y*r->dst.stride;
        switch (r->op) {
        case OPENRVE_DMA:
            if (dma->mode==OPENRVE_COPY) dst[x]=a;
            else if (dma->mode==OPENRVE_EXTRACT) {
                unsigned sx=x/dma->take*dma->segment+x%dma->take;
                dst[x]=ref[A+y*dma->row_step*r->src.stride+sx];
            } else {
                uint64_t value=dma->pattern;
                for (unsigned j=0;j<x%(dma->mode==OPENRVE_FILL3 ? 3u : 8u);++j)
                    value/=256;
                dst[x]=(uint8_t)(value%256);
            }
            break;
        case OPENRVE_HIST: ++bins[a]; break;
        case OPENRVE_MAP:
            if (r->params.map==OPENRVE_MAP_U8) dst[x]=ref[B+a];
            else {
                dst[2*x]=ref[B+2*a];
                dst[2*x+1]=ref[B+2*a+1];
            }
            break;
        case OPENRVE_THRESH:
            if (a<=t->low) dst[x]=t->replace&1 ? t->value[0] : a;
            else if (a<=t->high) dst[x]=t->replace&2 ? t->value[1] : a;
            else dst[x]=t->replace&4 ? t->value[2] : a;
            break;
        case OPENRVE_ADD: {
            double sum=(a*r->params.add.a+b*r->params.add.b)/65536.0;
            dst[x]=(uint8_t)((unsigned)sum % 256);
            break;
        }
        case OPENRVE_SUB: {
            int diff=(int)a-(int)b;
            if (r->params.sub==OPENRVE_ABSDIFF) dst[x]=(uint8_t)abs(diff);
            else dst[x]=(uint8_t)(diff>=0 ? diff/2 : -((-diff+1)/2));
            break;
        }
        case OPENRVE_AND: dst[x]=a&b; break;
        case OPENRVE_OR: dst[x]=a|b; break;
        case OPENRVE_XOR: dst[x]=a^b; break;
        }
    }
    if (r->op==OPENRVE_HIST) memcpy(ref+D,bins,sizeof bins);
}

static openrve_pixels request(openrve_pixel_op op)
{
    openrve_pixels r={.op=op,.width=256,.height=256,
        .src={&arena,A,272},.aux={&arena,B,288},.dst={&arena,D,304}};
    if (op==OPENRVE_MAP) { r.aux.stride=0; r.dst.stride=544; }
    if (op==OPENRVE_HIST) r.dst.stride=0;
    return r;
}

static void compare(openrve_pixels r)
{
    memset(mem,0xa7,sizeof mem);
    for (unsigned y=0;y<r.height;++y) for (unsigned x=0;x<r.width;++x) {
        mem[A+y*r.src.stride+x]=(uint8_t)(r.op==OPENRVE_HIST ? x*y : x);
        mem[B+y*r.aux.stride+x]=(uint8_t)y;
    }
    if (r.op==OPENRVE_MAP)
        for (unsigned i=0;i<512;++i) mem[B+i]=(uint8_t)(i*73+i/13);
    if (r.op==OPENRVE_HIST) memset(mem+D,0,1024);
    memcpy(ref,mem,SIZE);
    reference(&r);
    orve_pixel_job job;
    memset(&job,0x91,sizeof job);
    CHECK(!orve_pixels_pack(&r,&job));
    const uint32_t *w=job.packet.word;
    for (unsigned j=0;j<58;++j)
        if (j!=18 && j!=22 && (j<27 || j>31) && j!=34 && (j<38 || j>44)) CHECK(!w[j]);
    if (r.op==OPENRVE_MAP) CHECK(w[38]==(unsigned)(r.params.map!=OPENRVE_MAP_U8));
    if (r.op==OPENRVE_HIST || r.op==OPENRVE_MAP)
        for (unsigned j=39;j<45;++j) CHECK(!w[j]);
    test_pixel_model(w,address);
    CHECK(memcmp(mem,ref,SIZE)==0);
    ++cases;
}

static void boundaries(void)
{
    CHECK(address(BASE,1)==mem);
    CHECK(address(BASE+SIZE-1,1)==mem+SIZE-1);
    orve_pixel_job job;
    openrve_pixels r=request(OPENRVE_AND);
#define BAD(field,v) do { openrve_pixels invalid=r; invalid.field=(v); \
    CHECK(orve_pixels_pack(&invalid,&job)<0); } while (0)
    CHECK(!orve_pixels_pack(&r,&job));
    BAD(op,99); BAD(width,0); BAD(height,4097); BAD(src.offset,1); BAD(aux.buf,NULL);
    BAD(dst.offset,SIZE_MAX-15); BAD(src.stride,65536); BAD(aux.stride,255);
    BAD(dst.offset,A+16); BAD(dst.offset,B); BAD(src.buf,NULL); BAD(dst.buf,NULL);
    r.aux=r.src;
    r.dst.offset=A+272*256;
    CHECK(!orve_pixels_pack(&r,&job));
    BAD(dst.offset,r.dst.offset-16);
    r=request(OPENRVE_THRESH);
    r.params.thresh=(openrve_threshold){127,127,7,{0,1,255}};
    CHECK(!orve_pixels_pack(&r,&job));
    BAD(params.thresh.low,128); BAD(params.thresh.high,256);
    BAD(params.thresh.replace,8); BAD(params.thresh.value[1],256);
    r=request(OPENRVE_ADD);
    BAD(params.add.a,65536); BAD(params.add.b,65536);
    r=request(OPENRVE_SUB); BAD(params.sub,2);
    r=request(OPENRVE_DMA);
    r.params.dma=(openrve_dma_options){OPENRVE_EXTRACT,4,1,2,0};
    r.dst.stride=64;
    r.dst.offset=SIZE-64*128;
    CHECK(!orve_pixels_pack(&r,&job));
    BAD(dst.offset,r.dst.offset+16); BAD(params.dma.mode,4);
    BAD(params.dma.segment,0); BAD(params.dma.segment,5);
    BAD(params.dma.take,0); BAD(params.dma.take,4);
    BAD(params.dma.row_step,0); BAD(params.dma.row_step,256);
    BAD(width,255); BAD(height,255);
    r=request(OPENRVE_DMA);
    r.src.buf=NULL;
    r.params.dma.mode=OPENRVE_FILL3;
    CHECK(!orve_pixels_pack(&r,&job) && !job.packet.word[30] && job.count==1);
    BAD(params.dma.pattern,0x1000000);
    for (unsigned m=OPENRVE_MAP_S16;m<=OPENRVE_MAP_U16;++m) {
        r=request(OPENRVE_MAP);
        r.params.map=(openrve_map_type)m;
        BAD(aux.offset,SIZE-496); BAD(dst.stride,496); BAD(params.map,3); BAD(aux.stride,256);
        r.aux.offset=SIZE-512;
        r.dst.stride=512;
        CHECK(!orve_pixels_pack(&r,&job));
        CHECK(job.packet.word[38]==1 && job.packet.word[29]==512);
        CHECK((job.packet.word[28]>>16)==512);
    }
    r=request(OPENRVE_HIST);
    BAD(dst.offset,SIZE-1008); BAD(dst.stride,2048);
    r.dst.offset=SIZE-1024;
    CHECK(!orve_pixels_pack(&r,&job));
    arena.bus=0xfff80000;
    CHECK(!orve_pixels_pack(&r,&job));
    arena.bus+=16;
    CHECK(orve_pixels_pack(&r,&job)==-ERANGE);
    arena.bus=BASE;
    r=request(OPENRVE_DMA);
    r.width=r.height=1;
    r.src.stride=r.dst.stride=0;
    CHECK(!orve_pixels_pack(&r,&job) && job.packet.word[28]==0x00100010);
    r.width=r.height=4096;
    arena.size=0x2000000; r.src.offset=0; r.dst.offset=0x1000000;
    CHECK(!orve_pixels_pack(&r,&job) && job.packet.word[27]==0x0fff0fff);
    arena.size=SIZE;
}

int main(void)
{
    boundaries();
    openrve_pixels r=request(OPENRVE_DMA);
    compare(r);
    const unsigned segments[]={2,3,4,8,16};
    for (unsigned i=0;i<5;++i) {
        unsigned s=segments[i];
        r.width=256/s*s;
        r.params.dma=(openrve_dma_options){OPENRVE_EXTRACT,s,s-1,1u<<i,0};
        compare(r);
    }
    r.width=255; r.params.dma=(openrve_dma_options){.mode=OPENRVE_FILL3,.pattern=0xe39f03};
    compare(r);
    r.params.dma=(openrve_dma_options){.mode=OPENRVE_FILL8,.pattern=UINT64_C(0xfedcba9876543210)};
    compare(r);
    r=request(OPENRVE_HIST); r.width=251; r.height=237; compare(r);
    for (unsigned i=0;i<3;++i) {
        r=request(OPENRVE_MAP); r.params.map=(openrve_map_type)i; compare(r);
    }
    for (unsigned mask=0;mask<8;++mask) {
        r=request(OPENRVE_THRESH);
        r.params.thresh=(openrve_threshold){37,193,mask,{1,83,249}};
        compare(r);
        r.params.thresh.low=r.params.thresh.high=127;
        compare(r);
    }
    const unsigned weights[][2]={{0,0},{65535,0},{0,65535},{32768,32768},{13579,44111},{65535,65535}};
    for (unsigned i=0;i<6;++i) {
        r=request(OPENRVE_ADD);
        r.params.add.a=weights[i][0]; r.params.add.b=weights[i][1]; compare(r);
    }
    r=request(OPENRVE_SUB); compare(r); r.params.sub=OPENRVE_HALF_DIFF; compare(r);
    compare(request(OPENRVE_AND)); compare(request(OPENRVE_OR)); compare(request(OPENRVE_XOR));
    printf("%u pixel cases, %u samples, all padding and guard bytes unchanged\n",cases,outputs);
    return 0;
}
