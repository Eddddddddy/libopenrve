// SPDX-License-Identifier: MIT
#include "ops/cv.h"
#include "check.h"
#include <string.h>

enum { A=0x01000000, L=0x10000000, TILE=65536 };
static openrve_buf arena={.bus=A,.size=8*TILE};
static openrve_buf list={.bus=L,.size=4096};
static orve_cv_job job;
static unsigned accepted, rejected;

static openrve_cv request(openrve_cv_op op)
{
    openrve_cv r={.op=op,.width=32,.height=16,.scratch={&arena,6*TILE,0},
                  .kernel={3,{-1,0,1,-2,0,2,-1,0,1}}};
    for (unsigned i=0;i<3;++i) {
        r.src[i]=(openrve_view){&arena,TILE*i,i ? 64 : 48};
        r.dst[i]=(openrve_view){&arena,TILE*(3+i),i ? 128 : 288};
    }
    return r;
}

static const uint32_t *pack(openrve_cv *r)
{
    memset(&job,0x91,sizeof job);
    CHECK(!orve_cv_pack(r,&list,&job));
    ++accepted;
    const uint32_t *w=job.job.packet.word;
    CHECK(job.job.count<=ORVE_MAX_VIEWS);
    if (w[11]) {
        for (unsigned i=0;i<58;++i) if (i<8 || i>11) CHECK(!w[i]);
        CHECK(w[8]==L && w[10]==1 && w[11]==1);
        for (unsigned i=0;i<w[9];++i) {
            const uint32_t *n=job.nodes[i];
            CHECK(n[0]==L+304*(i+1) && n[1]==(i<<16)+(i+1==w[9]?6:4));
            CHECK(n[2]==L+304*i+16 && n[3]==L+304*i+144);
            CHECK(n[9]==((r->height-1)<<16)+(r->width-1));
            for (unsigned j=30;j<76;++j) CHECK(!n[j]);
        }
    } else {
        CHECK(w[18]==1 && w[27]==((r->height-1)<<16)+(r->width-1));
        CHECK(w[30]==arena.bus+r->src[0].offset);
        for (unsigned i=0;i<58;++i)
            if (i!=18 && i!=22 && (i<27 || i>32) && (i<34 || i>36) &&
                (i<38 || i>47)) CHECK(!w[i]);
    }
    return w;
}

#define REJECT(field,value) do { openrve_cv q=r; q.field=(value); \
    CHECK(orve_cv_pack(&q,&list,&job)<0); ++rejected; } while (0)

static void taps(void)
{
    for (unsigned op=0;op<2;++op) for (unsigned side=3;side<=5;side+=2) {
        openrve_cv r=request((openrve_cv_op)op);
        r.kernel.size=side;
        for (unsigned depth=0;depth<4;++depth) for (unsigned a=0;a<(op?3u:1u);++a) {
            if (op) {
                r.params.sobel.depth=(openrve_depth)depth;
                r.params.sobel.shift=7;
                r.params.sobel.axes=(openrve_axes)a;
            } else {
                r.params.filter.depth=(openrve_depth)depth;
                r.params.filter.shift=7;
            }
            for (unsigned k=0;k<side*side;++k) {
                memset(r.kernel.coeff,0,25);
                r.kernel.coeff[k]=-113;
                unsigned pos=(k/side+(5-side)/2)*5+k%side+(5-side)/2;
                const uint32_t *w=pack(&r);
                CHECK(w[22]==8+op && w[39]==depth && !w[40]);
                CHECK(w[28]==(a==2 ? 48u : (288u<<16)+48));
                CHECK(w[29]==(op && a!=1 ? 128u<<16 : 0));
                CHECK(w[34]==(a==2 ? 0 : A+3*TILE));
                CHECK(w[35]==(op && a!=1 ? A+4*TILE : 0));
                int outside=pos/5==0 || pos/5==4 || pos%5==0 || pos%5==4;
                CHECK(w[38]==(7u<<8)+4*a+2*outside);
                for (unsigned i=0;i<28;++i)
                    CHECK(((w[41+i/4]>>(8*(i%4)))&255)==(i==pos ? 143u : 0u));
            }
        }
    }
    openrve_cv r=request(OPENRVE_SOBEL);
    REJECT(kernel.size,4); REJECT(params.sobel.axes,3); REJECT(params.sobel.depth,4);
    REJECT(dst[1].offset,3*TILE+16); REJECT(dst[0].buf,NULL);
    r.params.sobel.axes=OPENRVE_Y;
    r.dst[0].buf=NULL;
    r.params.sobel.depth=OPENRVE_S16;
    r.dst[1].stride=64;
    CHECK(pack(&r)[29]==64u<<16);
    REJECT(dst[1].stride,48);
    r=request(OPENRVE_FILTER);
    REJECT(params.filter.depth,4); REJECT(params.filter.shift,256);
    r.params.filter.shift=255;
    CHECK(pack(&r)[38]==0xff00);
}

static void linear(void)
{
    openrve_cv r=request(OPENRVE_INTEG);
    size_t size=0;
    CHECK(!openrve_cv_scratch_size(&r,&size) && size==96);
    for (unsigned j=0;j<3;++j) {
        r.params.integral=(openrve_integral)j;
        r.dst[0].stride=0;
        const uint32_t *w=pack(&r);
        if (j==OPENRVE_SQSUM) {
            const uint32_t *a=job.nodes[0];
            CHECK(w[9]==2 && !memcmp(a+4,job.nodes[1]+4,32*sizeof(*a)));
            CHECK(a[4]==6 && a[11]==size && a[13]==A+6*TILE && a[20]==j);
            CHECK(a[12]==A && a[16]==A+3*TILE && (a[10]>>16)==256);
            CHECK(orve_cv_pack(&r,NULL,&job)<0);
        } else {
            CHECK(w[22]==6 && w[29]==size && w[31]==A+6*TILE && w[38]==j);
            CHECK((w[28]>>16)==(j ? 256u : 128u));
        }
        REJECT(dst[0].stride,j ? 240 : 112);
    }
    REJECT(params.integral,3); REJECT(scratch.stride,16); REJECT(scratch.offset,0);
    r.scratch.offset=arena.size-size;
    pack(&r);
    REJECT(scratch.offset,r.scratch.offset+16);
    r.width=640; r.height=400;
    r.src[0].stride=0; r.dst[0].stride=0;
    r.scratch.offset=5*1024*1024;
    r.dst[0].offset=1024*1024;
    CHECK(!openrve_cv_scratch_size(&r,&size) && size==2400);
    arena.size=(uint32_t)r.scratch.offset+(uint32_t)size;
    CHECK(pack(&r)[29]==(size&65535));
    arena.size-=1;
    CHECK(orve_cv_pack(&r,NULL,&job)==-ERANGE);
    arena.size=8*TILE;
    r=request(OPENRVE_ORD_STAT_FILTER);
    for (unsigned i=0;i<3;++i) {
        r.params.rank=(openrve_rank)i;
        const uint32_t *w=pack(&r);
        CHECK(w[22]==21 && w[38]==(i+1)%3);
    }
    REJECT(params.rank,3);
    for (unsigned j=0;j<2;++j) {
        r=request(j ? OPENRVE_ERODE : OPENRVE_DILATE);
        REJECT(params.footprint,0); REJECT(params.footprint,1u<<25);
        for (unsigned i=0;i<25;++i) {
            r.params.footprint=1u<<i;
            const uint32_t *w=pack(&r);
            CHECK(w[22]==16 && w[38]==j && w[39]==(1u<<i));
        }
    }
}

static void lists(void)
{
    for (unsigned c=0;c<2;++c) {
        openrve_cv r=request(c ? OPENRVE_CANNY : OPENRVE_MAG_AND_ANG);
        if (c) { r.params.canny.low=77; r.params.canny.high=490; }
        CHECK(orve_cv_pack(&r,NULL,&job)<0);
        REJECT(scratch.buf,NULL); REJECT(kernel.size,0);
        REJECT(scratch.offset,3*TILE); REJECT(scratch.offset,16);
        list.size=(2+c)*304-1;
        CHECK(orve_cv_pack(&r,&list,&job)==-ERANGE);
        list.size=4096;
        size_t size;
        const unsigned widths[]={1,8,31,32,63,64,65,128,129,641};
        for (unsigned z=0;z<sizeof widths/sizeof *widths;++z) {
            unsigned b=widths[z], pitch=((2*b+15)/16)*16, q=((b+63)/64)*16;
            r.width=b;
            r.src[0].stride=r.dst[0].stride=r.dst[1].stride=0;
            CHECK(!openrve_cv_scratch_size(&r,&size));
            CHECK(size==(c ? ((b<q?q:b)+4*b)*16+16 : 32*pitch));
            r.scratch.offset=arena.size-size;
            uint32_t s=A+(uint32_t)r.scratch.offset;
            const uint32_t *w=pack(&r);
            CHECK(w[9]==2+c);
            const uint32_t *first=job.nodes[0], *last=job.nodes[1+c];
            CHECK(first[12]==A && last[16]==A+3*TILE);
            CHECK(first[20]==(c?0x1050002u:2u) && first[21]==3);
            CHECK(first[24]==0x00ff0000 && first[25]==0xfe000001);
            if (c) {
                for (unsigned i=0;i<3;++i) {
                    const uint32_t *n=job.nodes[i];
                    CHECK(n[4]==2 && n[20]==((i+1)<<24)+0x50002 && n[21]==3);
                    CHECK(n[22]==(490u<<16)+77);
                    CHECK(n[13]==s && n[17]==s+16*(b<q?q:b));
                    CHECK(n[11]==q+((4*b*16+16)<<16));
                    CHECK(n[12]==(i?s:A) && n[16]==(i==2 ? A+3*TILE : s));
                    CHECK((n[10]&65535)==(i?q:16*((b+15)/16)));
                    CHECK((n[10]>>16)==(i<2?q:16*((b+15)/16)));
                }
            } else {
                CHECK(first[4]==9 && last[4]==14 && first[16]==s && first[17]==s+pitch*16);
                CHECK(last[12]==first[16] && last[13]==first[17] && last[17]==A+4*TILE);
                CHECK((first[10]>>16)==pitch && first[11]==pitch<<16);
                CHECK((last[10]&65535)==pitch && (last[11]&65535)==pitch);
                CHECK(!(first[17]&15) && last[20]==0 && last[21]==0);
            }
            REJECT(scratch.offset,r.scratch.offset+16);
        }
    }
    openrve_cv r=request(OPENRVE_CANNY);
    r.params.canny.low=r.params.canny.high=65535;
    pack(&r);
    REJECT(params.canny.high,65534); REJECT(params.canny.high,65536);
}

static void color(void)
{
    openrve_cv r=request(OPENRVE_CSC);
    r.src[2].stride=48;
    r.dst[2].stride=288;
    unsigned count=0;
    for (unsigned a=0;a<4;++a) for (unsigned b=0;b<6;++b)
        for (unsigned m=0;m<4;++m) {
            r.params.csc=(openrve_conversion){(openrve_color)a,(openrve_color)b,(openrve_matrix)m};
            if ((a<2 && b<2) || (a>=2 && (b==2 || b==3))) {
                CHECK(orve_cv_pack(&r,NULL,&job)==-EINVAL);
                continue;
            }
            r.src[0].stride=a==2?112:48;
            const uint32_t *w=pack(&r);
            unsigned t=b<4?b:b-2;
            CHECK(w[22]==11 && w[38]==a+16*t+256*(b>=4)+512*(a>=2)+m*0x11000);
            CHECK(w[28]==(288u<<16)+r.src[0].stride);
            CHECK(w[29]==(a==2?0u:64u)+(t==2?0u:128u<<16));
            CHECK(w[31]==(a==2?0:A+TILE) && w[32]==(a==3?A+2*TILE:0));
            CHECK(w[35]==(t==2?0:A+4*TILE) && w[36]==(t==3?A+5*TILE:0));
            ++count;
        }
    CHECK(count==64);
    REJECT(params.csc.matrix,4); REJECT(params.csc.from,OPENRVE_HSV24);
    REJECT(params.csc.to,6); REJECT(src[2].stride,80); REJECT(dst[2].stride,144);
    REJECT(dst[2].offset,2*TILE); r.dst[2].offset=4*TILE+128*16;
    pack(&r);
    REJECT(dst[2].offset,r.dst[2].offset-16);
    r.params.csc.from=OPENRVE_YUV420SP;
    r.src[1].offset=arena.size-64*8;
    pack(&r);
    REJECT(width,31); REJECT(height,15); REJECT(params.csc.from,OPENRVE_YUV422SP);
    r.params.csc.from=OPENRVE_YUV422SP; r.height=15; r.src[1].offset=arena.size-64*15;
    pack(&r);
    r.params.csc.from=OPENRVE_RGB24; r.src[0].stride=96;
    pack(&r);
    REJECT(src[0].stride,80);
}

int main(void)
{
    openrve_cv r=request(OPENRVE_FILTER);
    size_t n=1;
    CHECK(!openrve_cv_scratch_size(&r,&n) && !n);
    CHECK(openrve_cv_scratch_size(NULL,&n)==-EINVAL && openrve_cv_scratch_size(&r,NULL)==-EINVAL);
    REJECT(op,99); REJECT(width,0); REJECT(height,4097); REJECT(src[0].offset,SIZE_MAX-15);
    REJECT(dst[0].offset,1); REJECT(src[0].stride,65536); REJECT(dst[0].offset,752);
    r.dst[0].offset=768;
    pack(&r);
    arena.bus=0xffff0000;
    pack(&r);
    REJECT(dst[0].offset,65536);
    arena.bus=A;
    const openrve_cv_op limited[]={OPENRVE_FILTER,OPENRVE_SOBEL,OPENRVE_CANNY,OPENRVE_MAG_AND_ANG,OPENRVE_INTEG};
    for (unsigned i=0;i<sizeof limited/sizeof limited[0];++i) {
        r=request(limited[i]);
        r.width=i<3?2047:2048;
        r.height=3;
        r.src[0].stride=r.dst[0].stride=r.dst[1].stride=0;
        pack(&r);
        if (r.op==OPENRVE_INTEG) CHECK(!openrve_cv_scratch_size(&r,&n) && n==32 &&
                                       job.job.packet.word[29]==18);
        ++r.width;
        CHECK(openrve_cv_scratch_size(&r,&n)==-ERANGE && !n);
        CHECK(orve_cv_pack(&r,&list,&job)==-ERANGE);
    }
    taps(); linear(); lists(); color();
    printf("CV packets: %u valid cases, %u rejection checks plus allocation limits\n",accepted,rejected);
}
