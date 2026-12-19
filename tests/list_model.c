// SPDX-License-Identifier: MIT
#include "pixel_model.h"
#include "cv_reference.h"
#include "feature_reference.h"
#include "check.h"
#include <string.h>

/* Test-only interpreter of descriptor fields. Never receives request structs. */
static void ccl(const uint32_t *w, test_resolve resolve, ref_plane a)
{
    CHECK(w[30]==w[35] && w[31]==w[34]);
    unsigned threshold=w[39]&65535, count=a.width*a.height;
    uint8_t *labels=resolve(w[31],count);
    openrve_region regions[OPENRVE_MAX_REGIONS];
    int n=ref_regions(a,w[38]?8:4,&threshold,w[39]>>16,labels,regions,OPENRVE_MAX_REGIONS);
    CHECK(n>=0);
    uint8_t *table=resolve(w[36],3072);
    memset(table,0,3072);
    memcpy(table,&threshold,4);
    table[5]=(uint8_t)n;
    for (int i=0;i<n;++i) {
        const openrve_region *r=regions+i;
        uint32_t fields[]={r->area,r->left|((uint32_t)r->right<<16),
                          r->top|((uint32_t)r->bottom<<16)};
        memcpy(table+12*r->label,fields,12);
    }
    for (unsigned y=0;y<a.height;++y)
        memcpy(resolve(w[35]+a.stride*y,a.width),labels+y*a.width,a.width);
}

static void model(const uint32_t *w, test_resolve resolve)
{
    unsigned width=(w[27]&4095)+1, h=(w[27]>>16)+1;
    unsigned in=w[28]&65535, out=w[28]>>16, second=w[29]>>16;
    if (w[22]==10 || w[22]==12 || w[22]==13 || (w[22]==20 && !w[38])) {
        test_pixel_model(w,resolve);
        return;
    }
    if (w[22]==5) {
        unsigned n=(w[44]>>8)&65535;
        CHECK(w[47]==w[34]);
        /* Known fixtures only. An 8-pixel translation remains integral at
         * all four levels. Omit borders affected by replicated samples. */
        unsigned dx=memcmp(resolve(w[30],width),resolve(w[39],width),width) ? 8 : 0;
        if (dx) CHECK(w[44]>>24);
        const unsigned pitch[]={28,29,45,46};
        for (unsigned i=0;i<=(w[43]>>24);++i) {
            unsigned p=w[pitch[i]]&65535, q=w[pitch[i]]>>16;
            unsigned border=dx && i ? 3 : 0, shift=dx>>i;
            CHECK((width>>i)>shift+2*border);
            for (unsigned y=0;y<(h>>i);++y)
                CHECK(!memcmp(resolve(w[30+i]+p*y,width>>i)+border,
                              resolve(w[39+i]+q*y,width>>i)+border+shift,
                              (width>>i)-shift-2*border));
        }
        for (unsigned i=0;i<n;++i) {
            openrve_point pt;
            memcpy(&pt,resolve(w[38]+8*i,8),8);
            pt.x+=(int32_t)dx*128;
            if (dx) CHECK(!memcmp(&pt,resolve(w[34]+8*i,8),8));
            memcpy(resolve(w[34]+8*i,8),&pt,8);
        }
        memset(resolve(w[35],n),1,n);
        memset(resolve(w[36],2*n),0,2*n);
        return;
    }
    cv_plane src={resolve(w[30],in*h),in};
    if (w[22]==7 || w[22]==19) {
        ref_plane a={src.p,width,h,in};
        if (w[22]==7) {
            ref_lbp(a,w[38]&1,(int8_t)(w[38]>>8),resolve(w[34],out*h),out);
        } else {
            CHECK(w[38]==4 && !(width%4) && !(h%4));
            unsigned stride=w[29]&65535;
            ref_plane b={resolve(w[31],stride*h),width,h,stride};
            openrve_feature op={.params.sad={.block=4,.depth=OPENRVE_U16}};
            ref_sad(a,b,&op,resolve(w[34],out*h/4),out,NULL,0);
        }
        return;
    }
    if (w[22]==1) {
        /* Only the constant-field invariant is modeled here. Exercise the
         * three independent pitches without assuming a silicon state format. */
        unsigned pitch=w[29]&65535;
        CHECK(w[31]==w[46] && pitch==14*width);
        uint8_t *state=resolve(w[31],pitch*h);
        if (w[38]==3) {
            memset(state,0,pitch*h);
            return;
        }
        CHECK((w[38]&1) ? (!w[34] && !w[35]) : (out>=width && second>=width));
        for (unsigned y=0;y<h;++y) {
            uint8_t *fg=out ? resolve(w[34]+y*out,width) : NULL;
            uint8_t *bg=second ? resolve(w[35]+y*second,width) : NULL;
            for (unsigned x=0;x<width;++x) {
                uint8_t *mean=state+y*pitch+14*x, value=src.p[y*in+x];
                if (w[38]&1) *mean=value;
                else {
                    fg[x]=*mean==value ? 0 : 255;
                    bg[x]=*mean;
                }
            }
        }
        return;
    }
    if (w[22]==3) {
        ccl(w,resolve,(ref_plane){src.p,width,h,in});
        return;
    }
    cv_plane dst[2]={{out?resolve(w[34],out*h):NULL,out},
                     {second?resolve(w[35],second*(w[22]==11?h/2:h)):NULL,second}};
    if (w[22]==18 || w[22]==20) {
        CHECK(in>=width*2 && out>=width);
        for (unsigned y=0;y<h;++y) for (unsigned x=0;x<width;++x) {
            uint16_t a;
            memcpy(&a,src.p+in*y+2*x,2);
            int v=a;
            if (w[22]==18) {
                if ((w[38]&2) && v>32767) v-=65536;
                int64_t q=(int64_t)v*w[44]+8388608;
                v=(int)(q/16777216)-(q%16777216<0);
                v+=(int32_t)w[45]+(int32_t)w[42];
                if (v<(int32_t)w[42]) v=(int32_t)w[42];
                if (w[39]==1 && v<0) v=-v;
                if (v>(int32_t)w[43]) v=(int32_t)w[43];
            } else {
                if ((w[38]&2) && v>32767) v-=65536;
                unsigned k=(v>(int32_t)w[43])+(v>(int32_t)w[44]);
                if (w[39]&(1u<<k)) v=(int)w[40+k];
            }
            dst[0].p[out*y+x]=(uint8_t)v;
        }
        return;
    }
    openrve_cv r={.width=width,.height=h};
    switch (w[22]) {
    case 6:
        CHECK(w[38]==OPENRVE_SQSUM && w[29]==6*h);
        resolve(w[31],6*h);
        r.op=OPENRVE_INTEG;
        r.params.integral=OPENRVE_SQSUM;
        break;
    case 8: case 9:
        r.kernel.size=5;
        memcpy(r.kernel.coeff,w+41,25);
        if (w[22]==8) {
            r.op=OPENRVE_FILTER;
            r.params.filter.depth=(openrve_depth)w[39];
            r.params.filter.shift=w[38]>>8;
        } else {
            r.op=OPENRVE_SOBEL;
            r.params.sobel.depth=(openrve_depth)w[39];
            r.params.sobel.shift=w[38]>>8;
            r.params.sobel.axes=(openrve_axes)((w[38]>>2)&3);
        }
        break;
    case 11:
        CHECK(w[38]==0x202);
        r.op=OPENRVE_CSC;
        r.params.csc=(openrve_conversion){OPENRVE_BGR24,OPENRVE_NV21,OPENRVE_BT601_LIMITED};
        break;
    case 16:
        r.op=w[38]?OPENRVE_ERODE:OPENRVE_DILATE;
        r.params.footprint=w[39];
        break;
    default: CHECK(0);
    }
    CHECK(!cv_reference(&r,&src,dst));
}

void test_list_model(const uint32_t *top, test_resolve resolve)
{
    if (!top[11]) { model(top,resolve); return; }
    CHECK(top[9] && top[9]<=OPENRVE_BATCH_MAX_NODES && top[10]==1 && top[11]==1);
    for (unsigned k=0;k<58;++k) if (k<8 || k>11) CHECK(!top[k]);
    uint32_t node[OPENRVE_BATCH_MAX_NODES][58]={{0}};
    for (unsigned i=0;i<top[9];++i) {
        unsigned base=top[8]+304*i;
        uint32_t header[4],*w=node[i];
        memcpy(header,resolve(base,16),16);
        CHECK(header[0]==base+304 && header[2]==base+16 && header[3]==base+144);
        CHECK(header[1]==(i<<16)+(i+1==top[9]?6:4));
        uint8_t *readback=resolve(header[3],160);
        for (unsigned j=0;j<160;++j) CHECK(!readback[j]);
        memset(readback,0xff,160);
        memcpy(w+22,resolve(header[2],128),128);
        w[18]=1;
    }
    for (unsigned i=0;i<top[9];++i) {
        const uint32_t *w=node[i];
        int mag=w[22]==9 && i+1<top[9] && node[i+1][22]==14;
        if (!mag && w[22]!=2) {
            model(w,resolve);
            continue;
        }
        /* Collapse each internal edge pipeline into one mathematical
         * operation only after checking the inter-stage buffer routing. */
        unsigned last=i+(mag ? 1 : 2);
        CHECK(last<top[9]);
        const uint32_t *end=node[last];
        CHECK(w[27]==end[27]);
        if (mag) {
            CHECK(w[34]==end[30] && w[35]==end[31]);
            CHECK((w[28]>>16)==(end[28]&65535) && (w[29]>>16)==(end[29]&65535));
        } else {
            for (unsigned k=i;k<=last;++k) {
                CHECK(node[k][22]==2 && node[k][38]>>24==k-i+1);
                CHECK(node[k][35]==w[35] && node[k][27]==w[27]);
                if (k>i) CHECK(node[k][30]==node[k-1][34]);
            }
        }
        openrve_cv r={.op=mag ? OPENRVE_MAG_AND_ANG : OPENRVE_CANNY,
                      .width=(w[27]&4095)+1,.height=(w[27]>>16)+1,.kernel.size=5,
                      .params.canny={w[40]&65535,w[40]>>16}};
        memcpy(r.kernel.coeff,w+41,25);
        unsigned in=w[28]&65535,out=end[28]>>16,ang=end[29]>>16;
        cv_plane a={resolve(w[30],in*r.height),in};
        cv_plane d[]={{resolve(end[34],out*r.height),out},
                      {mag ? resolve(end[35],ang*r.height) : NULL,ang}};
        CHECK(!cv_reference(&r,&a,d));
        i=last;
    }
}
