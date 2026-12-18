// SPDX-License-Identifier: MIT
#include "check.h"
#include "feature_reference.h"
#include <errno.h>
#include <math.h>
#include <string.h>

static void patterns(void)
{
    uint8_t a[15], out[12];
    const unsigned pos[]={5,10,11,12,7,2,1,0};
    ref_plane p={a,3,3,5};
    for (unsigned mask=0;mask<=255;++mask) {
        memset(a,128,sizeof a);
        memset(out,0xad,sizeof out);
        for (unsigned i=0;i<8;++i) a[pos[i]]=(mask>>i)&1 ? 125 : 124;
        ref_lbp(p,0,-3,out,4);
        CHECK(out[5]==mask && (out[0]&0xc1)==0xc1 && out[7]==0xad);
        ref_lbp(p,1,4,out,4);
        CHECK(out[5]==255-mask);
    }
}

static void blocks(void)
{
    uint8_t a[16*33]={0}, b[16*35]={0}, mask[8*4], small[8*4];
    uint16_t values[8*4];
    ref_plane p={a,32,16,33}, q={b,32,16,35};
    for (unsigned y=0;y<16;++y) {
        memset(a+y*33,255,16);
        memset(b+y*35+16,1,16);
    }
    openrve_feature r={.params.sad={4,OPENRVE_SAD_BOTH,OPENRVE_U16,16,7,91}};
    for (unsigned k=4;k<=16;k*=2) {
        r.params.sad.block=k;
        r.params.sad.threshold=k*k;
        r.params.sad.depth=OPENRVE_U16;
        ref_sad(p,q,&r,values,16,mask,8);
        r.params.sad.depth=OPENRVE_U8;
        ref_sad(q,p,&r,small,8,NULL,0);
        for (unsigned y=0;y<16/k;++y) for (unsigned x=0;x<32/k;++x) {
            int left=x*k<16;
            unsigned index=y*8+x, expected=k*k*(left?255:1);
            CHECK(values[index]==expected && mask[index]==(left?91:7));
            CHECK(small[index]==(expected>>8));
        }
    }
}

static void correlation(void)
{
    static uint8_t a[400*641];
    ref_plane p={a,640,400,641};
    CHECK(isnan(ref_correlation(ref_ncc(p,p))));
    memset(a,255,sizeof a);
    openrve_ncc_stats s=ref_ncc(p,p);
    CHECK(s.dot==UINT64_C(16646400000) && s.energy_a==s.dot && s.energy_b==s.dot);
    CHECK(fabs(ref_correlation(s)-1)<1e-12);
    s=ref_ncc((ref_plane){(uint8_t[]){3,4},2,1,2},(ref_plane){(uint8_t[]){5,0},2,1,2});
    CHECK(s.dot==15 && s.energy_a==25 && s.energy_b==25);
    CHECK(fabs(ref_correlation(s)-0.6)<1e-12);
}

static void components(void)
{
    uint8_t mask[]={1,0,0,0,1,9, 0,1,0,0,1,9, 0,0,1,0,0,9};
    ref_plane a={mask,5,3,6};
    uint8_t labels[15];
    openrve_region r[4];
    unsigned threshold=0;
    CHECK(ref_regions(a,4,&threshold,0,labels,r,4)==4);
    CHECK(r[1].area==2 && r[1].left==4 && r[1].bottom==1);
    CHECK(ref_regions(a,8,&threshold,0,labels,r,4)==2);
    CHECK(r[0].area==3 && !r[0].top && !r[0].left && r[0].right==2 && r[0].bottom==2);
    CHECK(labels[12]==1 && labels[4]==2 && labels[9]==2 && !labels[14]);
    CHECK(ref_regions(a,4,&threshold,0,labels,r,1)==-ENOSPC);
    CHECK(ref_regions(a,4,&threshold,1,labels,r,1)==1);
    CHECK(threshold==1 && !labels[0] && labels[4]==1 && labels[9]==1 && r[0].area==2);
}

static void corners(void)
{
    uint8_t a[32*35]={0};
    ref_plane p={a,32,32,35};
    openrve_corner pts[32*32];
    CHECK(!ref_candidates(p,0,pts));
    for (int y=0;y<32;++y) memset(a+y*35+16,255,16);
    CHECK(!ref_candidates(p,1,pts));
    memset(a,0,sizeof a);
    for (int y=4;y<=11;++y) {
        memset(a+y*35+4,200,8);
        memset(a+y*35+20,100,8);
    }
    size_t n=ref_candidates(p,1,pts);
    CHECK(n==8);
    CHECK(ref_select(pts,n,500,7)==8);
    CHECK(pts[0].x==11 && pts[0].y==11 && pts[3].x==4 && pts[3].y==4);
    CHECK(pts[0].score==255 && pts[4].score==64);
    CHECK(ref_select(pts,n,500,8)==4);
    n=ref_candidates(p,65,pts);
    CHECK(n==4 && ref_select(pts,n,2,1)==2);
    CHECK(pts[1].x==4 && pts[1].y==11);
}

static void mixture(void)
{
    openrve_gmm_params p={1,2,1,1,40,20,4,50,640,16,4,64,9,9};
    ref_gaussian model[2];
    uint8_t fg, bg[3], a[]={20,42,60}, b[]={200,42,60};
    CHECK(!ref_gmm(&p,model,a,&fg,bg) && fg==255 && *bg==20);
    p.reset=0;
    for (unsigned i=0;i<16;++i) CHECK(!ref_gmm(&p,model,a,&fg,bg) && !fg);
    CHECK(model[0].weight==360 && model[0].variance==4);
    CHECK(ref_gmm(&p,model,b,&fg,bg)==1 && fg==255 && *bg==20);
    CHECK(ref_gmm(&p,model,a,&fg,bg)==0 && !fg && model[1].weight==36);
    for (unsigned i=0;i<32;++i) CHECK(ref_gmm(&p,model,b,&fg,bg)==1);
    CHECK(!fg && *bg==200);
    p.reset=1;
    p.channels=3;
    CHECK(!ref_gmm(&p,model,a,&fg,bg) && !memcmp(bg,a,3) && !model[1].weight);
    p.reset=0;
    a[2]=66;
    CHECK(!ref_gmm(&p,model,a,&fg,bg) && bg[2]==62 && !fg);
    CHECK(fabs(model[0].variance-44.0/3)<1e-9);
    p.background=0;
    a[1]=255;
    CHECK(ref_gmm(&p,model,a,&fg,bg)==1 && fg==255 && bg[1]==42);
}

int main(void)
{
    patterns();
    blocks();
    correlation();
    components();
    corners();
    mixture();
    puts("feature math: LBP, SAD, NCC, CCL, Shi-Tomasi and GMM passed");
    return 0;
}
