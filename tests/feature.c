// SPDX-License-Identifier: MIT
#include "check.h"
#include "ops/feature.h"
#include <string.h>

enum { A=0x900000, B=A+4096, D=B+4096, E=D+4096, W=E+4096 };
static openrve_buf arena={.bus=A,.size=65536};

static openrve_feature request(openrve_feature_op op)
{
    return (openrve_feature){.op=op,.width=32,.height=16,
        .src={&arena,0,48},.aux={&arena,B-A,0},.dst={&arena,D-A,0},
        .extra={&arena,E-A,0},.scratch={&arena,W-A,0}};
}

static void expect(openrve_feature r, const uint32_t words[58], unsigned views)
{
    orve_feature_job f;
    openrve_feature_sizes sizes;
    CHECK(!openrve_feature_query(&r,&sizes));
    CHECK(!orve_feature_pack(&r,&f) && f.job.count==views);
    CHECK(!memcmp(&sizes,&f.sizes,sizeof sizes));
    for (unsigned i=0;i<58;++i) CHECK(f.job.packet.word[i]==words[i]);
    for (unsigned i=0;i<views;++i) CHECK(f.job.buffers[i]==&arena);
}

static void descriptors(void)
{
    openrve_feature r=request(OPENRVE_LBP);
    r.params.lbp.threshold=-128;
    expect(r,(uint32_t[58]){[18]=1,[22]=7,[27]=0xf001f,[28]=0x200030,
           [30]=A,[34]=D,[38]=0x8000},2);
    r.params.lbp.mode=OPENRVE_LBP_ABSOLUTE;
    r.params.lbp.threshold=255;
    expect(r,(uint32_t[58]){[18]=1,[22]=7,[27]=0xf001f,[28]=0x200030,
           [30]=A,[34]=D,[38]=0xff01},2);
    r=request(OPENRVE_SAD);
    r.params.sad.block=8;
    r.params.sad.output=OPENRVE_SAD_BOTH;
    r.params.sad.depth=OPENRVE_U16;
    r.params.sad.threshold=65535;
    r.params.sad.low=1;
    r.params.sad.high=255;
    r.dst.stride=64;
    expect(r,(uint32_t[58]){[18]=1,[22]=19,[27]=0xf001f,[28]=0x400030,[29]=0x100020,
           [30]=A,[31]=B,[34]=D,[35]=E,[38]=21,[39]=65535,[40]=0xff0001},4);
    r.params.sad.output=OPENRVE_SAD_MASK;
    r.params.sad.depth=OPENRVE_U8;
    r.dst=(openrve_view){0};
    expect(r,(uint32_t[58]){[18]=1,[22]=19,[27]=0xf001f,[28]=48,[29]=0x100020,
           [30]=A,[31]=B,[35]=E,[38]=18,[39]=65535,[40]=0xff0001},3);
    r=request(OPENRVE_NCC);
    expect(r,(uint32_t[58]){[18]=1,[22]=17,[27]=0xf001f,[28]=0x200030,[29]=32,
           [30]=A,[31]=B,[34]=D},3);
    r=request(OPENRVE_CCL);
    r.params.ccl.connectivity=8;
    r.params.ccl.min_area=7;
    r.params.ccl.step=3;
    expect(r,(uint32_t[58]){[18]=1,[22]=3,[27]=0xf001f,[28]=0x2000030,[29]=0x300200,
           [30]=A,[31]=W,[34]=W,[35]=A,[36]=D,[38]=1,[39]=0x30007},3);
    r=request(OPENRVE_ST_CANDIDATES);
    r.params.st.quality=255;
    expect(r,(uint32_t[58]){[18]=1,[22]=4,[27]=0xf001f,[28]=0x8100030,
           [30]=A,[34]=D,[39]=255},2);
    r.op=OPENRVE_ST_CORNER;
    r.params.st.limit=500;
    r.params.st.distance=5;
    expect(r,(uint32_t[58]){[18]=1,[22]=4,[27]=0x80f,[28]=0x3000810,[29]=0xc800030,
           [30]=B,[31]=A,[34]=W,[35]=W+2048,[36]=D,[38]=1,[40]=0x501f4,[44]=W+5248},4);
    orve_feature_job f;
    CHECK(!orve_feature_pack(&r,&f));
    CHECK(!orve_feature_counter(&r,&f,512) && f.job.packet.word[42]==512);
    CHECK(orve_feature_counter(&r,&f,513)==-ERANGE);
    r.op=OPENRVE_ST_SORTED;
    expect(r,(uint32_t[58]){[18]=1,[22]=4,[27]=0xf001f,[28]=0x3000030,[29]=0xc800000,
           [30]=A,[34]=W,[35]=W+2048,[36]=D,[38]=2,[39]=255,[40]=0x501f4,[44]=W+5248},3);
    r=request(OPENRVE_GMM);
    r.src.stride=0;
    r.params.gmm=(openrve_gmm_params){3,3,1,1,32,7,3,13,64,36,4,255,6,9};
    expect(r,(uint32_t[58]){[18]=1,[27]=0xf001f,[28]=0x200060,[29]=0x600000,
           [30]=A,[32]=W,[33]=B,[34]=D,[35]=E,[36]=B,[38]=0x62e,[39]=0x30007,
           [40]=0x9000d,[41]=0x400006,[42]=0xff0004,[43]=0x240020,[46]=W+10752},5);
    r.params.gmm.reset=0;
    CHECK(!orve_feature_pack(&r,&f));
    CHECK(!orve_feature_counter(&r,&f,1536) && f.job.packet.word[44]==1535);
    CHECK(orve_feature_counter(&r,&f,1537)==-ERANGE);
    CHECK(!orve_feature_counter(&r,&f,0) && !f.job.packet.word[44]);
}

static void boundaries(void)
{
    openrve_feature_sizes s;
    orve_feature_job f;
    openrve_feature r=request(OPENRVE_LBP);
    CHECK(openrve_feature_query(NULL,&s)==-EINVAL && !s.src);
    CHECK(openrve_feature_query(&r,NULL)==-EINVAL);
    r.params.lbp.threshold=128;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
    r.params.lbp.mode=OPENRVE_LBP_ABSOLUTE;
    CHECK(!openrve_feature_query(&r,&s));
    r.params.lbp.threshold=-1;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
    r=request(OPENRVE_NCC);
    r.aux=r.src;
    r.dst.offset=768;
    CHECK(!orve_feature_pack(&r,&f)); /* two reads, output directly after padded source */
    r.dst.offset=752;
    CHECK(orve_feature_pack(&r,&f)==-EINVAL);
    r.dst.offset=769;
    CHECK(orve_feature_pack(&r,&f)==-EINVAL);
    r.dst.offset=arena.size-16;
    CHECK(orve_feature_pack(&r,&f)==-ERANGE);
    r.dst.offset-=16;
    CHECK(!orve_feature_pack(&r,&f));
    arena.bus=0xffff0000u;
    CHECK(!orve_feature_pack(&r,&f));
    arena.bus+=16;
    CHECK(orve_feature_pack(&r,&f)==-ERANGE);
    arena.bus=A;
    r.dst.stride=32;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
    r=request(OPENRVE_SAD);
    r.params.sad.depth=OPENRVE_U16;
    r.width=640; r.height=400; r.src.stride=0;
    for (unsigned b=4;b<=16;b*=2) {
        r.params.sad.block=b;
        CHECK(!openrve_feature_query(&r,&s) && s.dst==512000/(b*b) && !s.extra);
        r.height--;
        CHECK(openrve_feature_query(&r,&s)==-EINVAL);
        r.height++;
    }
    r.params.sad.output=OPENRVE_SAD_MASK;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
    r.params.sad.depth=OPENRVE_U8;
    CHECK(!openrve_feature_query(&r,&s) && !s.dst && s.extra==48*25);
    r=request(OPENRVE_CCL);
    r.params.ccl.connectivity=4;
    CHECK(!openrve_feature_query(&r,&s) && s.dst==3072 && s.scratch==512);
    r.scratch.offset=r.dst.offset+3056;
    CHECK(orve_feature_pack(&r,&f)==-EINVAL);
    r.scratch.offset+=16;
    CHECK(!orve_feature_pack(&r,&f));
    r.width=640; r.height=400; r.src.stride=0;
    CHECK(!openrve_feature_query(&r,&s) && s.dst==3072 && s.scratch==256000);
    r.params.ccl.connectivity=6;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
    r=request(OPENRVE_ST_CANDIDATES);
    r.width=33; r.height=17;
    CHECK(!openrve_feature_query(&r,&s) && s.dst==2272);
    r.op=OPENRVE_ST_CORNER;
    r.params.st.limit=501;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
    r.params.st.limit=500;
    CHECK(!openrve_feature_query(&r,&s) && s.aux==2272 && s.dst==2016 && s.scratch==8656);
    r.src.stride=0; r.width=r.height=2048;
    CHECK(!openrve_feature_query(&r,&s));
    r.width++;
    CHECK(openrve_feature_query(&r,&s)==-ERANGE);
    r=request(OPENRVE_GMM);
    r.params.gmm=(openrve_gmm_params){1,1,1,0,5,7,9,0,1,10,10,1023,255,0};
    CHECK(!openrve_feature_query(&r,&s) && s.scratch==4112);
    r.params.gmm.min_variance++;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
    r.params.gmm.min_variance--;
    r.aux.stride=48;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
    r.aux.stride=0;
    r.width=65; r.height=49; r.src.stride=0;
    CHECK(!openrve_feature_query(&r,&s) && s.aux==3200 && s.scratch==25520);
    r.aux.stride=80;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
    r.aux.stride=0;
    r.params.gmm.components=33;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
    r.params.gmm.components=32;
    r.width=r.height=4096; r.src.stride=0; r.params.gmm.channels=3;
    CHECK(openrve_feature_query(&r,&s)==-EOVERFLOW);
    r.width++;
    CHECK(openrve_feature_query(&r,&s)==-EINVAL);
}

/* Use one allocation with contiguous slices and then shorten each binding
 * independently. A view ending at the last valid byte must still work. */
static unsigned packed_views(openrve_feature *r)
{
    openrve_feature_sizes s;
    CHECK(!openrve_feature_query(r,&s));
    openrve_view *views[]={&r->src,&r->aux,&r->dst,&r->extra,&r->scratch};
    size_t sizes[]={s.src,s.aux,s.dst,s.extra,s.scratch};
    openrve_buf pool={.bus=A};
    for (unsigned i=0;i<5;++i) {
        CHECK(!(sizes[i]%16));
        if (sizes[i]) {
            views[i]->buf=&pool;
            views[i]->offset=pool.size;
            pool.size+=sizes[i];
        }
    }
    orve_feature_job job;
    unsigned used=0;
    for (unsigned i=0;i<5;++i) if (sizes[i]) {
        ++used;
        openrve_buf short_buf={.bus=A,.size=views[i]->offset+sizes[i]-1};
        views[i]->buf=&short_buf;
        CHECK(orve_feature_pack(r,&job)==-ERANGE);
        views[i]->buf=&pool;
    }
    CHECK(!orve_feature_pack(r,&job) && job.job.count==used);
    CHECK(!job.job.packet.word[11] && job.job.packet.word[18]==1);
    return used;
}

static void geometry(void)
{
    const unsigned wh[][2]={{1,1},{33,21},{640,400},{1920,1080},{2048,2048}};
    unsigned cases=0, cuts=0;
    for (unsigned i=0;i<sizeof wh/sizeof *wh;++i) {
        unsigned w=wh[i][0], h=wh[i][1];
        for (unsigned op=OPENRVE_LBP;op<=OPENRVE_ST_SORTED;++op) {
            unsigned modes=op==OPENRVE_SAD ? 15 : op==OPENRVE_GMM ? 8 :
                           op==OPENRVE_CCL || op==OPENRVE_LBP ? 2 : 1;
            for (unsigned j=0;j<modes;++j) {
                openrve_feature r={.op=(openrve_feature_op)op,.width=w,.height=h};
                switch (r.op) {
                case OPENRVE_SAD: {
                    unsigned b=4u<<(j/5);
                    r.params.sad.block=b;
                    r.params.sad.output=(openrve_sad_output)((j%5)/2);
                    r.params.sad.depth=(j%5)%2 ? OPENRVE_U16 : OPENRVE_U8;
                    r.width=(w+b-1)/b*b; r.height=(h+b-1)/b*b;
                    break;
                }
                case OPENRVE_GMM:
                    r.params.gmm=(openrve_gmm_params){.components=i+1,.reset=j&1,
                        .channels=(j&2)?3:1,.background=j>>2};
                    break;
                case OPENRVE_LBP: r.params.lbp.mode=(openrve_lbp_mode)j; break;
                case OPENRVE_CCL: r.params.ccl.connectivity=4u<<j; break;
                case OPENRVE_NCC: break;
                default: r.params.st.limit=500; break;
                }
                cuts+=packed_views(&r);
                ++cases;
            }
        }
    }
    printf("feature: %u compact layouts, %u one-byte truncations rejected\n",cases,cuts);
}

int main(void)
{
    descriptors();
    boundaries();
    geometry();
    puts("feature: packets, view geometry and counter bounds passed");
    return 0;
}
