// SPDX-License-Identifier: MIT
#include "check.h"
#include "ops/cv.h"
#include "ops/feature.h"
#include "ops/lk.h"
#include "extension_reference.h"
#include <string.h>

static openrve_buf arena={.bus=0x1000000,.size=65536};
static const openrve_view input={&arena,0,160}, out={&arena,8192,96};

static void reduce(void)
{
    orve_pixel_job job;
    openrve_transform t={.width=64,.height=48,.src=input,.dst={out},
        .params.cast={OPENRVE_S16_S8,1,2,7}};
    const uint16_t samples[]={0,1,255,256,32767,32768,65533,65535};
    const uint8_t expected[][8]={
        {0,1,127,127,127,128,255,0},{0,1,128,128,255,255,1,0},
        {7,8,135,135,255,0,6,7},{0,1,128,128,255,255,255,255}};
    for (unsigned mode=0;mode<4;++mode) {
        t.params.cast.mode=(openrve_cast_mode)mode;
        CHECK(!orve_transform_pack(&t,&job));
        uint32_t *w=job.packet.word;
        CHECK(w[18]==1 && w[22]==18 && w[27]==0x002f003f && w[28]==0x006000a0);
        CHECK(w[38]==(mode==0?11u:mode==3?1u:3u) && w[39]==mode && w[44]==8388608);
        CHECK(w[42]==(uint32_t)(mode==0?-128:mode==1?-255:0));
        CHECK(w[43]==(mode==0?127u:255u));
        CHECK(w[45]==(mode==0?128u:mode==1?255u:mode==2?7u:0u));
        for (unsigned i=0;i<8;++i) CHECK(ref_reduce(&t,samples[i])==expected[mode][i]);
    }
#define REJECT(field,x) do {openrve_transform bad=t;bad.field=(x); \
    CHECK(orve_transform_pack(&bad,&job)<0);} while (0)
    REJECT(width,0); REJECT(height,4097); REJECT(src.stride,112); REJECT(src.offset,1);
    REJECT(src.offset,SIZE_MAX-15); REJECT(dst[0].offset,7664); REJECT(dst[0].buf,NULL);
    REJECT(params.cast.denominator,0); REJECT(params.cast.denominator,65536);
    REJECT(params.cast.numerator,256); REJECT(params.cast.bias,-129);
    REJECT(params.cast.bias,128); REJECT(params.cast.mode,4);
    t.params.cast.numerator=255; t.params.cast.denominator=1;
    CHECK(!orve_transform_pack(&t,&job) && job.packet.word[44]==0xff000000);
    CHECK(ref_reduce(&t,65535)==255);
    t.params.cast.numerator=13; t.params.cast.denominator=37;
    CHECK(!orve_transform_pack(&t,&job) && job.packet.word[44]==0x59f22a);
    t.dst[0].offset=arena.size-48*96;
    CHECK(!orve_transform_pack(&t,&job));
    REJECT(dst[0].offset,t.dst[0].offset+16);
    t.dst[0]=out;
    arena.bus=0xfffff000;
    CHECK(orve_transform_pack(&t,&job)==-ERANGE);
    arena.bus=0x1000000;

    t=(openrve_transform){.op=OPENRVE_THRESH16,.width=64,.height=48,.src=input,.dst={out},
        .params.threshold={OPENRVE_S16,OPENRVE_S8,-3,4,{-128,1,127},0}};
    for (unsigned i=0;i<6;++i) {
        t.params.threshold.preserve_middle=i%2;
        if (i==2) {
            t.params.threshold.output=OPENRVE_U8;
            t.params.threshold.value[0]=0;
            t.params.threshold.value[2]=255;
        }
        if (i==4) {
            t.params.threshold.input=OPENRVE_U16;
            t.params.threshold.low=2;
            t.params.threshold.high=65534;
        }
        CHECK(!orve_transform_pack(&t,&job));
        uint32_t *w=job.packet.word;
        CHECK(w[22]==20 && w[38]==(i<2 ? 11u : i<4 ? 3u : 1u) && w[39]==(i%2?5u:7u));
        CHECK(w[43]==(uint32_t)t.params.threshold.low);
        int lo=t.params.threshold.low, hi=t.params.threshold.high;
        CHECK(ref_reduce(&t,(uint16_t)lo)==(i<2?128:0));
        CHECK(ref_reduce(&t,(uint16_t)hi)==(i%2 ? (i>=4?254:4) : 1));
        CHECK(ref_reduce(&t,(uint16_t)(hi+1))==(i<2?127:255));
    }
    REJECT(params.threshold.low,-1); REJECT(params.threshold.high,65536);
    REJECT(params.threshold.high,1); REJECT(params.threshold.output,OPENRVE_S8);
    REJECT(params.threshold.value[2],256); REJECT(params.threshold.preserve_middle,2);
    t=(openrve_transform){.op=OPENRVE_NORM_GRAD,.width=64,.height=48,.src=input,
        .dst={out,{&arena,12800,96}},.params.gradient={{3,{-1,0,1,-2,0,2,-1,0,1}},OPENRVE_XY,3}};
    CHECK(!orve_transform_pack(&t,&job));
    CHECK(job.packet.word[22]==9 && job.packet.word[38]==0x302 && job.packet.word[39]==1);
    REJECT(dst[1].offset,8192+768); REJECT(params.gradient.shift,256);
    REJECT(params.gradient.axes,3); REJECT(params.gradient.kernel.size,4);
    REJECT(width,2048);
    uint8_t image[16],dx[16],dy[16];
    for (unsigned i=0;i<16;++i) image[i]=(uint8_t)(i%4*8+i/4*16);
    t.width=t.height=4;
    CHECK(!ref_transform(&t,(cv_plane){image,4},(cv_plane[]){{dx,4},{dy,4}}));
    CHECK(dx[5]==8 && dy[5]==16 && dx[0]==4 && dy[0]==8);
#undef REJECT
}

static void background(void)
{
    openrve_bg r={.op=OPENRVE_BG_MATCH,.width=64,.height=48,.src=input,
        .model={&arena,8192,896},.reset=1,.frames=20,.diff_min=5,.diff_max=15};
    orve_pixel_job j;
    size_t bytes;
    CHECK(!openrve_bg_model_size(&r,&bytes) && bytes==43008);
    CHECK(!orve_bg_pack(&r,&j));
    uint32_t *w=j.packet.word;
    CHECK(w[22]==1 && w[38]==3 && w[40]==0x214 && w[46]==w[31] && !w[34]);
    ref_codebook state={0};
    uint8_t fg,bg;
    ref_background(&r,&state,70,&fg,&bg);
    CHECK(!fg && !bg);
    r.reset=0;
    ref_background(&r,&state,70,&fg,&bg);
    CHECK(!fg && bg==70);
    r.width=63;
    CHECK(!orve_bg_pack(&r,&j) && w[29]==882);
    r.width=64;
    CHECK(!orve_bg_pack(&r,&j) && w[38]==1);
    r.op=OPENRVE_BG_UPDATE;
    r.foreground=(openrve_view){&arena,51200,64};
    r.background=(openrve_view){&arena,54272,64};
    r.fast_rate=4; r.alpha=32;
    CHECK(!orve_bg_pack(&r,&j) && w[38]==0 && w[39]==0x2004050f);
    for (unsigned i=1;i<=20;++i) {
        ref_background(&r,&state,211,&fg,&bg);
        CHECK(fg==255 && bg==70);
    }
#define BAD(field,x) do {openrve_bg z=r;z.field=(x);CHECK(orve_bg_pack(&z,&j)<0);} while (0)
    BAD(reset,1); BAD(frames,9); BAD(frames,101); BAD(diff_min,4); BAD(diff_max,16);
    BAD(model.stride,880); BAD(model.stride,65536); BAD(model.offset,8208);
    BAD(foreground.offset,0); BAD(background.offset,51200); BAD(model.offset,SIZE_MAX-15);
    BAD(background.offset,65536-3072+16); BAD(alpha,256); BAD(fast_rate,0);
#undef BAD
    CHECK(orve_bg_pack(NULL,&j)==-EINVAL);
}

static void pyramid(void)
{
    size_t bytes;
    openrve_pyramid p={.width=640,.height=400,.max_level=3};
    CHECK(!openrve_pyramid_scratch_size(&p,&bytes) && bytes==256000);
    p.width=2048;
    CHECK(openrve_pyramid_scratch_size(&p,&bytes)==-ERANGE && !bytes);
    p.width=2040;
    CHECK(!openrve_pyramid_scratch_size(&p,&bytes) && bytes==2048*400);
    p.width=639;
    CHECK(openrve_pyramid_scratch_size(&p,&bytes)==-EINVAL);
    p.max_level=0;
    CHECK(!openrve_pyramid_scratch_size(&p,&bytes) && !bytes);
    p.max_level=4;
    CHECK(openrve_pyramid_scratch_size(&p,&bytes)==-EINVAL);
    uint8_t src[64]={0},dst[16]={0};
    src[18]=255;
    ref_downsample((cv_plane){src,8},8,8,(cv_plane){dst,4});
    CHECK(dst[5]==35 && dst[6]==5 && dst[10]==0);
    memset(src,157,sizeof src);
    ref_downsample((cv_plane){src,8},8,8,(cv_plane){dst,4});
    for (unsigned i=0;i<16;++i) CHECK(dst[i]==157);
}

/* Check the actual opcodes, including nested configurations. */
static void opcodes(void)
{
    openrve_view a={&arena,0,0},b={&arena,4096,0},c={&arena,8192,0},
                 d={&arena,12288,0},work={&arena,16384,0};
    unsigned mask=0;
#define MARK(code) do { unsigned op_=(code); CHECK(op_<22); mask|=1u<<op_; } while (0)
    orve_pixel_job j;
    openrve_transform t={.width=32,.height=16,.src=a,.dst={b},
        .params.cast={OPENRVE_U16_U8,1,1,0}};
    CHECK(!orve_transform_pack(&t,&j));
    MARK(j.packet.word[22]);
    openrve_bg bg={.width=32,.height=16,.src=a,.model=work,
                   .reset=1,.frames=20,.diff_min=5,.diff_max=15};
    CHECK(!orve_bg_pack(&bg,&j));
    MARK(j.packet.word[22]);
    orve_layout l;
    openrve_lk_config cfg={.width=32,.height=16,.capacity=2,.max_level=1};
    openrve_lk_request req={.count=1,.max_iter=1};
    CHECK(!orve_plan(&cfg,&l) && !orve_pack(&l,arena.bus,arena.size,&req,&j.packet));
    MARK(j.packet.word[22]);
    for (unsigned i=OPENRVE_DMA;i<=OPENRVE_XOR;++i) {
        openrve_pixels p={.width=32,.height=16,.src=a,.aux=b,.dst=c,.op=(openrve_pixel_op)i};
        CHECK(!orve_pixels_pack(&p,&j));
        MARK(j.packet.word[22]);
    }
    for (unsigned i=OPENRVE_FILTER;i<=OPENRVE_ORD_STAT_FILTER;++i) {
        orve_cv_job out;
        openrve_cv r={.width=32,.height=16,.src={a},.dst={b,c},.scratch=work,
                      .kernel={3,{[4]=1}},.op=(openrve_cv_op)i};
        if (i==OPENRVE_CSC)
            r.params.csc=(openrve_conversion){OPENRVE_BGR24,OPENRVE_NV21,OPENRVE_BT601_LIMITED};
        if (i==OPENRVE_ERODE || i==OPENRVE_DILATE) r.params.footprint=1;
        CHECK(!orve_cv_nodes(&r,&out));
        if (out.job.packet.word[11]) {
            for (unsigned k=0;k<out.job.packet.word[9];++k) MARK(out.nodes[k][4]);
        } else MARK(out.job.packet.word[22]);
    }
    const openrve_feature_op ops[]={OPENRVE_LBP,OPENRVE_SAD,OPENRVE_NCC,
        OPENRVE_CCL,OPENRVE_ST_CANDIDATES,OPENRVE_GMM};
    for (unsigned i=0;i<sizeof ops/sizeof *ops;++i) {
        orve_feature_job out;
        openrve_feature r={.width=32,.height=16,.src=a,.aux=b,.dst=c,.extra=d,
                           .scratch=work,.op=ops[i]};
        if (r.op==OPENRVE_SAD) r.params.sad.block=4;
        if (r.op==OPENRVE_CCL) r.params.ccl.connectivity=8;
        if (r.op==OPENRVE_GMM) {
            r.params.gmm.channels=r.params.gmm.components=r.params.gmm.reset=1;
        }
        CHECK(!orve_feature_pack(&r,&out));
        MARK(out.job.packet.word[22]);
    }
    CHECK(mask==0x3fffff);
#undef MARK
}

int main(void)
{
    opcodes();
    reduce();
    background();
    pyramid();
    return 0;
}
