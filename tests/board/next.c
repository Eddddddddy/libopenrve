// SPDX-License-Identifier: MIT
#include "board.h"
#include <math.h>
#include "../check.h"
#include "../extension_reference.h"

#ifdef ORVE_TEST_BOARD
#define identify_fence(fd) CHECK((fd)>=0)
#endif

static void wait_job(openrve_fence *f)
{
    identify_fence(openrve_fence_fd(f));
    OK(openrve_fence_wait(f,3000));
    OK(openrve_fence_destroy(f));
}

static uint8_t *map(openrve_buf *b, size_t length)
{
    void *p;
    OK(openrve_buf_begin(b,0,length,&p));
    return p;
}

static void unmap(openrve_buf *b, size_t length)
{
    OK(openrve_buf_end(b,0,length));
}

static void compare(const char *name, const uint8_t *a, const uint8_t *b, size_t n)
{
    if (!memcmp(a,b,n)) return;
    size_t bad=0, first=n;
    for (size_t i=0;i<n;++i) if (a[i]!=b[i]) {
        if (!bad++) first=i;
    }
    fprintf(stderr,"%s mismatches=%zu/%zu first=%zu got=%u expected=%u\n",
            name,bad,n,first,a[first],b[first]);
    exit(3);
}

static int compare_time(const void *a, const void *b)
{
    uint64_t x=*(const uint64_t *)a,y=*(const uint64_t *)b;
    return (x>y)-(x<y);
}

static const openrve_kernel derivative={3,{-1,0,1,-2,0,2,-1,0,1}};
static const openrve_kernel smooth={3,{1,2,1,2,4,2,1,2,1}};

/* Execute exactly the same views as standalone jobs or capture them once.
 * Fixed offsets below use a full U8 image as the allocation unit. */
static void recipe(openrve_ctx *ctx, openrve_batch *batch, unsigned id,
                   openrve_buf *buf, unsigned w, unsigned h)
{
    unsigned n=w*h;
    openrve_view plane[12];
    for (unsigned i=0;i<12;++i) plane[i]=(openrve_view){buf,i*n,0};
    openrve_cv cv={.width=w,.height=h,.kernel=smooth,.op=OPENRVE_FILTER,
        .params.filter={OPENRVE_U8,4},.src={plane[0]},.dst={plane[3]}};
    openrve_pixels binary={.op=OPENRVE_THRESH,.width=w,.height=h,.src=plane[3],
        .dst=plane[4],.params.thresh={127,255,7,{0,255,255}}};
    if (!id) {
        OK(batch ? openrve_batch_add_cv(batch,&cv) : openrve_cv_run(ctx,&cv));
        OK(batch ? openrve_batch_add_pixels(batch,&binary) : openrve_pixels_run(ctx,&binary));
        openrve_pixels hist={.op=OPENRVE_HIST,.width=w,.height=h,.src=plane[4],.dst=plane[5]};
        OK(batch ? openrve_batch_add_pixels(batch,&hist) : openrve_pixels_run(ctx,&hist));
    } else if (id==1) {
        cv.op=OPENRVE_SOBEL;
        cv.kernel=derivative;
        cv.params.sobel.depth=OPENRVE_S16;
        cv.params.sobel.shift=0;
        cv.params.sobel.axes=OPENRVE_X;
        cv.dst[0]=plane[1];
        OK(batch ? openrve_batch_add_cv(batch,&cv) : openrve_cv_run(ctx,&cv));
        openrve_transform cast={.op=OPENRVE_CAST,.width=w,.height=h,.src=plane[1],
            .dst={plane[3]},.params.cast={OPENRVE_S16_ABS_U8,1,4,0}};
        OK(batch ? openrve_batch_add_transform(batch,&cast) : openrve_transform_run(ctx,&cast));
        OK(batch ? openrve_batch_add_pixels(batch,&binary) : openrve_pixels_run(ctx,&binary));
    } else {
        openrve_cv csc={.op=OPENRVE_CSC,.width=w,.height=h,.src={plane[0]},
            .dst={plane[3],plane[4]},.params.csc={OPENRVE_BGR24,OPENRVE_NV21,OPENRVE_BT601_LIMITED}};
        OK(batch ? openrve_batch_add_cv(batch,&csc) : openrve_cv_run(ctx,&csc));
        cv.src[0]=plane[3]; cv.dst[0]=plane[5];
        OK(batch ? openrve_batch_add_cv(batch,&cv) : openrve_cv_run(ctx,&cv));
        binary.src=plane[5]; binary.dst=plane[6];
        OK(batch ? openrve_batch_add_pixels(batch,&binary) : openrve_pixels_run(ctx,&binary));
        cv.op=OPENRVE_ERODE; cv.params.footprint=0x739c0;
        cv.src[0]=plane[6]; cv.dst[0]=plane[7];
        OK(batch ? openrve_batch_add_cv(batch,&cv) : openrve_cv_run(ctx,&cv));
        cv.op=OPENRVE_DILATE;
        cv.src[0]=plane[7]; cv.dst[0]=plane[8];
        OK(batch ? openrve_batch_add_cv(batch,&cv) : openrve_cv_run(ctx,&cv));
        openrve_feature ccl={.op=OPENRVE_CCL,.width=w,.height=h,.src=plane[8],
            .dst=plane[10],.scratch=plane[9],.params.ccl={8,1,1}};
        OK(batch ? openrve_batch_add_feature(batch,&ccl) : openrve_feature_run(ctx,&ccl));
    }
}

/* Optional diagnostic for the single-core target, outside timed intervals. */
static long rve_irqs(void)
{
#ifndef ORVE_TEST_BOARD
    FILE *file=fopen("/proc/interrupts","r");
    if (!file) return -1;
    long count;
    char line[256];
    while (fgets(line,sizeof line,file)) {
        if (strstr(line," rve\n") && sscanf(line," %*u: %ld",&count)==1) {
            fclose(file);
            return count;
        }
    }
    fclose(file);
#endif
    return -1;
}

static void irq_delta(unsigned id,const char *mode,long start)
{
    if (start<0) return;
    long finish=rve_irqs();
    if (finish>=start) printf("chain=%u %s irq=%ld\n",id,mode,finish-start);
}

static void pipelines(openrve_ctx *ctx, unsigned w, unsigned h, int timed)
{
    unsigned n=w*h,total=11*n+3072;
    uint8_t *expected=malloc(total);
    CHECK(expected);
    openrve_buf *buf;
    OK(openrve_buf_alloc(ctx,total,&buf));
    for (unsigned id=0;id<3;++id) {
        openrve_batch *batch;
        OK(openrve_batch_create(ctx,&batch));
        recipe(ctx,batch,id,buf,w,h);
        uint8_t *p=map(buf,total);
        memset(p,0x36,total);
        unsigned seed=7;
        for (unsigned i=0;i<n;++i) {
            seed=1664525u*seed+1013904223u;
            if (id==2) {
                int bright=(i%w>w/4 && i%w<3*w/4 && i/w>h/4 && i/w<3*h/4);
                memset(p+3*i,bright ? 222 : 24,3);
            } else p[i]=(uint8_t)(seed>>24);
        }
        unmap(buf,total);
        long before=timed ? -1 : rve_irqs();
        recipe(ctx,NULL,id,buf,w,h);
        irq_delta(id,"steps",before);
        p=map(buf,total);
        memcpy(expected,p,total);
        unmap(buf,total);
        if (id==0) {
            uint32_t bins[256]={0};
            for (unsigned i=0;i<n;++i) ++bins[expected[4*n+i]];
            compare("hist",expected+5*n,(uint8_t *)bins,1024);
            CHECK(bins[0] && bins[255]);
        } else if (id==1) {
            CHECK(memchr(expected+4*n,255,n) && memchr(expected+4*n,0,n));
        } else {
            openrve_region regions[OPENRVE_MAX_REGIONS];
            size_t count;
            OK(openrve_regions_read((openrve_view){buf,10*n,0},regions,
                                     OPENRVE_MAX_REGIONS,&count,NULL));
            CHECK(count==1 && regions[0].area>0);
        }
        uint64_t elapsed[2][31]={{0}};
        for (unsigned pass=0;pass<(timed?34u:2u);++pass) {
            for (unsigned i=0;i<2;++i) {
                unsigned linked=timed ? (i+pass)%2 : 1;
                p=map(buf,total);
                unsigned begin=(id==1?1:3)*n, end=(id==2?9:5)*n;
                if (!id) end+=1024;
                for (unsigned j=begin;j<end;++j)
                    if (id!=2 || j<4*n+n/2 || j>=5*n) p[j]=(uint8_t)~expected[j];
                if (id==2) memset(p+10*n,0x36,3072);
                unmap(buf,total);
                if (!timed) before=rve_irqs();
                uint64_t start=now_ns();
                if (!linked) recipe(ctx,NULL,id,buf,w,h);
                else if (!timed && i) {
                    openrve_fence *f;
                    OK(openrve_batch_submit(batch,&f));
                    wait_job(f);
                } else OK(openrve_batch_run(batch));
                uint64_t dt=now_ns()-start;
                if (!timed) irq_delta(id,i ? "async" : "sync",before);
                if (timed && pass>=3) elapsed[linked][pass-3]=dt;
                p=map(buf,total);
                compare("batch",p,expected,end);
                if (id==2) compare("regions",p+10*n,expected+10*n,3072);
                unmap(buf,total);
            }
        }
        if (timed) for (unsigned i=0;i<2;++i) {
            qsort(elapsed[i],31,sizeof(uint64_t),compare_time);
            printf("chain=%u %ux%u %s samples=31 p50_ns=%llu p95_ns=%llu\n",id,w,h,
                   i?"batch":"steps",(unsigned long long)elapsed[i][15],
                   (unsigned long long)elapsed[i][29]);
        }
        unsigned checked=(id==2 ? 9*n+3072 : 5*n+(id==0?1024:0));
        printf("chain=%u %ux%u verified bytes=%u\n",id,w,h,checked*(timed?68:4));
        openrve_batch_destroy(batch);
    }
    openrve_buf_free(buf);
    free(expected);
}
/* Thirteen nodes after flattening. Reuse the same workspace only after
 * the last consumer of each previous temporary has finished. */
static void nested(openrve_ctx *ctx)
{
    enum { W=64,H=48,N=W*H,T=25*N };
    openrve_buf *buf;
    openrve_batch *batch;
    OK(openrve_buf_alloc(ctx,T,&buf));
    OK(openrve_batch_create(ctx,&batch));
    openrve_view v[19];
    for (unsigned i=0;i<19;++i) v[i]=(openrve_view){buf,i*N,0};
    openrve_cv mag={.op=OPENRVE_MAG_AND_ANG,.width=W,.height=H,.kernel=derivative,
        .src={v[0]},.dst={v[1],v[3]},.scratch=v[18]};
    openrve_cv edge={.op=OPENRVE_CANNY,.width=W,.height=H,.kernel=derivative,
        .src={v[0]},.dst={v[4]},.params.canny={100,260},.scratch=v[18]};
    openrve_cv sq={.op=OPENRVE_INTEG,.width=W,.height=H,.params.integral=OPENRVE_SQSUM,
        .src={v[4]},.dst={v[5]},.scratch=v[18]};
    openrve_feature lbp={.op=OPENRVE_LBP,.width=W,.height=H,.src=v[0],.dst=v[13]};
    openrve_feature sad={.op=OPENRVE_SAD,.width=W,.height=H,.src=v[13],.aux=v[0],
        .dst=v[14],.params.sad={.block=4,.depth=OPENRVE_U16}};
    openrve_transform cast={.op=OPENRVE_CAST,.width=W/4,.height=H/4,.src=v[14],
        .dst={v[15]},.params.cast={OPENRVE_U16_U8,1,16,0}};
    openrve_pyramid py={.width=W,.height=H,.max_level=1,.src=v[13],
        .level={v[16],v[17]},.scratch=v[18]};
    OK(openrve_batch_add_cv(batch,&mag));
    OK(openrve_batch_add_cv(batch,&edge));
    OK(openrve_batch_add_cv(batch,&sq));
    OK(openrve_batch_add_feature(batch,&lbp));
    OK(openrve_batch_add_feature(batch,&sad));
    OK(openrve_batch_add_transform(batch,&cast));
    OK(openrve_batch_add_pyramid(batch,&py));
    CHECK(openrve_batch_add_feature(batch,&lbp)==-E2BIG);
    uint8_t *p=map(buf,T), *gold=malloc(T);
    CHECK(gold);
    memset(p,0xa5,T);
    for (unsigned i=0;i<N;++i) p[i]=(uint8_t)(37*i+(i>>3)*11);
    unmap(buf,T);
    OK(openrve_cv_run(ctx,&mag));
    OK(openrve_cv_run(ctx,&edge));
    OK(openrve_cv_run(ctx,&sq));
    OK(openrve_feature_run(ctx,&lbp));
    OK(openrve_feature_run(ctx,&sad));
    OK(openrve_transform_run(ctx,&cast));
    OK(openrve_pyramid_run(ctx,&py));
    p=map(buf,T);
    memcpy(gold,p,T);
    unmap(buf,T);
    CHECK(!memcmp(gold+13*N,gold+16*N,N));
    for (unsigned async=0;async<2;++async) {
        p=map(buf,T);
        memset(p+N,0xa5,23*N);
        for (unsigned i=N;i<18*N;++i)
            if (i<14*N+N/8 || (i>=15*N && i<15*N+N/16) ||
                (i>=16*N && i<17*N+N/4)) p[i]=(uint8_t)~gold[i];
        unmap(buf,T);
        if (async) {
            openrve_fence *f;
            OK(openrve_batch_submit(batch,&f));
            openrve_batch_destroy(batch);
            wait_job(f);
        } else OK(openrve_batch_run(batch));
        p=map(buf,T);
        compare("nested outputs",p,gold,18*N);
        compare("nested guard",p+24*N,gold+24*N,N);
        unmap(buf,T);
    }
    free(gold);
    openrve_buf_free(buf);
    puts("13 nodes verified");
}

/* Generate both four-level pyramids in one batch. Only the upload control
 * path sees the CPU reference images. No mapping between the batch and LK. */
static void shifted_pair(openrve_ctx *ctx,openrve_buf *buf,uint8_t *gold,
                         openrve_lk *external,openrve_lk *upload,openrve_lk_request req)
{
    enum { W=640,H=400,N=W*H,DX=8 };
    openrve_batch *batch;
    OK(openrve_batch_create(ctx,&batch));
    uint8_t *p=map(buf,8*N);
    for (unsigned y=0;y<H;++y) for (unsigned x=0;x<W;++x)
        gold[3*N+y*W+x]=gold[y*W+(x+W-DX)%W];
    for (unsigned s=0;s<2;++s) {
        unsigned off=s*3*N;
        openrve_pyramid py={.width=W,.height=H,.max_level=3,
            .src={buf,off,W},.scratch={buf,6*N,0}};
        openrve_plane planes[4];
        memcpy(p+off,gold+off,N);
        for (unsigned i=0;i<4;++i) {
            unsigned pitch=W>>i,bytes=pitch*(H>>i);
            py.level[i]=(openrve_view){buf,off,pitch};
            planes[i]=(openrve_plane){gold+off,pitch,bytes};
            if (i) {
                ref_downsample((cv_plane){(uint8_t *)planes[i-1].data,2*pitch},
                               2*pitch,H>>(i-1),(cv_plane){gold+off,pitch});
                memset(p+off,0,bytes);
            }
            off+=bytes;
        }
        OK(openrve_lk_upload(upload,s,planes,4));
        OK(openrve_lk_bind(external,s,py.level,4));
        OK(openrve_batch_add_pyramid(batch,&py));
    }
    unmap(buf,8*N);
    openrve_point initial[8];
    for (unsigned i=0;i<8;++i) {
        initial[i]=req.points[i];
        initial[i].x+=DX*128;
    }
    req.use_init_flow=1;
    req.initial=initial;
    openrve_track a[8],b[8];
    OK(openrve_lk_run(upload,&req,a,8));
    openrve_fence *f;
    OK(openrve_batch_submit(batch,&f));
    wait_job(f);
    OK(openrve_lk_run(external,&req,b,8));
    unsigned tracked=0;
    for (unsigned i=0;i<8;++i) {
        CHECK(a[i].status==b[i].status && a[i].error==b[i].error &&
              a[i].point.x==b[i].point.x && a[i].point.y==b[i].point.y);
        if (b[i].status && b[i].point.x>=initial[i].x-64 && b[i].point.x<=initial[i].x+64 &&
            b[i].point.y>=initial[i].y-64 && b[i].point.y<=initial[i].y+64) ++tracked;
    }
    CHECK(tracked==8);
    printf("paired pyramid batch dx=%d near_target=%u/8\n",DX,tracked);
#ifndef ORVE_TEST_BOARD
    for (unsigned init=0;init<2;++init) {
        req.use_init_flow=init;
        OK(openrve_lk_run(upload,&req,a,8));
        uint64_t times[3][31];
        unsigned valid=0;
        double sum=0,maximum=0;
        for (unsigned pass=0;pass<34;++pass) {
            uint64_t start=now_ns();
            OK(openrve_batch_run(batch));
            uint64_t mid=now_ns();
            OK(openrve_lk_run(external,&req,b,8));
            uint64_t finish=now_ns();
            for (unsigned i=0;i<8;++i) {
                CHECK(a[i].status==b[i].status && a[i].error==b[i].error &&
                      a[i].point.x==b[i].point.x && a[i].point.y==b[i].point.y);
                if (!b[i].status || pass<3) continue;
                double dx=((double)b[i].point.x-initial[i].x)/128.0;
                double dy=((double)b[i].point.y-initial[i].y)/128.0;
                double e=sqrt(dx*dx+dy*dy);
                if (e>maximum) maximum=e;
                ++valid;
                sum+=e;
            }
            if (pass>=3) {
                times[0][pass-3]=mid-start;
                times[1][pass-3]=finish-mid;
                times[2][pass-3]=finish-start;
            }
        }
        CHECK(valid);
        printf("init=%u valid=%u/248 EPE_mean=%.6f EPE_max=%.6f px\n",
               init,valid,sum/valid,maximum);
        for (unsigned i=0;i<3;++i) {
            qsort(times[i],31,sizeof(uint64_t),compare_time);
            printf("init=%u %s p50_ns=%llu p95_ns=%llu\n",init,
                   i==0?"pyramids":i==1?"lk":"total",
                   (unsigned long long)times[i][15],(unsigned long long)times[i][29]);
        }
    }
#endif
    openrve_batch_destroy(batch);
}

static void pyramid_lk(openrve_ctx *ctx, unsigned w, unsigned h)
{
    unsigned n=w*h,total=8*n;
    openrve_buf *buf;
    OK(openrve_buf_alloc(ctx,total,&buf));
    uint8_t *gold=calloc(1,total);
    CHECK(gold);
    unsigned seed=7;
    for (unsigned i=0;i<n;++i) {
        seed=1664525u*seed+1013904223u;
        gold[i]=(uint8_t)(seed>>24);
        gold[3*n+i]=gold[i];
    }
    uint8_t *p=map(buf,total);
    memcpy(p,gold,total);
    unmap(buf,total);
    for (unsigned last=0;last<4;++last) {
        openrve_lk_config cfg={.width=w,.height=h,.max_level=last,.capacity=8};
        openrve_lk *external,*upload;
        OK(openrve_lk_create_external(ctx,&cfg,&external));
        OK(openrve_lk_create(ctx,&cfg,&upload));
        for (unsigned s=0;s<2;++s) {
            unsigned base=s*3*n,off=base+n;
            openrve_pyramid py={.width=w,.height=h,.max_level=last,
                .src={buf,base,0},.scratch={buf,6*n,0}};
            size_t bytes;
            OK(openrve_pyramid_scratch_size(&py,&bytes));
            CHECK(bytes==(last ? n : 0));
            openrve_plane planes[4]={0};
            for (unsigned i=0;i<=last;++i) {
                unsigned stride=((w>>i)+15)&~15u, length=stride*(h>>i);
                if (s && last && !i) off=base; /* keep source as level zero */
                py.level[i]=(openrve_view){buf,off,stride};
                planes[i]=(openrve_plane){gold+off,stride,length};
                if (i) ref_downsample((cv_plane){(uint8_t *)planes[i-1].data,planes[i-1].pitch},
                    w>>(i-1),h>>(i-1),(cv_plane){gold+off,stride});
                else memmove(gold+off,gold+base,n);
                off+=length;
            }
            p=map(buf,total);
            for (unsigned i=0;i<=last;++i) {
                if (py.level[i].offset==base) continue;
                for (unsigned j=0;j<planes[i].bytes;++j)
                    p[py.level[i].offset+j]=(uint8_t)~planes[i].data[j];
            }
            unmap(buf,total);
            if (last==2 && !s) {
                openrve_batch *batch;
                OK(openrve_batch_create(ctx,&batch));
                OK(openrve_batch_add_pyramid(batch,&py));
                OK(openrve_batch_run(batch));
                openrve_batch_destroy(batch);
            } else if (!s) OK(openrve_pyramid_run(ctx,&py));
            else {
                openrve_fence *f;
                OK(openrve_pyramid_submit(ctx,&py,&f));
                wait_job(f);
            }
            p=map(buf,total);
            for (unsigned i=0;i<=last;++i) for (unsigned y=0;y<(h>>i);++y)
                compare("pyramid",p+py.level[i].offset+y*planes[i].pitch,
                        planes[i].data+y*planes[i].pitch,w>>i);
            unmap(buf,total);
            OK(openrve_lk_bind(external,s,py.level,last+1));
            OK(openrve_lk_upload(upload,s,planes,last+1));
        }
        openrve_point pts[8];
        for (unsigned i=0;i<8;++i)
            pts[i]=(openrve_point){(int)(w*(2+i)*128/12),(int)(h*(3+i%3)*128/8)};
        openrve_lk_request r={.count=8,.max_iter=10,.eps=32,.min_eig=100,.points=pts};
        openrve_track a[8],b[8];
        OK(openrve_lk_run(upload,&r,a,8));
        OK(openrve_lk_submit(external,&r));
        identify_fence(openrve_lk_fence_fd(external));
        OK(openrve_lk_wait(external,3000,b,8));
        unsigned valid=0;
        for (unsigned i=0;i<8;++i) {
            CHECK(a[i].status==b[i].status && a[i].error==b[i].error &&
                  a[i].point.x==b[i].point.x && a[i].point.y==b[i].point.y);
            valid+=a[i].status;
        }
        CHECK(valid);
        if (last==3 && w==640 && h==400) shifted_pair(ctx,buf,gold,external,upload,r);
        OK(openrve_lk_destroy(upload));
        OK(openrve_lk_destroy(external));
        printf("pyramid/LK levels=%u valid=%u paired=8 verified\n",last+1,valid);
    }
    free(gold);
    openrve_buf_free(buf);
}

/* Each vector includes all 65536 input bit patterns, with padding on
 * both sides. Keep negative ties, saturation and low-byte wrap visible. */
static void reductions(openrve_ctx *ctx)
{
    static const unsigned ratios[][2]={
        {3,17},{1,1},{1,2},{1,4},{1,3},{3,7},{243,65535},{1,255},{1,257},
        {255,256},{255,255},{0,17},{1,65535},{2,1},{255,1},{17,11},{13,37},
        {254,255},{128,1},{127,1},{23,46}};
    enum { W=256,H=256,S=544,D=272,N=S*H,T=N+D*H+256 };
    openrve_buf *buf;
    OK(openrve_buf_alloc(ctx,T,&buf));
    uint8_t *expected=malloc(T);
    CHECK(expected);
    memset(expected,0x93,T);
    for (unsigned i=0;i<W*H;++i) {
        uint16_t sample=(uint16_t)i;
        memcpy(expected+i/W*S+i%W*2,&sample,2);
    }
    unsigned cases=0;
    for (unsigned k=0;k<9;++k) {
        unsigned count=k<6 ? sizeof ratios/sizeof *ratios : 1;
        for (unsigned j=0;j<count;++j) {
            openrve_transform r={.width=W,.height=H,.src={buf,0,S},.dst={{buf,N,D}}};
            if (k<6) {
                r.params.cast.mode=k<4 ? (openrve_cast_mode)k : OPENRVE_S16_BIAS_U8;
                r.params.cast.numerator=ratios[j][0];
                r.params.cast.denominator=ratios[j][1];
                r.params.cast.bias=(int[]){0,0,73,0,-128,127}[k];
            } else {
                r.op=OPENRVE_THRESH16;
                r.params.threshold.input=k==8?OPENRVE_U16:OPENRVE_S16;
                r.params.threshold.output=k==6?OPENRVE_S8:OPENRVE_U8;
                r.params.threshold.low=k==8?0:-32768;
                r.params.threshold.high=k==8?65535:32767;
                r.params.threshold.value[0]=19;
                r.params.threshold.preserve_middle=1;
            }
            OK(ref_transform(&r,(cv_plane){expected,S},
                (cv_plane[]){{expected+N,D},{NULL,0}}));
            uint8_t *p=map(buf,T);
            memcpy(p,expected,T);
            for (unsigned y=0;y<H;++y) for (unsigned x=0;x<W;++x)
                p[N+y*D+x]^=255;
            unmap(buf,T);
            OK(openrve_transform_run(ctx,&r));
            p=map(buf,T);
            if (memcmp(p,expected,T)) printf("reduction mode=%u ratio_index=%u\n",k,j);
            compare("reduction",p,expected,T);
            unmap(buf,T);
            ++cases;
        }
    }
    printf("reductions cases=%u active=%u bytes=%u verified\n",cases,cases*W*H,cases*T);
    openrve_buf_free(buf);
    free(expected);
}

/* A 64x48 job can complete while END is still returning to userspace.
 * Alternate direct and linked submissions, checking every returned fd. */
static void short_fences(openrve_ctx *ctx)
{
    enum { W=64,H=48,N=W*H };
#ifdef ORVE_TEST_BOARD
    enum { JOBS=16 };
#else
    enum { JOBS=4096 };
#endif
    openrve_buf *buf;
    openrve_batch *batch;
    OK(openrve_buf_alloc(ctx,3*N,&buf));
    openrve_transform cast={.width=W,.height=H,.src={buf,0,0},.dst={{buf,2*N,0}},
        .params.cast={OPENRVE_S16_ABS_U8,1,2,0}};
    OK(openrve_batch_create(ctx,&batch));
    OK(openrve_batch_add_transform(batch,&cast));
    int first=-1,peak=-1;
    for (unsigned i=0;i<JOBS;++i) {
        int16_t x=(int16_t)((int)(i%999)-499);
        uint8_t expected=ref_reduce(&cast,(uint16_t)x);
        uint8_t *p=map(buf,3*N);
        for (unsigned j=0;j<N;++j) memcpy(p+2*j,&x,2);
        memset(p+2*N,expected^255,N);
        unmap(buf,3*N);
        openrve_fence *f;
        if (i%4) OK(openrve_transform_submit(ctx,&cast,&f));
        else OK(openrve_batch_submit(batch,&f));
        int fd=openrve_fence_fd(f);
        if (!i) first=fd;
        if (fd>peak) peak=fd;
        wait_job(f);
        p=map(buf,3*N);
        for (unsigned j=0;j<N;++j) CHECK(p[2*N+j]==expected);
        unmap(buf,3*N);
    }
    printf("short fences=%u linked=%u first_fd=%d peak_fd=%d bytes=%u verified\n",
           JOBS,JOBS/4,first,peak,JOBS*N);
    openrve_batch_destroy(batch);
    openrve_buf_free(buf);
}

static void transforms(openrve_ctx *ctx)
{
    enum { W=64,H=48,S=160,D=80,N=S*H,T=N+2*D*H+256 };
    uint8_t expected[T];
    openrve_buf *buf;
    OK(openrve_buf_alloc(ctx,T,&buf));
    unsigned mismatches=0;
    for (unsigned i=0;i<16;++i) {
        openrve_transform t={.width=W,.height=H,.src={buf,0,S},
            .dst={{buf,N,D},{buf,N+D*H,D}}};
        if (i<4) {
            t.params.cast.mode=(openrve_cast_mode)i;
            t.params.cast.numerator=3;
            t.params.cast.denominator=17;
            t.params.cast.bias=i==2 ? 73 : 0;
        } else if (i<10) {
            t.op=OPENRVE_THRESH16;
            t.params.threshold.input=i<8?OPENRVE_S16:OPENRVE_U16;
            t.params.threshold.output=i<6?OPENRVE_S8:OPENRVE_U8;
            t.params.threshold.low=i<8?-29:31;
            t.params.threshold.high=103;
            t.params.threshold.value[0]=i<6?-121:3;
            t.params.threshold.value[1]=55;
            t.params.threshold.value[2]=i<6?119:244;
            t.params.threshold.preserve_middle=i%2;
        } else {
            t.op=OPENRVE_NORM_GRAD;
            t.params.gradient.axes=(openrve_axes)((i-10)%3);
            t.params.gradient.kernel=i<13 ? derivative : (openrve_kernel){5,{
                -1,-2,0,2,1, -4,-8,0,8,4, -6,-12,0,12,6, -4,-8,0,8,4, -1,-2,0,2,1}};
            t.params.gradient.shift=3;
        }
        memset(expected,0x5a,T);
        for (unsigned y=0;y<H;++y) for (unsigned x=0;x<W;++x) {
            uint16_t v=(uint16_t)((y*W+x)*3989u);
            if (x<8) v=(uint16_t[]){0,32767,32768,65535,65507,31,103,104}[x];
            memcpy(expected+y*S+x*2,&v,2);
        }
        OK(ref_transform(&t,(cv_plane){expected,S},
            (cv_plane[]){{expected+N,D},{expected+N+D*H,D}}));
        for (unsigned async=0;async<2;++async) {
            uint8_t *p=map(buf,T);
            memcpy(p,expected,N);
            memset(p+N,0x5a,T-N);
            unmap(buf,T);
            if (async) {
                openrve_fence *f;
                OK(openrve_transform_submit(ctx,&t,&f));
                wait_job(f);
            } else OK(openrve_transform_run(ctx,&t));
            p=map(buf,T);
            printf("transform case=%u async=%u\n",i,async);
            compare("source",p,expected,N);
            compare("guard",p+T-256,expected+T-256,256);
            for (unsigned k=0;k<2;++k) {
                unsigned used=i<10 ? !k : t.params.gradient.axes==OPENRVE_XY ||
                    t.params.gradient.axes==(k ? OPENRVE_Y : OPENRVE_X);
                unsigned bad=0,first=T;
                for (unsigned y=0;y<H;++y) {
                    unsigned row=N+k*D*H+y*D, active=used ? W : 0;
                    compare("padding",p+row+active,expected+row+active,D-active);
                    for (unsigned x=0;x<active;++x) {
                        if (p[row+x]==expected[row+x]) continue;
                        if (!bad) first=row+x;
                        ++bad;
                    }
                }
                if (bad) {
                    mismatches+=bad;
                    printf("plane=%u mismatches=%u first=%u actual=%u expected=%u\n",
                           k,bad,first,p[first],expected[first]);
                }
            }
            unmap(buf,T);
        }
    }
    openrve_buf_free(buf);
    CHECK(!mismatches);
    reductions(ctx);
    short_fences(ctx);
}

/* A varying image exposes a mismatch between dense model writes and
 * strided reads even if a constant first row happens to look correct. */
static void background_width(openrve_ctx *ctx,unsigned w)
{
    enum { H=48,S=80,N=S*H,P=1024,M=P*H,T=3*N+M+4096 };
    openrve_buf *buf;
    OK(openrve_buf_alloc(ctx,T,&buf));
    openrve_bg r={.width=w,.height=H,.src={buf,0,S},.model={buf,N,P},
        .foreground={buf,N+M,S},.background={buf,2*N+M,S},
        .frames=20,.diff_min=5,.diff_max=15,.fast_rate=4,.alpha=32};
    uint8_t *p=map(buf,T);
    memset(p,0xa5,T);
    for (unsigned y=0;y<H;++y) for (unsigned x=0;x<w;++x)
        p[y*S+x]=(uint8_t)(30+(x+y*3)%190);
    unmap(buf,T);
    for (unsigned i=0;i<=24;++i) {
        r.op=i<24 ? OPENRVE_BG_MATCH : OPENRVE_BG_UPDATE;
        r.reset=i==0;
        OK(openrve_bg_run(ctx,&r));
    }
    p=map(buf,T);
    for (unsigned y=0;y<H;++y) for (unsigned x=0;x<S;++x) {
        uint8_t v=x<w?(uint8_t)(30+(x+y*3)%190):0xa5;
        CHECK(p[y*S+x]==v && p[2*N+M+y*S+x]==v);
        CHECK(p[N+M+y*S+x]==(x<w?0:0xa5));
    }
    for (unsigned j=14*w*H;j<M;++j) CHECK(p[N+j]==0xa5);
    for (unsigned j=3*N+M;j<T;++j) CHECK(p[j]==0xa5);
    unmap(buf,T);
    openrve_buf_free(buf);
    printf("bg width=%u model_bytes=%u verified\n",w,14*w*H);
}

static void background(openrve_ctx *ctx)
{
    enum { W=64,H=48,N=W*H,P=16*W,M=P*H,T=M+3*N+4096 };
    openrve_buf *buf;
    OK(openrve_buf_alloc(ctx,T,&buf));
    openrve_bg r={.width=W,.height=H,.src={buf,0,0},.model={buf,N,P},
        .foreground={buf,N+M,0},.background={buf,2*N+M,0},
        .frames=20,.diff_min=5,.diff_max=15,.fast_rate=4,.alpha=32};
    size_t bytes;
    OK(openrve_bg_model_size(&r,&bytes));
    CHECK(bytes==M);
    ref_codebook ref={0};
    uint8_t *p=map(buf,T);
    memset(p,0xa5,T);
    unmap(buf,T);
    unsigned output_bad=0;
    for (unsigned i=0;i<64;++i) {
        uint8_t x=i<32 || i>=60 ? 63 : 177;
        r.op=i<24?OPENRVE_BG_MATCH:OPENRVE_BG_UPDATE;
        r.reset=i==0;
        p=map(buf,T);
        memset(p,x,N); memset(p+N+M,0x3e,2*N);
        unmap(buf,T);
        if (i%2) {
            openrve_fence *f;
            OK(openrve_bg_submit(ctx,&r,&f));
            wait_job(f);
        } else if (i%4==2) {
            openrve_batch *batch;
            OK(openrve_batch_create(ctx,&batch));
            OK(openrve_batch_add_bg(batch,&r));
            OK(openrve_batch_run(batch));
            openrve_batch_destroy(batch);
        } else OK(openrve_bg_run(ctx,&r));
        uint8_t fg,bg;
        ref_background(&r,&ref,x,&fg,&bg);
        p=map(buf,T);
        for (unsigned j=0;j<4096;++j) CHECK(p[3*N+M+j]==0xa5);
        unsigned delta=0,changed=0;
        for (unsigned j=0;j<N;++j) {
            CHECK(p[j]==x);
            if (i<24) CHECK(p[N+M+j]==0x3e && p[2*N+M+j]==0x3e);
            else delta+=p[N+M+j]!=fg || p[2*N+M+j]!=bg;
        }
        for (unsigned j=0;j<14*N;++j) changed+=p[N+j]!=0;
        for (unsigned j=14*N;j<M;++j) CHECK(p[N+j]==0xa5);
        CHECK(i ? changed!=0 : changed==0);
        output_bad+=delta;
        printf("bg frame=%u model_nonzero=%u fg=%u bg=%u reference_delta=%u\n",
               i,changed,p[N+M],p[2*N+M],delta);
        unmap(buf,T);
    }
    openrve_buf_free(buf);
    CHECK(!output_bad);
    background_width(ctx,63);
    background_width(ctx,64);
    background_width(ctx,65);
    background_width(ctx,72);
}

int next_suite(openrve_ctx *ctx,const char *name)
{
#ifdef ORVE_TEST_BOARD
    if (!strcmp(name,"mini-batch")) { pipelines(ctx,64,48,0); return 0; }
    if (!strcmp(name,"mini-pyramid")) { pyramid_lk(ctx,64,48); return 0; }
#endif
    if (!strcmp(name,"transforms")) transforms(ctx);
    else if (!strcmp(name,"bg")) background(ctx);
    else if (!strcmp(name,"pyramid")) pyramid_lk(ctx,640,400);
    else if (!strcmp(name,"batch")) pipelines(ctx,640,400,0);
    else if (!strcmp(name,"nested")) nested(ctx);
    else if (!strcmp(name,"bench")) pipelines(ctx,640,400,1);
    else return -EINVAL;
    return 0;
}
