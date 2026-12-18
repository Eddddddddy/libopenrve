// SPDX-License-Identifier: MIT
/* All traffic uses the public API. Cross-check results before benchmarking. */
#include "board.h"
#include "../feature_reference.h"
#include "../check.h"
#include <inttypes.h>

enum { S,B,D,E,T,NV, GUARD=65536 };
typedef struct {
    openrve_feature r;
    openrve_buf *pool;
    size_t size[NV], at[NV], total;
    uint8_t *host[NV], *map;
} sample;
static unsigned jobs, polls, ready, failed;
static uint64_t compared, different;
static unsigned random_byte(unsigned *s)
{
    *s=*s*1664525u+1013904223u;
    return *s>>24;
}

static void open_sample(openrve_ctx *ctx, sample *a, openrve_feature r)
{
    openrve_feature_sizes z;
    OK(openrve_feature_query(&r,&z));
    *a=(sample){.size={z.src,z.aux,z.dst,z.extra,z.scratch},.total=GUARD};
    openrve_view *v[]={&r.src,&r.aux,&r.dst,&r.extra,&r.scratch};
    for (int i=0;i<NV;++i) if (a->size[i]) {
        a->at[i]=a->total;
        a->total+=a->size[i]+GUARD;
        a->host[i]=malloc(a->size[i]);
        CHECK(a->host[i]);
        memset(a->host[i],0xa7,a->size[i]);
    }
    OK(openrve_buf_alloc(ctx,a->total,&a->pool));
    for (int i=0;i<NV;++i) if (a->size[i]) {
        v[i]->buf=a->pool;
        v[i]->offset=a->at[i];
    }
    a->r=r;
}

static void close_sample(sample *a)
{
    openrve_buf_free(a->pool);
    for (int i=0;i<NV;++i) free(a->host[i]);
}

static uint8_t *view(sample *a, int slot)
{
    return a->map+a->at[slot];
}

static void begin(sample *a)
{
    void *p;
    OK(openrve_buf_begin(a->pool,0,a->total,&p));
    a->map=p;
}

static void end(sample *a)
{
    OK(openrve_buf_end(a->pool,0,a->total));
    a->map=NULL;
}

static void fill(sample *a, int value)
{
    begin(a);
    memset(a->map,value,a->total);
    memcpy(view(a,S),a->host[S],a->size[S]);
    if (a->size[B]) memcpy(view(a,B),a->host[B],a->size[B]);
    if (a->r.op==OPENRVE_GMM) memset(view(a,T),0,a->size[T]);
    end(a);
}

static void inspect(sample *a, unsigned sentinel)
{
    begin(a);
    size_t pos=0;
    for (int i=0;i<=NV;++i) {
        if (i<NV && !a->size[i]) continue;
        size_t stop=i<NV ? a->at[i] : a->total;
        for (;pos<stop;++pos) if (a->map[pos]!=sentinel) {
            fprintf(stderr,"op=%d before slot=%d modified guard at %zu\n",a->r.op,i,pos);
            exit(2);
        }
        if (i<NV) pos+=a->size[i];
    }
    if (a->r.op!=OPENRVE_CCL) CHECK(!memcmp(a->host[S],view(a,S),a->size[S]));
    if (a->size[B] && a->r.op!=OPENRVE_GMM)
        CHECK(!memcmp(a->host[B],view(a,B),a->size[B]));
}

static void transfer(sample *a, int i, int upload)
{
    if (!a->size[i]) return;
    void *p;
    OK(openrve_buf_begin(a->pool,a->at[i],a->size[i],&p));
    if (upload) memcpy(p,a->host[i],a->size[i]);
    else memcpy(a->host[i],p,a->size[i]);
    OK(openrve_buf_end(a->pool,a->at[i],a->size[i]));
}

static void run(openrve_ctx *ctx, openrve_feature *r, int async)
{
    if (!async) { OK(openrve_feature_run(ctx,r)); return; }
    openrve_fence *f=NULL;
    OK(openrve_feature_submit(ctx,r,&f));
    identify_fence(openrve_fence_fd(f));
    int rc=openrve_fence_wait(f,0);
    if (rc==-ETIMEDOUT) {
        ++polls;
        OK(openrve_fence_wait(f,2000));
    } else { OK(rc); ++ready; }
    OK(openrve_fence_destroy(f));
}

static unsigned compare(const uint8_t *v, const uint8_t *expected, size_t n)
{
    unsigned bad=0;
    for (size_t i=0;i<n;++i) if (v[i]!=expected[i]) {
        if (!bad) printf(" at=%zu hw=%u cpu=%u",i,v[i],expected[i]);
        ++bad;
    }
    compared+=n;
    different+=bad;
    return bad;
}

static unsigned pitch(unsigned w) { return (w+15)&~15u; }
static ref_plane input(sample *a, int i)
{
    openrve_feature *r=&a->r;
    unsigned stride=i==S ? r->src.stride : r->aux.stride;
    return (ref_plane){a->host[i],r->width,r->height,stride ? stride : pitch(r->width)};
}

static void noise(sample *a, unsigned seed)
{
    for (int i=S;i<=B;++i) if (a->size[i]) {
        for (size_t j=0;j<a->size[i];++j) a->host[i][j]=random_byte(&seed);
    }
}

static void scalar(sample *a)
{
    openrve_feature *r=&a->r;
    ref_plane src=input(a,S), b=input(a,B);
    unsigned out=r->dst.stride;
    if (r->op==OPENRVE_NCC) {
        openrve_ncc_stats stats=ref_ncc(src,b);
        memset(a->host[D],0,32);
        memcpy(a->host[D],&stats,sizeof stats);
    } else if (r->op==OPENRVE_LBP)
        ref_lbp(src,r->params.lbp.mode,r->params.lbp.threshold,a->host[D],out?out:pitch(r->width));
    else {
        unsigned cols=r->width/r->params.sad.block;
        ref_sad(src,b,r,a->host[D],out?out:pitch(cols*(r->params.sad.depth==OPENRVE_U16?2:1)),
                a->host[E],r->extra.stride?r->extra.stride:pitch(cols));
    }
}

static void simple(openrve_ctx *ctx, openrve_feature r, int pattern)
{
    sample a;
    open_sample(ctx,&a,r);
    noise(&a,42+jobs);
    if (pattern==1) {
        memset(a.host[S],255,a.size[S]);
        if (a.host[B]) memset(a.host[B],r.op==OPENRVE_NCC?255:0,a.size[B]);
    } else if (pattern==2) {
        memset(a.host[S],0,a.size[S]);
        if (a.host[B]) memset(a.host[B],0,a.size[B]);
    } else if (pattern==3) {
        memset(a.host[S],0,a.size[S]);
        memset(a.host[B],0,a.size[B]);
        for (unsigned j=0;j<16;++j) for (unsigned i=0;i<16;++i) {
            unsigned x=i*4,y=j*4;
            a.host[S][y*64+x]=255;
            a.host[S][y*64+x+1]=j*16+i;
            a.host[S][y*64+x+2]=1;
        }
    }
    for (int async=0;async<=(r.op!=OPENRVE_NCC);++async) {
        unsigned sentinel=async ? 0x58 : 0xa7;
        for (int i=D;i<=E;++i) if (a.size[i]) memset(a.host[i],sentinel,a.size[i]);
        scalar(&a);
        fill(&a,sentinel);
        run(ctx,&a.r,async);
        inspect(&a,sentinel);
        unsigned bad=0;
        for (int i=D;i<=E;++i) if (a.size[i]) bad+=compare(view(&a,i),a.host[i],a.size[i]);
        if (bad || !async) {
            printf(" op=%u %ux%u pattern=%d async=%d",r.op,r.width,r.height,pattern,async);
            if (r.op==OPENRVE_SAD) printf(" b=%u mode=%u depth=%u th=%u",r.params.sad.block,
                  r.params.sad.output,r.params.sad.depth,r.params.sad.threshold);
            if (r.op==OPENRVE_LBP) printf(" abs=%d th=%d",r.params.lbp.mode,r.params.lbp.threshold);
            if (r.op==OPENRVE_NCC) {
                openrve_ncc_stats s;
                memcpy(&s,view(&a,D),sizeof s);
                printf(" dot=%" PRIu64 " aa=%" PRIu64 " bb=%" PRIu64,s.dot,s.energy_a,s.energy_b);
            }
            printf(" bytes=%zu bad=%u\n",a.size[D]+a.size[E],bad);
        }
        end(&a);
        ++jobs;
    }
    close_sample(&a);
}

static void local_ops(openrve_ctx *ctx)
{
    int thresholds[]={-128,-23,-1,0,1,7,127,0,1,7,128,255};
    for (unsigned i=0;i<sizeof thresholds/sizeof *thresholds;++i) {
        openrve_feature r={.op=OPENRVE_LBP,.width=640,.height=400,
                           .params.lbp={i>=7,thresholds[i]}};
        simple(ctx,r,0);
        r.width=65; r.height=49; r.src.stride=96; r.dst.stride=112;
        simple(ctx,r,0);
    }
    for (unsigned b=4;b<=16;b*=2) for (int j=0;j<5;++j) {
        openrve_feature r={.op=OPENRVE_SAD,.width=640,.height=400,
            .params.sad={b,(openrve_sad_output)(j/2),j%2?OPENRVE_U16:OPENRVE_U8,
                         j%2 ? 85*b*b : 85*b*b/256,7,213}};
        simple(ctx,r,0);
        r.width=64; r.height=64; r.src.stride=80; r.aux.stride=96;
        r.dst.stride=64; r.extra.stride=48;
        simple(ctx,r,1);
        r.src.stride=r.aux.stride=0;
        r.params.sad.threshold=j%2?256:1;
        if (b==4) simple(ctx,r,3);
    }
    for (int i=0;i<4;++i) {
        openrve_feature r={.op=OPENRVE_NCC,.width=640,.height=400};
        if (i==3) { r.width=641; r.height=399; r.src.stride=672; r.aux.stride=688; }
        simple(ctx,r,i%3);
    }
}

static void blocks(uint8_t *dst, unsigned w, unsigned h, int diagonal)
{
    memset(dst,0,w*h);
    for (unsigned y=5;y+24<h;y+=40) for (unsigned x=6;x+24<w;x+=40) {
        for (unsigned i=0;i<8;++i) {
            memset(dst+(y+i)*w+x,255,8);
            if (diagonal) memset(dst+(y+i+8)*w+x+8,255,8);
        }
        if (diagonal) return;
    }
}

static void components(openrve_ctx *ctx, unsigned w, unsigned h, unsigned conn,
                       unsigned area, int diag)
{
    openrve_feature r={.op=OPENRVE_CCL,.width=w,.height=h,.params.ccl={conn,area,1}};
    sample a;
    open_sample(ctx,&a,r);
    uint8_t *binary=malloc(w*h);
    CHECK(binary);
    blocks(binary,w,h,diag);
    for (unsigned y=0;y<h;++y) memcpy(a.host[S]+y*pitch(w),binary+y*w,w);
    free(binary);
    openrve_region expected[254],actual[254];
    uint8_t *labels=malloc(w*h);
    CHECK(labels);
    unsigned t=area;
    int n=ref_regions(input(&a,S),conn,&t,1,labels,expected,254);
    CHECK(n>=0);
    for (int async=0;async<2;++async) {
        int m=async?0x58:0xa7;
        fill(&a,m);
        run(ctx,&a.r,async);
        size_t count=0;
        uint32_t threshold=0;
        int rc=openrve_regions_read(a.r.dst,actual,254,&count,&threshold);
        inspect(&a,m);
        unsigned bad=rc || n!=(int)count || t!=threshold;
        uint8_t lut[256]={0};
        for (size_t i=0;i<count;++i) {
            openrve_region b=actual[i];
            int found=0;
            for (int j=0;j<n;++j) {
                openrve_region e=expected[j];
                if (b.area==e.area && b.left==e.left && b.right==e.right &&
                    b.top==e.top && b.bottom==e.bottom) {
                    lut[b.label]=e.label;
                    found=1;
                }
            }
            bad+=!found;
        }
        uint8_t *map=view(&a,S);
        unsigned errors=0;
        for (size_t i=0;i<w*h;++i) {
            unsigned id=map[i/w*pitch(w)+i%w];
            if (lut[id]!=labels[i] || (id && !lut[id])) {
                if (!errors) printf(" mismatch=%zu:%u/%u",i,id,labels[i]);
                ++errors;
            }
        }
        printf(" CCL %ux%u conn=%u min=%u async=%d table=%d count=%zu/%d thr=%u bad=%u map=%u\n",
               w,h,conn,area,async,rc,count,n,threshold,bad,errors);
        compared+=w*h;
        different+=errors;
        failed+=bad;
        end(&a);
        ++jobs;
    }
    free(labels);
    close_sample(&a);
}


static uint32_t get32(const uint8_t *p)
{
    uint32_t v;
    memcpy(&v,p,4);
    return v;
}

static unsigned decode(uint8_t *p, openrve_corner *out, unsigned n)
{
    for (unsigned i=0;i<n;++i) {
        uint32_t v=get32(p+4*i);
        CHECK((v>>30)==0);
        out[i]=(openrve_corner){v&2047,(v>>11)&2047,(uint8_t)(v>>22)};
    }
    return n;
}

static void st_pair(openrve_ctx *ctx, unsigned w, unsigned h, int pattern,
                    unsigned quality, unsigned limit, unsigned distance)
{
    unsigned n=w*h;
    sample a,b;
    openrve_feature r={.op=OPENRVE_ST_CANDIDATES,.width=w,.height=h,
                       .params.st={quality,limit,distance}};
    open_sample(ctx,&a,r);
    if (pattern==2) noise(&a,85431);
    else if (!pattern) memset(a.host[S],0,n);
    else blocks(a.host[S],w,h,pattern==3);
    openrve_corner *cpu=calloc(n,sizeof(*cpu)),*raw=calloc(n,sizeof(*raw));
    CHECK(cpu && raw);
    size_t candidates=ref_candidates(input(&a,S),quality,cpu);
    CHECK(candidates<=n);
    fill(&a,0xa7);
    run(ctx,&a.r,0);
    inspect(&a,0xa7);
    uint8_t *tab=view(&a,D);
    unsigned count=get32(tab+a.size[D]-16);
    CHECK(count<=n);
    unsigned last=a.size[D]-16;
    while (last && tab[last-1]==0xa7) --last;
    decode(tab,raw,count);
    uint8_t *mask=calloc(n,1);
    CHECK(mask);
    for (unsigned i=0;i<candidates;++i) mask[cpu[i].y*w+cpu[i].x]=1;
    unsigned hits=0;
    for (unsigned i=0;i<count;++i) {
        CHECK(raw[i].x<w && raw[i].y<h);
        unsigned k=raw[i].y*w+raw[i].x;
        hits+=mask[k];
        mask[k]=0;
    }
    free(mask);
    if (getenv("OPENRVE_DIAG") && pattern==2 && w<=128) {
        printf("map ");
        for (unsigned i=0;i<2*n;++i) printf("%02x",tab[i]);
        puts("");
        printf("pts ");
        for (unsigned i=0;i<count;++i) printf("%u,%u,%u ",raw[i].x,raw[i].y,raw[i].score);
        puts("");
    }
    size_t nr=ref_select(raw,count,limit,distance);
    memcpy(a.host[D],tab,a.size[D]);
    end(&a);
    size_t cpu_n=ref_select(cpu,candidates,limit,distance);
    r.op=OPENRVE_ST_CORNER;
    open_sample(ctx,&b,r);
    memcpy(b.host[S],a.host[S],n);
    memcpy(b.host[B],a.host[D],a.size[D]);
    fill(&b,0x58);
    /* Keep the original source and opaque candidates resident for select. */
    openrve_feature sel=b.r;
    sel.src=a.r.src; sel.aux=a.r.dst;
    run(ctx,&sel,0);
    openrve_corner one[500],two[500];
    size_t c1,c2;
    OK(openrve_corners_read(sel.dst,one,500,&c1));
    inspect(&b,0x58);
    end(&b);
    inspect(&a,0xa7);
    CHECK(!memcmp(a.host[D],view(&a,D),a.size[D]));
    end(&a);
    close_sample(&b);
    r.op=OPENRVE_ST_SORTED;
    open_sample(ctx,&b,r);
    memcpy(b.host[S],a.host[S],n);
    fill(&b,0x58);
    run(ctx,&b.r,0);
    OK(openrve_corners_read(b.r.dst,two,500,&c2));
    inspect(&b,0x58);
    unsigned peak=b.size[T];
    while (peak && view(&b,T)[peak-1]==0x58) --peak;
    end(&b);
    unsigned pair=c1!=c2, selected=0, inversions=0, spacing=0, rank=0;
    for (unsigned i=0;i<nr && i<c1;++i)
        if (one[i].x!=raw[i].x || one[i].y!=raw[i].y || one[i].score!=raw[i].score) ++rank;
    for (unsigned i=0;i<c1;++i) {
        openrve_corner p=one[i];
        CHECK(p.x<w && p.y<h);
        if (i>=c2 || p.x!=two[i].x || p.y!=two[i].y || p.score!=two[i].score) ++pair;
        if (i && p.score>one[i-1].score) ++inversions;
        for (unsigned j=0;j<cpu_n;++j)
            if (cpu[j].x==p.x && cpu[j].y==p.y) ++selected;
        for (unsigned j=0;j<i;++j) {
            int dx=p.x-one[j].x,dy=p.y-one[j].y;
            if ((unsigned)(dx*dx+dy*dy)<distance*distance) ++spacing;
        }
    }
    printf("rank=%u/%zu ST %ux%u p=%d q=%u l=%u d=%u candidates=%u/%zu hits=%u selected=%zu/%zu hits=%u"
           " sorted=%zu pair=%u inversions=%u close=%u last=%u/%u",rank,nr,w,h,pattern,quality,
           limit,distance,count,candidates,hits,c1,cpu_n,selected,c2,pair,inversions,spacing,last,peak);
    for (unsigned j=0;j<3 && j<c1;++j)
        printf(" (%u,%u,%u)",one[j].x,one[j].y,one[j].score);
    puts("");
    if (pair || c1>limit || c2>limit || rank || nr!=c1 || spacing || inversions) ++failed;
    if (pattern!=2 && (hits!=count || hits!=candidates || selected!=c1 || selected!=cpu_n))
        ++failed;
    jobs+=3;
    close_sample(&a);
    close_sample(&b);
    free(cpu);
    free(raw);
}

static void corners(openrve_ctx *ctx)
{
    st_pair(ctx,64,48,1,18,50,5);
    st_pair(ctx,64,48,2,18,50,5);
    st_pair(ctx,64,48,2,96,50,5);
    st_pair(ctx,64,48,0,18,50,5);
    st_pair(ctx,64,48,3,18,50,5);
    st_pair(ctx,320,240,1,18,500,5);
    st_pair(ctx,640,400,1,18,500,5);
    st_pair(ctx,640,400,1,18,500,7);
    st_pair(ctx,640,400,1,18,500,8);
    st_pair(ctx,640,400,2,18,500,5);
    st_pair(ctx,640,400,2,96,200,10);
    st_pair(ctx,640,400,2,192,50,15);
}

static openrve_gmm_params model(unsigned channels)
{
    return (openrve_gmm_params){channels,3,1,1,16,4,1016,4,712,225,200,512,9,16};
}

static void learn(openrve_ctx *ctx, unsigned w, unsigned h, unsigned channels, int frames)
{
    openrve_feature r={.op=OPENRVE_GMM,.width=w,.height=h,.params.gmm=model(channels)};
    sample a;
    open_sample(ctx,&a,r);
    size_t n=w*h, bank=(a.size[T]-16)/2;
    memset(a.host[B],0,a.size[B]);
    memset(a.host[S],48,a.size[S]);
    fill(&a,0xa7);
    memset(a.host[T],0,a.size[T]);
    unsigned active=0;
    for (int f=0;f<frames;++f) {
        int switched=f>=3 && f<frames-2;
        a.r.params.gmm.reset=!f || f==frames-1;
        uint8_t level=switched?(f>=5?112:192):48;
        memset(a.host[S],level,a.size[S]);
        if (channels==3)
            for (unsigned y=0;y<h;++y) for (unsigned x=0;x<w;++x) {
                unsigned i=y*pitch(w*3)+x*3;
                a.host[S][i+1]=level+9;
                a.host[S][i+2]=level+23;
            }
        transfer(&a,S,1);
        /* Poison only the inactive model bank, including on reset. */
        unsigned dest=a.r.params.gmm.reset ? 1 : 1-active;
        unsigned prev=1-dest;
        void *dst;
        OK(openrve_buf_begin(a.pool,a.at[T]+bank*dest,bank,&dst));
        memset(dst,0xa7,bank);
        OK(openrve_buf_end(a.pool,a.at[T]+bank*dest,bank));
        run(ctx,&a.r,0);
        inspect(&a,0xa7);
        uint8_t *p=view(&a,T), *fg=view(&a,D), *bg=view(&a,E), *info=view(&a,B);
        unsigned count=get32(p+2*bank);
        active=get32(p+2*bank+4);
        CHECK(active==dest);
        CHECK(!memcmp(a.host[T]+bank*prev,p+bank*prev,bank));
        memcpy(a.host[T]+bank*active,p+bank*active,bank);
        unsigned nonuniform=0, foreground=0;
        for (unsigned y=0;y<h;++y) for (unsigned x=0;x<w;++x) {
            unsigned i=y*pitch(w)+x;
            nonuniform+=fg[i]!=fg[0] || info[y*w+x]!=info[0] ||
                        memcmp(bg+y*pitch(channels*w)+x*channels,bg,channels)!=0;
            foreground+=fg[i]==255;
        }
        unsigned last_tag=a.size[B];
        while (last_tag && !info[last_tag-1]) --last_tag;
        if (w%16 && !f) printf("match last=%u size=%zu pixels=%zu\n",last_tag,a.size[B],n);
        unsigned last=bank;
        while (last && p[active*bank+last-1]==0xa7) --last;
        printf("GMM %ux%u ch=%u f=%d in=%u bank=%u models=%u last=%u fg=%u bg=%u tag=%02x"
               " inconsistent=%u first=%08x\n",w,h,channels,f,level,active,count,last,foreground,
               bg[0],info[0],nonuniform,get32(p+active*bank));
        /* Three constant levels more than a match radius apart. Before the
         * background has adapted, new levels remain foreground. */
        unsigned modes=f==frames-1 || f<3 ? 1 : f<5 ? 2 : 3;
        unsigned truth=(!f || switched || f==frames-1)?255:0;
        for (unsigned y=0;y<h;++y) for (unsigned x=0;x<w;++x) {
            different+=fg[y*pitch(w)+x]!=truth;
            for (unsigned j=0;j<channels;++j)
                different+=bg[y*pitch(w*channels)+x*channels+j]!=(j==0?48:j==1?57:71);
        }
        compared+=n*(1+channels);
        if (nonuniform || count!=n*modes || last!=pitch(count*(channels==1 ? 4u : 7u))) ++failed;
        end(&a);
        ++jobs;
    }
    close_sample(&a);
}

static void transition(openrve_ctx *ctx)
{
    const unsigned w=64,h=48,n=w*h;
    openrve_feature r={.op=OPENRVE_GMM,.width=w,.height=h,.params.gmm=model(1)};
    sample a;
    open_sample(ctx,&a,r);
    memset(a.host[B],0,a.size[B]);
    memset(a.host[S],48,n);
    fill(&a,0xa7);
    int fg=-1, bg=-1;
    for (unsigned f=0;f<=300;++f) {
        if (f==3) {
            for (unsigned y=0;y<h;++y) memset(a.host[S]+w*y,192,w/2);
            transfer(&a,S,1);
        }
        run(ctx,&a.r,0);
        inspect(&a,0xa7);
        unsigned cur=view(&a,D)[0], val=view(&a,E)[0], bad=0;
        for (unsigned j=0;j<n;++j) {
            int left=j%w<w/2;
            bad+=view(&a,D)[j]!=(left?cur:(f?0:255)) || view(&a,E)[j]!=(left?val:48);
        }
        if (fg!=(int)cur || bg!=(int)val || f==300 || bad)
            printf("transition f=%u fg=%u bg=%u models=%u inconsistent=%u\n",f,cur,val,
                   get32(view(&a,T)+a.size[T]-16),bad);
        failed+=bad;
        if ((f==3 && cur!=255) || (f==300 && (cur!=0 || val<=48))) ++failed;
        fg=cur;
        bg=val;
        end(&a);
        a.r.params.gmm.reset=0;
        ++jobs;
    }
    close_sample(&a);
}

static void mixture(openrve_ctx *ctx)
{
    transition(ctx);
    learn(ctx,64,48,1,12);
    learn(ctx,64,48,3,10);
    learn(ctx,640,400,1,10);
    learn(ctx,640,400,3,10);
}


/* Phase 1 and Phase 3 exchange their image views directly. */
static void pipeline(openrve_ctx *ctx)
{
    enum { w=640,h=400,n=w*h };
    sample a;
    openrve_feature r={.op=OPENRVE_LBP,.width=w,.height=h,.params.lbp={OPENRVE_LBP_ABSOLUTE,15}};
    open_sample(ctx,&a,r);
    /* Use a separate 1 KiB table. The frame and intermediate share a pool. */
    openrve_buf *table;
    OK(openrve_buf_alloc(ctx,1024,&table));
    openrve_pixels hist={.op=OPENRVE_HIST,.width=w,.height=h,.src=a.r.dst,.dst={table,0,0}};
    for (unsigned i=0;i<24;++i) {
        uint32_t expected[256]={0};
        noise(&a,0xfe11+i);
        fill(&a,0xa7);
        run(ctx,&a.r,1);
        OK(openrve_pixels_run(ctx,&hist));
        scalar(&a);
        for (unsigned j=0;j<n;++j) ++expected[a.host[D][j]];
        void *out;
        OK(openrve_buf_begin(table,0,1024,&out));
        compare(out,(uint8_t *)expected,1024);
        OK(openrve_buf_end(table,0,1024));
        inspect(&a,0xa7);
        compare(view(&a,D),a.host[D],n);
        end(&a);
        jobs+=2;
    }
    openrve_buf_free(table);
    close_sample(&a);
    /* Phase 1 threshold writes directly to the relabelled CCL input. */
    r=(openrve_feature){.op=OPENRVE_CCL,.width=w,.height=h,.params.ccl={8,1,1}};
    open_sample(ctx,&a,r);
    openrve_buf *frame;
    OK(openrve_buf_alloc(ctx,n,&frame));
    openrve_pixels binary={.op=OPENRVE_THRESH,.width=w,.height=h,.src={frame,0,0},
                           .dst=a.r.src,.params.thresh={127,255,7,{0,255,255}}};
    for (unsigned i=0;i<12;++i) {
        fill(&a,0x58);
        uint8_t *p;
        void *out;
        OK(openrve_buf_begin(frame,0,n,&out));
        p=out;
        blocks(a.host[S],w,h,i%2);
        for (unsigned j=0;j<n;++j) p[j]=a.host[S][j] ? 128+i : 127-i;
        OK(openrve_buf_end(frame,0,n));
        OK(openrve_pixels_run(ctx,&binary));
        run(ctx,&a.r,1);
        openrve_region regions[254];
        size_t count;
        OK(openrve_regions_read(a.r.dst,regions,254,&count,NULL));
        CHECK(count==(i%2?1:160));
        inspect(&a,0x58);
        for (unsigned j=0;j<n;++j) different+=!!view(&a,S)[j]!=!!a.host[S][j];
        compared+=n;
        end(&a);
        jobs+=2;
    }
    openrve_buf_free(frame);
    close_sample(&a);
    puts("pipeline LBP -> Hist 24 frames, Thresh -> CCL 12 frames");
}

static int order_time(const void *p, const void *q)
{
    uint64_t a=*(const uint64_t *)p,b=*(const uint64_t *)q;
    return (a>b)-(a<b);
}

static void measure(openrve_ctx *ctx, openrve_feature_op op)
{
    enum { w=640,h=400,n=w*h,runs=31 };
    static const char *names[]={"LBP","SAD","NCC","CCL","STCandiCorner","STCorner","GMM","STCorner_Sorted"};
    openrve_feature r={.op=op,.width=w,.height=h,.params.st={18,500,5}};
    if (op==OPENRVE_SAD) {
        r.params.sad.block=8;
        r.params.sad.output=OPENRVE_SAD_BOTH;
        r.params.sad.depth=OPENRVE_U16;
        r.params.sad.threshold=5400;
        r.params.sad.low=0; r.params.sad.high=255;
    }
    if (op==OPENRVE_CCL) { r.params.ccl.connectivity=8; r.params.ccl.min_area=1; r.params.ccl.step=1; }
    if (op==OPENRVE_LBP) { r.params.lbp.mode=OPENRVE_LBP_ABSOLUTE; r.params.lbp.threshold=15; }
    if (op==OPENRVE_GMM) r.params.gmm=model(1);
    sample a;
    open_sample(ctx,&a,r);
    unsigned seed=67324;
    if (op<=OPENRVE_NCC) noise(&a,seed);
    else if (op==OPENRVE_GMM) {
        memset(a.host[S],48,n);
        memset(a.host[B],0,a.size[B]);
    } else blocks(a.host[S],w,h,0);
    openrve_corner *points=NULL,*original=NULL;
    size_t count=0,initial=0;
    if (op==OPENRVE_ST_CORNER || op==OPENRVE_ST_CANDIDATES || op==OPENRVE_ST_SORTED) {
        points=calloc(n,sizeof(*points));
        CHECK(points);
        if (op==OPENRVE_ST_CORNER) {
            openrve_feature c=a.r;
            c.op=OPENRVE_ST_CANDIDATES;
            c.dst=c.aux;
            transfer(&a,S,1);
            run(ctx,&c,0);
            transfer(&a,B,0);
            initial=get32(a.host[B]+a.size[B]-16);
            CHECK(initial>0 && initial<=n);
            original=calloc(initial,sizeof(*original));
            CHECK(original);
            decode(a.host[B],original,initial);
        }
    }
    ref_gaussian *models=op==OPENRVE_GMM?calloc(n*3,sizeof(*models)):NULL;
    CHECK(op!=OPENRVE_GMM || models);
    openrve_region regions[254];
    uint8_t *labels=malloc(n),*out=malloc(n);
    CHECK(labels && out);
    uint64_t times[3][runs];
    fill(&a,0xa7);
    for (int repeat=0;repeat<runs+3;++repeat) {
        for (int j=0;j<3;++j) {
            int path=(repeat+j)%3;
            if (path==1 && op==OPENRVE_CCL) transfer(&a,S,1);
            if (path==0 && original) memcpy(points,original,initial*sizeof(*points));
            uint64_t t=now_ns();
            if (path==0) {
                if (op<=OPENRVE_NCC) scalar(&a);
                else if (op==OPENRVE_CCL) {
                    unsigned threshold=1;
                    count=ref_regions(input(&a,S),8,&threshold,1,labels,regions,254);
                } else if (op==OPENRVE_GMM) {
                    for (unsigned i=0;i<n;++i)
                        ref_gmm(&r.params.gmm,models+3*i,a.host[S]+i,labels+i,out+i);
                    r.params.gmm.reset=0;
                } else {
                    count=original ? initial : ref_candidates(input(&a,S),18,points);
                    CHECK(count<=n);
                    if (op!=OPENRVE_ST_CANDIDATES) count=ref_select(points,count,500,5);
                }
            } else {
                if (path==2) {
                    transfer(&a,S,1);
                    if (op!=OPENRVE_GMM) transfer(&a,B,1);
                }
                OK(openrve_feature_run(ctx,&a.r));
                if (op==OPENRVE_GMM) a.r.params.gmm.reset=0;
                if (path==2) {
                    transfer(&a,D,0);
                    transfer(&a,E,0);
                    if (op==OPENRVE_GMM) transfer(&a,B,0);
                    if (op==OPENRVE_CCL) {
                        void *p;
                        OK(openrve_buf_begin(a.pool,a.at[S],n,&p));
                        memcpy(out,p,n);
                        OK(openrve_buf_end(a.pool,a.at[S],n));
                    }
                }
            }
            uint64_t elapsed=now_ns()-t;
            if (repeat>=3) times[path][repeat-3]=elapsed;
        }
    }
    inspect(&a,0xa7);
    if (op<=OPENRVE_NCC) {
        scalar(&a);
        for (int i=D;i<=E;++i) if (a.size[i]) compare(view(&a,i),a.host[i],a.size[i]);
    } else if (op==OPENRVE_GMM) {
        compare(view(&a,D),labels,n);
        compare(view(&a,E),out,n);
    } else if (op==OPENRVE_CCL) {
        CHECK(count==160 && view(&a,D)[5]==count);
        for (unsigned j=0;j<n;++j) different+=!!view(&a,S)[j]!=!!labels[j];
        compared+=n;
    } else {
        CHECK(count==get32(view(&a,D)+a.size[D]-16));
        for (unsigned i=0;i<count;++i) {
            uint32_t v=get32(view(&a,D)+4*i);
            CHECK(points[i].x==(v&2047) && points[i].y==((v>>11)&2047) && points[i].score==(v>>22));
        }
    }
    end(&a);
    jobs+=2*(runs+3)+(op==OPENRVE_ST_CORNER);
    printf("bench %s 640x400 median/p95_us",names[op]);
    for (int i=0;i<3;++i) {
        qsort(times[i],runs,sizeof(uint64_t),order_time);
        printf(" %.1f/%.1f",times[i][15]/1000.,times[i][29]/1000.);
    }
    printf(" speedup=%.2f/%.2f\n",(double)times[0][15]/times[1][15],(double)times[0][15]/times[2][15]);
    free(labels);
    free(out);
    free(models);
    free(points);
    free(original);
    close_sample(&a);
}

int features(openrve_ctx *ctx, const char *mode)
{
    if (!strcmp(mode,"local")) local_ops(ctx);
    else if (!strcmp(mode,"ccl")) {
        for (unsigned k=4;k<=8;k*=2) {
            components(ctx,64,48,k,1,1);
            components(ctx,65,49,k,1,1);
            components(ctx,64,48,k,64,1);
            components(ctx,640,400,k,1,0);
        }
    } else if (!strcmp(mode,"st")) corners(ctx);
    else if (!strcmp(mode,"gmm")) mixture(ctx);
    else if (!strcmp(mode,"odd")) {
        learn(ctx,65,49,1,10);
        learn(ctx,65,49,3,10);
    } else if (!strcmp(mode,"pipe")) pipeline(ctx);
    else if (!strcmp(mode,"bench")) {
        for (int op=0;op<=OPENRVE_ST_SORTED;++op) measure(ctx,(openrve_feature_op)op);
    } else return 2;
    printf("summary %s jobs=%u sync_file=%u immediate=%u retry=%u bytes=%" PRIu64
           " differences=%" PRIu64 " checks_failed=%u\n",mode,jobs,polls+ready,ready,polls,
           compared,different,failed);
    return different || failed;
}
