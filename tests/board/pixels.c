// SPDX-License-Identifier: MIT
#include "board.h"
#include "../check.h"
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

enum { PAD=4096, BLOCK=1024*1024, ROUNDS=101 };
static uint8_t a[BLOCK],b[BLOCK],expected[BLOCK],actual[BLOCK],sync_copy[BLOCK];
static openrve_buf *buffers[3];
static openrve_pixels r;
static unsigned errors,completed,polls,immediate;
static openrve_ctx *device;
static int constant=-1;

static void transfer(unsigned index,uint8_t *p,int download)
{
    void *map;
    OK(openrve_buf_begin(buffers[index],0,BLOCK,&map));
    if (download) memcpy(p,map,BLOCK);
    else memcpy(map,p,BLOCK);
    OK(openrve_buf_end(buffers[index],0,BLOCK));
}

/* Separate ordinary cached arrays, no DMA access. Keep row loops simple so
 * the compiler can vectorize the byte and arithmetic operations. */
static void reference(const openrve_pixels *q,const uint8_t *restrict src,
                      const uint8_t *restrict aux,uint8_t *restrict dst)
{
    const openrve_dma_options *dm=&q->params.dma;
    const openrve_threshold *t=&q->params.thresh;
    unsigned w=q->width,h=q->height;
    if (q->op==OPENRVE_HIST) {
        uint32_t bins[256]={0};
        for (unsigned y=0;y<h;++y)
            for (unsigned x=0;x<w;++x) ++bins[src[y*q->src.stride+x]];
        memcpy(dst,bins,sizeof bins);
        return;
    }
    if (q->op==OPENRVE_DMA && dm->mode==OPENRVE_EXTRACT) h/=dm->row_step;
    for (unsigned y=0;y<h;++y) {
        const uint8_t *u=src+y*q->src.stride,*v=aux+y*q->aux.stride;
        uint8_t *d=dst+y*q->dst.stride;
        switch (q->op) {
        case OPENRVE_DMA:
            if (dm->mode==OPENRVE_COPY) memcpy(d,u,w);
            else if (dm->mode==OPENRVE_EXTRACT) {
                u=src+y*dm->row_step*q->src.stride;
                for (unsigned j=0;j<w/dm->segment;++j)
                    memcpy(d+j*dm->take,u+j*dm->segment,dm->take);
            } else {
                unsigned k=dm->mode==OPENRVE_FILL3 ? 3 : 8;
                for (unsigned x=0;x<w;++x) d[x]=(uint8_t)(dm->pattern>>(8*(x%k)));
            }
            break;
        case OPENRVE_MAP:
            if (q->params.map==OPENRVE_MAP_U8) {
                for (unsigned x=0;x<w;++x) d[x]=aux[u[x]];
            } else {
                for (unsigned x=0;x<w;++x) memcpy(d+2*x,aux+2*u[x],2);
            }
            break;
        case OPENRVE_THRESH:
            for (unsigned x=0;x<w;++x) {
                unsigned z=u[x],k=z<=t->low ? 0 : z<=t->high ? 1 : 2;
                d[x]=(t->replace & (1u<<k)) ? t->value[k] : z;
            }
            break;
        case OPENRVE_ADD:
            for (unsigned x=0;x<w;++x) {
                unsigned z=(u[x]*q->params.add.a+v[x]*q->params.add.b)>>16;
                d[x]=(uint8_t)z;
            }
            break;
        case OPENRVE_SUB:
            if (q->params.sub==OPENRVE_ABSDIFF)
                for (unsigned x=0;x<w;++x) d[x]=(uint8_t)abs(u[x]-v[x]);
            else for (unsigned x=0;x<w;++x) {
                int z=u[x]-v[x];
                d[x]=(uint8_t)(z>=0 ? z/2 : -((1-z)/2));
            }
            break;
        case OPENRVE_AND: for (unsigned x=0;x<w;++x) d[x]=u[x]&v[x]; break;
        case OPENRVE_OR:  for (unsigned x=0;x<w;++x) d[x]=u[x]|v[x]; break;
        case OPENRVE_XOR: for (unsigned x=0;x<w;++x) d[x]=u[x]^v[x]; break;
        case OPENRVE_HIST: break;
        }
    }
}

static void setup(openrve_pixel_op op,unsigned w,unsigned h,int padded)
{
    unsigned pitch=(w+15)&~15u;
    r=(openrve_pixels){.op=op,.width=w,.height=h,
        .src={buffers[0],PAD,pitch+16*padded},.aux={buffers[1],PAD,pitch+32*padded},
        .dst={buffers[2],PAD,pitch+48*padded}};
    if (op==OPENRVE_MAP) r.aux.stride=0;
    if (op==OPENRVE_HIST) r.dst.stride=0;
}

static void prepare(int bench)
{
    memset(a,0xc3,BLOCK);memset(b,0x3c,BLOCK);
    memset(expected,0xa7,BLOCK);
    unsigned seed=763;
    for (unsigned y=0;y<r.height;++y) for (unsigned x=0;x<r.width;++x) {
        seed=seed*1664525u+1013904223u;
        unsigned value=bench ? seed>>24 : r.op==OPENRVE_HIST ? (x*y+19)%256 :
                       r.op==OPENRVE_THRESH || r.op>=OPENRVE_ADD ? x%256 : (x*17+y*35)%256;
        a[PAD+y*r.src.stride+x]=constant<0 ? (uint8_t)value : (uint8_t)constant;
        if (r.aux.stride) b[PAD+y*r.aux.stride+x]=(uint8_t)(bench ? seed>>8 : y);
    }
    if (r.op==OPENRVE_MAP) {
        for (unsigned j=0;j<512;++j) b[PAD+j]=(uint8_t)(j*37+j/9+11);
        if (r.width==640 && r.params.map) {
            const uint16_t limits[]={0,1,32767,32768,65534,65535};
            memcpy(b+PAD,limits,sizeof limits);
        }
    }
    transfer(0,a,0); transfer(1,b,0);
}

static void submit(int async)
{
    if (!async) { OK(openrve_pixels_run(device,&r)); return; }
    openrve_fence *f;
    OK(openrve_pixels_submit(device,&r,&f));
    identify_fence(openrve_fence_fd(f));
    int rc=openrve_fence_wait(f,0);
    if (rc==-ETIMEDOUT) {
        ++polls;
        OK(openrve_fence_wait(f,2000));
    } else { OK(rc); ++immediate; }
    OK(openrve_fence_destroy(f));
}

static void arithmetic_diagnostics(void)
{
    unsigned count[6]={0};
    for (unsigned y=0;y<256;++y) for (unsigned x=0;x<256;++x) {
        unsigned out=actual[PAD+y*r.dst.stride+x];
        if (r.op==OPENRVE_ADD) {
            unsigned z=x*r.params.add.a+y*r.params.add.b;
            unsigned alt[]={z/65536,(z+32768)/65536,(z+32767)/65536,
                z/65535,(z+32767)/65535,(z+65535)/65536};
            for (int k=0;k<6;++k) count[k]+=out!=(alt[k]>255 ? 255 : alt[k]);
        } else {
            int z=(int)x-(int)y;
            int alt[]={(z+256)/2-128,z/2,(z+257)/2-128,(z+(z>0?1:-1))/2,
                       abs(z),abs(z)/2};
            for (int k=0;k<6;++k) count[k]+=out!=(uint8_t)alt[k];
        }
    }
    printf("alternatives %u %u %u %u %u %u\n",count[0],count[1],count[2],count[3],count[4],count[5]);
}

static void check(const char *name,int async)
{
    unsigned rows=r.height,bytes=r.width,stride=r.dst.stride;
    if (r.op==OPENRVE_DMA && r.params.dma.mode==OPENRVE_EXTRACT) {
        rows/=r.params.dma.row_step; bytes=bytes/r.params.dma.segment*r.params.dma.take;
    }
    if (r.op==OPENRVE_HIST) { rows=1; bytes=stride=1024; }
    if (r.op==OPENRVE_MAP && r.params.map) bytes*=2;
    if (PAD+rows*stride+PAD>BLOCK) exit(2);
    printf("start %s %s\n",name,async ? "async":"sync");
    prepare(0);
    transfer(2,expected,0);
    reference(&r,a+PAD,b+PAD,expected+PAD);
    submit(async);
    transfer(2,actual,1);
    unsigned bad=0,pad=0,guards=0,first=0;
    for (unsigned i=0;i<BLOCK;++i) if (actual[i]!=expected[i]) {
        if (i<PAD || i>=PAD+rows*stride) ++guards;
        else if ((i-PAD)%stride>=bytes) ++pad;
        else { if (!bad) first=i; ++bad; }
    }
    int pair=async && memcmp(actual,sync_copy,BLOCK)!=0;
    if (!async) memcpy(sync_copy,actual,BLOCK);
    printf("case %s %s bytes=%u bad=%u padding=%u guard=%u pair=%d",name,
           async?"async":"sync",rows*bytes,bad,pad,guards,pair);
    if (bad) printf(" xy=%u,%u ref=%02x got=%02x", (first-PAD)%stride,(first-PAD)/stride,
                    expected[first],actual[first]);
    puts("");
    if (r.op==OPENRVE_MAP && r.params.map==OPENRVE_MAP_U16) {
        unsigned u8=0, untouched=0;
        for (unsigned y=0;y<rows;++y) {
            uint8_t *row=actual+PAD+y*stride;
            for (unsigned x=0;x<r.width;++x)
                u8+=row[x]!=b[PAD+a[PAD+y*r.src.stride+x]];
            for (unsigned x=r.width;x<bytes;++x) untouched+=row[x]!=0xa7;
        }
        printf("map16 vs U8 bad=%u second_half_changed=%u\n",u8,untouched);
    }
    if (r.op==OPENRVE_ADD) {
        unsigned wrap=0;
        for (unsigned y=0;y<256;++y) for (unsigned x=0;x<256;++x)
            wrap+=actual[PAD+y*stride+x]!=(uint8_t)((x*r.params.add.a+y*r.params.add.b)>>16);
        printf("add vs wrap bad=%u\n",wrap);
    }
    if (bad && !async) {
        for (unsigned row=0;row<(rows>1?2:1);++row) {
            printf("row%u ",row);
            for (unsigned i=0;i<32;++i) printf("%02x",actual[PAD+row*stride+i]);
            puts("");
        }
    }
    if (!async && (r.op==OPENRVE_ADD || r.op==OPENRVE_SUB)) arithmetic_diagnostics();
    transfer(0,actual,1);transfer(1,expected,1);
    if (memcmp(a,actual,BLOCK) || memcmp(b,expected,BLOCK) || guards) {
        fprintf(stderr,"source or guard changed: %s\n",name);exit(3);
    }
    errors+=!!(bad||pair||pad);
    ++completed;
}

static int compare_time(const void *a0,const void *b0)
{
    uint64_t av=*(const uint64_t *)a0,bv=*(const uint64_t *)b0;
    return (av>bv)-(av<bv);
}

static void stage(unsigned index,uint8_t *data,unsigned bytes,int download)
{
    void *map;
    OK(openrve_buf_begin(buffers[index],PAD,bytes,&map));
    if (download) memcpy(data+PAD,map,bytes);
    else memcpy(map,data+PAD,bytes);
    OK(openrve_buf_end(buffers[index],PAD,bytes));
}

static void benchmark(const char *name)
{
    uint64_t cpu[ROUNDS],hw[ROUNDS];
    prepare(1);
    transfer(2,expected,0);
    for (unsigned i=0;i<ROUNDS+8;++i) for (unsigned j=0;j<2;++j) {
        int acc=(i+j)%2;
        uint64_t t=now_ns();
        if (acc) submit(0);
        else reference(&r,a+PAD,b+PAD,expected+PAD);
        t=now_ns()-t;
        if (i>=8) (acc ? hw : cpu)[i-8]=t;
    }
    transfer(2,actual,1);
    qsort(cpu,ROUNDS,sizeof *cpu,compare_time);qsort(hw,ROUNDS,sizeof *hw,compare_time);
    unsigned bad=0;
    for (unsigned i=0;i<BLOCK;++i) bad+=actual[i]!=expected[i];
    printf("bench %s n=%d cpu_ns=%llu,%llu rve_ns=%llu,%llu bad=%u\n",name,ROUNDS,
        (unsigned long long)cpu[50],(unsigned long long)cpu[95],
        (unsigned long long)hw[50],(unsigned long long)hw[95],bad);
    errors+=!!bad;
    unsigned n=r.width*r.height;
    unsigned out=r.op==OPENRVE_HIST ? 1024 : n;
    for (unsigned i=0;i<ROUNDS+8;++i) {
        uint64_t start=now_ns();
        stage(0,a,n,0);
        if (r.op==OPENRVE_MAP) stage(1,b,256,0);
        if (r.op>=OPENRVE_ADD) stage(1,b,n,0);
        submit(0);
        stage(2,actual,out,1);
        if (i>=8) hw[i-8]=now_ns()-start;
    }
    qsort(hw,ROUNDS,sizeof *hw,compare_time);
    bad=0;
    for (unsigned i=0;i<out;++i) bad+=actual[PAD+i]!=expected[PAD+i];
    printf("staged %s n=%d ns=%llu,%llu bad=%u\n",name,ROUNDS,
           (unsigned long long)hw[50],(unsigned long long)hw[95],bad);
    errors+=!!bad;
}

static void pair(const char *name,int async)
{
    check(name,0);
    if (async) check(name,1);
}

/* The kernel may use a dedicated dma-buf filesystem or an anonymous inode.
 * Verify exporter, size, shared storage and both close orders. */
static void export_test(void)
{
    setup(OPENRVE_DMA,640,400,0);
    prepare(0);
    int fd=openrve_buf_export_fd(buffers[0]);
    CHECK(fd>=0 && fcntl(fd,F_GETFD)==FD_CLOEXEC);
    char path[64],link[128],line[160],exporter[96]="";
    snprintf(path,sizeof path,"/proc/self/fd/%d",fd);
    ssize_t n=readlink(path,link,sizeof link-1);
    CHECK(n>0 && (size_t)n<sizeof link-1);
    link[n]=0;
    snprintf(path,sizeof path,"/proc/self/fdinfo/%d",fd);
    FILE *fp=fopen(path,"r");
    CHECK(fp);
    while (fgets(line,sizeof line,fp))
        if (sscanf(line,"exp_name: %95s",exporter)==1) break;
    CHECK(!fclose(fp));
    struct stat st;
    CHECK(!fstat(fd,&st) && st.st_size==BLOCK && lseek(fd,0,SEEK_END)==BLOCK);
    CHECK(strstr(link,"dmabuf") || strstr(link,"dma_buf") || exporter[0]);
    printf("export link=%s exporter=%s bytes=%u CLOEXEC=1\n",link,exporter,BLOCK);
    void *alias=mmap(NULL,BLOCK,PROT_READ,MAP_SHARED,fd,0);
    CHECK(alias!=MAP_FAILED);
    transfer(0,a,0);
    void *map;
    OK(openrve_buf_begin(buffers[0],0,BLOCK,&map));
    CHECK(!memcmp(alias,a,BLOCK));
    OK(openrve_buf_end(buffers[0],0,BLOCK));
    CHECK(!munmap(alias,BLOCK) && !close(fd));

    /* Refill through the original handle after closing the duplicate. */
    constant=73;
    pair("post-export",1);
    fd=openrve_buf_export_fd(buffers[0]);
    CHECK(fd>=0);
    struct stat second;
    CHECK(!fstat(fd,&second) && st.st_dev==second.st_dev && st.st_ino==second.st_ino);
    openrve_buf_free(buffers[0]);
    buffers[0]=NULL;
    CHECK(lseek(fd,0,SEEK_END)==BLOCK && !close(fd));
    puts("export shared mapping and both close orders passed");
}

/* A fresh intermediate has never had a CPU access. Check it only after
 * Hist consumes it so a diagnostic read cannot hide a coherency error. */
static int fresh(void)
{
    enum { W=256,H=64,N=W*H,T=2*N+1024,REPEATS=400 };
    for (unsigned i=0;i<REPEATS;++i) {
        openrve_buf *pool;
        OK(openrve_buf_alloc(device,T,&pool));
        void *p;
        OK(openrve_buf_begin(pool,0,N,&p));
        for (unsigned j=0;j<N;++j) ((uint8_t *)p)[j]=(uint8_t)j;
        OK(openrve_buf_end(pool,0,N));
        r=(openrve_pixels){.op=OPENRVE_THRESH,.width=W,.height=H,
            .src={pool,0,W},.dst={pool,N,W},.params.thresh={127,255,7,{0,255,255}}};
        submit(0);
        r=(openrve_pixels){.op=OPENRVE_HIST,.width=W,.height=H,
            .src={pool,N,W},.dst={pool,2*N,0}};
        submit(i%2);
        OK(openrve_buf_begin(pool,0,T,&p));
        const uint8_t *pixels=p;
        const uint32_t *bins=(const uint32_t *)(pixels+2*N);
        unsigned bad=0;
        for (unsigned j=0;j<N;++j) {
            bad+=pixels[j]!=(uint8_t)j;
            bad+=pixels[N+j]!=((uint8_t)j>127 ? 255 : 0);
        }
        for (unsigned j=0;j<256;++j)
            bad+=bins[j]!=((j==0 || j==255) ? N/2u : 0);
        OK(openrve_buf_end(pool,0,T));
        openrve_buf_free(pool);
        errors+=!!bad;
    }
    printf("fresh allocations=%u sync=%u async=%u failed=%u\n",
           REPEATS,REPEATS/2,REPEATS/2,errors);
    return errors ? 1 : 0;
}

int pixels(openrve_ctx *ctx,const char *mode)
{
    device=ctx;
    if (!strcmp(mode,"fresh")) return fresh();
    for (unsigned i=0;i<3;++i) OK(openrve_buf_alloc(ctx,BLOCK,&buffers[i]));
    const char *names[]={"copy","hist","map8","thresh","add","abs","and","or","xor"};
    if (!strcmp(mode,"export")) export_test();
    else if (!strcmp(mode,"bench")) {
        for (unsigned i=0;i<9;++i) {
            setup((openrve_pixel_op)i,640,400,0);
            if (i==OPENRVE_ADD) r.params.add.a=r.params.add.b=32768;
            if (i==OPENRVE_THRESH) r.params.thresh=(openrve_threshold){57,181,7,{7,123,234}};
            benchmark(names[i]);
        }
    } else if (!strcmp(mode,"stress")) {
        setup(OPENRVE_THRESH,640,400,0);
        prepare(1);
        transfer(2,expected,0);
        for (unsigned i=0;i<100;++i) {
            r.params.thresh=(openrve_threshold){i,200-i,7,{i,150,255-i}};
            reference(&r,a+PAD,b+PAD,expected+PAD);
            submit(1);
            transfer(2,actual,1);
            errors+=!!memcmp(expected,actual,BLOCK);
            ++completed;
        }
    } else if (!strcmp(mode,"edge")) {
        setup(OPENRVE_THRESH,256,256,1);
        r.params.thresh=(openrve_threshold){127,127,7,{1,83,249}};
        pair("thresh-equal",1);
        r.params.thresh=(openrve_threshold){0,255,2,{1,83,249}};
        pair("thresh-extremes",1);
        setup(OPENRVE_MAP,640,400,0);
        r.dst.stride=1280;
        r.params.map=OPENRVE_MAP_U16;pair("mapU16-640",1);
        r.params.map=OPENRVE_MAP_S16;pair("mapS16-640",1);
        setup(OPENRVE_MAP,256,256,1);
        r.dst.stride=560;
        r.params.map=OPENRVE_MAP_U16; pair("mapU16",1);
        r.params.map=OPENRVE_MAP_S16; pair("mapS16",1);
        setup(OPENRVE_ADD,256,256,1);
        r.params.add.a=r.params.add.b=65535; pair("max",1);
        r.params.add.a=57345; r.params.add.b=45678; pair("high",1);
        setup(OPENRVE_HIST,640,400,0);
        constant=0;pair("hist-zero",1);
        constant=255;pair("hist-white",1);
        constant=-1;
        setup(OPENRVE_DMA,640,64,1);
        r.params.dma.mode=OPENRVE_FILL3;
        r.params.dma.pattern=0x5c74c3;
        pair("fill3-640",1);
        setup(OPENRVE_DMA,253,64,1);
        r.params.dma.mode=OPENRVE_FILL8;
        r.params.dma.pattern=UINT64_C(0x4ad0beefbd11f117);
        pair("fill8-253",1);
        r.params.dma.mode=OPENRVE_FILL3;
        r.params.dma.pattern=0x5c74c3;
        pair("fill3-253",1);
    } else if (!strcmp(mode,"smoke") || !strcmp(mode,"fence")) {
        setup(OPENRVE_DMA,640,400,0);
        pair("copy640",!strcmp(mode,"fence"));
    } else {
        int async=!strcmp(mode,"both");
        if (!async && strcmp(mode,"sync")) return 2;
        char label[40];
        setup(OPENRVE_DMA,256,256,1); pair("copy",async);
        const unsigned seg[]={2,3,4,8,16};
        for (unsigned j=0;j<5;++j) {
            setup(OPENRVE_DMA,384,128,1);
            r.params.dma=(openrve_dma_options){OPENRVE_EXTRACT,seg[j],j==1?2:1,2,0};
            snprintf(label,sizeof label,"extract%u",seg[j]);
            pair(label,async);
        }
        for (unsigned i=0;i<2;++i) {
            setup(OPENRVE_DMA,384,128,1);
            r.params.dma.mode=i?OPENRVE_FILL8:OPENRVE_FILL3;
            r.params.dma.pattern=i?UINT64_C(0xfedcba9876543210):0xe39f03;
            pair(i?"fill8":"fill3",async);
        }
        setup(OPENRVE_HIST,256,256,1); pair("hist",async);
        for (unsigned i=0;i<3;++i) {
            setup(OPENRVE_MAP,256,256,1);
            r.params.map=(openrve_map_type)i;
            if (i) r.dst.stride=560;
            pair(i==2?"mapU16":i?"mapS16":"map8",async);
        }
        for (unsigned mask=0;mask<8;++mask) {
            setup(OPENRVE_THRESH,256,256,1);
            r.params.thresh=(openrve_threshold){37,193,mask,{1,83,249}};
            snprintf(label,sizeof label,"thresh%u",mask);
            pair(label,async);
        }
        const unsigned weights[][2]={{0,0},{65535,0},{0,65535},{32768,32768},
                                      {13579,44111},{65535,65535},{1,32768}};
        for (unsigned i=0;i<sizeof weights/sizeof *weights;++i) {
            setup(OPENRVE_ADD,256,256,1);
            r.params.add.a=weights[i][0]; r.params.add.b=weights[i][1];
            snprintf(label,sizeof label,"add%u_%u",weights[i][0],weights[i][1]);
            pair(label,async);
        }
        setup(OPENRVE_SUB,256,256,1); pair("abs",async);
        r.params.sub=OPENRVE_HALF_DIFF;pair("half",async);
        for (unsigned i=OPENRVE_AND;i<=OPENRVE_XOR;++i) {
            setup((openrve_pixel_op)i,256,256,1);
            pair(names[i],async);
        }
    }
    for (unsigned i=0;i<3;++i) openrve_buf_free(buffers[i]);
    printf("complete cases=%u errors=%u immediate=%u poll_then_wait=%u\n",completed,errors,immediate,polls);
    return errors ? 1 : 0;
}
