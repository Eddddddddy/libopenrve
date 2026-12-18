// SPDX-License-Identifier: MIT
#include "board.h"
#include "../cv_reference.h"
#include "../check.h"
#include <dirent.h>
#include <unistd.h>

enum { LIMIT=6*1024*1024, GAP=65536 };
static openrve_ctx *dev;
static openrve_buf *buf;
static openrve_cv r;
static cv_plane inputs[3], outputs[3];
static uint8_t *cpu,*data,*first;
static unsigned len, bytes[6],rows[6],starts[6],pitch[6],space;
static unsigned runs,polls,instant,different,sequence;
static const openrve_kernel sobel={3,{-1,0,1,-2,0,2,-1,0,1}};
static const openrve_kernel wide={5,{-1,-2,0,2,1,-2,-4,0,4,2,-3,-6,0,6,3,-2,-4,0,4,2,-1,-2,0,2,1}};
static const openrve_kernel blur={3,{1,2,1,2,4,2,1,2,1}};
static const openrve_kernel blur5={5,{1,4,6,4,1,4,16,24,16,4,6,24,36,24,6,4,16,24,16,4,1,4,6,4,1}};
static const char *names[]={"filter","sobel","mag","canny","erode","dilate","integ","csc","rank"};

static void setup(unsigned op,unsigned w,unsigned h)
{
    r=(openrve_cv){.op=(openrve_cv_op)op,.width=w,.height=h,.kernel=sobel};
    switch (op) {
    case OPENRVE_FILTER: r.kernel=blur; r.params.filter.shift=4; break;
    case OPENRVE_SOBEL: r.params.sobel.depth=OPENRVE_S16; break;
    case OPENRVE_CANNY: r.params.canny.low=100; r.params.canny.high=260; break;
    case OPENRVE_ERODE: case OPENRVE_DILATE: r.params.footprint=0x739c0; break;
    case OPENRVE_CSC: r.params.csc=(openrve_conversion){OPENRVE_YUV420SP,OPENRVE_RGB24,OPENRVE_BT601_LIMITED}; break;
    }
}

static void color(unsigned k,unsigned fmt)
{
    if (fmt<2) {
        bytes[k+1]=r.width;
        if (!fmt) rows[k+1]/=2;
    } else if (fmt%2) bytes[k+1]=bytes[k+2]=r.width;
    else bytes[k]*=3;
}

static void layout(unsigned padded)
{
    unsigned w=r.width;
    memset(bytes,0,sizeof bytes);
    for (unsigned k=0;k<6;++k) rows[k]=r.height;
    bytes[0]=bytes[3]=w;
    switch (r.op) {
    case OPENRVE_FILTER: if (r.params.filter.depth>=OPENRVE_U16) bytes[3]*=2; break;
    case OPENRVE_SOBEL:
        if (r.params.sobel.depth>=OPENRVE_U16) bytes[3]*=2;
        if (r.params.sobel.axes!=OPENRVE_X) bytes[4]=bytes[3];
        if (r.params.sobel.axes==OPENRVE_Y) bytes[3]=0;
        break;
    case OPENRVE_MAG_AND_ANG: bytes[3]=2*w; bytes[4]=w; break;
    case OPENRVE_INTEG: bytes[3]=w*(r.params.integral ? 8 : 4); break;
    case OPENRVE_CSC: color(0,r.params.csc.from); color(3,r.params.csc.to); break;
    default: break;
    }
    len=GAP;
    for (unsigned k=0;k<6;++k) {
        unsigned n=k%3;
        if (!bytes[k]) continue;
        starts[k]=len;
        pitch[k]=((bytes[k]+15)&~15u)+padded*16*(1+(n>0)+2*(k>=3));
        if (r.op==OPENRVE_CSC) {
            unsigned t=k<3 ? r.params.csc.from : r.params.csc.to;
            if (t>=2 && (t&1) && n==2) pitch[k]=pitch[k-n];
        }
        (k<3?r.src:r.dst)[n]=(openrve_view){buf,len,pitch[k]};
        (k<3?inputs:outputs)[n]=(cv_plane){cpu+len,pitch[k]};
        len+=pitch[k]*rows[k]+GAP;
    }
    size_t scratch;
    OK(openrve_cv_scratch_size(&r,&scratch));
    space=(unsigned)scratch;
    r.scratch=(openrve_view){buf,len,0};
    len+=space+GAP;
    if (len>LIMIT) exit(2);
}

static void xfer(unsigned off,unsigned size,uint8_t *image,int download)
{
    void *p;
    OK(openrve_buf_begin(buf,off,size,&p));
    if (download) memcpy(image+off,p,size);
    else memcpy(p,image+off,size);
    OK(openrve_buf_end(buf,off,size));
}

static void wait_fence(openrve_fence *f)
{
    identify_fence(openrve_fence_fd(f));
    int rc=openrve_fence_wait(f,0);
    if (rc==-ETIMEDOUT) { ++polls; OK(openrve_fence_wait(f,2000)); }
    else { OK(rc); ++instant; }
    OK(openrve_fence_destroy(f));
}

static void exec_cv(int async)
{
    if (!async) { OK(openrve_cv_run(dev,&r)); return; }
    openrve_fence *f;
    OK(openrve_cv_submit(dev,&r,&f));
    wait_fence(f);
}

static void exec_pixels(openrve_pixels *p,int async)
{
    if (!async) { OK(openrve_pixels_run(dev,p)); return; }
    openrve_fence *f;
    OK(openrve_pixels_submit(dev,p,&f));
    wait_fence(f);
}

enum { NOISE, RAMP, BARS, WHITE, STEP, GRID, FLAT, COEFF, SLOPES, BINARY };
static void generate(unsigned pattern)
{
    unsigned seed=1211+sequence;
    memset(cpu,0xa7,len);
    for (unsigned k=0;k<3;++k) for (unsigned y=0;bytes[k] && y<rows[k];++y) {
        uint8_t *p=cpu+starts[k]+pitch[k]*y;
        for (unsigned x=0;x<bytes[k];++x) {
            seed=seed*1664525+1013904223;
            unsigned v=seed>>24;
            if (pattern==BINARY) v=v>127 ? 255 : 0;
            if (pattern==RAMP) v=x*3+4*y+17;
            if (pattern==BARS) v=k?(x%2?128:(y%2?192:64)):128;
            if (pattern==WHITE) v=255;
            if (pattern==STEP) v=x<r.width/2 ? 0 : 180;
            if (pattern==GRID) v=(((x/13)^(y/9))&1)*200+21;
            if (pattern==FLAT) v=0;
            if (pattern==COEFF) {
                if (r.params.csc.from<2) {
                    unsigned t=y*r.width/2+x/2;
                    v=k ? (t/256==x%2 ? t%256 : 128) : 128;
                    if (!k && y>=32) v=(y*r.width+x)%256;
                } else {
                    unsigned t=y*r.width+x/3;
                    v=t/256%4==x%3 ? t%256 : t/256%4==3?t%256:0;
                }
            }
            if (pattern==SLOPES) {
                /* Independent transposed tap pairs at every 5x5 tile centre. */
                unsigned i=y/5*(r.width/5)+x/5, a=i/6+1;
                unsigned b=(a*414214)/1000000+i%3;
                if (i%6>=3) { unsigned tmp=a; a=b; b=tmp; }
                v=0;
                if (y%5==0) v=x%5==1 ? a%127 : x%5==2 ? a/127 : 0;
                if (x%5==0) v=y%5==1 ? b%127 : y%5==2 ? b/127 : 0;
            }
            p[x]=(uint8_t)v;
        }
    }
}

static void dump(const char *key,unsigned k)
{
    printf("raw %s %u %u %u ",key,k,bytes[k],rows[k]);
    for (unsigned y=0;y<rows[k];++y) for (unsigned x=0;x<bytes[k];++x)
        printf("%02x",data[starts[k]+y*pitch[k]+x]);
    puts("");
}

static unsigned count_diff(const uint8_t *a,const uint8_t *b,unsigned n)
{
    unsigned bad=0;
    for (unsigned i=0;i<n;++i) bad+=a[i]!=b[i];
    return bad;
}

static unsigned changed(unsigned offset,unsigned length,unsigned fill,unsigned *lo,unsigned *hi)
{
    unsigned n=0;
    *lo=*hi=0;
    for (unsigned i=0;i<length;++i) if (data[offset+i]!=fill) {
        if (!n) *lo=i;
        *hi=i+1;
        ++n;
    }
    return n;
}

static void check(const char *key,unsigned pattern,unsigned pad)
{
    layout(pad);
    generate(pattern);
    printf("start %s %ux%u\n",key,r.width,r.height);
    unsigned bad=0,inner=0,padding=0,guard=0,pair=0,src=0,total=0;
    for (unsigned pass=0;pass<2;++pass) {
        unsigned fill=pass?0x58:0xa7;
        if (pass) {
            for (unsigned i=3;i<6;++i) if (bytes[i]) memset(cpu+starts[i],fill,pitch[i]*rows[i]);
            memset(cpu+r.scratch.offset,fill,space);
        }
        xfer(0,len,cpu,0);
        exec_cv(pass);
        xfer(0,len,data,1);
        if (!pass) {
            memcpy(first,data,len);
            if (pattern==SLOPES) {
                double lower=0,upper=1,vl=0,vu=1;
                for (unsigned y=2;y<r.height;y+=5) for (unsigned x=2;x<r.width;x+=5) {
                    unsigned i=y/5*(r.width/5)+x/5, a=i/6+1;
                    unsigned b=(a*414214)/1000000+i%3;
                    unsigned ang=data[starts[4]+pitch[4]*y+x];
                    double t=(double)b/a;
                    if (i%6<3) {
                        if (!ang && t>lower) lower=t;
                        if (ang==1 && t<upper) upper=t;
                    } else {
                        if (ang==2 && t>vl) vl=t;
                        if (ang==1 && t<vu) vu=t;
                    }
                }
                printf("slopes %.12f %.12f vertical %.12f %.12f\n",lower,upper,vl,vu);
            }
            OK(cv_reference(&r,inputs,outputs));
            if (r.op==OPENRVE_MAG_AND_ANG && getenv("OPENRVE_DIAG")) {
                unsigned stride=(2*r.width+15)&~15u,n=0;
                for (unsigned y=0;y<r.height;++y) for (unsigned x=0;x<r.width;++x) {
                    unsigned p=starts[4]+y*pitch[4]+x;
                    if (cpu[p]==data[p] || n++>=32) continue;
                    int16_t a,b;
                    const uint8_t *g=data+r.scratch.offset+y*stride+x*2;
                    memcpy(&a,g,2); memcpy(&b,g+r.height*stride,2);
                    printf("angle %d %d hw=%u c=%u\n",a,b,data[p],cpu[p]);
                }
            }
        }
        unsigned cursor=0;
        for (unsigned i=0;i<6;++i) if (bytes[i]) {
            unsigned start=starts[i],size=pitch[i]*rows[i];
            guard+=count_diff(cpu+cursor,data+cursor,start-cursor);
            cursor=start+size;
            if (getenv("OPENRVE_TRACE") && !pass && r.width<=128) dump(key,i);
            if (i<3) { src+=count_diff(cpu+start,data+start,size); continue; }
            unsigned diff=0,mid=0;
            for (unsigned y=0;y<rows[i];++y) {
                unsigned off=start+y*pitch[i];
                padding+=count_diff(cpu+off+bytes[i],data+off+bytes[i],pitch[i]-bytes[i]);
                if (pass) pair+=count_diff(first+off,data+off,bytes[i]);
                else {
                    unsigned row_bad=count_diff(cpu+off,data+off,bytes[i]);
                    if (row_bad && !diff) {
                        unsigned x=0;
                        while (cpu[off+x]==data[off+x]) ++x;
                        printf("first %s plane=%u row=%u byte=%u hw=%u ref=%u\n",
                               key,i-3,y,x,data[off+x],cpu[off+x]);
                    }
                    diff+=row_bad;
                    unsigned edge=3*(bytes[i]/r.width);
                    if (y>=3 && y+3<rows[i] && 2*edge<bytes[i])
                        mid+=count_diff(cpu+off+edge,data+off+edge,bytes[i]-2*edge);
                }
            }
            if (!pass) {
                total+=bytes[i]*rows[i];
                bad+=diff; inner+=mid;
                printf("plane %s %u bad=%u inner=%u bytes=%u\n",key,i-3,diff,mid,bytes[i]*rows[i]);
            }
        }
        guard+=count_diff(cpu+cursor,data+cursor,(unsigned)r.scratch.offset-cursor);
        guard+=count_diff(cpu+len-GAP,data+len-GAP,GAP);
        if (space) {
            unsigned lo,hi,n=changed((unsigned)r.scratch.offset,space,fill,&lo,&hi);
            printf("work %s pass=%u n=%u lo=%u end=%u capacity=%u\n",key,pass,n,lo,hi,space);
        }
        if (getenv("OPENRVE_DIAG")) for (unsigned k=3;k<6;++k) if (bytes[k]) {
            unsigned lo,hi,n=changed(starts[k],pitch[k]*rows[k],fill,&lo,&hi);
            printf("range %s k=%u pass=%u n=%u lo=%u end=%u size=%u pitch=%u",key,k,pass,n,lo,hi,pitch[k]*rows[k],pitch[k]);
            if (pass && (pair||padding)) {
                unsigned start=starts[k],np=0;
                for (unsigned j=0;j<pitch[k]*rows[k] && np<10;++j)
                    if (first[start+j]!=data[start+j]) { printf(" %u:%02x/%02x",j,first[start+j],data[start+j]); ++np; }
            }
            if (r.op==OPENRVE_INTEG) {
                for (unsigned j=0;j<rows[k];j+=(rows[k]+3)/4) {
                    unsigned o=starts[k]+pitch[k]*j;
                    uint64_t val=0;
                    memcpy(&val,data+o,8);
                    printf(" %u=%llx",j,(unsigned long long)val);
                }
            }
            puts("");
        }
        if (guard || src) {
            fprintf(stderr,"unsafe %s pass=%u guards=%u src=%u\n",key,pass,guard,src);
            exit(3);
        }
    }
    printf("result %s bytes=%u bad=%u inner=%u pair=%u pad=%u guards=%u src=%u\n",
           key,total,bad,inner,pair,padding,guard,src);
    ++runs;
    different+=!!bad;
    if ((pair || padding) && !getenv("OPENRVE_DIAG")) exit(4);
}

/* One arena, three dispatches, no CPU access to intermediate images. */
static void pipeline(void)
{
    setup(OPENRVE_FILTER,640,400);
    layout(0);
    unsigned n=r.width*r.height, binary=len, hist=binary+n+GAP;
    len=hist+1024+GAP;
    if (len>LIMIT) exit(2);
    openrve_pixels t={.op=OPENRVE_THRESH,.width=r.width,.height=r.height,
        .src=r.dst[0],.dst={buf,binary,r.width},.params.thresh={127,255,7,{0,255,255}}};
    openrve_pixels h={.op=OPENRVE_HIST,.width=r.width,.height=r.height,
        .src=t.dst,.dst={buf,hist,0}};
    for (sequence=0;sequence<24;++sequence) {
        generate(NOISE);
        t.params.thresh.low=116+sequence;
        xfer(0,len,cpu,0);
        int async=sequence%2;
        exec_cv(async);
        exec_pixels(&t,async);
        exec_pixels(&h,async);
        xfer(0,len,data,1);
        OK(cv_reference(&r,inputs,outputs));
        uint32_t bins[256]={0};
        for (unsigned i=0;i<n;++i) {
            unsigned value=cpu[starts[3]+i]>t.params.thresh.low ? 255 : 0;
            cpu[binary+i]=(uint8_t)value;
            ++bins[value];
        }
        memcpy(cpu+hist,bins,sizeof bins);
        unsigned bad=count_diff(cpu,data,len);
        printf("pipeline frame=%u async=%d bins=%u,%u bytes=%u bad=%u\n",
               sequence,async,bins[0],bins[255],2*n+1024,bad);
        if (bad) exit(4);
        ++runs;
    }
}

static int cmp_time(const void *a,const void *b)
{
    uint64_t x=*(const uint64_t *)a,y=*(const uint64_t *)b;
    return (x>y)-(x<y);
}

static void transfer_planes(unsigned begin,uint8_t *p)
{
    for (unsigned k=begin;k<begin+3;++k)
        if (bytes[k]) xfer(starts[k],pitch[k]*rows[k],p,begin!=0);
}

static void bench(void)
{
    enum { N=31, WARMUP=3 };
    uint64_t elapsed[3][N];
    for (unsigned op=0;op<9;++op) {
        setup(op,640,400);
        layout(0);
        generate(op==OPENRVE_ERODE || op==OPENRVE_DILATE ? BINARY : NOISE);
        xfer(0,len,cpu,0);
        for (unsigned i=0;i<WARMUP+N;++i) for (unsigned j=0;j<3;++j) {
            unsigned path=(i+j)%3;
            uint64_t start=now_ns();
            if (path==0) OK(cv_reference(&r,inputs,outputs));
            else {
                if (path==2) transfer_planes(0,cpu);
                exec_cv(0);
                if (path==2) transfer_planes(3,data);
            }
            uint64_t dt=now_ns()-start;
            if (i>=WARMUP) elapsed[path][i-WARMUP]=dt;
            if (i==WARMUP+N-1 && path==1) transfer_planes(3,first);
        }
        unsigned bad=0,pair=0;
        for (unsigned k=3;k<6;++k) if (bytes[k]) {
            unsigned p=starts[k],n=pitch[k]*rows[k];
            bad+=count_diff(data+p,cpu+p,n);
            pair+=count_diff(data+p,first+p,n);
        }
        printf("bench %s n=%u bad=%u pair=%u",names[op],N,bad,pair);
        for (unsigned j=0;j<3;++j) {
            qsort(elapsed[j],N,sizeof(uint64_t),cmp_time);
            printf(" %llu/%llu",(unsigned long long)elapsed[j][N/2],
                   (unsigned long long)elapsed[j][(95*N+99)/100-1]);
        }
        puts("");
        if (pair) exit(4);
        ++runs;
        different+=!!bad;
    }
}

/* Count the driver's live buffer descriptors without touching private handles. */
static unsigned dma_fds(void)
{
    DIR *dir=opendir("/proc/self/fd");
    CHECK(dir);
    unsigned count=0;
    struct dirent *entry;
    while ((entry=readdir(dir))) {
        if (entry->d_name[0]=='.') continue;
        char link[128];
        ssize_t n=readlinkat(dirfd(dir),entry->d_name,link,sizeof link-1);
        CHECK(n>=0);
        link[n]=0;
        if (strstr(link,"dmabuf") || strstr(link,"dma_buf")) ++count;
    }
    CHECK(!closedir(dir));
    return count;
}

/* Keep five lists outstanding even if the device finishes before wait.
 * Each job has different pixels and independent input, output and scratch. */
static void burst(void)
{
    enum { JOBS=5, W=64, H=48, N=W*H, STEP=32768 };
    openrve_fence *f[JOBS];
    setup(OPENRVE_CANNY,W,H);
    size_t scratch;
    OK(openrve_cv_scratch_size(&r,&scratch));
    CHECK(2*N+scratch<=STEP && JOBS*STEP<=LIMIT);
    unsigned before=dma_fds();
    for (unsigned pass=0;pass<2;++pass) {
        unsigned seed=1211+pass;
        for (unsigned j=0;j<JOBS;++j) {
            unsigned at=j*STEP;
            for (unsigned i=0;i<N;++i) {
                seed=1664525u*seed+1013904223u;
                cpu[at+i]=(uint8_t)(seed>>24);
            }
            OK(cv_reference(&r,&(cv_plane){cpu+at,W},&(cv_plane){first+at,W}));
            memset(cpu+at+N,0xa7,N);
            xfer(at,2*N,cpu,0);
        }
        for (unsigned j=0;j<JOBS;++j) {
            unsigned at=j*STEP;
            r.src[0]=(openrve_view){buf,at,W};
            r.dst[0]=(openrve_view){buf,at+N,W};
            r.scratch=(openrve_view){buf,at+2*N,0};
            OK(openrve_cv_submit(dev,&r,&f[j]));
        }
        unsigned active=dma_fds();
        for (unsigned j=JOBS;j--;) {
            wait_fence(f[j]);
            unsigned at=j*STEP;
            xfer(at+N,N,data,1);
            CHECK(!memcmp(data+at+N,first+at,N));
            ++runs;
        }
        unsigned idle=dma_fds();
        printf("burst %u DMA-BUF fds before=%u outstanding=%u idle=%u checked=%u\n",
               pass,before,active,idle,JOBS*N);
        /* One arena, five outstanding lists, four cached pages after wait. */
        CHECK(active==6 && idle==5);
        before=idle;
    }
}

static void pool(void)
{
    enum { W=640,H=400,N=W*H, ROUNDS=64 };
    const unsigned op[]={OPENRVE_MAG_AND_ANG,OPENRVE_CANNY,OPENRVE_INTEG};
    const unsigned sizes[]={3*N,N,8*N};
    const unsigned offsets[]={0,3*N,4*N};
    openrve_cv jobs[3];
    unsigned seed=1211;
    for (unsigned i=0;i<N;++i) {
        seed=1664525u*seed+1013904223u;
        cpu[i]=(uint8_t)(seed>>24);
    }
    xfer(0,N,cpu,0);
    for (unsigned k=0;k<3;++k) {
        setup(op[k],W,H);
        if (k==2) r.params.integral=OPENRVE_SQSUM;
        unsigned stride=k==0 ? 2*W : k==1 ? W : 8*W;
        r.src[0]=(openrve_view){buf,0,W};
        r.dst[0]=(openrve_view){buf,N,stride};
        if (!k) r.dst[1]=(openrve_view){buf,3*N,W};
        r.scratch=(openrve_view){buf,9*N,0};
        size_t scratch;
        OK(openrve_cv_scratch_size(&r,&scratch));
        CHECK(9*N+scratch<=LIMIT && offsets[k]+sizes[k]<=LIMIT);
        jobs[k]=r;
        uint8_t *out=first+offsets[k];
        cv_plane dst[]={{out,stride},{out+2*N,W}};
        OK(cv_reference(&r,&(cv_plane){cpu,W},dst));
        for (unsigned i=0;i<sizes[k];++i) data[offsets[k]+i]=(uint8_t)~out[i];
    }
    for (unsigned i=0;i<ROUNDS;++i) for (unsigned k=0;k<3;++k) {
        r=jobs[k];
        void *p;
        OK(openrve_buf_begin(buf,N,sizes[k],&p));
        memcpy(p,data+offsets[k],sizes[k]);
        OK(openrve_buf_end(buf,N,sizes[k]));
        exec_cv((i+k)%2);
        OK(openrve_buf_begin(buf,N,sizes[k],&p));
        int mismatch=memcmp(p,first+offsets[k],sizes[k]);
        OK(openrve_buf_end(buf,N,sizes[k]));
        if (mismatch) fprintf(stderr,"pool round=%u op=%s\n",i,names[op[k]]);
        CHECK(!mismatch);
        ++runs;
    }
    printf("pool mag/canny/sqsum rounds=%u sync=%u async=%u checked=%u idle_fds=%u\n",
           ROUNDS,runs/2,runs/2,ROUNDS*12*N,dma_fds());
    CHECK(dma_fds()==2);
    burst();
}

/* Isolate synchronous submit-to-completion time. Inputs stay resident.
 * Poison and compare all planes outside each timed interval. */
static void resident(void)
{
    enum { SAMPLES=101,WARM=5 };
    uint64_t times[SAMPLES];
    const unsigned ops[]={OPENRVE_MAG_AND_ANG,OPENRVE_CANNY};
    for (unsigned k=0;k<2;++k) {
        setup(ops[k],640,400);
        layout(0);
        generate(NOISE);
        xfer(0,len,cpu,0);
        OK(cv_reference(&r,inputs,outputs));
        for (unsigned j=3;j<6;++j) if (bytes[j]) {
            unsigned off=starts[j];
            for (unsigned i=0;i<pitch[j]*rows[j];++i) first[off+i]=(uint8_t)~cpu[off+i];
        }
        for (unsigned i=0;i<WARM+SAMPLES;++i) {
            for (unsigned j=3;j<6;++j) if (bytes[j]) xfer(starts[j],pitch[j]*rows[j],first,0);
            uint64_t start=now_ns();
            exec_cv(0);
            uint64_t elapsed=now_ns()-start;
            if (i>=WARM) times[i-WARM]=elapsed;
            transfer_planes(3,data);
            for (unsigned j=3;j<6;++j) if (bytes[j])
                CHECK(!memcmp(cpu+starts[j],data+starts[j],pitch[j]*rows[j]));
            ++runs;
        }
        qsort(times,SAMPLES,sizeof *times,cmp_time);
        printf("resident %s n=%u p50_ns=%llu p95_ns=%llu idle_fds=%u verified\n",
               names[ops[k]],SAMPLES,(unsigned long long)times[SAMPLES/2],
               (unsigned long long)times[95],dma_fds());
    }
}

static int suite(const char *mode)
{
    for (unsigned i=0;i<9;++i) if (!strcmp(mode,names[i])) {
        setup(i,64,48);
        check(names[i],NOISE,1);
        return 0;
    }
    if (!strcmp(mode,"pipeline")) pipeline();
    else if (!strcmp(mode,"bench")) bench();
    else if (!strcmp(mode,"pool")) pool();
    else if (!strcmp(mode,"resident")) resident();
    else if (!strcmp(mode,"cuts")) {
        for (unsigned j=0;j<5;++j) {
            setup(OPENRVE_CANNY,640,400);
            if (j==1) r.params.canny.low=r.params.canny.high=0;
            if (j==2) r.params.canny.low=r.params.canny.high=260;
            if (j==3) { r.params.canny.low=101; r.params.canny.high=261; }
            if (j==4) { r.params.canny.low=200; r.params.canny.high=600; }
            check("cut",NOISE,0);
        }
    } else if (!strcmp(mode,"fences")) {
        for (sequence=1;sequence<=16;++sequence) {
            setup(OPENRVE_MAG_AND_ANG,640,400);
            check("mag-list",NOISE,0);
            setup(OPENRVE_CANNY,640,400);
            check("canny-list",NOISE,0);
        }
    } else if (!strcmp(mode,"slopes")) {
        setup(OPENRVE_MAG_AND_ANG,960,720);
        r.kernel=(openrve_kernel){5,{0,1,127}};
        check("direction",SLOPES,0);
    } else if (!strcmp(mode,"switch")) {
        char label[48];
        for (unsigned j=0;j<48;++j) {
            unsigned w=j<24?512:640,h=j<24?64:400;
            setup(OPENRVE_INTEG,w,h);
            r.params.integral=j%2 ? OPENRVE_COMBINED : OPENRVE_SUM;
            snprintf(label,sizeof label,"before%u-%u",j%2,w);
            check(label,NOISE,0);
            r.params.integral=OPENRVE_SQSUM;
            snprintf(label,sizeof label,"after%u-%u",j%2,w);
            check(label,NOISE,0);
        }
    } else if (!strcmp(mode,"blocks")) {
        const unsigned widths[]={64,496,512,513,528,640,1024,1040,1536,1920,2048};
        char key[40];
        for (unsigned i=0;i<sizeof widths/sizeof *widths;++i) for (unsigned k=0;k<3;++k) {
            setup(OPENRVE_INTEG,widths[i],67);
            r.params.integral=(openrve_integral)k;
            snprintf(key,sizeof key,"block%u-%u",k,r.width);
            check(key,NOISE,i%2);
        }
    } else if (!strcmp(mode,"repeat")) {
        for (unsigned i=0;i<60;++i) {
            setup(OPENRVE_INTEG,512,64);
            r.params.integral=OPENRVE_SQSUM;
            check("sqrepeat",NOISE,0);
        }
    } else if (!strcmp(mode,"planar")) {
        for (unsigned j=0;j<2;++j) {
            setup(OPENRVE_CSC,64,48);
            r.params.csc=(openrve_conversion){j?OPENRVE_RGB_PLANAR:OPENRVE_YUV420SP,
                                             j?OPENRVE_YUV420SP:OPENRVE_RGB_PLANAR,OPENRVE_BT601_LIMITED};
            check(j?"pinput":"poutput",NOISE,1);
        }
    } else if (!strcmp(mode,"angle")) {
        setup(OPENRVE_MAG_AND_ANG,64,48);
        check("mflat",FLAT,1); check("mgrid",GRID,1); check("mstep",STEP,1);
    } else if (!strcmp(mode,"pitch")) {
        char key[48];
        for (unsigned k=0;k<3;++k) for (unsigned j=0;j<2;++j) {
            setup(OPENRVE_INTEG,512,64);
            r.params.integral=(openrve_integral)k;
            snprintf(key,sizeof key,"int%u-pad%u",k,j);
            check(key,NOISE,j);
        }
    } else if (!strcmp(mode,"order")) {
        char key[40];
        for (int k=0;k<3;++k) {
            setup(OPENRVE_ORD_STAT_FILTER,64,48);
            r.params.rank=(openrve_rank)k;
            snprintf(key,sizeof key,"rank%d",k); check(key,NOISE,1);
        }
        for (int k=0;k<2;++k) {
            setup(k?OPENRVE_ERODE:OPENRVE_DILATE,64,48);
            r.params.footprint=(1u<<0)|(1u<<14)|(1u<<21);
            check(k?"esparse":"dsparse",NOISE,1);
            r.params.footprint=0x739c0;
            check(k?"egrid":"dgrid",GRID,1);
            check(k?"ebits":"dbits",BINARY,1);
        }
    } else if (!strcmp(mode,"prefix")) {
        const unsigned sizes[][2]={{64,48},{320,240},{512,64},{528,64},{640,400},{800,384},{1024,128},{1280,128}};
        char key[48];
        for (unsigned i=0;i<sizeof sizes/sizeof *sizes;++i) for (unsigned k=0;k<3;++k) {
            setup(OPENRVE_INTEG,sizes[i][0],sizes[i][1]);
            r.params.integral=(openrve_integral)k;
            snprintf(key,sizeof key,"int%u-%u",k,r.width);
            check(key,NOISE,i%2);
            if (r.width==640) {
                snprintf(key,sizeof key,"white%u",k);
                check(key,WHITE,0);
            }
        }
    } else if (!strcmp(mode,"colors") || !strcmp(mode,"coeff")) {
        unsigned C=!strcmp(mode,"coeff");
        char key[48];
        for (unsigned a=0;a<4;++a) for (unsigned b=0;b<6;++b) for (unsigned m=0;m<4;++m) {
            if ((a<2 && b<2) || (a>=2 && (b==2 || b==3))) continue;
            if (C && (a%2 || b%2)) continue;
            setup(OPENRVE_CSC,64,48);
            r.params.csc=(openrve_conversion){(openrve_color)a,(openrve_color)b,(openrve_matrix)m};
            snprintf(key,sizeof key,"%s%u%u%u",C?"coeff":"csc",a,b,m);
            check(key,C?COEFF:NOISE,1);
        }
    } else if (!strcmp(mode,"signals")) {
        char key[40];
        for (int i=0;i<4;++i) {
            setup(OPENRVE_FILTER,64,48);
            r.kernel=sobel;
            r.params.filter.depth=(openrve_depth)i;
            r.params.filter.shift=1;
            snprintf(key,sizeof key,"filter%d",i); check(key,NOISE,1);
            setup(OPENRVE_SOBEL,64,48);
            r.params.sobel.depth=(openrve_depth)i;
            r.params.sobel.shift=1;
            snprintf(key,sizeof key,"sobel%d",i); check(key,NOISE,1);
        }
        setup(OPENRVE_MAG_AND_ANG,641,399);
        check("mag641",NOISE,1);
        setup(OPENRVE_CANNY,641,399);
        check("canny641",NOISE,1);
    } else if (!strcmp(mode,"sampling")) {
        for (unsigned i=0;i<2;++i) {
            setup(OPENRVE_CSC,64,48);
            r.params.csc.from=(openrve_color)i;
            check(i?"bars422":"bars420",BARS,1);
        }
    } else if (!strcmp(mode,"basic")) {
        for (unsigned i=0;i<9;++i) {
            setup(i,640,400);
            check(names[i],NOISE,0);
        }
    } else if (!strcmp(mode,"edges")) {
        setup(OPENRVE_FILTER,64,48); r.kernel=blur5; r.params.filter.shift=8;
        check("blur5",NOISE,1);
        setup(OPENRVE_SOBEL,64,48); r.kernel=wide;
        check("sobel5",NOISE,1);
        setup(OPENRVE_MAG_AND_ANG,64,48);
        check("mag3r",RAMP,1);
        r.kernel=wide;
        check("mag5",NOISE,1);
        setup(OPENRVE_CANNY,64,48);
        check("step3",STEP,1); check("grid3",GRID,1);
        r.kernel=wide; check("canny5",NOISE,1);
    } else return 2;
    return 0;
}

int vision(openrve_ctx *ctx,const char *mode)
{
    dev=ctx;
    cpu=malloc(LIMIT); data=malloc(LIMIT); first=malloc(LIMIT);
    if (!cpu || !data || !first) return 2;
    OK(openrve_buf_alloc(ctx,LIMIT,&buf));
    int rc=suite(mode);
    printf("done %s cases=%u different=%u immediate=%u rewait=%u\n",mode,runs,different,instant,polls);
    openrve_buf_free(buf);
    free(cpu); free(data); free(first);
    if (!rc && different && !getenv("OPENRVE_DIAG")) rc=4;
    return rc;
}
