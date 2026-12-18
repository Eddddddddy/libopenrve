// SPDX-License-Identifier: MIT
#include <openrve/openrve.h>
#include "cv_reference.h"
#include "feature_reference.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

enum { WARMUP=3, MAX_SAMPLES=10000 };
enum operation { COPY, THRESH, XOR, FILTER, SOBEL, CANNY, CSC, MEDIAN, ST, ALL };
static const char *const names[]={
    "copy","thresh","xor","filter","sobel","canny","csc","median","st","all"
};

typedef struct {
    unsigned width, height, samples;
    enum operation op;
    int device, async;
} options;

static void usage(void)
{
    puts("Usage: openrve-bench [--op NAME] [--width N] [--height N]\n"
         "                      [--iterations N] [--cpu-only | --device [--async]]\n"
         "Ops: copy thresh xor filter sobel canny csc median st all\n"
         "CSC needs even dimensions. ST needs 16..2048. Filter, Sobel and Canny\n"
         "need width <= 2047. ST always uses synchronous register readback.\n"
         "Defaults: thresh, 640x400, 31 samples, CPU only. Dimensions 1..4096.\n"
         "Use 1..10000 samples. Device mode checks resident and round-trip results.\n"
         "--async waits for one sync_file per job, without overlapping jobs.");
}

static int number(const char *s, unsigned max, unsigned *out)
{
    unsigned n=0;
    for (;*s;++s) {
        if (*s<'0' || *s>'9') return -1;
        n=n*10+(unsigned)(*s-'0');
        if (n>max) return -1;
    }
    if (!n) return -1;
    *out=n;
    return 0;
}

static int parse(options *o, int argc, char **argv)
{
    int cpu_only=0;
    for (int i=1;i<argc;++i) {
        const char *key=argv[i];
        if (!strcmp(key,"--device")) o->device=1;
        else if (!strcmp(key,"--cpu-only")) cpu_only=1;
        else if (!strcmp(key,"--async")) o->async=1;
        else {
            if (++i==argc) return -1;
            const char *arg=argv[i];
            if (!strcmp(key,"--op")) {
                unsigned j=0;
                while (j<=ALL && strcmp(arg,names[j])) ++j;
                if (j>ALL) return -1;
                o->op=(enum operation)j;
            } else if (!strcmp(key,"--width")) {
                if (number(arg,4096,&o->width)) return -1;
            } else if (!strcmp(key,"--height")) {
                if (number(arg,4096,&o->height)) return -1;
            } else if (!strcmp(key,"--iterations")) {
                if (number(arg,MAX_SAMPLES,&o->samples)) return -1;
            } else return -1;
        }
    }
    return (cpu_only && o->device) || (o->async && !o->device);
}

static void cpu(enum operation op, const uint8_t *a, const uint8_t *b,
                uint8_t *dst, size_t n)
{
    if (op==COPY) memcpy(dst,a,n);
    else if (op==XOR) {
        for (size_t i=0;i<n;++i) dst[i]=a[i]^b[i];
    } else {
        for (size_t i=0;i<n;++i) dst[i]=a[i]>127 ? 255 : 0;
    }
}

#ifdef __ARM_NEON
static void neon(enum operation op, const uint8_t *a, const uint8_t *b,
                 uint8_t *dst, size_t n)
{
    size_t i=0;
    for (;i+16<=n;i+=16) {
        uint8x16_t v=vld1q_u8(a+i);
        if (op==XOR) v=veorq_u8(v,vld1q_u8(b+i));
        else if (op==THRESH) v=vcgtq_u8(v,vdupq_n_u8(127));
        vst1q_u8(dst+i,v);
    }
    cpu(op,a+i,b+i,dst+i,n-i);
}
#endif

static int compare_time(const void *a, const void *b)
{
    uint64_t x=*(const uint64_t *)a,y=*(const uint64_t *)b;
    return (x>y)-(x<y);
}

static void print_duration(uint64_t ns)
{
    if (ns) printf("%9.3f us",ns/1000.);
    else printf("%12s","<1 tick");
}

static int timestamp(uint64_t *out)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC,&t)) return -errno;
    *out=(uint64_t)t.tv_sec*1000000000u+(uint64_t)t.tv_nsec;
    return 0;
}

enum path { CPU, SIMD, RESIDENT, ROUND_TRIP, PATHS };
enum { A, B, D, E, PLANES };
typedef struct {
    openrve_view view;
    unsigned row, rows;
    uint8_t *host;
} plane;

typedef struct {
    options o;
    openrve_ctx *ctx;
    openrve_buf *pool;
    plane planes[PLANES];
    openrve_pixels px;
    openrve_cv cv;
    openrve_feature ft;
    openrve_corner *points;
    size_t output_bytes;
    uint8_t *expected;
} workload;

static int dimensions(const options *o)
{
    unsigned w=o->width,h=o->height;
    switch (o->op) {
    case CSC: return !((w|h)&1);
    case ST: return w>=16 && h>=16 && w<=2048 && h<=2048;
    case FILTER: case SOBEL: case CANNY: return w<2048;
    default: return 1;
    }
}

static int prepare(workload *job)
{
    const options *o=&job->o;
    unsigned w=o->width,h=o->height;
    size_t n=(size_t)w*h, scratch=0;
    plane *p=job->planes;
    p[A]=(plane){.row=w,.rows=h};
    p[D]=p[A];
    job->cv=(openrve_cv){.width=w,.height=h,
        .kernel={3,{-1,0,1,-2,0,2,-1,0,1}}};
    openrve_cv *cv=&job->cv;
    switch (o->op) {
    case COPY: case XOR: case THRESH:
        job->px=(openrve_pixels){.width=w,.height=h,
            .op=o->op==COPY ? OPENRVE_DMA : o->op==XOR ? OPENRVE_XOR : OPENRVE_THRESH};
        if (o->op==XOR) p[B]=p[A];
        if (o->op==THRESH) job->px.params.thresh=(openrve_threshold){127,255,7,{0,255,255}};
        break;
    case FILTER:
        cv->op=OPENRVE_FILTER;
        cv->kernel=(openrve_kernel){3,{1,2,1,2,4,2,1,2,1}};
        cv->params.filter.shift=4;
        break;
    case SOBEL:
        cv->op=OPENRVE_SOBEL;
        cv->params.sobel.depth=OPENRVE_S16;
        p[D].row=2*w;
        p[E]=p[D];
        break;
    case CANNY:
        cv->op=OPENRVE_CANNY;
        cv->params.canny.low=100;
        cv->params.canny.high=260;
        break;
    case CSC:
        cv->op=OPENRVE_CSC;
        cv->params.csc=(openrve_conversion){OPENRVE_NV21,OPENRVE_BGR24,OPENRVE_BT601_LIMITED};
        p[B]=(plane){.row=w,.rows=h/2};
        p[D].row=3*w;
        break;
    case MEDIAN:
        cv->op=OPENRVE_ORD_STAT_FILTER;
        cv->params.rank=OPENRVE_MEDIAN;
        break;
    case ST: {
        job->ft=(openrve_feature){.op=OPENRVE_ST_SORTED,.width=w,.height=h,.params.st={18,500,5}};
        openrve_feature_sizes sizes;
        int rc=openrve_feature_query(&job->ft,&sizes);
        if (rc) return rc;
        p[D]=(plane){.row=(unsigned)sizes.dst,.rows=1};
        scratch=sizes.scratch;
        job->points=malloc(n*sizeof(*job->points));
        if (!job->points) return -ENOMEM;
        break;
    }
    default: return -EINVAL;
    }
    if (o->op>=FILTER && o->op<=MEDIAN) {
        int rc=openrve_cv_scratch_size(cv,&scratch);
        if (rc) return rc;
    }
    size_t total=0;
    for (unsigned i=0;i<PLANES;++i) if (p[i].row) {
        unsigned stride=(p[i].row+15)&~15u;
        p[i].view=(openrve_view){NULL,total,stride};
        total+=(size_t)stride*p[i].rows;
        size_t bytes=(size_t)p[i].row*p[i].rows;
        p[i].host=malloc(bytes);
        if (!p[i].host) return -ENOMEM;
        if (i>=D) job->output_bytes+=bytes;
    }
    job->expected=malloc(job->output_bytes);
    if (!job->expected) return -ENOMEM;
    if (o->device) {
        int rc=openrve_open(&job->ctx);
        if (!rc) rc=openrve_buf_alloc(job->ctx,total+scratch,&job->pool);
        if (rc) return rc;
        for (unsigned i=0;i<PLANES;++i) if (p[i].row) p[i].view.buf=job->pool;
    }
    job->px.src=cv->src[0]=job->ft.src=p[A].view;
    job->px.aux=cv->src[1]=p[B].view;
    job->px.dst=cv->dst[0]=job->ft.dst=p[D].view;
    cv->dst[1]=p[E].view;
    job->ft.dst.stride=0;
    if (scratch) cv->scratch=job->ft.scratch=(openrve_view){job->pool,total,0};

    /* Isolated squares give unambiguous equal-strength ST corners.
     * Random texture differs between the float and fixed-point models. */
    if (o->op==ST) {
        memset(p[A].host,0,n);
        for (unsigned y=5;y+10<h;y+=40) for (unsigned x=6;x+9<w;x+=40)
            for (unsigned i=0;i<8;++i) memset(p[A].host+(y+i)*w+x,255,8);
    } else {
        uint32_t seed=1106;
        for (unsigned j=A;j<=B;++j) for (size_t i=0;i<(size_t)p[j].row*p[j].rows;++i) {
            seed=1664525u*seed+1013904223u;
            p[j].host[i]=(uint8_t)(seed>>24);
        }
    }
    return 0;
}

static int transfer(plane *p, int upload)
{
    if (!p->row) return 0;
    openrve_view v=p->view;
    size_t bytes=(size_t)v.stride*p->rows;
    void *ptr;
    int rc=openrve_buf_begin(v.buf,v.offset,bytes,&ptr);
    if (rc) return rc;
    for (unsigned y=0;y<p->rows;++y) {
        uint8_t *device=(uint8_t *)ptr+y*v.stride;
        uint8_t *host=p->host+y*p->row;
        if (upload) memcpy(device,host,p->row);
        else memcpy(host,device,p->row);
    }
    return openrve_buf_end(v.buf,v.offset,bytes);
}

static int submit(workload *j)
{
    if (j->o.op==ST) return openrve_feature_run(j->ctx,&j->ft);
    int cv=j->o.op>=FILTER;
    if (!j->o.async)
        return cv ? openrve_cv_run(j->ctx,&j->cv) : openrve_pixels_run(j->ctx,&j->px);
    openrve_fence *f;
    int rc=cv ? openrve_cv_submit(j->ctx,&j->cv,&f) :
                openrve_pixels_submit(j->ctx,&j->px,&f);
    if (rc) return rc;
    do { rc=openrve_fence_wait(f,-1); } while (rc==-EINTR);
    int cleanup=openrve_fence_destroy(f);
    return rc ? rc : cleanup;
}

static int cpu_run(workload *j, enum path path)
{
    plane *p=j->planes;
    unsigned w=j->o.width,h=j->o.height;
    size_t n=(size_t)w*h;
#ifdef __ARM_NEON
    if (path==SIMD) {
        neon(j->o.op,p[A].host,p[B].host ? p[B].host : p[A].host,p[D].host,n);
        return 0;
    }
#else
    (void)path;
#endif
    if (j->o.op<=XOR) cpu(j->o.op,p[A].host,p[B].host,p[D].host,n);
    else if (j->o.op==ST) {
        size_t count=ref_candidates((ref_plane){p[A].host,w,h,w},18,j->points);
        if (count==SIZE_MAX) return -ENOMEM;
        count=ref_select(j->points,count,j->ft.params.st.limit,j->ft.params.st.distance);
        for (size_t i=0;i<count;++i) {
            openrve_corner c=j->points[i];
            uint32_t v=c.x|((uint32_t)c.y<<11)|((uint32_t)c.score<<22);
            memcpy(p[D].host+4*i,&v,4);
        }
        uint32_t used=(uint32_t)count;
        memcpy(p[D].host+p[D].row-16,&used,4);
    } else {
        cv_plane src[]={{p[A].host,p[A].row},{p[B].host,p[B].row}};
        cv_plane dst[]={{p[D].host,p[D].row},{p[E].host,p[E].row}};
        return cv_reference(&j->cv,src,dst);
    }
    return 0;
}

/* Construct the expected active bytes once outside all timed intervals. */
static int reference(workload *j)
{
    plane *p=j->planes;
    if (j->o.op<=XOR) {
        for (size_t i=0;i<j->output_bytes;++i) {
            uint8_t x=p[A].host[i];
            j->expected[i]=j->o.op==COPY ? x : j->o.op==XOR ?
                           (uint8_t)(x^p[B].host[i]) : (uint8_t)(0u-(x>>7));
        }
    } else if (j->o.op==ST) {
        /* Check the actual geometry independently of score computation and
         * selection. Four equal peaks per square, descending y then x. */
        unsigned nx=1+(j->o.width-16)/40,ny=1+(j->o.height-16)/40;
        uint32_t count=4*nx*ny;
        if (count>j->ft.params.st.limit) count=j->ft.params.st.limit;
        memset(j->expected,0,j->output_bytes);
        for (unsigned i=0;i<count;++i) {
            unsigned col=2*nx-1-i%(2*nx),line=2*ny-1-i/(2*nx);
            unsigned x=6+40*(col/2)+7*(col%2),y=5+40*(line/2)+7*(line%2);
            uint32_t v=x|(y<<11)|(255u<<22);
            memcpy(j->expected+4*i,&v,4);
        }
        memcpy(j->expected+p[D].row-16,&count,4);
    } else {
        memset(p[D].host,0,(size_t)p[D].row*p[D].rows);
        int rc=cpu_run(j,CPU);
        if (rc) return rc;
        size_t first=(size_t)p[D].row*p[D].rows;
        memcpy(j->expected,p[D].host,first);
        if (p[E].row) memcpy(j->expected+first,p[E].host,j->output_bytes-first);
    }
    return 0;
}

static int verify(const workload *j)
{
    const plane *p=j->planes;
    if (j->o.op==ST) {
        uint32_t count;
        size_t trailer=p[D].row-16;
        memcpy(&count,p[D].host+trailer,4);
        return count && count<=OPENRVE_MAX_CORNERS &&
               !memcmp(&count,j->expected+trailer,4) &&
               !memcmp(p[D].host,j->expected,count*4);
    }
    size_t first=(size_t)p[D].row*p[D].rows;
    return !memcmp(p[D].host,j->expected,first) &&
           (!p[E].row || !memcmp(p[E].host,j->expected+first,j->output_bytes-first));
}

static int measure(workload *j,enum path path,uint64_t *elapsed)
{
    plane *p=j->planes;
    size_t offset=0;
    for (unsigned a=D;a<=E;++a) {
        for (size_t i=0;i<(size_t)p[a].row*p[a].rows;++i)
            p[a].host[i]=(uint8_t)~j->expected[offset++];
        if (path>=RESIDENT) {
            int rc=transfer(p+a,1);
            if (rc) return rc;
        }
    }
    uint64_t start=0,stop=0;
    int rc=timestamp(&start);
    if (rc) return rc;
    if (path<RESIDENT) rc=cpu_run(j,path);
    else {
        if (path==ROUND_TRIP) {
            rc=transfer(p+A,1);
            if (!rc) rc=transfer(p+B,1);
        }
        if (!rc) rc=submit(j);
        if (!rc && path==ROUND_TRIP) rc=transfer(p+D,0);
        if (!rc && path==ROUND_TRIP) rc=transfer(p+E,0);
    }
    if (!rc) rc=timestamp(&stop);
    if (!rc && path==RESIDENT) rc=transfer(p+D,0);
    if (!rc && path==RESIDENT) rc=transfer(p+E,0);
    if (rc) return rc;
    *elapsed=stop-start;
    return verify(j) ? 0 : -EIO;
}

static int bench(options o)
{
    static const char *const labels[]={"CPU C","CPU NEON","RVE resident","RVE round-trip"};
    enum path paths[PATHS]={CPU};
    unsigned count=1;
#ifdef __ARM_NEON
    if (o.op<=XOR) paths[count++]=SIMD;
#endif
    if (o.device) {
        paths[count++]=RESIDENT;
        paths[count++]=ROUND_TRIP;
    }
    workload j={.o=o};
    uint64_t *times=calloc(count*o.samples,sizeof(*times));
    int rc=times ? prepare(&j) : -ENOMEM;
    if (!rc) rc=reference(&j);
    if (!rc && o.device) rc=transfer(j.planes+A,1);
    if (!rc && o.device) rc=transfer(j.planes+B,1);
    if (rc) goto done;
    printf("%s %ux%u, %u warmups, %u samples, %s\n",names[o.op],o.width,o.height,
           WARMUP,o.samples,!o.device?"CPU only":o.op==ST?"sync (ST readback)":o.async?"fence":"sync");
    for (unsigned pass=0;pass<WARMUP+o.samples;++pass) {
        for (unsigned i=0;i<count;++i) {
            unsigned k=(pass+i)%count;
            uint64_t elapsed;
            rc=measure(&j,paths[k],&elapsed);
            if (rc) {
                fprintf(stderr,"%s %s failed on pass %u\n",names[o.op],labels[paths[k]],pass+1);
                goto done;
            }
            if (pass>=WARMUP) times[k*o.samples+pass-WARMUP]=elapsed;
        }
    }
    for (unsigned i=0;i<count;++i) {
        uint64_t *v=times+i*o.samples;
        qsort(v,o.samples,sizeof(*v),compare_time);
        printf("%-16s p50 ",labels[paths[i]]);
        print_duration(v[(o.samples-1)/2]);
        printf("   p95 ");
        print_duration(v[(95*o.samples-1)/100]);
        puts("   verified");
    }
done:
    openrve_buf_free(j.pool);
    openrve_close(j.ctx);
    for (unsigned i=0;i<PLANES;++i) free(j.planes[i].host);
    free(j.points);
    free(j.expected);
    free(times);
    return rc;
}

int main(int argc, char **argv)
{
    if (argc==2 && !strcmp(argv[1],"--help")) { usage(); return 0; }
    if (argc==2 && !strcmp(argv[1],"--version")) {
        puts("openrve-bench " OPENRVE_VERSION);
        return 0;
    }
    options o={640,400,31,THRESH,0,0};
    if (parse(&o,argc,argv)) { usage(); return 2; }
    unsigned first=o.op==ALL ? COPY : o.op, last=o.op==ALL ? ST : o.op;
    for (unsigned op=first;op<=last;++op) {
        o.op=(enum operation)op;
        if (!dimensions(&o)) {
            fprintf(stderr,"Unsupported dimensions for %s. See --help.\n",names[op]);
            return 2;
        }
    }
    for (unsigned op=first;op<=last;++op) {
        o.op=(enum operation)op;
        int rc=bench(o);
        if (rc) {
            fprintf(stderr,"Benchmark %s failed: %s\n",names[op],strerror(-rc));
            return 1;
        }
    }
    return 0;
}
