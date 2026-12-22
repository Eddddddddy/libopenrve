// SPDX-License-Identifier: MIT
/* Linker-wrapped syscalls. No real device nodes, no kernel module required. */
#include "check.h"
#include "board/board.h"
#include "pixel_model.h"
#ifdef ORVE_TEST_BENCH
#include "cv_reference.h"
#endif
#include "core/abi.h"
#include "ops/lk.h"
#include <poll.h>
#include <fcntl.h>
#include <unistd.h>
#include <sched.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <string.h>
#include <sys/mman.h>

enum { DEV=10, HEAP=11, BUF=12, FENCE=0, BUS=0x300000, STEP=0x400000 };
static struct { uint8_t *data; size_t size; int live, initialized; } mem[8];
static int version=1, cores=1, fail_cmd, fail_end, fail_sync, fail_cancel, bad_id;
static int bad_status, bad_guard, no_fence, wait_error, skip_dma;
static int cancels, starts, devices, heaps, fences;
static int open_calls, unavailable;
static _Atomic int configuring;
static uint64_t phys;
static orve_layout layout;
static uint32_t saved[58], pending[8][58];
static uint32_t kept[8], signaled[8];
static int releases, fail_release, legacy_fd;
static int active[8], allocations, exported, dup_error;
static unsigned long interrupt_op;
static int interrupts, hold_end, in_end;
static pthread_cond_t cond=PTHREAD_COND_INITIALIZER;
static pthread_mutex_t gate=PTHREAD_MUTEX_INITIALIZER;

static int mock_fcntl(int fd, int cmd, va_list args)
{
    int minfd=va_arg(args,int);
    CHECK(fd>=BUF && fd<BUF+8 && mem[fd-BUF].live);
    CHECK(cmd==F_DUPFD_CLOEXEC && minfd==0);
    if (dup_error) { errno=dup_error; dup_error=0; return -1; }
    CHECK(!exported);
    exported=1;
    return 42;
}

/* Buildroot toolchains can redirect the public calls to their large-file
 * symbols. Wrap both spellings without changing the library's ABI flags. */
int __wrap_fcntl(int fd, int cmd, ...)
{
    va_list args;
    va_start(args,cmd);
    int rc=mock_fcntl(fd,cmd,args);
    va_end(args);
    return rc;
}

int __wrap_fcntl64(int fd, int cmd, ...)
{
    va_list args;
    va_start(args,cmd);
    int rc=mock_fcntl(fd,cmd,args);
    va_end(args);
    return rc;
}

int __wrap_open(const char *name, int flags, ...)
{
    (void)flags;
    ++open_calls;
    if (!strcmp(name,"/dev/rve")) {
        if (unavailable==DEV) { errno=ENOENT; return -1; }
        ++devices;
        return DEV;
    }
    CHECK(!strcmp(name,"/dev/dma_heap/cma"));
    if (unavailable==HEAP) { errno=EACCES; return -1; }
    ++heaps;
    return HEAP;
}

int __wrap_open64(const char *name, int flags, ...)
{
    return __wrap_open(name,flags);
}

int __wrap_close(int fd)
{
    if (fd==DEV) --devices;
    else if (fd==HEAP) --heaps;
    else if (fd==42) { CHECK(exported); exported=0; }
    else if (fd>=0 && fd<8) { CHECK(active[fd] && !kept[fd]); active[fd]=0; --fences; }
    else {
        CHECK(fd>=BUF && fd<BUF+8 && mem[fd-BUF].live && !mem[fd-BUF].data);
        mem[fd-BUF].live=0;
    }
    return 0;
}

/* In a static musl executable the allocator also calls mmap/munmap. */
void *__real_mmap(void *, size_t, int, int, int, off_t);
int __real_munmap(void *, size_t);
void *__wrap_mmap(void *addr, size_t n, int prot, int flags, int fd, off_t off)
{
    if (fd<0) return __real_mmap(addr,n,prot,flags,fd,off);
    CHECK(!addr && !off && flags==MAP_SHARED && prot==(PROT_READ|PROT_WRITE));
    int i=fd-BUF;
    CHECK(i>=0 && i<8 && n==mem[i].size && !mem[i].data);
    mem[i].data=calloc(1,n);
    CHECK(mem[i].data);
    return mem[i].data;
}

void *__wrap_mmap64(void *addr, size_t n, int prot, int flags, int fd, int64_t off)
{
    CHECK(!off);
    return __wrap_mmap(addr,n,prot,flags,fd,0);
}

int __wrap_munmap(void *p, size_t n)
{
    for (int i=0;i<8;++i) if (mem[i].data==p) {
        CHECK(n==mem[i].size);
        free(p);
        mem[i].data=NULL;
        return 0;
    }
    return __real_munmap(p,n);
}

static uint8_t *device_bytes(uint32_t bus, size_t n)
{
    unsigned i=(bus-BUS)/STEP, offset=(bus-BUS)%STEP;
    CHECK(i<8 && mem[i].live && offset<mem[i].size && n<=mem[i].size-offset);
    return mem[i].data+offset;
}

#ifdef ORVE_TEST_BENCH
static int bench_active, corrupt_result;

/* A 64x48 CLI fixture. Decode bus addresses from the submitted job, including
 * the input and final output of the three-node Canny chain. */
static void bench_model(uint32_t *w)
{
    uint32_t regs[58]={0};
    if (w[11]) {
        CHECK(w[9]==3);
        memcpy(regs+22,device_bytes(w[8]+16,128),128);
        memcpy(regs+34,device_bytes(w[8]+2*304+16+4*12,4),4);
        w=regs;
        CHECK(w[22]==2 && w[40]==(100u|(260u<<16)));
    }
    if (w[22]==10 || w[22]==13 || w[22]==20) {
        test_pixel_model(w,device_bytes);
        return;
    }
    CHECK(w[27]==0x002f003f && (w[28]&65535)==64);
    if (w[22]==4) {
        CHECK(w[38]==2 && w[39]==18);
        /* Two isolated squares, equal scores, descending y then x. */
        const unsigned x[]={53,46,13,6};
        uint32_t v[8];
        for (unsigned i=0;i<8;++i)
            v[i]=x[i%4]|((i<4 ? 12u : 5u)<<11)|(255u<<22);
        if (corrupt_result) v[7]^=1;
        memcpy(device_bytes(w[36],sizeof v),v,sizeof v);
        w[43]=8;
        return;
    }
    openrve_cv r={.width=64,.height=48,.kernel={3,{-1,0,1,-2,0,2,-1,0,1}}};
    cv_plane src[2]={{device_bytes(w[30],64*48),64}};
    cv_plane dst[2]={{NULL,64}};
    switch (w[22]) {
    case 2:
        r.op=OPENRVE_CANNY;
        r.params.canny.low=100;
        r.params.canny.high=260;
        break;
    case 8:
        r.op=OPENRVE_FILTER;
        r.kernel=(openrve_kernel){3,{1,2,1,2,4,2,1,2,1}};
        r.params.filter.shift=w[38]>>8;
        break;
    case 9:
        r.op=OPENRVE_SOBEL;
        r.params.sobel.depth=OPENRVE_S16;
        dst[0].stride=128;
        dst[1]=(cv_plane){device_bytes(w[35],128*48),128};
        break;
    case 11:
        r.op=OPENRVE_CSC;
        r.params.csc=(openrve_conversion){OPENRVE_NV21,OPENRVE_BGR24,OPENRVE_BT601_LIMITED};
        src[1]=(cv_plane){device_bytes(w[31],64*24),64};
        dst[0].stride=192;
        break;
    case 21:
        r.op=OPENRVE_ORD_STAT_FILTER;
        r.params.rank=OPENRVE_MEDIAN;
        break;
    default: CHECK(0);
    }
    dst[0].p=device_bytes(w[34],48*dst[0].stride);
    CHECK(!cv_reference(&r,src,dst));
    if (corrupt_result) dst[w[22]==9].p[0]^=1;
}
#endif

/* Emulate DMA writes separately from the registers copied back by END. */
static uint32_t readback;
static int interpret_lists;
static void finish(uint32_t *w)
{
    if (skip_dma) return;
    if (interpret_lists) { test_list_model(w,device_bytes); return; }
#ifdef ORVE_TEST_BENCH
    if (bench_active) { bench_model(w); return; }
#endif
    if (w[11]) {
        /* Fetch the private DMA list at completion, after the caller may
         * already have dropped all references and reused the request. */
        CHECK(w[11]==1 && w[10]==1 && (w[9]==2 || w[9]==3));
        for (unsigned i=0;i<w[9];++i) {
            uint32_t n[76];
            uint32_t base=w[8]+304*i;
            memcpy(n,device_bytes(base,sizeof n),sizeof n);
            CHECK(n[0]==base+304 && n[2]==base+16 && n[3]==base+144);
            CHECK(n[1]==(i<<16)+(i+1==w[9]?6:4));
            if (n[4]==6) {
                CHECK(w[9]==2 && n[20]==OPENRVE_SQSUM && n[11]==96);
                CHECK(n[12]==BUS && n[13]==BUS+5120 && n[16]==BUS+512);
                CHECK((n[10]>>16)==256);
                memset(device_bytes(n[16],4096),i ? 0x52 : 0x51,4096);
            } else CHECK(n[4]==(w[9]==2 ? (i?14u:9u) : 2u));
            CHECK(n[9]==0x000f001f);
            for (unsigned k=12;k<=17;++k) if (n[k]) CHECK(device_bytes(n[k],16));
            if (n[4]!=6 && i+1==w[9]) memset(device_bytes(n[16],512),0x52,512);
        }
        return;
    }
    if (w[22]==11) {
        CHECK(w[38]==0x333);
        for (unsigned i=0;i<3;++i) {
            CHECK(device_bytes(w[30+i],512));
            memset(device_bytes(w[34+i],512),17+(int)i,512);
        }
        return;
    }
    if (w[22]==8) {
        /* 3x3 identity, intentionally a very small DMA model. */
        CHECK(!w[38] && !w[39] && w[44]==1 && w[27]==0x000f001f);
        for (unsigned y=0;y<16;++y)
            memcpy(device_bytes(w[34]+y*(w[28]>>16),32),
                   device_bytes(w[30]+y*(w[28]&65535),32),32);
        return;
    }
    switch (w[22]) {
    case 17:
        CHECK(!w[38] && !w[43]);
        for (unsigned i=0;i<6;++i) w[38+i]=i+1;
        return;
    case 4:
        if (!w[38]) w[41]=readback;
        else {
            const uint32_t packed[]={7u|(13u<<11)|(255u<<22),31u|(15u<<11)|(4u<<22)};
            memcpy(device_bytes(w[36],sizeof packed),packed,sizeof packed);
            w[43]=readback;
        }
        return;
    case 0:
        CHECK((w[32]==BUS+8192 && w[46]==BUS+12288) ||
              (w[32]==BUS+12288 && w[46]==BUS+8192));
        w[45]=readback;
        return;
    case 3: {
        uint8_t *table=device_bytes(w[36],3072);
        memset(table,0,3072);
        const uint32_t fields[]={13,4u|(20u<<16),7u|(13u<<16)};
        table[0]=3;
        table[5]=1;
        memcpy(table+12*254,fields,sizeof fields);
        CHECK(w[30]==w[35] && w[31]==w[34]);
        *device_bytes(w[35],512)=254;
        return;
    }
    case 7:
        memset(device_bytes(w[34],512),0x77,512);
        return;
    case 19:
        CHECK(*device_bytes(w[30],512)==0x77);
        CHECK(w[34]!=w[35]);
        memset(device_bytes(w[34],64),0x11,64);
        memset(device_bytes(w[35],64),0x22,64);
        return;
    }
    if (w[22]!=5) {
        test_pixel_model(w,device_bytes);
        return;
    }
    unsigned i=(w[38]-BUS)/STEP;
    CHECK(i<8 && mem[i].live);
    uint8_t *d=mem[i].data;
    uint32_t base=BUS+i*STEP;
    CHECK(w[38]==base+layout.table[PREV] && w[34]==base+layout.table[NEXT]);
    CHECK(w[35]==base+layout.table[STATUS] && w[36]==base+layout.table[ERROR_Q7]);
    uint16_t err=1234;
    unsigned count=(w[44]>>8)&65535;
    CHECK(count && count<=layout.capacity);
    for (unsigned j=0; j<count; ++j) {
        d[w[35]-base+j]=bad_status ? 255 : 1;
        memcpy(d+w[36]-base+j*2,&err,2);
        ++err;
    }
    if (bad_guard) d[layout.guard[3]]=0;
}

int __wrap_poll(struct pollfd *p, nfds_t n, int ms)
{
    CHECK(n==1 && p->fd>=0 && p->fd<8 && active[p->fd] && p->events==POLLIN);
    if (wait_error) { errno=EINTR; return -1; }
    if (!ms) return 0;
    finish(pending[p->fd]);
    signaled[p->fd]=kept[p->fd];
    p->revents=POLLIN;
    return 1;
}

int __wrap_ioctl(int fd, unsigned long op, ...)
{
    va_list args;
    va_start(args,op);
    void *data=va_arg(args,void *);
    va_end(args);
    if (op==interrupt_op) {
        interrupt_op=0;
        ++interrupts;
        if (op==ORVE_END) atomic_store(&configuring,0);
        errno=EINTR;
        return -1;
    }
    if (op==ORVE_VERSION) {
        CHECK(fd==DEV);
        *(orve_version *)data=(orve_version){.major=version,.revision=6};
        return 1;
    }
    if (op==ORVE_DEVICES) {
        CHECK(fd==DEV);
        ((orve_devices *)data)->count=cores;
        return 1;
    }
    if (op==ORVE_ALLOC) {
        ++allocations;
        orve_alloc *a=data;
        CHECK(fd==HEAP && !(a->length%4096) && a->length<=STEP);
        for (int i=0;i<8;++i) if (!mem[i].live) {
            a->fd=BUF+i;
            mem[i].size=(size_t)a->length;
            mem[i].live=1;
            mem[i].initialized=0;
            return 0;
        }
        CHECK(0);
    }
    if (op==ORVE_PHYS) {
        orve_phys *p=data;
        CHECK(fd==HEAP);
        p->base=phys ? phys : BUS+STEP*(p->fd-BUF);
        return 0;
    }
    if (op==ORVE_PARTIAL) {
        orve_partial *p=data;
        CHECK(fd>=BUF && fd<BUF+8 && mem[fd-BUF].live);
        CHECK((p->flags==3 || p->flags==7) && p->length &&
              p->offset+p->length<=mem[fd-BUF].size);
        if (!mem[fd-BUF].initialized) {
            CHECK(p->flags==7 && !p->offset && p->length==mem[fd-BUF].size);
            mem[fd-BUF].initialized=1;
        }
        if (fail_sync && !--fail_sync) { errno=EIO; return -1; }
        return 0;
    }
    CHECK(fd==DEV);
    if (op==ORVE_START) {
        if (bad_id) { *(uint32_t *)data=UINT32_MAX; return 0; }
        CHECK(!atomic_exchange(&configuring,1));
        *(uint32_t *)data=++starts;
        sched_yield();
        return 0;
    }
    if (op==ORVE_CANCEL) {
        for (unsigned i=0;i<8;++i) if (kept[i] && kept[i]==*(uint32_t *)data) {
            CHECK(active[i] && signaled[i]==kept[i]);
            kept[i]=signaled[i]=0;
            ++releases;
            if (fail_release) { errno=EFAULT; return -1; }
            return 0;
        }
        CHECK(*(uint32_t *)data==(unsigned)starts);
        ++cancels;
        atomic_store(&configuring,0);
        if (fail_cancel) { errno=EFAULT; return -1; }
        return 0;
    }
    orve_job *j=data;
    CHECK(j->id==(unsigned)starts && j->input==-1 && j->words==58);
    uint32_t *w=(uint32_t *)(uintptr_t)j->data;
    if (op==ORVE_CONFIG) {
        CHECK(j->count==1 && !j->mode && (w[11]==1 ? w[18]==0 : w[18]==1));
        if (fail_cmd) { errno=EINVAL; return -1; }
        memcpy(saved,w,sizeof saved);
        return 0;
    }
    CHECK(op==ORVE_END && j->count==0 && j->keep==(unsigned)(j->mode==2 && !legacy_fd) && !memcmp(w,saved,sizeof saved));
    if (fail_end) { errno=EFAULT; return -1; }
    if (j->mode==4) {
        pthread_mutex_lock(&gate);
        if (hold_end) {
            in_end=1;
            pthread_cond_signal(&cond);
            struct timespec limit;
            CHECK(!clock_gettime(CLOCK_REALTIME,&limit));
            limit.tv_sec+=5;
            while (hold_end) CHECK(!pthread_cond_timedwait(&cond,&gate,&limit));
        }
        pthread_mutex_unlock(&gate);
        finish(w);
    }
    else {
        CHECK(j->mode==2);
        if (!no_fence) {
            int i=0;
            while (i<8 && active[i]) ++i;
            CHECK(i<8);
            active[i]=1;
            kept[i]=j->keep ? j->id : 0;
            signaled[i]=0;
            ++fences;
            j->output=i;
            memcpy(pending[i],w,sizeof saved);
        }
    }
    atomic_store(&configuring,0);
    return 0;
}

static openrve_point point={128,256}, guess={256,384};
static openrve_lk_request req={0,1,10,32,100,1,&point,&guess};
static openrve_lk_config cfg={.width=64,.height=48,.max_level=1,.capacity=2};
static uint8_t lk_pixels[48][67];
static openrve_plane planes[]={{&lk_pixels[0][0],67,sizeof lk_pixels},{&lk_pixels[0][0],67,sizeof lk_pixels}};

static openrve_lk *ready(openrve_ctx *ctx)
{
    openrve_lk *lk;
    CHECK(!openrve_lk_create(ctx,&cfg,&lk));
    CHECK(openrve_lk_submit(lk,&req)==-ENODATA);
    CHECK(!openrve_lk_upload(lk,0,planes,2));
    CHECK(!openrve_lk_upload(lk,1,planes,2));
    return lk;
}

static void *loop(void *arg)
{
    openrve_track out;
    for (int i=0;i<200;++i) {
        CHECK(!openrve_lk_run(arg,&req,&out,1));
        CHECK(out.point.x==guess.x && out.point.y==guess.y && out.status==1 && out.error==1234);
    }
    return NULL;
}

static void full_workspace(openrve_ctx *ctx)
{
    openrve_lk_config odd={.width=65,.height=47,.max_level=3,.capacity=500};
    openrve_plane inputs[4];
    openrve_point points[500];
    openrve_track tracks[500];
    for (unsigned i=0;i<4;++i)
        inputs[i]=(openrve_plane){&lk_pixels[0][0],67,sizeof lk_pixels};
    inputs[3].bytes=67*4+8; /* exact size for the last requested row */
    for (int i=0;i<500;++i) points[i]=(openrve_point){i*10,i*9};
    openrve_lk_request r={1,500,20,2047,255,0,points,NULL};
    openrve_lk *lk;
    CHECK(!orve_plan(&odd,&layout));
    CHECK(!openrve_lk_create(ctx,&odd,&lk));
    CHECK(openrve_lk_upload(lk,0,inputs,3)==-EINVAL);
    CHECK(!openrve_lk_upload(lk,0,inputs,4));
    inputs[3].bytes--;
    CHECK(openrve_lk_upload(lk,1,inputs,4)==-EINVAL);
    inputs[3].bytes++;
    CHECK(!openrve_lk_upload(lk,1,inputs,4));
    CHECK(openrve_lk_run(lk,&r,tracks,499)==-EINVAL);
    CHECK(!openrve_lk_submit(lk,&r));
    CHECK(saved[30]==BUS+layout.slot[1] && saved[39]==BUS);
    memset(points,0,sizeof points);
    CHECK(!openrve_lk_wait(lk,10,tracks,500));
    for (int i=0;i<500;++i) {
        CHECK(tracks[i].point.x==i*10 && tracks[i].point.y==i*9);
        CHECK(tracks[i].status==1 && tracks[i].error==1234+i);
    }
    r.count=501;
    CHECK(openrve_lk_submit(lk,&r)==-EINVAL);
    CHECK(!openrve_lk_destroy(lk));
}

static void pixel_runtime(void)
{
    openrve_ctx *ctx;
    openrve_buf *a,*b,*d;
    CHECK(!openrve_open(&ctx));
    CHECK(!openrve_buf_alloc(ctx,4096,&a));
    CHECK(!openrve_buf_alloc(ctx,4096,&b));
    CHECK(!openrve_buf_alloc(ctx,4096,&d));
    openrve_pixels r={.op=OPENRVE_HIST,.width=32,.height=16,
                      .src={a,0,32},.aux={b,0,32},.dst={d,64,0}};
    void *ptr;
    CHECK(!openrve_buf_begin(a,0,512,&ptr));
    memset(ptr,47,512);
    CHECK(!openrve_buf_end(a,0,512));
    CHECK(!openrve_buf_begin(d,0,4096,&ptr));
    memset(ptr,0xfd,4096);
    CHECK(!openrve_buf_end(d,0,4096));
    int before=starts;
    for (int i=1;i<=2;++i) {
        fail_sync=i;
        CHECK(openrve_pixels_run(ctx,&r)==-EIO && starts==before);
    }
    for (int i=0;i<2;++i) {
        CHECK(!openrve_pixels_run(ctx,&r));
        CHECK(!openrve_buf_begin(d,0,4096,&ptr));
        uint8_t *out=ptr;
        CHECK(out[63]==0xfd && out[1088]==0xfd);
        for (unsigned j=0;j<256;++j) {
            uint32_t n;
            memcpy(&n,out+64+4*j,4);
            CHECK(n==(j==47 ? 512u : 0u));
        }
        CHECK(!openrve_buf_end(d,0,4096));
    }
    r.op=OPENRVE_XOR;
    r.dst.stride=32;
    openrve_fence *f;
    r.dst.buf=a;
    CHECK(openrve_pixels_submit(ctx,&r,&f)==-EINVAL && !f && starts==before+2);
    r.dst.buf=d;
    CHECK(!openrve_buf_begin(b,0,512,&ptr));
    memset(ptr,0x55,512);
    CHECK(!openrve_buf_end(b,0,512));
    CHECK(!openrve_pixels_submit(ctx,&r,&f) && openrve_fence_fd(f)==FENCE);
    CHECK(openrve_fence_wait(f,0)==-ETIMEDOUT && openrve_fence_destroy(f)==-EBUSY);
    wait_error=1;
    CHECK(openrve_fence_wait(f,5)==-EINTR && fences==1);
    wait_error=0;
    openrve_close(ctx);
    openrve_buf_free(a);
    openrve_buf_free(b);
    CHECK(mem[0].live && mem[1].live && devices==1);
    CHECK(!openrve_fence_wait(f,10) && !devices && !fences && !mem[0].live && !mem[1].live);
    CHECK(openrve_fence_fd(f)==-ENOENT && openrve_fence_wait(f,0)==-ENOENT);
    CHECK(!openrve_fence_destroy(f));
    CHECK(!openrve_buf_begin(d,64,512,&ptr));
    for (unsigned i=0;i<512;++i) CHECK(((uint8_t *)ptr)[i]==(47^0x55));
    CHECK(!openrve_buf_end(d,64,512));

    /* Multiple views can share an allocation. Each acquired reference must
     * be dropped exactly once, even if the kernel returns no usable fd. */
    CHECK(!openrve_open(&ctx));
    r.src=(openrve_view){d,0,32};
    r.aux=(openrve_view){d,512,32};
    r.dst=(openrve_view){d,1024,32};
    CHECK(openrve_pixels_submit(ctx,&r,&f)==-EINVAL && !f);
    openrve_buf_free(d);
    CHECK(!openrve_buf_alloc(ctx,4096,&d));
    r.src.buf=r.aux.buf=r.dst.buf=d;
    CHECK(!openrve_pixels_submit(ctx,&r,&f));
    CHECK(!openrve_fence_wait(f,-1) && !openrve_fence_destroy(f));
    CHECK(!openrve_buf_alloc(ctx,4096,&a));
    CHECK(!openrve_buf_alloc(ctx,4096,&b));
    r.src.buf=a;
    no_fence=1;
    CHECK(openrve_pixels_submit(ctx,&r,&f)==-EIO && !f);
    no_fence=0;
    CHECK(openrve_buf_export_fd(a)==-EIO && !exported);
    CHECK(openrve_buf_begin(a,0,1,&ptr)==-EIO && !ptr);
    CHECK(openrve_buf_begin(d,0,1,&ptr)==-EIO && !ptr);
    CHECK(openrve_pixels_run(ctx,&r)==-EIO);
    r.op=OPENRVE_HIST;
    r.dst=(openrve_view){b,1024,0};
    CHECK(!openrve_buf_begin(b,1024,1024,&ptr));
    memset(ptr,0x55,1024);
    CHECK(!openrve_buf_end(b,1024,1024));
    CHECK(openrve_pixels_run(ctx,&r)==-EIO);
    CHECK(!openrve_buf_begin(b,1024,1024,&ptr));
    CHECK(((uint8_t *)ptr)[0]==0x55 && ((uint8_t *)ptr)[1023]==0x55);
    CHECK(!openrve_buf_end(b,1024,1024));
    openrve_buf_free(a);
    openrve_buf_free(d);
    CHECK(mem[0].live && mem[1].live);
    r.op=OPENRVE_DMA;
    r.params.dma.mode=OPENRVE_FILL8;
    r.dst.buf=b;
    r.src.buf=r.aux.buf=NULL;
    CHECK(!openrve_pixels_run(ctx,&r));
    openrve_buf_free(b);
    openrve_close(ctx);
    for (int i=0;i<8;++i) CHECK(!mem[i].live);
    CHECK(!devices && !heaps && !fences);
}

static void *sync_worker(void *arg)
{
    openrve_ctx *ctx=arg;
    openrve_buf *buf;
    CHECK(!openrve_buf_alloc(ctx,1024,&buf));
    openrve_pixels r={.op=OPENRVE_DMA,.width=32,.height=16,
                      .src={buf,0,32},.dst={buf,512,32}};
    CHECK(!openrve_pixels_run(ctx,&r));
    openrve_buf_free(buf);
    return NULL;
}

static void independent_refs(void)
{
    openrve_ctx *ctx;
    CHECK(!openrve_open(&ctx));
    pthread_t worker;
    pthread_mutex_lock(&gate);
    in_end=0;
    hold_end=1;
    CHECK(!pthread_create(&worker,NULL,sync_worker,ctx));
    while (!in_end) pthread_cond_wait(&cond,&gate);
    /* The worker is now inside END, holding the submission mutex. */
    CHECK(pthread_mutex_trylock(&ctx->lock)==EBUSY);
    orve_retain(ctx);
    openrve_close(ctx);
    CHECK(atomic_load(&ctx->refs)==1 && devices==1);
    hold_end=0;
    pthread_cond_signal(&cond);
    pthread_mutex_unlock(&gate);
    CHECK(!pthread_join(worker,NULL));
    openrve_close(ctx);
    CHECK(!devices && !heaps && !mem[0].live);
}

static void interruptions(void)
{
    openrve_ctx *ctx;
    openrve_buf *a,*b;
    void *ptr;
    interrupt_op=ORVE_VERSION;
    CHECK(!openrve_open(&ctx) && !interrupt_op);
    openrve_close(ctx);
    interrupt_op=ORVE_DEVICES;
    CHECK(!openrve_open(&ctx) && !interrupt_op);
    interrupt_op=ORVE_ALLOC;
    CHECK(!openrve_buf_alloc(ctx,4096,&a) && !interrupt_op);
    interrupt_op=ORVE_PHYS;
    CHECK(!openrve_buf_alloc(ctx,4096,&b) && !interrupt_op);
    interrupt_op=ORVE_PARTIAL;
    CHECK(!openrve_buf_begin(a,0,32,&ptr) && !interrupt_op);
    interrupt_op=ORVE_PARTIAL;
    CHECK(!openrve_buf_end(a,0,32) && !interrupt_op);

    CHECK(openrve_buf_export_fd(NULL)==-EINVAL);
    dup_error=EMFILE;
    CHECK(openrve_buf_export_fd(a)==-EMFILE);
    dup_error=EINTR;
    int fd=openrve_buf_export_fd(a);
    CHECK(fd==42 && !close(fd) && mem[0].live);
    openrve_pixels r={.op=OPENRVE_DMA,.width=32,.height=16,
                      .src={a,0,32},.dst={a,512,32}};
    int before=starts, cancels_before=cancels;
    interrupt_op=ORVE_START;
    CHECK(!openrve_pixels_run(ctx,&r) && starts==before+1 && interrupts==7);
    interrupt_op=ORVE_CONFIG;
    CHECK(openrve_pixels_run(ctx,&r)==-EINTR && cancels==cancels_before+1);
    interrupt_op=ORVE_END;
    CHECK(openrve_pixels_run(ctx,&r)==-EINTR && starts==before+3);
    CHECK(cancels==cancels_before+1 && interrupts==9);
    CHECK(openrve_buf_export_fd(a)==-EIO && openrve_pixels_run(ctx,&r)==-EIO);
    openrve_buf_free(a);
    CHECK(mem[0].live);
    r.src.buf=r.dst.buf=b;
    CHECK(!openrve_pixels_run(ctx,&r));
    fd=openrve_buf_export_fd(b);
    openrve_buf_free(b);
    openrve_close(ctx);
    CHECK(exported && fd==42 && !close(fd));
    CHECK(!devices && !heaps && !mem[0].live && !mem[1].live);
}

static void sessions(void)
{
    openrve_ctx *ctx,*other;
    openrve_buf *a,*b;
    CHECK(!openrve_open(&ctx) && !openrve_open(&other));
    CHECK(!openrve_buf_alloc(ctx,8192,&a));
    CHECK(!openrve_buf_alloc(other,8192,&b));
    int before=starts;
    openrve_fence *f=NULL;
    openrve_pixels h={.op=OPENRVE_HIST,.width=32,.height=16,
                      .src={a,0,32},.dst={b,512,0}};
    mem[1].data[512]=99;
    CHECK(openrve_pixels_submit(ctx,&h,&f)==-EINVAL && !f && mem[1].data[512]==99);
    CHECK(openrve_pixels_run(other,&h)==-EINVAL && mem[1].data[512]==99);
    openrve_feature n={.op=OPENRVE_NCC,.width=32,.height=16,
                       .src={a,0,32},.aux={b,0,32},.dst={a,512,0}};
    CHECK(openrve_feature_run(ctx,&n)==-EINVAL);
    openrve_cv c={.op=OPENRVE_CANNY,.width=32,.height=16,.kernel={3,{[4]=1}},
                   .src={{a,0,32}},.dst={{a,512,32}},.scratch={b,1024,0}};
    CHECK(openrve_cv_submit(ctx,&c,&f)==-EINVAL && !f && starts==before);
    c.scratch.buf=a;
    CHECK(!openrve_cv_run(ctx,&c) && starts==before+1);
    /* END can also fail before an async fence reaches userspace. Neither
     * the input allocation nor its executable command page may be reused. */
    int cancelled=cancels;
    interrupt_op=ORVE_END;
    CHECK(openrve_cv_submit(ctx,&c,&f)==-EINTR && !f && cancels==cancelled);
    CHECK(starts==before+2 && openrve_buf_export_fd(a)==-EIO);
    for (unsigned i=0;i<ORVE_LIST_SLOTS;++i) CHECK(!atomic_load(&ctx->lists[i]));
    CHECK(openrve_cv_run(ctx,&c)==-EIO && starts==before+2);
    openrve_buf_free(a);
    openrve_buf_free(b);
    openrve_close(other);
    openrve_close(ctx);
    for (int i=0;i<8;++i) CHECK(!mem[i].live);
}

static void list_pressure(void)
{
    openrve_ctx *ctx;
    openrve_buf *buf;
    CHECK(!openrve_open(&ctx));
    CHECK(!openrve_buf_alloc(ctx,65536,&buf));
    openrve_fence *jobs[ORVE_LIST_SLOTS+1];
    int before=allocations;
    for (unsigned i=0;i<=ORVE_LIST_SLOTS;++i) {
        size_t at=i*8192;
        openrve_cv r={.op=OPENRVE_CANNY,.width=32,.height=16,.kernel={3,{[4]=1}},
                      .src={{buf,at,32}},.dst={{buf,at+512,32}},.scratch={buf,at+1024,0}};
        CHECK(!openrve_cv_submit(ctx,&r,&jobs[i]));
        CHECK(openrve_fence_wait(jobs[i],0)==-ETIMEDOUT);
        CHECK(allocations==before+(int)i+1);
    }
    for (int i=ORVE_LIST_SLOTS;i>=0;--i) {
        CHECK(!openrve_fence_wait(jobs[i],1) && !openrve_fence_destroy(jobs[i]));
        CHECK(mem[0].data[i*8192+512]==0x52);
    }
    unsigned live=0;
    for (int i=1;i<8;++i) live+=mem[i].live;
    CHECK(live==ORVE_LIST_SLOTS);
    openrve_buf_free(buf);
    openrve_close(ctx);
    for (int i=0;i<8;++i) CHECK(!mem[i].live);
}

static void cv_runtime(void)
{
    openrve_ctx *ctx;
    openrve_buf *buf;
    openrve_fence *f=NULL;
    CHECK(!openrve_open(&ctx));
    CHECK(!openrve_buf_alloc(ctx,8192,&buf));
    openrve_cv r={.op=OPENRVE_FILTER,.width=32,.height=16,.kernel={3,{[4]=1}},
                  .src={{buf,0,32}},.dst={{buf,512,32},{buf,2048,32}},
                  .scratch={buf,3072,0}};
    void *p;
    CHECK(!openrve_buf_begin(buf,0,512,&p));
    for (int i=0;i<512;++i) ((uint8_t *)p)[i]=(uint8_t)i;
    CHECK(!openrve_buf_end(buf,0,512));
    CHECK(!openrve_cv_run(ctx,&r));
    openrve_pixels t={.op=OPENRVE_THRESH,.src=r.dst[0],.dst={buf,1024,32},
                      .width=32,.height=16,.params.thresh={100,200,7,{3,5,7}}};
    CHECK(!openrve_pixels_run(ctx,&t));
    openrve_pixels hist={.op=OPENRVE_HIST,.src=t.dst,.dst={buf,1536,0},
                         .width=t.width,.height=t.height};
    CHECK(!openrve_pixels_submit(ctx,&hist,&f));
    CHECK(!openrve_fence_wait(f,10) && !openrve_fence_destroy(f));
    CHECK(!openrve_buf_begin(buf,1536,1024,&p));
    uint32_t bins[256];
    memcpy(bins,p,sizeof bins);
    for (unsigned i=0;i<256;++i)
        CHECK(bins[i]==(i==3 ? 202u : i==5 ? 200u : i==7 ? 110u : 0u));
    CHECK(!openrve_buf_end(buf,1536,1024));
    CHECK(!openrve_buf_begin(buf,1024,512,&p));
    for (int i=0;i<512;++i)
        CHECK(((uint8_t *)p)[i]==(i%256<=100?3:i%256<=200?5:7));
    CHECK(!openrve_buf_end(buf,1024,512));

    openrve_cv sq={.op=OPENRVE_INTEG,.width=32,.height=16,
                   .src={{buf,0,32}},.dst={{buf,512,256}},.scratch={buf,5120,0},
                   .params.integral=OPENRVE_SQSUM};
    int baseline=allocations;
    CHECK(!openrve_cv_submit(ctx,&sq,&f) && mem[1].live);
    CHECK(openrve_fence_wait(f,0)==-ETIMEDOUT && mem[1].live);
    CHECK(!openrve_fence_wait(f,10) && !openrve_fence_destroy(f) && mem[1].live);
    CHECK(!openrve_buf_begin(buf,512,4096,&p) && ((uint8_t *)p)[4095]==0x52);
    CHECK(!openrve_buf_end(buf,512,4096));
    r.op=OPENRVE_CANNY;
    r.params.canny.high=123;
    int before=starts;
    CHECK(openrve_cv_submit(NULL,&r,&f)==-EINVAL && !f);
    CHECK(openrve_cv_submit(ctx,&r,NULL)==-EINVAL);
    for (int fault=1;fault<=2;++fault) {
        fail_sync=fault;
        CHECK(openrve_cv_submit(ctx,&r,&f)==-EIO && !f && mem[1].live);
    }
    CHECK(starts==before);
    int previous=cancels;
    fail_cmd=1;
    CHECK(openrve_cv_submit(ctx,&r,&f)==-EINVAL && !f && mem[1].live);
    fail_cmd=0;
    CHECK(cancels==previous+1);
    CHECK(!openrve_cv_run(ctx,&r) && mem[1].live);
    for (int pass=0;pass<20;++pass) CHECK(!openrve_cv_run(ctx,&r));
    CHECK(!openrve_buf_begin(buf,512,512,&p) && ((uint8_t *)p)[511]==0x52);
    CHECK(!openrve_buf_end(buf,512,512));
    r.op=OPENRVE_MAG_AND_ANG;
    r.dst[0].stride=64;
    CHECK(!openrve_cv_submit(ctx,&r,&f));
    CHECK(openrve_fence_wait(f,0)==-ETIMEDOUT && openrve_fence_destroy(f)==-EBUSY);
    CHECK(allocations==baseline+1);
    memset(&r,0,sizeof r);
    openrve_buf_free(buf);
    openrve_close(ctx);
    CHECK(mem[0].live && mem[1].live && devices==1);
    CHECK(!openrve_fence_wait(f,10) && !openrve_fence_destroy(f));
    CHECK(!mem[0].live && !mem[1].live && !devices);

    CHECK(!openrve_open(&ctx));
    r=(openrve_cv){.op=OPENRVE_CSC,.width=32,.height=16,
                   .params.csc={OPENRVE_RGB_PLANAR,OPENRVE_HSV_PLANAR,OPENRVE_BT601_LIMITED}};
    openrve_buf *b[6];
    for (unsigned i=0;i<6;++i) {
        CHECK(!openrve_buf_alloc(ctx,512,b+i));
        (i<3?r.src:r.dst)[i%3].buf=b[i];
    }
    CHECK(!openrve_cv_submit(ctx,&r,&f));
    for (unsigned i=0;i<6;++i) openrve_buf_free(b[i]);
    CHECK(!openrve_fence_wait(f,1) && !openrve_fence_destroy(f));
    for (unsigned i=0;i<6;++i) CHECK(!mem[i].live);

    CHECK(!openrve_buf_alloc(ctx,8192,&buf));
    r=(openrve_cv){.op=OPENRVE_CANNY,.width=32,.height=16,.kernel={3,{[4]=1}},
                    .src={{buf,0,32}},.dst={{buf,512,32}},.scratch={buf,1024,0}};
    no_fence=1;
    CHECK(openrve_cv_submit(ctx,&r,&f)==-EIO && !f);
    no_fence=0;
    CHECK(openrve_buf_begin(buf,0,1,&p)==-EIO);
    for (unsigned i=0;i<ORVE_LIST_SLOTS;++i) CHECK(!atomic_load(&ctx->lists[i]));
    openrve_buf_free(buf);
    CHECK(mem[0].live && mem[1].live);
    openrve_close(ctx);
    for (int i=0;i<8;++i) CHECK(!mem[i].live);
    CHECK(!devices && !heaps && !fences);
}

static void feature_runtime(void)
{
    openrve_ctx *ctx;
    openrve_buf *buf;
    openrve_fence *f=NULL;
    CHECK(!openrve_open(&ctx));
    CHECK(!openrve_buf_alloc(ctx,20480,&buf));
    openrve_feature r={.op=OPENRVE_NCC,.width=32,.height=16,.src={buf,0,32},
                       .aux={buf,512,0},.dst={buf,4096,0},.scratch={buf,8192,0},
                       .extra={buf,1024,0}};
    uint8_t *base=device_bytes(BUS,20480);
    memset(base+4096,0xaa,33);
    int before=starts;
    CHECK(openrve_feature_submit(ctx,&r,&f)==-ENOTSUP && !f && starts==before);
    CHECK(openrve_feature_submit(ctx,&r,NULL)==-EINVAL);
    fail_end=1;
    CHECK(openrve_feature_run(ctx,&r)==-EFAULT && base[4096]==0xaa);
    fail_end=0;
    for (int i=1;i<=2;++i) {
        fail_sync=i;
        CHECK(openrve_feature_run(ctx,&r)==-EIO);
    }
    CHECK(!openrve_feature_run(ctx,&r));
    openrve_ncc_stats stats;
    memcpy(&stats,base+4096,sizeof stats);
    CHECK(stats.dot==UINT64_C(0x200000001) && stats.energy_a==UINT64_C(0x400000003));
    CHECK(stats.energy_b==UINT64_C(0x600000005) && base[4096+32]==0xaa);
    for (size_t i=24;i<32;++i) CHECK(!base[4096+i]);

    r.op=OPENRVE_ST_CANDIDATES;
    r.dst.offset=1024;
    r.params.st.quality=35;
    readback=513;
    CHECK(openrve_feature_run(ctx,&r)==-EOVERFLOW);
    readback=23;
    CHECK(!openrve_feature_run(ctx,&r));
    r.op=OPENRVE_ST_CORNER;
    r.aux=r.dst;
    r.dst.offset=4096;
    r.params.st.limit=2;
    before=starts;
    CHECK(openrve_feature_submit(ctx,&r,&f)==-ENOTSUP && !f);
    fail_sync=1;
    CHECK(openrve_feature_run(ctx,&r)==-EIO && starts==before);
    base[1024+2048+1]=2;
    CHECK(openrve_feature_run(ctx,&r)==-ERANGE && starts==before);
    base[1024+2048+1]=0;
    readback=3;
    CHECK(openrve_feature_run(ctx,&r)==-EOVERFLOW);
    readback=2;
    CHECK(!openrve_feature_run(ctx,&r) && saved[42]==23 && saved[30]==BUS+1024);
    size_t count;
    openrve_corner points[2]={{0}};
    CHECK(openrve_corners_read(r.dst,points,1,&count)==-ENOSPC && count==2 && !points[0].x);
    CHECK(!openrve_corners_read(r.dst,points,2,&count) && count==2);
    CHECK(points[0].score==255 && points[0].x==7 && points[0].y==13);
    CHECK(points[1].score==4 && points[1].x==31 && points[1].y==15);
    for (unsigned bit=64;bit<=128;bit*=2) {
        base[4096+7]|=bit;
        points[0].x=999;
        CHECK(openrve_corners_read(r.dst,points,2,&count)==-EIO && !count && points[0].x==999);
        base[4096+7]&=~bit;
    }
    CHECK(!openrve_corners_read(r.dst,points,2,&count) && points[0].x==7);
    base[4096+2001]=2;
    CHECK(openrve_corners_read(r.dst,points,2,&count)==-EOVERFLOW && !count);
    r.op=OPENRVE_ST_SORTED;
    readback=0;
    CHECK(!openrve_feature_run(ctx,&r) && !saved[42]);
    CHECK(!openrve_corners_read(r.dst,NULL,0,&count) && !count);

    r.op=OPENRVE_GMM;
    r.aux.offset=512;
    r.params.gmm=(openrve_gmm_params){.channels=1,.components=2,.reset=1};
    memset(base+8192+8192,0xff,16);
    CHECK(openrve_feature_submit(ctx,&r,&f)==-ENOTSUP && !f);
    readback=73;
    CHECK(!openrve_feature_run(ctx,&r) && !saved[44] && base[8192+8192]==74);
    r.params.gmm.reset=0;
    readback=1023;
    CHECK(!openrve_feature_run(ctx,&r) && saved[44]==73 && saved[32]==BUS+12288);
    readback=UINT32_MAX;
    CHECK(openrve_feature_run(ctx,&r)==-EOVERFLOW && saved[44]==1023 && saved[32]==BUS+8192);
    before=starts;
    base[16388]=2;
    CHECK(openrve_feature_run(ctx,&r)==-ERANGE && starts==before);
    base[16388]=0;
    base[8192+8192]=1;
    CHECK(openrve_feature_run(ctx,&r)==-ERANGE && starts==before);
    r.params.gmm.reset=1;
    readback=0;
    CHECK(!openrve_feature_run(ctx,&r) && !saved[44] && base[8192+8192]==1);

    r.op=OPENRVE_CCL;
    r.params.ccl.connectivity=4;
    CHECK(!openrve_feature_submit(ctx,&r,&f));
    CHECK(openrve_fence_wait(f,0)==-ETIMEDOUT && !base[0]);
    CHECK(!openrve_fence_wait(f,10) && !openrve_fence_destroy(f) && base[0]==254);
    uint32_t area;
    openrve_region box;
    CHECK(openrve_regions_read(r.dst,NULL,0,&count,&area)==-ENOSPC && count==1 && area==3);
    CHECK(!openrve_regions_read(r.dst,&box,1,&count,NULL) && count==1);
    CHECK(box.label==254 && box.area==13 && box.left==4 && box.right==20);
    CHECK(box.top==7 && box.bottom==13);
    base[4096+5]=2;
    CHECK(openrve_regions_read(r.dst,&box,1,&count,NULL)==-EIO && !count);
    base[4096+5]=1;
    base[4096+4]=255;
    CHECK(openrve_regions_read(r.dst,&box,1,&count,NULL)==-EIO);
    CHECK(!openrve_feature_run(ctx,&r));
    CHECK(!openrve_regions_read(r.dst,&box,1,&count,NULL));

    r.op=OPENRVE_LBP;
    r.params.lbp.mode=OPENRVE_LBP_SIGNED;
    r.params.lbp.threshold=-48;
    CHECK(!openrve_feature_submit(ctx,&r,&f));
    CHECK(!openrve_fence_wait(f,1) && !openrve_fence_destroy(f));
    r.op=OPENRVE_SAD;
    r.src=r.dst;
    r.dst.offset=2048;
    r.params.sad.block=4;
    r.params.sad.output=OPENRVE_SAD_BOTH;
    r.params.sad.depth=OPENRVE_U16;
    CHECK(!openrve_feature_run(ctx,&r) && base[2048]==0x11 && base[1024]==0x22);
    CHECK(!openrve_feature_submit(ctx,&r,&f));
    openrve_buf_free(buf);
    openrve_close(ctx);
    memset(&r,0,sizeof r);
    CHECK(mem[0].live && devices==1 && openrve_fence_destroy(f)==-EBUSY);
    CHECK(!openrve_fence_wait(f,1) && !openrve_fence_destroy(f));
    CHECK(!mem[0].live && !devices && !heaps && !fences);
}

#ifdef ORVE_TEST_INFO
int orve_info_main(int, char **);
#endif
#ifdef ORVE_TEST_BENCH
int orve_bench_main(int, char **);
#endif
#ifdef ORVE_TEST_PIPELINE
int orve_pipeline_main(int, char **);
#endif

/* The real parser and context probe run against wrapped syscalls. Replace
 * only the hardware suites, and check which mode each one receives. */
static int suite_calls;

static int check_suite(openrve_ctx *ctx,const char *mode,const char *expected)
{
    CHECK(ctx && devices==1 && heaps==1 && !strcmp(mode,expected));
    ++suite_calls;
    return 0;
}

static const char *expected_mode;
static char expected_family;
int pixels(openrve_ctx *ctx,const char *mode)
{
    CHECK(expected_family=='p');
    return check_suite(ctx,mode,expected_mode);
}
int optical(openrve_ctx *ctx,const char *mode)
{
    CHECK(expected_family=='l');
    return check_suite(ctx,mode,expected_mode);
}
int vision(openrve_ctx *ctx,const char *mode)
{
    CHECK(expected_family=='c');
    return check_suite(ctx,mode,expected_mode);
}
int features(openrve_ctx *ctx,const char *mode)
{
    CHECK(expected_family=='f');
    return check_suite(ctx,mode,expected_mode);
}

static void board_cli(void)
{
    int before=open_calls;
    char *args[]={"board_check","--help",NULL,NULL,NULL};
    CHECK(!board_command(2,args));
    CHECK(board_command(1,args)==2);
    args[1]="smoke";
    CHECK(board_command(2,args)==2);
    args[1]="--device";
    CHECK(board_command(2,args)==2);
    args[2]="cv-unknown";
    CHECK(board_command(3,args)==2);
    args[2]="smoke";
    args[3]="extra";
    CHECK(board_command(4,args)==2);
    args[3]=NULL;
    args[1]="--other";
    CHECK(board_command(3,args)==2);
    CHECK(open_calls==before && !suite_calls);

    args[1]="--device";
    unavailable=DEV;
    CHECK(board_command(3,args)==1 && open_calls==before+1);
    unavailable=HEAP;
    CHECK(board_command(3,args)==1 && open_calls==before+3);
    CHECK(!devices && !heaps && !suite_calls);
    unavailable=0;
    char *valid[]={"smoke","lk-track","cv-basic","ft-local","export","lk","cv-pool","cv-resident","ft-st","fresh"};
    const char *modes[]={"smoke","lk-track","basic","local","export","lk","pool","resident","st","fresh"};
    for (unsigned i=0;i<sizeof valid/sizeof valid[0];++i) {
        args[2]=valid[i];
        expected_mode=modes[i];
        expected_family="plcfplccfp"[i];
        CHECK(!board_command(3,args) && !devices && !heaps);
    }
    CHECK(suite_calls==10);
}

static void command_lines(void)
{
    board_cli();
#ifdef ORVE_TEST_INFO
    char *info[]={"info","--device",NULL};
    version=2;
    CHECK(orve_info_main(2,info)==1 && !devices);
    version=1;
    CHECK(!orve_info_main(2,info));
#endif
#ifdef ORVE_TEST_BENCH
    char *args[]={"bench","--device","--width","65","--height","49",
                  "--iterations","2","--op","xor",NULL,NULL};
    fail_sync=1;
    CHECK(orve_bench_main(10,args)==1 && !mem[0].live);
    skip_dma=1;
    CHECK(orve_bench_main(10,args)==1 && !mem[0].live);
    skip_dma=0;
    CHECK(!orve_bench_main(10,args));
    args[10]="--async";
    CHECK(!orve_bench_main(11,args));
    args[9]="thresh";
    CHECK(!orve_bench_main(11,args));
    args[9]="copy";
    CHECK(!orve_bench_main(11,args));
    args[10]="--cpu-only";
    CHECK(orve_bench_main(11,args)==2);
    args[1]="--cpu-only";
    args[10]=NULL;
    args[3]="1";
    args[5]="1";
    args[7]="1";
    CHECK(!orve_bench_main(10,args));
    args[3]="4096";
    CHECK(!orve_bench_main(10,args));
    args[3]="4097";
    CHECK(orve_bench_main(10,args)==2);
    args[3]="-1";
    CHECK(orve_bench_main(10,args)==2);
    args[3]="";
    CHECK(orve_bench_main(10,args)==2);
    CHECK(orve_bench_main(3,args)==2);

    char *all[]={"bench","--device","--width","64","--height","48",
                 "--iterations","1","--op","all","--async",NULL};
    bench_active=1;
    CHECK(!orve_bench_main(11,all));
    all[10]=NULL;
    CHECK(!orve_bench_main(10,all));
    corrupt_result=1;
    for (int i=0;i<3;++i) {
        all[9]=i==0 ? "sobel" : i==1 ? "canny" : "st";
        CHECK(orve_bench_main(10,all)==1 && !mem[0].live && !devices && !fences);
    }
    corrupt_result=bench_active=0;
#endif
#ifdef ORVE_TEST_PIPELINE
    char *pipeline[]={"pipeline","--device",NULL};
    no_fence=1;
    CHECK(orve_pipeline_main(2,pipeline)==1 && !mem[0].live);
    no_fence=0;
    CHECK(!orve_pipeline_main(2,pipeline));
#endif
    CHECK(!devices && !heaps && !fences && !mem[0].live);
}

static void batch_lifetime(void)
{
    openrve_ctx *ctx,*other;
    openrve_buf *plane[7],*foreign;
    openrve_fence *f,*second;
    openrve_batch *b;
    CHECK(!openrve_open(&ctx) && !openrve_open(&other));
    CHECK(!openrve_batch_create(ctx,&b));
    CHECK(openrve_batch_run(b)==-EINVAL && openrve_batch_submit(b,&f)==-EINVAL && !f);
    CHECK(!openrve_buf_alloc(other,4096,&foreign));
    CHECK(!openrve_buf_alloc(ctx,4096,plane));
    openrve_pixels step={.op=OPENRVE_DMA,.width=32,.height=16,.src={plane[0],0,0},
        .dst={foreign,0,0}};
    CHECK(openrve_batch_add_pixels(b,&step)==-EINVAL);
    openrve_feature ft={0};
    for (unsigned i=OPENRVE_NCC;i<=OPENRVE_ST_SORTED;++i) {
        if (i==OPENRVE_CCL) continue;
        ft.op=(openrve_feature_op)i;
        CHECK(openrve_batch_add_feature(b,&ft)==-ENOTSUP);
    }
    openrve_buf_free(foreign);
    openrve_close(other);
    step.dst=step.src;
    CHECK(openrve_batch_add_pixels(b,&step)==-EINVAL);
    for (unsigned i=1;i<7;++i) CHECK(!openrve_buf_alloc(ctx,4096,&plane[i]));
    for (unsigned i=0;i<12;++i) {
        step.src.buf=plane[i%7];
        step.dst.buf=plane[(i+1)%7];
        CHECK(!openrve_batch_add_pixels(b,&step));
    }
    openrve_pixels hist=step;
    hist.op=OPENRVE_HIST;
    CHECK(openrve_batch_add_pixels(b,&hist)==-E2BIG);
    CHECK(!openrve_batch_add_pixels(b,&step));
    CHECK(openrve_batch_add_pixels(b,&step)==-E2BIG);
    memset(&step,0,sizeof step);
    int before=starts;
    fail_sync=1;
    CHECK(openrve_batch_run(b)==-EIO && starts==before);
    memset(plane[0]->map,0xab,512);
    CHECK(!openrve_batch_run(b) && saved[9]==13 && starts==before+1);
    CHECK(!memcmp(plane[0]->map,plane[5]->map,512));
    int alloc=allocations;
    memset(plane[0]->map,0x71,512);
    CHECK(!openrve_batch_submit(b,&f) && allocations==alloc);
    CHECK(openrve_batch_run(b)==-EBUSY && openrve_batch_submit(b,&second)==-EBUSY && !second);
    CHECK(openrve_batch_add_pixels(b,&hist)==-EBUSY);
    CHECK(openrve_fence_wait(f,0)==-ETIMEDOUT && openrve_fence_destroy(f)==-EBUSY);
    wait_error=1;
    CHECK(openrve_fence_wait(f,50)==-EINTR && openrve_batch_run(b)==-EBUSY);
    wait_error=0;
    CHECK(!openrve_fence_wait(f,50) && !openrve_fence_destroy(f));
    CHECK(plane[5]->map[0]==0x71 && starts==before+2);
    for (unsigned i=0;i<7;++i) openrve_buf_free(plane[i]);
    CHECK(!openrve_batch_submit(b,&f));
    openrve_batch_destroy(b);
    openrve_close(ctx);
    for (unsigned i=0;i<8;++i) CHECK(mem[i].live);
    CHECK(!openrve_fence_wait(f,1) && !openrve_fence_destroy(f));
    for (unsigned i=0;i<8;++i) CHECK(!mem[i].live);

    for (unsigned fault=0;fault<2;++fault) {
        CHECK(!openrve_open(&ctx) && !openrve_batch_create(ctx,&b));
        CHECK(!openrve_buf_alloc(ctx,4096,plane) && !openrve_buf_alloc(ctx,4096,plane+1));
        step=(openrve_pixels){.op=OPENRVE_DMA,.width=32,.height=16,
            .src={plane[0],0,32},.dst={plane[1],0,32}};
        CHECK(!openrve_batch_add_pixels(b,&step));
        if (fault) {
            interrupt_op=ORVE_END;
            CHECK(openrve_batch_run(b)==-EINTR);
        } else {
            no_fence=1;
            CHECK(openrve_batch_submit(b,&f)==-EIO && !f);
            no_fence=0;
        }
        before=starts;
        CHECK(openrve_batch_run(b)==-EIO && starts==before);
        openrve_batch_destroy(b);
        for (unsigned i=0;i<2;++i) {
            CHECK(atomic_load(&plane[i]->retired));
            openrve_buf_free(plane[i]);
        }
        CHECK(mem[0].live && mem[1].live && mem[2].live);
        for (unsigned i=0;i<ORVE_LIST_SLOTS;++i) CHECK(!atomic_load(&ctx->lists[i]));
        openrve_close(ctx);
        for (unsigned i=0;i<8;++i) CHECK(!mem[i].live);
    }
}

static void batch_nested(void)
{
    openrve_ctx *ctx;
    openrve_batch *b;
    openrve_buf *p;
    CHECK(!openrve_open(&ctx) && !openrve_batch_create(ctx,&b));
    CHECK(!openrve_buf_alloc(ctx,32768,&p));
    openrve_cv r={.width=32,.height=16,.src={{p,0,0}},.dst={{p,512,0},{p,1536,0}},
        .kernel={3,{[4]=1}},.scratch={p,8192,0},.op=OPENRVE_MAG_AND_ANG};
    CHECK(!openrve_batch_add_cv(b,&r));
    r.op=OPENRVE_CANNY;
    r.params.canny.high=120;
    CHECK(!openrve_batch_add_cv(b,&r));
    r.op=OPENRVE_INTEG;
    r.params.integral=OPENRVE_SQSUM;
    CHECK(!openrve_batch_add_cv(b,&r));
    openrve_feature ft={.op=OPENRVE_LBP,.width=32,.height=16,.src={p,0,0},.dst={p,512,0}};
    CHECK(!openrve_batch_add_feature(b,&ft));
    ft.op=OPENRVE_SAD; ft.aux=(openrve_view){p,1024,0};
    ft.params.sad.block=4;
    CHECK(!openrve_batch_add_feature(b,&ft));
    openrve_bg bg={.width=32,.height=16,.src={p,0,0},.model={p,8192,0},
        .frames=20,.diff_min=5,.diff_max=12,.reset=1};
    CHECK(!openrve_batch_add_bg(b,&bg));
    openrve_pyramid py={.width=32,.height=16,.max_level=1,.src={p,0,0},
        .level={{p,512,0},{p,1024,0}},.scratch={p,1536,0}};
    py.level[1].offset=512;
    CHECK(openrve_batch_add_pyramid(b,&py)==-EINVAL);
    py.level[1].offset=1024;
    py.scratch.offset=1024;
    CHECK(openrve_batch_add_pyramid(b,&py)==-EINVAL);
    py.scratch.offset=32768-496;
    CHECK(openrve_batch_add_pyramid(b,&py)==-ERANGE);
    py.scratch.offset=1536;
    CHECK(!openrve_batch_add_pyramid(b,&py));
    CHECK(openrve_batch_add_pyramid(b,&py)==-E2BIG);
    /* Inspect headers before completion, including relocated inner tails. */
    openrve_fence *f;
    CHECK(!openrve_batch_submit(b,&f));
    const unsigned ops[]={9,14,2,2,2,6,6,7,19,1,10,8,10};
    CHECK(saved[9]==13);
    for (unsigned i=0;i<13;++i) {
        uint32_t base=saved[8]+304*i;
        uint32_t node[76];
        memcpy(node,device_bytes(base,304),304);
        CHECK(node[0]==base+304 && node[1]==(i<<16)+(i==12?6:4));
        CHECK(node[2]==base+16 && node[3]==base+144 && node[4]==ops[i]);
        if (i>=2 && i<=4) CHECK((node[20]>>24)==i-1);
    }
    skip_dma=1;
    CHECK(!openrve_fence_wait(f,1) && !openrve_fence_destroy(f));
    skip_dma=0;
    openrve_batch_destroy(b);
    openrve_buf_free(p);
    openrve_close(ctx);
}

static void external_lifetime(void)
{
    openrve_ctx *ctx,*other;
    openrve_buf *a,*b,*foreign;
    openrve_lk *lk;
    openrve_track track;
    CHECK(!openrve_open(&ctx) && !openrve_open(&other));
    openrve_lk_config c=cfg;
    c.stride[0][0]=80;
    CHECK(!openrve_lk_create_external(ctx,&c,&lk));
    CHECK(mem[0].size==4096);
    CHECK(openrve_lk_upload(lk,0,planes,2)==-ENOTSUP);
    CHECK(openrve_lk_run(lk,&req,&track,1)==-ENODATA);
    CHECK(!openrve_buf_alloc(ctx,4608,&a) && !openrve_buf_alloc(ctx,4608,&b));
    CHECK(!openrve_buf_alloc(other,4608,&foreign));
    openrve_view v[]={{a,0,80},{a,3840,32}};
    CHECK(openrve_lk_bind(lk,2,v,2)==-EINVAL && openrve_lk_bind(lk,0,v,1)==-EINVAL);
    CHECK(!openrve_lk_bind(lk,0,v,2) && atomic_load(&a->refs)==3);
    v[1].buf=foreign;
    CHECK(openrve_lk_bind(lk,0,v,2)==-EINVAL && atomic_load(&a->refs)==3);
    openrve_pyramid py={.width=64,.height=48,.max_level=1,.src={a,0,80},
        .level={{a,0,80},{foreign,0,32}},.scratch={b,0,0}};
    CHECK(openrve_pyramid_run(ctx,&py)==-EINVAL);
    v[1].buf=b; v[0].buf=b;
    v[0].stride=64;
    CHECK(openrve_lk_bind(lk,0,v,2)==-EINVAL);
    v[1].offset++;
    CHECK(openrve_lk_bind(lk,1,v,2)==-EINVAL);
    v[1].offset=3856;
    CHECK(openrve_lk_bind(lk,1,v,2)==-ERANGE);
    v[1].offset=3840;
    CHECK(!openrve_lk_bind(lk,1,v,2));
    CHECK(!openrve_lk_submit(lk,&req));
    CHECK(saved[28]==(80u|(64u<<16)) && saved[30]==a->bus && saved[40]==b->bus+3840);
    CHECK(openrve_lk_bind(lk,1,v,2)==-EBUSY && openrve_lk_destroy(lk)==-EBUSY);
    openrve_buf_free(a);
    openrve_buf_free(b);
    CHECK(openrve_lk_wait(lk,0,&track,1)==-ETIMEDOUT);
    CHECK(!openrve_lk_wait(lk,5,&track,1));
    openrve_lk_request reverse=req;
    reverse.prev_slot=1;
    CHECK(!openrve_lk_run(lk,&reverse,&track,1));
    CHECK(saved[28]==(64u|(80u<<16)) && saved[39]==a->bus);
    no_fence=1;
    CHECK(openrve_lk_submit(lk,&req)==-EIO);
    no_fence=0;
    CHECK(atomic_load(&a->retired) && atomic_load(&b->retired));
    CHECK(!openrve_lk_destroy(lk) && mem[0].live && mem[1].live && mem[2].live);
    openrve_close(ctx);
    openrve_buf_free(foreign);
    openrve_close(other);
}

/* The bins are still live input to an earlier node. Clearing them on
 * the host at append or submission would silently corrupt the saved copy. */
static void histogram_order(openrve_ctx *ctx)
{
    openrve_buf *p;
    openrve_batch *b;
    CHECK(!openrve_buf_alloc(ctx,2048,&p));
    CHECK(!openrve_batch_create(ctx,&b));
    openrve_pixels r={.op=OPENRVE_DMA,.width=32,.height=32,.src={p,0,0},.dst={p,1024,0}};
    memset(p->map,45,1024);
    CHECK(!openrve_batch_add_pixels(b,&r));
    r.op=OPENRVE_HIST;
    r.src.offset=1024;
    r.dst.offset=0;
    CHECK(!openrve_batch_add_pixels(b,&r));
    for (unsigned i=0;i<2;++i) {
        unsigned x=45+7*i;
        if (i) memset(p->map,(int)x,1024);
        CHECK(!openrve_batch_run(b) && saved[9]==3);
        uint32_t expected[256]={0};
        expected[x]=1024;
        CHECK(!memcmp(p->map,expected,1024));
        for (unsigned j=0;j<1024;++j) CHECK(p->map[1024+j]==x);
    }
    openrve_batch_destroy(b);
    openrve_buf_free(p);
}

static void short_jobs(openrve_ctx *ctx)
{
    openrve_buf *buf;
    CHECK(!openrve_buf_alloc(ctx,1024,&buf));
    openrve_pixels r={.op=OPENRVE_DMA,.width=32,.height=16,
                      .src={buf,0,0},.dst={buf,512,0}};
    openrve_fence *f;
    int before=releases;
    CHECK(!openrve_pixels_submit(ctx,&r,&f));
    CHECK(openrve_fence_wait(f,0)==-ETIMEDOUT && releases==before);
    wait_error=1;
    CHECK(openrve_fence_wait(f,5)==-EINTR && releases==before);
    wait_error=0;
    CHECK(!openrve_fence_wait(f,5) && releases==before+1);
    CHECK(openrve_fence_wait(f,5)==-ENOENT && !openrve_fence_destroy(f));
    CHECK(!openrve_pixels_submit(ctx,&r,&f));
    fail_release=1;
    CHECK(openrve_fence_wait(f,5)==-EFAULT && releases==before+2);
    fail_release=0;
    CHECK(openrve_fence_fd(f)==-ENOENT && !openrve_fence_destroy(f));
    legacy_fd=1;
    ctx->info.driver_revision=5;
    CHECK(!openrve_pixels_submit(ctx,&r,&f));
    CHECK(!openrve_fence_wait(f,5) && releases==before+2);
    CHECK(!openrve_fence_destroy(f));
    legacy_fd=0;
    ctx->info.driver_revision=6;
    openrve_buf_free(buf);
}

static void linked_runtime(void)
{
    openrve_ctx *ctx;
    CHECK(!openrve_open(&ctx));
    interpret_lists=1;
    batch_lifetime();
    batch_nested();
    external_lifetime();
    histogram_order(ctx);
    short_jobs(ctx);
    int before=starts;
    CHECK(!next_suite(ctx,"mini-batch") && starts-before==24);
    before=starts;
    CHECK(!next_suite(ctx,"mini-pyramid") && starts-before==16);
    before=starts;
    CHECK(!next_suite(ctx,"batch") && starts-before==24);
    before=starts;
    CHECK(!next_suite(ctx,"pyramid") && starts-before==19);
    before=starts;
    CHECK(!next_suite(ctx,"transforms") && starts-before==32+129+16);
    before=starts;
    CHECK(!next_suite(ctx,"bg") && starts-before==64+4*25);
    before=starts;
    CHECK(!next_suite(ctx,"nested") && starts-before==9);
    openrve_close(ctx);
    CHECK(!devices && !heaps && !fences);
    for (int i=0;i<8;++i) CHECK(!mem[i].live);
}

int main(int argc,char **argv)
{
    if (argc==2 && !strcmp(argv[1],"--lists")) { linked_runtime(); return 0; }
    CHECK(ORVE_VERSION==0x80207201u && ORVE_DEVICES==0x80a47202u);
    CHECK(ORVE_START==0x80047205u && ORVE_CONFIG==0xc0a87207u);
    CHECK(ORVE_END==0xc0a87206u && ORVE_CANCEL==0xc0047208u);
    CHECK(ORVE_ALLOC==0xc0184800u && ORVE_PHYS==0xc0104801u && ORVE_PARTIAL==0x40106202u);
    command_lines();
    independent_refs();
    interruptions();
    sessions();
    list_pressure();
    pixel_runtime();
    cv_runtime();
    feature_runtime();
    openrve_ctx *ctx;
    version=2; CHECK(openrve_open(&ctx)==-ENOTSUP && !ctx && !devices);
    version=1; cores=0; CHECK(openrve_open(&ctx)==-ENODEV && !devices);
    cores=1; CHECK(!openrve_open(&ctx));
    openrve_info v;
    CHECK(!openrve_get_info(ctx,&v) && v.driver_revision==6);
    openrve_buf *buf;
    phys=0xfffff000;
    CHECK(openrve_buf_alloc(ctx,4097,&buf)==-ERANGE && !buf && !mem[0].live);
    fail_sync=1;
    CHECK(openrve_buf_alloc(ctx,4095,&buf)==-EIO && !buf && !mem[0].live && !mem[0].data);
    interrupt_op=ORVE_PARTIAL;
    CHECK(!openrve_buf_alloc(ctx,4095,&buf));
    CHECK(mem[0].initialized && !interrupt_op);
    void *ptr;
    CHECK(!openrve_buf_begin(buf,4094,1,&ptr) && ptr==mem[0].data+4094);
    CHECK(!openrve_buf_end(buf,4094,1));
    CHECK(openrve_buf_begin(buf,SIZE_MAX,1,&ptr)==-EINVAL && !ptr);
    CHECK(openrve_buf_end(buf,1,SIZE_MAX)==-EINVAL && openrve_buf_end(buf,4095,1)==-EINVAL);
    openrve_buf_free(buf);
    CHECK(openrve_buf_alloc(ctx,SIZE_MAX,&buf)==-EOVERFLOW);
    phys=0;
    full_workspace(ctx);
    CHECK(!orve_plan(&cfg,&layout));
    lk_pixels[47][63]=11;
    openrve_lk *lk=ready(ctx);
    CHECK(mem[0].data[47*64+63]==11);
    openrve_track out={0};
    planes[0].pitch=SIZE_MAX;
    CHECK(openrve_lk_upload(lk,0,planes,2)==-EINVAL);
    planes[0].pitch=67;
    CHECK(!openrve_lk_run(lk,&req,&out,1) && out.point.x==guess.x);
    point.x=-1;
    CHECK(openrve_lk_submit(lk,&req)==-ERANGE);
    point.x=64*128-1;
    guess.y=48*128;
    CHECK(openrve_lk_submit(lk,&req)==-ERANGE);
    req.use_init_flow=0;
    CHECK(!openrve_lk_run(lk,&req,&out,1) && out.point.x==point.x);
    guess.y=384; req.use_init_flow=1;
    fail_sync=2;
    CHECK(openrve_lk_upload(lk,0,planes,2)==-EIO);
    CHECK(openrve_lk_submit(lk,&req)==-ENODATA);
    CHECK(!openrve_lk_upload(lk,0,planes,2));
    int previous=cancels;
    bad_id=1; CHECK(openrve_lk_submit(lk,&req)==-EIO && cancels==previous);
    bad_id=0; fail_cmd=1;
    CHECK(openrve_lk_submit(lk,&req)==-EINVAL && cancels==previous+1);
    fail_cmd=0; fail_end=1;
    CHECK(openrve_lk_submit(lk,&req)==-EFAULT && cancels==previous+2);
    fail_end=0;
    out.error=99;
    for (int i=1;i<=4;++i) {
        int before=starts;
        fail_sync=i;
        CHECK(openrve_lk_run(lk,&req,&out,1)==-EIO && out.error==99);
        CHECK(starts==before+(i>2));
    }
    bad_status=1; CHECK(openrve_lk_run(lk,&req,&out,1)==-EIO && out.error==99);
    bad_status=0; bad_guard=1;
    CHECK(openrve_lk_run(lk,&req,&out,1)==-EOVERFLOW && out.error==99);
    bad_guard=0;
    CHECK(!openrve_lk_submit(lk,&req) && openrve_lk_fence_fd(lk)==0);
    CHECK(openrve_lk_wait(lk,0,&out,1)==-ETIMEDOUT && fences==1);
    CHECK(openrve_lk_wait(lk,1,&out,0)==-EINVAL && fences==1);
    CHECK(openrve_lk_destroy(lk)==-EBUSY && openrve_lk_submit(lk,&req)==-EBUSY);
    CHECK(openrve_lk_upload(lk,1,planes,2)==-EBUSY);
    wait_error=1; CHECK(openrve_lk_wait(lk,2,&out,1)==-EINTR);
    wait_error=0; CHECK(!openrve_lk_wait(lk,-1,&out,1) && out.error==1234 && !fences);
    CHECK(openrve_lk_wait(lk,-1,&out,1)==-ENOENT);
    openrve_lk *other=ready(ctx);
    pthread_t t[2];
    CHECK(!pthread_create(t,NULL,loop,lk) && !pthread_create(t+1,NULL,loop,other));
    CHECK(!pthread_join(t[0],NULL) && !pthread_join(t[1],NULL));
    no_fence=1;
    CHECK(openrve_lk_submit(lk,&req)==-EIO && openrve_lk_run(lk,&req,&out,1)==-EIO);
    CHECK(!openrve_lk_destroy(lk) && mem[0].live);
    openrve_close(ctx);
    CHECK(devices==1 && !openrve_lk_run(other,&req,&out,1));
    fail_end=fail_cancel=1;
    CHECK(openrve_lk_run(other,&req,&out,1)==-EFAULT && mem[1].live);
    CHECK(!openrve_lk_destroy(other) && !devices && !heaps && !fences);
    for (int i=0;i<8;++i) CHECK(!mem[i].live);
    puts("mock Linux: DMA bounds, cache faults, linked CV, feature readback, job lifecycle, fences and 400 threaded runs passed");
    return 0;
}
