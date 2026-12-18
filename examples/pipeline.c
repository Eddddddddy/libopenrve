// SPDX-License-Identifier: MIT
/* A single allocation. CPU writes one ramp and reads only the histogram. */
#include <openrve/openrve.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

enum { width=256, height=64, frame=width*height, table=256*sizeof(uint32_t) };

static int pipeline(openrve_ctx *ctx, openrve_buf *pool)
{
    void *ptr;
    int rc=openrve_buf_begin(pool,0,frame,&ptr);
    if (rc) return rc;
    for (size_t i=0;i<frame;++i) ((uint8_t *)ptr)[i]=(uint8_t)i;
    rc=openrve_buf_end(pool,0,frame);
    if (rc) return rc;

    openrve_pixels threshold={
        .op=OPENRVE_THRESH,.width=width,.height=height,
        .src={pool,0,width},.dst={pool,frame,width},
        .params.thresh={127,255,7,{0,255,255}}
    };
    rc=openrve_pixels_run(ctx,&threshold);
    if (rc) return rc;

    openrve_pixels histogram={
        .op=OPENRVE_HIST,.width=width,.height=height,
        .src=threshold.dst,.dst={pool,2*frame,0}
    };
    openrve_fence *fence=NULL;
    rc=openrve_pixels_submit(ctx,&histogram,&fence);
    if (rc) return rc;
    /* Borrowed descriptor for an event loop. wait consumes it on completion. */
    printf("Hist submitted, fence fd %d\n",openrve_fence_fd(fence));
    rc=openrve_fence_wait(fence,0);
    while (rc==-ETIMEDOUT || rc==-EINTR) rc=openrve_fence_wait(fence,-1);
    int cleanup=openrve_fence_destroy(fence);
    if (rc || cleanup) return rc ? rc : cleanup;

    uint32_t bins[256];
    rc=openrve_buf_begin(pool,2*frame,table,&ptr);
    if (rc) return rc;
    memcpy(bins,ptr,table);
    rc=openrve_buf_end(pool,2*frame,table);
    if (rc) return rc;
    for (unsigned i=0;i<256;++i)
        if (bins[i]!=(i==0 || i==255 ? frame/2u : 0)) return -EIO;
    printf("Verified 256 bins, black=%u white=%u\n",bins[0],bins[255]);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc!=2 || strcmp(argv[1],"--device")) {
        puts("Usage: openrve-pipeline --device\n"
             "Run a synchronous threshold and an asynchronous histogram in one CMA pool.");
        return argc==1 || (argc==2 && !strcmp(argv[1],"--help")) ? 0 : 2;
    }
    openrve_ctx *ctx=NULL;
    openrve_buf *pool=NULL;
    int rc=openrve_open(&ctx);
    if (!rc) rc=openrve_buf_alloc(ctx,2*frame+table,&pool);
    if (!rc) rc=pipeline(ctx,pool);
    openrve_buf_free(pool);
    openrve_close(ctx);
    if (rc) fprintf(stderr,"Pipeline failed: %s\n",strerror(-rc));
    return rc ? 1 : 0;
}
