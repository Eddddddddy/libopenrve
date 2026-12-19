// SPDX-License-Identifier: MIT
#include "board.h"
#include <unistd.h>

/* Reject typos before opening either device or allocating CMA. */
static const char *const suites[]={
    "next-transforms","next-bg","next-pyramid","next-batch","next-nested","next-bench",
    "smoke","export","fresh","fence","sync","both","edge","stress","bench",
    "lk","lk-track","lk-phase","lk-window","lk-cap","lk-frac",
    "cv-filter","cv-sobel","cv-mag","cv-canny","cv-erode","cv-dilate",
    "cv-integ","cv-csc","cv-rank","cv-basic","cv-pool","cv-resident","cv-pipeline","cv-bench",
    "cv-cuts","cv-fences","cv-slopes","cv-switch","cv-blocks","cv-repeat",
    "cv-planar","cv-angle","cv-pitch","cv-order","cv-prefix","cv-colors",
    "cv-coeff","cv-signals","cv-sampling","cv-edges",
    "ft-local","ft-ccl","ft-st","ft-gmm","ft-odd","ft-pipe","ft-bench"
};

static int valid_suite(const char *name)
{
    for (size_t i=0;i<sizeof suites/sizeof suites[0];++i)
        if (!strcmp(name,suites[i])) return 1;
    return 0;
}

void identify_fence(int fd)
{
    static unsigned seen;
    char path[64],dest[128];
    snprintf(path,sizeof path,"/proc/self/fd/%d",fd);
    ssize_t n=readlink(path,dest,sizeof(dest)-1);
    if (n<0) { perror("fence link");exit(2); }
    dest[n]=0;
    if (!seen++) printf("fence fd=%d type=%s\n",fd,dest);
    if (!strstr(dest,"sync_file")) exit(2);
}

int board_command(int argc, char **argv)
{
    if (argc==2 && !strcmp(argv[1],"--help")) {
        puts("Usage: board_check --device SUITE\n"
             "Runs one hardware suite on /dev/rve with /dev/dma_heap/cma.");
        for (size_t i=0;i<sizeof suites/sizeof suites[0];++i)
            printf("%s%s",i%5 ? " " : "\n  ",suites[i]);
        putchar('\n');
        return 0;
    }
    if (argc!=3 || strcmp(argv[1],"--device") || !valid_suite(argv[2])) {
        fputs("Usage: board_check --device SUITE (see --help for suite names)\n",stderr);
        return 2;
    }

    /* openrve_open checks both nodes with O_RDWR and probes the driver. */
    openrve_ctx *ctx;
    int rc=openrve_open(&ctx);
    if (rc) {
        fprintf(stderr,"Cannot initialize RVE: %s. Check the driver and read/write "
                "access to /dev/rve and /dev/dma_heap/cma.\n",strerror(-rc));
        return 1;
    }
    const char *suite=argv[2];
    openrve_info v;
    OK(openrve_get_info(ctx,&v));
    printf("driver=%u.%u.%u hw=%u.%u product=%u suite=%s\n",v.driver_major,
           v.driver_minor,v.driver_revision,v.hw_major,v.hw_minor,v.product,suite);
    if (!strncmp(suite,"next-",5)) rc=next_suite(ctx,suite+5);
    else if (!strncmp(suite,"ft-",3)) rc=features(ctx,suite+3);
    else if (!strncmp(suite,"cv-",3)) rc=vision(ctx,suite+3);
    else if (!strcmp(suite,"lk") || !strncmp(suite,"lk-",3)) rc=optical(ctx,suite);
    else rc=pixels(ctx,suite);
    openrve_close(ctx);
    return rc;
}

#ifndef ORVE_TEST_BOARD
int main(int argc, char **argv)
{
    setvbuf(stdout,NULL,_IOLBF,0);
    return board_command(argc,argv);
}
#endif
