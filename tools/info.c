// SPDX-License-Identifier: MIT
#include <openrve/openrve.h>
#include <stdio.h>
#include <string.h>

int main(int argc, char **argv)
{
    if (argc==2 && !strcmp(argv[1],"--help")) {
        puts("Usage: openrve-info [--offline | --device | --version]\n"
             "Default: print build and workspace sizes without opening any device.\n"
             "--device also queries the RVE driver and checks that the CMA heap opens.");
        return 0;
    }
    if (argc==2 && !strcmp(argv[1],"--version")) {
        puts("openrve-info " OPENRVE_VERSION);
        return 0;
    }
    int probe=argc==2 && !strcmp(argv[1],"--device");
    if (argc>1 && !(probe || (argc==2 && !strcmp(argv[1],"--offline")))) {
        fputs("Invalid arguments. Try openrve-info --help\n",stderr);
        return 2;
    }

    printf("libopenrve %s, %zu-bit process, backend ",OPENRVE_VERSION,sizeof(void *)*8);
#ifdef __linux__
    puts("Linux");
#else
    puts("host (offline only)");
#endif
    openrve_feature r={.op=OPENRVE_ST_SORTED,.width=640,.height=400,.params.st={32,200,7}};
    openrve_feature_sizes sizes;
    if (openrve_feature_query(&r,&sizes)) return 1;
    printf("640x400 ST sorted: %zu bytes scratch, %zu bytes output\n",sizes.scratch,sizes.dst);
    r=(openrve_feature){.op=OPENRVE_GMM,.width=640,.height=400,
                        .params.gmm={.channels=1,.components=3,.reset=1}};
    if (openrve_feature_query(&r,&sizes)) return 1;
    printf("640x400 gray GMM (3 components): %zu bytes model storage\n",sizes.scratch);
    if (!probe) {
        puts("Offline. Use --device on a compatible target to query the driver.");
        return 0;
    }
    openrve_ctx *ctx=NULL;
    openrve_info v;
    int rc=openrve_open(&ctx);
    if (!rc) rc=openrve_get_info(ctx,&v);
    openrve_close(ctx);
    if (rc) {
        fprintf(stderr,"RVE probe failed: %s. Check /dev/rve and /dev/dma_heap/cma.\n",strerror(-rc));
        return 1;
    }
    printf("Driver %u.%u.%u, hardware [%x]%x.%x, CMA heap opened\n",
           v.driver_major,v.driver_minor,v.driver_revision,v.product,v.hw_major,v.hw_minor);
    return 0;
}
