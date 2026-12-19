// SPDX-License-Identifier: MIT
#ifndef ORVE_BOARD_H
#define ORVE_BOARD_H
#include <openrve/openrve.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define OK(expr) do { int result_=(expr); if (result_) { \
    fprintf(stderr,"%s:%d %s returned %d\n",__FILE__,__LINE__,#expr,result_);exit(2); } } while (0)
static inline uint64_t now_ns(void)
{
    struct timespec t;
    OK(clock_gettime(CLOCK_MONOTONIC,&t));
    return (uint64_t)t.tv_sec*1000000000+t.tv_nsec;
}
int board_command(int argc, char **argv);
void identify_fence(int fd);
int pixels(openrve_ctx *ctx, const char *mode);
int features(openrve_ctx *ctx, const char *mode);
int vision(openrve_ctx *ctx, const char *mode);
int next_suite(openrve_ctx *ctx,const char *name);
int optical(openrve_ctx *ctx, const char *mode);
#endif
