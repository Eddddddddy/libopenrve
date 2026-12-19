// SPDX-License-Identifier: MIT
#ifndef ORVE_INTERNAL_H
#define ORVE_INTERNAL_H

#include "openrve/openrve.h"
#include <errno.h>
#include <pthread.h>
#include <stdatomic.h>

enum { ORVE_WORDS = 58, ORVE_LINE = 64, ORVE_LIST_SLOTS = 4 };
typedef struct { uint32_t word[ORVE_WORDS]; } orve_packet;
typedef struct { int fd; uint32_t id; } orve_ticket;
_Static_assert(sizeof(orve_packet) == 232, "RVE command size");
_Static_assert(sizeof(openrve_point) == 8, "point format");

struct openrve_buf {
    int fd;
    uint8_t *map;
    uint32_t bus, size, mapped;
    atomic_uint refs, retired;
    uint64_t session;
    int command_list;
    openrve_buf *next;
};

struct openrve_ctx {
    int device, heap;
    uint32_t page;
    atomic_uint refs;
    uint64_t session;
    _Atomic(openrve_buf *) lists[ORVE_LIST_SLOTS];
    pthread_mutex_t lock;
    openrve_info info;
    openrve_buf *retired;
};

int orve_range(uint64_t base, uint64_t length, uint32_t page);
int orve_device_open(openrve_ctx *ctx);
void orve_device_close(openrve_ctx *ctx);
int orve_allocate(openrve_ctx *ctx, openrve_buf *b);
void orve_release(openrve_buf *b);
int orve_sync(openrve_buf *b, uint32_t offset, uint32_t length, int end);
int orve_execute(openrve_ctx *ctx, orve_packet *packet, orve_ticket *fence, int *uncertain);
int orve_wait(openrve_ctx *ctx, orve_ticket *ticket, int ms, int *completed);
int orve_check_buffers(const openrve_ctx *ctx, openrve_buf *const *buffers, unsigned count);
void orve_retain(openrve_ctx *ctx);
int orve_submit(openrve_ctx *ctx, orve_packet *packet,
                openrve_buf *const *buffers, unsigned count, orve_ticket *fence);

#endif
