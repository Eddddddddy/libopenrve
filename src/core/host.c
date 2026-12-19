// SPDX-License-Identifier: MIT
#include "internal.h"

/* Non-Linux builds still provide the full link interface for host tests. */
int orve_device_open(openrve_ctx *ctx) { (void)ctx; return -ENOTSUP; }
void orve_device_close(openrve_ctx *ctx) { (void)ctx; }
int orve_allocate(openrve_ctx *ctx, openrve_buf *b)
{
    (void)ctx; (void)b; return -ENOTSUP;
}
void orve_release(openrve_buf *b) { (void)b; }
int orve_sync(openrve_buf *b, uint32_t off, uint32_t size, int end)
{
    (void)b; (void)off; (void)size; (void)end; return -ENOTSUP;
}
int orve_execute(openrve_ctx *ctx, orve_packet *packet, orve_ticket *fence, int *uncertain)
{
    (void)ctx; (void)packet; (void)fence; (void)uncertain; return -ENOTSUP;
}
int orve_wait(openrve_ctx *ctx, orve_ticket *ticket, int ms, int *completed)
{
    (void)ctx; (void)ticket; (void)ms; (void)completed; return -ENOTSUP;
}
