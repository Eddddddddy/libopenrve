// SPDX-License-Identifier: MIT
#include "internal.h"
#include "abi.h"
#include <fcntl.h>
#include <poll.h>
#include <sys/mman.h>
#include <unistd.h>

/* Only for calls that cannot have queued a job on EINTR. */
static int retry_ioctl(int fd, unsigned long op, void *arg)
{
    int rc;
    do { rc = ioctl(fd, op, arg); } while (rc < 0 && errno == EINTR);
    return rc;
}

int orve_device_open(openrve_ctx *ctx)
{
    long page = sysconf(_SC_PAGESIZE);
    if (page < ORVE_LINE || (page & (page - 1)) || (uint64_t)page > UINT32_MAX)
        return -ENOTSUP;
    ctx->page = (uint32_t)page;
    ctx->device = open("/dev/rve", O_RDWR | O_CLOEXEC);
    if (ctx->device < 0) return -errno;
    orve_version v = {0};
    orve_devices hw = {0};
    if (retry_ioctl(ctx->device, ORVE_VERSION, &v) < 0 ||
        retry_ioctl(ctx->device, ORVE_DEVICES, &hw) < 0) return -errno;
    if (v.major != 1) return -ENOTSUP;
    if (!hw.count || hw.count > 5) return -ENODEV;
    ctx->info = (openrve_info){v.major, v.minor, v.revision, hw.item[0].major,
                               hw.item[0].minor, hw.item[0].product};
    ctx->heap = open("/dev/dma_heap/cma", O_RDWR | O_CLOEXEC);
    return ctx->heap < 0 ? -errno : 0;
}

void orve_device_close(openrve_ctx *ctx)
{
    if (ctx->device >= 0) close(ctx->device);
    if (ctx->heap >= 0) close(ctx->heap);
}

int orve_allocate(openrve_ctx *ctx, openrve_buf *b)
{
    orve_alloc a = {.length = b->mapped, .flags = O_RDWR | O_CLOEXEC};
    if (retry_ioctl(ctx->heap, ORVE_ALLOC, &a) < 0) return -errno;
    b->fd = (int)a.fd;
    orve_phys p = {.fd = a.fd};
    if (retry_ioctl(ctx->heap, ORVE_PHYS, &p) < 0) return -errno;
    int rc = orve_range(p.base, b->mapped, ctx->page);
    if (rc) return rc;
    b->bus = (uint32_t)p.base;
    void *mem = mmap(NULL, b->mapped, PROT_READ | PROT_WRITE, MAP_SHARED, b->fd, 0);
    if (mem == MAP_FAILED) return -errno;
    b->map = mem;
    /* The cached CMA heap zeroes pages through the CPU. Finish that write
     * before publishing the allocation: otherwise dirty zero lines can evict
     * over the first DMA output, even if the caller never maps that view. */
    return orve_sync(b, 0, b->mapped, 1);
}

void orve_release(openrve_buf *b)
{
    if (b->map) munmap(b->map, b->mapped);
    if (b->fd >= 0) close(b->fd);
}

int orve_sync(openrve_buf *b, uint32_t off, uint32_t n, int end)
{
    /* RK full sync walks attached devices. RVE never attaches the dma-buf.
     * The partial form synchronizes the actual physical range, even for [0,n). */
    orve_partial region = {.flags = end ? 7 : 3, .offset = off, .length = n};
    return retry_ioctl(b->fd, ORVE_PARTIAL, &region) < 0 ? -errno : 0;
}

int orve_execute(openrve_ctx *ctx, orve_packet *packet, orve_ticket *fence, int *uncertain)
{
    int fd = ctx->device;
    orve_job j = {.words = ORVE_WORDS, .data = (uintptr_t)packet,
                  .input = -1, .output = -1, .count = 1};
    if (retry_ioctl(fd, ORVE_START, &j.id) < 0) return -errno;
    if (!j.id || j.id > INT32_MAX) return -EIO;
    if (ioctl(fd, ORVE_CONFIG, &j) < 0) {
        int rc = -errno;
        ioctl(fd, ORVE_CANCEL, &j.id);
        return rc;
    }
    j.mode = fence ? 2 : 4;
    /* On 1.0.6 a short job can finish before END copies out its fence
     * number. Keep the context alive through that copy and the wait. */
    j.keep = fence && ctx->info.driver_minor == 0 && ctx->info.driver_revision == 6;
    j.count = 0;
    if (ioctl(fd, ORVE_END, &j) < 0) {
        int rc = -errno;
        /* The tested BSP waits uninterruptibly and maps failed commits to
         * EFAULT. On an unexpected EINTR we cannot infer completion on
         * another BSP. Never replay END or reset a potentially running job. */
        if (rc == -EINTR) {
            *uncertain = 1;
            return rc;
        }
        /* Failed commits skip auto-release on this driver. */
        if (ioctl(fd, ORVE_CANCEL, &j.id) < 0) *uncertain = 1;
        return rc;
    }
    if (fence) {
        if (j.output < 0) {
            /* Failure to allocate the fd does not prevent scheduling. */
            *uncertain = 1;
            return -EIO;
        }
        *fence = (orve_ticket){j.output, j.keep ? j.id : 0};
    }
    return 0;
}

int orve_wait(openrve_ctx *ctx, orve_ticket *ticket, int ms, int *completed)
{
    struct pollfd p = {.fd = ticket->fd, .events = POLLIN};
    int rc = poll(&p, 1, ms);
    if (rc < 0) return -errno;
    if (!rc) return -ETIMEDOUT;
    if (!(p.revents & POLLIN)) return -EIO;
    *completed = 1;
    rc = (p.revents & (POLLERR | POLLHUP | POLLNVAL)) ? -EIO : 0;
    /* POLLIN proves completion. CANCEL here only drops the kept kernel
     * reference. Never issue it on timeout, EINTR or a missing fence.
     * A failed release is left for session teardown, never retried by ID. */
    if (ticket->id && ioctl(ctx->device, ORVE_CANCEL, &ticket->id) < 0 && !rc)
        rc = -errno;
    close(ticket->fd);
    *ticket = (orve_ticket){.fd=-1};
    return rc;
}
