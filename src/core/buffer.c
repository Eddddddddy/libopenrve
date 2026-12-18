// SPDX-License-Identifier: MIT
#include "internal.h"
#include <stdlib.h>
#ifdef __linux__
#include <fcntl.h>
#endif

int orve_range(uint64_t bus, uint64_t n, uint32_t page)
{
    if (!page || (page & (page - 1)) || !bus || bus % page || !n || n % page ||
        bus > UINT32_MAX || n - 1 > UINT32_MAX - bus) return -ERANGE;
    return 0;
}

int openrve_buf_alloc(openrve_ctx *ctx, size_t size, openrve_buf **out)
{
    if (!out) return -EINVAL;
    *out = NULL;
    if (!ctx || !size) return -EINVAL;
    uint32_t mask = ctx->page - 1;
    if (size > UINT32_MAX - mask) return -EOVERFLOW;
    openrve_buf *b = calloc(1, sizeof(*b));
    if (!b) return -ENOMEM;
    atomic_init(&b->refs, 1);
    atomic_init(&b->retired, 0);
    b->fd = -1;
    b->session = ctx->session;
    b->size = (uint32_t)size;
    b->mapped = (b->size + mask) & ~mask;
    int rc = orve_allocate(ctx, b);
    if (rc) {
        openrve_buf_free(b);
        return rc;
    }
    *out = b;
    return 0;
}

int orve_check_buffers(const openrve_ctx *ctx, openrve_buf *const *buffers, unsigned count)
{
    for (unsigned i = 0; i < count; ++i) {
        if (buffers[i]->session != ctx->session) return -EINVAL;
        if (atomic_load(&buffers[i]->retired)) return -EIO;
    }
    return 0;
}

int openrve_buf_export_fd(openrve_buf *b)
{
#ifdef __linux__
    if (!b) return -EINVAL;
    if (atomic_load(&b->retired)) return -EIO;
    int fd;
    do { fd = fcntl(b->fd, F_DUPFD_CLOEXEC, 0); } while (fd < 0 && errno == EINTR);
    return fd < 0 ? -errno : fd;
#else
    (void)b;
    return -ENOTSUP;
#endif
}

static int access_range(openrve_buf *b, size_t offset, size_t n, int end)
{
    if (!b || !n || offset >= b->size || n > b->size - offset) return -EINVAL;
    if (atomic_load(&b->retired)) return -EIO;
    return orve_sync(b, (uint32_t)offset, (uint32_t)n, end);
}

int openrve_buf_begin(openrve_buf *b, size_t offset, size_t n, void **ptr)
{
    if (!ptr) return -EINVAL;
    *ptr = NULL;
    int rc = access_range(b, offset, n, 0);
    if (!rc) *ptr = b->map + offset;
    return rc;
}

int openrve_buf_end(openrve_buf *b, size_t offset, size_t n)
{
    return access_range(b, offset, n, 1);
}

void openrve_buf_free(openrve_buf *b)
{
    if (!b || atomic_fetch_sub(&b->refs, 1) != 1) return;
    orve_release(b);
    free(b);
}
