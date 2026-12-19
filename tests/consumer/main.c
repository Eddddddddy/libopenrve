// SPDX-License-Identifier: MIT
#include <openrve/openrve.h>
#include <errno.h>

int main(void)
{
    openrve_pyramid p={.width=640,.height=400,.max_level=3};
    size_t n;
    if (openrve_pyramid_scratch_size(&p,&n) || n!=256000) return 1;
    openrve_batch *b=NULL;
    if (openrve_batch_create(NULL,&b)!=-EINVAL || b) return 1;
    openrve_cv r={.op=OPENRVE_CANNY,.width=640,.height=400};
    size_t size;
    if (openrve_cv_scratch_size(&r,&size) || size!=1280016) return 1;
#ifdef __linux__
    return openrve_buf_export_fd(NULL)!=-EINVAL;
#else
    return openrve_buf_export_fd(NULL)!=-ENOTSUP;
#endif
}
