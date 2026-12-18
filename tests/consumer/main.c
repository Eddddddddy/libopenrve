// SPDX-License-Identifier: MIT
#include <openrve/openrve.h>
#include <errno.h>

int main(void)
{
    openrve_cv r={.op=OPENRVE_CANNY,.width=640,.height=400};
    size_t size;
    if (openrve_cv_scratch_size(&r,&size) || size!=1280016) return 1;
#ifdef __linux__
    return openrve_buf_export_fd(NULL)!=-EINVAL;
#else
    return openrve_buf_export_fd(NULL)!=-ENOTSUP;
#endif
}
