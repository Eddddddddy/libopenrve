// SPDX-License-Identifier: MIT
#ifndef ORVE_FEATURE_H
#define ORVE_FEATURE_H
#include "pixels.h"

enum { ORVE_CORNER_BYTES=4*OPENRVE_MAX_CORNERS+16, ORVE_REGION_BYTES=3072 };
typedef struct {
    orve_pixel_job job;
    openrve_feature_sizes sizes;
    uint32_t next_bank;
} orve_feature_job;

/* No CPU mappings needed to construct or validate a job. Only two operations
 * consume a counter from a previous job. Patch it after resolving all views. */
int orve_feature_pack(const openrve_feature *r, orve_feature_job *out);
int orve_feature_counter(const openrve_feature *r, orve_feature_job *job, uint32_t count);
#endif
