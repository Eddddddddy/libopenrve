// SPDX-License-Identifier: MIT
#ifndef ORVE_CV_H
#define ORVE_CV_H
#include "pixels.h"

/* Each list entry has a four-word header, a 32-word configuration
 * starting at register 22 and a 40-word hardware readback area. */
enum { ORVE_NODE_WORDS = 76, ORVE_STAGES = 3 };
typedef struct {
    orve_pixel_job job;
    uint32_t nodes[ORVE_STAGES][ORVE_NODE_WORDS];
} orve_cv_job;

int orve_cv_pack(const openrve_cv *r, openrve_buf *list, orve_cv_job *out);
int orve_cv_nodes(const openrve_cv *r, orve_cv_job *out);
int orve_list_take(openrve_ctx *ctx, openrve_buf **out);
int orve_transform_pack(const openrve_transform *r, orve_pixel_job *job);
int orve_bg_pack(const openrve_bg *r, orve_pixel_job *job);
#endif
