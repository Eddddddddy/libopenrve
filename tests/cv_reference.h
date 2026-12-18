// SPDX-License-Identifier: MIT
#ifndef ORVE_CV_REFERENCE_H
#define ORVE_CV_REFERENCE_H
#include <openrve/openrve.h>

/* Scalar math on ordinary byte planes. Views in the request are
 * deliberately ignored. The test supplies storage and pitches separately. */
typedef struct { uint8_t *p; size_t stride; } cv_plane;
int cv_reference(const openrve_cv *r, const cv_plane *src, cv_plane *dst);
int cv_hysteresis(uint8_t *labels, unsigned w, unsigned h);
#endif
