// SPDX-License-Identifier: MIT
#ifndef OPENRVE_EXTENSION_REFERENCE_H
#define OPENRVE_EXTENSION_REFERENCE_H
#include "cv_reference.h"

/* Scalar references. Background learning is a partial model. */
uint8_t ref_reduce(const openrve_transform *r, uint16_t raw);
int ref_transform(const openrve_transform *r, cv_plane src, cv_plane dst[2]);
void ref_downsample(cv_plane src, unsigned w, unsigned h, cv_plane dst);

typedef struct {
    int mean, candidate;
    unsigned age, stable;
} ref_codebook;
void ref_background(const openrve_bg *r, ref_codebook *s, uint8_t sample,
                    uint8_t *foreground, uint8_t *background);
#endif
