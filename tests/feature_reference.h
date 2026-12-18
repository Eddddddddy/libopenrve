// SPDX-License-Identifier: MIT
#ifndef ORVE_FEATURE_REFERENCE_H
#define ORVE_FEATURE_REFERENCE_H
#include <openrve/openrve.h>

/* Scalar mathematical baselines. Byte strides include any row padding. */
typedef struct { const uint8_t *data; unsigned width, height, stride; } ref_plane;
void ref_lbp(ref_plane a, int absolute, int threshold, uint8_t *out, unsigned pitch);
void ref_sad(ref_plane a, ref_plane b, const openrve_feature *r, void *values,
             unsigned pitch, uint8_t *mask, unsigned mask_pitch);
openrve_ncc_stats ref_ncc(ref_plane a, ref_plane b);
double ref_correlation(openrve_ncc_stats s);
int ref_regions(ref_plane a, unsigned connectivity, unsigned *min_area, unsigned step,
                uint8_t *labels, openrve_region *regions, unsigned capacity);
size_t ref_candidates(ref_plane a, unsigned quality, openrve_corner *points);
size_t ref_select(openrve_corner *points, size_t n, unsigned limit, unsigned distance);
typedef struct { double mean[3], variance, weight; } ref_gaussian;
unsigned ref_gmm(const openrve_gmm_params *p, ref_gaussian *m, const uint8_t *sample,
                 uint8_t *fg, uint8_t *bg);
#endif
