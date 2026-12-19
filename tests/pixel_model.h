// SPDX-License-Identifier: MIT
#ifndef ORVE_PIXEL_MODEL_H
#define ORVE_PIXEL_MODEL_H
#include <stdint.h>
#include <stddef.h>

/* Resolve one continuous range of synthetic device memory. */
typedef uint8_t *(*test_resolve)(uint32_t address, size_t length);
void test_pixel_model(const uint32_t *words, test_resolve resolve);
void test_list_model(const uint32_t *words, test_resolve resolve);
#endif
