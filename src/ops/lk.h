// SPDX-License-Identifier: MIT
#ifndef ORVE_LK_H
#define ORVE_LK_H
#include "core/internal.h"

enum { PREV, NEXT, STATUS, ERROR_Q7, TABLES };
typedef struct {
    uint32_t width, height, last, capacity;
    uint32_t pitch[2][4], offset[2][4], slot[2];
    uint32_t external_bus[2][4];
    uint32_t table[TABLES], guard[TABLES], bytes;
} orve_layout;

int orve_plan(const openrve_lk_config *cfg, orve_layout *layout);
int orve_pack(const orve_layout *layout, uint32_t bus, uint32_t length,
              const openrve_lk_request *req, orve_packet *packet);
#endif
