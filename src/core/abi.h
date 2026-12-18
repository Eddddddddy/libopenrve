// SPDX-License-Identifier: MIT
#ifndef ORVE_ABI_H
#define ORVE_ABI_H
#include <stddef.h>
#include <stdint.h>
#include <sys/ioctl.h>

/* Wire layout of the Rockchip 5.10 ioctls. Spell padding explicitly so that
 * the encoded request sizes are independent of the host pointer size. */
typedef struct {
    uint32_t major, minor, revision, product;
    char text[16];
} orve_version;
typedef struct { orve_version item[5]; uint32_t count; } orve_devices;
typedef struct {
    uint32_t words, pad;
    uint64_t data;
    int32_t input, output, count;
    uint32_t id;
    uint8_t priority, padding[3];
    uint32_t mode, keep, spare[31];
} orve_job;
typedef struct {
    uint64_t length;
    uint32_t fd, flags;
    uint64_t options;
} orve_alloc;
typedef struct { uint64_t base; uint32_t fd, pad; } orve_phys;
typedef struct { uint64_t flags; uint32_t offset, length; } orve_partial;

_Static_assert(sizeof(orve_version)==32 && sizeof(orve_devices)==164, "version ABI");
_Static_assert(sizeof(orve_job)==168 && offsetof(orve_job, data)==8 &&
               offsetof(orve_job, mode)==36, "job ABI");
_Static_assert(sizeof(orve_alloc)==24 && sizeof(orve_phys)==16 &&
               sizeof(orve_partial)==16, "DMA ABI");

#define ORVE_VERSION _IOR('r', 1, orve_version)
#define ORVE_DEVICES _IOR('r', 2, orve_devices)
#define ORVE_START   _IOR('r', 5, uint32_t)
#define ORVE_END     _IOWR('r', 6, orve_job)
#define ORVE_CONFIG  _IOWR('r', 7, orve_job)
#define ORVE_CANCEL  _IOWR('r', 8, uint32_t)
#define ORVE_ALLOC   _IOWR('H', 0, orve_alloc)
#define ORVE_PHYS    _IOWR('H', 1, orve_phys)
#define ORVE_PARTIAL _IOW('b', 2, orve_partial)
#endif
