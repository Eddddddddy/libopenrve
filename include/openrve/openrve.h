// SPDX-License-Identifier: MIT
#ifndef OPENRVE_H
#define OPENRVE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__GNUC__)
#define OPENRVE_API __attribute__((visibility("default")))
#else
#define OPENRVE_API
#endif

typedef struct openrve_ctx openrve_ctx;
typedef struct openrve_buf openrve_buf;
typedef struct openrve_lk openrve_lk;

enum { OPENRVE_LEVELS = 4, OPENRVE_MAX_POINTS = 500 };

typedef struct {
    uint32_t driver_major, driver_minor, driver_revision;
    uint32_t hw_major, hw_minor, product;
} openrve_info;

/* Return 0 or negative errno. Destruction requires exclusive ownership.
 * LK handles retain their context. No function opens hardware on non-Linux. */
OPENRVE_API int openrve_open(openrve_ctx **out);
OPENRVE_API int openrve_get_info(openrve_ctx *ctx, openrve_info *info);
OPENRVE_API void openrve_close(openrve_ctx *ctx);

/* The caller owns a CPU range between begin and matching end. Serialize
 * accesses, including adjacent ranges which might share a cache line.
 * Submit all views to the allocating context. Mixing contexts gives -EINVAL. */
OPENRVE_API int openrve_buf_alloc(openrve_ctx *ctx, size_t size, openrve_buf **out);
OPENRVE_API int openrve_buf_begin(openrve_buf *buf, size_t offset, size_t size, void **ptr);
OPENRVE_API int openrve_buf_end(openrve_buf *buf, size_t offset, size_t size);
/* Duplicate the entire DMA-BUF with close-on-exec, or return negative errno.
 * The caller owns the fd and must synchronize other devices explicitly.
 * Non-Linux builds return -ENOTSUP. Retired buffers return -EIO on Linux. */
OPENRVE_API int openrve_buf_export_fd(openrve_buf *buf);
OPENRVE_API void openrve_buf_free(openrve_buf *buf);

/* Pixel operations. All row pitches and offsets are bytes. A zero stride
 * selects the smallest 16-byte aligned pitch. Views include row padding.
 * Serialize CPU/device access to each used range until completion. */
typedef struct {
    openrve_buf *buf;
    size_t offset;
    uint32_t stride;
} openrve_view;

typedef enum {
    OPENRVE_DMA, OPENRVE_HIST, OPENRVE_MAP, OPENRVE_THRESH,
    OPENRVE_ADD, OPENRVE_SUB, OPENRVE_AND, OPENRVE_OR, OPENRVE_XOR
} openrve_pixel_op;

typedef enum {
    OPENRVE_COPY, OPENRVE_EXTRACT, OPENRVE_FILL3, OPENRVE_FILL8
} openrve_dma_mode;
typedef enum { OPENRVE_MAP_U8, OPENRVE_MAP_S16, OPENRVE_MAP_U16 } openrve_map_type;
typedef enum { OPENRVE_ABSDIFF, OPENRVE_HALF_DIFF } openrve_sub_mode;

typedef struct {
    openrve_dma_mode mode;
    uint32_t segment, take, row_step; /* extract first take bytes per segment */
    uint64_t pattern; /* fill, least significant byte first */
} openrve_dma_options;

enum {
    OPENRVE_REPLACE_LOW = 1, OPENRVE_REPLACE_MIDDLE = 2, OPENRVE_REPLACE_HIGH = 4
};
typedef struct {
    uint32_t low, high;
    uint32_t replace; /* replace selected regions, otherwise preserve input */
    uint32_t value[3]; /* x <= low, low < x <= high, high < x */
} openrve_threshold;

typedef struct {
    openrve_pixel_op op;
    uint32_t width, height; /* input extent, or output extent for fill */
    openrve_view src, aux, dst; /* aux = second input or 256-entry lookup table */
    union {
        openrve_dma_options dma;
        openrve_map_type map;
        openrve_threshold thresh;
        struct { uint32_t a, b; } add; /* Q0.16 weights, output wraps to U8 */
        openrve_sub_mode sub;
    } params;
} openrve_pixels;

typedef struct openrve_fence openrve_fence;

/* U8 input. Output is U8 except Hist (256 uint32_t bins), 16-bit Map,
 * and half-difference (S8). Hist clears its bins before submission.
 * Complete CPU writes with buf_end before submit. Read via buf_begin
 * only after success. Active output must not overlap any input. */
OPENRVE_API int openrve_pixels_run(openrve_ctx *ctx, const openrve_pixels *request);
OPENRVE_API int openrve_pixels_submit(openrve_ctx *ctx, const openrve_pixels *request,
                                      openrve_fence **out);
/* A fence retains the context and buffers. One owner serializes fd/wait/destroy.
 * fd is borrowed. Timeout or EINTR leaves the fence pending for another wait. */
OPENRVE_API int openrve_fence_fd(const openrve_fence *fence);
OPENRVE_API int openrve_fence_wait(openrve_fence *fence, int timeout_ms);
OPENRVE_API int openrve_fence_destroy(openrve_fence *fence); /* -EBUSY if pending */

/* Classic vision operations. Reuse openrve_view and the same fence API.
 * All scalar inputs are U8. CSC has its own plane formats below. */
typedef enum {
    OPENRVE_FILTER, OPENRVE_SOBEL, OPENRVE_MAG_AND_ANG, OPENRVE_CANNY,
    OPENRVE_ERODE, OPENRVE_DILATE, OPENRVE_INTEG, OPENRVE_CSC,
    OPENRVE_ORD_STAT_FILTER
} openrve_cv_op;

typedef enum { OPENRVE_U8, OPENRVE_S8, OPENRVE_U16, OPENRVE_S16 } openrve_depth;
typedef enum { OPENRVE_XY, OPENRVE_X, OPENRVE_Y } openrve_axes;
typedef enum { OPENRVE_SUM, OPENRVE_SQSUM, OPENRVE_COMBINED } openrve_integral;
typedef enum { OPENRVE_MEDIAN, OPENRVE_MAX, OPENRVE_MIN } openrve_rank;

typedef struct {
    uint32_t size; /* 3 or 5. Use the first size*size entries, row-major. */
    int8_t coeff[25];
} openrve_kernel;

typedef enum {
    OPENRVE_YUV420SP, OPENRVE_YUV422SP, OPENRVE_RGB24, OPENRVE_RGB_PLANAR,
    OPENRVE_HSV24, OPENRVE_HSV_PLANAR,
    /* Byte order on RV1106G2. Earlier RGB names designate B,G,R storage. */
    OPENRVE_NV21 = OPENRVE_YUV420SP, OPENRVE_NV61 = OPENRVE_YUV422SP,
    OPENRVE_BGR24 = OPENRVE_RGB24, OPENRVE_BGR_PLANAR = OPENRVE_RGB_PLANAR
} openrve_color;
typedef enum {
    OPENRVE_BT601_LIMITED, OPENRVE_BT709_LIMITED,
    OPENRVE_BT601_FULL, OPENRVE_BT709_FULL
} openrve_matrix;
typedef struct {
    openrve_color from, to;
    openrve_matrix matrix;
} openrve_conversion;

typedef struct {
    openrve_cv_op op;
    uint32_t width, height;
    /* Sobel X/Y use dst[0]/dst[1]. MagAndAng gives U16 L1
     * magnitude and U8 octant (0 = +X, 2 = +Y).
     * CSC uses Y, VU or packed triples or three separate planes. Planes
     * 0 and 2 share a stride. Other operations use plane 0 only. */
    openrve_view src[3], dst[3];
    openrve_view scratch; /* linear, stride 0, exclusive until completion */
    openrve_kernel kernel; /* Filter, Sobel, MagAndAng and Canny only */
    union {
        struct { openrve_depth depth; uint32_t shift; } filter;
        struct { openrve_depth depth; uint32_t shift; openrve_axes axes; } sobel;
        struct { uint32_t low, high; } canny; /* inclusive range 0..65535 */
        uint32_t footprint; /* bit (5*y+x), nonempty. Binary LSB in, 0/255 out */
        openrve_integral integral; /* U32, U64 or (squares << 28) | sum28 */
        openrve_conversion csc;
        openrve_rank rank; /* 3x3 */
    } params;
} openrve_cv;

/* Query needs only op, width and height. Nonzero for MagAndAng, Canny
 * and Integ. The caller owns the scratch view and may recycle it after
 * completion. Output and scratch ranges must be disjoint from all others.
 * Width limits: Filter, Sobel and Canny 2047, MagAndAng and Integ 2048. */
OPENRVE_API int openrve_cv_scratch_size(const openrve_cv *request, size_t *bytes);
OPENRVE_API int openrve_cv_run(openrve_ctx *ctx, const openrve_cv *request);
OPENRVE_API int openrve_cv_submit(openrve_ctx *ctx, const openrve_cv *request,
                                 openrve_fence **out);

/* Features and statistics. Views share the pixel API's byte strides.
 * Linear tables and workspaces have stride 0. Query before allocation. */
typedef enum {
    OPENRVE_LBP, OPENRVE_SAD, OPENRVE_NCC, OPENRVE_CCL, OPENRVE_ST_CANDIDATES,
    OPENRVE_ST_CORNER, OPENRVE_GMM, OPENRVE_ST_SORTED
} openrve_feature_op;
typedef enum { OPENRVE_LBP_SIGNED, OPENRVE_LBP_ABSOLUTE } openrve_lbp_mode;
typedef enum { OPENRVE_SAD_VALUES, OPENRVE_SAD_BOTH, OPENRVE_SAD_MASK } openrve_sad_output;
enum { OPENRVE_MAX_CORNERS=500, OPENRVE_MAX_REGIONS=254 };

typedef struct {
    uint32_t channels;   /* 1 for U8, 3 for packed U8 triples */
    uint32_t components; /* 1..32 encodable */
    uint32_t reset;      /* 1 for the first frame, 0 to continue */
    uint32_t background; /* 1 to write the background image */
    uint32_t initial_weight, increment, decrement, weight_threshold, background_ratio; /* Q8.2 */
    uint32_t initial_variance, min_variance, max_variance; /* 0..1023 */
    uint32_t sensitivity, variance_threshold; /* 0..255 */
} openrve_gmm_params;

typedef struct {
    openrve_feature_op op;
    uint32_t width, height;
    /* LBP: src -> dst. SAD: src, aux -> dst (values), extra (mask).
     * NCC: src, aux -> dst (32 bytes, first three U64s below).
     * CCL: src is relabeled in place, dst is the region table.
     * ST: src -> dst. ST_CORNER also consumes ST_CANDIDATES via aux.
     * GMM: src -> dst (foreground), extra (background), aux (match map).
     * GMM aux is tightly packed (one byte per pixel, stride 0).
     * Keep aux and scratch between GMM frames. Bind extra even with
     * background disabled. ST and CCL scratch is temporary. */
    openrve_view src, aux, dst, extra, scratch;
    union {
        struct { openrve_lbp_mode mode; int32_t threshold; } lbp;
        struct {
            uint32_t block; /* 4, 8 or 16, divides both dimensions */
            openrve_sad_output output;
            /* U16 sum or U8 high byte (also for mask only).
             * Compare the selected value to threshold, high on strict >. */
            openrve_depth depth;
            uint32_t threshold, low, high;
        } sad;
        struct { uint32_t connectivity, min_area, step; } ccl; /* 4/8, area > threshold */
        struct { uint32_t quality, limit, distance; } st; /* Q0.8, 1..500, pixels */
        openrve_gmm_params gmm;
    } params;
} openrve_feature;

typedef struct { size_t src, aux, dst, extra, scratch; } openrve_feature_sizes;
typedef struct { uint64_t dot, energy_a, energy_b; } openrve_ncc_stats;
typedef struct { uint16_t x, y; uint8_t score; } openrve_corner;
typedef struct {
    uint32_t area;
    uint16_t left, right, top, bottom;
    uint8_t label;
} openrve_region;

/* Query uses dimensions, options and active image strides, no buffer handles.
 * Submit supports LBP, SAD and CCL. Register readback requires run on 5.10. */
OPENRVE_API int openrve_feature_query(const openrve_feature *r, openrve_feature_sizes *out);
OPENRVE_API int openrve_feature_run(openrve_ctx *ctx, const openrve_feature *r);
OPENRVE_API int openrve_feature_submit(openrve_ctx *ctx, const openrve_feature *r,
                                      openrve_fence **out);
/* Decode completed tables. On -ENOSPC, count gives the required capacity.
 * These accessors accept the exact dst view from the producer. Reserved
 * corner bits 30 and 31 must be zero, otherwise decoding returns -EIO. */
OPENRVE_API int openrve_corners_read(openrve_view table, openrve_corner *points,
                                    size_t capacity, size_t *count);
OPENRVE_API int openrve_regions_read(openrve_view table, openrve_region *regions,
                                    size_t capacity, size_t *count, uint32_t *area_threshold);

typedef struct {
    uint32_t width, height, max_level, capacity;
    /* Bytes per DMA row, per slot/level. 0 chooses a 16-byte aligned pitch. */
    uint32_t stride[2][OPENRVE_LEVELS];
} openrve_lk_config;

typedef struct {
    const uint8_t *data;
    size_t pitch, bytes; /* CPU source, independent of DMA pitch */
} openrve_plane;

typedef struct { int32_t x, y; } openrve_point; /* absolute S25Q7, base level */

typedef struct {
    unsigned prev_slot; /* next slot = 1 - prev_slot */
    uint32_t count, max_iter, eps, min_eig, use_init_flow;
    /* 1..20 iterations, raw U0Q11 epsilon, raw U0Q8 eigenvalue, 0/1 */
    const openrve_point *points;
    const openrve_point *initial; /* count absolute estimates when enabled */
} openrve_lk_request;

typedef struct {
    openrve_point point;
    uint16_t error; /* raw U9Q7 */
    uint8_t status; /* 1 does not guarantee geometric accuracy */
} openrve_track;

/* Upload exactly max_level+1 U8 planes, width>>i by height>>i.
 * One in-flight job per handle. Use separate handles for overlap. */
OPENRVE_API int openrve_lk_create(openrve_ctx *ctx, const openrve_lk_config *cfg,
                                  openrve_lk **out);
OPENRVE_API int openrve_lk_upload(openrve_lk *lk, unsigned slot,
                                  const openrve_plane *planes, size_t count);
OPENRVE_API int openrve_lk_run(openrve_lk *lk, const openrve_lk_request *req,
                               openrve_track *dst, size_t capacity);
OPENRVE_API int openrve_lk_submit(openrve_lk *lk, const openrve_lk_request *req);
/* Borrowed sync_file descriptor or negative errno. Do not close it.
 * Serialize external polling with wait, which consumes the fence on completion. */
OPENRVE_API int openrve_lk_fence_fd(openrve_lk *lk);
/* -1 blocks, 0 polls. On timeout or interruption retry with the same handle.
 * NULL dst discards the completed results. */
OPENRVE_API int openrve_lk_wait(openrve_lk *lk, int timeout_ms,
                                openrve_track *dst, size_t capacity);
OPENRVE_API int openrve_lk_destroy(openrve_lk *lk); /* -EBUSY while pending */

/* 16-bit reductions and normalized gradients. Strides are always bytes.
 * CAST uses round(numerator * 2^24 / denominator) as the gain.
 * Round the scaled sample to nearest (ties toward positive infinity)
 * before absolute value or bias. THRESH16 uses the same interval order as openrve_threshold. */
typedef enum { OPENRVE_CAST, OPENRVE_THRESH16, OPENRVE_NORM_GRAD } openrve_transform_op;
typedef enum {
    OPENRVE_S16_S8, OPENRVE_S16_ABS_U8, OPENRVE_S16_BIAS_U8, OPENRVE_U16_U8
} openrve_cast_mode;
typedef struct {
    openrve_transform_op op;
    uint32_t width, height;
    openrve_view src, dst[2]; /* gradient X and Y use separate S8 views */
    union {
        struct {
            openrve_cast_mode mode;
            uint32_t numerator, denominator; /* 0..255, 1..65535 */
            int32_t bias; /* -128..127, used in bias mode */
        } cast;
        struct {
            openrve_depth input, output; /* S16 to S8/U8 or U16 to U8 */
            int32_t low, high, value[3];
            uint32_t preserve_middle; /* 1 keeps the low byte in the middle band */
        } threshold;
        struct { openrve_kernel kernel; openrve_axes axes; uint32_t shift; } gradient;
    } params;
} openrve_transform;

OPENRVE_API int openrve_transform_run(openrve_ctx *ctx, const openrve_transform *r);
OPENRVE_API int openrve_transform_submit(openrve_ctx *ctx, const openrve_transform *r,
                                        openrve_fence **out);

/* Background codebook. Match trains the persistent model in place.
 * The first match with reset clears the model without learning a sample.
 * The device packs 14 bytes per pixel consecutively. model.stride controls
 * reserved capacity only. Update emits two U8 images. */
typedef enum { OPENRVE_BG_MATCH, OPENRVE_BG_UPDATE } openrve_bg_op;
typedef struct {
    openrve_bg_op op;
    uint32_t width, height;
    openrve_view src, model, foreground, background;
    uint32_t reset, frames, diff_min, diff_max; /* 0/1, 10..100, 5..15 */
    uint32_t fast_rate, alpha; /* update only, 1..10 and 0..255 */
} openrve_bg;
OPENRVE_API int openrve_bg_model_size(const openrve_bg *r, size_t *bytes);
OPENRVE_API int openrve_bg_run(openrve_ctx *ctx, const openrve_bg *r);
OPENRVE_API int openrve_bg_submit(openrve_ctx *ctx, const openrve_bg *r, openrve_fence **out);

/* U8 Gaussian pyramid, including level zero. Bind src as level[0] with
 * the same pitch to skip the copy. scratch is a reusable linear view. */
typedef struct {
    uint32_t width, height, max_level;
    openrve_view src, level[OPENRVE_LEVELS], scratch;
} openrve_pyramid;
OPENRVE_API int openrve_pyramid_scratch_size(const openrve_pyramid *r, size_t *bytes);
OPENRVE_API int openrve_pyramid_run(openrve_ctx *ctx, const openrve_pyramid *r);
OPENRVE_API int openrve_pyramid_submit(openrve_ctx *ctx, const openrve_pyramid *r,
                                      openrve_fence **out);

/* External LK allocates only tables and guards. Bind both slots before
 * running. Retained views may be replaced between completed requests.
 * Nonzero config pitches must agree with the corresponding bound views. */
OPENRVE_API int openrve_lk_create_external(openrve_ctx *ctx, const openrve_lk_config *cfg,
                                          openrve_lk **out);
OPENRVE_API int openrve_lk_bind(openrve_lk *lk, unsigned slot,
                               const openrve_view *levels, size_t count);

/* A reusable sequence of linked commands. Add copies the request and retains
 * its allocations. Inputs may consume previous outputs. Hist includes a
 * preceding DMA clear. Serialize builder access. One execution at a time.
 * Destroying the builder does not invalidate a previously returned fence. */
enum { OPENRVE_BATCH_MAX_NODES = 13 };
typedef struct openrve_batch openrve_batch;
OPENRVE_API int openrve_batch_create(openrve_ctx *ctx, openrve_batch **out);
OPENRVE_API int openrve_batch_add_pixels(openrve_batch *batch, const openrve_pixels *r);
OPENRVE_API int openrve_batch_add_cv(openrve_batch *batch, const openrve_cv *r);
OPENRVE_API int openrve_batch_add_feature(openrve_batch *batch, const openrve_feature *r);
OPENRVE_API int openrve_batch_add_transform(openrve_batch *batch, const openrve_transform *r);
OPENRVE_API int openrve_batch_add_bg(openrve_batch *batch, const openrve_bg *r);
OPENRVE_API int openrve_batch_add_pyramid(openrve_batch *batch, const openrve_pyramid *r);
OPENRVE_API int openrve_batch_run(openrve_batch *batch);
OPENRVE_API int openrve_batch_submit(openrve_batch *batch, openrve_fence **out);
OPENRVE_API void openrve_batch_destroy(openrve_batch *batch);

#ifdef __cplusplus
}
#endif
#endif
