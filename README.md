# libopenrve

[中文指南](README.zh-CN.md) · [C API](include/openrve/openrve.h) · [Example](examples/pipeline.c) · [Board measurements](#rv1106g2-performance) · [MIT](LICENSE)

**Use Rockchip's RVE image accelerator from a C11 program.** libopenrve talks directly to `/dev/rve` and the Linux CMA DMA heap. It builds the 58-word commands, manages cache ownership and keeps buffers alive until a job finishes. You can pass the result of one operation straight to the next in the same allocation.

This project targets RV1106 and RV1103 systems, including Luckfox Pico boards. It lets applications choose their own libc without linking the vendor's uClibc vision binaries, Rockit, MMZ or OpenCV. Build separately for glibc, musl or uClibc-ng. The library uses the system C/POSIX interfaces and pthreads.

**[Version 0.2.1](CHANGELOG.md)** adds [static-only and shared-only builds](#library-selection-in-021) and fixes pkg-config paths for staged cross builds. Both libraries still build by default. The 48 public C11 functions and shared library ABI are unchanged from 0.2.0.

**0.2.0 hardware coverage.** We verified all 22 known hardware opcodes on one RV1106G2. Three resident pipelines reduced median latency by 8.1–9.7% against separate submissions. See [hardware results and limits](docs/v0.2-hardware.md) and [a two-frame tracking example](docs/v0.2-offline.md).

**0.1.0 hardware coverage** is one RV1106G2 running Linux 5.10.160, RVE driver 1.0.6 and ARMv7 glibc. The board suites exercised 27 operations and all 28 public functions. The [release check](docs/release-hardware.md) covers the nine-operation CLI, fresh CMA allocations, DMA-BUF export and command-page reuse. See [limits](#limits) before choosing a format, allocating scratch space or relying on a match.

## Try it offline

Use CMake 3.16 or newer and a C11 compiler with POSIX threads. The default build produces static and shared libraries, two command-line tools, an example and self-contained tests.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
(cd build && ctest --output-on-failure)
build/openrve-info --offline
build/openrve-bench --cpu-only --op all --iterations 3
cmake --install build --prefix "$PWD/build/stage"
```

On macOS the device entry point returns `-ENOTSUP`. Linux tests use wrapped system calls for the driver and heap. CTest needs no kernel module, board, test images or SDK. The tools link libopenrve statically when the archive is enabled and dynamically in a shared-only build. Set `OPENRVE_BUILD_TOOLS=OFF`, `OPENRVE_BUILD_EXAMPLES=OFF` and `BUILD_TESTING=OFF` for just the libraries and development files.

For ARMv7, point `TOOLCHAIN` at a CMake toolchain file matching the target root filesystem and floating-point ABI.

```sh
cmake -S . -B build-arm -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
cmake --build build-arm --parallel
```

To use an installed copy, pass `-DCMAKE_PREFIX_PATH="$PWD/build/stage"` to your application's CMake configure step. The [consumer test](tests/consumer/CMakeLists.txt) builds shared, static and pkg-config clients.

```cmake
find_package(openrve CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE openrve::openrve)
```

### Library selection in 0.2.1

| Libraries | CMake options | Default target `openrve::openrve` |
|---|---|---|
| Shared and static | Both options default to `ON` | Shared |
| Static only | `-DOPENRVE_BUILD_SHARED=OFF` | Static |
| Shared only | `-DOPENRVE_BUILD_STATIC=OFF` | Shared |

Keep at least one library enabled. Use a fresh install prefix when switching modes so an older library cannot be picked up. The archive also provides `openrve::openrve_static`. With `add_subdirectory`, omit the `openrve::` prefix. For pkg-config, add the installation's `lib/pkgconfig` directory to `PKG_CONFIG_PATH` and use `pkg-config --cflags --libs openrve`. Use `--static` for private dependencies when linking statically. Include `-pthread` when linking the archive directly.

## Target setup

The tested Rockchip kernel uses `CONFIG_ARCH_ROCKCHIP`, `CONFIG_ROCKCHIP_RVE`, `CONFIG_CMA`, `CONFIG_DMA_CMA`, `CONFIG_DMA_SHARED_BUFFER`, `CONFIG_DMABUF_HEAPS`, `CONFIG_DMABUF_HEAPS_CMA` and `CONFIG_DMABUF_PARTIAL`. Enable `CONFIG_SYNC_FILE` for asynchronous completion. Where the SoC already defines `rve@ffad0000`, enable its label in the board DTS.

```dts
&rve {
    status = "okay";
};
```

Check that the BSP implements the Rockchip heap's `GET_PHYS` and `SYNC_PARTIAL` operations. This driver submits 32-bit physical addresses and does not attach the DMA buffer, so a generic full-buffer sync may miss the data. Reserve enough contiguous memory for all live images, workspaces and other clients. Restrict both device nodes to trusted applications. See the [kernel checklist](docs/kernel-setup.md) and [security notes](SECURITY.md).

Run these **only on an authorized target** with a compatible driver.

```sh
./openrve-info --device
./openrve-pipeline --device
./openrve-bench --device --op xor --width 640 --height 400 --iterations 31
./openrve-bench --device --op all --iterations 31
./openrve-bench --device --async --op all --iterations 31
```

`openrve-info` reports build and workspace sizes offline. Device mode also checks the driver and opens the heap. The driver has no per-operation capability query.

`openrve-bench --op all` runs `copy`, `thresh`, `xor`, `filter` (3×3 blur), `sobel` (both S16 planes), `canny`, `csc` (NV21 to BGR24), `median` (3×3) and `st` (sorted corners on isolated squares). Select one by name. The full set needs even dimensions, width 16–2,046 and height 16–2,048. The first three also have NEON paths when enabled at compile time.

The tool rotates execution order, discards three warmups and reports median and P95 microseconds. Every sample starts with poisoned output. Pixel operations and ST use direct expected values. The other CPU paths check repeatability against an untimed C reference run. Device mode compares all active output bytes against the same baselines for both resident inputs and round trips. `--async` waits for one fence per job. ST uses synchronous register readback even in this mode. Compare the [latest CLI results](docs/release-hardware.md) with the [earlier board suites](#rv1106g2-performance) using the build and timing notes for each.

### Optional board tests

Add `-DOPENRVE_BOARD_TESTS=ON` to the target build and build the `board_check` target. Run `./board_check --help` to list suites offline. On an authorized board, `./board_check --device smoke` checks a synchronous DMA copy. Select `lk` for all five optical-flow checks, `cv-basic` for nine vision operations, `ft-st` for corner tables, `fresh` for untouched DMA outputs, `export` for fd lifetime, `cv-pool` for command-page reuse or `cv-resident` for linked job timing. Each invocation runs one suite. The harness checks both device nodes through `openrve_open` and works independently of the boot method. Descriptor checks use `/proc/self/fd` and the export test also reads `/proc/self/fdinfo`. CTest never launches the hardware harness.

## Keep the intermediate image in CMA

The following function expects a prepared 256×64 U8 image and two disjoint output ranges in one pool of at least 33,792 bytes. The first call completes synchronously. The second returns a fence and reads the threshold result without copying it back to the CPU.

```c
#include <openrve/openrve.h>

int threshold_histogram(openrve_ctx *ctx, openrve_buf *pool,
                        openrve_fence **done)
{
    enum { width = 256, height = 64, frame = width * height };
    openrve_pixels binary = {
        .op = OPENRVE_THRESH, .width = width, .height = height,
        .src = {pool, 0, width}, .dst = {pool, frame, width},
        .params.thresh = {.low = 127, .high = 255, .replace = 7,
                          .value = {0, 255, 255}}
    };
    openrve_pixels hist = {
        .op = OPENRVE_HIST, .width = width, .height = height,
        .src = binary.dst, .dst = {pool, 2 * frame, 0}
    };
    int rc = openrve_pixels_run(ctx, &binary);
    if (rc) return rc;
    return openrve_pixels_submit(ctx, &hist, done);
}
```

The [complete program](examples/pipeline.c) allocates the pool, writes a ramp, waits for completion and checks all 256 bins. Bins 0 and 255 should each contain 8,192 pixels. The histogram call clears its 1,024-byte table before submitting. The allocator synchronizes the heap’s initial zero fill once so a fresh output view can receive DMA writes without CPU preparation.

- Pair every successful `openrve_buf_begin` with `openrve_buf_end` on the same byte range. Finish CPU writes before submitting. Read outputs only after successful completion. Serialize access to ranges that share cache lines.
- Image offsets and strides use bytes and require 16-byte alignment. A zero image stride requests the minimum aligned pitch. Reserve every row including the final row's padding. Keep scratch and output ranges separate from inputs unless the operation explicitly writes in place.
- A fence owns references to the buffers and context. Its fd is borrowed, including fd 0. Wait with 0 ms to poll or −1 to block. Retry after `-ETIMEDOUT` or `-EINTR`. Completion consumes the fd, then the caller destroys the fence. A pending fence returns `-EBUSY` on destruction. Use one owner per fence.

### Share a buffer with another device

Use the allocating context for every view in a job. Mixing contexts returns `-EINVAL`. On Linux, export a **dedicated allocation** to a trusted DMA-BUF consumer after the producer completes. A V4L2 queue supporting `V4L2_MEMORY_DMABUF` can use the returned fd. RGA or RKNN importers must also accept the layout, offsets and pitches.

```c
#include <openrve/openrve.h>
#include <unistd.h>

int share_frame(openrve_buf *frame, int (*consume_and_wait)(int))
{
    int fd = openrve_buf_export_fd(frame);
    if (fd < 0) return fd;
    int rc = consume_and_wait(fd);
    close(fd);
    return rc;
}
```

The callback borrows the fd. The caller owns the close-on-exec duplicate, which stays valid after the library releases its fd. Export shares the **whole page-rounded buffer**, including other views and padding. It performs no copy, cache synchronization or fence wait. Complete CPU writes with `openrve_buf_end` and wait for every device before reusing memory. Export returns `-EIO` for retired buffers and `-ENOTSUP` outside Linux. On the tested kernel the fd links to `/dmabuf:` and reports exporter `cma`. Shared mapping and both close orders passed. V4L2, RGA and RKNN import remain untested.

## Public API

The [public header](include/openrve/openrve.h) declares 48 functions. The original 28 keep their signatures. The 20 additions below have [opt-in board tests](tests/board/next.c). Status calls return zero or a negative errno. The fd accessors return a nonnegative descriptor or a negative errno.

| Area | Functions | Use |
|---|---|---|
| Device | `openrve_open`, `openrve_get_info`, `openrve_close` | Open the two nodes, inspect versions and release the context |
| Memory | `openrve_buf_alloc`, `openrve_buf_begin`, `openrve_buf_end`, `openrve_buf_export_fd`, `openrve_buf_free` | Allocate CMA memory, synchronize CPU access and export DMA-BUFs |
| [Pixels](docs/pixels.md) | `openrve_pixels_run`, `openrve_pixels_submit` | Nine data and pixel operations |
| [Classic vision](docs/cv.md) | `openrve_cv_scratch_size`, `openrve_cv_run`, `openrve_cv_submit` | Size scratch space and run nine operations, including hardware command lists |
| [Features](docs/features.md) | `openrve_feature_query`, `openrve_feature_run`, `openrve_feature_submit` | Size each view and run eight operations. LBP, SAD and CCL support submit |
| Results | `openrve_corners_read`, `openrve_regions_read` | Decode completed point and region tables. `-ENOSPC` reports the required count |
| Completion | `openrve_fence_fd`, `openrve_fence_wait`, `openrve_fence_destroy` | Integrate pixel, CV and feature jobs into an event loop |
| [Pyramidal LK](README.zh-CN.md#lk-调用示例) | `openrve_lk_create`, `openrve_lk_upload`, `openrve_lk_run`, `openrve_lk_destroy` | Reuse two pyramid slots and track up to 500 points |
| LK completion | `openrve_lk_submit`, `openrve_lk_fence_fd`, `openrve_lk_wait` | Keep one outstanding job per LK workspace |

### New in 0.2.0

| Area | Functions | Use |
|---|---|---|
| Transform | `openrve_transform_run`, `openrve_transform_submit` | Scale 16-bit input to 8 bits, threshold S16/U16 or compute normalized signed gradients |
| Background | `openrve_bg_model_size`, `openrve_bg_run`, `openrve_bg_submit` | Train a persistent codebook and update foreground and background images |
| Pyramid | `openrve_pyramid_scratch_size`, `openrve_pyramid_run`, `openrve_pyramid_submit` | Create 1–4 resident U8 levels. Reuse the original image as level zero when reducing |
| External LK | `openrve_lk_create_external`, `openrve_lk_bind` | Bind completed pyramid views to both slots and use the existing LK request and completion API |
| Build a list | `openrve_batch_create`, `openrve_batch_add_pixels`, `openrve_batch_add_cv`, `openrve_batch_add_feature`, `openrve_batch_add_transform`, `openrve_batch_add_bg`, `openrve_batch_add_pyramid` | Append validated requests, including multi-stage CV jobs. Feature support covers LBP, SAD and CCL |
| Execute a list | `openrve_batch_run`, `openrve_batch_submit`, `openrve_batch_destroy` | Repeat a list with at most 13 hardware nodes. Async execution returns one fence for the whole job |

A batch keeps intermediate data in CMA and submits one job through the existing START, CONFIG and END ioctls. On driver 1.0.6, async jobs retain their kernel context until the fence signals. The library releases that context when the caller collects completion. The driver can signal multiple interrupts per job. Finish a pyramid job before running LK. See [examples, node counts and limits](docs/v0.2-offline.md).

## RV1106G2 performance

**Latest CLI run at 640×400.** All nine operations passed in both modes. With command-page reuse, synchronous Canny took 2.339 ms resident and 3.123 ms including transfers. In a separate controlled comparison, reuse reduced median resident time by 9.37% for MagAndAng and 10.16% for Canny. See [P50 and P95 for C, NEON and RVE](docs/release-hardware.md).

**Earlier 27-operation baseline, 640×400, median milliseconds per call.** The Cortex-A7 ran at 1.2 GHz in performance mode. The CPU column uses the single-threaded C reference built with `-O3`, with compiler vectorization allowed. These measurements do not include hand-written NEON. Resident calls include submission, completion and required readback. Round trips also include copies and cache maintenance. The benchmarks reuse image allocations. These earlier runs included a fresh private command allocation for each linked job. A dash means the board suite did not record that measurement.

| Operation and configuration | A7 C | RVE resident | RVE round trip |
|---|---:|---:|---:|
| Pyramidal LK, 4 levels, 64 points, initial flow | — | 1.1500 | — |
| DMA copy | 0.2701 | 0.3375 | 1.0987 |
| Hist | 2.4634 | 2.2587 | 2.6486 |
| Map U8 | 1.5738 | 1.5307 | 2.2870 |
| Thresh, mask 7 | 4.2954 | 0.8120 | 1.5575 |
| Add, equal weights | 2.3642 | 0.4445 | 1.5718 |
| Sub, absolute difference | 1.7369 | 0.4439 | 1.5727 |
| And | 1.4362 | 0.4436 | 1.5721 |
| Or | 1.4405 | 0.4451 | 1.5695 |
| Xor | 1.3516 | 0.4366 | 1.5686 |
| Filter, 3×3 U8 | 40.6440 | 0.8340 | 1.6520 |
| Sobel, 3×3 S16 XY | 109.0870 | 0.8540 | 2.8810 |
| MagAndAng | 72.1970 | 2.7970 | 4.4140 |
| Canny, 3×3 | 107.9870 | 2.6070 | 3.4060 |
| Erode | 36.1340 | 0.8350 | 1.6390 |
| Dilate | 37.9450 | 0.8340 | 1.6320 |
| Integ, SUM U32 | 3.4510 | 0.9260 | 2.9090 |
| CSC, NV21 to BGR24 | 24.4480 | 0.8430 | 2.6570 |
| OrdStatFilter, 3×3 median | 164.1960 | 0.8310 | 1.6440 |
| LBP | 14.6428 | 0.8310 | 1.6596 |
| SAD, 8×8 U16 and mask | 3.3396 | 0.8132 | 1.6126 |
| NCC | 2.0965 | 0.5075 | 1.2635 |
| CCL | 13.3583 | 1.4356 | 2.1954 |
| STCandiCorner | 118.0693 | 2.8003 | 4.7323 |
| STCorner, existing candidates | 1.4309 | 1.2562 | 3.2244 |
| GMM, gray, 3 components | 191.7067 | 9.2861 | 10.8547 |
| STCorner_Sorted, end to end | 119.5930 | 3.9270 | 4.3009 |

For **Sobel**, keeping images in CMA reduced the median from 2.881 ms to 0.854 ms. For **Xor**, a round trip cost more than the CPU reference. For **STCorner**, both paths started with candidates, and the round trip uploaded the candidate table. Use the combined sorted operation when you only need the final points.

The LK run used 48 px motion, initial estimates and nine synchronous calls with the pyramids already uploaded. Pixel benchmarks recorded 101 samples after eight warmups. CV and feature benchmarks recorded 31 samples after three warmups. The linked reports include input patterns, P95 values where measured, counterexamples and selected device logs.

| Board suite | What was checked |
|---|---|
| [LK and pixels](docs/hardware-rv1106g2.md) | 1–4 levels, 2,048 sync/async point comparisons and 32,532,736 matching active pixel-output bytes |
| [Classic vision](docs/phase2-hardware.md) | 319 cases, 163,818,040 bytes compared with C and again between sync and async. Filter → Thresh → Hist ran for 24 frames |
| [Features](docs/phase3-hardware.md) | 609 functional jobs, 32,740,640 matching bytes in the exact checks, plus separate ST point and GMM learning measurements. LBP → Hist and Thresh → CCL reused resident images |

## SDK differences

The [offline comparison](docs/offline.md) used a pinned Luckfox SDK in a separate environment. The table distinguishes observed packing differences from choices made after testing on silicon. The repository contains independent C code and numeric interface findings. Building and testing it requires no vendor vision files.

| Area | Observation and library behavior |
|---|---|
| [16-bit conversion and gradients](docs/v0.2-hardware.md) | Use the physical byte pitch, signed input and calibrated output range for 16-to-8-bit scaling. Keep gradient planes disjoint. Preserving a 16-bit threshold band copies its low byte. |
| [Background model](docs/v0.2-hardware.md) | Read back the same dense 14-byte records the device writes. Reset clears state. Follow reset with training frames. |
| [LK](docs/offline.md) | At fewer than four levels the next-frame pitch could come from another slot. The 4,096-byte value in a three-level job was the point-table size. Each level now pairs the actual two image pitches. |
| [Threshold and state](docs/pixels.md) | Three wrapper modes collapsed to mask 6. The API directly encodes all eight masks. A fresh zeroed descriptor also avoids carrying unused threshold fields into later operations. |
| [Map and arithmetic](docs/hardware-rv1106g2.md) | U16 mode 2 produced U8 on the board. Both 16-bit lookup types use mode 1 and byte strides. Weighted Add wraps after truncation. Signed half-Sub rounds down. |
| [CSC and rank](docs/phase2-hardware.md) | 422SP shared the SDK's 420SP setting. Separate layouts select per-row or per-two-row chroma. Use NV61/NV21 and BGR byte order. Planes 0 and 2 share a pitch. Rank selection maps min, median and max to hardware values 0, 1 and 2. |
| [Linked jobs](docs/cv.md) | MagAndAng aligns intermediate gradient pitches. Canny checks its workspace. A mode switch could shift the first SQSUM output, so a two-node job repeats SQSUM before signaling. |
| [Integral scratch](docs/phase2-hardware.md) | The earlier suspicion of a missing width factor was withdrawn. Observed scratch write endpoints agreed with 3H, 4H and 6H on tested tiled widths. Reserve `align16(6H)` for scratch and the full image span for output. |
| [LBP and SAD](docs/features.md) | Absolute LBP lost nonzero thresholds. SAD could overwrite the value slot with the mask. The library encodes all threshold bits and independent output addresses and pitches. |
| [Tables and accumulators](docs/features.md) | ST locates its count by logical table size. CCL validates all 3,072 table bytes. NCC starts at zero and GMM reset ignores the previous count. |
| [ST and GMM memory](docs/phase3-hardware.md) | At 640×400, ST writes reached 512,000 bytes, beyond the former 262,400-byte scratch layout. Query the new 1,030,400-byte sorted workspace. GMM alternates two banks so a growing model cannot overwrite unread input. Keep the dense match map and model together across frames. |

## Limits

- **Platforms.** RV1103, other BSPs and other silicon revisions need hardware validation. ARMv7 musl and uClibc-ng were tested under QEMU. External DMA-BUF import and raw physical-address submission are outside the public API.
- **Dimensions.** Filter and Sobel accept widths up to 2,047. Canny shares the gradient stage and has the same provisional limit pending wide-image tests. Integ and MagAndAng stop at 2,048. Some wider jobs timed out on the tested hardware. ST dimensions stop at 2,048. The general 4,096 encoding limit does not guarantee a working shape or enough CMA. Use the CV and feature sizing calls before allocating.
- **LK.** Divide coordinates by 128. Levels scale by powers of two. Error divided by 128 approximates mean absolute intensity difference in a 7×7 window. A valid status can still accompany a wrong match. Use a geometric check for large motion.
- **ST and GMM.** The two hardware ST paths agreed on 2,349 output points. For one random texture, only 491 of 500 selected points matched the floating-point reference. The exact fixed-point GMM learning curve is still unknown. Start a new stream with `reset=1`.
- **Other formats.** CCL overwrites the source with labels and exposes up to 254 regions. Overflow threshold adjustment remains unverified. Binary morphology uses the low bit of each pixel. NCC returns three 64-bit sums for the caller to normalize.
- **Small linked jobs.** On driver 1.0.6, 64×48 Canny occasionally logged `running job is invalid on irq thread` with or without command-page reuse. Output checks passed and no RVE timeout or soft reset was observed. The cause remains unconfirmed. See the [reproduction and limits](docs/release-hardware.md).
- **Concurrency.** A context serializes submission. Tests cover per-job waits and shared-context submission. They do not establish a maximum safe in-flight queue depth or long-run behavior under competing drivers.

## Project notes

See [architecture](docs/architecture.md), [release checks](docs/release-audit.md), [contributing](CONTRIBUTING.md) and the [changelog](CHANGELOG.md). The detailed hardware reports are in Chinese. This independent project is distributed under the [MIT License](LICENSE).
