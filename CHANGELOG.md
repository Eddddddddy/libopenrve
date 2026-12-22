# Changelog

## 0.2.1 - 2026-12-22

- Added static-only and shared-only builds for distributors. The default still builds both libraries with the same public API and shared library ABI.
- Kept `openrve::openrve` available in all three modes. Static-only pkg-config clients receive the thread link flag.
- Fixed duplicate sysroot paths when cross-compiling for a staged `/usr` prefix with Buildroot pkg-config.
- Extended the mock driver to intercept large-file calls on 32-bit glibc and uClibc-ng toolchains.
- Added installation checks for each mode and kept private descriptor and mock driver tests available without a static archive.

## 0.2.0 - 2026-12-19

- Added 20 C entry points while retaining the original 28 and the shared library ABI. Installed CMake packages accept existing 0.1 minimum-version requests.
- Added 16-to-8-bit scaling, S16/U16 thresholds, normalized gradients and background codebook matching and updating. Handle padded 16-bit input rows and disjoint X/Y output planes explicitly.
- Added hardware Gaussian pyramids and external LK slots. Applications can keep both frames in CMA through tracking.
- Added reusable lists of up to 13 nodes, including flattened multi-stage operations, ordered histogram clears, command-page reuse and a single completion fence per asynchronous job.
- Added scalar references, a descriptor interpreter and opt-in device checks. [Offline coverage](docs/v0.2-offline.md) and [RV1106G2 tests](docs/v0.2-hardware.md) now exercise all 22 known opcode values.
- Calibrated signed scaling, rounding, threshold low-byte retention and dense background model reads. Background learning outside the tested sequences remains uncharacterized.
- Fixed intermittent short-job fence failures on driver 1.0.6 by retaining the kernel job context until signaled completion. Verified two-frame resident LK and measured 8.1–9.7% lower median latency for three 640×400 pipelines.

## 0.1.0

First public source snapshot. The 0.x API and scratch layouts may change. Rebuild consumers and query workspace sizes when upgrading.

### Library

- Added a C11 Linux runtime for Rockchip RVE 1.x, checked CMA allocations, partial cache synchronization, synchronous requests and asynchronous completion through `sync_file`.
- Added 1–4 level sparse LK, nine pixel operations, nine classic vision operations and eight feature operations. The [public header](include/openrve/openrve.h) exports 28 functions.
- Added Linux DMA-BUF export, per-session view checks and atomic context references. Retry interrupted setup calls and quarantine ambiguous submissions. Serialize LK pending-fence checks.
- Cache up to four idle hardware command pages per context. Limit Canny width to 2,047 pending wide-image tests. Reject reserved bits in ST point tables.
- Synchronize the CMA heap’s CPU zero fill once per allocation to prevent stale zeros overwriting fresh DMA output.
- Added reusable image views, linked MagAndAng and Canny jobs, SQSUM replay, separate GMM model banks and ST workspace sizing based on measured writes.
- Corrected short-pyramid pitches, threshold masks, 16-bit Map, 422SP sampling, rank selection, LBP absolute thresholds and SAD dual-output routing. [Compatibility notes](README.md#sdk-differences) distinguish measured results from offline findings.

### Tools and validation

- Added `openrve-info`, `openrve-bench` and the [resident threshold and histogram example](examples/pipeline.c). Device access is opt-in.
- Extended the benchmark to nine operations with `--op all`, dual-plane Sobel and sorted corner checks.
- Added installable static and shared libraries, CMake package targets, a pkg-config file, external consumer tests, self-contained CPU references, descriptor checks, mock Linux driver tests and GCC/Clang CI.
- Corrected pointer arithmetic in the pixel test model after a Linux Clang UBSan report. The simulated bus address is now converted to a bounded offset first.
- Published [RV1106G2 measurements](README.md#rv1106g2-performance) and documented the remaining ST, GMM, LK and platform limits. The [release check](docs/release-hardware.md) adds CLI timings, first-write tests, fd lifetime checks, command-page comparisons and an unresolved short-job IRQ diagnostic.
