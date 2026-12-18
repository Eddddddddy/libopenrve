# Changelog

## Unreleased · 0.1.0 candidate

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
