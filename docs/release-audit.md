# 0.1.0 candidate release checks

This report covers the initial public source snapshot. The [release hardware check](release-hardware.md) covers the ARMv7 glibc binaries on one RV1106G2. The [earlier 27-operation measurements](../README.md#rv1106g2-performance) used separate board suites.

## Source and publication boundary

- The snapshot consists of text files only. Inspect the Git index as well as the exported tree. The C sources and headers carry MIT SPDX identifiers. The installation includes [LICENSE](../LICENSE).
- The project implements its own public API, ioctl layouts, task construction and mathematical references. The kernel ABI definitions include compile-time size and offset assertions. No vendor vision headers, vendor samples, binary libraries, disassembly, raw oracle dumps or external analysis scripts are part of the distribution.
- The reports preserve numeric observations, test patterns, selected board output and hashes for identifying builds. Workstation paths, private email, boot UUIDs, host USB location and session identifiers were excluded. Kernel device names and virtual filesystem paths remain where needed to interpret a test.
- The public history starts at a single root commit. Check both Git identities, reachable objects and the exported file list before distributing a mirror. A tree scan cannot establish the provenance of future contributions. Follow [CONTRIBUTING.md](../CONTRIBUTING.md).

## Offline matrix

| Build | Checks | Result |
|---|---|---|
| macOS arm64, Apple Clang 21 | Release and ASan + UBSan | 19/19 each |
| Linux x86-64, GCC 11.4 | Release and ASan + UBSan | 20/20 each |
| Linux x86-64, Clang 22.1.8 | Release and ASan + UBSan | 20/20 each |
| ARMv7 hard float, glibc | QEMU Cortex-A7, Release | 20/20 plus two shared-library clients |
| ARMv7 hard float, musl | QEMU Cortex-A7, Release | 20/20 plus two shared-library clients |
| ARMv7 hard float, uClibc-ng | QEMU Cortex-A7, Release | 20/20 plus two shared-library clients |
| ARMv7 uClibc-ng, explicit Cortex-A7 NEON flags | QEMU including 65×49 vector tail cases | 20/20 |

The Linux Clang run used the Clang frontend bundled with Zig and the installed GNU sanitizer runtimes. Function-type mismatches used Clang's trap mode because that runtime lacked the matching handler. The GCC and Clang build, test and install commands in [CI](../.github/workflows/ci.yml) ran locally. GitHub-hosted execution remains unverified at snapshot time.

Each Release installation passed three [external client tests](../tests/consumer/CMakeLists.txt) using the CMake shared and static targets and pkg-config. The macOS checks compiled the English and Chinese quick starts against installed headers, linked static and shared clients, and exercised their offline paths. ARM builds exported the same 28 public symbols. All targets built the board harness. After the fresh-buffer fix, 198 CTest cases across the ten builds and 21 installed-client checks across seven Release configurations passed. QEMU timing is excluded from the performance table.

## Hardware checks after the fix

- The installed tools, pipeline example and board harness linked the same Release library. All 30 paths in each nine-operation run passed, including three explicit NEON implementations. ST used synchronous readback in both runs. The full [hardware report](release-hardware.md) includes P50 and P95 timings.
- The original pipeline exposed stale zeros in new DMA outputs. The allocator now completes the heap's CPU zero fill with one full-range partial END before handing out a buffer. Failure and interruption tests cover the new call. Six diagnostic groups passed 1,200 trials after the change. Another 400 fresh allocations and 50 separate example launches passed.
- The device suites exercised all 28 functions. DMA-BUF mapping, CLOEXEC and both close orders passed. Import into external drivers remains untested. ST candidate and final tables had no reserved high bits in 12 cases. The known floating-point ST differences and LK outlier remain.
- The linked-job stress test checked 589,916,160 bytes across 606 jobs. Allocated CMA returned to 328 KiB each round. Separate comparisons measured 9.37% and 10.16% lower median resident latency for MagAndAng and Canny.
- **Open driver observation.** Short 64×48 Canny jobs triggered intermittent IRQ-thread messages with and without reuse. No RVE timeout, soft reset or failed output check occurred in these runs. The final 640×400 rerun added no such messages. Further kernel tracing is needed to resolve the ordering.

## What the tests cover

- Packet tests check dimensions, pitch units, complete last rows, table and scratch capacity, address limits, alignment and overlap. C reference tests use synthetic inputs. The chip-specific limits are described in [the hardware reports](../README.md#limits).
- The [Linux test driver](../tests/runtime.c) intercepts open, close, mapping, fcntl, ioctl and poll calls. It checks submission, partial cache sync, completion, retained buffers, private linked commands, missing fences, interrupted waits and threaded use. A worker blocks inside synchronous END while another thread retains and releases a context reference. Tests inject interruptions at setup, submission and wait, reject foreign buffers before clearing a histogram, and exercise five concurrent command lists with a four-page cache. A separate pipe test checks actual close-on-exec duplication and independent fd lifetime without a DMA device.
- Board entry tests exercise the real argument parser and device probe with wrapped system calls and simulated suites. Missing or invalid arguments and help cause zero opens. An absent RVE device or denied heap access prevents dispatch. Valid requests after those failures reach all four suite families.
- The same driver runs the CLI and the [pipeline](../examples/pipeline.c) with both valid requests and injected failures. Checks include a rejected driver version, a failed sync, a job that writes nothing and a missing completion fd. All nine benchmark operations run in synchronous and fence modes with synchronous ST readback. Corruption of the second Sobel plane, Canny output or final ST point must fail verification. The benchmark pre-fills the output with the bitwise inverse of the expected result outside the timed region.
- Linux Clang UBSan caught an out-of-bounds intermediate pointer in the pixel test's synthetic address translation. Subtraction now takes place before pointer addition. First- and last-byte checks and the full sanitizer matrix pass.
- The library opens only the RVE device and its CMA heap. Only the board tests exercise real DMA coherency. Kernel isolation remains outside this test scope. Device permissions and caller-owned range synchronization remain essential. See [SECURITY.md](../SECURITY.md).

## Repeat before publishing

Run the [local checks](../CONTRIBUTING.md#local-checks) from a fresh checkout. Inspect the source distribution and commit identities with the following commands. Check every new filename and binary change before tagging.

```sh
git ls-files --stage
git log --all --format='%h %an <%ae> %cn <%ce>'
git fsck --full --strict
git archive --format=tar HEAD | tar -tf -
```
