# Contributing to libopenrve

Builds, tests and review should be possible without owning a board or obtaining a vendor vision SDK. A small failing C test is particularly helpful for changes to dimensions, arithmetic or synchronization.

## What belongs in the tree

- Submit independently written C11, documentation and test inputs that can be distributed under the [MIT license](LICENSE). Add `// SPDX-License-Identifier: MIT` to new C files.
- Document the *observable behavior*. Include the driver version, dimensions, strides, input pattern and the smallest example that distinguishes two interpretations. Identify which conclusions came from a public kernel interface, an offline comparison, a CPU model or a board measurement.
- Keep proprietary headers, sample code, archives, binaries, disassembly, register captures, emulators and comparison scripts that require private files outside the checkout. This also applies to issue attachments and commit history. Public tests should construct their own expected outputs.
- Strip usernames, machine paths, credentials, device and session identifiers, private image data and unrelated logs. Inspect commit author and committer metadata before publishing.

## Local checks

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
(cd build && ctest --output-on-failure)
git diff --check
git diff --cached --check
```

On Linux repeat with GCC and Clang in separate directories. For a sanitizer build use a compiler with AddressSanitizer and UndefinedBehaviorSanitizer runtimes.

```sh
CC=clang cmake -S . -B build-san -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_C_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all" \
  -DCMAKE_EXE_LINKER_FLAGS=-no-pie
cmake --build build-san --parallel
(cd build-san && ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 ctest --output-on-failure)
```

`tests/runtime.c` substitutes the Linux syscalls at link time. Keep the default suite offline. Build the optional harness with `-DOPENRVE_BOARD_TESTS=ON`. Run `board_check --help` offline to list suites. Only run `board_check --device SUITE` on a compatible target with the owner’s permission. The harness is never registered with CTest. Use a temporary system for isolated experiments and keep persistent storage untouched.

## Preparing a change

1. Describe the user-visible behavior and the failure you reproduced. For a new rejection, include an adjacent valid case and explain what would happen if the request reached hardware.
2. Keep public types in [openrve.h](include/openrve/openrve.h). Use byte strides, zero unused command words and size every active view including row padding. Show how an asynchronous job keeps temporary memory alive.
3. Test expected descriptors and math independently. Check exact capacity, one byte short, overlap, address limits and the relevant completion or retry paths. For approximate models, state a metric and show a counterexample.
4. Include compiler, target, libc, tests run and remaining hardware gaps in the pull request. Separate resident time from upload and readback time. Update the [changelog](CHANGELOG.md) for API, layout or behavior changes.

For a report involving sensitive data or memory safety, follow [SECURITY.md](SECURITY.md).
