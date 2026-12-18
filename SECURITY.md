# Security and device ownership

The tested Linux driver accepts commands containing physical DMA addresses. Restrict access to `/dev/rve` and `/dev/dma_heap/cma` to trusted processes. A process with direct device access can bypass every check in this library. Avoid privileged wrappers that forward arbitrary requests.

## Using the API

- Use a compatible kernel and library-owned CMA buffers. The library checks the page-rounded allocation against the 32-bit address range. Views must fit the requested allocation, including row padding. Hardware command lists stay in library-owned memory.
- Submit views only to their allocating context. Keep the context and all input handles alive during the call. Context reference counting is independent of synchronous submission. Exclusive ownership is still required to destroy a handle.
- Share an exported DMA-BUF only with trusted consumers. Export grants access to every view and padding byte in the allocation and can extend its lifetime. An existing duplicate cannot be revoked on a later job error. Stop external use of affected ranges if completion becomes uncertain.
- Keep request structures stable during a call. Serialize access to shared buffers and cache lines. Finish each CPU access with the matching `openrve_buf_end` and check its result. Treat results of failed jobs as invalid.
- A fence wait timeout or interruption leaves the job pending. Keep the fence or LK workspace and wait again. Never close the borrowed descriptor or reuse its DMA ranges before completion. If END returns `-EINTR` or an asynchronous job starts without a fence, affected allocations are held until the session closes. Replace those buffers before continuing. Do not retry the same END or attempt a manual cancellation.
- Use the sizing functions for your exact request. CCL relabels its input. ST scratch and GMM model state have separate layout requirements. Start GMM with `reset=1` and keep both the match map and model between frames.
- Default tests use synthetic inputs. The board harness requires `--device` and a known suite before it opens either node. The probe checks driver compatibility and device access. It does not enforce a boot method, storage isolation or exclusive ownership. Confirm these conditions yourself when your test requires them.

## Reporting a problem

Use GitHub's private vulnerability reporting feature if enabled. Otherwise open a minimal issue requesting a private contact channel. Keep sensitive details out of public issues. In private, provide the affected version, kernel and driver versions, input dimensions and a minimal synthetic reproducer where possible. Omit credentials, machine identifiers, real camera frames and proprietary material.
