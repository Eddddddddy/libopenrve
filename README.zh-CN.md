# libopenrve 中文指南

[English](README.md) · [48 个函数](README.md#public-api) · [640×400 实测总表](README.md#rv1106g2-performance) · [SDK 差异](README.md#sdk-differences)

MIT 协议的纯 C11 用户态库，面向 Rockchip RV1106 / RV1103 与 Luckfox Pico 生态。直接使用 Linux 5.10 的 /dev/rve 和 /dev/dma_heap/cma。用系统 C/POSIX 接口和 pthread 直接构造硬件任务。应用可以按目标系统选择 glibc、musl 或 uClibc-ng，分别编译，无需引入 uClibc 版闭源视觉库、Rockit、MMZ 或 OpenCV。

**[0.2.1 版](CHANGELOG.md)** 支持单独构建静态库或动态库，默认仍同时构建两者。修复了交叉编译安装到目标系统 `/usr` 时 pkg-config 可能重复拼接系统根目录的问题。48 个公共函数与共享库 ABI 保持不变。

**0.2.0 版** 新增 20 个函数，共提供 48 个公共函数，保持与 0.1.0 的 ABI 兼容。已在一块 RV1106G2 上覆盖已知的 22 个操作码，支持 16 位转换与阈值、归一化梯度、背景码本、硬件金字塔、外部 LK 视图及可复用的多算子链表。[硬件验收报告](docs/v0.2-hardware.md)记录了三条链的实测收益、双帧跟踪精度、量化和背景模型的校准结果，以及短任务 fence 修复。[双帧示例](docs/v0.2-offline.md)说明如何绑定外部视图。下列早期实测来自 0.1.0 阶段。

**Phase 0–1**实现 1–4 层稀疏 LK 光流、九个基础像素算子、CMA 缓冲区、同步提交和异步 sync_file 等待。已在一块 RV1106G2 上完成只读 USB RAM 回归。RV1103 和其他 BSP 仍需单独验证。

**Phase 2**新增 Filter、Sobel、MagAndAng、Canny、Erode、Dilate、Integ、CSC 和 OrdStatFilter。用 openrve_cv_run 或 openrve_cv_submit 处理已有的 CMA 视图。九类算子已在 RV1106G2 执行，适用宽度、格式和验证范围见硬件报告。

**Phase 3** 新增 LBP、SAD、NCC、CCL、GMM、ST 候选提取与筛选，含直接排序入口。使用 openrve_feature_query 规划同一 CMA 池的视图，openrve_feature_run 同步执行。LBP、SAD、CCL 还支持异步 fence。八个入口已在 RV1106G2 回归。升级后请重新查询 ST 和 GMM 工作区容量。

- [0.1.0 候选版实测、命令行 P50 / P95 与链表池对照](docs/release-hardware.md)
- [Phase 3 真机对拍、模型写界与 640×400 耗时](docs/phase3-hardware.md)
- [Phase 3 视图示例、寄存器和离线对照](docs/features.md)
- [Phase 2 真机对拍、驻留串联与 640×400 耗时](docs/phase2-hardware.md)
- [Phase 2 接口、驻留示例和离线逐字对照](docs/cv.md)
- [Phase 0–1 实测、精度反例与 640×400 耗时](docs/hardware-rv1106g2.md)
- [LK 离线证据](docs/offline.md)和[后续定标](docs/calibration.md)
- [架构设计与算子全景清单](docs/architecture.md)
- [像素算子 API、二值化接直方图示例和离线对照](docs/pixels.md)
- [内核配置](docs/kernel-setup.md)
- [公共接口与生命周期](include/openrve/openrve.h)

## 先看适用范围

- 硬件数据来自一块 RV1106G2、Linux 5.10.160、RVE 1.0.6、glibc。三种 libc 的 ARMv7 QEMU 回归验证用户态程序和模拟设备。RV1103 和其他 BSP 需要实机复核。
- 在同一 CMA 池里传递图像视图，适合连续处理。本次 640×400 同步 Sobel 实测，A7 单线程 C 参考中位数为 111.817 ms，RVE 驻留 0.844 ms，包含上传和回读为 2.784 ms。只做一次复制或阈值处理且需要来回搬运时，CPU 更快。早期 27 项总表保留原测试口径。
- Filter、Sobel 在宽 2048 时出现过超时。Canny 也含梯度阶段，在获得宽图实测前同样限定宽度 ≤ 2047。超限返回 `-ERANGE`。MagAndAng 和 Integ 上限仍为 2048。
- 提交任务时，全部视图必须来自同一个提交上下文，混用返回 `-EINVAL`。MagAndAng、Canny、SQSUM 首次使用时按需申请私有命令页，每个上下文最多缓存四页。异步任务等 fence 完成再归还。独立对照中，复用让 MagAndAng 和 Canny 的驻留中位耗时分别下降 9.37% 和 10.16%。
- 在驱动 1.0.6 上，64×48 Canny 偶发中断线程找不到当前作业的日志。开关命令页复用均可复现。未观察到超时、软复位或数据错误，具体时序仍需内核跟踪。
- [DMA-BUF 导出示例](README.md#share-a-buffer-with-another-device)是第 28 个函数的用法。Linux 下 `openrve_buf_export_fd(buf)` 返回独立的 CLOEXEC 文件描述符，由调用方 `close`。导出范围是整块页对齐分配，包含其他视图和填充区。请给外部设备单独分配缓冲区，完成 CPU 缓存同步和设备等待后再交接。实测链接为 `/dmabuf:`，导出器为 `cma`。共享映射与两种关闭顺序均通过。V4L2、RGA、RKNN 导入尚未测试。
- 随机纹理下 ST 的定点结果与浮点参考不同。GMM 的完整学习公式还没定标。CCL 会覆盖输入。LK 的有效位不能保证跟踪正确。详见[限制](README.md#limits)。
- 内核需要启用 `CONFIG_ROCKCHIP_RVE`、`CONFIG_DMABUF_HEAPS_CMA` 和设备树 `&rve`，并提供 Rockchip 的物理地址查询和区间缓存同步。只给可信进程开放两个设备节点。完整配置见[内核指南](docs/kernel-setup.md)。

## 构建

使用 CMake 3.16+ 和 C11 编译器。宿主测试不需要硬件。macOS 构建 .a 与 .dylib，设备入口返回负 ENOTSUP。Linux 构建 .a 与 .so，并运行模拟设备测试。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
(cd build && ctest --output-on-failure)
cmake --install build --prefix "$PWD/build/stage"
```

交叉编译时指定与目标根文件系统配套的编译器和 sysroot。简单工具链可直接传入编译器，复杂环境使用自己的 CMAKE_TOOLCHAIN_FILE。每种 libc 单独构建。

```sh
cmake -S . -B build-arm -DCMAKE_SYSTEM_NAME=Linux \
  -DCMAKE_SYSTEM_PROCESSOR=armv7l -DCMAKE_C_COMPILER="$ARM_CC" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
cmake --build build-arm -j
```

从 0.2.1 起，默认同时生成静态库与动态库。只要静态库时传 `-DOPENRVE_BUILD_SHARED=OFF`，只要动态库时传 `-DOPENRVE_BUILD_STATIC=OFF`。至少保留一种。切换时使用新的安装目录，避免误用旧产物。工具和示例优先链接静态库。

安装后通过 `CMAKE_PREFIX_PATH` 指向安装前缀，调用 `find_package(openrve CONFIG REQUIRED)`。三种模式都可以链接 `openrve::openrve`，该目标优先使用动态库。构建静态库时还会提供 `openrve::openrve_static`。使用 `add_subdirectory` 时去掉 `openrve::` 前缀。直接链接静态库时加上 `-pthread`。见[外部项目测试](tests/consumer/CMakeLists.txt)。

## 工具与驻留示例

以下命令在宿主执行，不打开设备。`--op all` 依次测试 copy、thresh、xor、filter、sobel、canny、csc、median、st。前三项在启用 NEON 时额外测向量实现。整套要求宽高均为偶数，宽 16–2046，高 16–2048。每轮比对有效输出，含 Sobel 两个平面以及 ST 的点数和点表。ST 用规则方块的几何位置做基准，其他新增算子的 CPU 模式用计时外的参考结果检查一致性。

```sh
build/openrve-info --offline
build/openrve-bench --cpu-only --op all --iterations 3
build/openrve-pipeline --help
```

在获得许可且匹配上述内核的目标系统上，`openrve-info --device` 查询驱动，`openrve-bench --device --async` 逐次等待 fence，ST 因需要寄存器回读始终同步执行。[openrve-pipeline --device](examples/pipeline.c) 按顺序在同一块缓冲区完成同步阈值和异步直方图，最后检查 256 个桶。库在分配时同步一次堆清零产生的缓存，应用无需提前触碰中间图。以下两条命令均已在 RV1106G2 验证，见[实测报告](docs/release-hardware.md)。

```sh
./openrve-bench --device --op all --iterations 31
./openrve-bench --device --async --op all --iterations 31
```

## 可选板端测试

交叉编译时加上 `-DOPENRVE_BOARD_TESTS=ON` 即可构建 `board_check`。用 `./board_check --help` 离线查看套件。在已获准使用的目标机上执行 `./board_check --device smoke` 可验证一次同步 DMA 复制。程序检查驱动和两个设备节点，无需特定的启动镜像。将 `smoke` 换成 `lk`、`cv-basic`、`ft-st`、`fresh`、`export`、`cv-pool` 或 `cv-resident` 可分别复测光流、经典视觉、角点、首次写入、导出、链表池或驻留耗时。描述符检查需读取 `/proc/self/fd`，导出检查还会读取 `/proc/self/fdinfo`。CTest 不会运行板端程序。

## 基础像素算子

DMA、Hist、Map、Thresh、Add、Sub、And、Or、Xor 共用 openrve_pixels 请求。用 openrve_pixels_run 同步执行，或用 openrve_pixels_submit 取得异步 fence。视图引用库分配的连续内存，行距均以字节表示。参见[调用示例及限制](docs/pixels.md)。

## LK 调用示例

以下函数复用已打开的上下文。传入两组从大到小的灰度图。每个平面给出 data、CPU 每行字节数 pitch 和可读取总字节数 bytes。

```c
#include <openrve/openrve.h>

int track_pair(openrve_ctx *ctx, const openrve_plane a[4],
               const openrve_plane b[4], openrve_track *result)
{
    openrve_lk_config cfg = {.width=640, .height=400, .max_level=3, .capacity=1};
    openrve_point p = {320*128, 200*128};
    openrve_lk_request req = {.count=1, .max_iter=10, .eps=32, .min_eig=100,
                              .points=&p};
    openrve_lk *lk = NULL;
    int rc = openrve_lk_create(ctx, &cfg, &lk);
    if (!rc) rc = openrve_lk_upload(lk, 0, a, 4);
    if (!rc) rc = openrve_lk_upload(lk, 1, b, 4);
    if (!rc) rc = openrve_lk_run(lk, &req, result, 1);
    openrve_lk_destroy(lk);
    return rc;
}
```

1. 用 openrve_open 打开上下文，openrve_get_info 查询版本。用完后 openrve_close。每个 LK 工作区持有自己的上下文引用。调用方负责在销毁前停止并发访问。
2. 底层宽高各为 1–4096，末层尺寸必须非零。第 i 层逻辑尺寸为宽、高各右移 i 位。DMA 步长为 16 的倍数且不超过 65520，默认自动计算。奇数尺寸为上取整边缘预留空间并补零。此范围描述软件可编码输入。
3. 连续处理时只上传被替换的一帧，并切换 prev_slot。点表容量 1–500。启用 use_init_flow 时 initial 传入同数量的绝对终点。图像和点表均由库复制，提交后不借用调用方指针。
4. 同步用 openrve_lk_run。异步用 openrve_lk_submit，随后 openrve_lk_wait。等待参数以毫秒计，0 轮询，−1 阻塞。openrve_lk_fence_fd 返回借用的 fd，可用于事件循环。不要关闭它。超时或中断后继续等。任务完成前禁止替换输入、再次提交或销毁同一工作区。若内核已调度但未返回可用 fence，库隔离该分配直到上下文关闭，需重建该工作区。
5. 返回 0 才读结果，负值为负 errno。只使用 status 为 1 的点，并根据任务做几何校验。点坐标除以 128 得像素值。error 保留 U9Q7 原码。在已测芯片上，除以 128 近似得到终点 7×7 窗口的平均绝对灰度差，不能当作位移误差。

## 来源边界

仓库只接受独立编写的源码、公开接口的必要数值事实和自包含测试。请勿提交厂商私有头、样例、库、二进制、反汇编、原始对照转储或依赖它们的脚本。对照环境与项目源码和构建目录隔离。
