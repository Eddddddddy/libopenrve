# libopenrve 架构设计与算子全景清单

目标是让 RV1106 / RV1103 的 Linux 应用直接提交 RVE 任务。Phase 0 实现灰度金字塔 LK，Phase 1 增加九个基础像素算子，Phase 2 增加九类经典视觉算子，Phase 3 增加特征提取、区域标记、背景建模与统计。应用传入图像视图、点表或模型，库管理连续内存与任务生命周期。禁止从公共 API 传物理地址、原始寄存器或未经验证的 fd。

## 目录与接口概览

完整的 48 个公共函数以[安装头文件](../include/openrve/openrve.h)为准。下列代码仅节选主要调用。

```text
include/openrve/openrve.h   公共 C11 接口
src/core/                   上下文、内核 ABI、CMA、区间同步、提交与 fence
src/ops/                    LK、像素、经典视觉和特征算子的布局、打包、提交与回读
tests/                      纯 C 数学参考、打包边界、模拟 Linux 系统调用
tests/board/                显式启用的真机回归和耗时测试
tools/                      版本和工作区查询、CPU 与 RVE 耗时对照
examples/                   同步阈值与异步直方图共用一块 CMA
cmake/                      CMake 包配置和 pkg-config 安装模板
.github/workflows/          GCC、Clang、ASan、UBSan 和离线 CTest
docs/                       内核配置、离线证据、上板实验
CMakeLists.txt              静态库、动态库、CTest
```

```c
int openrve_open(openrve_ctx **out);
int openrve_get_info(openrve_ctx *ctx, openrve_info *info);
int openrve_buf_alloc(openrve_ctx *ctx, size_t size, openrve_buf **out);
int openrve_buf_export_fd(openrve_buf *buf);
int openrve_lk_create(openrve_ctx *ctx, const openrve_lk_config *cfg, openrve_lk **out);
int openrve_lk_upload(openrve_lk *lk, unsigned slot, const openrve_plane *planes, size_t count);
int openrve_lk_run(openrve_lk *lk, const openrve_lk_request *req, openrve_track *dst, size_t capacity);
int openrve_lk_submit(openrve_lk *lk, const openrve_lk_request *req);
int openrve_lk_wait(openrve_lk *lk, int timeout_ms, openrve_track *dst, size_t capacity);
```

状态接口返回 0 或负 errno，导出接口成功时返回由调用方关闭的独立 fd。缓冲区记录分配会话的标识，即使旧会话已关闭且地址被复用，跨会话提交仍返回 -EINVAL。导出不改变归属，也不转交库内引用。

上下文用互斥锁串行化单次 START → CMD → END。引用计数独立使用 C11 原子操作，增加或释放已有引用无需等待另一个线程的同步 END。调用期间必须持有有效引用，最后一次释放和对象销毁由调用方保证独占。每个 LK 工作区可复用两组金字塔，允许一条未收割任务。异步提交时复制输入点，成功等待后再同步、检查、交付输出。等待超时保留任务和 DMA 内存。独立工作区共享上下文。0.2.0 的 [batch](v0.2-offline.md) 将最多 13 个节点编码到同一私有命令页，一次 END 对应一个作业。若要读取中间寄存器，需要拆成独立任务。外部导入预留 `openrve_buf_import(ctx, dma_fd, size, out)`，需先证明导出者、连续区间、缓存协议与所有权。

Phase 1 使用 [openrve_pixels 请求及视图](pixels.md)，以下入口与 LK 共用同一提交路径。

```c
int openrve_pixels_run(openrve_ctx *ctx, const openrve_pixels *request);
int openrve_pixels_submit(openrve_ctx *ctx, const openrve_pixels *request, openrve_fence **out);
int openrve_fence_fd(const openrve_fence *fence);
int openrve_fence_wait(openrve_fence *fence, int timeout_ms);
int openrve_fence_destroy(openrve_fence *fence);
```

Phase 2 的 [openrve_cv 请求](cv.md)复用 Phase 1 的视图、fence、范围检查和缓冲区引用。MagAndAng、Canny 和平方积分 SQSUM 使用内核的链表模式，各以一份 58 字命令提交多个硬件阶段。临时工作区由应用复用，设备命令区由库单独管理。

```c
int openrve_cv_scratch_size(const openrve_cv *request, size_t *bytes);
int openrve_cv_run(openrve_ctx *ctx, const openrve_cv *request);
int openrve_cv_submit(openrve_ctx *ctx, const openrve_cv *request, openrve_fence **out);
```

Phase 3 的 [openrve_feature 请求](features.md)通过查询返回五个视图的字节数，允许复用同一 CMA 池。LBP、SAD 和 CCL 可异步执行。ST、GMM 和 NCC 需要同步完成后读取寄存器。ST 支持显式两步和单次排序，GMM 的模型与匹配图由调用方保留。实测模型扩展会覆盖未读数据，因此在同一 scratch 视图内轮换两个分区。详见 [Phase 3 硬件报告](phase3-hardware.md)。

```c
int openrve_feature_query(const openrve_feature *r, openrve_feature_sizes *out);
int openrve_feature_run(openrve_ctx *ctx, const openrve_feature *r);
int openrve_feature_submit(openrve_ctx *ctx, const openrve_feature *r, openrve_fence **out);
int openrve_corners_read(openrve_view table, openrve_corner *points, size_t capacity, size_t *count);
int openrve_regions_read(openrve_view table, openrve_region *regions, size_t capacity,
                         size_t *count, uint32_t *area_threshold);
```

## 0.2.0 新增功能

`transform.c` 增加 16BitTo8Bit、Thresh_S16、Thresh_U16、NormGrad 和背景码本的 Match、Update。`batch.c` 负责命令拼接、重定位、直方图清零和 Pyramid_Create。`lk.c` 可以直接绑定两组外部 CMA 图像，原上传入口继续使用内部图像。详见 [22 项编码覆盖与使用示例](v0.2-offline.md)。下表保留早期调查的分类。

## 算子全景

以 Luckfox SDK 提交 `824b817f889c2cbff1d48fcdb18ab494a68f69d1` 的 ARM 静态库为样本，按全局定义符号分类。表内为符号后缀，共 55 个 IVE 入口和 7 个 CPU 入口。内部有 22 组专用寄存器翻译函数，另有通用翻译和分发。多个入口可共享硬件、走软件或仅占位。表中“扩展”只列调查范围，不能据此推定有独立硬件或已承诺实现。

|阶段|优先范围|扩展或辅助入口|
|---|---|---|
|0 光流|LKOpticalFlowPyr|LKOpticalFlow、Pyramid_GetSize、Pyramid_Create|
|1 数据与像素|DMA、Hist、Map、Thresh、Add、Sub、And、Or、Xor|Thresh_U8、Thresh_S16、Thresh_U16、16BitTo8Bit、8BitTo8Bit、EqualizeHist、A_ADD_B、A_ADD_CONSTANT、Calc_Ax_By|
|2 经典视觉|Filter（3×3 / 5×5）、Sobel、MagAndAng、CannyEdge、Erode、Dilate、Integ、CSC、OrdStatFilter|NormGrad、Warp_Affine_Init、Warp_Affine、Warp_Perspective_Init、Warp_Perspective|
|3 特征与模型|STCandiCorner、STCorner、STCorner_Sorted、CCL、GMM、LBP、SAD、NCC|GMM2、GradFg、MatchBgModel、UpdateBgModel|
|4 发布|CLI、可选 NEON 基线、文档和来源审计|无需新增算子|
|运行与数据适配|Init、Deinit、Query|CvtDataToImage、CvtImageToData、CvtImageToMemInfo、TILER_GET_NUM|
|CPU 辅助|A_ADD_B、A_ADD_B_DIV_C、A_DIV_B、A_SUB_B、A_SUB_B_DIV_C、NEG_A_SUB_B、NEG_A_SUB_B_DIV_C|单独计数|

## 5.10.160 内核约束

核对 `drivers/video/rockchip/rve` 下的 include/rve.h、rve_drv.c、rve_job.c、rve_reg.c 与 rve_fence.c。类型码为 r，编号如下。

|号|操作|实效|
|---|---|---|
|1 / 2|GET_VER / GET_HW_VER|成功可返回正数 1。版本结构 32 字节，硬件列表 164 字节，最多 5 项，此实现只有一个调度器。无算子能力查询。|
|3 / 4|IMPORT_BUFFER / RELEASE_BUFFER|只有声明，分派器不处理，未知命令返回 EINVAL。|
|5|START_CONFIG|分配属于该会话的上下文。检查返回值和写回的正 ID。|
|7|CMD_CONFIG|拷入 168 字节请求，按指针再读 58 个 32 位字。运行中禁止重配。常量上限 10，实际强制 1。优先级最高 6。|
|6|END_CONFIG|0 或 4 同步，2 异步。同步等待每条 HZ 个 tick，超时软复位。内部失败经常变成 EFAULT。异步要求 SYNC_FILE，输入 fd > 0 时驱动会关闭它，库不传入。输出 sync_file 用于等待。500 ms 异步清理由后续调度触发。|
|8|CANCEL_CONFIG|释放未提交 ID。运行中取消可能复位硬件。同步作业自动释放。1.0.6 上异步作业保留 ID，确认 fence 已完成后通过该接口归还引用，见[实测说明](v0.2-hardware.md)。|

### 信号与完成状态

版本、设备数、分配、物理地址、区间同步和 START 在 EINTR 后重试。CMD 失败时取消尚未提交的 ID。END 可能已启动 DMA，不能重放。

在所核对的 Linux 5.10.160 驱动中，`rve_job.c` 的同步等待使用 `wait_event_timeout`，普通信号不会中断这段等待。完成后清理任务并按配置自动释放 ID。超时路径尝试复位并中止任务，提交错误经 ioctl 层转成 EFAULT。取消运行中的 ID 也可能复位硬件。其他内核若从 END 返回 EINTR，库直接返回 -EINTR，不调用 CANCEL，将此次任务涉及的分配隔离到会话关闭。调用方换用新缓冲区，LK 则重建受影响的工作区。已有 fence 的等待被信号打断时可继续等，无需更换缓冲区。

### 描述符

字号从 0 起。0–7 对应系统区，8–17 对应链表区，10 延后处理。普通模式由驱动启动，19–57 写入配置区，驱动另写控制、超时及 DDR 字段。中断回读 18–57。异步 END 返回时不能假设回读已完成。此内核直接使用地址，库只使用自有 CMA 分配。配置见 [kernel-setup.md](kernel-setup.md)。

## Phase 0 验收

- Mac arm64、Linux x86_64 严格 C11 编译，静态和动态目标均构建，CTest 全过。Linux 上模拟 ioctl，覆盖正数成功、配置失败、同步、异步等待超时再成功、缓存同步失败和边界反例。
- 1–4 层、两种初值、点数 1–500、多尺寸和独立行距，比较 CMD 与 END 两次 232 字节输入。四层要求逐字一致。短塔先记录原始差异，再用独立指定的同层双步长检查全部字，差异必须限定在确切的步长字段。越界参数在提交前拒绝。
- 纯 C 合成纹理验证逐像素建塔、亚像素跟踪、弱纹理失败和初值。测试真值独立于设备返回。
- ARMv7 hard-float glibc 交叉编译通过，核验 ELF、导出符号、依赖和链接。只允许系统 C/POSIX 运行时。仓库内不得出现厂商文件、二进制、反汇编或对照脚本。
- [RV1106G2 只读 RAM 回归](hardware-rv1106g2.md)覆盖 1–4 层、误差定义、残差窗口、坐标相位、异步完成和九个像素算子。其余尺寸、参数极限和跨芯片差异仍需单独验证。
