# Phase 1 像素算子

九个算子共用 [openrve_pixels](../include/openrve/openrve.h)。把已有 CMA 缓冲区的视图填进请求，库直接使用区间地址，算子之间可以传递结果。库不分配中间图像，也不在提交失败后改走 CPU。

## 示例

将上一帧灰度图按阈值 127 二值化，接着统计结果。三个缓冲区由同一应用用 openrve_buf_alloc 创建。每个图像至少 640 × 400 字节，直方图至少 1024 字节。调用前已用 openrve_buf_end 交还输入图像。函数成功后，bins[0] 和 bins[255] 分别是两个区间的像素数。

```c
#include <openrve/openrve.h>
#include <string.h>

int binary_hist(openrve_ctx *ctx, openrve_buf *src, openrve_buf *tmp,
                openrve_buf *hist, uint32_t bins[256])
{
    openrve_pixels binary = {
        .op = OPENRVE_THRESH, .width = 640, .height = 400,
        .src = {.buf = src}, .dst = {.buf = tmp},
        .params.thresh = {.low = 127, .high = 255, .replace = 7,
                          .value = {0, 255, 255}}
    };
    int rc = openrve_pixels_run(ctx, &binary);
    if (rc) return rc;

    openrve_pixels count = {
        .op = OPENRVE_HIST, .width = 640, .height = 400,
        .src = {.buf = tmp}, .dst = {.buf = hist}
    };
    rc = openrve_pixels_run(ctx, &count);
    if (rc) return rc;

    void *p;
    rc = openrve_buf_begin(hist, 0, 1024, &p);
    if (rc) return rc;
    memcpy(bins, p, 1024);
    return openrve_buf_end(hist, 0, 1024);
}
```

## 视图和生命周期

- width、height 为 1–4096。DMA 按字节计宽，其他算子的输入是单通道 U8。offset、stride 均以字节计，16 字节对齐，最大行距 65520。stride 为 0 时按有效行宽向上对齐。容量按最后一行也保留完整步长计算。表的 stride 填 0 或恰好一张表的长度。
- 每个有效视图都必须由提交上下文分配。跨上下文提交返回 -EINVAL，在清空 Hist 表之前完成检查。同一分配可以承载不同视图。两个只读输入可以重合，输出与输入占用区间不能重合，行尾填充也计入区间。表格中未使用的视图无需提供。
- CPU 访问前调用 openrve_buf_begin，结束时调用 openrve_buf_end。调用方负责串行化对同一范围和相邻共享缓存行的访问，避免 CPU 与 DMA 并发修改。如果下一步仍由 RVE 读取结果，确认上一步完成后即可提交。
- 同步调用 openrve_pixels_run。异步调用 openrve_pixels_submit 并接收 openrve_fence 指针，提交后请求结构可以释放。库持有各缓冲区和上下文的引用直至完成。仍要读结果的调用方需保留自己的输出引用。
- openrve_fence_fd 返回借用的 fd，0 也是合法 fd。openrve_fence_wait 的超时单位是毫秒，0 轮询，−1 阻塞。超时或 EINTR 后可重等，完成后 fd 被关闭，调用 openrve_fence_destroy 释放句柄。未完成直接销毁返回 −EBUSY。同一 fence 由一个调用者管理。
- 如果 END 已经调度但缺少可等待的 fd，或 END 返回 EINTR，或 END 与取消同时失败，内核仍可能访问任务中的地址。库仅隔离此任务涉及的分配，后续访问返回 −EIO，额外引用保留至会话关闭。使用新的缓冲区继续工作。普通等待超时不会触发隔离。

## 算子与数学模型

下表给出软件输入及纯 C 对照规则。已测样本及硬件版本见 [RV1106G2 真机报告](hardware-rv1106g2.md)。

|op 后缀|使用的视图与参数|CPU 对照规则|
|---|---|---|
|DMA|COPY 使用 src、dst。EXTRACT 另设 segment、take、row_step。FILL3 / FILL8 只使用 dst 和 pattern|复制或按段抽取。填充从 pattern 最低字节开始，每行从头重复 3 或 8 字节|
|HIST|src、dst 256 个 uint32_t|每次提交前清零结果表，逐个像素计数。即使后续提交失败，原表也可能已清零|
|MAP|src、aux 256 项查找表、dst。map 取 U8、S16 或 U16|用原像素值索引表。16 位表为 512 字节，输出行至少 2 × width 字节，小端|
|THRESH|src、dst，thresh 设 low、high、replace、value[3]|三个区间分别是 x ≤ low、low < x ≤ high、x > high。replace 的位 0、1、2 分别决定是否用对应 value 替换，否则保留 x|
|ADD|src、aux、dst，add.a 和 add.b 各 0–65535|对两路输入按 U0Q16 加权，先相加再除 65536、向下取整，最后只留低 8 位。溢出会回绕。两系数 32768 表示等权平均|
|SUB|src、aux、dst，sub 取 ABSDIFF 或 HALF_DIFF|无符号绝对差，或带符号差除以二后向下取整，输出 S8|
|AND、OR、XOR|src、aux、dst|两路逐字节按位与、或、异或|

EXTRACT 的 segment 为 2、3、4、8 或 16，每段复制开头的 take 个字节，0 < take < segment。row_step 为 1–255，从第 0 行开始抽取。当前接口只表示完整分段和完整行组，宽、高应分别能被 segment、row_step 整除。输出宽为 width / segment × take，高为 height / row_step。FILL3 的 pattern 使用低 24 位。

## 58 字描述符

按 0 起算。字 18 为 1，字 27 记录宽减一和高减一，字 28 的低、高半字分别为源和目标字节步长。字 29 为第二输入步长，字 30、31、34 分别为源、辅助、目标总线地址。填充只设置目标。其余字段从零开始构造。

|功能|字 22|字 38 及其他控制|
|---|---:|---|
|DMA|10|38 为 0 复制、1 抽取、2 三字节填充、3 八字节填充。39–40 为低、高 32 位。41 自低字节依次为分段长度、保留字节数、行间隔|
|Hist|12|31 与 34 指向同一张表，第二输入与目标步长均为 1024|
|Map|15|38 为 0 时输出 U8，为 1 时原样输出 S16 或 U16 表项的两个字节。29 分别为 256 或 512|
|Thresh|20|39 为三个替换位。40–42 为替换值，43–44 为低、高阈值|
|双输入运算|13|38 为 0 与、1 或、2 异或、3 绝对差、4 半差、5 加权和。加权和的 39 低、高半字分别为 a、b|

## 离线对照

样本与 [Phase 0](offline.md) 相同。厂商代码只在仓库外 ARM 模拟器内执行。对照直接调用本库的生产打包器。每种模式取 128 组，变化输入尺寸、行距、地址和控制参数。每组在 CMD 和 END 捕获两份 232 字节输入，逐字比较全部 58 字。两份捕获属于同一任务。

|算子|模式数|原始一致 / 捕获|按实测修正输入后|
|---|---:|---:|---:|
|DMA|4|1024 / 1024|1024 / 1024|
|Hist|1|256 / 256|256 / 256|
|Map|3|512 / 768|768 / 768|
|Thresh|8|1536 / 2048|2048 / 2048|
|Add|1|256 / 256|256 / 256|
|Sub|2|512 / 512|512 / 512|
|And、Or、Xor|各 1|各 256 / 256|各 256 / 256|
|合计|22|4864 / 5632|5632 / 5632|

- 原厂阈值入口把“全部替换”“保留低区间”和“只替换中区间”均传成了低区间保留、中高替换。差异全部在字 39。前者应为 7，最后一种应为 2，原始均为 6。在翻译器入口只改三项输入开关，不改输出。另对 8 个掩码各做 32 组直接开关实验，512 份捕获都一致。硬件已确认等号属于较低区间，掩码 0–7 全部通过。
- 同一模拟会话内连续执行 Thresh → And → Hist → Map，后续任务的 40–44 字可保留旧阈值。正式对照每次恢复到相同初始化状态。本库总是清零未用字段，未推断旧值一定影响硬件。
- DMA 填充时原厂从第一个数据参数取目标，本库只用 dst。Map 的 S16 模式会将原厂目标步长参数乘二，U16 模式原样写入。对照分别传入半字数和字节数，使最终设备步长一致。本库始终使用字节，16 位模式都校验每行至少 2 × width。最初离线版的 U16 与原厂一致，当时总计 5120 / 5632 份完全相同。RV1106G2 上原厂模式 2 实际只写 U8。新版 U16 使用模式 1，保留表项的全部 16 位，原始对照新增 256 份差异且仅在字 38。复核时给模拟器传 16 位模式 1 和半字步长，逐字比较原样返回的描述符。

### 自包含测试与真机回归

tests/pixels.c 由请求直接计算数学期望，tests/pixel_model.c 只读取描述符并访问合成内存。39 组共 2,299,487 个样本，比较完整内存，包括源、查表区、目标、填充和保护区。双输入测试覆盖全部 65,536 对 U8 值。Linux 另用模拟 ioctl 测试重复直方图、同步失败、异步输入提前释放、超时重等、重复引用与丢失 fence。Mac arm64 3/3、Linux x86_64 普通及 ASan+UBSan 各 4/4，ARMv7 glibc、musl、uClibc-ng 各 4/4 通过 QEMU Cortex-A7 测试。均未访问板卡。

真机用例在 [tests/board](../tests/board/)，默认关闭。启动条件、修改前后的差异、逐项用例和时延见[硬件报告](hardware-rv1106g2.md)。
