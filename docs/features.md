# Phase 3 特征与模型

本轮覆盖 LBP、SAD、NCC、CCL、GMM 和 Shi–Tomasi 的候选提取、筛选两个步骤，另测一次完成筛选的排序入口。[RV1106G2 真机报告](phase3-hardware.md)记录了像素对拍、ST 与 GMM 容量修正、异步 fence、驻留串联和性能。以下尺寸为可编码范围，超出实测样本的组合仍需验证。

## 调用与驻留

[公共头](../include/openrve/openrve.h)提供五个新入口。先把请求清零，填写 op、宽高、参数和可选行距。openrve_feature_query 不访问设备，按 src、aux、dst、extra、scratch 分别给出所需字节数，未用项为零。随后把每个有效视图绑定到 openrve_buf。允许共享只读输入，一次调用内有写入的视图必须与其他有效视图区间分开。CCL 会原地覆盖输入。跨调用可直接复用完成的结果或临时区。

下面的示例在同一块 CMA 内完成两步角点提取。pool 前 256,000 字节已有一帧 640×400 灰度图，CPU 写入方已调用 openrve_buf_end。示例需至少 2,312,432 字节。候选表保留在设备内存，两次提交之间 CPU 只访问尾部计数。最后一次读才解码角点。

```c
#include <openrve/openrve.h>

int find_points(openrve_ctx *ctx, openrve_buf *pool,
                openrve_corner *points, size_t capacity, size_t *count)
{
    openrve_feature r = {
        .op = OPENRVE_ST_CANDIDATES, .width = 640, .height = 400,
        .src = {pool, 0, 640}, .params.st = {32, 200, 7}
    };
    openrve_feature_sizes first, second;
    int rc = openrve_feature_query(&r, &first);
    if (rc) return rc;
    r.dst = (openrve_view){pool, first.src, 0};
    openrve_feature select = r;
    select.op = OPENRVE_ST_CORNER;
    select.aux = r.dst;
    rc = openrve_feature_query(&select, &second);
    if (rc) return rc;
    select.dst = (openrve_view){pool, first.src + first.dst, 0};
    select.scratch = (openrve_view){pool, select.dst.offset + second.dst, 0};
    rc = openrve_feature_run(ctx, &r);
    if (!rc) rc = openrve_feature_run(ctx, &select);
    if (!rc) rc = openrve_corners_read(select.dst, points, capacity, count);
    return rc;
}
```

- 所有请求均可同步 run。LBP、SAD、CCL 另可用 openrve_feature_submit 返回真正的内核 fence。等待规则与[像素算子](pixels.md)相同。等到完成再提交有数据依赖的下一步。超时或中断时可重等，库会保留全部视图和上下文。
- Linux 5.10.160 的 rve_job.c 在完成时回读配置区。异步 END 可能先将当时的寄存器副本交给应用，等待 sync_file 不会更新该副本。NCC、三种 ST 和 GMM 依赖完成后的回读，异步入口在提交前返回 -ENOTSUP 并清空输出句柄。八种入口的捕获均为单描述符，链表区全零。ST 两步之间需要 CPU 传递计数。
- openrve_corners_read 和 openrve_regions_read 接受成功完成的 dst。空间不够返回 -ENOSPC 和所需条数，保持输出数组不变。可先用 NULL 数组和零容量查询。CCL 遍历稀疏槽，保留原标签，area_threshold 可为 NULL。标记失败或非空槽数与头部不符时返回 -EIO。
- CPU 访问其余结果时用 openrve_buf_begin/end，包括 NCC 的 32 字节输出。可用 memcpy 取出前 24 字节到 openrve_ncc_stats。每次请求独立累加，末 8 字节归零。点积除以两幅图像能量乘积的平方根得到非中心化相关系数。应先转换为浮点数再相乘，任一能量为零时相关系数无定义。

## 视图和参数

W、H 各为 1–4096，N = W×H，A(x) 向上对齐到 16 字节。图像 offset 和 stride 按字节计，16 字节对齐，stride 为零时取 A(有效行字节数)，显式行距最大 65,520。容量包含最后一行填充。线性表、模型与临时区的 stride 固定为零。下面未标类型的图像均为 U8 单通道。

|请求|输入与参数|输出与工作区|
|---|---|---|
|LBP|src，有符号差阈值 −128…127 或绝对差阈值 0…255|dst 同尺寸。位 0…7 为左、左下、下、右下、右、右上、上、左上。边界复制，差值 ≥ 阈值置位|
|SAD|src 和 aux，边长 b 取 4、8、16，须整除 W、H。16 位阈值和两个 8 位输出值|每块一个结果，网格 W/b × H/b。VALUES 只写 dst，BOTH 另写 extra，MASK 只写 extra。dst 为 U8 或 U16，extra 为 U8。U16 为块内绝对差之和，U8 取和的高 8 位。按所选精度严格大于阈值时写 high。仅掩码时 depth 设 U8|
|NCC|src 和 aux|dst 32 字节，三个小端 U64 依次为点积、第一幅平方和、第二幅平方和|
|CCL|二值 src 原地改为标签图。4 或 8 连通，min_area 和 step 各 16 位，保留面积严格大于当前阈值的区域|dst 固定 3,072 字节，12 字节头和最多 254 个 12 字节区域槽，末端留填充。scratch 为 A(N) 字节|
|ST_CANDIDATES|src，quality 为 Q0.8 原码 0…255。全部 ST 模式限制 W、H ≤ 2048，以适配 11 位坐标|dst 为 A(4N)+16，按每像素最多一个字预留，作为不透明候选表|
|ST_CORNER|原 src 和上一步 dst 作为 aux。limit 取 1…500，distance 为 16 位像素距离|dst 2,016 字节，scratch 为 A(max(src 行距 × H, 4N)) + 6,400。角点按低 11 位 x、后 11 位 y、再 8 位强度解码|
|ST_SORTED|src，quality、limit 和 distance 同上|使用相同结果表和 scratch，省去外部候选表|
|GMM|src 为灰度或 U8 三通道交织。K 为 1…32 个分量，首帧 reset=1，其后为 0|dst 前景图，extra 同输入格式的背景图，aux 为 A(N) 字节的紧密标签流，stride 设 0，索引 y×W+x。scratch 为 2×A(N×K×每分量字节数)+16，灰度用 4，彩色用 7|

GMM 的权重、增减量、权重阈值和背景比例采用 Q8.2 原码 0…1023。方差取 0…1023，最小值 ≤ 初值 ≤ 最大值。两个灵敏度参数各占 8 位。background 控制背景输出，设为 0 时仍绑定 extra，捕获中该地址始终存在。保留 aux 和 scratch 跨帧复用，改变尺寸、格式或分量数后重新查询容量并以首帧启动。每个视频流独占一份状态。提交或回读失败时禁止消费该帧输出，模型可能已被部分更新时应重新初始化。

## 58 字布局

[打包器](../src/ops/feature_packet.c)从零开始构造每个 232 字节任务。表中编号从 0 开始，P(a,b) 表示低 16 位 a、高 16 位 b，两个分量各取低 16 位。S、B、D、E、T 分别代表 src、aux、dst、extra、scratch 的总线地址，小写 s、b、d、e 代表图像行距。X = s×H，Y = A(max(X,4N))，C = A(4N)+16，L = A(N)。共同字段为字 18 = 1、27 = P(W−1,H−1)、30 = S、34 = D，表内给出覆盖项。无效视图贡献零。尺寸字段存在截断，内存边界校验始终用完整字节数。

|请求|字 22|字 28 / 29|地址变更或补充|字 38 起的参数和回读|
|---|---:|---|---|---|
|LBP|7|P(s,d) / 0|无|38 位 0 为绝对差，位 8…15 存阈值原码|
|SAD|19|P(s,d) / P(b,e)|31=B，35=E|38 位 0…1 为值、双输出、掩码三种模式 0/1/2，位 2 选 U16，位 4…5 为块码 0/1/2。39 阈值，40=P(low,high)|
|NCC|17|P(s,32) / b|31=B|38…43 全零起算，同步完成后读取这六个字|
|CCL|3|P(s,L) / P(L,s)|31=34=T，35=S，36=D|38 的 0/1 选 4/8 连通，39=P(min_area,step)|
|ST_CANDIDATES|4|P(s,C) / 0|无|38=0，39 为质量，41 回读候选数|
|ST_CORNER|4|P(C,X) / P(s,3200)|27 单独取 (C−1) 的低 12 位。30=B，31=S，34=T，35=T+Y，36=D，44=T+Y+3200|38=1，40=P(limit,distance)，42 输入候选数，43 回读角点数|
|ST_SORTED|4|P(s,X) / P(0,3200)|34=T，35=T+Y，36=D，44=T+Y+3200|38=2，39 为质量，40 与 43 同上|
|GMM|0|P(s,d) / P(0,e)|32 读旧模型，46 写新模型，33=36=B，35=E|38 固定位 0x600，位 1 为三通道，位 2 为首帧，位 3 为背景输出，位 4…8 为 K−1|

GMM 字 39…43 依次是 P(increment,decrement)、P(weight_threshold,variance_threshold)、P(sensitivity,background_ratio)、P(min_variance,max_variance)、P(initial_weight,initial_variance)。字 44 传入上次计数减一，空表或重置传 0。字 45 回读值加一得到新计数。先检查回读值小于 N×K 再加一，避免回绕。模型区内两个等长分区交替读写，第一帧写第二区，成功后将计数和有效区编号写到末尾 16 字节。匹配图与两个分区在流的整个生命周期内常驻。3 分量已在灰度和彩色实测，软件编码上限 32 尚未逐档实测。

最终点表的第 0–10 位为 x，第 11–21 位为 y，第 22–29 位为无符号分数。现有 [640×400 回归](phase3-hardware.md) 中，计时套件直接对比原始字右移 22 位的值和 8 位参考分数，所测最终点表的最高两位均为零。[候选版复测](release-hardware.md)覆盖 12 组输入，24,980 个候选和两条路径各 2,349 个最终点均通过高位检查，没有误报。其他芯片仍需复核。`openrve_corners_read` 把第 30、31 位视为保留位，先检查整张有效点表。任一保留位置位即返回 -EIO，计数为 0，不交付部分结果。

[完成处理](../src/ops/feature.c)将候选数、角点数和模型计数写入各自逻辑表最后 16 字节的首个 U32，通过部分缓存同步传递。ST 候选数超过 N 或角点数超过 limit 返回 -EOVERFLOW。后续任务读取的历史计数越界时返回 -ERANGE，不提交。

## Unicorn 对照与已知差异

下表记录首次上板前的原始结果。真机版调整了 ST 的两处排序区地址和 GMM 的模型输出地址，修改依据与新版复核见[硬件报告](phase3-hardware.md)。

仓库外的对照环境执行 Luckfox SDK 提交 `824b817f889c2cbff1d48fcdb18ab494a68f69d1` 的 ARM 用户态入口。被测静态库 SHA-256 为 `25601add1cec2e33f5701c31d8190a8d3ff8f261d3f476b3285b045c843f111d`。设备交互由模拟调用接管。每组分别检查 CMD 与 END 输入的全部 58 字和链表状态，再与本库 C 打包器比较。主对照跳过厂商的结果后处理，回读另做标记注入。种子 0x110603，每种配置 256 组，包含对齐、奇数尺寸、非紧凑行距和随机分离地址。ST 最大 2048×2048，GMM 最大 1280×720，其他入口包含 4096×4096。SAD 尺寸向整块取整。

|入口|组数|原始逐字一致|修正翻译器输入后另通过|
|---|---:|---:|---:|
|LBP|512|257|255|
|SAD|3,840|1,536|2,304|
|NCC|256|256|0|
|CCL|512|512|0|
|STCandiCorner|256|256|0|
|STCorner|256|256|0|
|STCorner_Sorted|256|256|0|
|GMM|2,048|2,048|0|
|合计|7,936|5,377|2,559|

第二轮只在外部模拟器中改变翻译器收到的参数，保留第一次原始差异，未改写捕获的寄存器。以下是修正依据和额外探针结果。

1. **LBP 绝对差**。原厂调用层把阈值放在控制区偏移 4，绝对差分支读取偏移 5。255 个非零值都只差字 38。将输入值送到实际读取位置后全部吻合。库直接编码调用者的 8 位原码。
2. **SAD 输出槽**。传入掩码时原厂把掩码对象放到值输出槽，双输出丢失数值地址，U16 时还会放大掩码行距。1,536 组双输出和 768 组仅掩码只差字 28、29、34、35 中的部分字段。将两个图像分别送入通用翻译器的两个槽后全部吻合。库按表中两个槽独立编码。真机确认仅掩码时使用字 35 对应的槽。
3. **ST 计数位置**。128 种尺寸下，原厂候选步在偏移 4×floor(N/2) 写入计数。让分配长度恰好等于该偏移加 16，筛选步能读到注入的 77。再多给 32 字节，128 组都读成 0。库按查询出的逻辑大小统一定位尾部，整块 CMA 容量不会改变偏移。
4. **历史数据**。NCC 预填 256 种首字值及六个通道各 32 个单比特值，原厂把结果区旧值带回字 38…43。GMM 的 64 组探针显示首帧标志不会阻止原厂把旧计数带入字 44。库对 NCC 清零起算，并在 GMM 首帧忽略旧计数。原厂 GMM 方差更新开关在对照中未改变任务字，未单独暴露。
5. **回读与容量**。NCC、GMM、三种 ST 各 32 次结果标记探针，另逐个改变 GMM 字 38…57 以定位计数。128 组 CCL 容量对照确认原厂检查 scratch 至少 N 字节，结果长度传零仍发出相同描述符。库按区域表格式校验完整的 3,072 字节容量。

## 自包含测试

[描述符测试](../tests/feature.c)包含完整 58 字断言、同池紧凑排列 155 组、逐视图缩短一个字节 565 组、地址空间末端、重叠与计数边界。[Linux 模拟驱动](../tests/runtime.c)覆盖寄存器回传、连续模型帧、稀疏标签 254、计数损坏、同步失败、异步超时重等和提前释放。测试通过链接器替身运行，无需设备。

[纯 C 参考](../tests/feature_reference.c)及[数学单测](../tests/feature_math.c)独立于寄存器打包器。LBP、SAD、CCL 和 ST 的参考已结合实测更新。ST 候选提取采用浮点结构张量，GMM 使用通用浮点混合高斯基线，两者都有未复现的硬件定点细节。精确通过的检查与差异按样本在[真机报告](phase3-hardware.md)中分开列出。

|平台|本轮离线结果|
|---|---|
|Mac arm64 Release|CTest 7/7，静态库、动态库和安装后独立消费者通过|
|Linux x86_64|Release 8/8，ASan + UBSan 8/8，安装后动态链接通过|
|ARMv7 hard-float|glibc、musl、uClibc-ng 均构建静态及动态库。QEMU Cortex-A7 每种运行 8 个测试和 2 个动态链接程序，三个导出表一致，公共符号 27 个|

按 [README](../README.md) 构建即可运行仓库内所有宿主测试。数学参考仅测试时链接系统 libm。厂商文件、离线模拟器和对照脚本均留在仓库外。
