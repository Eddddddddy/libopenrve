# RV1106 / Luckfox 内核配置

核对基线为 Luckfox SDK 824b817f889c2cbff1d48fcdb18ab494a68f69d1，Linux 5.10.160，RVE 驱动 1.0.6。其他 BSP 先核对 ioctl 编号、结构体大小及堆实现。尤其要确认目标芯片确有 RVE，不能从 RV1106 的节点推断所有 RV1103 板型都可用。

## 配置独立的内核构建目录

在开发者自己的内核源码副本中，用板型原有 defconfig 初始化单独的输出目录。以下只修改该输出目录中的配置，要求先设置 K、OUT、ARCH=arm 和 CROSS_COMPILE。保留板型已有的时钟、中断、引脚、CMA 及启动介质配置。

```sh
test -f "$OUT/.config" || exit 1
"$K/scripts/config" --file "$OUT/.config" \
    -e ROCKCHIP_RVE -e CMA -e DMA_CMA -e DMA_SHARED_BUFFER \
    -e DMABUF_HEAPS -e DMABUF_HEAPS_CMA -e DMABUF_PARTIAL -e SYNC_FILE
make -C "$K" O="$OUT" olddefconfig
grep -E '^CONFIG_(ARCH_ROCKCHIP|ROCKCHIP_RVE|CMA|DMA_CMA|DMA_SHARED_BUFFER|DMABUF_HEAPS|DMABUF_HEAPS_CMA|DMABUF_PARTIAL|SYNC_FILE)=' "$OUT/.config"
```

检查每项是否为 y。RVE 依赖 ARCH_ROCKCHIP，CMA 堆依赖 DMABUF_HEAPS 和 DMA_CMA。上述版本中，drivers/dma-buf/heaps/Makefile 将 DMABUF_HEAPS_CMA 直接对应到 rk_cma_heap.o。SYNC_FILE 用于异步输出 fence，同步模式可单独工作。无需开启 RVE 的 procfs/debugfs。按并发工作区、相机占用和碎片预留 CMA，分配失败时检查 CmaFree 与实际连续可用区。

## 设备树

在 arch/arm/boot/dts/rv1106.dtsi 中找到已定义但默认关闭的 rve@ffad0000。确认兼容串为 rockchip,rve，寄存器区长度 0x1000，SPI 111，IVE 的 AXI 与 AHB 时钟来自板型 SoC 定义。只在板级 DTS 覆盖已有标签，避免重复定义资源。

```dts
&rve {
    status = "okay";
};
```

在独立构建目录编译与目标匹配的内核和 DTB。用 dtc 反编译最终 DTB 检查 status、reg、clocks、interrupts。若找不到已有标签，先核实该 SoC 的资源定义。本文不包含烧录操作。

## 在已获准的临时系统确认

- 检查 /dev/rve、/dev/dma_heap/cma 和 /proc/meminfo 的 CmaTotal、CmaFree。限制设备访问权限，驱动接受任务中的物理地址。
- GET_VER 与 GET_HW_VER 成功可能返回 1。库检查驱动主版本和硬件数量。没有按算子枚举能力的 ioctl，版本号不能证明光流可用。
- ALLOC 后对同一堆的 fd 调用 GET_PHYS。库检查整段首尾都能用 32 位地址表示，按系统页对齐分配。外部相机 fd 不具备这些保证。
- 此驱动不 attach dma-buf。普通整块缓存同步只遍历已附着设备，此处可能什么都不做。RK 的 SYNC_PARTIAL 对物理区间直接维护缓存，每次 CPU 访问都配对 START/END，即使区间覆盖整块。若 ioctl 缺失或失败，库将错误返回调用方。
- 此版本的缓存型 CMA 堆用 CPU 清零。库在映射成功后、返回缓冲区前对完整映射执行一次 `SYNC_PARTIAL` END/RW，避免首次 DMA 输出被滞后的清零写回覆盖。失败时释放缓冲并返回错误。用户无需预写输出，后续 CPU 访问仍按实际区间配对。见[首次写入复测](release-hardware.md)。
- 同步等待与异步 fence 都需要检查结果区。驱动超时可能复位硬件，异步也可能在后续调度时才清理。超时后保留未完成工作区，不能直接复用其 DMA 内存。
