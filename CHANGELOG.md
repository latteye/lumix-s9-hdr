# 更新日志与真机排障记录 (Changelog & Hardware Notes)

## `v0.2.0`（2026-12-29）

> 🔬 想了解本版本速度提升近一半背后的完整架构、NEON 指令、算法原理与论文/标准出处，请阅读深度技术文档：**[`docs/v0.2.0-optimization-deep-dive.md`](./docs/v0.2.0-optimization-deep-dive.md)**。

### ✨ 新增功能与性能优化
- **性能显著增强（实机耗时缩短近一半）**：接入 DC-S9 `FW 0210` 原生 RTOS 辅助任务调度，实现 JPG（Core 0 解码 ∥ Core 1 融合编码）与 RW2（双核并发解码/融合/编码）真机双核 SMP 流水线；配合 20.6 MiB DRAM 整图预读（`JPG_PRELOAD`）、全链路 AArch64 NEON 向量化（Loeffler Q15 IDCT/FDCT、V8 单周期 `RBIT` + 12-bit LUT、3 帧 NEON MLE、单遍双尺度对齐）与零拷贝 `DFS_Rename` 提交，14-bit `JPG + RW2 + Ultra HDR` 总耗时从 ~40 秒降至 **~24–25 秒**，纯 JPG HDR 仅需 **~5–6 秒**。
- **极速模式与去鬼影升级**：新增菜单第 10 项 `极速合成`（定点 Mertens 融合、辅助帧跳过色度 AC、直拷参考帧 MPF 预览）；升级缩略图引导 64-bin 曝光映射去鬼影与选择性运动区熵跳步。
- **Ultra HDR 增益图支持（实验性，仅限 Android 查看）**：新增菜单第 11 项 `Ultra HDR`，在保持 SDR 主图与实时 LUT 色彩完全兼容的前提下，单遍流式生成 `1/8` 分辨率高光 Gain Map 并嵌入标准 `APP1 GContainer XMP` 及 Gain Map 内部 `APP1 hdrgm XMP` + `APP2 ISO/IEC 21496-1` 元数据。**当前机内直出仅支持在 Android 设备（及支持 Google GContainer XMP 的查看器）上以 Ultra HDR 点亮高光；Apple iOS / macOS 原生相册暂不支持（原因见下方实机排障结论）**。

---

### 🔍 重要硬件排障日志：DC-S9 Lumix Lab Wi-Fi 缩略图卡死根因定位

#### 1. 问题现象
开启 `Ultra HDR` 拍摄后，相机通过 Wi-Fi 连接手机 **LUMIX Lab** 时缩略图列表会**永久卡死**无法刷出；并且存在极易误导排查的状态粘滞现象：
- 只要 SD 卡 `DCIM` 目录中仍存在触发问题的 JPEG，即使反复**拔电池冷复位**，Lumix Lab 仍会再次卡死；
- 一旦该问题触发过，即使只删除文件而不拔电池，DC-S9 内存中已卡死的 Wi-Fi/PTP 预览服务也不会自行恢复，必须**先删除问题照片 + 再拔插电池冷复位**才能恢复正常。

#### 2. 单变量对照实验与铁证（2026-12-29，DC-S9 `FW 0210` 实机验证）
1. **对照组 A（原生 SDR HDR，`ULTRA_HDR=0`）**：连拍 2 张，Lumix Lab 秒出缩略图。
2. **对照组 B（保留原厂 2 项 `APP2 MPF` + 移除主图 `APP2 ISO 21496-1` + 保留 `APP1 GContainer XMP` 与文末完整 Gain Map JPEG）**：
   - 实拍 `P1023251.JPG`（`3,602,759 B`），**Lumix Lab 秒出缩略图**；
   - **Android 设备原生识别并显示 `Ultra HDR` 徽标与高光渲染**。
3. **单变量实验 C（原地修改同一张 `P1023251.JPG`）**：
   - 文件总大小严格保持 `3,602,759 B` 不变；
   - `E1 (MPF2)` 预览图偏移严格保持 512 字节对齐（`0x333000`）不变；
   - 主图**不添加** `APP2 ISO 21496-1`；
   - **唯一变量**：仅将 `APP2 MPF` 的 `NumberOfImages` 从 `2` 改为 `3`（追加第 3 项指向文末 Gain Map），并同步扣减主图与 `MPF2` 之间 8 字节零填充及 XMP `Item:Padding`。
   - **实机结果**：插回相机连接 Lumix Lab **立即复现缩略图卡死**。

#### 3. 最终结论与固件约束（不可回退红线）
- **确凿根因**：松下 DC-S9 `FW 0210` 机内 Wi-Fi/PTP 媒体扫描/预览服务对 JPEG `APP2 MPF` 解析存在硬约束，**遇到 `NumberOfImages == 3` 的多图 MPF JPEG 会直接导致机内预览服务死锁**。
- **固件强制不变量（`src/jpeg_hdr.c`: `uhdr_write_primary_prefix`）**：
  - 当源锚帧携带松下原生 2 项 `APP2 MPF`（96 字节，含 `dep=(2,0)` 与末尾 8 字节松下填充尾）时，**必须原样保留该 2 项 `APP2 MPF` 仅更新 `E0/E1` 长度与偏移**，绝不可在机内直出文件中将其改为 3 项 `MPF`，同时省略主图 `APP2 ISO 21496-1`；
  - `APP1 GContainer XMP` 保留原厂 `rdf:about="uuid:..."` 并置于原厂 `APP2 MPF` 之前，文末 Gain Map JPEG 内部完整保留 `APP1 hdrgm XMP` 与 `APP2 ISO/IEC 21496-1` 二进制元数据。
- **跨平台显示兼容性现状**：
  - ✅ **DC-S9 机内回放 / 手机 LUMIX Lab**：100% 稳定，秒出缩略图；
  - ✅ **Android / Chrome 等支持 Google GContainer XMP 协议的终端**：原生识别 `Ultra HDR` 并点亮高光；
  - ⚠️ **Apple iOS 18+ / macOS 原生「照片」App**：Apple `ImageIO` 要求主图 `APP2 MPF` 中显式列出 Gain Map 为独立条目（即 `MPF=3`），与 DC-S9 Lumix Lab 预览服务的硬限制互斥。因此机内直出文件优先保证**相机与 Lumix Lab 绝对不卡死**；如需在 iPhone / Mac 上点亮高光，须在导出到电脑/手机后由外部工具无损补写 `MPF=3`（且不要再拷回相机 SD 卡）。后续也会结合用户反馈评估是否增加离线转换脚本或可选开关。

---

## `v0.1.0`

- 首个公开测试版：支持 DC-S9（`MC8259`，`FW 0210`）机内 3 张包围流式合成原生 14-bit V8 `.RW2` + 套实时 LUT `.JPG`、`960×640` 中文仿松下拍摄菜单、一键联动机内 AEB、真 14-Bit RAW 开关与 `CONTENTS.D00` 回放库同步清理。
