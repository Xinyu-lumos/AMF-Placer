# AMF-Placer 学习笔记：PlacementInfo 核心数据模型

> **日期**: 2026-06-21
> **关联笔记**: [[Packing与DetailPlace-学习笔记]] | [[WirelengthOptimizer-线长优化]] | [[DesignInfo与DeviceInfo-设计与器件]]
> **源代码**: `src/lib/HiFPlacer/placement/placementInfo/PlacementInfo.h` (~4500行)

---

## 一、模块定位

PlacementInfo 是 AMF-Placer 的**中央数据总线**——所有模块（Packing、Legalization、WirelengthOptimizer、Spreader、TimingOptimizer）都通过它读写数据。

```mermaid
flowchart TD
    A[PlacementInfo] --> B[Packing]
    A --> C[Legalization]
    A --> D[WirelengthOptimizer]
    A --> E[Spreader/Timing]
```

---

## 二、PlacementUnit 类层次

```mermaid
flowchart TD
    A[PlacementUnit 抽象基类] --> B[PlacementUnpackedCell]
    A --> C[PlacementMacro]
    B --> D[单个 DesignCell<br/>最小不可分割单元]
    C --> E[一组 DesignCell<br/>含相对偏移 + 虚拟Cell]
```

### PlacementUnit 核心属性（基类）

| 属性 | 说明 |
|------|------|
| `anchorX/Y`, `lastAnchorX/Y`, `lastSpreadX/Y` | 三层坐标历史（当前/上次/上次扩散） |
| `fixed / locked / placed` | 状态标志位 |
| `nets` | 连接到此 PU 的 PlacementNet 集合 |
| `DSPcnt, BRAMcnt, LUTcnt, FFcnt, CARRYcnt, MUXcnt` | 资源计数器（构造时自动累计） |

### PlacementMacro 子类型（12 种）

| 粒度 | 类型 | 说明 |
|------|------|------|
| 细粒度 | LUTFFPair, LUTLUTSeries, FFFFPair | 增量打包配对 |
| 中粒度 | HALFCLB, LCLB, MCLB | 半CLB / SLICEL专用 / SLICEM专用 |
| 粗粒度 | CARRY, DSP, BRAM | 级联链宏 |
| MUX | MUX7, MUX8, MUX9 | MUX 级联链 |

**虚拟 Cell 机制**：Macro 可通过 `addVirtualCell()` 添加虚拟单元占用 BEL 资源（如路由 MUX），确保后续合法化时资源不冲突。

---

## 三、PlacementNet 网表模型

```mermaid
flowchart TD
    A[DesignNet 设计网表] --> B[PlacementNet 布局网表]
    B --> C[unitsOfNetPins: 按引脚序的PU列表]
    B --> D[HPWL 边界框<br/>leftPinX, rightPinX, topPinY, bottomPinY]
    C --> E[updateB2BNetWeight<br/>填充QP矩阵 P 和向量 q]
```

- `unitsOfDriverPins` / `unitsOfPinsBeDriven`：区分驱动和负载
- `pinOffsetsInUnit`：层次化坐标（Macro 内叠加 Cell 内偏移）
- `updateB2BNetWeight()`：将超边分解为 B2B 弹簧对，直接写入 Eigen 稀疏矩阵
- `getNewHPWLByTrying()`：在不修改真实坐标时模拟 HPWL 变化（Legalization/Packing 使用）

---

## 四、Bin Grid 空间索引系统

```mermaid
flowchart TD
    A[SharedBELTypeBinGrid] --> B[SLICEL_LUT 网格]
    A --> C[SLICEL_FF 网格]
    A --> D[DSP 网格]
    A --> E[BRAM 网格]
    B --> F[row × col PlacementBinInfo]
    C --> F
    D --> F
    E --> F
```

**三层索引**：
- `SharedBELTypeBinGrid`：每种资源类型独立的 2D bin 网格（避免资源类型间互相干扰）
- `LUTFFBinGrid`：LUT/FF 混合网格（Packing 时搜索近邻）
- `globalBinGrid`：全局合并网格（拥塞评估）

**每个 Bin 记录**：`capacity`（可用 site 数）、`utilization`（实占面积）、`binShrinkRatio`（动态容量缩放）、`cells`（驻留 Cell 集合）、`switchDemandForNets`（布线交换需求）

**坐标到 Bin 映射**（O(1)）：
```
binIdX = (x - startX) / binWidth
binIdY = (y - startY) / binHeight
```

---

## 五、CompatiblePlacementTable（设计→器件映射）

```mermaid
flowchart LR
    A[CellType] --> B[SharedBELType]
    B --> C[Real BEL Names]
    B --> D[Site Type]
```

三层映射：`CellType → SharedBELType → {RealBEL, SiteType}`

- `SLICEM_LUT` 被重映射为 `SLICEL_LUT`（扩散阶段等价处理）
- `cellId2Occupation` 动态调整：Packing 可行性 × 拥塞膨胀 = `getActualOccupation(cell)`
- `cellType2sharedBELTypeOccupation`：每种 Cell 类型占用的 BEL 槽位数

---

## 六、坐标管理

| 操作 | 方法 | 公式 |
|------|------|------|
| 基础更新 | `setAnchorLocation(x,y)` | last=cur, cur=new |
| 扩散平滑 | `setSpreadLocation(x,y,fr)` | new×fr + lastSpread×(1-fr) |
| 带位移限制 | `setSpreadLocation_WithLimitDisplacement` | fr /= (dis/limit) |
| 强制覆盖 | `setAnchorLocationAndForgetTheOriginalOne` | 直接覆写 |

**Cell 与 PU 坐标关系**：
- UnpackedCell：Cell 坐标 = PU 坐标
- Macro 内 Cell：Cell 坐标 = PU 锚点 + 相对偏移量

---

## 七、要点总结

1. **PlacementInfo = 数据总线**，所有模块围绕它做读写
2. PlacementUnit 抽象层**统一管理独立 Cell 和多 Cell Macro**
3. Bin Grid 实现**按资源类型独立的空间索引**（O(1) 定位）
4. PlacementNet 直接**驱动 QP 矩阵构建**（B2B 模型的核心）
5. 三层坐标存储（anchor/lastAnchor/lastSpread）支持**遗忘因子平滑**
6. CompatiblePlacementTable 提供**设计到器件的多级映射**

> 下一篇: [[DesignInfo与DeviceInfo-设计与器件]] — 网表与器件模型
