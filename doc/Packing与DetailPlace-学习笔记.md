# AMF-Placer Day 1 学习笔记：Packing 与 Detail Place

> **日期**: 2026-06-21 (Day 1)
> **代码仓**: AMF-Placer (HiFPlacer)
> **源代码路径**: `src/lib/HiFPlacer/placement/`

---

## 一、整体 Placement 流程总览

AMF-Placer 是一个面向 Xilinx UltraScale FPGA 的布局器，整个 Placement 流程分为三个大阶段：

```mermaid
flowchart LR
    A[初始 Packing] --> B[全局布局 Global Place]
    B --> C[最终 Packing 与 合法化 Detail Place]
```

- **初始 Packing**：从网表中识别 Macro（DSP/BRAM/CARRY/MUX/LUTRAM），将相关 Cell 聚类
- **全局布局**：将 PlacementUnit 迭代优化到合法位置附近
- **Detail Place**：精确合法化，将 PUs 绑定到具体 DeviceSite

---

## 二、Packing 机制详解

Packing 的核心目标：**将网表中的逻辑元素（LUT/FF/MUX/CARRY/DSP/BRAM）打包成可以放入 FPGA Site 的 PlacementUnit**。

Packing 分为 **三个阶段**：

```mermaid
flowchart TD
    A[Initial Packer] --> B[Parallel CLB Packer]
    B --> C[Incremental BEL Packer]
```

### 2.1 第一阶段：InitialPacker（网表级 Packing）

**文件**: `packing/InitialPacker.h`, `packing/InitialPacker.cc`

**核心功能**：通过**模式匹配**从设计网表中识别 Macro，将互连的相关 Cell 组合成 `PlacementMacro`。

```mermaid
flowchart TD
    A[扫描网表 Cell] --> B[模式匹配]
    B --> C[生成 PlacementMacro]
    C --> D[剩余 Cell → UnpackedCell]
```

**识别的 Macro 类型**：

| 方法 | Macro 类型 | 识别依据 |
|------|-----------|---------|
| `findDSPMacros()` | DSP Chain | 通过 `ACIN/BCIN/PCIN` 端口级联 |
| `findBRAMMacros()` | BRAM Chain | 通过 `CAS` 端口级联 |
| `findCARRYMacros()` | CARRY Chain | 通过 `CI` 端口级联，同时打包直连 LUT/FF |
| `findMuxMacros()` | MUX Chain | 通过 `I0/I1` 端口级联 |
| `findLUTRAMMacros()` | LUTRAM Macro | 共享地址/数据位的 LUTRAM |
| `LUTFFPairing()` | LUT-FF Pair | LUT 只有一个扇出时直接配对 |

**关键数据结构** — `PackedControlSet`：
- 用于管理同一 CLB Site 内 FF 的**控制集兼容性**
- 同一 Control Set 内的 FF 共享 CLK/SR/CE，才能被打包在一起
- 每个 CLB Site 最多 **4 个 ControlSet**，每个 ControlSet 最多 **4 个 FF**

### 2.2 第二阶段：ParallelCLBPacker（CLB 站点级 Packing）

**文件**: `packing/ParallelCLBPacker.h`, `packing/ParallelCLBPacker.cc`

**核心功能**：将 LUT/FF/MUX/CARRY 并行打包到合法的 CLB Site 中。

**算法基础**：基于论文 [Li & Pan, TCAD 2019] 的 "Placement Without Explicit Packing" **Algorithm 1**。

```mermaid
flowchart TD
    A[PlacementUnit 列表] --> B[CLB Site 优先级队列]
    B --> C[打包 Cluster 到 Site]
    C --> D[更新 PQ 并重复]
```

**核心步骤**（对应 `PackingCLBSite::updateStep()`）：

1. **找邻居**：`findNeiborPUsFromBinGrid()` — 在当前 Site 周围搜索候选 PlacementUnit
2. **建集群**：`findNewClustersWithNeighborPUs()` — 将兼容的 PUs 组合成 `PackingCLBCluster`
3. **评分排序**：`updateScoreInSite()` — 根据 **HPWL 变化 + 连通性 + 时序** 计算 cluster 得分
4. **确定绑定**：PQ 顶部稳定若干个迭代后，确定将 PUs 绑定到此 Site

**PackingCLBCluster 的打包约束**（对应 `addPU()`）：
- **LUT 约束**：最多 **8 个** LUT Site，LUT6 需要独占两个 slot
- **FF 约束**：4 个 ControlSet × 4 FF = 最多 **16 个 FF**
- **MUX 约束**：MUX 会占用寄存器输入线，需要检查兼容性
- **CARRY 约束**：CARRY Chain 需要连续的 Site 来放置

### 2.3 第三阶段：IncrementalBELPacker（增量化打包）

**文件**: `packing/IncrementalBELPacker.h`, `packing/IncrementalBELPacker.cc`

**核心功能**：在全局布局过程中，根据 **距离 + 互连密度 + 兼容性** 增量配对 LUT/FF。

```mermaid
flowchart TD
    A[KD-Tree 查找近邻] --> B[检查兼容性]
    B --> C[配对 LUT-FF 或 FF-FF]
    C --> D[更新为 PlacementMacro]
```

---

## 三、Detail Place（合法化）机制详解

Detail Place 的核心目标：**将 Packing 后的 PlacementUnit 精确映射到 FPGA 器件的合法 DeviceSite 上**。

两项 Legalizer 协同工作：

```mermaid
flowchart TD
    A[Macro Legalizer] --> B[处理 DSP/BRAM/CARRY]
    C[CLB Legalizer] --> D[处理 SLICEM/SLICEL]
```

### 3.1 MacroLegalizer（多 Site Macro 合法化）

**文件**: `legalization/MacroLegalizer.h`, `legalization/MacroLegalizer.cc`

负责 DSP/BRAM/CARRY 这些**占据多个 Site** 的 Macro 的合法化。

**三段式合法化流程**：

```mermaid
flowchart TD
    A[Rough Legalize] --> B[Fixed-Column Legalize]
    B --> C[DP Exact Legalize]
```

- **Rough Legalize**：将 Macro 中的每个 Cell 当作独立标准单元合法化（不保证连续性）
- **Fixed-Column Legalize**：将同一 Macro 的 Cell 约束到**同一列**
- **DP Exact Legalize**：使用**动态规划**确保 Macro 内 Cell 在列内**连续排列**

**关键步骤**：
1. `mapMacrosToColumns()` — 将宏映射到对应的资源列（BRAM/DSP/CARRY 列）
2. `resolveOverflowColumns()` — 将溢出的列元素扩散到相邻列
3. `createBipartiteGraph()` — 构建 PU-Site 的**最小代价二分图匹配**
4. `DPForMinHPWL()` — 对每列执行 DP，最小化 HPWL 变化

### 3.2 CLBLegalizer（单 Site CLB 合法化）

**文件**: `legalization/CLBLegalizer.h`, `legalization/CLBLegalizer.cc`

负责 SLICEM/SLICEL（普通逻辑 CLB）的合法化，**每个 PlacementUnit 占据一个 Site**。

```mermaid
flowchart TD
    A[Rough Legalize] --> B[Fixed-Column Legalize]
    B --> C[DP Exact Legalize]
    C --> D[二分图匹配迭代]
```

- **SLICEM**：可实例化为 LUTRAM 和移位寄存器
- **SLICEL**：只能实例化为普通逻辑和 CARRY Chain

**核心算法**：
- `roughlyLegalize()`：通过**最小代价二分图匹配**将 PUs 匹配到附近的候选 Site
- `fixedColumnLegalize()`：将 PU 限制在特定列内
- `DPForMinHPWL()`：对每列内 PUs 进行**动态规划**精确排序

### 3.3 合法化的代价评估

两种 Legalizer 都使用以下代价函数评估合法化质量：

**代价 = HPWL 变化 + 位移距离**

其中 HPWL 变化通过 `getNewHPWLByTrying()` 计算——当 PU 移动到候选 Site 位置时，所有相关 Net 的 HPWL 变化总和。位移距离则惩罚离原始位置太远的绑定。

---

## 四、全局布局中的 Packing 与 Detail Place 联动

从 `GlobalPlacer::GlobalPlacement_CLBElements()` 可以看到每轮迭代的执行顺序：

```mermaid
flowchart TD
    A[Wirelength 优化 QP] --> B[Cell Spreading]
    B --> C[Macro 合法化]
    C --> D[CLB 合法化]
```

1. **QP 线长优化**（`WLOptimizer`）：降低线长下界
2. **Cell Spreading**（`GeneralSpreader`）：均匀分布单元，降低拥塞
3. **Macro Legalize**（`MacroLegalizer`）：DSP/BRAM/CARRY 合法化（第 8 轮迭代后开始）
4. **CLB Legalize**（`CLBLegalizer`）：SLICEM/SLICEL 合法化

随着迭代进行，伪网权重逐步增加，合法化从 Rough → Fixed-Column → Exact DP 逐步收紧。

---

## 五、关键数据结构总结

| 结构 | 位置 | 用途 |
|------|------|------|
| `PlacementUnit` | `PlacementInfo.h` | 布局的基本单元（抽象） |
| `PlacementMacro` | `PlacementInfo.h` | 多 Cell 组成的宏（DSP/BRAM/CARRY/MUX 等） |
| `PlacementUnpackedCell` | `PlacementInfo.h` | 未打包的独立 Cell |
| `PackedControlSet` | `ParallelCLBPacker.h` | 同一 CLB 内 FF 的控制集管理 |
| `PackingCLBCluster` | `ParallelCLBPacker.h` | FPGA CLB Site 内的候选打包集群 |
| `PackingCLBSite` | `ParallelCLBPacker.h` | 封装 CLB Site 的打包状态 |
| `SiteBELMapping` | `ParallelCLBPacker.h` | Cell 到 BEL 的映射表 |
| `MinCostBipartiteMatcher` | `MinCostBipartiteMatcher.h` | 最小代价二分图匹配求解器 |

---

## 六、核心算法一览

| 算法 | 应用位置 | 用途 |
|------|---------|------|
| **BFS 模式匹配** | `InitialPacker` | 沿级联端口搜索识别 Macro |
| **最大基数匹配** | `PackingCLBCluster::maxCardinalityMatching()` | 配对 LUT 共享 BEL |
| **优先级队列竞标** | `PackingCLBSite` | 多个 Site 竞争打包 PUs |
| **最小代价二分图匹配** | `CLBLegalizer` / `MacroLegalizer` | PU-Site 精确匹配 |
| **动态规划 DP** | `DPForMinHPWL()` | 列内 PUs 排序最小化 HPWL |
| **KD-Tree 近邻搜索** | 多处使用 | 快速查找候选 Site / 邻居 PU |

---

## 七、Day 1 学习要点总结

1. **Packing 不是一个独立步骤**——它贯穿整个 Placement 流程，从初始网表分析到最终合法化
2. **InitialPacker 负责 Macro 识别**，通过 BFS 沿级联端口扩展识别 DSP/BRAM/CARRY/MUX 链
3. **ParallelCLBPacker 是核心**，它将 LUT/FF 等打包到 CLB Site，通过优先级队列竞标机制完成
4. **Detail Place 的核心是合法化**，分 Rough → Fixed-Column → DP Exact 三阶段逐步收紧
5. **控制集兼容性**是 FPGA Packing 的特殊约束，FF 只有在相同 CLK/SR/CE 下才能打包在一起
6. **二分图匹配 + 动态规划**是 Detail Place 的两大核心算法

> **下一篇**: 将深入分析 WirelengthOptimizer 和 GeneralSpreader 的全局布局优化算法。
