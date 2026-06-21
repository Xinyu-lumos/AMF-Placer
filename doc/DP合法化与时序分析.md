# AMF-Placer 学习笔记：DP 合法化与时序分析

> **日期**: 2026-06-21
> **关联笔记**: [[Packing与DetailPlace-学习笔记]] | [[ParallelCLBPacker-并行打包算法]] | [[B2B线长模型-从HPWL到QP]]
> **源代码**: `legalization/CLBLegalizer.cc:187-334` | `legalization/MacroLegalizer.cc:183-388` | `placementTiming/PlacementTimingInfo.cc`

---

# Part A：DPForMinHPWL 动态规划合法化

## A.1 问题定义

**输入**：一列内 $N$ 个 PU（已按 Y 坐标升序排列），$M$ 个 Site（已按 siteY 升序排列）

**输出**：PU 到 Site 的 1-to-1 映射，最小化总 HPWL 增量

**约束**：PU 在列内保持 Y 序不变（PU A 的 Y < PU B 的 Y → A 必须在 B 上方）

```mermaid
flowchart TD
    A[列内 Site/PU 按 Y 排序] --> B[DP 前向计算]
    B --> C[fChoice 逆向回溯]
    C --> D[输出 PU-Site 匹配]
```

---

## A.2 状态定义

$$f[i][j] = \text{前 } i+1 \text{ 个 PU (0..i) 放置到前 } j+1 \text{ 个 Site (0..j) 的最小 HPWL 增量}$$

- $i \in [0, N)$：PU 索引
- $j \in [0, M)$：Site 索引
- 辅助数组 `fChoice[i][j]`：标记 PU i 是否放置在 Site j 位置

---

## A.3 状态转移方程

### 基本情况（i=0）

$$f[0][j] = \min_{k \le j} \Big[\Delta W\big(\text{PU}_0,\; \text{site}[k-H_0+1]\big)\Big]$$

第一个 PU（高度 $H_0$）必须占用连续 $H_0$ 个 Site。$f[0][j]$ 是前缀最小值（随 j 增大单调非增）。

### 一般转移（i ≥ 1）

$$f[i][j] = \min\begin{cases}
f[i][j-1] & \text{（跳过 Site j，不在此放置 PU i）} \\[6pt]
f[i-1][j-H_i] + \Delta W\big(\text{PU}_i,\; \text{site}[j-H_i+1]\big) & \text{（PU i 占用 Site 区间 [j-H_i+1, j]）}
\end{cases}$$

其中 $H_i$ = PU i 占用的 Site 数（CLB = 1，Macro 可变）。

**循环下界**：$j$ 从 `totalMacroCellNum - 1` 开始——前 i+1 个 PU 至少需要这么多 Site。

---

## A.4 路径回溯

```mermaid
flowchart TD
    A[从最后一个 PU 的最优底端开始] --> B{fChoice[i][j] == 1?}
    B -->|否| C[j--, 跳过未选 Site]
    C --> B
    B -->|是| D[记录 PU i → Site j-H_i+1]
    D --> E[j -= H_i, i--]
    E --> F{i < 0?}
    F -->|否| B
    F -->|是| G[回溯完成]
```

`fChoice[i][j] = 1` 标记此处选择了"放置 PU i"（第二项更优），`= 0` 表示跳过（第一项更优）。

---

## A.5 Macro 连续性保证

| 机制 | 实现 |
|------|------|
| **PU 高度** | `getMarcroCellNum()` 返回占用 Site 数 |
| **Site 连续性校验** | `site[j].siteY - site[j-H+1].siteY == H-1`（不连续=无穷大代价） |
| **BRAM 偶对齐** | 多 Cell BRAM Macro 起始 siteY 必须为偶数 |
| **时钟域一致性** | 非 CARRY 类 Macro 必须整个落在同一时钟域 |

---

## A.6 代价函数

$$\Delta W(\text{PU}, \text{site}) = \sum_{n \in \text{nets}(\text{PU})} \big[\text{HPWL}_{\text{new}}(n) - \text{HPWL}_{\text{ori}}(n)\big]$$

- 对 PU 的每个关联 Net，分别计算原始 HPWL 和 PU 移到 site 后的新 HPWL
- 跳过超大 net（>10000 pin 的时钟 net）
- Macro 版本额外除以 `numCellsInMacro`（平均化单 Cell 代价）
- `y2xRatio` 平衡 X/Y 方向

**DP 最小化 HPWL 增量，而非纯位移。**

---

## A.7 CLB vs Macro DP 差异

| 维度 | CLBLegalizer | MacroLegalizer |
|------|-------------|----------------|
| PU 高度 H | 恒为 1 | 可变（1~N） |
| 多 Site 分配 | 每 PU 1 个 | 每 PU H 个连续 |
| 时钟域检查 | ❌ | ✅ |
| BRAM 偶对齐 | ❌ | ✅ |
| 代价归一化 | 直接 HPWL | /numCellsInMacro |

---

## A.8 复杂度

对每列：**O(N·M)**。所有列 `#pragma omp parallel for` 并行。总体 $O(\sum N_c \cdot \sum M_c)$。

---

# Part B：PlacementTimingInfo 静态时序分析

## B.1 时序图数据结构

```mermaid
flowchart TD
    A[TimingNode] --> B[Cell 指针 + arrival/required]
    A --> C[longestPathLength<br/>forwardLevel + backwardLevel]
    D[TimingEdge] --> E[src→sink Cell<br/>delay = 1ns 常数]
    A --> D
    D --> A
```

**存储**：`nodes[]`（按 Cell ID 索引），`edges[]`，每节点维护 `inEdges`/`outEdges`。

**层级化**：`forwardlevel2NodeIds[i]` / `backwardlevel2NodeIds[i]`——BFS 从寄存器出发的拓扑层。

---

## B.2 构建流程（buildSimpleTimingGraph）

```mermaid
flowchart TD
    A[每个 Cell → 一个 TimingNode] --> B[寄存器标记 isRegister]
    B --> C[每条 Net: Driver→Load 逐对建边]
    C --> D[所有边 delay = 1ns 常数]
    D --> E[forwardLevelization + backwardLevelization]
    E --> F[setLongestPathLength]
```

**关键设计**：边延迟统一为 **1ns 常数**（布局阶段位置未确定，无法用物理距离建模延迟）。时序驱动依赖**逻辑级数**而非物理延迟。

---

## B.3 前向传播（Arrival Time）

$$\text{arrival}(v) = \max_{u \in \text{pred}(v)} \Big[ \text{arrival}(u) + \text{delay}(u \to v) + \text{innerDelay}(u) \Big]$$

- 层内 OpenMP 并行（同层节点无依赖）
- 取所有输入路径的**最大值**
- 记录 `slowestPredecessorId` 供关键路径回溯

---

## B.4 后向传播（Required Time）

$$\text{required}(v) = \min_{w \in \text{succ}(v)} \Big[ \text{required}(w) - \text{delay}(v \to w) - \text{innerDelay}(w) \Big]$$

- 初始化所有节点 `required = clockPeriod`（默认 10ns）
- 取所有后继路径的**最小值**（最紧约束）
- 记录 `earliestSuccessorId`

---

## B.5 Slack 与关键路径

$$\text{slack}(v) = \text{required}(v) - \text{arrival}(v)$$

- 负 slack = 时序违例
- `updateCriticalPath()`：找到 `max(arrival)` 作为关键路径终点
- `backTraceDelayLongestPathFromNode()`：沿 `slowestPredecessorId` 逆向回溯最长延迟路径

---

## B.6 延迟模型参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| 边延迟 | 1ns（常数） | 所有 net 延迟统一 |
| Cell innerDelay | 0.1ns | LUT/FF 内部延迟，DSP=1.3ns |
| Clock Period | 10ns | 可针对特定时钟网配置 |

---

## B.7 路径聚类分析

`DFSFromNode` / `BFSFromNode`：从高关键度节点出发，沿 $forwardLevel + backwardLevel$ 搜索前后继中路径长度超过阈值的节点集合。这些节点集被用于 **TimingOptimizer 的关键路径聚类**——同一关键路径上的 Cell 被聚集到同一 Clock Region Column。

---

## B.8 要点总结

1. **DP 合法化 $f[i][j]$ 状态定义**：前 i 个 PU 塞入前 j 个 Site 的最小 HPWL 增量
2. **转移 O(N·M)**：跳过（$f[i][j-1]$）或放置（$f[i-1][j-H_i] + \text{Cost}$）
3. **Macro 连续性**通过 SiteY 差值校验 + BRAM 偶对齐 + 时钟域一致性三重保障
4. **STA 边延迟统一 1ns**——布局阶段用逻辑级数而非物理距离指导时序
5. **前向 max + 后向 min** 是标准 STA 算法，层内 OpenMP 并行
6. **关键路径回溯**：沿 `slowestPredecessorId` 逆向 + `earliestSuccessorId` 正向

> 上一篇: [[ParallelCLBPacker-并行打包算法]] | 返回总览: [[B2B线长模型-从HPWL到QP]]
