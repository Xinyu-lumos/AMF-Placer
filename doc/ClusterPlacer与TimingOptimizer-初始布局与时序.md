# AMF-Placer 学习笔记：ClusterPlacer 与 TimingOptimizer

> **日期**: 2026-06-21
> **关联笔记**: [[Packing与DetailPlace-学习笔记]] | [[WirelengthOptimizer-线长优化]] | [[GeneralSpreader-扩散算法]]
> **源代码**: `src/lib/HiFPlacer/placement/globalPlacement/ClusterPlacer.cc` | `src/lib/HiFPlacer/placement/placementTiming/PlacementTimingOptimizer.cc`

---

## 一、模块定位

```mermaid
flowchart TD
    A[ClusterPlacer 初始粗布局] --> B[WirelengthOptimizer QP 优化]
    C[TimingOptimizer STA 分析] --> B
    B --> C
```

- **ClusterPlacer**：提供**良好的初始解**，避免 QP 从零开始
- **TimingOptimizer**：在迭代中提供**时序反馈**，驱动关键路径收紧

---

## 二、ClusterPlacer —— 多级聚类初始布局

### 2.1 三阶段聚类策略

```mermaid
flowchart TD
    A[Clock-Based 聚类] --> B[Long-Path 聚类]
    B --> C[剩余单元补全]
    C --> D[PaToH 超图划分]
```

**Clock-Based 聚类**（`createClockBasedClusterUnits`）：
- 同一时钟域下、规模 20~5000 Cell 的单元聚合
- 避免跨时钟域干扰
- 设计中时钟 ≤20 时启用

**Long-Path 聚类**（`createLongPathClusterUnits`）：
- 筛选关键路径上高扇出节点（≥16）的扇出单元
- 将时序相关的关键路径单元聚在一起
- 被提取的 Cell 标记为已用

**剩余补全**（`createSinglePUClusterUnits`）：
- 未入任何 Cluster 的独立单元单独成簇

**PaToH 超图划分**：
- 约束：最小 Cell 数、DSP 上限 96、BRAM 上限 24
- 最大切割率 0.033，过大则 0.1 重试

### 2.2 SA 布局 + 位置回映射

```mermaid
flowchart TD
    A[构建 Cluster 邻接矩阵] --> B[SA 模拟退火求解]
    B --> C[得到 Cluster 网格坐标]
    C --> D[每个 PU 取所属 Cluster 中心]
```

- SA 目标：最小化 Cluster 间总连线长度
- 默认 10 万次迭代，10 次重启
- `y2xRatio` 校准行列延迟不对称
- 结果作为每个 PU 的初始锚点位置

---

## 三、PlacementTimingOptimizer —— 时序驱动优化

### 3.1 时序分析流程

```mermaid
flowchart TD
    A[Pin 坐标计算] --> B[逐边 net delay 估计]
    B --> C[正向传播 Arrival Time]
    C --> D[反向传播 Required Time]
    D --> E[回溯关键路径]
```

**延迟模型**：三段分段多项式（按距离 <3 / 3~6 / >6）：

```
delay = (C₀ + X^0.3·C₁ + Y^0.3·C₂ + X^0.5·C₃ + Y^0.5·C₄) / 1000
```

- 跨时钟域列惩罚：+0.5ns/列
- 最小钳位 0.05ns
- 这是**保守估计模型**，用于引导布局而非签核

### 3.2 关键路径聚类干预

当检测到时序违规时，TimingOptimizer 会**直接修改布局**：

```mermaid
flowchart TD
    A[DFS 收集关键路径 Cell] --> B[统计 ClockRegion 分布]
    B --> C{某列聚集 > clusterThrRatio?}
    C -->|是| D[水平移动到该列中心]
    C -->|否| E[继续下一组]
    D --> F[列拉伸腾空间]
```

**列拉伸**（`stretchClockRegionColumns`）：
- 目标列拥挤时（stretchRatio>1），在 Y 方向线性拉伸
- 限幅 Y ∈ [5%, 95%] 芯片边界

### 3.3 Effect Factor 渐进机制

```
STA次数 ≤30: effectFactor = STA_Cnt / 30        (线性 0→1)
STA次数 >30: effectFactor = 1 + (cnt-30) × 0.3   (减速增长)
```

| 阶段 | effectFactor | 含义 |
|------|-------------|------|
| 早期 | 0→1 | 线长优化为主，时序缓慢介入 |
| 中期 | 1→1.3 | 时序权重逐步加大 |
| 后期 | 1.3+ | 持续低速增长 |

**设计理念**：避免在布局早期因不稳定 slack 值做出错误决策。

### 3.4 与 WirelengthOptimizer 的交互

| 提供的数据 | WirelengthOptimizer 如何使用 |
|-----------|---------------------------|
| `getEffectFactor()` | 控制时序项在 QP 总目标中的权重占比 |
| `getNetActualSlackPinNum()` | 为时序关键 Net 提高 B2B 权重 |
| `getSlackThr()` | 决定 slack 阈值，过滤非关键 net |
| `getPUId2Slack()` | 最差 slack 值，指导 Slack 伪网强度 |

TimingOptimizer 还在 QP 迭代间隙通过 `clusterLongPathInOneClockRegion` 直接物理移动单元，QP 则以修改后的布局为基础继续优化。

---

## 四、三模块协同全景

```mermaid
flowchart TD
    A[ClusterPlacer 初始解] --> B[QP 线长优化]
    C[TimingOptimizer STA] -->|slack/权重| B
    B --> D[Spreader 扩散]
    D --> E[Legalization 合法化]
    E --> C
```

1. ClusterPlacer 提供**连通性合理的初始坐标**
2. QP + Spreader 进行**线长-密度混合优化**
3. TimingOptimizer 提供**时序反馈**：修改权重 + 直接干预关键路径位置
4. 每轮迭代逐步收紧：effectFactor 递增，pseudo net 权重递增

---

## 五、要点总结

1. **ClusterPlacer 用多级聚类 + SA** 提供初始解，避免冷启动
2. 聚类策略**分层递进**：时钟域 → 关键路径 → 独立单元 → 超图划分
3. **TimingOptimizer 的 STA 是保守估计**，使用分段多项式距离模型
4. **Effect Factor 渐进增长**是核心设计：早期线长为主，后期时序加权
5. **关键路径直接干预**（移动 + 列拉伸）超越了纯权重调节，是强力时序优化手段
6. 三个模块形成**闭环迭代**：QP ↔ Spreader ↔ Legalization ↔ STA

> 上一篇: [[GeneralSpreader-扩散算法]] | 返回总览: [[Packing与DetailPlace-学习笔记]]
