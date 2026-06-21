# AMF-Placer 学习笔记：GeneralSpreader 扩散算法

> **日期**: 2026-06-21
> **关联笔记**: [[Packing与DetailPlace-学习笔记]] | [[WirelengthOptimizer-线长优化]] | [[ClusterPlacer与TimingOptimizer-初始布局与时序]]
> **源代码**: `src/lib/HiFPlacer/placement/globalPlacement/GeneralSpreader.cc`

---

## 一、为什么要做 Cell Spreading

```mermaid
flowchart TD
    A[QP 优化后密度不均] --> B[局部资源溢出]
    B --> C[Legalization 失败]
    B --> D[布线拥塞]
    B --> E[破坏时序]
```

QP 线长优化只关心连线长度，不关心密度约束。结果就是：高连接度区域细胞过度聚集，超出器件物理资源。

GeneralSpreader 的使命：**在维持线长成果的前提下，将细胞扩散到合法密度范围**。

---

## 二、核心算法流程

```mermaid
flowchart TD
    A[构建 Bin 密度网格] --> B[发现溢出 Bin]
    B --> C[扩展为 SpreadRegion]
    C --> D[SubBox 二分划分扩散]
```

### 2.1 Bin 密度网格

- 芯片被划分为规则 Bin 网格
- **每种资源类型有独立 Bin 网格**（LUT/FF/DSP/BRAM/CARRY 各有自己的网格）
- 每个 Bin 记录 `capacity`（可用 site 数）和 `utilization`（实占面积）
- `overflowRatio = utilization / capacity`，>1.0 即为溢出

### 2.2 溢出 Bin 动态惩罚

持续溢出超过 5 轮的 Bin，容量**每次缩减 1.5%**（下限 0.8）：

```
capacity_new = capacity_old × 0.985
```

**目的**：迫使久居不散的细胞加速离开。

### 2.3 SpreadRegion 扩展

从溢出 Bin 出发，向四个方向扩展邻域，直到区域内总 `overflowRatio` 降到目标阈值以下。

### 2.4 SubBox 二分划分（核心操作）

```mermaid
flowchart TD
    A[SpreadRegion] --> B[按容量比例二分]
    B --> C[SubBox A]
    B --> D[SubBox B]
    C --> E[递归划分直到 minSize]
    D --> E
```

- **水平划分**：按 X 坐标排序细胞，根据左右列容量比例切割
- **垂直划分**：按 Y 坐标排序细胞，根据上下行容量比例切割
- 在每个子区域内：将细胞**按比例缩放/平移**到物理边界内
- 递归深度由 `level` 控制（初始 100），`minExpandSize=2` 停止

这是**直接位置重映射**，而非力导向方法。

---

## 三、不同资源类型的处理

每种资源类型有独立的 Spreader 实例，按**固定顺序**依次处理：

| 处理顺序 | 资源类型 | capacityShrinkRatio |
|----------|---------|---------------------|
| 1 | CARRY8 | 动态 0.80~0.95 |
| 2 | MUXF8/F7 | 固定 0.75（稀缺）|
| 3 | SLICEL_LUT | 动态 0.80~0.95 |
| 4 | SLICEL_FF | 动态 0.80~0.95 |
| 5 | SLICEM_LUT | 动态 |
| 6 | SLICEM_FF | 动态 |
| 7 | DSP | DSP 网格 |
| 8 | BRAM | BRAM 网格 |

**动态 `capacityShrinkRatio`**：`0.80 + 0.1 × progressRatio`

- 早期 0.80：较宽松，给优化留空间
- 后期 0.90+：逐步收紧，逼近物理极限

**顺序的重要性**：稀缺资源（MUX、CARRY）先处理，避免被 LUT/FF 挤占。

---

## 四、遗忘比率（Forget Ratio）

```mermaid
flowchart TD
    A[扩散后新位置] --> C{加权混合}
    B[历史位置] --> C
    C --> D[最终位置 = 新×0.2 + 旧×0.8]
```

```
newPosition = spreadPosition × forgetRatio + lastSpreadPosition × (1 - forgetRatio)
```

- `forgetRatio = 0.2`：每次只接受 20% 的新位置
- **效果**：类似指数移动平均（EMA），防止单次扩散导致剧烈跳变
- 有位移限制时：动态减小 forgetRatio：`forgetRatio /= (dis / limitDisplacement)`

---

## 五、关键参数

| 参数 | 典型值 | 作用 |
|------|--------|------|
| `forgetRatio` | 0.2 | 扩散平滑度，越小越稳定 |
| `capacityShrinkRatio` | 0.75~0.95 | 目标密度上限 |
| `spreadRegionBinSizeLimit` | 1000000 | 单区域 Bin 数上限 |
| `displacementLimit` | <0=禁用 | 单次位移上限 |
| `useSimpleExpland` | false | 扩展策略：Smart vs Simple |
| Bin 收缩率 | 0.015/次 | 持续溢出 Bin 的惩罚力度 |

---

## 六、要点总结

1. Spreading 是 **Upper Bound** 阶段，在 QP 优化后将结果推向可行域
2. **每种资源类型独立扩散**，资源容量各自管理
3. 核心操作是 **SubBox 递归二分划分**——直接位置重映射
4. **Forget Ratio** 是收敛稳定的关键，防止布局震荡
5. **动态容量收缩**在布局后期逐步收紧密度约束，模拟退火式收敛

> 上一篇: [[WirelengthOptimizer-线长优化]] | 下一篇: [[ClusterPlacer与TimingOptimizer-初始布局与时序]]
