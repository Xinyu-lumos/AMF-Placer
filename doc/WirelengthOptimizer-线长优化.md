# AMF-Placer 学习笔记：WirelengthOptimizer 线长优化

> **日期**: 2026-06-21
> **关联笔记**: [[Packing与DetailPlace-学习笔记]] | [[GeneralSpreader-扩散算法]] | [[ClusterPlacer与TimingOptimizer-初始布局与时序]]
> **源代码**: `src/lib/HiFPlacer/placement/globalPlacement/WirelengthOptimizer.cc`

---

## 一、模块定位

WirelengthOptimizer 是全局布局的**核心优化引擎**，在每次迭代的 **Lower Bound** 阶段运行：

```mermaid
flowchart LR
    A[QP 线长优化] --> B[Cell Spreading]
    B --> C[Legalization]
```

---

## 二、优化模型

### 2.1 无约束二次规划 (QP)

```
min  0.5 · xᵀPx + qᵀx
```

- `x`：所有 PlacementUnit 的一维坐标向量
- `P`：稀疏正定矩阵（B2B 网表的弹簧模型）
- `X` 和 `Y` 两个维度**独立求解**，双线程并行

### 2.2 B2B (Bound-to-Bound) 线网模型

核心理念：将 HPWL 近似为**边界 pin 之间的二次弹簧**。

```mermaid
flowchart TD
    A[找到网的最左/最右 pin] --> B[每个 pin 与边界 pin 建弹簧]
    B --> C[权重 = 2/(pins-1) × 网度因子]
    C --> D[除以跨度，近似线性 HPWL]
```

**权重设计**（来自 RippleFPGA 经验）：
- 网度 (pins) < 10: ×1.0，200+: ×2.5
- 除以实际跨度 → 大跨度网权重低，逼近线性 HPWL

---

## 三、代价函数的五项

| 项 | 函数 | 作用 |
|----|------|------|
| **B2B 网线** | `updateB2BNetWeight` | 核心线长目标 |
| **Macro 合法化伪网** | `addPseudoNetForMacros` | 将 Macro 拉向合法位置 |
| **时序 Slack 伪网** | `addPseudoNet_SlackBased` | 收紧负 slack 路径 |
| **位置锚定伪网** | `addPseudoNet2LoctionForAllPUs` | 防止 QP 解偏离太远 |
| **时钟区域伪网** | `updatePseudoNetForClockRegion` | 避免跨时钟域长距离 |

### 3.1 Macro 合法化伪网（与 Packing 交互的关键）

```mermaid
flowchart TD
    A[Legalization 给出合法位置] --> B[addPseudoNetForMacros]
    B --> C[QP 求解将宏拉向目标]
    C --> D[下次 Legalization 反馈新位置]
```

- 伪网权重随 `macroPseudoNetCnt` 递增（cnt/20）
- progress > 0.9 时放大 ×1.05
- 不同资源权重缩放：CLB×⅓, CARRY×⅕, DSP/BRAM×1

### 3.2 时序 Slack 伪网（与 TimingOptimizer 交互）

对负 slack 的 pin-pair 增加额外弹簧拉近：

```
enhanceRatio = (1 - slack/clockPeriod)^slackPowerFactor
```

- 只在 slack 为负、扇出 ∈ [2, highFanoutThr) 的网上生效
- 两步执行：Calculate（预计算 tuple）→ Apply（转化为 QP 矩阵项）

---

## 四、求解流程

```mermaid
flowchart TD
    A[构建 QP 稀疏矩阵 P,q] --> B[CG 求解 X 维]
    A --> C[CG 求解 Y 维]
    B --> D[回写坐标+位移限制]
    C --> D
```

**关键参数**：

| 参数 | 作用 |
|------|------|
| `generalNetWeight` (1.0) | 真实线网全局权重 |
| `pseudoNetWeight` (动态) | 伪网公共权重，随迭代增大 |
| `y2xRatio` | Y 方向补偿系数 |
| `displacementLimit` | 单次位移上限，>0 启用 |
| `macroPseudoNetCnt` | 迭代计数，控制合法化力度 |

**Warm-start**：每轮以当前位置为 CG 初始猜测，加速收敛（~500 迭代，tol=0.001）。

---

## 五、要点总结

1. QP 模型用 **B2B 弹簧** 逼近 HPWL，除跨度使大跨度网接近线性
2. **伪网是 Packing/Legalization 与 QP 之间的桥梁**，实现渐进式合法化
3. 时序增强通过 **Slack-based pin2pin 伪网** 实现，负 slack 越大拉力越强
4. X/Y 独立求解 + 双线程并行，Eigen CG 无约束求解
5. 位移限制机制防止单次 QP 解跳变，保证收敛稳定性

> 下一篇: [[GeneralSpreader-扩散算法]] — Cell Spreading 与密度控制
