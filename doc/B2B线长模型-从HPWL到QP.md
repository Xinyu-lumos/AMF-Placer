# AMF-Placer 学习笔记：B2B 线长模型——从 HPWL 到二次规划

> **日期**: 2026-06-21
> **关联笔记**: [[WirelengthOptimizer-线长优化]] | [[PlacementInfo-核心数据模型]] | [[求解器与算法骨架]]
> **源代码**: `PlacementInfo.h:2184-2402` (updateBound2BNetWeight / addB2BNet)

---

## 一、问题形式化：HPWL 的非光滑困境

**原始 HPWL 最小化问题**：

$$\min_{\mathbf{x},\mathbf{y}} \sum_{e \in E} w_e \cdot \Big[(\max_i x_i - \min_i x_i) + \alpha \cdot (\max_i y_i - \min_i y_i)\Big]$$

其中 $x_i = x_{u_i} + \delta_{x,i}$（PU 位置 + pin 偏移）。

❌ **问题**：max/min 函数产生**不可导点**，各 net 的 pin 互相耦合，无法用高效的 QP 求解器直接求解。

---

## 二、B2B 的核心洞察：用边界锚点分解超边

```mermaid
flowchart TD
    A[N-pin 超边] --> B[找 X 边界: 最左/最右 pin]
    A --> C[找 Y 边界: 最下/最上 pin]
    B --> D[边界对: left↔right = 1条弹簧]
    B --> E[星型: 每个内部 pin ↔ left + right]
    C --> F[星型: 每个内部 pin ↔ bottom + top]
```

### 分解结果

- 对 X 维度：$1 + 2(N-2) = 2N-3$ 条 2-pin 弹簧
- 对 Y 维度：$2N-3$ 条（对称）
- **总复杂度 O(N)**，而非 clique 模型的 O(N²)

---

## 三、数学推导：从 B2B 线网到 QP 矩阵

### 3.1 单条 2-pin 弹簧的 QP 展开

对于连接单元 $u$（位置 $x_u$，偏移 $\delta_u$）和单元 $v$（位置 $x_v$，偏移 $\delta_v$）的弹簧：

$$E_{uv} = w_{uv} \cdot \big((x_u + \delta_u) - (x_v + \delta_v)\big)^2$$

展开（丢弃常量）：

$$E_{uv} = \underbrace{w_{uv}(x_u^2 + x_v^2 - 2x_ux_v)}_{\text{二次项 } \rightarrow \mathbf{P}} + \underbrace{2w_{uv}(\delta_u - \delta_v)x_u + 2w_{uv}(\delta_v - \delta_u)x_v}_{\text{线性项 } \rightarrow \mathbf{q}}$$

### 3.2 三类场景

| 场景 | P 对角 | P 非对角 | q 向量 |
|------|--------|---------|--------|
| **两者可移动** | `P_uu += w, P_vv += w` | `P_uv += -w` | `q_u += w(δ_u-δ_v)` |
| **u 可移动, v 固定** | `P_uu += w` | 无 | `q_u += -w·pos_fixed + w(δ_u-δ_v)` |
| **两者固定** | 无贡献 | 无贡献 | 无贡献 |

**关键细节**：Pin偏移进入 $\mathbf{q}$（线性项），不进入 $\mathbf{P}$（二次项），保证宏内偏移不产生虚假的二次耦合。

---

## 四、B2B 权重公式——逼近线性 HPWL 的关键

$$\boxed{w_{uv} = \frac{2.0 \cdot w_{\text{general}} \cdot f_{\text{fanout}}(N) \cdot r_{\text{overall}} \cdot r_{\text{pinPair}}}{(N-1) \cdot \max(1, \text{span}_{uv})}}$$

### 4.1 各项含义

| 因子 | 含义 |
|------|------|
| $2.0 / (N-1)$ | 归一化：避免高扇出 net 主导目标函数 |
| $f_{\text{fanout}}(N)$ | 扇出因子（见下表），**部分补偿**归一化 |
| $r_{\text{overall}}$ | per-net 时序增强比 |
| $r_{\text{pinPair}}$ | per-pin-pair 时序增强 |
| $1/\max(1, \text{span})$ | **跨度除法**——使二次弹簧≈线性力 |

### 4.2 扇出因子表（RippleFPGA 经验）

| Pin 数 N | $f_{\text{fanout}}$ |
|----------|---------------------|
| <10 | 1.0 |
| 10-19 | 1.2 |
| 20-49 | 1.6 |
| 50-99 | 1.8 |
| 100-199 | 2.1 |
| ≥200 | 2.5 |

**设计逻辑**：高扇出 net 的归一化惩罚 $1/(N-1)$ 过重，扇出因子**部分补偿**——net 越大权重越低但不会低到被忽略。

### 4.3 跨度除法：二次→线性

对于跨度除法：当 `span ≈ |x_u - x_v|` 时，

$$\frac{\partial}{\partial x_u}\Big(\frac{w_0}{\text{span}}(x_u-x_v)^2\Big) \approx 2w_0 \cdot \text{sign}(x_u-x_v)$$

梯度变为**常数**——这正是线性 HPWL 模型的性质！

---

## 五、并行矩阵组装

```mermaid
flowchart TD
    subgraph X-Thread
        X1[clear tripletList_X] --> X2[diag_X = zeros]
        X2 --> X3[for each net: addB2BNet × 2N-3次]
    end
    subgraph Y-Thread
        Y1[clear tripletList_Y] --> Y2[diag_Y = zeros]
        Y2 --> Y3[for each net: addB2BNet × 2N-3次]
    end
    X3 --> S[xSolver.QPSolve CG]
    Y3 --> T[ySolver.QPSolve CG]
```

**分离存储格式**：对角线 → 稠密向量；非对角线 → Eigen Triplet 列表；线性项 → 稠密向量。X/Y 双线程并行构建，无数据竞争。

---

## 六、公式总结

$$\begin{aligned}
\text{HPWL}(e) &= (\max_i x_i - \min_i x_i) + \alpha (\max_i y_i - \min_i y_i) \\
&\Downarrow \text{B2B} \\
E_{\text{B2B}}(e,X) &= w_{LR}\|x_L - x_R\|^2_{\text{offset}} + \sum_{i \notin \{L,R\}} \big(w_{iL}\|x_i - x_L\|^2_{\text{offset}} + w_{iR}\|x_i - x_R\|^2_{\text{offset}}\big)
\end{aligned}$$

**B2B 模型的三重目标**：
1. O(N) 复杂度（非 clique 的 O(N²)）
2. 跨度除法 → 近似线性 HPWL
3. 统一处理固定 pin、宏偏移、时序增强

> 下一篇: [[ParallelCLBPacker-并行打包算法]] — 分布式竞标系统
