# AMF-Placer 拥塞处理完整方案

> 本文档从**方案设计**的角度，系统阐述 AMF-Placer 如何处理布线拥塞。
> 重点回答：问题是什么 → 为什么这样设计 → 方案怎么做 → 每步怎么执行 → 如何保证收敛

---

## 1. 问题定义

### 1.1 核心矛盾

FPGA 全局布局的目标是**最小化线长（HPWL）**，但单纯优化线长会导致单元高度聚集——线长最优的解往往把相关单元堆在一起，造成局部布线资源不足（拥塞），最终无法成功布线。

```
线长最优 → 单元聚集 → 局部布线需求超限 → 布线失败
                                    ↑
                               这就是拥塞
```

### 1.2 拥塞的两个维度

| 维度 | 特征 | 典型场景 |
|------|------|---------|
| **局部拥塞** | 少数 bin 的布线需求远超周围，但芯片整体不拥挤 | 某个模块内部连线极密，周围有空闲资源 |
| **全局拥塞** | 大面积区域的布线需求都偏高，整体资源紧张 | 大规模设计接近 FPGA 容量上限 |

两种拥塞需要不同力度的干预，否则要么解决不充分，要么过度干预导致线长退化。

### 1.3 设计目标

1. **可布线性**：降低拥塞区域密度，使详细布线阶段能够成功
2. **线长保持**：拥塞调整不应过度破坏已有线长优化结果
3. **收敛稳定**：调整不应引起 HPWL 震荡或发散
4. **运行效率**：拥塞估算是预测性的，不需要实际布线

---

## 2. 方案总体架构

### 2.1 顶层流程

```mermaid
flowchart TD
    A[全局布局迭代] --> B[QP线长优化 下界]
    B --> C[单元散布 上界]
    C --> D["拥塞调整 progress>0.4"]
    D --> E[宏单元合法化]
    E --> F{收敛?}
    F -->|否| A
    F -->|是| G[结束]
```

### 2.2 核心思路：供需调控

AMF-Placer 不采用传统的"目标函数加惩罚项"方式，而是通过**调控供需关系**间接驱动单元散开：

```mermaid
flowchart TD
    A[拥塞估算] --> B["缩减供给<br/>binShrinkRatio"]
    A --> C["膨胀需求<br/>cellId2InfationRatio"]
    B --> D["bin容量变小<br/>局部推力：赶人出门"]
    C --> E["单元面积变大<br/>全局分散力：让人变胖"]
    D --> F[散布算法消费供需信息]
    E --> F
    F --> G[单元远离拥塞区]
```

**为什么需要两种机制？**

- 缩减供给只影响指定的 bin（"定点打击"），适合局部拥塞
- 膨胀需求跟随 cell 移动（"到处生效"），适合全局拥塞
- 两者配合形成"双向挤压"：拥塞 bin 的容量更低 + 里面单元的面积更大 → 溢出信号更强 → 散布更彻底

### 2.3 方案阶段划分

```mermaid
flowchart LR
    A["阶段A<br/>拥塞估算<br/>预测"] --> B["阶段B<br/>供需调整<br/>决策"]
    B --> C["阶段C<br/>单元散布<br/>执行"]
    C --> D["阶段D<br/>收敛控制<br/>反馈"]
```

---

## 3. 阶段 A：拥塞估算

### 3.1 目标

在不进行实际布线的前提下，快速预测每个 bin 的布线压力。

### 3.2 方案

对每条网，估算其布线需求并均匀分配到它覆盖的所有 bin：

```
                    ┌─────────────────────────────────┐
                    │  对每条网 net_i:                  │
                    │                                   │
                    │  1. 计算 bounding box              │
                    │     映射到 bin 坐标                 │
                    │                                   │
                    │  2. 计算总布线需求                  │
                    │     totW = (HPWL + 0.5) × pinW    │
                    │                                   │
                    │  3. 均匀分摊到覆盖的 bin            │
                    │     indW = totW / numGCell         │
                    │     每个bin累加 indW               │
                    └─────────────────────────────────┘
```

### 3.3 公式推导

**Step 1：HPWL 计算**

$$\text{HPWL}_i = (x_{\max}^i - x_{\min}^i) \times r_{y2x} + (y_{\max}^i - y_{\min}^i)$$

其中 $r_{y2x}$ 是 Y/X 方向的缩放系数，归一化行列间距差异。

**Step 2：总布线需求**

$$\text{totW}_i = (\text{HPWL}_i + 0.5) \times w_{\text{pin}}(n_i)$$

- `+0.5`：避免零值 + 补偿 HPWL 对实际线长的低估
- $w_{\text{pin}}(n)$：引脚数权重，多引脚网的 Steiner 树更复杂

| 引脚数 $n$ | $w_{\text{pin}}$ | 物理含义 |
|-----------|-----------------|---------|
| < 10 | 1.06 | 2-pin 网为主，接近直线 |
| 10–19 | 1.20 | 小规模扇出 |
| 20–29 | 1.40 | 中等扇出，分支开始竞争轨道 |
| 30–49 | 1.60 | 较大扇出 |
| 50–99 | 1.80 | 大扇出，轨道竞争显著 |
| 100–199 | 2.10 | 超大扇出 |
| ≥ 200 | 3.00 | 极端扇出，如时钟树 |

**Step 3：需求分摊**

$$\text{indW}_i = \frac{\text{totW}_i}{(x_R - x_L + 1)(y_T - y_B + 1) \times h_{\text{bin}} \times w_{\text{bin}}}$$

$$\text{switchDemand}[y][x] \mathrel{+}= \text{indW}_i \quad \forall (x,y) \in \text{net}_i\text{'s bbox}$$

**设计理由**：
- 短网 → bbox 小 → 需求集中在少数 bin → switchDemand 高 → 标记为拥塞 ✅
- 长网 → bbox 大 → 需求稀释 → 单个 bin 贡献小 ✅
- 这符合实际：**局部密集的短网比分散的长网更容易造成拥塞**

### 3.4 局限性与取舍

| 简化 | 原因 | 影响 |
|------|------|------|
| 假设均匀分布 | 快速计算 | 实际布线可能集中在 bbox 边缘 |
| 不考虑实际通道容量 | 通道信息在详细布线阶段才有 | 忽略了 FPGA 通道的非均匀性 |
| 简化为 2D | 全局布局阶段追求速度 | 不考虑跨层布线的可能性 |

这些简化在全局布局阶段是合理的——追求方向正确性而非精确性。

---

## 4. 阶段 B：供需调整

### 4.1 总览

供需调整分为三个子阶段，按顺序执行：

```mermaid
flowchart TD
    A["adjustLUTFFUtilization()"] --> B["① adjustPackability()<br/>修改 cellId2Occupation<br/>根据邻居可打包性调整基础面积"]
    A --> C["② adjustRoutability()<br/>修改 cellId2InfationRatio<br/>+ requiredBinShrinkRatio<br/>根据 switchDemand 调整膨胀比和缩减比"]
    A --> D["③ adjustClocking()<br/>progress > 0.8<br/>根据时钟域拥塞调整"]
```

最终效果：**实际占用 = cellId2Occupation × cellId2InfationRatio**

### 4.2 子阶段①：打包性调整

#### 目标

LUT 和 FF 在 FPGA 的 SLICE 中可以共享资源。如果邻居中有很多可打包的 LUT/FF 对，实际面积需求更小；反之更大。

#### LUT 打包性方案

```
输入: 当前 LUT 单元 curLUT
输出: curLUT 的面积需求 cellId2Occupation[curLUT]

1. 在 LUTFFBinGrid 中查找 curLUT 周围的邻居
2. 统计:
   - totalNumNeighborCells: 邻居总数（排除已确定配对的）
   - pairableCnt: 可配对邻居数（输入 ≤ 5pin 且共享引脚 ≤ 5 的 LUT）
3. 计算:
   tmpRatio = (pairableCnt / (totalNumNeighborCells - 1))^0.3
4. 面积需求:
   areaDemand = 1 × tmpRatio + 2 × (1 - tmpRatio)
   occupation = areaDemand × 1.15
```

**公式解读**：

- `tmpRatio` 高 → 可配对邻居多 → areaDemand 偏向 1（占 1 个槽位）
- `tmpRatio` 低 → 可配对邻居少 → areaDemand 偏向 2（占 2 个槽位）
- ×1.15：安全余量（打包不一定会成功）
- LUT6（6 输入）固定 occupation = 2.2（独占半个 SLICE）

#### FF 打包性方案

```
输入: 当前 FF 单元 curFF
输出: curFF 的面积需求 cellId2Occupation[curFF]

1. 在 LUTFFBinGrid 中查找邻居 FF
2. 按 Control Set（CLK + SR 组合）分组统计各控制集的 FF 数量
3. 计算:
   targetDemand = ⌈n_target / 4⌉    (目标控制集的 SLICE 需求)
   totalDemand  = Σ⌈n_i / 4⌉         (所有控制集的 SLICE 需求)
   factor       = ⌈totalDemand / 2⌉   (控制集多样性惩罚)
4. 面积需求:
   occupation = α × 8 × (targetDemand / totalDemand) × (factor / n_target)
   其中 α = 1.3
```

**设计理由**：
- FPGA 每个 SLICE 最多支持 2 个不同的控制集
- 每个 SLICE 有 8 个 FF 槽位，每个控制集占用 ⌈n/4⌉ 个 SLICE
- 控制集越多（factor 越大），需要的 SLICE 越多，面积需求越高

### 4.3 子阶段②：布线拥塞调整（核心）

#### 整体流程

```mermaid
flowchart TD
    A[遍历网 估算HPWLx引脚权重] --> B[分摊到bin 累加switchDemand]
    B --> C[平方根松弛旧膨胀比]
    C --> D[按switchDemand降序排序bin]
    D --> E{分级决策}
    E -->|"D>80 前30%"| F["等级1<br/>缩供给 ×0.9<br/>胀需求 2·D/80"]
    E -->|"D<50 后50%"| G["等级2<br/>恢复供给至1.0"]
    E -->|"50-55"| H["等级3<br/>×1.05 快速恢复"]
    E -->|"55-70"| I["等级4<br/>×1.025 慢速恢复"]
```

#### 阶段2：松弛旧膨胀比的公式推导

$$r_i^{(t+1)} = \sqrt{r_i^{(t)}}$$

这个操作在每次调用开始时执行。**为什么用平方根？**

| 调用次数 | 初始 2.0 的演化 |
|---------|---------------|
| 第 1 次 | 设为 2.0 |
| 第 2 次调用前 | √2.0 = 1.414 → 可能重新设为新的值 |
| 第 3 次调用前 | √1.414 = 1.189 → 继续衰减 |
| 第 4 次调用前 | √1.189 = 1.091 → 接近 1.0 |
| 第 5 次调用前 | √1.091 = 1.044 → 几乎恢复 |

如果某个单元不再处于拥塞区，其膨胀比在 4-5 次调用后自然回归到 ≈1.0。**不需要显式重置**，实现了"自动过期"。

#### 阶段4：分级处理决策树

```mermaid
flowchart TD
    A{"switchDemand?"} -->|"D>80 且前30%"| B["等级1: 严重拥塞<br/>供给 ×0.9 (≥0.7)<br/>需求 2·D/80 (≤4.0)"]
    A -->|"D<50 或后50%"| C["等级2: 低拥塞<br/>恢复至1.0"]
    A -->|"50≤D<55"| D["等级3: 轻度拥塞<br/>×1.05 快速恢复"]
    A -->|"55≤D<70"| E["等级4: 中度拥塞<br/>×1.025 慢速恢复"]
    A -->|"70≤D≤80"| F["缓冲带<br/>不处理"]
```

#### 等级1的详细方案

**需求膨胀**：

$$\text{inflationRatio}_c = \min\left(2 \times \frac{\text{switchDemand}_b}{80},\ 4.0\right) \quad \forall c \in \text{bin } b$$

| switchDemand | inflationRatio | 效果 |
|-------------|----------------|------|
| 80 | 2.0 | 单元面积翻倍 |
| 120 | 3.0 | 单元面积 3 倍 |
| 160+ | 4.0 | 单元面积 4 倍（上限） |

**供给缩减**：

$$\text{requiredShrinkRatio}_b^{(t+1)} = \max\left(\text{requiredShrinkRatio}_b^{(t)} \times 0.9,\ 0.7\right)$$

| 调用次数 | shrinkRatio 演化 |
|---------|-----------------|
| 初始 | 1.0 |
| 第 1 次 | 0.9 |
| 第 2 次 | 0.81 |
| 第 3 次 | 0.729 |
| 第 4 次 | 0.7（下限） |

**双重挤压效果**：

$$\text{有效利用率} = \frac{\text{utilization} \times \text{inflationRatio}}{\text{capacity} \times \text{shrinkRatio}}$$

例如：inflationRatio = 3.0, shrinkRatio = 0.81：

$$\text{有效利用率} = \frac{1.0 \times 3.0}{1.0 \times 0.81} = 3.7 \rightarrow \text{严重溢出}$$

对比只用一种机制：
- 只缩供给（0.81x）：利用率 = 1/0.81 = 1.23 → 轻微溢出
- 只胀需求（3.0x）：利用率 = 3.0/1.0 = 3.0 → 溢出
- **两者同时**：3.0/0.81 = 3.7 → **强烈溢出信号**

#### 等级2/3/4的恢复方案

| 等级 | switchDemand 范围 | 操作 | 从 0.7 恢复到 1.0 所需调用次数 |
|------|------------------|------|------------------------------|
| 2 | < 50 或排名 > 50% | 直接设为 1.0 | 1 次 |
| 3 | [50, 55) | ×1.05（每步恢复 5%） | ~7 次 |
| 4 | [55, 70) | ×1.025（每步恢复 2.5%） | ~14 次 |
| 缓冲带 | [70, 80) | 不变 | 保持当前值 |

**为什么 70-80 之间不处理？**

这是缓冲带。如果 switchDemand 在阈值附近震荡（比如 78→82→79→81），不带缓冲带会导致缩减/恢复来回切换，引起布局不稳定。

### 4.4 子阶段③：时钟拥塞调整

#### 触发条件

```
progressRatio > 0.8
  AND clockRegionUtilization[i][j] > 12    (时钟区域时钟数 > 12)
  AND clockColumn->getClockNum() > 10      (时钟列中时钟网数 > 10)
```

#### 方案

```mermaid
flowchart LR
    A["拥塞时钟区域"] --> B["需求侧: FF inflationRatio ×1.5<br/>不超过 4.0"]
    A --> C["供给侧: FF bin shrinkRatio ×0.75<br/>LUT bin shrinkRatio ×0.85"]
```

**为什么 FF 缩减更激进（0.75 vs 0.85）？**

时钟拥塞主要影响 FF（每个时钟域的 FF 必须分配到对应时钟列），LUT 没有时钟约束，所以 LUT 的缩减只是附带效果，不需要太激进。

**为什么 progress > 0.8 才启用？**

- 前期布局位置变化大，时钟列的分配还不稳定
- 后期位置相对固定，时钟拥塞才能准确评估
- 过早调整可能误伤，且影响布局收敛速度

---

## 5. 阶段 C：单元散布

### 5.1 目标

消费阶段 B 产生的供需信息，将溢出 bin 中的单元重新分配到合法位置。

### 5.2 散布的执行顺序

```mermaid
flowchart TD
    A["spreading()"] --> B["GeneralSpreader CARRY8<br/>supplyRatio"]
    A --> C["GeneralSpreader MUXF8<br/>0.75"]
    A --> D["GeneralSpreader MUXF7<br/>0.75"]
    A --> E["GeneralSpreader LUT<br/>supplyRatio"]
    A --> F["GeneralSpreader FF<br/>supplyRatio"]
    F --> G["adjustLUTFFUtilization()<br/>progress > 0.4"]
```

其中 `supplyRatio = (binGridW < 2.5) ? 0.95 : (0.80 + 0.1 × progressRatio)`

- LUT/FF/CARRY8：随进度渐增（0.80→0.90），后期给更少余量
- MUXF8/MUXF7：固定 0.75，因为更稀缺需要更严格控制

**按类型依次散布的原因**：不同类型的资源（LUT/FF/CARRY8/MUXF8/MUXF7）共享 SLICE 空间，但各自有独立的 bin 网格。先散布稀缺资源（CARRY8），再散布充裕资源（LUT/FF），确保稀缺资源优先获得好位置。

### 5.3 GeneralSpreader 内层循环

```mermaid
flowchart TD
    A[更新bin网格 每5轮重置] --> B[遍历bin检查溢出]
    B --> C{溢出?}
    C -->|是| D["标记溢出 overflowCnt++<br/>连续>5次 shrinkBin 1.5%"]
    C -->|否| E["noOverflowCnt++<br/>连续>5次 恢复shrinkRatio"]
    D --> F[溢出bin按利用率排序]
    E --> F
    F --> G[智能区域扩展 expandFromABin]
    G --> H[递归二分 spreadAndPartition]
    H --> I[遗忘因子插值更新位置]
```

### 5.4 findOverflowBins 决策树

```mermaid
flowchart TD
    A["遍历每个 bin"] --> B{"isOverflow?"}
    B -->|"是 utilization/capacity > threshold"| C["overflowCnt++"]
    B -->|"否"| D["noOverflowCnt++"]
    C --> E{"overflowCnt > 5?"}
    E -->|"是"| F{"binShrinkRatio > 0.8?"}
    F -->|"是"| G["shrinkBin 1.5%"]
    F -->|"否"| H["resetBinShrinkRatio"]
    E -->|"否"| I["继续计数"]
    D --> J{"noOverflowCnt > 5?"}
    J -->|"是"| K["resetBinShrinkRatio 恢复"]
    J -->|"否"| I
```

**注意**：这里的 `binShrinkRatio` 调整是在拥塞估算设置的 `requiredBinShrinkRatio` 基础上的**二次微调**。`resetBinShrinkRatio()` 会恢复到 `requiredBinShrinkRatio`，而不是 1.0。

### 5.5 expandFromABin：区域扩展

```mermaid
flowchart TD
    A["初始: Region = 溢出bin"] --> B["计算 overflowRatio"]
    B --> C{"overflowRatio > threshold?"}
    C -->|"是"| D["计算四方向平均利用率<br/>选最低方向扩展<br/>加入新bin，更新统计"]
    D --> B
    C -->|"否 或 Region过大"| E[停止扩展]
```

**智能扩展的意义**：向低密度方向扩展可以更快地"吸收"溢出，减少不必要的区域膨胀。

### 5.6 spreadAndPartition：递归二分分割

这是散布的核心算法，参考 POLAR 和 RippleFPGA 论文。

```
SubBox::spreadAndPartition():
  │
  level == 0 或尺寸太小? → return
  │
  交替方向 (dirIsH 交替):
  │
  ├── 优先水平切分 (spreadCellsH):
  │   1. 按X坐标排序所有单元
  │   2. 计算每列的有效容量 (capacity × capacityShrinkRatio × binShrinkRatio)
  │   3. 从两端向中间推进，找到使左右容量相等的分割线
  │   4. 按 getActualOccupationByCellId() 累积分割单元:
  │      leftUtil = totalUtil × (leftCapacity / totalCapacity)
  │      逐个减去单元面积直到 leftUtil ≤ 0
  │   5. 在子box内按比例分配单元位置:
  │      newLoc = newLo + (oldLoc - oldLo) × (newRange / oldRange)
  │
  └── 备选垂直切分 (spreadCellsV):
      类似，但按Y坐标排序和行容量分割
  │
  对 boxA, boxB 递归调用 spreadAndPartition()
```

**关键设计**：

1. **分割线由容量决定，而非单元数**：确保每个子区域的容量与单元的虚拟面积需求成比例
2. **使用 getActualOccupationByCellId()**：包含 inflationRatio 的影响，膨胀单元被分配到更大空间
3. **位置映射是线性缩放**：保持单元的相对顺序，只是拉伸/压缩到新范围

#### 位置映射公式

```
对于分配到 bin[binX] 的 cell 集合:

bin 的新范围: [newLoX, newHiX]
cell 的旧范围: [oldLoX, oldHiX]

if 旧范围 ≈ 0:
    所有 cell 放在 bin 中心: newLoc = (newLoX + newHiX) / 2
else:
    线性缩放: newLoc = newLoX + (oldLoc - oldLoX) × (newHiX - newLoX) / (oldHiX - oldLoX)
```

### 5.7 遗忘因子机制

散布后的位置不直接采纳，通过遗忘因子插值：

$$\text{new\_pos} = \text{spread\_pos} \times \text{forgetRatio} + \text{old\_pos} \times (1 - \text{forgetRatio})$$

| progressRatio | forgetRatio | 含义 |
|--------------|-------------|------|
| < 0.4 | 0.2 | 保守：每步只移动 20%，防止大幅跳动 |
| ≥ 0.4 | 0.5 | 加速：每步移动 50%，加快收敛 |
| 禁用 | 1.0 | 完全采纳散布位置 |

**为什么需要遗忘因子？**

散布算法只考虑密度约束，不考虑线长。如果完全采纳散布位置，线长会急剧恶化。遗忘因子让单元"慢慢"移向合法位置，在密度和线长之间取平衡。

**宏单元的处理**：

宏单元（DSP/BRAM）内的多个虚拟 cell 散布后位置可能不一致，取平均值作为宏的参考位置：

```
tmpTotalX = avg(cellLoc[vId].X - offsetX_InMacro)
tmpTotalY = avg(cellLoc[vId].Y - offsetY_InMacro)
newMacroPos = interpolated(tmpTotalX, tmpTotalY)
```

---

## 6. 阶段 D：收敛控制

### 6.1 目标

监控拥塞调整的效果，防止过度调整导致 HPWL 发散，在必要时重置。

### 6.2 收敛指标

```cpp
progressRatio = pow(lowerBoundHPWL / upperBoundHPWL, 0.6);
```

- `lowerBoundHPWL`：QP 优化后的 HPWL（理论下界）
- `upperBoundHPWL`：散布+合法化后的 HPWL（实际上界）
- 比值越接近 1.0 → 上下界越接近 → 越收敛
- `pow(x, 0.6)` 放大差异，使进度指示更敏感

### 6.3 发散检测与处理

```mermaid
flowchart TD
    A["updatePseudoNetWeight"] --> B{"HPWL连续3次上升?"}
    B -->|"是"| C["pseudoNetWeight ×0.75"]
    B -->|"否"| D{"HPWL/minHPWL > 1.333<br/>且 progress > 0.8?"}
    D -->|"是"| E["Routability_Reset<br/>pseudoNetWeight ×0.5<br/>historyHPWLs.clear"]
    D -->|"否"| F{"HPWL方差/minHPWL < 1%<br/>且 progress > 0.85?"}
    F -->|"是"| G["HPWLChangeLittle = true<br/>pseudoNetWeight ×2"]
    F -->|"否"| H[继续]
```

### 6.4 完全重置方案

`adjustLUTFFUtilization_Routability_Reset()` 的操作：

```
1. 所有 cell 的 inflationRatio → 1.0
2. 所有 LUT bin 的 requiredBinShrinkRatio → 1.0
3. 所有 FF bin 的 requiredBinShrinkRatio → 1.0
```

**触发条件**：

| 条件 | 含义 |
|------|------|
| 宏合法化后 HPWL 剧增 | 宏的位置固定导致 CLB 需要大幅调整，旧拥塞信息已失效 |
| upperBoundHPWL > minHPWL × 1.333 | 拥塞调整过度，HPWL 发散超过 33% |

**设计理由**：拥塞调整本质上是在线长和密度之间做权衡。如果线长恶化太多（>33%），说明权衡失衡，需要回到无拥塞调整的"干净"状态重新开始。

---

## 7. 恢复机制全景

### 7.1 四层恢复体系

```mermaid
flowchart TD
    subgraph L1["第1层: 散布内自适应 (findOverflowBins)"]
        A["连续非溢出>5次<br/>→ 恢复为 requiredRatio"]
        B["连续溢出>5次<br/>→ 额外缩减 1.5%"]
    end
    subgraph L2["第2层: 散布内周期重置 (spreadPlacementUnits)"]
        C["每5轮<br/>→ 所有bin重置 ratio和计数器"]
    end
    subgraph L3["第3层: 分级恢复 (adjustLUTFFUtilization)"]
        D["低拥塞 → 恢复1.0<br/>轻度 → ×1.05<br/>中度 → ×1.025<br/>膨胀比 → √松弛"]
    end
    subgraph L4["第4层: 紧急重置 (Routability_Reset)"]
        E["HPWL发散>33%<br/>→ 全部恢复为1.0"]
    end
    L1 --> L2 --> L3 --> L4
```

### 7.2 各层的关系

| 层级 | 触发频率 | 影响范围 | 作用 |
|------|---------|---------|------|
| 第1层 | 每轮散布 | 单个 bin | 微调：解决持续的局部溢出 |
| 第2层 | 每5轮散布 | 所有 bin | 周期性清理，防止累积偏差 |
| 第3层 | 每次全局迭代 | 区域级 | 根据最新拥塞估算调整策略 |
| 第4层 | 紧急情况 | 全局 | 应对 HPWL 发散的"安全阀" |

---

## 8. 关键参数与设计决策

### 8.1 参数汇总

| 参数 | 值 | 设计理由 |
|------|---|---------|
| 拥塞阈值 | switchDemand > 80 | 经验值，80 以上的 bin 布线压力显著 |
| 排名阈值 | 前 30% | 防止在全局拥挤时对所有 bin 过度调整 |
| 膨胀比上限 | 4.0 | 防止单元"虚拟面积"过大导致散布不稳定 |
| 供给缩减下限 | 0.7 | 防止 bin 容量过低导致完全无法放置 |
| 散布中缩减步长 | 1.5% | 小步长避免过冲 |
| 散布中缩减下限 | 0.8 | 比 requiredBinShrinkRatio 的下限(0.7)更保守 |
| 溢出/非溢出计数阈值 | 5 | 平衡响应速度和稳定性 |
| 散布内层循环上限 | 10 | 防止死循环 |
| 散布外层重置周期 | 5 | 定期清理动态调整的累积效应 |
| 拥塞调整启用进度 | 0.4 | 前期位置不稳定，调整无意义 |
| 时钟拥塞启用进度 | 0.8 | 后期时钟分配才稳定 |
| HPWL 发散阈值 | 1.333 | 线长恶化超过 33% 视为发散 |
| 遗忘因子 | 0.2→0.5 | 前期保守后期加速 |
| 平方根松弛 | √r | 4-5 次调用自然过期 |

### 8.2 关键设计决策

**Q1: 为什么不在目标函数中加拥塞惩罚项？**

A: 传统的拥塞惩罚项方法需要在每次 QP 求解时计算拥塞梯度，计算量大。AMF-Placer 的供需调控是"后处理"式的——先做线长优化，再根据拥塞调整供需参数，最后通过散布算法消解。这种解耦设计：
- 不修改 QP 求解过程，保持其稳定性
- 供需调整是离散的分级操作，计算量小
- 散布算法已经成熟（来自 RippleFPGA），可靠性高

**Q2: 为什么拥塞调整不在 progress < 0.4 时启用？**

A: 布局初期单元位置变化剧烈，拥塞估算极不准确。此时调整可能把单元推到错误方向。progress > 0.4 意味着上下界 HPWL 差距在合理范围内，位置相对稳定。

**Q3: 为什么膨胀比用平方根松弛而不是线性衰减？**

A: 平方根松弛的特点是"快衰减、慢收敛"：
- 如果膨胀比是 4.0，一步就降到 2.0（快速降低过度膨胀）
- 如果膨胀比是 1.2，降到 1.095（温和收敛到 1.0）
- 这比线性衰减（如 ×0.9）更灵活——大幅调整快速生效，小幅调整不会过快消失

**Q4: 为什么散布中的 `isOverflow` 用标称容量而非有效容量？**

A: 代码中 `isOverflow()` 判断的是 `utilization / capacity > threshold`，而 `canAddMore()` 用的是 `utilization / (binShrinkRatio × capacity) ≤ 1.0`。这是有意设计：
- `isOverflow`：用标称容量判定溢出，确保即使缩减了容量，也不会遗漏真正需要散布的 bin
- `canAddMore`：用有效容量限制添加，防止单元被添加到已经缩容的 bin

---

## 9. 与时序优化的交互

在全局布局迭代中，时序优化器 `PlacementTimingOptimizer` 也参与拥塞处理：

```mermaid
flowchart TD
    A["时钟列拉伸"] --> B["计算列内元素高度 oriH"]
    B --> C["maybeCongestion = oriH<62.5%deviceH AND 靠近边缘"]
    C --> D{"stretchRatio > 1.0?"}
    D -->|"是"| E{"maybeCongestion?"}
    E -->|"是"| F["stretchRatio ×1.1 多拉伸10%"]
    E -->|"否"| G["stretchRatio ×1.05"]
    D -->|"否"| H{"stretchRatio>0.95<br/>AND maybeCongestion?"}
    H -->|"是"| I["stretchRatio ×1.1"]
```

**设计理由**：如果时钟列的元素被压缩在狭窄的带状区域，布线通道会非常拥挤。多拉伸 10% 可以把元素分散到更大范围，预防性地缓解拥塞。

---

## 10. 方案执行时间线

下面展示从全局布局开始到结束，拥塞处理各组件的启动时机：

```mermaid
gantt
    title 拥塞处理组件执行时间线
    dateFormat X
    axisFormat %s
    section 持续运行
    QP线长优化 : 0, 100
    单元散布   : 0, 100
    section progress>0.4启动
    打包性调整 : 40, 100
    布线拥塞调整 : 40, 100
    section progress>0.8启动
    时钟拥塞调整 : 80, 100
    section 参数
    遗忘因子 0.2 : milestone, 0, 0
    遗忘因子 0.5 : milestone, 40, 0
    supplyRatio 0.80 : milestone, 40, 0
    supplyRatio 0.90 : milestone, 80, 0
```

---

## 11. 算法伪代码

### 11.1 完整的拥塞处理主流程

```
function GlobalPlacement_CLBElements():
    for iteration i = 0, 1, 2, ...:
        // ─── 线长优化 ───
        QPSolve(pseudoNetWeight)

        // ─── 单元散布 + 拥塞调整 ───
        Spreading(i):
            updateElementBinGrid()
            supplyRatio = (binGridW < 2.5) ? 0.95 : 0.80 + 0.1 * progressRatio

            for type in [CARRY8, MUXF8, MUXF7, LUT, FF]:
                GeneralSpreader(type, supplyRatio):
                    for loop = 1 to 10:
                        if loop % 5 == 0:
                            resetAllBinShrinkRatiosAndCounters()

                        overflowBins = findOverflowBins(supplyRatio)
                        if overflowBins.empty(): break

                        for bin in overflowBins:
                            region = expandFromABin(bin, supplyRatio)
                            subBox = new SubBox(region)
                            subBox.spreadAndPartition()

                        updateLocations(forgetRatio)

            if progressRatio > 0.4:
                adjustLUTFFUtilization():
                    adjustPackability()      // 修改 cellId2Occupation
                    adjustRoutability()      // 修改 cellId2InfationRatio + requiredBinShrinkRatio
                    if progressRatio > 0.8:
                        adjustClocking()     // 修改 cellId2InfationRatio + requiredBinShrinkRatio

        // ─── 宏合法化 ───
        macroLegalize()

        // ─── 收敛控制 ───
        progressRatio = pow(lowerBoundHPWL / upperBoundHPWL, 0.6)
        if upperBoundHPWL / minHPWL > 1.333:
            adjustLUTFFUtilization_Routability_Reset()
            pseudoNetWeight *= 0.5
```

### 11.2 布线拥塞调整伪代码

```
function adjustRoutability():
    // 阶段1: 布线需求估算
    for net in placementNets:
        if net.HPWL < eps: continue
        bbox = net.getBoundingBox() → map to bin coordinates [xL,xR] × [yB,yT]
        totW = (net.HPWL + 0.5) × pinWeight(net.numPins)
        numGCell = (xR-xL+1) × (yT-yB+1) × binHeight × binWidth
        indW = totW / numGCell
        for x in [xL, xR], y in [yB, yT]:
            globalBinGrid[y][x].switchDemand += indW

    // 阶段2: 松弛旧膨胀比
    for cell in allCells:
        cell.inflationRatio = sqrt(cell.inflationRatio)

    // 阶段3: 排序
    bins = sort(allBins, by=switchDemand, descending)

    // 阶段4: 分级处理
    for (idx, bin) in enumerate(bins):
        D = bin.switchDemand
        if D > 80 AND idx < bins.size * 0.3:       // 等级1: 严重拥塞
            inflateRatio = min(2 * D / 80, 4.0)
            for cell in bin.cells:
                cell.inflationRatio = inflateRatio
            LUT_bin.requiredShrinkRatio = max(LUT_bin.requiredShrinkRatio * 0.9, 0.7)
            FF_bin.requiredShrinkRatio  = max(FF_bin.requiredShrinkRatio  * 0.9, 0.7)

        elif D < 50 OR idx > bins.size * 0.5:       // 等级2: 低拥塞
            LUT_bin.requiredShrinkRatio = 1.0
            FF_bin.requiredShrinkRatio  = 1.0

        elif D < 55:                                  // 等级3: 轻度
            LUT_bin.requiredShrinkRatio = min(LUT_bin.requiredShrinkRatio * 1.05, 1.0)
            FF_bin.requiredShrinkRatio  = min(FF_bin.requiredShrinkRatio  * 1.05, 1.0)

        elif D < 70:                                  // 等级4: 中度
            LUT_bin.requiredShrinkRatio = min(LUT_bin.requiredShrinkRatio * 1.025, 1.0)
            FF_bin.requiredShrinkRatio  = min(FF_bin.requiredShrinkRatio  * 1.025, 1.0)

        // D in [70, 80): 缓冲带，不处理
```

### 11.3 递归二分散布伪代码

```
function spreadAndPartition(subBox):
    if subBox.level == 0 OR subBox.tooSmall: return

    boxA = boxB = null
    if subBox.dirIsH:
        if subBox.wideEnough:  spreadCellsH(subBox, &boxA, &boxB)
        if !boxA AND subBox.tallEnough: spreadCellsV(subBox, &boxA, &boxB)
    else:
        if subBox.tallEnough:  spreadCellsV(subBox, &boxA, &boxB)
        if !boxA AND subBox.wideEnough:  spreadCellsH(subBox, &boxA, &boxB)

    spreadAndPartition(boxA)
    spreadAndPartition(boxB)

function spreadCellsH(subBox, &boxA, &boxB):
    cells = sort(subBox.cells, by=X)

    // 计算每列有效容量
    for binX in [left, right]:
        for y in [bottom, top]:
            colCapacity[binX] += capacityShrinkRatio × binGrid[y][binX].getCapacity()

    // 找分割线：左右容量相等
    [boxALeft, boxARight, boxBLeft, boxBRight] = findBalancedSplit(colCapacity)

    // 按虚拟面积分割单元
    leftCapacity = sum(colCapacity[boxALeft..boxARight])
    totalCapacity = sum(all colCapacity)
    leftUtilRatio = leftCapacity / totalCapacity

    totalUtilization = sum(cell.actualOccupation for cell in cells)
    leftUtil = totalUtilization × leftUtilRatio

    cutIdx = 0
    for cell in cells:
        leftUtil -= cell.actualOccupation
        cutIdx++
        if leftUtil <= 0: break

    boxA = cells[0..cutIdx],  range [boxALeft, boxARight]
    boxB = cells[cutIdx..end], range [boxBLeft, boxBRight]

    // 在子box内线性映射单元位置
    for subBox in [boxA, boxB]:
        for binX in subBox.binRange:
            cellsInBin = cells allocated to this bin column
            if cellsInBin.size > 0:
                oldRange = [min(cellsInBin.X), max(cellsInBin.X)]
                newRange = [bin.left, bin.right]
                for cell in cellsInBin:
                    cell.newX = newLo + (cell.oldX - oldLo) × (newRange / oldRange)
```

---

## 12. 方案总结

### 12.1 核心创新点

1. **供需双调控**：同时调整 bin 容量（供给）和单元面积（需求），分别应对局部和全局拥塞
2. **分级处理**：根据拥塞程度采取不同力度的干预，避免"一刀切"
3. **渐进式松弛**：平方根松弛 + 分级恢复，保证布局稳定收敛
4. **解耦设计**：拥塞调整独立于 QP 线长优化，不修改求解过程

### 12.2 方案流程一图总览

```mermaid
flowchart TD
    A[全局布局主循环] --> B["QP线长优化<br/>下界"]
    A --> C["单元散布<br/>上界"]
    A --> D[宏合法化]
    C --> E["按类型散布<br/>CARRY8/MUXF8/7/LUT/FF"]
    C --> F["拥塞调整<br/>progress>0.4"]
    C --> G["位置更新<br/>遗忘因子"]
    F --> H["打包性调整<br/>基础面积"]
    F --> I["布线拥塞调整<br/>核心"]
    F --> J["时钟拥塞调整<br/>progress>0.8"]
    I --> K["需求估算<br/>switchDemand"]
    I --> L["分级处理<br/>4等级"]
    I --> M["恢复/重置<br/>4层"]
```
