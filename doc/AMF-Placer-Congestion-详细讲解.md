# AMF-Placer 拥塞处理机制详解

> 源码路径：`src/lib/HiFPlacer/placement/`
> 参考论文：RippleFPGA (ICCAD 2016)

---

## 目录

1. [总体设计思想](#1-总体设计思想)
2. [核心数据结构](#2-核心数据结构)
3. [布线需求估算——adjustLUTFFUtilization_Routability](#3-布线需求估算)
4. [打包性调整——adjustLUTFFUtilization_Packablity](#4-打包性调整)
5. [时钟拥塞调整——adjustLUTFFUtilization_Clocking](#5-时钟拥塞调整)
6. [主控函数——adjustLUTFFUtilization](#6-主控函数)
7. [单元散布——GeneralSpreader](#7-单元散布generalspreader)
8. [全局布局迭代中的拥塞处理](#8-全局布局迭代中的拥塞处理)
9. [恢复与重置机制](#9-恢复与重置机制)
10. [拥塞信息导出——dumpCongestion](#10-拥塞信息导出)

---

## 1. 总体设计思想

AMF-Placer 处理拥塞的核心策略是 **"供需调控"**，而非在目标函数中添加拥塞惩罚项。具体而言：

- **局部拥塞** → 通过 **缩减供给**（降低拥塞 bin 的有效容量）来解决：让散布算法判定 bin 溢出，把单元推出去
- **全局拥塞** → 通过 **膨胀需求**（增大拥塞区单元的虚拟面积）来解决：让单元在所有地方都占据更多空间，全局稀释密度

```
                          拥塞估算
                             │
                 ┌───────────┴───────────┐
                 │                       │
           缩减供给                  膨胀需求
        (binShrinkRatio)         (cellId2InfationRatio)
                 │                       │
           bin 容量变小               单元面积变大
                 │                       │
           局部推力：                 全局分散力：
           "赶人出门"                "让人变胖"
                 │                       │
                 └───────────┬───────────┘
                             │
                        散布算法
                             │
                     单元远离拥塞区
```

### 为什么需要两种机制？

| 维度 | 缩减供给 | 膨胀需求 |
|------|---------|---------|
| 作用对象 | 某个 bin（空间） | 某个 cell（单元） |
| 生效范围 | 仅影响指定的 bin | 跟随 cell 移动，到哪都生效 |
| 局部拥塞 | ✅ 精准打击那个 bin | ❌ 推出去的"胖"单元容易在新位置堆积 |
| 全局拥塞 | ❌ 总需求不变，怎么缩都不够 | ✅ 每个单元都占更大空间，全局稀释密度 |
| 类比 | 把拥塞房间的门缩窄 | 让每个人变得更胖 |

---

## 2. 核心数据结构

### 2.1 PlacementBinInfo（`PlacementInfo.h:371-851`）

每个 bin 是空间划分的基本单元，包含以下拥塞相关字段：

| 字段 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `capacity` | int | — | bin 的标称资源槽位数（由设备资源决定） |
| `utilization` | int | 0 | 当前占用的资源槽位数 |
| `binShrinkRatio` | float | 1.0 | 当前生效的容量缩减比（散布过程中动态调整） |
| `requiredBinShrinkRatio` | float | 1.0 | 拥塞估算设置的目标缩减比（下次 bin 重置时生效） |
| `switchDemandForNets` | float | 0 | 累积的布线需求（拥塞度量） |
| `overflowCnt` | int | 0 | 连续溢出计数器 |
| `noOverflowCnt` | int | 0 | 连续非溢出计数器 |

关键方法：

```cpp
// 有效利用率 = 占用 / (标称容量 × 缩减比)
float getUtilizationRate() { return utilization / (capacity * binShrinkRatio); }

// 有效容量 = 标称容量 × 缩减比
float getCapacity() { return capacity * binShrinkRatio; }

// 溢出判断：占用/标称容量 > 阈值
// 注意：isOverflow 用的是标称容量而非有效容量
bool isOverflow(float overflowThreshold) { return utilization / capacity > threshold; }

// 能否加入更多：加入后占用 / (缩减比 × 标称容量) ≤ 1.0
bool canAddMore(int BELAmo) { return (utilization + BELAmo) / (binShrinkRatio * capacity) <= 1.0; }
```

**`binShrinkRatio` vs `requiredBinShrinkRatio` 的区别**：

- `requiredBinShrinkRatio`：由拥塞估算函数（`adjustLUTFFUtilization_Routability`）设置，是"目标值"
- `binShrinkRatio`：在散布过程中可以进一步动态调整（`findOverflowBins` 中每次溢出缩减 1.5%）
- 每次 `reset()` 时，`binShrinkRatio` 被重置为 `requiredBinShrinkRatio`

### 2.2 CompatiblePlacementTable（`PlacementInfo.h:93-313`）

管理单元的面积需求，包含以下关键字段：

| 字段 | 说明 |
|------|------|
| `cellId2Occupation` | 单元的基础资源需求（可被打包性调整修改） |
| `cellId2InfationRatio` | 单元的膨胀比（可被布线拥塞/时钟拥塞修改），默认 1.0 |

```cpp
// 单元的实际占用 = 基础需求 × 膨胀比
float getActualOccupation(cellId) { return cellId2Occupation[cellId] * cellId2InfationRatio[cellId]; }
```

### 2.3 Bin 网格体系

AMF-Placer 维护多套 bin 网格，各司其职：

| 网格 | 类型 | 用途 |
|------|------|------|
| `globalBinGrid` | 全局统一网格 | 布线拥塞估算、拥塞信息导出 |
| `SharedBELTypeBinGrid[LUT]` | LUT 类型网格 | LUT 单元散布 |
| `SharedBELTypeBinGrid[FF]` | FF 类型网格 | FF 单元散布 |
| `SharedBELTypeBinGrid[CARRY8]` | CARRY8 类型网格 | CARRY8 单元散布 |
| `SharedBELTypeBinGrid[MUXF8]` | MUXF8 类型网格 | MUXF8 单元散布 |
| `SharedBELTypeBinGrid[MUXF7]` | MUXF7 类型网格 | MUXF7 单元散布 |
| `LUTFFBinGrid` | LUT+FF 联合网格 | 打包性调整（查找邻居） |

---

## 3. 布线需求估算

> 源码：`PlacementInfo.cc:1272-1407`
> 参考：RippleFPGA 的拥塞估算方法

`adjustLUTFFUtilization_Routability()` 是拥塞处理的核心函数，共分为 5 个阶段。

### 3.1 阶段一：估算每条网的布线需求（1277-1317）

对每条布局网，计算其对 bin 网格的布线需求贡献，累加到 `globalBinGrid` 中每个 bin 的 `switchDemandForNets`。

#### Step 1：遍历所有网，跳过无效网

```cpp
for (auto tmpNet : placementNets)
{
    if (tmpNet->getHPWL(y2xRatio) < eps)
        continue;
```

- `HPWL`（Half-Perimeter Wirelength）= 网的 bounding box 半周长，是线长的下界估计
- HPWL ≈ 0 的网（所有引脚在同一位置）不产生有意义的布线需求，直接跳过
- `y2xRatio` 是 Y 方向线长相对 X 方向的缩放系数（FPGA 行/列间距不同），用于归一化

#### Step 2：将网的 bounding box 映射到 bin 坐标

```cpp
int leftBinX, rightBinX, topBinY, bottomBinY;
getGridXY(tmpNet->getLeftPinX(),  tmpNet->getBottomPinY(), leftBinX,  bottomBinY);
getGridXY(tmpNet->getRightPinX(), tmpNet->getTopPinY(),   rightBinX, topBinY);
```

将网的所有引脚的 bounding box（物理坐标）转换为 bin 网格的行列索引，得到网覆盖的 bin 矩形区域：

```
           leftBinX     rightBinX
              ↓            ↓
 topBinY  →   ┌────────────┐
               │  网覆盖    │
               │  的 bin    │
 bottomBinY →  └────────────┘
```

#### Step 3：计算总布线需求权重

```cpp
float totW = tmpNet->getHPWL(y2xRatio) + 0.5;
```

基础值 = HPWL + 0.5：
- HPWL：线越长需要的布线资源越多
- +0.5：避免零值 + 补偿模型误差（HPWL 只估计 Manhattan 距离下界，实际布线往往更长）

```cpp
unsigned int nPins = tmpNet->getPinOffsetsInUnit().size();
if (nPins < 10)       totW *= 1.06;
else if (nPins < 20)  totW *= 1.2;
else if (nPins < 30)  totW *= 1.4;
else if (nPins < 50)  totW *= 1.6;
else if (nPins < 100) totW *= 1.8;
else if (nPins < 200) totW *= 2.1;
else                  totW *= 3.0;
```

引脚数惩罚——引脚越多权重越大，因为多引脚网的 Steiner 树更复杂：
- 树的总边长增长超线性（k 引脚 ≈ √k 量级）
- 分支路径彼此不共享轨道资源
- 多引脚网的分支在 bounding box 内交叉，局部轨道竞争更激烈

| 引脚数 | 权重 |
|--------|------|
| < 10 | 1.06x |
| 10–19 | 1.2x |
| 20–29 | 1.4x |
| 30–49 | 1.6x |
| 50–99 | 1.8x |
| 100–199 | 2.1x |
| ≥ 200 | 3.0x |

#### Step 4：将需求均匀分摊到覆盖的 bin

```cpp
int numGCell = (rightBinX - leftBinX + 1) * (topBinY - bottomBinY + 1) * binHeight * binWidth;
float indW = totW / numGCell;
for (int x = leftBinX; x <= rightBinX; ++x)
    for (int y = bottomBinY; y <= topBinY; ++y)
        globalBinGrid[y][x]->increaseSWDemandBy(indW);
```

公式：`indW = totW / (覆盖的bin列数 × 覆盖的bin行数 × 单个bin面积)`

乘以 bin 面积是因为不同大小的 bin 应该按面积比例分摊需求。

**直觉**：
- 短网 → bounding box 小 → 需求集中在少数 bin → `switchDemand` 容易很高
- 长网 → bounding box 大 → 需求被稀释到很多 bin → 单个 bin 的贡献不大
- 这恰好对应实际：**局部密集的短网比分散的长网更容易造成拥塞**

### 3.2 阶段二：开平方松弛旧的膨胀比（1326-1329）

```cpp
for (unsigned int i = 0; i < getCells().size(); i++)
{
    compatiblePlacementTable_cellId2InfationRatio[i] =
        std::sqrt(compatiblePlacementTable_cellId2InfationRatio[i]);
}
```

**目的**：这个函数在布局过程中被反复调用。如果不松弛，膨胀比会不断叠加导致布局发散。

**效果**：旧的膨胀影响逐次衰减。如果某个单元不再处于拥塞区，它的膨胀比会自然回归到 1.0 附近。

| 调用次序 | 膨胀比变化 |
|---------|-----------|
| 第 1 次设为 | 2.0 |
| 第 2 次调用前 | √2.0 ≈ 1.41，然后可能再设为新的值 |
| 第 3 次调用前 | √1.41 ≈ 1.19 |

### 3.3 阶段三：按拥塞度排序所有 bin（1331-1343）

```cpp
std::vector<PlacementInfo::PlacementBinInfo *> bins;
for (auto &tmpRow : globalBinGrid)
    for (auto &curBin : tmpRow)
        bins.push_back(curBin);

std::sort(bins.begin(), bins.end(),
    [](const auto *a, const auto *b) { return a->getSwitchDemandForNets() > b->getSwitchDemandForNets(); });
```

按 `switchDemandForNets` 降序排列，用于后续分级处理。

### 3.4 阶段四：分级处理——核心逻辑（1345-1405）

按拥塞程度将 bin 分为 4 个等级，每级采取不同策略：

```
switchDemand 值:
0         50    55         70         80
|----------|-----|----------|----------|------------→
  等级2      等级3    等级4       (缓冲带)     等级1
  恢复1.0   ×1.05   ×1.025                 缩0.9+胀2x+
                                              (排名<30%)
```

#### 等级 1：严重拥塞——同时缩减供给 + 膨胀需求

**条件**：`switchDemand > 80` **且** 排名前 30%

两个条件缺一不可：有些 bin 可能 `switchDemand > 80` 但排在 30% 之后（说明整体都很拥塞），不做过度处理。

**需求膨胀**：
```cpp
float infateRatio = 2 * (curBin->getSwitchDemandForNets() / 80);
if (infateRatio > 4) infateRatio = 4;
for (auto tmpCell : curBin->getCells())
{
    assert(tmpCell->isLUT() || tmpCell->isFF());
    compatiblePlacementTable_cellId2InfationRatio[tmpCell->getCellId()] = infateRatio;
}
```

- `infateRatio = 2 × (switchDemand / 80)`
- switchDemand = 80 → infateRatio = 2.0
- switchDemand = 160 → infateRatio = 4.0（上限）
- 只对 LUT 和 FF 生效（CLB 核心资源）

**供给缩减**：
```cpp
float LUTSupplyRatio = LUTBinGrid[curBin->Y()][curBin->X()]->getRequiredBinShrinkRatio() * 0.9;
float FFSupplyRatio  = FFBinGrid[curBin->Y()][curBin->X()]->getRequiredBinShrinkRatio() * 0.9;
if (LUTSupplyRatio > 0.7) LUTBinGrid[...]->setRequiredBinShrinkRatio(LUTSupplyRatio);
if (FFSupplyRatio > 0.7)  FFBinGrid[...]->setRequiredBinShrinkRatio(FFSupplyRatio);
```

- 每次缩减 10%（乘以 0.9），逐次调用会累积：1.0 → 0.9 → 0.81 → 0.729 → 0.7（下限）
- 下限 0.7：防止过度缩减导致该区域完全无法放置

**双重挤压效果**：

```
              ┌─────────────────────────────┐
              │      拥塞 bin               │
  需求膨胀 →  │  单元从 1.0x 变成 3.0x      │  ← 供给缩减
  (全局分散)  │  需要的空间 ×3              │  (局部推力)
              │  但容量只剩 0.7x            │
              │                             │
              │  有效利用率 = 3.0 / 0.7     │
              │           ≈ 4.3x → 严重溢出 │
              │  → 散布算法必须把单元推走    │
              └─────────────────────────────┘
```

#### 等级 2：低拥塞——立即恢复供给

**条件**：`switchDemand < 50` **或** 排名后 50%

```cpp
else if (curBin->getSwitchDemandForNets() < 50 || binOrderId > bins.size() * 0.5)
{
    if (LUTBinGrid[...]->getRequiredBinShrinkRatio() < 0.999)
    {
        LUTBinGrid[...]->setRequiredBinShrinkRatio(1);
        FFBinGrid[...]->setRequiredBinShrinkRatio(1);
    }
}
```

直接把 shrinkRatio 恢复到 1.0：这些 bin 不拥塞，应该释放容量让散布算法知道这里有空间。

#### 等级 3：轻度拥塞——快速恢复

**条件**：50 ≤ switchDemand < 55

```cpp
else if (curBin->getSwitchDemandForNets() < 55)
{
    float LUTSupplyRatio = ...->getRequiredBinShrinkRatio() * 1.05;
    if (LUTSupplyRatio > 1) LUTSupplyRatio = 1;
    ...
}
```

每次恢复 5%（乘以 1.05），不超过 1.0。从 0.7 → 0.735 → ... → 1.0，约 7 次调用完全恢复。

#### 等级 4：中度拥塞——慢速恢复

**条件**：55 ≤ switchDemand < 70

```cpp
else if (curBin->getSwitchDemandForNets() < 70)
{
    float LUTSupplyRatio = ...->getRequiredBinShrinkRatio() * 1.025;
    ...
}
```

每次恢复 2.5%（乘以 1.025），不超过 1.0。从 0.7 → 0.7175 → ... → 1.0，约 14 次调用完全恢复。

#### 缓冲带（70-80）

switchDemand 在 70–80 之间的 bin 既不缩减也不恢复，保持当前状态。这是一个缓冲带，避免在临界值附近来回震荡。

### 3.5 估算的局限性

1. **假设均匀分布**：实际布线可能集中在 bounding box 的某些区域
2. **不考虑实际路由资源**：FPGA 布线通道容量是有限的、不均匀的
3. **不考虑层叠**：简化为 2D

这些简化在全局布局阶段是合理的——追求速度和方向性，而非精确。

---

## 4. 打包性调整

> 源码：`PlacementInfo.cc:1089-1270`

`adjustLUTFFUtilization_Packablity()` 在布线拥塞调整之前执行，根据 LUT/FF 之间的邻居可打包性调整 `cellId2Occupation`。

### 4.1 核心思想

在 FPGA 的 SLICE 中，LUT 和 FF 可以打包在一起共享资源。如果邻居中有很多可以打包的 LUT/FF 对，那么这些单元实际占用的面积会更少（打包后共享 SLICE 资源）。

### 4.2 LUT 的打包性调整

1. 在 `LUTFFBinGrid` 中查找当前 LUT 周围的邻居单元
2. 统计可配对的邻居数 `pairableCnt`（输入引脚 ≤ 5 且共享引脚 ≤ 5 的 LUT 对）
3. 计算配对比率：

```cpp
tmpRatio = pow((float)pairableCnt / (float)(totalNumNeighborCells - 1), 0.3);
```

4. 计算面积需求：

```cpp
float areaDemand = 1 * tmpRatio + 2 * (1 - tmpRatio);
compatiblePlacementTable_cellId2Occupation[cellRealId] = areaDemand * 1.15;
```

- `tmpRatio` 高 → 可配对邻居多 → `areaDemand` 偏向 1（少占空间）
- `tmpRatio` 低 → 可配对邻居少 → `areaDemand` 偏向 2（多占空间）
- ×1.15 是一个安全余量

5. 对于 LUT6（6 输入 LUT，独占一个 SLICE 的一半）：

```cpp
compatiblePlacementTable_cellId2Occupation[cellRealId] = 2.2;
```

### 4.3 FF 的打包性调整

1. 查找邻居 FF
2. 按 Control Set（CLK + SR 组合）分组统计
3. 考虑 FPGA 的控制集约束：同一 half-column 最多 12 个时钟，每个 SLICE 最多 2 个不同的控制集
4. 计算面积需求：

```cpp
float areaDemand = alpha * 8.0 * ((float)targetDemand) / ((float)totalDemand) * (float)factor / (float)(targetFFNum);
```

其中：
- `targetDemand = ceil(n0/4)`：目标控制集的 SLICE 需求
- `totalDemand = sum(ceil(ni/4))`：所有控制集的 SLICE 需求
- `factor = ceil(sum/2)`：控制集多样性的惩罚因子
- `alpha = 1.3`：经验系数

---

## 5. 时钟拥塞调整

> 源码：`PlacementInfo.cc:1409-1509`

`adjustLUTFFUtilization_Clocking()` 在布局进度 > 0.8 时才启用，处理时钟域拥塞。

### 5.1 触发条件

当时钟区域（clock region）中时钟数 > 12 且某时钟列（clock column）中时钟网数 > 10 时触发。

### 5.2 需求膨胀

```cpp
float infateRatio = 1.5;
for (auto cellId : pair.second)
{
    if (cells[cellId]->isFF())
    {
        if (compatiblePlacementTable_cellId2InfationRatio[cellId] < 4)
            compatiblePlacementTable_cellId2InfationRatio[cellId] *= infateRatio;
    }
}
```

拥塞时钟区域中的 FF 膨胀 1.5x（不超过 4x 上限）。

### 5.3 供给缩减

```cpp
// FF bin：缩减到 0.75x
if (curBin->getRequiredBinShrinkRatio() > 0.75)
    curBin->setRequiredBinShrinkRatio(curBin->getRequiredBinShrinkRatio() * 0.75);

// LUT bin：缩减到 0.85x
if (curBin->getRequiredBinShrinkRatio() > 0.75)
    curBin->setRequiredBinShrinkRatio(curBin->getRequiredBinShrinkRatio() * 0.85);
```

FF bin 的缩减更激进（0.75x），LUT bin 相对温和（0.85x），因为时钟拥塞主要影响 FF。

---

## 6. 主控函数

> 源码：`PlacementInfo.cc:1544-1560`

```cpp
void PlacementInfo::adjustLUTFFUtilization(float neighborDisplacementUpperbound, bool enfore)
{
    if (neighborDisplacementUpperbound > 0)
        adjustLUTFFUtilization_Packablity(neighborDisplacementUpperbound, enfore);
    else
        compatiblePlacementTable->resetCellOccupationToDefault();

    adjustLUTFFUtilization_Routability(enfore);

    if (getProgress() > 0.8)
        adjustLUTFFUtilization_Clocking();

    LUTFFUtilizationAdjusted = true;
}
```

**执行顺序**：

1. **打包性调整**（修改 `cellId2Occupation`）—— 先确定基础面积需求
2. **布线拥塞调整**（修改 `cellId2InfationRatio` + `requiredBinShrinkRatio`）—— 在基础面积上膨胀/缩减
3. **时钟拥塞调整**（修改 `cellId2InfationRatio` + `requiredBinShrinkRatio`）—— 进度 > 0.8 后追加

最终效果：`实际占用 = cellId2Occupation × cellId2InfationRatio`

---

## 7. 单元散布——GeneralSpreader

> 源码：`GeneralSpreader.cc`

GeneralSpreader 是拥塞调控生效的关键环节——它消费 `binShrinkRatio` 和 `cellId2InfationRatio`，将溢出的单元推到新位置。

### 7.1 散布入口

`GlobalPlacer::spreading()`（`GlobalPlacer.cc:618-666`）按资源类型依次创建散布器：

```cpp
void GlobalPlacer::spreading(int currentIteration, int spreadRegionSizeLimit, float displacementLimit)
{
    placementInfo->updateElementBinGrid();
    float supplyRatio = (placementInfo->getBinGridW() < 2.5) ? 0.95 : (0.80 + 0.1 * progressRatio);

    // 1. CARRY8（宏合法化前）
    generalSpreader = new GeneralSpreader(..., "SLICEL_CARRY8", currentIteration, supplyRatio, ...);

    // 2. MUXF8（固定 0.75）
    generalSpreader = new GeneralSpreader(..., "SLICEL_MUXF8", currentIteration, 0.75, ...);

    // 3. MUXF7（固定 0.75）
    generalSpreader = new GeneralSpreader(..., "SLICEL_MUXF7", currentIteration, 0.75, ...);

    // 4. LUT（动态 supplyRatio）
    generalSpreader = new GeneralSpreader(..., "SLICEL_LUT", currentIteration, supplyRatio, ...);

    // 5. FF（动态 supplyRatio）
    generalSpreader = new GeneralSpreader(..., "SLICEL_FF", currentIteration, supplyRatio, ...);

    // 6. 进度 > 0.4 时进行拥塞调整
    if (progressRatio > 0.4)
        placementInfo->adjustLUTFFUtilization(neighborDisplacementUpperbound);
}
```

`capacityShrinkRatio`（即 `supplyRatio`）的含义：散布时 bin 的溢出判定阈值。0.75 表示利用率超过 75% 即视为溢出。

- LUT/FF/CARRY8：`supplyRatio` 随进度从 0.80 渐增到 0.90，给拥塞调整留出空间
- MUXF8/MUXF7：固定 0.75，因为这些资源更稀缺

### 7.2 散布主循环

`GeneralSpreader::spreadPlacementUnits()`（`GeneralSpreader.cc:60-260`）：

```cpp
while (true)
{
    // 每 5 轮重置一次 bin 的动态缩减比
    if (loopCnt % 5 == 0)
        for (auto &row : binGrid)
            for (auto curBin : row)
            {
                curBin->resetBinShrinkRatio();       // 重置为 requiredBinShrinkRatio
                curBin->resetNoOverflowCounter();
                curBin->resetOverflowCounter();
            }

    loopCnt++;
    if (loopCnt > 10) break;  // 最多 10 轮

    findOverflowBins(capacityShrinkRatio);
    if (overflowBins.size() == 0) break;  // 无溢出则结束

    // 对每个溢出 bin，扩展区域并散布
    for (auto curBin : overflowBins)
    {
        SpreadRegion *newRegion = expandFromABin(curBin, capacityShrinkRatio, spreadRegionBinSizeLimit);
        expandedRegions.push_back(newRegion);
    }

    // 对每个区域，递归二分并更新位置
    for (auto curRegion : expandedRegions)
    {
        SubBox *newBox = new SubBox(placementInfo, curRegion, binGrid, capacityShrinkRatio, 100, true);
        newBox->spreadAndPartition();
        delete newBox;
    }

    updatePlacementUnitsWithSpreadedCellLocations(...);
}
```

### 7.3 findOverflowBins（267-305）

遍历所有 bin，标记溢出 bin 并动态调整 `binShrinkRatio`：

```cpp
void GeneralSpreader::findOverflowBins(float overflowThreshold)
{
    for (auto &row : binGrid)
        for (auto curBin : row)
        {
            if (curBin->isOverflow(overflowThreshold))
            {
                overflowBins.push_back(curBin);
                curBin->countOverflow();
                if (curBin->getOverflowCounter() > 5)   // 连续溢出 5 次
                {
                    if (curBin->getBinShrinkRatio() > 0.8)
                        curBin->shrinkBinBy(0.015);      // 再缩减 1.5%
                    else
                        curBin->resetBinShrinkRatio();    // 已到下限，重置
                    curBin->resetOverflowCounter();
                }
            }
            else
            {
                curBin->countNoOverflow();
                curBin->resetOverflowCounter();
                if (curBin->getNoOverflowCounter() > 5)  // 连续非溢出 5 次
                    curBin->resetBinShrinkRatio();        // 恢复
            }
        }
    sort(overflowBins.begin(), overflowBins.end(), siteSortCmp);  // 按利用率降序
}
```

**动态缩减逻辑**：
- 连续溢出 > 5 次 → `binShrinkRatio *= (1 - 0.015)`，下限 0.8
- 连续非溢出 > 5 次 → 恢复到 `requiredBinShrinkRatio`

这是在拥塞估算设置 `requiredBinShrinkRatio` 之后的"二次微调"。

### 7.4 expandFromABin（613-639）

从溢出 bin 出发，向四个方向扩展形成 `SpreadRegion`，直到区域整体利用率 ≤ 容量阈值：

```cpp
SpreadRegion *expandFromABin(PlacementBinInfo *curBin, float capacityShrinkRatio, unsigned int numBinThr)
{
    SpreadRegion *resRegion = new SpreadRegion(curBin, placementInfo, binGrid, capacityShrinkRatio);

    while (resRegion->getOverflowRatio() > capacityShrinkRatio && ...)
    {
        // 智能扩展：选择利用率最低的方向
        resRegion->smartFindExpandDirection(coveredBinSet);
        resRegion->smartExpand(coveredBinSet);
    }
    return resRegion;
}
```

**智能扩展**：每次扩展前，计算四个方向的平均利用率，选择最低的方向扩展。这样能更快地找到低密度区域来容纳溢出的单元。

### 7.5 spreadAndPartition（706-749）

递归二分分割，将 SpreadRegion 中的单元均匀分布：

```cpp
void SubBox::spreadAndPartition()
{
    if (level == 0) return;
    if (尺寸太小) return;

    SubBox *boxA = nullptr, *boxB = nullptr;

    if (dirIsH)
    {
        if (宽足够) spreadCellsH(&boxA, &boxB);
        if (高足够) spreadCellsV(&boxA, &boxB);
    }
    else
    {
        if (高足够) spreadCellsV(&boxA, &boxB);
        if (宽足够) spreadCellsH(&boxA, &boxB);
    }

    if (boxA) boxA->spreadAndPartition();  // 递归
    if (boxB) boxB->spreadAndPartition();
}
```

### 7.6 spreadCellsH——水平分割（752-900+）

参考 POLAR 和 RippleFPGA 论文，核心步骤：

1. **按 X 坐标排序所有单元**
2. **计算每列的有效容量**（已乘以 `capacityShrinkRatio` 和 `binShrinkRatio`）

```cpp
for (int binX = leftBinX; binX <= rightBinX; binX++)
    for (int y = bottomBinY; y <= topBinY; y++)
    {
        float binCapacity = capacityShrinkRatio * binGrid[y][binX]->getCapacity();
        colCapacity[binX - leftBinX] += binCapacity;
        totalCapacity += binCapacity;
    }
```

3. **找到中间分割线**：从两端向中间推进，使左右两半容量大致相等

```cpp
while (boxARight < boxBLeft - 1)
{
    if (leftCapacity <= rightCapacity)
    {
        boxARight++;
        leftCapacity += colCapacity[boxARight - leftBinX];
    }
    else
    {
        boxBLeft--;
        rightCapacity += colCapacity[boxBLeft - leftBinX];
    }
}
```

4. **按虚拟面积分割单元**：使用 `getActualOccupationByCellId()`（= `occupation × infationRatio`）

```cpp
float leftUtilRatio = leftCapacity / totalCapacity;
float totalUtilization = 0;
for (auto cellId : cellIds)
    totalUtilization += placementInfo->getActualOccupationByCellId(cellId);
float leftUtil = totalUtilization * leftUtilRatio;

// 按 X 排序后逐个分配给 boxA，直到累积面积达到 leftUtil
for (auto cellId : cellIds)
{
    leftUtil -= placementInfo->getActualOccupationByCellId(cellId);
    cutLineIdX++;
    if (leftUtil <= eps) break;
}
```

**关键**：这里用的是 `getActualOccupationByCellId()`，它包含了膨胀比的影响。膨胀比越大的单元在分割时占越大比例，被分配到更大空间。

5. **在子 box 内均匀分配单元位置**：按列容量比例将单元放在对应的 bin 范围内

### 7.7 位置更新——遗忘因子

散布后的位置不是直接采纳，而是通过遗忘因子插值：

```cpp
// PlacementUnpackedCell
new_pos = spread_pos * forgetRatio + old_pos * (1 - forgetRatio)

// PlacementMacro：先对宏内所有被散布单元的偏移位置取平均，再插值
tmpTotalX = avg(cellLoc[vId].X - offsetX)
tmpTotalY = avg(cellLoc[vId].Y - offsetY)
new_pos = interpolated_pos * forgetRatio + old_pos * (1 - forgetRatio)
```

`forgetRatio` 随进度调整：
- 初始 = 0.2（保守，每步只移动 20%）
- progressRatio > 0.4 后 = 0.5（加速收敛）

---

## 8. 全局布局迭代中的拥塞处理

> 源码：`GlobalPlacer.cc:128-287`

### 8.1 主循环

```cpp
void GlobalPlacer::GlobalPlacement_CLBElements(int iterNum, ...)
{
    for (int i = 0; i < iterNum || (!stopStrictly); i++)
    {
        // 1. QP 线长优化
        WLOptimizer->GlobalPlacementQPSolve(pseudoNetWeight, ...);

        // 2. 单元散布（内含拥塞调整）
        spreading(i, spreadRegionBinNumLimit, displacementLimit);

        // 3. 宏单元合法化（DSP/BRAM）
        macroLegalize(i, timingDrivenLegalization);

        // 4. 更新伪网权重（含拥塞重置判断）
        updatePseudoNetWeight(pseudoNetWeight, i);
    }
}
```

### 8.2 拥塞调整的触发时机

在 `spreading()` 内部：

```cpp
void GlobalPlacer::spreading(...)
{
    // ... 各类型散布 ...
    placementInfo->updateElementBinGrid();
    if (progressRatio > 0.4)
    {
        placementInfo->adjustLUTFFUtilization(neighborDisplacementUpperbound);
    }
}
```

**进度 < 0.4 时不做拥塞调整**：布局初期单元位置变化大，拥塞估算不准确，调整可能适得其反。

### 8.3 HPWL 发散时的拥塞重置

`updatePseudoNetWeight()` 中有两处重置逻辑：

**情况 1：宏合法化后 HPWL 剧增**

```cpp
if (!updateMinHPWLAfterLegalization && macroCloseToSite)
{
    minHPWL = upperBoundHPWL;
    updateMinHPWLAfterLegalization = true;
    pseudoNetWeight *= 0.5;
    placementInfo->adjustLUTFFUtilization_Routability_Reset();  // 重置所有拥塞调整
}
```

**情况 2：上界 HPWL 超过历史最优的 4/3**

```cpp
if (progressRatio > 0.8 && upperBoundHPWL / minHPWL > 1.333 && updateMinHPWLAfterLegalization)
{
    placementInfo->adjustLUTFFUtilization_Routability_Reset();  // 重置所有拥塞调整
    pseudoNetWeight *= 0.5;
    historyHPWLs.clear();
}
```

两种情况都说明当前的拥塞调整可能过度了，需要回退到无拥塞调整的状态重新开始。

### 8.4 伪网权重与收敛

伪网权重 `pseudoNetWeight` 的作用是给单元加"锚点"，防止 QP 优化后单元偏离太远。

```cpp
// 初期快速增长
if (pseudoNetWeight < 0.0020)
    pseudoNetWeight *= 1.825;
// 后期随进度放缓
else
    pseudoNetWeight *= 1.5 * (1 - progressRatio) + 1.01 * progressRatio;
```

如果 HPWL 连续 3 次上升：

```cpp
if (historyHPWLs[last] > historyHPWLs[last-1] > historyHPWLs[last-2])
{
    if (pseudoNetWeight > 0.03 && progressRatio < 0.95)
        pseudoNetWeight *= 0.75;  // 降低锚点力度，允许更多移动
}
```

---

## 9. 恢复与重置机制

### 9.1 自适应恢复（散布过程中）

| 条件 | 操作 | 代码位置 |
|------|------|---------|
| bin 连续溢出 > 5 次 | `binShrinkRatio *= (1 - 0.015)`，下限 0.8 | `findOverflowBins` |
| bin 连续非溢出 > 5 次 | `binShrinkRatio` 重置为 `requiredBinShrinkRatio` | `findOverflowBins` |
| 每 5 轮散布迭代 | 所有 bin 的 shrinkRatio/overflowCounter 重置 | `spreadPlacementUnits` |

### 9.2 渐进恢复（拥塞估算中）

| switchDemand 范围 | 恢复速率 | 恢复到 1.0 所需调用次数 |
|-------------------|---------|----------------------|
| < 50 或后 50% | 直接设为 1.0 | 1 次 |
| 50–55 | ×1.05 | ~7 次（从 0.7） |
| 55–70 | ×1.025 | ~14 次（从 0.7） |
| 70–80 | 不变 | 保持当前值 |

### 9.3 膨胀比的渐进松弛

每次调用 `adjustLUTFFUtilization_Routability()` 时，先对所有膨胀比取平方根（`√`），使旧的膨胀影响逐次衰减。

### 9.4 完全重置

`adjustLUTFFUtilization_Routability_Reset()`（`PlacementInfo.cc:1511-1542`）：

```cpp
// 所有单元的膨胀比恢复为 1.0
for (unsigned int i = 0; i < getCells().size(); i++)
    compatiblePlacementTable_cellId2InfationRatio[i] = 1.0;

// 所有 LUT bin 和 FF bin 的缩减比恢复为 1.0
for (auto &tmpRow : LUTBinGrid)
    for (auto curBin : tmpRow)
        curBin->setRequiredBinShrinkRatio(1);
for (auto &tmpRow : FFBinGrid)
    for (auto curBin : tmpRow)
        curBin->setRequiredBinShrinkRatio(1);
```

触发条件：
1. 宏合法化后 HPWL 剧增
2. `upperBoundHPWL / minHPWL > 1.333`（HPWL 发散超过 33%）

### 9.5 网格重建

`createGridBins()` 销毁旧网格，创建全新的 bin 网格。新 bin 的所有比率均为 1.0。代码注释指出：

> "we don't recover the supply until next creation of bin grid...otherwise, you can uncomment contents below which might slightly increase the congestion but improve HPWL a bit."

---

## 10. 拥塞信息导出

> 源码：`PlacementInfo.cc:1562-1580`

```cpp
void PlacementInfo::dumpCongestion(std::string dumpFileName)
```

将 `globalBinGrid` 中每个 bin 的 `switchDemandForNets` 写入文本文件，一行对应网格的一行。用于离线分析和可视化。

在 `AMFPlacer.h:235-236` 中调用：

```cpp
placementInfo->dumpCongestion(dumpCongestionFileName);
```

---

## 附录：关键参数汇总

| 参数 | 默认值/范围 | 说明 |
|------|-----------|------|
| `switchDemand` 拥塞阈值 | 80 | 超过则视为严重拥塞 |
| `switchDemand` 安全阈值 | 50 | 低于则视为无拥塞 |
| 排名阈值 | 前 30% | 严重拥塞 bin 的排名上限 |
| 膨胀比上限 | 4.0 | 单元膨胀比的最大值 |
| 供给缩减比下限 | 0.7 | bin 容量缩减的最小比例 |
| 散布中动态缩减步长 | 1.5% | 每次溢出缩减的幅度 |
| 散布中动态缩减下限 | 0.8 | 散布中 `binShrinkRatio` 的下限 |
| 溢出/非溢出计数阈值 | 5 | 连续溢出/非溢出多少次触发调整 |
| 散布内层循环上限 | 10 | 单次散布最多 10 轮 |
| 散布外层重置周期 | 5 | 每 5 轮重置 shrinkRatio 和计数器 |
| 拥塞调整启用进度 | 0.4 | progressRatio > 0.4 才启用 |
| 时钟拥塞调整启用进度 | 0.8 | progressRatio > 0.8 才启用 |
| 时钟区域时钟数阈值 | 12 | 超过则标记时钟拥塞 |
| 时钟列时钟网数阈值 | 10 | 超过则标记时钟拥塞 |
| FF 时钟膨胀比 | 1.5 | 时钟拥塞 FF 膨胀系数 |
| FF 时钟缩减比 | 0.75 | 时钟拥塞 FF bin 缩减系数 |
| LUT 时钟缩减比 | 0.85 | 时钟拥塞 LUT bin 缩减系数 |
| HPWL 发散阈值 | 1.333 | upperBoundHPWL / minHPWL 超过此值触发重置 |
| 遗忘因子初始值 | 0.2 | 散布位置插值的移动比例 |
| 遗忘因子后期值 | 0.5 | progressRatio > 0.4 后的移动比例 |

---

## 附录：调用关系图

```
GlobalPlacement_CLBElements()            主循环
  │
  ├── WLOptimizer->GlobalPlacementQPSolve()   QP 线长优化
  │
  ├── spreading()                             单元散布
  │     ├── GeneralSpreader(CARRY8)           CARRY8 散布
  │     ├── GeneralSpreader(MUXF8)            MUXF8 散布
  │     ├── GeneralSpreader(MUXF7)            MUXF7 散布
  │     ├── GeneralSpreader(LUT)              LUT 散布
  │     ├── GeneralSpreader(FF)               FF 散布
  │     │     ├── findOverflowBins()          查找溢出 bin
  │     │     ├── expandFromABin()            扩展区域
  │     │     ├── spreadAndPartition()        递归二分
  │     │     └── updateLocations()           更新位置（含遗忘因子）
  │     │
  │     └── adjustLUTFFUtilization()          拥塞调整 (progress > 0.4)
  │           ├── adjustLUTFFUtilization_Packablity()   打包性调整
  │           ├── adjustLUTFFUtilization_Routability()  布线拥塞调整 ★核心
  │           └── adjustLUTFFUtilization_Clocking()     时钟拥塞调整 (progress > 0.8)
  │
  ├── macroLegalize()                         宏合法化
  │
  └── updatePseudoNetWeight()                 伪网权重更新
        └── adjustLUTFFUtilization_Routability_Reset()  发散时重置
```
