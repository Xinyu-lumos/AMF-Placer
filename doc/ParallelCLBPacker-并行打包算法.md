# AMF-Placer 学习笔记：ParallelCLBPacker——分布式竞标打包算法

> **日期**: 2026-06-21
> **关联笔记**: [[Packing与DetailPlace-学习笔记]] | [[B2B线长模型-从HPWL到QP]] | [[DP合法化与时序分析]]
> **源代码**: `packing/ParallelCLBPacker.cc` | `ParallelCLBPacker_PackingCLBSite.cc` | `ParallelCLBPacker_PackingCLBCluster.cc`

---

## 一、算法定位

基于 Li & Pan (IEEE TCAD 2019) "Placement Without Explicit Packing" 的 Algorithm 1。

**核心理念**：将打包建模为**分布式竞标系统**——每个 CLB Site 是自治竞标者，在共享 PU 资源池上通过优先队列竞价。

```mermaid
flowchart TD
    A[N 个 PackingCLBSite] --> B[各自维护优先队列]
    B --> C[每轮 updateStep 出价]
    C --> D[全局仲裁分配 PU]
```

---

## 二、updateStep 主循环——Site 的竞标逻辑

```mermaid
flowchart TD
    A[移除无效 Cluster] --> B[移除与已确定PU不兼容的Cluster]
    B --> C[清理无效邻居 PU]
    C --> D[一致性检测: 锁定稳定PU]
    D --> E[扩展搜索半径 + 生成新Cluster]
```

### 阶段详解

| 阶段 | 函数 | 操作 |
|------|------|------|
| 1 | `removeInvalidClustersFromPQ` | 剔除被其他 site 抢占 PU 的 cluster |
| 2 | `removeClustersIncompatibleWithDetClusterFromPQ` | 强制将 determined PU 加入候选 cluster，不兼容则剔除 |
| 3 | `removeInvalidPUsFromNeighborPUs` | 清理 neighborPUs 中被抢占/不兼容的 PU |
| 4 | `updateConsistentPUsInTop` | **核心收敛机制**（见第三节） |
| 5 | `findNewClustersWithNeighborPUs` | 以 seedClusters 为种子，尝试加入新邻居 PU |

---

## 三、一致性机制——收敛的核心

**定义**：PU $p$ 对于 Site $S$ 是 "consistent"，当且仅当它**连续 `unchangedIterationThr` 次**（默认3次）位于 S 的 PQ 顶部 cluster 中，且未被其他 site 抢占。

```mermaid
flowchart TD
    A[获取 PQ 顶部 cluster] --> B{遍历 top 中每个 PU}
    B -->|PU 仍在 top<br/>且仍属当前 site| C[PU2TopCnt[PU]++]
    B -->|PU 已离开 top<br/>或已被抢占| D[从 PU2TopCnt 移除]
    C --> E{PU2TopCnt ≥ unchangedIterationThr?}
    E -->|是| F[锁定为 determined PU]
    E -->|否| G[继续观察]
    F --> H[移除 PQ 中不兼容 cluster]
    H --> I[更新 determinedClusterInSite]
```

**算法意义**：这是**分布式共识的松弛版本**。各 site 独立决策，通过"连续多次 PQ 顶部不变"推断全局稳定性。`unchangedIterationThr` 越小越激进（更快锁定但可能次优），越大越保守。

---

## 四、冲突解决：全局仲裁

当多个 site 想要同一个 PU 时：

1. **Determined（已锁定）PU**：**先到先得**——第一个写入 `PUId2PackingCLBSite` 的 site 获得
2. **候选 PU**：按**边际增益**仲裁：

$$\text{chosen site} = \arg\max_{S} \big[ \text{score}_{\text{PQTop}}(S) - \text{score}_{\text{Det}}(S) \big]$$

边际增益 = 将新 PU 加入已确定集合后带来的额外得分。选择增益最大的 site——该 PU 对该 site 的**边际价值最高**。

---

## 五、Cluster 构造：addPU 贪心算法

### 5.1 容量约束

| 资源 | 上限 | 约束 |
|------|------|------|
| LUT slots | 8 | LUT6 占 2 slot，LUT5 占 1 |
| FF slots | 16 | 4 Half-CLB × 4 FF |
| Control Sets | 4 | 每 Half-CLB 一个，同 CS 内 FF 共享 CLK/CE/SR |
| F7MUX | 2 | 每 Half-CLB 列 1 个 |
| F8MUX | 1 | 整个 site 最多 1 个 |
| CARRY8 | 1 | 整个 site 最多 1 个 |

### 5.2 LUT 配对（三层策略）

```mermaid
flowchart TD
    A[尝试直接插入 singleLUTs] -->|失败| B[尝试与现有 singleLUT 配对]
    B -->|失败| C[Edmonds 最大基数匹配<br/>全局重配对]
```

**配对条件**：两 LUT 共享 ≤5 个独立输入 pin（`getPairPinNum ≤ 5`）。LUT6 独占 2 slot 不参与配对。

**Edmonds 开花算法**（`maxCardinalityMatching`）：在一般图上求最大基数匹配，节点=LUT，边=可配对关系。精确图论优化保证在容量约束下最大化配对数。

### 5.3 try-before-commit 原子操作

```cpp
PackingCLBCluster *fakeCluster = new PackingCLBCluster(this);  // 深拷贝
if (fakeCluster->addPU(tmpPU, false)) {
    // 成功 → 写回原 cluster 状态
    delete fakeCluster;
    return true;
}
delete fakeCluster;  // 失败 → 原 cluster 不受影响
return false;
```

保证**原子性**：要么全部变更生效，要么完全回滚。

---

## 六、Cluster 评分公式

$$\text{score} = 0.45 \times \text{totalNetNum} + 0.05 \times \text{totalLen} + 0.50 \times \text{totalConnectivityScore} - w_{\text{HPWL}} \times \text{HPWLChange} - 0.20 \times \text{LUTcnt}$$

| 项 | 权重 | 含义 |
|----|------|------|
| totalNetNum | 0.45 | 涉及的 net 数越多 → 优先打包（影响面大） |
| totalLen | 0.05 | 时序路径长度（辅助） |
| **totalConnectivityScore** | **0.50** | **主导项**：net 内部化程度 |
| HPWLChange | -w | 惩罚线长增加 |
| LUTcnt | -0.20 | 鼓励紧凑打包 |

### 连通性评分（最关键）

对于每个 net：

$$\text{connectivityVal} = \frac{\text{internalPinsNum} - 1}{\text{netTotalUnits} - 1}$$

- 若 net 所有 sink 都在 cluster 内：**= 1**（完美内部化，不需要外部路由）
- 若只有 1 个 sink 在 cluster 内：**= 0**（无内部化收益）

理论依据来自 **Rent's Rule**：将同一 net 的终端打包进同一 site 可消除对外部路由资源的需求。

---

## 七、收敛的三重保障

| 机制 | 作用 |
|------|------|
| 一致性计数器 (unchangedIterationThr) | 确保 PU 在 PQ 顶部稳定后才确定 |
| 搜索半径上限 (curD → maxD) | 限制候选范围，耗尽后终止 |
| 全局最大迭代次数 (packIterNum) | 硬性兜底 |
| 异常处理 (exceptionHandling) | rip-up + 逐级扩张处理剩余未打包 PU |

---

## 八、形式化总结：分布式竞标系统

| 维度 | 映射 |
|------|------|
| **Agent** | PackingCLBSite（每个 CLB site） |
| **资源** | PlacementUnit（未打包的逻辑单元） |
| **估值函数** | scoreInSite = f(connectivity, HPWL, timing, density) |
| **竞标策略** | 增量候选生成 + 一致性阈值（探索-利用权衡） |
| **冲突解决** | 先到先得（确定PU）+ 边际增益比较（候选PU） |
| **收敛保证** | 一致性计数器 ∩ 搜索上界 ∩ 迭代上限 |

> 上一篇: [[B2B线长模型-从HPWL到QP]] | 下一篇: [[DP合法化与时序分析]]
