# AMF-Placer 学习笔记：DesignInfo 与 DeviceInfo

> **日期**: 2026-06-21
> **关联笔记**: [[PlacementInfo-核心数据模型]] | [[Packing与DetailPlace-学习笔记]] | [[求解器与算法骨架]]
> **源代码**: `src/lib/HiFPlacer/designInfo/` | `src/lib/HiFPlacer/deviceInfo/`

---

## 一、DesignInfo —— 设计网表表示

### 1.1 三层继承体系

```mermaid
flowchart TD
    A[DesignElement 基类] --> B[DesignCell 设计单元]
    A --> C[DesignPin 设计引脚]
    A --> D[DesignNet 设计线网]
    B --> E[57种Cell类型 + 引脚列表]
    C --> F[所属Cell + 连接的Net]
    D --> G[驱动/负载引脚集合]
```

- **`DesignElement`**：所有网表元素的抽象基类（name, type, id）
- **`DesignCell`**：逻辑单元，含 `oriCellType`（原始网表类型）和 `cellType`（可被虚拟修改）
- **`DesignPin`**：Cell-Net 之间的桥梁，含 `pinType`（LUTInput, LUTOutput, CLK, D, Q, CE, SR, Others）
- **`DesignNet`**：超边模型，维护 `driverPinPtrs` / `BeDrivenPinPtrs` / `pinPtrs`

### 1.2 网表解析

从 **Vivado 导出的 Tcl 文本文件**逐行解析：
```
curCell=> <name> type=> LUT4
pin=> <pin_name> refpin=> O dir=> OUT net=> <net_name>
```

构造函数中通过 `fromStringToCellType()` 将 57 种类型字符串匹配到枚举值。

### 1.3 ControlSetInfo —— 控制集（FPGA Packing 核心约束）

```mermaid
flowchart TD
    A[遍历所有FF] --> B[提取四元组<br/>CLK/CE/SR/FFTypeClass]
    B --> C{四元组已存在?}
    C -->|否| D[创建新 ControlSetInfo]
    C -->|是| E[复用并加入FF列表]
```

**为什么关键**：Xilinx UltraScale 架构中，**半个 CLB 最多支持一个控制集**——所有 FF 必须共享相同的 CLK/CE/SR。因此 Packing 阶段必须按控制集兼容性组织 FF。

**FF 类型分类**（`FFSRCompatible`）：
- 类 0：FDCE, FDPE（异步复位/置位型）
- 类 1：FDRE, FDSE（同步复位/置位型）
- 类 2：LDCE
- 类 3：AND2B1L

额外优化：`enhanceFFControlSetNets()` 对 CE/SR 信号做 ×1.2 增强，促使共享控制集的 FF 靠近。

### 1.4 Cell 类型总览（57 种，按功能分类）

| 类别 | 数量 | 代表类型 |
|------|------|---------|
| LUT | 7 | LUT1~LUT6, LUT6_2 |
| FF | 6 | FDCE, FDPE, FDRE, FDSE, LDCE, AND2B1L |
| CARRY | 1 | CARRY8 |
| MUX | 2 | MUXF7, MUXF8 |
| LUTRAM | 9 | RAM32M16 ~ RAM256X1D |
| BRAM/FIFO | 4 | RAMB18E2, RAMB36E2, FIFO18E2, FIFO36E2 |
| DSP | 1 | DSP48E2 |
| Shifter | 2 | SRL16E, SRLC32E |
| Clock Buffer | 5 | BUFGCE, BUFG_GT 等 |
| IO/高速收发 | 10+ | IOBUF, IBUF, GTHE3_CHANNEL, PCIE_3_1 等 |
| 其他专用 | ~10 | MMCME3_ADV, SYSMONE1, BSCANE2 等 |

---

## 二、DeviceInfo —— FPGA 器件模型

### 2.1 四层嵌套物理建模

```mermaid
flowchart TD
    A[DeviceTile 瓦片] --> B[DeviceSite 站点]
    B --> C[DeviceBEL 基本逻辑单元]
    D[ClockRegion 时钟区域] --> B
    D --> E[ClockColumn 时钟列]
```

**解析来源**：Vivado 导出的器件描述文件：
```
site=> SLICE_X59Y220 tile=> CLEL_R_X36Y220 clockRegionName=> X2Y3
sitetype=> SLICEL tiletype=> CLE_R centerx=> 37.25 centery=> 220.15
BELs=> [SLICE_X59Y220/A5LUT, SLICE_X59Y220/A6LUT, ...]
```

### 2.2 站点类型与 BEL 构成

| Site 类型 | BEL 内容 | 用途 |
|-----------|---------|------|
| **SLICEL** | 8×LUT(5+6), 8×FF, 8×FF2, 1×CARRY8, 4×F7MUX, 2×F8MUX, 1×F9MUX | 通用逻辑 |
| **SLICEM** | SLICEL 的超集 | 额外支持 LUTRAM / 移位寄存器 |
| **DSP48E2** | 1 个完整 DSP | 乘加运算 |
| **RAMB36E2** | 1 个 36Kb BRAM | 块存储 |
| **RAMB18E2** | 半 36Kb BRAM（上下半区）| 块存储 |

**False BEL Type 映射**（扩散阶段）：
```
SLICEM_CARRY8 → SLICEL_CARRY8
SLICEM_LUT    → SLICEL_LUT
SLICEM_FF     → SLICEL_FF
```
扩散阶段将 SLICEM/SLICEL 等价对待，合法化阶段再区分。

### 2.3 时钟区域建模

```mermaid
flowchart TD
    A[ClockRegion 2D网格] --> B[ClockColumn 时钟列]
    B --> C[每列 clockLimit=12]
    B --> D[clockNetId2Cnt 统计]
    B --> E[clockNetId2CellIds 映射]
```

- `gridX, gridY` 网格坐标定位
- 边界 `leftX/rightX/topY/bottomY`
- `clockColumns`：columnNumY=2 行 × N 列
- **clockLimit=12**：单列最多 12 路时钟（UltraScale 硬件限制）
- `mapSiteToClockColumns()` 将每个 SLICE 站点分配到对应 ClockColumn

### 2.4 合法化支持

| 支持项 | 机制 |
|--------|------|
| 站点占用标志 | `occupied`（固定）/ `mapped`（已分配）|
| 坐标→时钟区域 | `getClockRegionByLocation()` O(n) 二分查找边界 |
| 时钟利用率 | `getMaxUtilizationOfClockColumns_InClockRegion()` |
| 站点快速查找 | `name2Site` + `siteType2Sites` O(log N) |
| BEL 槽位计算 | `cellType2sharedBELTypeOccupation` 记录每种 Cell 的槽位需求 |

---

## 三、要点总结

1. **DesignInfo 从 Vivado Tcl 文件解析** 57 种 Cell 类型，含完整 netlist 连通性
2. **ControlSetInfo 是 FPGA Packing 的特殊约束**——{CLK, CE, SR, FFType} 四元组决定 FF 是否可打包
3. **DeviceInfo 四层建模**：Tile → Site → BEL + ClockRegion → ClockColumn
4. **SLICEM 是 SLICEL 的超集**，扩散阶段通过 False BEL 映射等价处理
5. **每列 12 路时钟限制** 是 UltraScale 架构的硬约束
6. 合法化依赖 **occupied/mapped 标志** + **时钟区域快速定位** + **BEL 槽位计算**

> 下一篇: [[求解器与算法骨架]] — MinCostFlow / SA / QP / PaToH
