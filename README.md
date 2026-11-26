<div align="center">

<img src="docs/assets/hero-banner.jpg" alt="Control Cabinet Layout Skill Hero Banner" width="100%" />

<br />

# ⚡ Control Cabinet Layout Skill

### 从文字需求直出工业电控柜：IEC 60617 原理图 · 拓扑验算 · 三维真外径布线 · 车间制造交付

*An AI Agent Skill & Deterministic Engineering Toolchain for Industrial Control Cabinets (FreeCAD + QElectroTech + C++17)*

<p>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-0EA5E9?style=for-the-badge" alt="MIT License" /></a>
  <img src="https://img.shields.io/badge/Standard-IEC%2060617%20%2F%2061082-1D4ED8?style=for-the-badge" alt="IEC 60617" />
  <img src="https://img.shields.io/badge/CAD-FreeCAD%201.0%2B%20%2F%20OCCT-15803D?style=for-the-badge" alt="FreeCAD" />
  <img src="https://img.shields.io/badge/Router-C%2B%2B17%20%C2%B7%2036.2s-7C3AED?style=for-the-badge" alt="C++17 Router" />
  <img src="https://img.shields.io/badge/Clash%20Check-0%20%2F%2022%2C875%20Pairs-059669?style=for-the-badge" alt="Zero Clash" />
</p>

<p>
  <a href="#-效果实拍--visual-showcase">效果实拍</a> ·
  <a href="#-核心架构--6-步工程闭环">核心架构</a> ·
  <a href="#-工程-lint-与确定性门禁">工程 Lint</a> ·
  <a href="#-快速安装与运行">快速开始</a> ·
  <a href="docs/CP-02_技术白皮书_12页图解版.pdf">📄 12 页图解白皮书 PDF</a>
</p>

</div>

---

## ✨ 为什么做这套 Skill？

传统电控柜设计需要在 **选型手册 → 电气原理图 → 三维装柜 → 理线防撞 → 钣金开孔 → 车间下料表** 之间反复人工切换，任何一个环节改一根线或换一只端子，全套图纸和 BOM 都要手动同步。

**Control Cabinet Layout Skill** 将整套工业配盘流程拆分为清晰的 **Agent 工程决策** 与 **确定性算法/审计保障**，基于单一数据源（SSOT）自动串联：

- **元件本体库与冷压端头自动匹配**：22 套经手册与三维实测校核的标准元件本体，按端子孔型（框型 / M3 螺钉 / M4 接地柱）与线径自动选配 `E0508 / E7508 / E1508 / Y1.25-3 / R1.25-3` 等冷压端头并在 3D 中实体装配。
- **直出 IEC 60617 多页标准原理图**：按功能子系统自动分页、输出真矢量符号（2P 热磁断路器、`~/=` 电源、继电器线圈/触点分离 + 触点镜像索引、2 kΩ 限流电阻、星型接地）与原生多页 `.qet` / ISO A3 PDF。
- **零仿真器形式化电气拓扑 Lint**：6 条通用电气拓扑定律，0.047 秒内检出短路、少连线、常通失控、大功率阀直连 IO 超载、缺失空开割集、空开旁路与空转无效。
- **C++17 三维真外径分层布线**：按真实绝缘外径（`Ø1.8–7.6 mm`）与最小弯曲半径（`R3.5–R30`）求解，强电贴底（L1）、控制居中（L2）、粗缆居外（L3），全槽 0 折返、22,875 实体对 0 干涉。
- **一键车间制造交付包**：直接导出 6 图层 AutoCAD CNC 激光开孔 `DXF`（含筋宽与边距自动审计）、净长与余量分离的下料端接表 `CSV`、器件与辅材 `BOM`。

> 📄 **完整样机实测报告**：点击查看 12 页 A4 横版高清图解白皮书 👉 **[docs/CP-02_技术白皮书_12页图解版.pdf](docs/CP-02_技术白皮书_12页图解版.pdf)**

---

## 📸 效果实拍 · Visual Showcase

> 以下全部图纸与三维截图均来自本 Skill 在实测样机 **CP-02 视觉轮廓检测控制柜（490×485×240 mm · 89 条回路 · 75 条实心线体）** 上的全自动运行结果。

### 1. 机箱三维尺寸与分层自动布线实景

<table>
  <tr>
    <td width="52%" align="center">
      <img src="docs/assets/cabinet-3d-dim.png" alt="机箱三维等轴测尺寸图" />
      <br /><sub><b>机箱三维包络尺寸</b> · 490 × 485 × 240 mm（0.057 m³ · 关门净空 20.4 mm）</sub>
    </td>
    <td width="48%" align="center">
      <img src="docs/assets/cabinet-3d-open.png" alt="整柜开槽分层布线正面" />
      <br /><sub><b>整柜开槽分层布线</b> · 75/75 实心线体 · 0 干涉 · 0 处 180° 折返</sub>
    </td>
  </tr>
</table>

### 2. 冷压端头自动选型与三维微距实拍

<table>
  <tr>
    <td width="48%" align="center">
      <img src="docs/assets/terminations-ac.png" alt="上排冷压端头微距特写" />
      <br /><sub><b>上排（QF1 / X0 / PS1 / X2 / OPT1）</b> · 按支路线径混配白/灰/黑管型端头与成品插头</sub>
    </td>
    <td width="52%" align="center">
      <img src="docs/assets/terminations-ka.png" alt="下排继电器叉型端头特写" />
      <br /><sub><b>下排（PLC1 / X1 / KA1–KA6 / X3 / DRV1）</b> · 螺钉口配红叉 Y1.25-3，接地柱配闭环圆环</sub>
    </td>
  </tr>
</table>

### 3. 直出 IEC 60617 多页标准电气原理图

<table>
  <tr>
    <td width="50%" align="center">
      <img src="docs/assets/schematic-power.png" alt="IEC 60617 第 1 页主电源与接地" />
      <br /><sub><b>CP02-E-01 · 主电源与 PE 星型接地</b>（2P 热磁断路器 · ~/= 电源 · 单点接地排）</sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/assets/schematic-relay.png" alt="IEC 60617 第 5 页继电器隔离梯形图" />
      <br /><sub><b>CP02-E-05 · KA1–KA6 隔离梯形图</b>（线圈/触点分离 + 镜像索引 <code>11-14 /5.4</code>）</sub>
    </td>
  </tr>
</table>

### 4. 底板 3D 钣金实体与 CNC 激光开孔工程图

<div align="center">
  <img src="docs/assets/cnc-plate-cad.png" alt="底板 CNC 激光开孔 CAD 工程图" width="100%" />
  <br /><sub><b>CP02-M-01 底板开孔工程图</b> · FreeCAD <code>490×240×2.0 mm SPCC</code> 实体投影 · 含 5× M12 D 型防转孔、MENNEKES Ø45、2× RJ45、icotek KEL-U 10 与 6 图层 DXF 导出</sub>
</div>

<br />

<table>
  <tr>
    <td width="48%" align="center">
      <img src="docs/assets/cnc-plate-iso.png" alt="FreeCAD 3D 钣金开孔实体" />
      <br /><sub><b>FreeCAD 3D 钣金开孔实体</b> · 最小孔间筋宽 6.7 mm · 最小边距 10.75 mm</sub>
    </td>
    <td width="52%" align="center">
      <img src="docs/assets/duct-junction-macro.png" alt="高密度线槽汇交局部特写" />
      <br /><sub><b>高密汇交特写（D_L × D_MID1）</b> · 峰值槽满率 23.85%（远低于 40% 上限）</sub>
    </td>
  </tr>
</table>

---

## 🛡️ 工程 Lint 与确定性门禁

所有设计输出必须通过 **电气拓扑 Lint** 与 **三维物理工艺 Lint** 双重脚本自动验收，用数据而非主观肉眼决定放行。

### 电气拓扑 Lint（`scripts/topology_verifier.py`）

<div align="center">
  <img src="docs/assets/topology-lint.png" alt="电气拓扑 Lint 图解" width="96%" />
</div>

### 三维布线与工艺 Lint（`scripts/craft_audit.py` + `scripts/check_wire_envelopes.py`）

<div align="center">
  <img src="docs/assets/craft-lint.png" alt="三维工艺与求交 Lint 图解" width="84%" />
</div>

---

## 🏗️ 核心架构 · 6 步工程闭环

```mermaid
flowchart LR
    A["① 需求与电气语义<br/>wiring.csv · 工艺标签"] --> B["② 元件本体与原理图<br/>IEC 60617 · 多页 .qet"]
    B --> C["③ 电气拓扑 Lint<br/>6 条形式化定律"]
    C --> D["④ 骨架与底板寻优<br/>2 轨 5 槽 · EMC 分区"]
    D --> E["⑤ 分层 3D 自动布线<br/>L1/L2/L3 · C++17 求解"]
    E --> F["⑥ 实体验收与制造交付<br/>0 干涉 · DXF · 下料表"]
```

### 实测基准数据（CP-02 视觉轮廓检测控制柜）

| 指标维度 | 实测结果 | 校验脚本 |
| :--- | :--- | :--- |
| **箱体外形收敛** | `490 × 485 × 240 mm`（较初版 3 排缩小 **57%**，关门净空 `20.40 mm`） | `layout_audit.py` |
| **IEC 60617 原理图** | `6` 页 ISO A3 矢量图纸 + 原生多页 `.qet`（`69` 个矢量元件，`89/89` 线一致） | `auto_schematic.py` / `check_qet_wires.py` |
| **形式化拓扑验算** | CP-01 `7/7 PASS` · CP-02 `6/6 PASS` · `8/8` 故障注入 `0.047 s` 全检出 | `topology_verifier.py` |
| **三维物理布线** | `75 / 75` 条真实外径实心线体 · C++17 冷启动求解 **`36.2 s`** · 槽内 `0` 折返 | `pathfinder_engine.py` |
| **真体积求交与槽满率** | **`0` 干涉**（`22,875` 对实体 OCCT 布尔求交）· 最高截面满率 **`23.85%`**（≤ 40%） | `check_wire_envelopes.py` / `craft_audit.py` |
| **车间制造交付** | 自动匹配 **`127`** 只冷压端头 · `35.78 m → 38.74 m` 下料表 · 6 图层 CNC `DXF` | `manufacturing_export.py` |

---

## 🚀 快速安装与运行

### 1. 作为 AI Agent Skill 安装

支持 **Antigravity / Gemini CLI / Codex CLI / Claude Code** 等标准 `SKILL.md` 生态：

```bash
# Antigravity / Gemini CLI
git clone https://github.com/xxrust/control-cabinet-layout.git \
  ~/.gemini/config/skills/control-cabinet-layout

# 或安装到项目本地 .agents/skills/
git clone https://github.com/xxrust/control-cabinet-layout.git \
  .agents/skills/control-cabinet-layout
```

安装后直接向你的 Agent 描述控制需求，例如：
> *“请使用 control-cabinet-layout skill，设计一台包含 2P 空开、24V 开关电源、KV-NC32 PLC、1 轴步进驱动和 6 路继电器隔离的控制柜，出 IEC 60617 多页原理图、跑拓扑验算并导出 CNC 底板开孔图。”*

### 2. 环境依赖

| 组件 | 版本要求 | 用途 |
| :--- | :--- | :--- |
| **Python** | `3.10+`（仅使用标准库，零第三方 pip 依赖） | 原理图编译、拓扑验算、底板寻优、下料与 DXF 导出 |
| **C++ Compiler** | `clang++` 或 `g++`（支持 C++17） | 首次运行自动编译 `duct_pathfinder.cpp` 多线程 3D 路由内核 |
| **FreeCAD** | `1.0+ / 1.1+`（可选，3D 装柜与 OCCT 求交必需） | 3D 实体装配、冷压端头建模、布尔求交与正交出图 |
| **QElectroTech** | `0.9+`（可选） | 打开与二次编辑原生多页 `.qet` 电气原理图 |

### 3. 30 秒本地体验（无需安装 FreeCAD 即可运行）

仓库内置了精简版样机示例 `examples/cp01-plc-valve/`，克隆后即可直接验证核心引擎：

```bash
git clone https://github.com/xxrust/control-cabinet-layout.git
cd control-cabinet-layout

# 1. 运行形式化电气拓扑 Lint（检查短路、驱动电流、空开割集与有效性）
python3 scripts/topology_verifier.py \
  examples/cp01-plc-valve/cabinet-manifest.json \
  examples/cp01-plc-valve/wiring.csv

# 2. 自动编译 IEC 60617 多页原理图（输出 .qet + ISO A3 矢量 SVG）
python3 scripts/auto_schematic.py \
  examples/cp01-plc-valve/cabinet-manifest.json \
  examples/cp01-plc-valve/wiring.csv \
  --out /tmp/cp01_demo

# 3. 校验元件本体库与原理图一致性
python3 scripts/ontology.py validate-qet \
  examples/cp01-plc-valve/control.qet \
  examples/cp01-plc-valve/cabinet-manifest.json

# 4. 运行全套回归与故障注入单元测试
python3 -m unittest discover -s scripts -p "test_*.py" -v
```

---

## 📂 目录结构

```text
control-cabinet-layout/
├── SKILL.md                     # Agent Skill 主指令（6 步闭环与职责边界）
├── agents/openai.yaml           # Agent 元数据配置
├── library/                     # 元件本体库（SSOT）
│   ├── schema.json              # 元件本体 JSON Schema（电气+机械+3D端口）
│   ├── terminations.json        # DIN 46228 / JIS C 2805 冷压端头几何规格表
│   ├── components/              # 22 套实测校核工业器件本体 JSON
│   ├── electrical-interfaces/   # 通用接口连接器本体定义
│   └── previews/                # 器件 3D 端口与方向校准预览图
├── references/                  # 工程规范参考文档
│   ├── craft_standards.md       # L1-L3 分层布线与 7 项工艺审计规范
│   ├── skeleton_rules.md        # 通长导轨与日字/目字线槽骨架规则
│   ├── wiring_standards.md      # 线径、线色、冷压端头与手册避坑参考
│   ├── ontology-creation-workflow.md  # 新建/修订元件本体标准作业程序
│   ├── verification.md          # 三维布尔求交与 QET 验收清单
│   └── prd_template.md          # 控制柜需求梳理模板
├── scripts/                     # 确定性求解、编译与审计脚本（Python + C++17）
│   ├── iec_symbols.py           # IEC 60617 矢量符号库（22 类器件全覆盖）
│   ├── auto_schematic.py        # 通用数据驱动多页原理图编译器
│   ├── schematic_engine.py      # ISO A3 多页矢量原理图与端子排图引擎
│   ├── topology_verifier.py     # 6 条形式化电气拓扑定律验算器
│   ├── panel_layout.py          # 底板 EMC 分区与非重叠坐标优化器
│   ├── pathfinder_engine.py     # C++17 多线程三维分层布线调用接口
│   ├── duct_pathfinder.cpp      # C++17 3D 槽内零折返路径规划内核
│   ├── terminations.py          # FreeCAD 3D 压接端头实体生成器
│   ├── check_wire_envelopes.py  # OCCT 实心线体真体积布尔求交验收
│   ├── craft_audit.py           # 7 项硬工艺审计门禁
│   ├── manufacturing_export.py  # 下料表 CSV、BOM 与 6 图层 CNC DXF 导出
│   └── test_*.py                # 全套回归与对抗故障注入单元测试
├── examples/cp01-plc-valve/     # 开箱即用的 CP-01 演示样机与测试夹具
└── docs/                        # 展示图集与 12 页技术白皮书 PDF
```

---

## 🤝 参与贡献与开源协议

欢迎通过 Issue 或 Pull Request 贡献更多工业器件本体 JSON（`library/components/`）、IEC 60617 符号或布线工艺规则。

- 本项目基于 **[MIT License](LICENSE)** 开源，可自由用于个人学习、科研与商业工程项目。
- 如果这套工具链对你的电气自动化设计有帮助，欢迎点一颗 ⭐ **Star**！
