---
name: control-cabinet-layout
description: 在 FreeCAD 与 QElectroTech 中布置工业电控柜、修订元件本体与三维端口，通过显式工艺标签与确定性脚本完成安装、端接、分层布线与全套复核。
---

# 工业控制柜布局与配线 Skill

本 skill 严格区分 **Agent 工程决策** 与 **脚本确定性保障**：凡能由脚本数学求解或自动审计的事项，Agent 只负责提供结构化输入并执行脚本，绝不凭经验拍脑袋替代脚本校验；凡需结合需求、手册、现场常识做权衡的事项，由 Agent 显式决策并留存依据。

---

## 一、职责边界：Agent 决策 vs 脚本保障

| 阶段 | Agent 负责（工程决策与结构化输入） | 平台脚本负责（确定性求解、校验与审计） |
|---|---|---|
| **1. 需求与电气语义** | 读项目 `AGENTS.md` 与 PRD（缺项用 [prd_template.md](references/prd_template.md) 补齐）；选定线材/线色制式（[wiring_standards.md](references/wiring_standards.md)）；决定柜内外设备边界、穿板方式（航插 vs 多缆穿墙框）及外部同端成组 `field_device_group` | —（输出结构化 `wiring.csv`、`cabinet-manifest.json`、显式工艺标签） |
| **2. 三维资源与本体/原理图** | 若本地尚未配置用户素材库，先请用户指定素材库目录并交脚本持久化；**仅当脚本在执行目录与用户素材库均确认无资源后，才从网上查找下载厂家 STEP/IGES 与手册**；对照实测孔口、键位、针号、极性与散热要求修订 `library/components/*.json`（[ontology-creation-workflow.md](references/ontology-creation-workflow.md)）；**禁止把电气原理图画成单页矩形方框连线**，必须按 IEC 60617 符号、继电器线圈/触点分离与按功能分多页出图 | `scripts/asset_locator.py`（确定性按序检索三维资源：① 执行目录 `cwd` → ② 本地记录的用户素材库；持久化素材库路径 `set-library / add-library / list-libraries`）<br>`scripts/iec_symbols.py` + `scripts/auto_schematic.py` + `scripts/schematic_engine.py`（从任意 `manifest + wiring.csv` 自动编译 IEC 60617 多页 `.qet`、导出 ISO A3 矢量 SVG/PDF 与端子排图）<br>`scripts/ontology.py`（`export-elmt` 导 IEC 符号、`validate-qet` 查错电压/反极性/超线径、`audit` 查来源）<br>`scripts/build_ontology_inspector.py`（检查器核验） |
| **3. 骨架与底板排布** | 选定导轨排数、日字/目字线槽拓扑与能量流向（[skeleton_rules.md](references/skeleton_rules.md)）；提供底板穿板件真实包络与 `zone_domain / field_device_group` | `scripts/scan_duct_profile.py`（扫描原厂槽轨齿距与孔位）<br>`scripts/layout_audit.py`（背板平面净距、禁占框、轨孔审计）<br>`scripts/panel_layout.py`（底板穿板强弱电隔离、外部同端成组、零 X 遮挡精确优化） |
| **4. 压接端头与 3D 分层布线** | 指定显式例外（如定长成品线、整缆剥线点、需隔离的柜内分芯保护区）；**禁止手工微调散线坐标去“凑”无碰撞** | `scripts/terminations.py`（按本体生成 3D 压接端头与 `wire_entry`）<br>`scripts/craft_schema.py`（校验 EMC/L1–L3/束群标签，生成 `l3_trunk_reserve_obstacles` 与 `bundle_curtain_obstacles`）<br>`scripts/network_search.py` / `scripts/pathfinder_engine.py`（C++ 多线程 3D 布线，硬保障横槽优先、顺向统一、同组 Z 齐平与零穿透）<br>`scripts/capsule_check.py`（子件障碍提取 `extract_device_obstacles` 与胶囊几何核验） |
| **5. 确定性验收** | 解读脚本 FAIL 报告，定位是“骨架/选型问题”还是“显式输入缺失”，整改源头输入后重跑 | `scripts/topology_verifier.py`（6 项通用形式化拓扑定律证明：无电源直通短路、器件完整无少连线、交流必有空开割集、空开因果有效不可旁路/空转、受控负载双向可控性、PLC 直驱电流/功率与电源容量匹配）<br>`scripts/check_wire_envelopes.py`（重开模型全长绝缘实体 OCCT 布尔零干涉）<br>`scripts/check_qet_wires.py`（装配导出接线与 QET 逐线比对）<br>`scripts/craft_audit.py`（7 项硬工艺审计：底板隔离、零遮挡、同组齐平、零跨束编织、强弱电分层、横槽优先入槽、槽内零折返） |
| **6. 双图交付与制造包输出** | **必须亲自打开**干净合盖正面图、开槽正面图、显式工艺审查图、高密度端头特写图及 CNC 底板开孔图，按线号复核跨槽盖、槽外横移、槽内折返、孔间筋宽、漏线与标注清晰度；未通过自审严禁交付 | `scripts/render_craft_overlay.py`（在干净合盖正面图上叠加 EMC 分区色带、外部成组框、器件标签、粗缆标注与 7/7 工艺审计徽章）<br>`scripts/manufacturing_export.py`（输出车间下料与端接表 CSV、器件与辅材 BOM CSV、2D CNC 底板开孔 DXF/SVG 及筋宽审计） |

---

## 二、标准执行顺序（6 步闭环）

1. **定需求与显式语义**：读 `AGENTS.md` + PRD，锁定器件型号、柜内外边界、线材制式及每条回路的显式工艺标签（`emc_class`、`z_layer_band`、`bundle_group`、`field_device_group`）。
2. **检三维资源、核本体与 QET**：先跑 `scripts/asset_locator.py find <型号>` 按序检索 **执行目录 → 用户素材库**（未配置素材库时先询问用户并用 `set-library` 本地记录）；确认本地无资源（`needs_web_search: true`）后再上网搜集官方 STEP/手册。按 [ontology-creation-workflow.md](references/ontology-creation-workflow.md) 建/改本体，跑通 `ontology.py export-elmt` 与 `ontology.py validate-qet`。
3. **定骨架并锁底板**：按 [skeleton_rules.md](references/skeleton_rules.md) 定背板骨架并跑 `layout_audit.py`；底板穿板口统一由 `panel_layout.py` 求解非重叠坐标。
4. **分阶段 3D 自动布线**：严格按 [craft_standards.md](references/craft_standards.md) 的分阶段管线执行（`L1` 强电锁底并预留干槽上层 `L3` → 生成束面禁穿幕墙 → `L3` 护套粗缆联合打包 → `L2` 中层散线由 `network_search.py` / `pathfinder_engine.py` 并行求解），模型中心线长与试装下料余量分开记录。
5. **跑齐脚本验收**：重开保存后的 FreeCAD 装配，跑通 `check_wire_envelopes.py`（0 干涉）、`check_qet_wires.py`（0 错漏）、`craft_audit.py`（7/7 PASS）及机械散热/槽满率复核，详见 [verification.md](references/verification.md)。
6. **双图输出与目视终审**：导出干净合盖正面图、由 `render_craft_overlay.py` 生成工艺审查图，并输出高密度端头局部特写图；Agent 打开图片逐项自审无异常后交付用户。

---

## 三、标准脚本入口与参考文档索引

- **仅调用上表列出的 13 个标准入口脚本**（`scripts/` 中其余模块如 `autoroute.py`、`harness_pack.py`、`harness_search.py`、`lateral_access.py`、`front_approach.py`、`duct_pathfinder.cpp` 等均为求解器内部子模块或历史兼容层，无需直接拼装）。
- **按需查阅参考文档**（不必全量预读）：
  - 建/改元件本体与端口 → [references/ontology-creation-workflow.md](references/ontology-creation-workflow.md)
  - 新项目缺项梳理 → [references/prd_template.md](references/prd_template.md)
  - 线色、线径、端头与厂家避坑 → [references/wiring_standards.md](references/wiring_standards.md)
  - 背板骨架选型与 `layout_audit.py` 输入格式 → [references/skeleton_rules.md](references/skeleton_rules.md)
  - 显式标签、底板优化、分阶段布线与 6 项工艺审计 → [references/craft_standards.md](references/craft_standards.md)
  - 实体复核、QET 核对与验收报告写法 → [references/verification.md](references/verification.md)
