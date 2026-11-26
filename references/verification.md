# 建模、验收与目视终审规范

本文件界定建模验收阶段中 **脚本自动化硬检** 与 **Agent 工程/目视终审** 的各自职责，确保结论可追溯、零遗漏。

---

## 1. 脚本自动化硬检流水线（一票否决项）

| 阶段 | 标准入口脚本 | 强制输入 / 要求 | 必须产出的 PASS 凭据 |
|---|---|---|---|
| **本体与原理图** | `scripts/ontology.py validate-qet` | `library/components/*.json`、`cabinet-manifest.json`、QET 图纸 | 0 错电压、0 反极性、0 超线径、0 错端头 |
| **型材与压接端头** | `scripts/scan_duct_profile.py`<br>`scripts/brep_cache.py`<br>`scripts/terminations.py` | 原厂 STEP 型材、本体 `recommended_termination` | 实测齿距/孔位基准；真实 3D 压接端头（Y/R/管型/原厂插头）及 `wire_entry`、`terminations.csv` |
| **背板与底板布局** | `scripts/layout_audit.py`<br>`scripts/panel_layout.py` | 含端夹的真实器件包络、穿板件包络与 `zone_domain / field_device_group` | 背板净距/轨孔/禁占框 PASS；底板零 X 遮挡、强电隔离、同端成组 |
| **3D 分层布线与胶囊复核** | `scripts/network_search.py`（或 `scripts/pathfinder_engine.py`）<br>`scripts/capsule_check.py` | 组合端子排须用 `extract_device_obstacles()` 按子件拆盒，禁止单盒假障碍；全柜统一背板高度与弯曲半径 | 100% 应布线缆落地，胶囊检查 0 穿壁、0 碰撞，保存中心线长与最密断面槽满率 |
| **实体布尔零干涉** | `scripts/check_wire_envelopes.py` | **重开保存后的 `.FCStd` 文件**，线槽盖按合盖状态参与计算，全长绝缘外径实体（拒绝裸边/中心线） | `passed: true`、`intersections: []`、`errors: []`、`invalid_wires: []` |
| **QET 逐线比对** | `scripts/check_qet_wires.py drawing.qet placed-wires.csv` | 从**保存后装配的连线端点**导出 CSV（禁止从原理图二次转抄） | 0 缺线、0 多线、0 重号、0 错端、0 过期标记冲突 |
| **七项工艺审计** | `scripts/craft_audit.py` | 路线、`工艺标签.json`、线槽与底板布局 | **7/7 PASS**（底板隔离、零遮挡、同组齐平、零编织、强弱电分层、横槽优先入槽、槽内零折返） |
| **显式工艺图渲染** | `scripts/render_craft_overlay.py` | 干净合盖正面图 + `camera_meta.json` + `工艺审查.json`（用 FreeCAD 内置 Python / PySide6 运行） | 自动生成 `工艺审查图.png`，标注与徽章清晰无重叠 |

---

## 2. Agent 工程与目视终审清单（脚本无法替代的人工判断）

脚本全绿后，Agent 仍须完成以下复核并在报告中区分 **实测 / 估算 / 待核**，不可越过：

1. **打开并逐线审查双正视图**（`整柜合盖正面.png` 与 `工艺审查图.png`）**及高密度端头局部特写图**：
   - 核对合盖状态下是否存在跨槽盖、槽外长横移、异常折返、多余探出尾段或标注压字；
   - 核对端头特写图中金属舌片/铜管确实落入真实螺钉压片或接线孔，无悬空、无错位；
   - 发现明显工程瑕疵时将该版标为待整改，先修源头再复算，严禁把未通过自审的图交给用户。
2. **动态维护与装配行程复核**：
   - 核对槽盖从扣合到取下的完整拆盖路径（尤其是槽盖上方跨越的粗缆/排线）；
   - 核对闭门净距（最高器件、插头与弯线深度）、螺丝刀通道、插头插拔空间及最小弯管/弯线空间。
3. **资料边界与电气忠实度**：
   - `0 V`、`PE`、`FG` 严格按原图独立追踪，仅在图纸明确位置连接；不擅自增删继电器、跨接线或支路；
   - STEP、产品图与型号表存在尺寸差异时保留差异记录并以保守包络评估，加工级尺寸必须给出订货号手册依据；
   - 模型中心线长与现场试装下料余量分开记录；未建实体或柜外边界段如实标注“待核 / 已核至柜壁”，不得用“相切零距离”或“扫掠颜色”冒充已证电气连接。
