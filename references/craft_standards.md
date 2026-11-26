# 分层配盘、底板穿板与理线工艺标准

本文档定义平台化的电控柜配线工艺契约：**Agent 负责填入显式语义标签与工程边界，脚本负责数学求解、几何约束与 6 项自动审计**。

---

## 1. 显式工艺标签契约（Agent 提供 → `scripts/craft_schema.py` 校验）

每条回路与穿板件须通过显式标签声明电气与工艺属性（缺失项由 `infer_wire_craft()` 按电压域和线径兜底，但关键强电束与外部同端组应显式给出）：

| 字段 | 枚举 / 格式 | Agent 决策依据 | 脚本消费点 |
|---|---|---|---|
| `emc_class` | `E0_PE` / `E1_POWER` / `E2_CONTROL` / `E3_SENSITIVE` | 按原理图电压域与抗扰等级定（PE/FG、AC 及电机动力、DC24V 控制、网线/差分/模拟量/探头缆） | `panel_layout.py` 分区隔离、`craft_audit.py` 强弱电交叉检查 |
| `z_layer_band` | `L1_BOTTOM_BACKPLATE`<br>`L2_MID_CONTROL`<br>`L3_FRONT_CABLE` | `L1`：PE 与 AC 强电贴背板底层；`L2`：DC 24V 与控制散线中层；`L3`：成品排线、网线、护套整缆独立靠门外层 | `craft_schema.LAYER_PREFERRED_COMB_H`（槽内基准高度 `28.36 / 33.98 / 39.60 mm`，与 PathFinder `LEVELS` 格点对齐） |
| `form_factor` | `LOOSE_CORE` / `PREFABRICATED_HARNESS` / `JACKETED_CABLE` / `SHIELDED_PAIR` | 按实际物理线材形态定（散线、预制排线、护套整缆、屏蔽双绞） | 分阶段管线归类、`craft_audit.py` 豁免判定 |
| `bundle_group` | 字符串（如 `J_AC_MAIN_IN`） | 同一穿板连接器或同回路多芯散线归同组 | `bundle_curtain_obstacles()` 幕墙生成、`bundle_coplanarity` 与 `no_weaving` 审计 |
| `field_device_group` | 字符串（如 `MINI_PC`） | 柜外连至同一台外部设备的接口打同组标签 | `panel_layout.py` 保持物理相邻、`render_craft_overlay.py` 绘外部成组框 |

---

## 2. 底板穿板布局规则（Agent 给清单 → `scripts/panel_layout.py` 精确求解）

Agent 提供各穿板件的真实包络宽度（含法兰/防尘盖/扳手净距）、内部目标加权 X、`zone_domain` 与 `field_device_group`，由 `optimize_panel_layout(ports, x_min, x_max)` 自动求解非重叠 X 坐标并保证四条硬约束：

1. **强电单端独立**：`E1_POWER` 主进线口固定在单端（默认最左），与最近竖槽之间禁止插入 `E2/E3` 接口。
2. **外部同端成组**：同一 `field_device_group` 作为原子块保持物理相邻，便于柜外单束理线。
3. **零 X 遮挡**：标记 `forbid_x_overlap=True` 的穿板件 X 投影严格不重叠。
4. **加权顺排降交叉**：在满足上述硬约束前提下，用 PAVA + 精确块序搜索最小化底槽横移与交叉。

---

## 3. 分阶段 3D 求解管线（由求解脚本执行，禁止手调坐标凑数）

为同时保证“强电贴背板底层、粗缆在独立外层、零编织”与“大弯径粗缆高成功率打包”：

1. **Phase 0（底板坐标锁定）**：运行 `panel_layout.py` 输出穿板口坐标，写入 `工艺标签.json`。
2. **Phase 1（L1 强电先布锁底）**：固定定长成品排线与电源护套主缆（如 `C01/C06`）后，调用 `craft_schema.l3_trunk_reserve_obstacles()` 临时封堵干槽上层 `L3` 走廊，优先布设主强电进线束，确保强电真正贴背板底层（`z ≤ 16 mm`）且同束齐平入槽。
3. **Phase 2（生成束面禁穿幕墙）**：调用 `craft_schema.bundle_curtain_obstacles()` 在已布强电束相邻槽外引线之间生成刚性幕墙胶囊，物理封堵束间缝隙。
4. **Phase 3（L3 外层粗缆联合打包）**：撤除干槽上层预留，在 `L1` 实体 + 幕墙 + 槽内分芯保护区已锁定的空间中对粗护套缆做精确联合打包（MRV-CSP 优先，正面插头优先选横槽入槽）。
5. **Phase 4（L2 中层散线并行求解）**：由 `network_search.py` / `pathfinder_engine.py` 并行布设所有中层控制/信号散线；求解器内置横槽优先（朝上/朝下端子禁绕竖槽）、侧出线顺向统一及单侧 Z 层带锁定。
6. **Phase 5（6 项工艺审计 + 双图交付）**：运行 `craft_audit.py` 输出 `工艺审查.json`，并由 `render_craft_overlay.py` 在干净合盖正面图旁自动生成带显式标识的 `工艺审查图.png`。

---

## 4. 七项自动化工艺审计（`scripts/craft_audit.py` 强制验收）

| # | 审计项 | 确定性判定标准 | 豁免边界 |
|---|---|---|---|
| 1 | `panel_zone_isolation` | `E1_POWER` 穿板口与最近竖槽之间零 `E2/E3` 接口插入 | — |
| 2 | `panel_x_shadow` | 所有 `forbid_x_overlap=True` 穿板件 X 投影重叠 ≤ `0.5 mm` | — |
| 3 | `bundle_coplanarity` | 同 `bundle_group` 散线在穿板口入槽处 Z 极差 ≤ `3.0 mm`（1 个梳齿 Z 步距 `2.81 mm`；多排圆插按 `ceil(n/teeth)` 行数放宽） | 仅针对 `LOOSE_CORE`（护套缆按实际穿板孔 Z 定位） |
| 4 | `no_weaving` | 任意外部线缆不得在同一束组多根槽外引线之间交替前后穿插（`dz` 正负交替） | 同一 `J_*` 连接器内部同口分芯不计外部侵入 |
| 5 | `power_signal_exterior_cross` | `E3_SENSITIVE` 与 `E1_POWER` 在槽外交叉时不得违背 Z 层单调性且 Z 净距 ≥ `15 mm` | — |
| 6 | `horizontal_duct_priority` | **横槽吃器件、竖槽走干道**：朝上/朝下（`dir=±Y`）面对横槽可达的散线端子及正面插头粗缆（`dir=±Z`），必须进入横向线槽（`axis == 0`），禁止槽外侧拐进左右竖槽；侧向端子（`dir=±X`）须沿物理朝向统一入槽 | 底板多缆穿墙密封件（如 `J_SPLIT`）大弯径粗缆顺竖槽开口直落豁免 |
| 7 | `no_duct_hairpin` | **槽内单向顺行、零发卡弯**：每根线在任意单条线槽的连续区段内，轴向折返回退行程 ≤ `25 mm`（`duct_pathfinder.cpp` 通过高罚折返 + Phase 3b 零折返展开 + 多 seed 择优保障） | — |
