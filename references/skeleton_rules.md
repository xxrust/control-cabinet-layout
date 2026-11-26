# 背板骨架选型与平面审计契约

本文件明确骨架阶段的分工：**Agent 负责按能量流向与散热要求定骨架拓扑，脚本 `scripts/layout_audit.py` 负责背板平面净距、禁占框与导轨孔的确定性审计**。

---

## 1. Agent 骨架选型原则（工程决策）

- **能量流向与分区**：沿供能方向顺排 **进线口 → 主断路器 → 电源分配 → 开关电源 → 控制器/I/O → 执行驱动**。尽量用连续整轨、贯通长槽和相邻两排共用中间横槽，减少短槽短轨与切段。
- **典型拓扑起步**：
  - 宽 `≥ 480–500 mm` 双排柜：优先试整行横排、左右贯通竖干槽 + 上/中/下三条横槽的“日字形”骨架（横槽吃器件、竖槽走干道）。
  - 约 `400 × 400 mm` 紧凑单箱：可试左动力/右控制 + 中竖槽分区，电源散热受限时局部截短横槽并标注豁免。
- **横槽与竖槽接口**：横槽端面抵紧竖干线侧面，转角外边齐平封口；十字结保留一条贯通槽，其余两臂对称接入。
- **排距估算**：等高且居中排布时 `Row_Pitch = H_dev + 2*D_wire + W_duct`（器件包络高 + 两侧端接/弯线/散热最大净空 + 中间槽外宽）；异高排按 X 投影重合区逐段取最不利值。
- **型材与填充基准**：默认型材参数可参考 [duct_profiles.json](duct_profiles.json)（新槽轨务必先用 `scripts/scan_duct_profile.py` 实测 STEP 齿距、齿口上下限与槽内净腔）。最拥挤断面填充率 `Σ(π d_out² / 4) / A_clear` 新设计建议 `≤ 30–40%`、硬上限 `≤ 50–60%`。

---

## 2. 背板平面审计契约（`scripts/layout_audit.py`）

从技能目录运行 `python3 scripts/layout_audit.py layout.json`（退出码 `0` 通过、`1` 存在问题、`2` 输入无效），或调用 Python 接口 `audit_layout(spec)`。

### 输入格式（柜内正视坐标 `[xmin, ymin, xmax, ymax]`，单位 mm）

```json
{
  "cabinet": "NSYS3D4420P",
  "walls": [1, 1, 399, 399],
  "ducts": [
    {"id": "V-MID", "axis": "y", "box": [203, 40, 228, 360]},
    {"id": "DC-T", "axis": "x", "box": [228, 335, 355, 360]}
  ],
  "rails": [
    {"id": "CTRL", "box": [236, 232.5, 370, 267.5], "holes": [[246, 250], [360, 250]]}
  ],
  "devices": [
    {"id": "PLC1", "kind": "PLC", "rail": "CTRL", "box": [260, 201.5, 350, 295.2]}
  ]
}
```

### 字段与规则说明
- **位号与包络**：位号全局唯一；导轨器件须含端夹整体投影并用 `rail` 指向所属导轨（背板直装件填 `null`）。阀组给 `"kind": "YV"` 及启用气口侧 `active_sides`。
- **边界与禁占**：`walls` 为柜内净边界，`keepouts` 为附加禁占框 `{"id": ..., "box": [...]}`（仅特定型号如 `NSYS3D4420P` 自动附带四角螺柱禁占框）。
- **自定义净距与导轨孔**：顶层 `clearances` 按 `kind` 覆盖厂家散热/维护净空（如 `{"PLC": 35, "PS": {"left": 10, "right": 10, "top": 50, "bottom": 50}}`）；导轨可给 `slot_origin_x / slot_pitch / slot_range / slot_width`，脚本自动核查螺钉孔是否被器件遮挡螺丝刀通道。
- **散热断点豁免**：相向端面 `< 15 mm` 的悬空隙、无共同开口的近邻槽角及 `< 15 mm` 短槽尾均报错；为电源散热有意断开时须显式声明 `"vent_gaps": [{"ducts": ["D1", "D2"], "device": "PS1"}]`。
- **边界说明**：`layout_audit.py` 仅覆盖背板二维骨架；底板穿板布局由 `scripts/panel_layout.py` 保障，深度、拆盖、3D 实体干涉与工艺审计见 [verification.md](verification.md) 与 [craft_standards.md](craft_standards.md)。
