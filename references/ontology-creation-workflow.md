# 本体坐标、端口和检查器

## 三维资源查找顺序（`scripts/asset_locator.py`）

检测或补齐元件 STEP / IGES 模型时，严格执行三级顺序，不得跳过本地检索直接上网：

1. **优先检索当前执行目录（`cwd`）**：运行 `python3 scripts/asset_locator.py find <型号或关键词>`，脚本自动优先扫描当前项目工作目录。
2. **其次检索本地记录的用户素材库**：若未在执行目录命中，脚本自动继续检索 `~/.config/control-cabinet-layout/asset_library.json` 中记录的用户素材库。
   - 若返回 `needs_user_library_config: true`（本地尚未记录素材库），Agent 须先向用户确认本地素材库目录，并运行 `python3 scripts/asset_locator.py set-library <路径>`（或 `add-library`）写入本地持久化记录后再次检索。
3. **确认本地无资源后再联网查找**：仅当 `asset_locator.py find` 返回 `status: "NOT_FOUND"` 且 `needs_web_search: true`（执行目录与已配置的用户素材库均无该模型）时，Agent 才从厂家官网或权威资料库检索下载三维资源，并保存至用户素材库或当前项目目录。

`ontology.py` 与 `build_ontology_inspector.py` 已内置同一优先级解析器（`--asset-root` / `CABINET_ASSET_ROOT` 仍可按需显式覆盖）。

## 坐标与来源

本体 JSON 是 QET、FreeCAD 和检查器的共同输入。保留原厂 STEP 或 IGES、订货号、文件哈希、手册版本和页码；替代型号、按图重建和简化缺件分别注明。

以导轨、安装孔或法兰确定姿态。X 沿轨，Y 向上，Z 从背板向前。显式 `local_rotation_matrix` 先旋转，`local_offset_mm` 再平移。尺寸取刚体变换后的修剪实体，局部外框 XY 居中，Z 从 0 起。穿板面另记法兰相对 Z，原厂电缆、盖板或附件可能影响整件外框。

## 定位与配合

- 框型端子沿夹持腔找进线孔，区分螺丝刀孔；螺钉压片量螺柱、垫片和进线侧。记录内侧接触或简化终止参考、实际喉口和端头护套尾部。注明 STEP 中封底、无压片或无触片的情况。
- 成品插头从插合面看键位和 Pin 1，核对针数、性别、厂家线束及针序。一个插壳下的电气针位共用壳体中心与插拔轴。原厂总成已装可拆插头时，保留裸机及板端座，按选定成品线单独装入线端模型。分别记录插拔轴、护套出口和柔性线段的示例姿态。预制引线记录整束出口；穿墙框记录通孔与所选嵌件。
- 配对件从 `library/terminations.json` 选。M3/M3.5 螺钉按压紧结构选 Y/R，接地螺钉用 R；框型端子按厂家条件选管型端头。逐段检查出线中心线，并分别求端头、护套或电缆与壳体的实体交集。包围盒用于粗筛。悬空引线也能零碰撞，孔位依据要能独立复查。
- 手册引脚、设备 STEP 与配对件资料冲突时，记录冲突及影响的端口。模型仅表示端口或共享线束时，保持该粒度。把未实测的插深、护套长度、工程转折点与实测孔口分开。

## 发布

从技能根运行 `python3 scripts/ontology.py audit` 和 `python3 scripts/build_ontology_inspector.py --check --component <id>`。前者核对来源及基本路径规则，后者读取 STEP 并检查归档路径。二者都不能单独证明线进入了正确孔口。

更新 FreeCAD 预览 `scripts/render_ontology_previews.FCMacro`，再运行 `python3 scripts/build_ontology_inspector.py`。打开 `library/inspector/index.html` 复核配对件、法向和端子表，深孔用剖面，有疑问的针号保留待核原因。
