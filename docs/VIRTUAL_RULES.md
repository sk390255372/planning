# 虚拟线规则（MW 版）

> 目标：把原图 `virtual=1` 的“选点和行驶路径”学成 MW 版可审计的推点规则；
> **不改 Forward Planner**，不把 virtual=1 的折线喂给规划器。

## 0. 两个阶段（黑盒）

1. **学习阶段**：只在 learning map（mw.qgz / mawan/LC.shp）上运行
   「路口规则」，读 virtual=1，把车道对学成 mawan_rules.gpkg。
2. **应用阶段**：在 mawan_replica / 生产地图上只读规则文件和当前 V0 车道，
   生成推点、做规则审计。**此时不打开、不读取 learning map 的 virtual=1。**

learning map 只在学习时需要；规则文件是唯一接口。两种落地方式：

- **方式 A（推荐）**：在 mw.qgz 里点「路口规则」导入，把生成的
  `mawan_out/mawan_rules.gpkg` 拷到 mawan_replica/生产工程的 `mawan_out/`；
  应用工程不配置 learning LC，也不需要打开 mw.qgz。
- **方式 B**：在应用工程里临时把 `mawan_virtual_lc` 指向 learning LC，点
  「路口规则」导入；导入完成后生成/审计不再读它，可以清空。

两种方式下「推点审计」和 hybrid/rules 生成都只读规则文件。

## 1. 为什么看 virtual=1

在 `mw.qgz` 里，LC 指向 `./mawan/LC.shp`：

- `virtual=0` 512 条：真正的可行驶车道；
- `virtual=1` 2113 条：虚拟连接路径，从一条 V0 的端点到另一条 V0 的端点。

原图用这些虚拟线表达“哪条 V0 车道的哪一端接到哪条 V0 车道的哪一端”。
它们经常由带折角的短段拼成；这些折角不需要学，Forward Planner 会自己规划
更平滑、能摆正的路线。我们只学：

- 车道对（src → dst）；
- 起点/终点的侧别（多数 E → S）；
- 每个源车道的目标集合、每个目标车道的来源集合。

不学：中间折线、精确终点偏移、贝位停靠点。V1 端点不靠近 BP；贝位仍由
BP + `first_bay` / `bay_index` / `lead` 规则决定。

## 2. 数据与模块

| 对象 | 位置 | 说明 |
|---|---|---|
| V1 提取 | `core/mawan_virtual.py` | 纯 Python；输出 `routes`、`stats`、`diagnostics` |
| 规则 | `core/mawan_rules.py` | scope/key/action/PARAMS；优先级与 manual 保护 |
| 侧车 | `mawan_out/mawan_rules.gpkg` | `virtual_routes` + `jct_rules`，只增不删 |
| 读写 | `qgisio/ruleio.py` | 建表、按 id upsert、备份、不删列 |
| 服务 | `services/mawan_virtual.py` | 推点审计、导入 V1 规则 |
| UI | MW 工具条「推点审计」「路口规则」 | 只读审计；导入规则后询问生成模式 |

`virtual_routes` 是证据；`jct_rules` 是活动规则。手动规则（`SOURCE=manual`）
永远优先，导入不会覆盖；取消的规则用 `ENABLED=0`，不删除。

## 3. 审计口径

### 3.1 学习审计（learning map，读 V1）

当前 MW 599 组 vs V1 直接路线（2026-11-18，truck）：

- V1 直接路线 1485 条，去重 1480 对；启用 1286 / 禁用 194；
- 端点侧别：E→S 1452、E→E 16、S→S 17；CLOSE 6；重复变体 5；
- 端点歧义 144；内部端点 65；无 V0 628；
- 当前 MW 支持 317 组、无 V1 支持 282 组、V1 未生成 1163 对；
- start 类 303 支持 / 249 无支持；bay 类 14 支持 / 33 无支持。

**无 V1 支持不等于自动判错**：V1 不含贝位；bay 组要单独看目标车道；
V1 也可能有备选/历史/异常。学习审计只给复核列表，不写 OK/BAD。

### 3.2 规则审计（应用地图，不读 V1）

导入后，在 mawan_replica 上「推点审计」只读 rules + 当前 V0：

- 规则 1552 条，启用 1337 / 禁用 215；可用 pair 规则 1336（含链式组合）；
- 当前 MW base 599 组：规则覆盖 283 / 无规则 316 / 规则未生成 1053；
- start 类覆盖 273；bay 类覆盖 10 / 无规则 37。

这个数字可以完全离线复现，不需要 learning map。

### 3.3 几何预筛（生成时）

规则是车道对，不等于约 18.3 m 的集卡一定能停/一定能转。生成前还有三道预筛：

- **目标车道过短**：目标 lane 长度 < `mawan_rule_min_target_m`（默认 5 m）
  视为 stub，跳过；当前 1337 条启用规则里有 **301** 条。
  典型：`C41>243` 的 243 只有 **0.98 m**，起点到目标只有 17.4 m、
  航向差 91°；Forward Planner 只能绕一个大回环来获得转弯空间。
- **短移动**：target-start 距离 < `mawan_rule_min_move_m`（默认 25 m）时，
  顺直入口把**起点沿 source 回退**、目标保持在 V1 端点；急转才把目标沿
  target 前导。
- **紧转角**：转角 > `mawan_rule_tight_turn_deg`（默认 60°）且
  起终点距离 < 2 × 转弯半径时，目标也沿 target 前导；当前生成分支为 0，
  多数已被短移动分支覆盖。

过滤后 rules 模式生成 **1030** 组（不是 1552）；hybrid 为 599 + 规则新增
**1446** 组。

### 3.4 V1 目标起点（goal.mode）

V1 规则带 `PARAMS.goal.mode=v1_target_start`：目标是 **target lane 起点**，
不是 target 上的第一个 bay。之前的生成器忽略了这个参数，只要 target 有 BP
就选 bay；`251/252/253>101` 于是都选到 `ASCTP.23C.11`（s=27.16 m，离大 FE
只有 1.8 m），3 组 Run 全部 code 5（223.8 s）。

现在按规则参数走 target 起点（101 的 294.93, 21.10），不再选 23C.11；
同样 3 组 probe **3/3 成功，46.1 s**。对应组键从 `#bay` 变成 `#start`。

目标起点朝向现在用前 5 m 弦方向，不再直接取第一段短折线。lane 217 首段
朝 -59.5°，但整条 lane 约 -71°；旧 END 位姿看起来是斜的。修正后
`208>217#start` 的 END 朝向为 -69.4°，与源道和 lane 整体方向一致。

### 3.5 短移动前导

V1 连接线经常只有几米：`M0022>3566...#start` 的起点到 target 起点
只有 **8.81 m**，横向偏 **3.73 m**，转角 8.57°。约 18.3 m 的集卡不可能在 8 m 内
完成变道并摆正；旧生成器直接把目标压在 target 起点，规划失败。

现在 target-start 规则如果 `distance < mawan_rule_min_move_m`（默认 25 m）：

- **顺直入口**（转角 ≤60°）：目标保持在 target 的 V1 起点，起点沿 source
  回退；`31fe→Y2031..Y2034` 回退 6.46 m，Y2032 probe **1/1 成功，0.1 s**；
- **急转/起点不够回退**：目标沿 target 前导 `mawan_rule_goal_lead_m`；
- target 本身太短、加前导也不够时，标记 `move_too_short` 并跳过。

31fe 的四条目标端点保持为 **Y2031/Y2032/Y2033/Y2034 的左边端点**，
不再把终点推到 LC 线中间。

### 3.6 V1 链式组合

`M0022` 在 V1 里没有直接到左边 M0011..M0016 的边，只有一条 **8.81 m**
的连接段到 `3566...`，再由 `3566...` 分出 6 条左转边。直接按边生成时，
`M0022>3566...#start` 被当成独立的“变道”推点；实际正常路线是
`M0022 -> 3566... -> M0011..M0016`。

现在导入时做一层链式组合：

- 短连接段 `M0022>3566...` 禁用，不再生成独立变道组；
- 组合出 `M0022>M0011..M0016` 六条左转规则并启用；
- `M0022>M0013` probe：**1/1 成功，0.2 s**，路径 88.5 m、转角 31.8°。

本次导入统计：连接段 **46**、组合 **72**、禁用中间段 **21**；规则总数
**1552**（启用 1337）。

### 3.7 显式收敛（Y2021–Y2024）

当前 mawan_replica 这个路口的三条右道是 **M0022、M0023、ca738...**，
它们在 `(543, 50)` 附近收敛；四条红色 V1 线从收敛点进入
**Y2021 / Y2022 / Y2023 / Y2024**。

V1 收敛点有一个端点不在 V0 车道上，所以自动提取只拿到了
`M0023>Y2021/Y2022`，漏了另外两条和另外两条右道；直接按边生成就会出现
“右道之间变道”。现在已加显式收敛规则：

- `M0022 / M0023 / ca738... -> Y2021..Y2024`，manual allow；
- 对这三个源到 `M0011..M0017` 的错误目标加 manual deny，
  以后重新导入 V1 也不会把它们放回来；
- 生成只剩 3×4=12 条收敛路线；rules 模式 **1022** 组；
- probe：M0022>Y2021、M0023>Y2023、ca738>Y2024 **3/3 成功，0.2 s**。

当前 replica 规则文件：**1565** 条（启用 1350）。

另一个同类例子：`31fe854f...` 从 `(400.8, -107.3)` 出发，四条目标 LC 的
最近端点是 **Y2031 / Y2032 / Y2033 / Y2034**（起点距离 28.9 / 19.5 /
19.6 / 23.1 m），不是 M0022/M0023/ca738。V1 链式曾错误组合到这三条右道；
现在加 manual allow 到四条 Y、manual deny 到 M 右道和 Y2034_3。Y2032/33/34
因距离 <25 m 把起点沿 31fe 回退 6.46 m、目标保持 Y 左边端点；四条逐组 probe 均成功。

### 3.8 U 型掉头走廊

`turn_deg > 150°` 的组，生成时不再用 start→end 直线做走廊：

- 学习/导入阶段把该 V1 路径存进 `virtual_routes.GUIDE_PATH`；
- 生成时 `_write_uturn_guides` 用这条路径替换该组旧走廊，quality=learned；
- guide 末尾会补到组终点，覆盖 25 m 前导；
- 当前 `B5022>Y2512#E>S` 的 GUIDE_PATH 长度约 1550 字符，是 125 m 环路。

Forward Planner 侧同时修了两处 U 型限制：

- `turn ≥150°` 不再套用紧位姿 ±30 m 搜索框（那会把 125 m 环路裁掉）；
- 掉头路径的 loop ratio 上限从 8.06 放宽到 **11.0**（12x 仍按 loop 拒绝）。

修正后 `B5022>Y2512#start`（目标 Y2512 起点 + 125 m V1 环路走廊）实测：
**1/1 成功，54.8 s，1 组由引导直接求出**。

## 4. 生成模式

`mawan_rule_mode`：

| 模式 | 行为 | 用途 |
|---|---|---|
| `legacy` | 当前几何生成，原样 | 对比/回退 |
| `hybrid` | legacy 基线 + 规则新增组 | 过渡；坏基线仍在 |
| `rules` | 只用启用规则生成 | 目标；不再生成无规则支持的组 |

hybrid/rules 的生成只读 jct_rules + 当前 V0 车道，不读 V1/learning map。
导入规则后会问一次 hybrid / rules；也可在工程配置里改 `mawan_rule_mode`。
`rules` 模式没有可用规则时会明确回退 `legacy`，不会静默空跑。

分批验证：`生成推点` 重置到第 1 批，只入队前 `mawan_group_limit` 组；
`下一批` 跳过已入队/已 Run 成功的组，继续下一批。批次游标按工程保存，
不会因为组队列被下一批替换而回到第 1 批。

## 5. 配置

| 键 | 默认 | 说明 |
|---|---|---|
| `mawan_rule_mode` | `rules` | legacy / hybrid / rules；没有规则时 rules 明确回退 legacy |
| `mawan_virtual_lc` | 空 | **仅学习导入用**的 V1 来源；空 = 工程 LC。应用阶段不读它 |
| `mawan_rules_path` | 空 | 空 = `<mawan_out>/mawan_rules.gpkg` |
| `mawan_virtual_join_m` | 1.0 | V1 端点与 V0 端点的容差 |
| `mawan_virtual_min_confidence` | 0.8 | 默认启用的置信度下限 |
| `mawan_virtual_chain_m` | 20.0 | 短于此时做一层 V1 链式组合 |
| `mawan_goal_mode` | `v1_target_start` | 预留键；当前生成以规则 `PARAMS.goal.mode` 为准，V1 规则用 target 起点 |
| `mawan_start_side` | `v1` | 预留：起点侧别 |
| `mawan_rule_min_target_m` | 5.0 | 目标 lane 短于此视为 stub，生成时跳过 |
| `mawan_rule_tight_turn_deg` | 60.0 | 紧转角阈值 |
| `mawan_rule_goal_lead_m` | 25.0 | 紧转角/短移动时沿 target 前导的距离 |
| `mawan_rule_min_move_m` | 25.0 | 短于此的顺直入口回退起点；急转才加目标前导 |

## 6. 已知边界

- 只做“两端都落在 V0 端点”的直接路线，再做一层短连接链式组合
  （A→B 短段 + B→C）；更深的链、闭环和 V1 内部端点仍未做，报告为
  `NO_V0` / `INTERIOR`。
- 共享路口有多个 V0 端点时，按 V1 首/末航向消歧；仍有 144 个歧义端点
  被降置信/禁用，需要复核。
- V1 端点不提供贝位；bay 目标仍由 BP 规则决定。
- V1 规则用 `goal.mode=v1_target_start`，目标压在 target 起点；不再自动选
  target 上的第一个 bay。只有显式 bay 规则/手动组才选 bay。
- target 起点离源端 <25 m 时，顺直入口回退起点、目标保持端点；急转才加
  target 前导；target 太短则跳过。
- 应用阶段不读 virtual=1；生成/规则审计只依赖 jct_rules + 当前 V0 车道。
- 不做 AI；不改 Forward Planner / `planner/` / `native/` / `services/plan.py`
  / Run / 输出 / 引导。

## 7. 测试

- `tests/test_mawan_virtual.py`：V1 提取、侧别、歧义、内部端点、diff。
- `tests/test_mawan_rules.py`：规则 schema、优先级、manual 保护、选择。
- `tests/test_ruleio.py`：侧车建表/upsert/备份/不删列。
- `tests/test_mawan_virtual_real.py`：真实 `mawan/LC` 的 1480 对与当前 599 组差异。
- `tests/test_mawan_virtual_service.py`：审计/导入/三种生成模式（legacy/hybrid/rules）。
