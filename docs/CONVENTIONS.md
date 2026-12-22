# 字段约定

所有图层字段都从这里来：`core/convention.py`。改名字只改那一处，
`tests/test_style.py` 会挡住其它地方再写一遍字面量。

坐标系一律**本地米制**。规划器的容差、车辆尺寸、垫圆半径都是米，
所以经纬度会被拒绝（不是警告）。

---

## 采集点（车道线连接器的输入）

| 字段 | 类型 | 含义 |
|---|---|---|
| `NODE_ID` | TEXT 32 | 本点编号，唯一 |
| `CHILD_ID` | TEXT 254 | 本点流向哪些点，分号分隔 |
| `PARENT_ID` | TEXT 254 | 哪些点流进本点 |
| `LANE_NAME` | TEXT 64 | 车道码，可留空（生成时按链首点填） |
| `KIND` | TEXT 32 | 自由备注（肩、路口…） |

只填 `CHILD_ID` 或只填 `PARENT_ID` 都能连出来：图是两边的并集。

## 车道（车道线连接器的输出）

| 字段 | 类型 | 含义 |
|---|---|---|
| `LANE_ID` | TEXT 32 | 流水号 `L001`，**不是**人认的编号 |
| `LANE_NAME` | TEXT 64 | 人认的编号，`R1` / `T3`。**规划器就用它当主键** |
| `FROM_NODE` | TEXT 32 | 链首点 |
| `TO_NODE` | TEXT 32 | 链尾点 |
| `N_NODES` | INT | 链上点数 |
| `LEN_M` | DOUBLE | 长度（米） |
| `CLOSED` | INT | 1 = 闭环 |
| `NODE_LIST` | TEXT 254 | 节点序列（截断） |

**为什么有两个编号。** 连接器写出的 `LANE_ID` 是流水号（`L001`），对人没有意义；
可读的编号在 `LANE_NAME`。约定用 `LANE_NAME`，并且**刻意不叫 `LANE_CODE`**——
如果和连接器的 `LANE_ID` 撞名，所有引用会静默指向错误的列。

## 连接表 `lane_links`

**独立表**（GPKG 表或 `.dbf`），不是车道层的一部分——重新生成车道线不该
动到你填的东西。

| 字段 | 类型 | 谁填 |
|---|---|---|
| `LANE_CODE` | TEXT 32 | 自动（从 `LANE_NAME`） |
| `DIR` | TEXT 1 | 人：`F` = 沿线的数字化方向，`R` = 反向 |
| `OUT_IDS` | TEXT 254 | **人**：这条线能进哪些线，如 `R1;R2` |
| `NOTE` | TEXT 128 | 人：备注 |

`IN_IDS` 不存在于表里：它是 `OUT_IDS` 的反向，`bay_core.merge_lanes` 每次算出来。
这样两边永远不会不一致——那是最容易犯也最不容易发现的错。

## 贝位（点）

| 字段 | 类型 | 含义 |
|---|---|---|
| `ROW` | TEXT 32 | 排号，如 `YC.A` |
| `SEQ` | INT | 排内序号，**按行驶方向**编，1 就是头贝位 |
| `HEADING` | DOUBLE | 停靠朝向，**弧度** |
| `LANE_CODE` | TEXT 32 | 服务这条排的车道 |

`SEQ` 按行驶方向而不是数字化方向：`DIR=R` 的车道上这两者相反，而头贝位是
车到了之后遇到的第一个点。

`BAY_ROW` 不在车道层上手填，它从贝位层反推。

## 输出（规划路径）

| 字段 | 类型 | 含义 |
|---|---|---|
| `GROUP_NO` | INT | 组号，upsert 的键 |
| `PATH_ID` | INT | 路径号，递增不复用 |
| `RUN_ID` | TEXT 32 | 这次 Run 的标识 |
| `SRC_OID` | INT | 查询号 |
| `PAIR_KEY` | TEXT 64 | 机动键，如 `T1>R1#head` |
| `STATUS` | INT | `code`，见 [USAGE.md](USAGE.md) |
| `COST` | DOUBLE | 规划器自己的代价单位，**不是米** |
| `LEN_M` | DOUBLE | 路径长度（米） |
| `POINTS` | INT | 顶点数 |
| `NODES` | INT | 展开节点数（诊断用） |
| `ANYTIME` | INT | 1 = anytime 预算结束了搜索 |

## 扫掠

`<输出名>_vehicle_sweep` / `..._trailer_sweep`，`MULTIPOLYGON`：
每条路径一个要素，每个采样帧一个环。

| 字段 | 类型 |
|---|---|
| `GROUP_NO` | INT |
| `QUERY_ID` | INT |

必须是 MULTIPOLYGON：声明成 POLYGON 时 GDAL 只保留第一个环，扫掠图会变成
"一个长方形"。

## 约束层 `constraint`

外环圆角化之后的 FE。只有一列：

| 字段 | 值 | 含义 |
|---|---|---|
| `SOURCE` | `constraint` | 圆角化的外环（`disc` 样式下是 `fe` / `cushion` 两种） |

标识这一列是为了让工具能认出"这张 FE 已经是约束层"，从而拒绝在圆角上再圆角。

## 走廊 `guide_lines`

`<输出名>_guide_lines.gpkg`

| 字段 | 类型 | 含义 |
|---|---|---|
| `GROUP_NO` | INT | 对应哪一组 |
| `PAIR_KEY` | TEXT 64 | 机动键，优先用它匹配 |
| `QUALITY` | TEXT 16 | `authored` / `good` / `learned` / `weak` |
| `MAX_LEN_M` | DOUBLE | 路径长度预算，0 = 不设门 |
| `POINTS` | INT | 顶点数 |

## 组队列（JSON，不是图层）

一个工程一个文件，`<profile>\port_planner\ledgers\groups_<hash>.json`：

```json
{"schema": 2,
 "job": ["<工程 .qgz 的绝对路径>"],
 "groups": [{"group_no": 1,
             "start": [x, y, phi], "end": [x, y, phi],
             "trailer_phi": null,
             "written": false, "ever_written": false,
             "bay": "T1>R1#head",
             "src_map": "<md5(工程路径)[:10]>",
             "src_map_path": "...qgz"}]}
```

三个键的语义不能混：

* `written` —— 已经写进输出图层了，下次 Run 不再规划；
* `ever_written` —— 曾经写过。重画**不清**它：清了之后下一次 Run 会把它当新组、
  重新编号，于是同一个机动写出第二行（这是"7 个机动 13 行"的成因）；
* `src_map` —— 这套位姿是给哪个工程算的。别的工程的组会被拒绝，因为坐标本身
  分不出两个堆场。

## MW 虚拟线规则侧车（mawan_rules.gpkg）

MW 版的 V1 学习不往 LC/BP/FE 加字段，规则和证据放在独立 GeoPackage：

- virtual_routes：V1 直接路线证据（ROUTE_ID、SRC、DST、SRC_SIDE、DST_SIDE、
  V1_IDS、STATUS、PATH_LEN、MAX_TURN、CONFIDENCE、ENABLED、NOTE）。
- jct_rules：活动规则（RULE_ID、SCOPE、KEY、ACTION、PARAMS、PRIORITY、
  ENABLED、SOURCE、CONFIDENCE、EVIDENCE、NOTE、CREATED）。
- PARAMS 是 JSON，后续加规则类型不改表结构。
- 写入只按 RULE_ID/ROUTE_ID upsert；禁用用 ENABLED=0；不删除、不重建列。
- 推点层追加 RULE_ID、RULE_SRC、VIRTUAL 三列；原字段不动。
- 详细口径见 VIRTUAL_RULES.md。
