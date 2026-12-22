# 推点仿真闭环（第一步：不用大模型）

目标：把插件生成的推点 / 候选路径放到 WH 平板车仿真平台（Gazebo IGV）里实跑，再用
QGIS 扫掠图 + 指标表看“路径和推点好不好”。这一版不含 LLM、不改 Forward Planner 主输出，
新增的都是旁路工具和两个纯 Python 服务模块。

```
插件（Windows / QGIS Python）                      仿真机（Linux / ROS2 Foxy）
────────────────────────────────────             ─────────────────────────────────
export_sim_jobs.py                                sim_run_bundle.py
  LC/BP/FE + flatbed profile                        ↓ 每条候选：
  → 基线推点（同「生成推点」）                        1. /sim/reset_pose 复位到起点
  → 动作网格候选（base/start_back/                 2. 记录 CSV（同 record_loop 格式）
     goal_fwd/next_bay）                           3. 发布 /cloud_path_task 路径
  → Forward Planner 规划（同 Run）                  4. 等完成 / 超时 → 停车
  → sim_bundle.json  ────────── 拷过去 ─────────→   → sim_results.json + traj_*.csv
                                                                    │ 拷回来
import_sim_results.py  ←──────────────────────────────────────────┘
  → sim_push_review.gpkg（plan_path / sim_path / sim_sweep）
  → compare.csv（插件 code、仿真结果、跟踪误差、最小净距、人工判定留空）
```

## 0. 已核对的接口事实

- 仿真平台目录：`C:\Users\39025\Downloads\dvpn-hxzj-wh\仿真`（本机副本；真机路径
  `/home/llz/workspace/simulate` + `/home/llz/workspace/IGV/dvpn-sanyos-portkit202406`）。
- 仿真的项目 `mawan` 是 **平板车 IGV**（`igv_vehicle_param`：15.30 × 2.95 m、等效轴距
  4.25、全八 R 7.99、蟹行 ±28°、位姿原点在车身中心）。插件里对应车型是
  `vehicle_profile = flatbed`（数值一致），所以导出必须用 `--profile flatbed`。
- 坐标：仿真 `simulate/map/mawan` 与插件 `mawan/*.shp` 同一坐标系（LC 外包一致：
  x -1519..684，y -743..173），单位 m，无投影偏移。
- 驱动方式：仿真由 `/cloud_path_task`（`CloudPathTask`）参考线驱动，点上的
  `x/y/theta/hgd/travel_mode/trajectory_type/advised_speed/curvature/width/lane_id...`
  字段口径取自仿真自己的 `map_route_planner.py` / `publish_scenario.py`：
  - 圆弧段：`theta = hgd = 车头航向`，`travel_mode=0 (HALF)`，`trajectory_type=5`；
  - 蟹行段：`hgd = 车身航向`，`theta = 行驶方向`（蟹行段首尾点回到车身航向），
    `travel_mode=2 (CRAB)`，`trajectory_type=3 (OBLIQUE)`；
  - 插件 Forward Planner 对平板车只规划前进，`reverse=0`、`is_reverse=False`。
- 仿真的 `map/<project>/LC.json`（画面道路、起点选择、RViz 路由用）当前副本是**旧版**
  `mawan`：441 条 virtual=0 + 2095 条 virtual=1，和插件当前 `mawan`（512 + 2113）只重叠
  约 350 条；`tools/shp2mapjson.py` 可以从插件地图重新生成同格式的 7 个 JSON（已生成在
  `mawan_out/sim_map/mawan/`，2625 LC / 4588 BP / 52 FE / 201 OB / 1871 bridge，
  与仿真旧文件的属性键一致；只有 `status`/`travelMode` 键顺序不同，不影响读取）。
- WH 规划模块自己的地图是另一份（`config/<project>/map_files/map/LC.json`，格式多
  `lLaneID/rLaneID/...` 关系字段）。规划只用路径点的 `lane_id` 查本车道宽度和左右邻接，
  查不到或 `virtual=1` 时退回默认横向边界；路径几何仍以 `/cloud_path_task` 的点为准。
  因此插件车道 ID 在仿真里查不到是安全的，不会影响循迹。
- 仿真世界里的可探测障碍只有 `OB.json` 多边形围墙（`gen_world.py` 不读 `FE.json`），
  所以仿真本身不管电子围栏 FE；FE 是否贴边由 QGIS 扫掠 + `min_clearance_m` 数值判定。
- 仿真原生的 `record_loop.py` 记录列：`t,kind,a,b,c,d,e`（`loc` 行含 x/y/yaw/横向误差/
  航向误差；`plan` 行含 task_status/lat_error/distance2target/vehicle_status）。
  `sim_run_bundle.py` 写同格式 CSV，`analyze_loop.py` 也能直接分析单条。

## 1. 插件侧导出（已完成，可重复跑）

```bat
cd /d d:\地图插件开发
_scratch_push\run_qgis.bat qgis\port_planner\tools\sim_loop\export_sim_jobs.py ^
    --map-dir mawan --sim-map mawan_out\sim_map\mawan ^
    --profile flatbed --limit 20 --out mawan_out\sim_loop
```

说明：
- 注意 cmd 会把命令行里的中文参数按 GBK 解释，**参数尽量用相对路径**（脚本内部再
  `abspath`）；从 `d:\地图插件开发` 目录下运行即可。
- 基线推点用与「生成推点」同一个 `core.mawan.generate_groups`（`limit=20` 即队列顺序
  前 20 组）；候选由 `services/push_candidates.py` 生成：
  `base / start_back+2 / start_back+4 / goal_fwd+10 / next_bay`（“换 bay”）。
  无法生成的动作（例如目标线没有 bay 时的 `next_bay`、没有回退余量）会被跳过并列在
  日志里，不会被强行夹到别的位姿。
- 规划走 `services/plan.plan_groups`（与 Run 同一个入口：含 FE 吸附、平板车“终点在车后”
  快速判定、成环拒收 code 7）。结果写入 `mawan_out/sim_loop/sim_bundle.json`。
- 默认动作网格的 20 组（top y 分带）恰好都是 `#start`（目标线无 bay），所以 `next_bay`
  全部跳过；要试换 bay 用 `--kind bay --limit 10 --out mawan_out\sim_loop_bay`。
- 本次生成：20 组 → 80 个候选，80/80 规划成功，规划用时约 5 s；bundle 带地图指纹
  （`sim_map` 7 个 JSON 的 sha256）和车型参数。

`sim_bundle.json` 每个 job 的关键字段：
`job_id`（`组键|动作`）、`group_key`、`action`、`start_pose`/`goal_pose`、
`plugin`（`code/expanded/length_m/crab_m/crab_n/stops_n/metrics{len_m,straight_m,ratio,...}`）、
`path`（插件规划路径 `[x,y,heading]`）、`cloud_task`（CloudPathTask JSON，`path_id`
从 1 递增；规划失败的 job 为 null）。

## 2. 仿真机准备（一次性）

1. **同步地图**（把旧的 `map/mawan` 换成与插件同一版）：
   ```bash
   # Windows: 把 mawan_out\sim_map\mawan\*.json 拷到仿真机
   cp mawan/*.json $SIM/map/mawan/
   ```
   仿真启动脚本检测到地图比世界新会自动重建 `gazebo/<project>`；
   投影/坐标未变，不需要改 config。
2. **位姿复位补丁**（批量验证必需）：`vehicle_state_sim.py` 原来没有瞬移能力，每条
   候选路径都要从自己的起点出发，所以加了 `/sim/reset_pose` 订阅
   （`geometry_msgs/PoseStamped`：`position.x/y` + 四元数 `z/w` 表示航向；收到后清速度、
   轮角、档位并发布一次定位/底盘/模型位姿）。补丁文件：
   `tools/sim_loop/patches/vehicle_state_sim_reset_pose.patch`（本机
   `Downloads\dvpn-hxzj-wh\仿真\simulate\gazebo\nodes\vehicle_state_sim.py` 已改好）。
   仿真机上 `git apply` 或手工合入后重启节点即可。
3. 仿真栈按常规启动（integrate 模式，`prepare_stack.sh` 停 test_node）。

## 3. 仿真机跑批量

把 `sim_bundle.json` 和 `tools/sim_loop/sim_run_bundle.py` 拷到仿真机：

```bash
source /home/llz/workspace/IGV/dvpn-sanyos-portkit202406/install_x86/setup.bash
# 冒烟：只跑 3 条基线，确认复位和下发都工作
python3 sim_run_bundle.py --bundle sim_bundle.json --out /tmp/igv_sim/push_smoke \
    --only '|base' --max-jobs 3 --timeout 90
# 全量（每条可加 --timeout，默认 120 s；超时默认中止，加 --continue-on-timeout 继续）
python3 sim_run_bundle.py --bundle sim_bundle.json --out /tmp/igv_sim/push_run1 \
    --continue-on-timeout
```

每条 job 的流程：
1. 停车 → 发布 `/sim/reset_pose` → 等定位到达起点 0.15 m / 0.05 rad 内；
   **3 s 内没生效就报错并中止**（没打补丁时不能继续，从错位姿跑出来的结果没有意义）；
2. 开始写 `traj_<安全 job_id>_<hash>.csv`（20 Hz 定位、控制命令、规划状态）；
3. 发布路径 → 等 1 s → `to_auto_mode=1` → `resume=1`；
4. 完成判据同 `run_lujing_paths.py`：新任务激活（d2t 或位移）→ 收到本 `path_id` 的
   `/cloud_task_response` → 再满足 d2t<2 m 或已走 80%；
5. 写 `sim_results.json`（每跑完一条就原子重写一次，中断也有结果）；超时则发 stop。

时间预估：`advised_speed = 1.0 m/s`，每条 25–50 m 约 30–60 s 加复位/衔接开销，
80 条约 1–1.5 h。想省时间可先 `--only base`（20 条）。

## 4. 回灌 QGIS + 扫掠 + 对照表

把 `sim_results.json` 和 `traj_*.csv` 拷回 `mawan_out\sim_loop\run1\`，然后：

```bat
cd /d d:\地图插件开发
_scratch_push\run_qgis.bat qgis\port_planner\tools\sim_loop\import_sim_results.py ^
    --bundle mawan_out\sim_loop\sim_bundle.json ^
    --sim-results mawan_out\sim_loop\run1 --out mawan_out\sim_loop\run1
```

（`--sim-results` 目录必须相对 `d:\地图插件开发` 或纯 ASCII，避开 cmd 中文参数问题。）

输出 `run1\sim_push_review.gpkg` 三层：
- `plan_path`：插件规划并下发给仿真的路径；
- `sim_path`：仿真定位实际走过的轨迹（属性含 `plugin_code/plugin_len_m/plugin_ratio/
  sim_status/sim_elapsed_s/sim_traveled_m/sim_lat_max/sim_head_max/min_clear_m/
  human_verdict`）；
- `sim_sweep`：沿仿真轨迹按 flatbed 包络（15.50 × 3.15 m，含 0.10 m 安全余量）铺的
  扫掠多边形，与插件 `forward_paths_vehicle_sweep` 同一口径。

以及 `run1\compare.csv`（一行一个候选，含未规划成功的）：
`job_id, group_key, candidate, src, dst, plugin_code, plugin_len_m,
plugin_straight_m, plugin_ratio, plugin_crab_m, plugin_stops, sim_status,
sim_elapsed_s, sim_traveled_m, sim_final_d2t, sim_lat_max_m, sim_lat_mean_m,
sim_head_max_deg, sim_head_mean_deg, min_clearance_m, human_verdict, note`
其中 `min_clearance_m` = 扫掠包络外缘到 FE 多边形的最小距离（不含额外余量，包络本身
已有 0.10 m），`human_verdict` 留空给人工填（通过 / 借道多 / 太绕 / 贴边 / 形状怪）。

在 QGIS 里把 `sim_push_review.gpkg` 拖进当前工程（与 LC/FE 同一坐标系），叠加看：
- `sim_path` 与 `plan_path` 是否重合（不重合=跟踪偏差，看 `sim_lat_max/sim_head_max`）；
- `sim_sweep` 与 FE 是否贴边（`min_clear_m` 给出数值）；
- 同组不同 `candidate` 对比 `plugin_len_m / plugin_ratio / sim_elapsed_s / min_clear_m`。

## 5. 未做 / 边界

- 仿真碰撞检测：仿真世界只有 OB 围墙，不看 FE；`sim_status` 的 `done` 只代表任务完成，
  不代表没碰 FE。FE 由 `min_clearance_m` + 扫掠图判定（插件侧计算）。
- 未接入 LLM；动作网格固定为 `base/start_back/start_back/goal_fwd/next_bay`。
- 未改 Forward Planner 主输出、未改推点图层/组队列结构；`__pycache__` 不入库。
- 若仿真机上的 `map/mawan` 与 `mawan_out/sim_map/mawan` 指纹不一致，导入时会提示地图
  版本不同（bundle 与 `sim_results.json` 都带指纹）。


## 6. 万海（wanhai.qgz / 原版入栏规划器）

万海走的是**入栏规划器原版**（`services/bay.py` + `services/bay_manoeuvres.py`），
不是 MW 版（MW 版是妈湾的；`core.mawan` 那套只用于 `--map-dir mawan`）。两版都
没有被修改，原版逻辑只是被 `tools/sim_loop` 调用：

```bat
cd /d d:\地图插件开发
_scratch_push\run_qgis.bat qgis\port_planner\tools\sim_loop\export_sim_jobs.py ^
    --qgz wanhai.qgz --planner bay --limit 4 ^
    --sim-map mawan_out\sim_map\wanhai --out mawan_out\sim_loop_wanhai_bay
```

- `--qgz wanhai.qgz`：直接打开工程，读工程里的 LC/BP/FE 图层和插件设置
  （车型 `truck`、FE=`constraint.gpkg|layername=constraint`、`bay_group_limit` 等）；
  等价于在 QGIS 里点「入栏规划器 → 生成入栏组」之后的组。
- `--planner bay`：调用原版推导 `bay_manoeuvres.derive_with_links`
  （LC 车道中心线 + BP 贝位 + 连接表；无 lane_links.json 时按几何自动补全连接，
  与原版按钮一致）。派生 `enter_1 / enter_2 / exit_last` 三类型，
  **lane 行不带 width，和原版一致**（原版 `lane_fits` 拿到 None 不过滤，不要额外加）。
- 候选动作由 `services/bay_candidates.py` 生成（同样只用原版几何函数）：
  `base / start_back+2 / start_back+4 / goal_fwd+10 / next_bay`
  （`next_bay` 只对 enter_* 生效；`start_back/goal_fwd` 沿本组所在车道移动，越界就跳过）。
- 任务键是 `BAY:<lane>#<kind>:<bay>|<action>`（不是 `MW:`）。
- 4 组 × 候选数≈17 个任务；truck 的 Forward Planner 搜索比平板车慢得多
  （单候选几十秒到几分钟），建议先用 `--limit 4`（原版默认 `bay_group_limit=4`）。
- 回灌：`import_sim_results.py` 默认用 bundle 里的 `map.fe`（万海工程是约束层
  `constraint.gpkg`，即规划器实际用的障碍；想对原始 FE 出净距就加
  `--fe output/FE.shp`）。

### 仿真端：WSL WH 3D 牵引车仿真

- 位置：WSL Ubuntu-20.04 `/root/workspace/wh`（`truck_plant_3d.py` + WH planning/control
  堆栈），启动脚本 `bash /root/workspace/wh/run_sim_wsl.sh`。
- 地图：规划读 `/root/workspace/wh/components/pnc/config/map_files/map/LC.json`
  （万海 schema，含 lLaneID 等关系字段）。原先的 963 条是旧版，已用
  `output/LC.shp` 重新生成 1030 条换入（旧文件备份 `LC.json.bak_20261222`；
  新文件同时留在 `mawan_out/sim_map/wanhai/LC.json`）。
- 复位：`truck_plant_3d.py` 已加 `/sim/reset_pose` 订阅（PoseStamped：position.x/y +
  四元数 z/w 航向），收到后清零 u/v/r/rt、铰接角 gamma、轮角与指令历史；备份
  `truck_plant_3d.py.bak_pushtest`。
- 话题名：该仿真用 `/planning/planning_status`、`/planning/trajectory`（不是
  `/planning_status`、`/planning_trajectory`）；定位 `/lane_fusion_location` 的
  frame_id 是 `lane_fusion_location`；`ControlCommand` 没有双轴轮角字段，
  只有 `steering`(rad)。`sim_run_bundle.py` 已兼容两种写法/字段。
- 运行（仿真起来后）：
  ```bash
  source /opt/ros/foxy/setup.bash && source /root/workspace/wh/install_x86/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  python3 -u sim_run_bundle.py --bundle wanhai_bundle.json --out run_wanhai_bay1 \
      --timeout 130 --continue-on-timeout
  ```
  结果目录拷回 `mawan_out/sim_loop_wanhai_bay/run1/` 再跑 `import_sim_results.py`。

### 原版组的选点吸附（万海口径）

- 现场选点规则：起点/终点不是原始 BP 点（BP 精度不够；1071 个 BP 离最近 LC 中位
  0.053 m、22 个 >0.3 m、最大 33.9 m），而是**吸附到所属 LC 上、航向取该 LC 在该处
  的行驶方向**（一般落在 virtual=1 的连接线/中心线上）。这样位姿不会落到线外去碰 FE。
- `services/bay_candidates.snap_group` 在生成候选前对 base 组的 start/end 做这一步：
  - 所属车道按原版推导：enter_* 起点在 turn_from（否则 bay 车道）、终点在 bay 车道
    （laneID）；exit_last 起点在 bay 车道、终点在 turn_to（否则 laneID）；
  - 投影到该车道中心线，**弧长夹在车道端点内**（不外推）；航向取车道切向，方向与
    原位姿的行驶方向一致；
  - 吸附移动距离记录在每个候选的 `snap` 字段（`start_m/end_m/start_lane/end_lane`）。
- 背景：原版 `bay_manoeuvres._pose_towards` 在源车道短于 lead（20 m）时 fallback 会
  沿直线外推 min(lead, len/2)，在 14.9 m 的 AC26 上把 enter_1 起点推到了线外 7.47 m
  的 FE 里（code 1）。吸附后起点落在 AC26 端点、沿 AC26 航向，到约束层净距 10.8 m。

### 失败案例记录（push_failures）

- 库：`<工程目录>/mawan_out/mawan_push_learning.sqlite`，表 `push_failures`
  （batch_id/job_id/group_key/kind/src/dst/bay/action/start_pose/goal_pose/
  plugin_code/plugin_len_m/plugin_ratio/sim_status/sim_elapsed_s/sim_lat_max/
  reason_tag/reason_text/evidence/...）。人工驳回的批次按 task 逐条写入，
  reason_tag 如 `goal_wrong`（终点位置/朝向不对）、`batch_rejected`。
- 2026-12-22 批次 `wanhai_bay_snap_20261222`（原版 4 组 16 条）整批记失败：
  `exit_last` 的终点朝向与目标 virtual=1 LC 的切向**恰好相反 180°**——原版
  `derive_with_links` 里 `_pose_away` 给出"远离路口"的航向（= LC 切向），随后
  `face_towards(pose, 贝位点)` 又把它翻向贝位/路口；于是规划要么成环被拒(code 7)，
  要么绕一整圈才到终点。`snap_to_lane` 按"原位姿行驶方向"对齐切向，保留了这个错朝向。
- 修正方向（未改原版前在候选/导出层）：`exit_last` 终点朝向应取目标 LC 从路口
  驶离的方向（即 `_pose_away` 的航向），不再用 `face_towards(bay)` 翻向；终点位置
  沿该 LC 夹在 [路口, 车道端点] 之内（短于 lead 时取端点，不外推）。

### 先推点、进位姿预检、人工确认后再规划/仿真

```bat
:: 1) 只推点：写入 Forward Planner 组队列（wanhai.qgz 的 ledger），并预跑位姿预检
_scratch_push\run_qgis.bat qgis\port_planner\tools\sim_loop\export_sim_jobs.py ^
    --qgz wanhai.qgz --planner bay --limit 4 ^
    --out mawan_out\sim_loop_wanhai_bay_v3 --queue-only ^
    --data-dir C:/Users/39025/AppData/Roaming/QGIS/QGIS3/profiles/default/port_planner
:: 2) 人在 QGIS 点「Forward Planner → 位姿预检」确认可行
:: 3) 确认后再跑 export（去掉 --queue-only）→ 规划 → bundle → 仿真 → import
```

- `--queue-only` 必须给 `--data-dir` 指到 QGIS GUI 用的 profile 数据目录（headless
  下 `qgisSettingsDirPath()` 是 `.../python/profiles/default`，不是 QGIS 的），否则
  写进了另一个 ledger，QGIS 里看不到。原 ledger 先备份 `.bak_<时间>`。
- 队列里每行带 `bay = candidate_id`（如 `BAY:A0103>AC24#exit_last:LS003|goal_fwd+10`），
  `out\queued_candidates.json` 有 组号→候选 的映射。
- `exit_last` 终点朝向已修正：吸附到目标 LC 后取**驶离路口**方向（沿 LC 切向），不再
  被 `face_towards(贝位)` 翻向路口（之前 180° 反向导致绕环/ code 7）。

### 候选选点补充（2026-12-22 晚）

- `exit_last` 终点 = 目标 LC 上距路口 `lead`（truck 20 m）且**驶离路口**的点、朝向沿 LC；
  车道短于 lead 时**夹到车道端点**（不再落到半车道/外推）。`enter_*` 起点同理：路口前
  `lead`、朝向路口，短车道夹到端点。贝位端（enter 终点 / exit 起点）只做吸附到贝位车道。
- `start_back / goal_fwd` 超出车道可用范围时整条跳过（`no_room`），不做部分夹取。
- 导出候选用与「位姿预检」同一口径（`core.mawan._pose_clear`，含 0.20 m 余量）过滤：
  起点或终点整车撞约束层的候选不进队列（`位姿撞障碍(起点/终点)`）。
- `--indices 24,40,49,77`：按原版派生组序号挑基准组（不按顺序取前 N 组）。
