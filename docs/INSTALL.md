# 安装

## 需要什么

| 项 | 版本 | 用途 |
|---|---|---|
| QGIS | 3.44 LTR（3.28+ 都能跑） | 宿主 |
| Visual Studio Build Tools 2022 | 含「使用 C++ 的桌面开发」 | **只在编译规划核心 DLL 时需要** |
| Python | 跟随 QGIS（3.44 是 3.12，64 位） | 插件运行在这个解释器里 |

ArcMap、ArcGIS、Python 2.7 都不再需要。

## 一、装插件

```bat
qgis\port_planner\tools\install_plugin.bat
```

它把整个 `port_planner` 目录拷到
`%APPDATA%\QGIS\QGIS3\profiles\default\python\plugins\`，跳过缓存和中间产物。

然后在 QGIS 里：**插件 → 管理并安装插件 → 已安装 → 勾上「港口集卡路径规划」**。

发布包会出现三条工具条：**车道线连接器**、**入栏规划器**、**Forward Planner**。
源码开发树里另有「入栏规划器 MW版」，它不进入发布包。
没出现就打开 **插件 → Python 控制台**，那里会有 import 的 traceback。

### 升级

重跑 `install_plugin.bat`，然后**重启 QGIS**（QGIS 不会热重载已加载的插件）。
想省一次重启可以用 *Plugin Reloader* 插件。

## 二、编规划核心 DLL（只需一次，换编译器才需要重来）

```bat
qgis\port_planner\native\install_msvc.bat   :: 装工具链，要过一次 UAC
qgis\port_planner\native\build_x64.bat      :: 编 DLL，打印导出表与依赖
```

产物：`qgis\port_planner\native\planner_bridge_x64.dll`（约 200 KB，`/MT` 静态链接，
不依赖额外运行库）。

**为什么必须重编。** 随 ArcMap 插件发布的那份 DLL 是 **32 位（PE32 i386）**，
而 QGIS 的 Python 是 64 位，Windows 不允许 64 位进程加载 32 位 DLL。
源码本身是 header-only 的标准 C++，用 `vcvars64` 重编即可；顺带解掉 2 GB
地址空间限制——那正是硬场景回 `code 99` 的原因。

`build_x64.bat` 会打印 `dumpbin /exports`，应能看到五个符号：

```
PlanForwardPath        （单查询，旧 ABI，保留兼容）
FreeBridgeResult
PlanForwardPathsBatch  （批量，插件用的是这个）
PlanForwardPathsGuided （批量 + 走廊）
FreeBatchOutput
FpAbiLayout            （结构体尺寸探针，见下）
```

## 三、验证

```bat
qgis\port_planner\tools\run_tests.bat
```

全部通过会打印 `N passed, 0 failed`。想只看核心逻辑（不需要 QGIS）：

```bat
python qgis\port_planner\tools\run_tests.py --only test_core
```

### ABI 探针是做什么的

`planner/abi.py` 在装载 DLL 时会调用 `FpAbiLayout()`，把 DLL 自己报告的
7 个结构体尺寸与 Python 侧的镜像逐个比对。不一致就直接抛错。

这条检查不是洁癖：`BatchTuning` 带版本号，**版本不匹配时 DLL 不会报错，而是
静默使用全部默认值**——你会以为在跑 8 线程、1.5M 预算，实际是单线程默认预算。
用 32 位旧 DLL 或镜像没跟上时，只有这个检查会告诉你。

## 四、坐标系

规划器的容差（0.5 m / 2.86°）、车辆尺寸、快速箱边距都是**米**。
所以：

* 图层必须是米制投影坐标系；
* 经纬度（度）会被**拒绝**，不是警告——否则 2.8 m 的车会变成 2.8 度宽；
* 没有坐标系的图层会提示指定；点「入栏规划器 → 修复工程坐标系」
  一次把工程和图层都设成本地米制（`PORT_LOCAL_METRIC`，`+units=m`，原点 0,0）。

**数据本身不会被重投影。** 规划器直接用原始坐标，所以两个图层坐标系不同时
会被拒绝，而不是"自动转换后结果不对"。
