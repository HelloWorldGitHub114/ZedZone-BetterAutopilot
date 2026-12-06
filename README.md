# Better Autopilot / 更好的自动驾驶 (v1.0.0)

《隔离区》（ZED ZONE）纯客户端车辆自动驾驶全面升级模组（MIT 开源）。面向“原版自驾爱钻树林、过弯乱刹车、遇墙死磕、停车迷路、完全看不清 AI 下一步想干嘛”的痛点，从底层路线规划、动态避障、多把倒车调头到科幻路面 AR 导航进行了全链路重做。

- **Steam 创意工坊**：https://steamcommunity.com/sharedfiles/filedetails/?id=3851657402
- **Steam 创意工坊合集**：[更好的 ZED ZONE / Better ZED ZONE](https://steamcommunity.com/sharedfiles/filedetails/?id=3846591879)
- **前置依赖**：ZED ZONE Code Mod Loader（Steam Workshop ID: `3834614258`）
- **多人联机安全**：**100% 纯客户端本地运行**。车辆移动由当前驾驶员本地同步，单人模式或加入未安装本模组的房主房间均可直接生效；下车、换座或手动介入时自动交还控制权，随时可安全卸载，不修改原版存档格式。
- **实时调参支持**：支持搭配 [Zedtool - Mod Settings](https://steamcommunity.com/sharedfiles/filedetails/?id=3838476805) 在游戏内按 `F7` 实时调整巡航速度、破栏策略与 AR 透明度。

[English Summary & Benchmarks ↓](#better-autopilot-english)

---

## 核心功能与游戏体验

### 1. 解除原版龟速限制，绝大部分时间满速巡航

- **真正跑满车辆极速**：原版自动驾驶即便在宽阔直道上也经常无法跑满车辆极速、动不动降速磨蹭。本模组按车辆真实物理极速与轮胎抓地力动态释放巡航速度，绝大部分路程稳稳保持满速飞驰，仅在急弯或狭窄隘口平滑降速，长途跑图效率直接翻倍。

### 2. 大马路优先，进了树林也健步如飞

- **平时走大路，进林照样流畅穿行**：原版自驾常常为了抄近路一头扎进树林，在树干之间来回进退卡死。本模组按车辆真实极速、路面等级与道路净空综合规划全局路线，平时优先沿宽阔连通大马路全速巡航；即便起终点就在野外林区或必须穿越密林，也能提前寻找宽敞林间通道顺畅绕树、健步如飞，告别原地跟树干斗智斗勇。
- **提前看清车周真实障碍**：起跑与重算时自动结合已探索区块、实时车周物理障碍（精准识别硬墙、月台、铁丝网、车辆残骸、树干与可开启铁门）以及手动临时接管后的位置变化，无缝后台重算路线不冻帧。
- **不可达终点友好处理**：目的地误点在封闭墙内、深林死角或障碍正中时，会自动停靠在门外最近的可安全驶达位置，不再反复顶墙空转。

### 3. 告别一路乱撞东西，丝滑过弯与自动调头脱困

- **不再无脑硬怼障碍**：原版自驾在城镇与路边经常无视围墙、车辆残骸、路灯、围栏和停放车辆，一路磕碰掉车血甚至卡死。本模组全程配备实时避障与弧形扫掠安全护盾，常规巡航稳妥绕开各类硬障碍与路边杂物；默认直接驶过普通站立丧尸不被吓停（可配置关闭），并始终严格礼让友方人类与幸存者。
- **过弯不乱刹车**：提前预判前方弯道半径与路面宽度，开阔大弯保持高巡航车速顺滑切弯，仅在急弯或狭窄隘口平稳降速。
- **窄处自主调头**：面对死胡同、反向起步或路障堵路时，自动规划干净利落的几把倒车调头或绕行弧线，不原地抽搐、不来回乱撞。

### 4. 科幻路面 AR 导航与顶部 AI 状态面板（默认 `F8` 一键显隐）

自动驾驶启动后，会在游戏世界路面（严格位于车身下方，不遮挡车辆与高草视野）投射半透明流动引导光带与终点全息信标环，同时在屏幕顶部展示紧凑的 AI 决策信息卡（实时车速 / 目标车速、剩余里程与预计抵达时间、当前路况净空与决策状态）；光带颜色会随巡航、过弯、调头或避险状态自动变化，AI 的驾驶意图一目了然。

| 61 区堡垒出南门平滑切入主路 | 复杂停车场丝滑绕车驶出 |
| :---: | :---: |
| ![61区出南门AR导航](./assets/ar_area61_exit.jpg) | ![停车场绕车AR导航](./assets/ar_parking_bypass.jpg) |

| 建筑实心墙外安全就近停靠 | 深夜乡道琥珀金弯道控速 AR |
| :---: | :---: |
| ![封闭建筑墙外停靠](./assets/ar_building_stop.jpg) | ![深夜乡道弯道控速AR](./assets/ar_night_curve_pace.jpg) |

---

## 原版 AI vs Better Autopilot v1.0.0 实测基线对比

![原版 AI vs Better Autopilot v1.0.0 实测基准对比](./assets/benchmark_comparison.jpg)

为了客观衡量实际改进幅度，本模组在**相同车辆、相同起终点、相同实机地图与同等探索视野约束**下，分别完成了 **181 条高保真仿真路线** 与 **第二岛实机 1x 物理 5 场景正面对比测试**。

### 1. 实机 1x 物理正面对比（第二岛 528 区块实存档，电动房车极速 11.0 m/s）

在同一份第二岛高复杂度存档（含 61 区堡垒铁门、哨岗月台、封闭实心建筑、多车障碍停车场与 2.7 km 跨半岛长途）中，关闭与开启本模组分别进行 1x 原速无人值守实测：

| 实机测试场景 | 原版 AI (`ZED ZONE v1.0.23`) | Better Autopilot `v1.0.0` | 核心变化 |
| :--- | :--- | :--- | :--- |
| **61 区北林进堡垒南门** (`t1`, 绕门 297m) | **失败停摆**（44.1s，距终点 105.8m，均速 `1.46 m/s`，撞树 5 次 / 擦碰 2 次，重算 4 次） | **精准抵达**（40.7s，距终点 2.5m，均速 **`7.30 m/s`**，**0 撞墙 / 0 撞障碍 / 0 擦碰**，重算 0 次） | 从树林卡死转为 0 碰撞进门，均速 **5.0×** |
| **61 区院内出南门上公路** (`t2`, 157m) | **超时撞墙**（55.0s，距终点 116.4m，均速 `3.14 m/s`，撞建筑墙 1 次 / 擦碰 1 次，重算 4 次） | **精准抵达**（16.5s，距终点 2.4m，均速 **`9.51 m/s`**，**0 撞墙 / 0 撞障碍 / 0 擦碰**，重算 0 次） | 避开哨岗月台丝滑汇入主路，均速 **3.0×** |
| **封闭建筑内部选点停靠** (`t3`) | **超时硬撞**（40.0s，撞墙 3 次 + 撞残骸 3 次 / 擦碰 3 次，距目标 45.1m） | **墙外稳停**（8.4s，墙外 13.9m 处安全泊车，**0 撞墙 / 0 撞障碍 / 0 擦碰**，重算 0 次） | 识别不可达建筑墙，8.4s 无伤就近停靠 |
| **复杂停车场绕车驶出** (`t4`, 453m) | **超时迷航**（65.0s，距终点 167.3m，均速 `2.42 m/s`，撞墙 2 次 + 撞残骸 5 次 / 擦碰 4 次，重算 5 次） | **精准抵达**（47.6s，距终点 2.5m，均速 **`9.51 m/s`**，**0 撞墙 / 0 撞障碍 / 0 擦碰**，重算 1 次） | 全速平滑绕出停放车辆，均速 **3.9×** |
| **跨半岛 2.7 km 长途进 61 区** (`t5`, 实跑 3,022m) | **364.6s 仍未抵达**（触及 610s 总实验上限中止时，仍距终点 **`928.7m`** 且尚未进入末段密林与铁门） | **精准抵达**（361.7s 全程跑完 3,022m，距终点 2.6m，均速 **`8.35 m/s`**，**0 撞墙 / 0 撞障碍 / 0 擦碰**，重算 2 次） | 原版跑更久还差近 1 公里，本模组已无伤入库 |
| **5 场景实机总计** | **0 / 5 抵达** · 累计 **6 次撞墙 + 13 次撞树/残骸 + 10 次擦碰** | **5 / 5 达成**（4 精准抵达 + 1 墙外安全停靠）· 全程 **3,978m 零撞墙、零撞障碍、零擦碰** | **到达率 0% → 100%，碰撞 19+ → 0** |

### 2. 全图多地图高保真离线基准（4 大测试套件，共 181 条路线）

按实测车辆动力学（30 Hz）、200 ms 后台异步重规划延迟与 72 m 探索视野约束，在 3 张真实玩家存档地图 + 26 个合成极限场景中逐一对照原版逻辑与本模组默认配置：

| 测试套件 | 原版到达率 | **本模组到达率** | 原版零碰安全率 | **本模组零碰安全率** | 硬碰撞（原版 → 本模组） | 擦碰（原版 → 本模组） | 平均车速（原版 → 本模组） |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 默认主回归（56 路线：26 合成 + 30 实存档） | 47/56 (83.9%) | **56/56 (100%)** | 35/56 (62.5%) | **56/56 (100%)** | 50 → **0** | 93 → **1**\* | 5.00 → **9.15 m/s (+83%)** |
| 默认存档全图多车型压测（60 路线） | 31/60 (51.7%) | **60/60 (100%)** | 0/60 (0.0%) | **60/60 (100%)** | 401 → **0** | 413 → **0** | 4.03 → **9.63 m/s (+139%)** |
| 第一岛全图压测（25 路线，171 区块） | 18/25 (72.0%) | **25/25 (100%)** | 0/25 (0.0%) | **25/25 (100%)** | 130 → **0** | 231 → **0** | 4.75 → **10.29 m/s (+117%)** |
| 第二岛全图压测（40 路线，482 区块 / 9 万障碍） | 17/40 (42.5%) | **40/40 (100%)** | 0/40 (0.0%) | **36/40 (90.0%)**\* | 236 → **0** | 538 → **16**\* | 4.17 → **9.79 m/s (+135%)** |
| **181 路线汇总** | **113/181 (62.4%)** | **181/181 (100%)** | **35/181 (19.3%)** | **177/181 (97.8%)** | **817 → 0 (-100%)** | **1,275 → 17 (-98.7%)** | **+83% 至 +139%** |

> 说明\*：本模组在 181 条路线中对墙体、建筑、树木、钢栏与车辆残骸保持 **0 次硬碰撞**；仅有的 17 次擦碰均发生在四周被木栅栏完全围死的“死路破笼”脱困场景中（默认配置下仅无路可走时才会低速撞开薄木栏）。

---

## 跨模组兼容性

本模组在设计时专门针对热门车辆与地图模组做了自动协调，**无需玩家手动修改任何冲突配置**：

- **《废土公路畅行修复 / ZedRoadFix》**（Workshop ID: [`3846459735`](https://steamcommunity.com/sharedfiles/filedetails/?id=3846459735)）：
  同装时自动保留其路网修复、清理道路残骸、路肩退树、大地图高清道路着色与 `[M]` 沿路预览线，同时由 Better Autopilot 统一接管自动驾驶路线与控车，实现“修好废土公路 + 智能自驾巡航”的最佳配合。
- **《通用自驾芯片 / Universal Autopilot Chip》**：
  同装时完整保留芯片物品获取/合成、发动机舱芯片槽位、驾驶面板开关、电瓶耗电结算与存档兼容，由 Better Autopilot 接管装芯后的寻路与行车控制，并自动隐藏其重叠的调试轨迹线条，让普通燃油车装上芯片后也能享受同款平滑自驾与科幻 AR 导航。
- **《Zedtool - Mod Settings》**（Workshop ID: [`3838476805`](https://steamcommunity.com/sharedfiles/filedetails/?id=3838476805)）：
  支持游戏内按 `F7` 即时修改巡航速度、AR 开关与透明度等配置，无需重启游戏。
- **第三方载具与地形内容模组**：
  所有碰撞与轻杂物分类均按通用物理尺寸与耐久实时读取，不硬编码原版 ID，自动适配模组新增车辆与场景物件。

---

## 配置文件说明

首次启动游戏后自动生成：`BepInEx/config/zedzone.betterautopilot.cfg`（支持 `F7` 实时调整）。常用配置项如下：

| 分组 | 配置项 | 默认值 | 说明 |
| :--- | :--- | :---: | :--- |
| `[General]` | `Enabled` | `true` | 模组总开关 |
| `[General]` | `VerboseLog` | `false` | 开启后在 `BepInEx\logs\BetterAutopilot\` 按场次记录最近 10 份诊断日志 |
| `[Visuals]` | `EnableWorldRouteAR` | `true` | 开启世界路面科幻 AR 引导箭头与光带 |
| `[Visuals]` | `EnableAiStatusHud` | `true` | 开启屏幕顶部紧凑 AI 状态信息面板 |
| `[Visuals]` | `ToggleVisualsKey` | `F8` | 驾驶时一键切换 AR 导航与状态面板显隐的快捷键（设为 `None` 禁用） |
| `[Visuals]` | `OverlayOpacity` | `0.85` | AR 引导箭头与状态面板透明度（`0.25` 至 `1.0`） |
| `[Cruising]` | `HighwayCruiseSpeed` | `20.0` | 主干公路目标速度（m/s，自动不超过车辆自身极速） |
| `[Cruising]` | `SecondaryCruiseSpeed` | `18.0` | 城镇/支路目标速度（m/s） |
| `[Cruising]` | `DirtCruiseSpeed` | `14.0` | 土路目标速度（m/s） |
| `[Cruising]` | `FieldCruiseSpeed` | `12.5` | 空旷野外目标速度（m/s） |
| `[Cruising]` | `UnreadyChunkSpeed` | `11.5` | 前方区块正在流式加载时的缓冲限速（m/s） |
| `[Cruising]` | `LateralAccel` | `5.2` | 弯道横向加速度基准（原版 `3.0`，范围 `2.0` 至 `8.0`） |
| `[Routing]` | `EnableGlobalOptimalPlanner` | `true` | 启用全图时间最优与宽净空寻路（超时自动回退原版） |
| `[Routing]` | `EnableWorldKnowledgeCache` | `true` | 启用已探索区块与已知事故残骸全图知识缓存 |
| `[Routing]` | `EnableLivePhysicsScan` | `true` | 启用起跑与重算时的车周实时物理障碍扫描 |
| `[Routing]` | `LivePhysicsScanRadiusCells` | `18` | 车周实时障碍扫描半径（格，每格 4m，默认 `±72m`，范围 `8` 至 `24`） |
| `[Routing]` | `PlanningBudgetMs` | `650` | 后台单次全局规划最大耗时预算（毫秒，范围 `50` 至 `1200`） |
| `[Routing]` | `FieldCostMultiplier` | `4.0` | 野外/树林相对公路的时间代价倍率（越高越坚持绕走大马路） |
| `[Obstacles]` | `AvoidFlimsyProps` | `true` | 常规巡航主动避让围栏、垃圾桶等路边物件，仅受困死角允许低速推开 |
| `[Obstacles]` | `IgnoreZombies` | `true` | 忽略普通站立丧尸的避让干扰并直接驶过（始终严格礼让人类幸存者） |
| `[Obstacles]` | `BreakableFenceDetourThresholdSec` | `0` | 大绕路时主动撞穿可破坏护栏/木栏的等效绕路秒数门槛（`0` = 仅死路破笼；推荐开启值 `65` 至 `90`） |
| `[Driving]` | `SmartNearbyArriveRadius` | `26` | 目的地在封闭建筑/围栏内时，门外触发平顺就近停靠的距离（米） |
| `[Advanced]` | `EnableDebugColliderDump` | `false` | 开启后驾驶时按 `F9` 导出车周 72m 实体碰撞器快照用于排查问题 |

---

## 同系列推荐模组（Better ZED ZONE 合集）

一键查看与订阅全套开源体验优化模组：**[更好的 ZED ZONE / Better ZED ZONE 合集](https://steamcommunity.com/sharedfiles/filedetails/?id=3846591879)**

- **[更好的套包 / Better Nested Bags](https://steamcommunity.com/sharedfiles/filedetails/?id=3843482219)**（纯客户端）：套包内物资直用于建造、制作、交易、换弹与快捷栏。
- **[更好的换弹 / Better Reload](https://steamcommunity.com/sharedfiles/filedetails/?id=3842785960)**（纯客户端）：一键压弹、打空自动换弹、弹匣原位归回与 HUD 备弹统计。
- **[更好的物品栏 / Better Inventory](https://steamcommunity.com/sharedfiles/filedetails/?id=3844696393)**（纯客户端）：物品收藏锁定、整包保护、容器三档筛选分流与多选批量拖包。
- **[快速继续游戏 / Quick Continue](https://steamcommunity.com/sharedfiles/filedetails/?id=3845196273)**（纯客户端）：主菜单一键继续最近单人存档。
- **[更好的死亡不掉落 / Better Keep Inventory](https://steamcommunity.com/sharedfiles/filedetails/?id=3847194939)**（联机需全员）：联机合作、单人灾变与尸潮复活完整保留全身装备。
- **[更好的特种武器 / Better Special Weapons](https://steamcommunity.com/sharedfiles/filedetails/?id=3844696470)**（联机需一致）：特种枪械面板耗能修复与平衡重做。

---

## 源码构建与离线基准复现

```powershell
# 自动探测 Steam 中的 ZED ZONE 目录并构建打包到 content/BetterAutopilot
pwsh -NoProfile -File .\build.ps1

# 构建并部署到本地游戏 Mods 目录（需确保游戏未运行）
pwsh -NoProfile -File .\build.ps1 -Install

# 手动指定游戏安装路径
pwsh -NoProfile -File .\build.ps1 -GameDir "<你的 ZED ZONE 安装路径>"

# 运行离线 1:1 原版对比回归与全图多车型压测
dotnet run -c Release --project .\sim\AutopilotSim\AutopilotSim.csproj -- --compare-vanilla --no-svg
dotnet run -c Release --project .\sim\AutopilotSim\AutopilotSim.csproj -- --compare-vanilla --stress 60 --no-svg
```

## 问题反馈与持续维护

废土地形、建筑布局与各类模组组合十分复杂，难免还存在未覆盖到的边角场景。如果使用中遇到卡住、路线怪异、特定载具或跨模组兼容问题，非常欢迎在 [Steam 创意工坊评论区](https://steamcommunity.com/sharedfiles/filedetails/?id=3851657402) 或 [GitHub Issues](https://github.com/HelloWorldGitHub114/ZedZone-BetterAutopilot/issues) 留言反馈（排查问题时可在配置或游戏内 `F7` 临时将 `VerboseLog` 改为 `true`，附上截图或 `BepInEx\logs\BetterAutopilot\` 下的对应日志），会持续跟进修复。

## 开源协议

本项目基于 [MIT License](LICENSE) 开源。

---

## Better Autopilot (English)

**Better Autopilot** is a **100% client-side, MIT open-source** overhaul of vehicle autopilot routing, obstacle avoidance, multi-point recovery, and world-space AR guidance for **ZED ZONE**.

- **Requires**: ZED ZONE Code Mod Loader (`3834614258`)
- **Multiplayer Safe**: Runs purely on the local driver's client. Works in both singleplayer and multiplayer rooms where the host does not have this mod installed; does not modify save formats.
- **Steam Workshop**: https://steamcommunity.com/sharedfiles/filedetails/?id=3851657402
- **Collection**: [Better ZED ZONE (All Mods)](https://steamcommunity.com/sharedfiles/filedetails/?id=3846591879)

### Highlights & Mod Compatibility

- **Full Top-Speed Cruising, Road-First Routing & Brisk Forest Traversal**: Fixes vanilla autopilot's sluggish speed cap so your vehicle cruises at its true top speed for the vast majority of the trip. Prefers wide connected highways over dense forests—and even when starting or ending inside woods, smoothly threads through tree gaps at brisk speed instead of getting stuck. Scans live surrounding obstacles, slows smoothly only when curves or tight gates demand it, yields strictly to friendly humans (optionally ignoring standard zombies), and executes clean multi-point U-turns in tight spaces.
- **Sci-Fi World AR Path & AI Status HUD (`F8`)**: Ground-projected translucent directional chevrons (rendered cleanly beneath your vehicle), destination beacon ring, and a compact top AI telemetry bar showing current/target speed, ETA, clearance, and live state colors.
- **Automatic Mod Compatibility**:
  - **ZedRoadFix (`3846459735`)**: Preserves all road repairs, wreck clearing, tree pushback, and map road styling while letting Better Autopilot handle routing & driving seamlessly.
  - **Universal Autopilot Chip**: Keeps the chip item, crafting, engine-bay slot, battery consumption, and save compatibility intact while upgrading driving/routing to Better Autopilot and silencing duplicate debug lines.
  - **Zedtool - Mod Settings (`3838476805`)**: Full live in-game tuning via `F7` (`BepInEx/config/zedzone.betterautopilot.cfg`).
  - **Custom Vehicles & Props**: Reads generic physical dimensions & durability dynamically—compatible with third-party content mods out of the box.

### Vanilla AI vs Better Autopilot v1.0.0 Benchmarks

**1. Live In-Game 1× Physics (5 Second-Island Scenarios, Electric Van, 528-Chunk Real Save)**

| Metric (Total across 5 live scenarios) | Vanilla AI (`v1.0.23`) | Better Autopilot `v1.0.0` |
| :--- | :---: | :---: |
| Completed / Safe Stops | 0 / 5 (4 timeouts/stops; 2.7 km trip still 928.7 m short at 364.6 s) | **5 / 5** (4 exact arrivals + 1 clean outside-wall park; 3,978 m driven) |
| Hard Wall & Obstacle Collisions | 19+ (6 building wall hits + 13 tree/wreck hits) | **0** |
| Scrape Contacts | 10+ | **0** |
| Average Speed | 1.46 – 3.30 m/s | **5.82 – 9.51 m/s** (**3.0× – 5.0×**) |

**2. Offline 1:1 High-Fidelity Benchmark (181 Routes across 4 Suites: Synthetic + 3 Real Maps)**

| Suite | Vanilla Arrival / Safe / Hard Hits / Avg Speed | Better Autopilot `v1.0.0` | Speed Gain |
| :--- | :--- | :--- | :---: |
| Default Suite (56 routes) | 83.9% / 62.5% / 50 hits / 5.00 m/s | **100% / 100% / 0 hits / 9.15 m/s** | **+83%** |
| Full-Map Stress (60 routes) | 51.7% / 0.0% / 401 hits / 4.03 m/s | **100% / 100% / 0 hits / 9.63 m/s** | **+139%** |
| Island 1 Stress (25 routes) | 72.0% / 0.0% / 130 hits / 4.75 m/s | **100% / 100% / 0 hits / 10.29 m/s** | **+117%** |
| Island 2 Stress (40 routes) | 42.5% / 0.0% / 236 hits / 4.17 m/s | **100% / 90.0%\* / 0 hits / 9.79 m/s** | **+135%** |
| **181-Route Total** | **62.4% arrival · 817 hard hits · 1,275 scrapes** | **100% arrival · 0 hard hits (-100%) · 17 dead-end fence breakouts (-98.7%)** | **+83% to +139%** |

*\*The only 17 scrapes occur during intentional low-speed breakouts through flimsy wooden fences in sealed dead-end enclosures; hard walls, trees, steel gates, and vehicle wrecks remain at **0** hits.*
