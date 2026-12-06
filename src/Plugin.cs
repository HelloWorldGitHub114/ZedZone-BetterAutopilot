using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using BepInEx;
using BepInEx.Configuration;
using BepInEx.Logging;
using BepInEx.Unity.IL2CPP;
using HarmonyLib;
using UnityEngine;

namespace ZedZone.BetterAutopilot
{
    /// <summary>
    /// 更好的自动驾驶（Better Autopilot）插件入口：
    /// 1. 联机安全的全图知识缓存（实时区块 + 预设公路残骸 + 单机/房主后台只读存档扫描）与中心线对齐全局最优寻路；
    /// 2. 局部 1m 精网格横移走廊平滑避障 + 物理速度包络，协同实时 Physics2D.BoxCast 曲率扫掠安全护盾；
    /// 3. 简洁抗抖状态机与局部混合 A* 脱困控制，默认忽略普通站立丧尸干扰、严格礼让人类幸存者；
    /// 4. 可选开启 F9 车周碰撞器离线排查导出。
    /// </summary>
    [BepInPlugin(PluginGuid, PluginName, PluginVersion)]
    public class Plugin : BasePlugin
    {
        public const string PluginGuid = "zedzone.betterautopilot";
        public const string PluginName = "Better Autopilot";
        public const string PluginVersion = "1.0.0";

        internal static ManualLogSource Logs;
        internal static Harmony HarmonyInstance;

        // 通用开关
        internal static ConfigEntry<bool> Enabled;
        internal static ConfigEntry<bool> VerboseLog;
        internal static ConfigEntry<int> ConfigSchemaVersion;

        internal static ConfigEntry<bool> EnableGlobalOptimalPlanner;
        internal static ConfigEntry<bool> EnableWorldKnowledgeCache;
        internal static ConfigEntry<bool> EnableLivePhysicsScan;
        internal static ConfigEntry<int> LivePhysicsScanRadiusCells;
        internal static ConfigEntry<float> PlanningBudgetMs;
        internal static ConfigEntry<float> ClearancePreferenceWeight;
        internal static ConfigEntry<bool> PreferRoadsOverForest;
        internal static ConfigEntry<float> FieldCostMultiplier;
        internal static ConfigEntry<float> MaxRoadDetourRatio;

        // 高速巡航与防晕车平滑控制
        internal static ConfigEntry<float> HighwayCruiseSpeed;
        internal static ConfigEntry<float> SecondaryCruiseSpeed;
        internal static ConfigEntry<float> DirtCruiseSpeed;
        internal static ConfigEntry<float> FieldCruiseSpeed;
        internal static ConfigEntry<float> UnreadyChunkSpeed;
        internal static ConfigEntry<float> LateralAccel;
        internal static ConfigEntry<float> SmartNearbyArriveRadius;

        // 路边物件避让与多候选局部脱困
        internal static ConfigEntry<bool> AvoidFlimsyProps;
        internal static ConfigEntry<bool> IgnoreZombies;
        internal static ConfigEntry<float> BreakableFenceDetourThresholdSec;

        // 世界空间科幻 AR 引导箭头与 AI 状态面板
        internal static ConfigEntry<bool> EnableWorldRouteAR;
        internal static ConfigEntry<bool> EnableAiStatusHud;
        internal static ConfigEntry<KeyCode> ToggleVisualsKey;
        internal static ConfigEntry<float> OverlayOpacity;

        // 可选高级调参
        internal static ConfigEntry<bool> EnableDebugColliderDump;

        private static readonly HashSet<string> LoggedErrorTags = new HashSet<string>(StringComparer.Ordinal);

        public override void Load()
        {
            Logs = Log;

            Enabled = Config.Bind("General", "Enabled", true,
                "启用更好的自动驾驶（Better Autopilot）模组。");
            VerboseLog = Config.Bind("General", "VerboseLog", false,
                "输出规划、限速切换与脱困诊断日志到 BepInEx\\LogOutput.log，并在 BepInEx\\logs\\BetterAutopilot\\ 按场次保留最近 10 份独立日志。");
            ConfigSchemaVersion = Config.Bind("General", "ConfigSchemaVersion", 0,
                "内部配置版本迁移标记（自动同步新版关键默认值，勿随意改动）。");

            EnableGlobalOptimalPlanner = Config.Bind("Routing", "EnableGlobalOptimalPlanner", true,
                "启用全局时间最优 + 双距离场宽净空寻路（全图竞争，宽阔高速大路自然胜过狭窄树林近路；超时自动回退原版）。");
            EnableWorldKnowledgeCache = Config.Bind("Routing", "EnableWorldKnowledgeCache", true,
                "启用全图知识缓存（单机/房主后台只读索引已探索存档区块，联机客机与所有模式共享已加载区块与预设事故残骸）。");
            EnableLivePhysicsScan = Config.Bind("Routing", "EnableLivePhysicsScan", true,
                "规划起跑与重算时对车周已加载区块执行实时物理碰撞扫描，直接识别原版地图漏标的铁丝网围栏、密林与停放车辆。");
            LivePhysicsScanRadiusCells = Config.Bind("Routing", "LivePhysicsScanRadiusCells", 18,
                new ConfigDescription("实时物理障碍扫描半径（格，每格 4m；默认 18 格 = ±72m，范围 8 ~ 24）。",
                    new AcceptableValueRange<int>(8, 24)));
            PlanningBudgetMs = Config.Bind("Routing", "PlanningBudgetMs", 650f,
                new ConfigDescription("后台异步全局最优寻路单次最大运算预算（毫秒，范围 50 ~ 1200，默认 650ms；超时无缝回退原版规划）。",
                    new AcceptableValueRange<float>(50f, 1200f)));
            ClearancePreferenceWeight = Config.Bind("Routing", "ClearancePreferenceWeight", 1.0f,
                new ConfigDescription("宽净空偏好强度（范围 0.2 ~ 3.0，默认 1.0；越高越倾向远离路边围栏、树木与窄巷）。",
                    new AcceptableValueRange<float>(0.2f, 3.0f)));
            PreferRoadsOverForest = Config.Bind("Routing", "PreferRoadsOverForest", true,
                "车辆规划优先沿连通公路绕开野外与树林（不影响步行寻路）。");
            FieldCostMultiplier = Config.Bind("Routing", "FieldCostMultiplier", 4.0f,
                new ConfigDescription("车辆野外/树林时间代价倍率（默认 4.0，范围 1.0 ~ 12.0；越高越倾向绕外圈大马路行驶，避开树林与切弯）。",
                    new AcceptableValueRange<float>(1.0f, 12.0f)));
            MaxRoadDetourRatio = Config.Bind("Routing", "MaxRoadDetourRatio", 3.2f,
                new ConfigDescription("回退原版走廊规划时允许的最大公路绕行倍率（范围 1.5 ~ 6.0）。",
                    new AcceptableValueRange<float>(1.5f, 6.0f)));

            HighwayCruiseSpeed = Config.Bind("Cruising", "HighwayCruiseSpeed", 20.0f,
                new ConfigDescription("主干公路巡航目标速度（米/秒，原版 11.0，范围 8.0 ~ 24.0；自动不超过车辆真实极速）。",
                    new AcceptableValueRange<float>(8.0f, 24.0f)));
            SecondaryCruiseSpeed = Config.Bind("Cruising", "SecondaryCruiseSpeed", 18.0f,
                new ConfigDescription("支路/城镇道路巡航目标速度（米/秒，原版 10.5，范围 7.0 ~ 22.0）。",
                    new AcceptableValueRange<float>(7.0f, 22.0f)));
            DirtCruiseSpeed = Config.Bind("Cruising", "DirtCruiseSpeed", 14.0f,
                new ConfigDescription("土路巡航目标速度（米/秒，原版 8.0，范围 6.0 ~ 18.0）。",
                    new AcceptableValueRange<float>(6.0f, 18.0f)));
            FieldCruiseSpeed = Config.Bind("Cruising", "FieldCruiseSpeed", 12.5f,
                new ConfigDescription("空旷野外巡航目标速度（米/秒，原版 6.0，范围 4.0 ~ 16.0）。",
                    new AcceptableValueRange<float>(4.0f, 16.0f)));
            UnreadyChunkSpeed = Config.Bind("Cruising", "UnreadyChunkSpeed", 11.5f,
                new ConfigDescription("前方 30m 区块物理正在流式加载时的缓冲限速（米/秒，范围 4.0 ~ 16.0）。",
                    new AcceptableValueRange<float>(4.0f, 16.0f)));
            LateralAccel = Config.Bind("Cruising", "LateralAccel", 5.2f,
                new ConfigDescription("常规弯道横向加速度基准（原版 3.0，默认 5.2，范围 2.0 ~ 8.0；开阔弯道按净空自动释放更高过弯速度）。",
                    new AcceptableValueRange<float>(2.0f, 8.0f)));
            SmartNearbyArriveRadius = Config.Bind("Driving", "SmartNearbyArriveRadius", 26f,
                new ConfigDescription("目的地位于围栏/树林内且车辆已在门口受阻时，在此距离（米）内直接判为平顺到达停靠（范围 8 ~ 45）。",
                    new AcceptableValueRange<float>(8f, 45f)));

            AvoidFlimsyProps = Config.Bind("Obstacles", "AvoidFlimsyProps", true,
                "常规巡航时主动避开围栏、垃圾桶、邮箱等小物件；仅在低速连续受阻且无人物时允许低速推开脱困，防止卡死。");
            IgnoreZombies = Config.Bind("Obstacles", "IgnoreZombies", true,
                "无视普通站立丧尸的避让干扰并直接驶过（默认开启；始终严格礼让友方人类与幸存者）。");
            BreakableFenceDetourThresholdSec = Config.Bind("Obstacles", "BreakableFenceDetourThresholdSec", 0f,
                new ConfigDescription("大绕路时主动撞穿可破坏公路护栏/木围栏的等效绕路秒数门槛（0 = 仅死路破笼，默认保守；推荐开启值 65 ~ 90 秒，例如设为 70 表示绕路多花超过 70 秒时直接撞穿单处薄围栏抄近路；始终严禁硬墙、树木与车残骸）。",
                    new AcceptableValueRange<float>(0f, 300f)));

            EnableWorldRouteAR = Config.Bind("Visuals", "EnableWorldRouteAR", true,
                "自动驾驶时在游戏世界路面投影半透明科幻动态引导箭头与平滑走廊轨迹（不遮挡车辆，随 AI 状态自动变色）。");
            EnableAiStatusHud = Config.Bind("Visuals", "EnableAiStatusHud", true,
                "自动驾驶时在屏幕顶部显示紧凑的科幻 AI 决策状态、当前/目标速度与剩余里程/预计耗时面板。");
            ToggleVisualsKey = Config.Bind("Visuals", "ToggleVisualsKey", KeyCode.F8,
                "驾驶时一键切换科幻路径箭头与 AI 状态面板显隐的快捷键（默认 F8；设为 None 禁用快捷键）。");
            OverlayOpacity = Config.Bind("Visuals", "OverlayOpacity", 0.85f,
                new ConfigDescription("世界空间科幻引导箭头与状态面板透明度（范围 0.25 ~ 1.0，默认 0.85）。",
                    new AcceptableValueRange<float>(0.25f, 1.0f)));

            EnableDebugColliderDump = Config.Bind("Advanced", "EnableDebugColliderDump", false,
                "开启后驾驶任意载具时按 F9，可将车周 72m 实体碰撞器导为 debug_colliders.json 便于排查路线贴墙或障碍漏检问题（默认关闭）。");

            if (ConfigSchemaVersion.Value < 1)
            {
                ConfigSchemaVersion.Value = 1;
                Config.Save();
            }

            if (!Enabled.Value)
            {
                Log.LogInfo($"{PluginName} is disabled in config.");
                return;
            }

            SessionLogWriter.InitializeIfEnabled(VerboseLog.Value);
            if (!string.IsNullOrEmpty(SessionLogWriter.CurrentLogPath))
            {
                Log.LogInfo($"Rolling session log -> {SessionLogWriter.CurrentLogPath}");
                SessionLogWriter.WriteLine("Init",
                    $"Config: hwy={HighwayCruiseSpeed.Value:0.#}, sec={SecondaryCruiseSpeed.Value:0.#}, dirt={DirtCruiseSpeed.Value:0.#}, " +
                    $"field={FieldCruiseSpeed.Value:0.#}, fieldMult={FieldCostMultiplier.Value:0.##}, budgetMs={PlanningBudgetMs.Value:0}, " +
                    $"fenceDetour={BreakableFenceDetourThresholdSec.Value:0.#}s");
            }

            var harmony = new Harmony(PluginGuid);
            HarmonyInstance = harmony;
            int applied = 0;
            int skipped = 0;

            Type[] patchTypes =
            {
                // 跨模组兼容协调（在所有代码模组加载完毕后、寻路建图前隔离冲突自动驾驶钩子）
                typeof(Patch_GameController_Awake_ModCompat),

                // 全局时间最优 + 强粘大马路寻路、联机区块知识同步与实时物理障碍扫描（不挂带 CancellationToken 的方法）
                typeof(Patch_AutopilotStreetLayer_StampChunk),
                typeof(Patch_VehicleAutopilot_StartPlan_LiveCapture),
                typeof(Patch_AutopilotRoutePlanner_Plan_GlobalOptimal),
                typeof(Patch_AutopilotRoutePlanner_InvalidateBaseGrid_Cache),

                // 回退兜底寻路、公路走廊与街道速度等级修正
                typeof(Patch_AutopilotRoutePlanner_GetBaseGrid),
                typeof(Patch_AutopilotRoutePlanner_CoarsePath),
                typeof(Patch_AutopilotRoutePlanner_BuildRoute),

                typeof(Patch_VehicleAutopilot_Fail_Log),
                typeof(Patch_VehicleAutopilot_SetDestination),
                typeof(Patch_VehicleAutopilot_ClearDestination),
                typeof(Patch_VehicleAutopilot_Drive),
                typeof(Patch_VehicleAutopilot_OnResumeFromManual),
                typeof(Patch_BasicVehicle_Update_DebugDump),
                typeof(Patch_DrivingPanel_ClosePanel_Overlay),
                typeof(Patch_VehicleAutopilot_ReleaseControl),
                typeof(Patch_VehicleAutopilot_OnDisable),
            };

            foreach (var patchType in patchTypes)
            {
                if (PatchOne(harmony, patchType))
                    applied++;
                else
                    skipped++;
            }

            try
            {
                AutopilotRoutePlanner.InvalidateBaseGrid();
            }
            catch
            {
                // 主场景尚未就绪时忽略
            }

            int hooked = harmony.GetPatchedMethods().Count();
            Log.LogInfo($"{PluginName} {PluginVersion}: {applied} patch group(s) applied, {skipped} skipped, {hooked} method(s) hooked.");
        }

        public override bool Unload()
        {
            AutopilotOverlay.CleanupOnUnload();
            HarmonyInstance?.UnpatchSelf();
            HarmonyInstance = null;
            GlobalOptimalPlanner.InvalidateCache();
            SessionLogWriter.Shutdown();
            return true;
        }

        private static bool PatchOne(Harmony harmony, Type patchType)
        {
            try
            {
                harmony.PatchAll(patchType);
                return true;
            }
            catch (Exception ex)
            {
                Logs?.LogWarning($"Patch {patchType.Name} skipped: {ex.Message}");
                SessionLogWriter.WriteLine("Warn", $"Patch {patchType.Name} skipped: {ex.Message}");
                return false;
            }
        }

        internal static bool IsChinese()
        {
            try
            {
                var settings = GameController.instance?.gameSettings;
                if (settings != null)
                    return settings.gameLanguage == GameLanguage.SimplifiedChinese;
            }
            catch
            {
                // 游戏尚未完成初始化时回退系统语言
            }

            return CultureInfo.CurrentUICulture.Name.StartsWith("zh", StringComparison.OrdinalIgnoreCase);
        }

        internal static string L(string zh, string en) => IsChinese() ? zh : en;

        internal static void Notify(string zh, string en, bool playSound = false)
        {
            try
            {
                if (SystemNotificationPanel._instance == null) return;
                SystemNotificationPanel.ShowNotificationSafe(L(zh, en), playSound);
            }
            catch (Exception ex)
            {
                LogOnce("notify", ex);
            }
        }

        internal static void LogVerbose(string message)
        {
            if (VerboseLog != null && VerboseLog.Value)
            {
                Logs?.LogInfo("[Verbose] " + message);
                SessionLogWriter.WriteLine("Info", message);
            }
        }

        internal static void LogOnce(string tag, Exception ex)
        {
            if (!LoggedErrorTags.Add(tag)) return;
            string line = $"[{tag}] {ex.GetType().Name}: {ex.Message}";
            Logs?.LogWarning(line);
            SessionLogWriter.WriteLine("Error", line);
        }
    }
}
