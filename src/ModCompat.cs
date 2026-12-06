using System;
using System.Collections.Generic;
using System.Reflection;
using HarmonyLib;
using UnityEngine;

namespace ZedZone.BetterAutopilot
{
    /// <summary>
    /// 跨模组兼容协调器：
    /// 1. 提供与原版 AutopilotSensors.IsFlimsyProp 一致的纯物理轻杂物判定，兼容任意内容模组新增物体，同时避免外部补丁放宽阈值后把树木与结实围栏误判为轻杂物；
    /// 2. 检测到《废土公路畅行修复》(ZedRoadFix, com.xiyue.zedzone.roadfix) 同装时，完整保留其修路、清残骸、路肩退树、大地图显色与路线预览功能，仅精准卸载其与本模组重叠的 6 处自动驾驶及底图改价 Harmony 补丁；
    /// 3. 检测到《通用自驾芯片》(Universal Autopilot Chip, local.zedzone.universalautopilot) 或同类驾驶模组 (local.zedzone.superautocar) 同装时，
    ///    完整保留芯片物品/合成/掉落、发动机舱芯片槽位 UI、驾驶面板开关、存档兼容序列化 (savecompat) 与电瓶耗电结算，仅按补丁方法名精准卸载重叠的寻路与行车接管钩子。
    /// </summary>
    internal static class ModCompat
    {
        private const string ZedRoadFixHarmonyId = "com.xiyue.zedzone.roadfix";
        private const string UniversalAutopilotHarmonyId = "local.zedzone.universalautopilot";
        private const string SuperAutocarHarmonyId = "local.zedzone.superautocar";
        private const float VanillaFlimsyMaxHp = 600f;
        private const float VanillaFlimsyMaxSize = 2.0f;

        // UniversalAutopilot / SuperAutocar 仅属于自动驾驶与寻路接管的补丁方法名白名单；
        // 芯片安装、电瓶耗电（ChipEnablePrefix / ChipDestinationPrefix / ChipAutopilotTick / ChipManualPowerTakeover / ChipTopSpeed）
        // 与独立存档兼容通道（local.zedzone.universalautopilot.savecompat）全部原样保留。
        private static readonly HashSet<string> ExternalDrivingPatchNames = new HashSet<string>(StringComparer.Ordinal)
        {
            "AutopilotPrefix",
            "DriveFinalizer",
            "RecoveryPrefix",
            "AutopilotDisabled",
            "ManualInputPrefix",
            "ManualInputPostfix",
            "ResetCheckedSession",
            "SensorsPrefix",
            "SpeedPrefix",
            "HoldPrefix",
            "HoldFinalizer",
            "RoadStartPrefix",
            "RoadStartFinalizer",
            "RoadBackgroundPrefix",
            "RoadDestinationPrefix",
            "RoadDestinationPostfix",
            "RoadForget",
            "RoadCancelPrefix",
            "RoadEnabledPostfix",
            "RoadPlanPrefix",
            "RoadPlanFinalizer",
            "RoadGridPostfix",
            "RoadNativeTestTick"
        };

        private static bool s_deconflictedInSession;
        private static bool s_loggedZedRoadFix;
        private static bool s_loggedUniversalAutopilot;
        private static bool s_loggedSuperAutocar;
        private static bool s_suppressedExternalOverlays;

        /// <summary>
        /// 按原版物理标准判定地形物体是否为可推开轻杂物（可破坏、默认血量不超过 600、碰撞箱最大边不超过 2.0m）。
        /// 仅读取通用物理属性，自动适配所有原版与第三方内容模组物体。
        /// </summary>
        internal static bool IsVanillaFlimsyProp(TerrainObjectAttr attr)
        {
            if (attr == null || !attr.destructible || attr.defaultHP > VanillaFlimsyMaxHp)
                return false;

            Vector2 sz = attr.colliderSize;
            return MathF.Max(MathF.Abs(sz.x), MathF.Abs(sz.y)) <= VanillaFlimsyMaxSize;
        }

        internal static void ResetSessionFlag()
        {
            s_deconflictedInSession = false;
        }

        internal static void EnsureDeconflictedOnce()
        {
            if (s_deconflictedInSession) return;
            DeconflictExternalAutopilotPatches();
        }

        /// <summary>
        /// 在所有代码模组完成加载后、寻路底图与载具自动驾驶启用前，精准隔离外部模组中与本模组冲突的驾驶与寻路补丁。
        /// </summary>
        internal static void DeconflictExternalAutopilotPatches()
        {
            var harmony = Plugin.HarmonyInstance;
            if (harmony == null) return;
            s_deconflictedInSession = true;

            bool touchedBaseGrid = false;
            DeconflictZedRoadFix(harmony, ref touchedBaseGrid);
            DeconflictUniversalOrSuperAutocar(harmony, ref touchedBaseGrid);

            if (touchedBaseGrid)
            {
                try
                {
                    AutopilotRoutePlanner.InvalidateBaseGrid();
                }
                catch
                {
                    // 地图底图尚未首次构建时忽略
                }
            }
        }

        private static void DeconflictZedRoadFix(Harmony harmony, ref bool touchedBaseGrid)
        {
            MethodBase buildGrid = AccessTools.Method(typeof(AutopilotRoutePlanner), nameof(AutopilotRoutePlanner.BuildBaseGrid),
                new[] { typeof(AutopilotRoutePlanner.Snapshot) });
            MethodBase getGrid = AccessTools.Method(typeof(AutopilotRoutePlanner), nameof(AutopilotRoutePlanner.GetBaseGrid),
                new[] { typeof(AutopilotRoutePlanner.Snapshot) });
            MethodBase lineAcceptable = AccessTools.Method(typeof(AutopilotRoutePlanner), nameof(AutopilotRoutePlanner.LineAcceptable));
            MethodBase isFlimsy = AccessTools.Method(typeof(AutopilotSensors), nameof(AutopilotSensors.IsFlimsyProp),
                new[] { typeof(TerrainObjectAttr) });
            MethodBase apAwake = AccessTools.Method(typeof(VehicleAutopilot), nameof(VehicleAutopilot.Awake));
            MethodBase apDrive = AccessTools.Method(typeof(VehicleAutopilot), nameof(VehicleAutopilot.Drive));

            MethodBase[] targets = { buildGrid, getGrid, lineAcceptable, isFlimsy, apAwake, apDrive };

            int removed = 0;
            foreach (MethodBase method in targets)
            {
                if (method == null) continue;
                try
                {
                    Patches info = Harmony.GetPatchInfo(method);
                    if (info == null || !HasOwner(info, ZedRoadFixHarmonyId))
                        continue;

                    harmony.Unpatch(method, HarmonyPatchType.All, ZedRoadFixHarmonyId);
                    removed++;
                    if (method == buildGrid || method == getGrid)
                        touchedBaseGrid = true;
                }
                catch (Exception ex)
                {
                    Plugin.LogOnce("compat_unpatch_zrf_" + method.Name, ex);
                }
            }

            if (removed > 0 && !s_loggedZedRoadFix)
            {
                s_loggedZedRoadFix = true;
                Plugin.Logs?.LogInfo(
                    $"[Compat] 检测到废土公路畅行修复 (ZedRoadFix)：已完整保留其修路、清残骸、路肩退树与地图显色功能，并由 Better Autopilot 接管 {removed} 处自动驾驶/底图代价钩子。");
            }
        }

        private static void DeconflictUniversalOrSuperAutocar(Harmony harmony, ref bool touchedBaseGrid)
        {
            var targets = new List<MethodBase>(24);
            CollectDeclaredMethods(targets, typeof(VehicleAutopilot),
                nameof(VehicleAutopilot.Drive),
                nameof(VehicleAutopilot.BeginRecovery),
                nameof(VehicleAutopilot.BeginTurnaround),
                nameof(VehicleAutopilot.OnDisable),
                nameof(VehicleAutopilot.ReportDriverInput),
                nameof(VehicleAutopilot.ReleaseControl),
                nameof(VehicleAutopilot.OnResumeFromManual),
                nameof(VehicleAutopilot.ApplySpeed),
                nameof(VehicleAutopilot.Hold),
                nameof(VehicleAutopilot.StartPlan),
                nameof(VehicleAutopilot.StartBackgroundReplan),
                nameof(VehicleAutopilot.SetDestination),
                nameof(VehicleAutopilot.ClearDestination),
                nameof(VehicleAutopilot.CancelPlan),
                nameof(VehicleAutopilot.SetEnabled));
            CollectDeclaredMethods(targets, typeof(AutopilotSensors),
                nameof(AutopilotSensors.Evaluate));
            CollectDeclaredMethods(targets, typeof(AutopilotRoutePlanner),
                nameof(AutopilotRoutePlanner.Plan),
                nameof(AutopilotRoutePlanner.GetBaseGrid));
            CollectDeclaredMethods(targets, typeof(GameController),
                nameof(GameController.Update));

            int removedUniversal = 0;
            int removedSuper = 0;
            var toRemove = new List<MethodInfo>(8);

            for (int i = 0; i < targets.Count; i++)
            {
                MethodBase method = targets[i];
                if (method == null) continue;
                try
                {
                    Patches info = Harmony.GetPatchInfo(method);
                    if (info == null) continue;

                    bool hasUniversal = HasOwner(info, UniversalAutopilotHarmonyId);
                    bool hasSuper = HasOwner(info, SuperAutocarHarmonyId);
                    if (!hasUniversal && !hasSuper) continue;

                    toRemove.Clear();
                    CollectMatchingPatchMethods(info.Prefixes, toRemove, ref removedUniversal, ref removedSuper);
                    CollectMatchingPatchMethods(info.Postfixes, toRemove, ref removedUniversal, ref removedSuper);
                    CollectMatchingPatchMethods(info.Transpilers, toRemove, ref removedUniversal, ref removedSuper);
                    CollectMatchingPatchMethods(info.Finalizers, toRemove, ref removedUniversal, ref removedSuper);

                    for (int k = 0; k < toRemove.Count; k++)
                        harmony.Unpatch(method, toRemove[k]);

                    if (toRemove.Count > 0 &&
                        method.DeclaringType == typeof(AutopilotRoutePlanner) &&
                        string.Equals(method.Name, nameof(AutopilotRoutePlanner.GetBaseGrid), StringComparison.Ordinal))
                    {
                        touchedBaseGrid = true;
                    }
                }
                catch (Exception ex)
                {
                    Plugin.LogOnce("compat_unpatch_uac_" + method.Name, ex);
                }
            }

            if (removedUniversal > 0 || removedSuper > 0)
            {
                SuppressExternalDebugOverlays(harmony);
            }

            if (removedUniversal > 0 && !s_loggedUniversalAutopilot)
            {
                s_loggedUniversalAutopilot = true;
                Plugin.Logs?.LogInfo(
                    $"[Compat] 检测到通用自驾芯片 (UniversalAutopilot)：已完整保留其芯片物品、发动机舱槽位、面板按钮、电瓶耗电与存档兼容，并由 Better Autopilot 接管 {removedUniversal} 处行车与寻路钩子（已静默其重复调试轨迹层）。");
            }

            if (removedSuper > 0 && !s_loggedSuperAutocar)
            {
                s_loggedSuperAutocar = true;
                Plugin.Logs?.LogInfo(
                    $"[Compat] 检测到 SuperAutocar：已由 Better Autopilot 精准接管 {removedSuper} 处行车与寻路钩子。");
            }
        }

        /// <summary>
        /// 屏蔽 UniversalAutopilot / SuperAutocar 在普通车上默认开启的重复观察计算与红黄蓝调试轨迹层，
        /// 既避免与本模组科幻 AR 引导箭头画面重叠，又省去无用的后台候选路径计算；不改写对方任何配置文件，也不影响其芯片 UI 刷新。
        /// </summary>
        private static void SuppressExternalDebugOverlays(Harmony harmony)
        {
            if (s_suppressedExternalOverlays || harmony == null) return;
            s_suppressedExternalOverlays = true;

            MethodInfo skipPrefix = AccessTools.Method(typeof(ModCompat), nameof(SkipExternalDebugOverlayPrefix));
            if (skipPrefix == null) return;

            string[] typeNames = { "SuperAutocar.UniversalPlugin", "SuperAutocar.Plugin" };
            string[] methodNames = { "UpdateDebugOverlay", "PumpObservation" };

            for (int t = 0; t < typeNames.Length; t++)
            {
                Type extType = AccessTools.TypeByName(typeNames[t]);
                if (extType == null) continue;

                for (int m = 0; m < methodNames.Length; m++)
                {
                    try
                    {
                        MethodInfo target = AccessTools.Method(extType, methodNames[m]);
                        if (target != null)
                            harmony.Patch(target, prefix: new HarmonyMethod(skipPrefix));
                    }
                    catch (Exception ex)
                    {
                        Plugin.LogOnce("compat_suppress_" + methodNames[m], ex);
                    }
                }

                try
                {
                    AccessTools.Method(extType, "ClearDebugOverlay")?.Invoke(null, null);
                }
                catch
                {
                    // 调试叠加尚未创建时忽略
                }
            }
        }

        private static bool SkipExternalDebugOverlayPrefix() => false;

        private static void CollectDeclaredMethods(List<MethodBase> sink, Type type, params string[] names)
        {
            if (type == null || names == null || names.Length == 0) return;
            const BindingFlags flags = BindingFlags.Public | BindingFlags.NonPublic |
                                       BindingFlags.Instance | BindingFlags.Static | BindingFlags.DeclaredOnly;
            MethodInfo[] methods = type.GetMethods(flags);
            for (int i = 0; i < methods.Length; i++)
            {
                MethodInfo m = methods[i];
                for (int j = 0; j < names.Length; j++)
                {
                    if (string.Equals(m.Name, names[j], StringComparison.Ordinal))
                    {
                        sink.Add(m);
                        break;
                    }
                }
            }
        }

        private static void CollectMatchingPatchMethods(
            IReadOnlyList<Patch> patches,
            List<MethodInfo> sink,
            ref int removedUniversal,
            ref int removedSuper)
        {
            if (patches == null || patches.Count == 0) return;
            for (int i = 0; i < patches.Count; i++)
            {
                Patch p = patches[i];
                if (p == null || p.PatchMethod == null) continue;
                bool isUniversal = string.Equals(p.owner, UniversalAutopilotHarmonyId, StringComparison.Ordinal);
                bool isSuper = !isUniversal && string.Equals(p.owner, SuperAutocarHarmonyId, StringComparison.Ordinal);
                if (!isUniversal && !isSuper) continue;
                if (!ExternalDrivingPatchNames.Contains(p.PatchMethod.Name)) continue;

                sink.Add(p.PatchMethod);
                if (isUniversal) removedUniversal++;
                else removedSuper++;
            }
        }

        private static bool HasOwner(Patches info, string ownerId)
        {
            if (info.Owners == null) return false;
            foreach (string owner in info.Owners)
            {
                if (string.Equals(owner, ownerId, StringComparison.Ordinal))
                    return true;
            }
            return false;
        }
    }

    [HarmonyPatch(typeof(GameController), nameof(GameController.Awake))]
    internal static class Patch_GameController_Awake_ModCompat
    {
        [HarmonyPostfix]
        private static void Postfix()
        {
            ModCompat.ResetSessionFlag();
            ModCompat.DeconflictExternalAutopilotPatches();
        }
    }
}
