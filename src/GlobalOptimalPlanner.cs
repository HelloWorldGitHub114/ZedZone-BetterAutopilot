using System;
using System.Collections.Generic;
using System.Diagnostics;
using HarmonyLib;
using Il2CppInterop.Runtime;
using UnityEngine;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot
{
    /// <summary>
    /// 车辆全局最优宽净空寻路器 Unity IL2CPP 适配层：
    /// 1. 将游戏 SnapShot / Grid 底图缓存为纯 C# GlobalPlanGrid（含双距离场），通过单次原生 Span 整块拷贝避免百万级 GCHandle 全局锁争用，并在同图复用缓冲区避免 LOH 垃圾；
    /// 2. 统一委托给 Core.GlobalOptimalCore.Plan 执行寻路，消除“仿真与实机各写一套”的分裂；
    /// 3. 行驶中重算先通过 GlobalOptimalCore.ShouldAcceptReplacement 评估，拒掉比现行路线更差的折返重规划。
    /// </summary>
    internal static class GlobalOptimalPlanner
    {
        private sealed class CachedFieldData
        {
            public IntPtr GridPtr;
            public IntPtr ExtraCostPtr;
            public int InvalidateCounter;
            public int AppliedStamps;
            public GlobalPlanGrid Grid;
        }

        private static readonly object CacheLock = new object();
        private static readonly object PlanExecLock = new object();
        private static CachedFieldData s_cache;

        [ThreadStatic]
        internal static int InGlobalPlannerDepth;

        internal static GlobalPlanGrid CurrentGrid
        {
            get { lock (CacheLock) return s_cache?.Grid; }
        }

        internal static void InvalidateCache()
        {
            lock (CacheLock)
            {
                s_cache = null;
            }
            LivePhysicsScanner.ClearPersistentMemory();
            WorldKnowledgeCache.Invalidate();
            UnityAutopilotBridge.ClearStaticColliderCache();
        }

        private static GlobalPlanGrid GetOrBuildFields(AutopilotRoutePlanner.Snapshot snap, AutopilotRoutePlanner.Grid baseGrid)
        {
            IntPtr ptr = IL2CPP.Il2CppObjectBaseToPtr(baseGrid);
            IntPtr extraCostPtr = baseGrid.extraCost != null ? IL2CPP.Il2CppObjectBaseToPtr(baseGrid.extraCost) : IntPtr.Zero;
            int inv = baseGrid.invalidateCounter;
            int stamps = baseGrid.appliedStamps;

            CachedFieldData existing;
            lock (CacheLock)
            {
                existing = s_cache;
                if (existing != null &&
                    existing.GridPtr == ptr &&
                    existing.ExtraCostPtr == extraCostPtr &&
                    existing.InvalidateCounter == inv &&
                    existing.AppliedStamps == stamps)
                {
                    return existing.Grid;
                }
            }

            int w = baseGrid.width;
            int h = baseGrid.height;
            int n = w * h;
            if (w <= 0 || h <= 0 || n <= 0 || baseGrid.cost == null || baseGrid.cost.Length < n)
                return null;

            var srcCost = baseGrid.cost;
            var srcTier = baseGrid.tier;
            var srcStreet = baseGrid.street;
            var srcComp = baseGrid.component;
            var srcObs = (snap?.layer?.obstacleTiles != null && snap.layer.obstacleTiles.Length >= n)
                ? snap.layer.obstacleTiles
                : (baseGrid.layer?.obstacleTiles != null && baseGrid.layer.obstacleTiles.Length >= n
                    ? baseGrid.layer.obstacleTiles
                    : null);

            // 同图仅 appliedStamps 增长时原地复用全部托管数组并刷新距离场，零 LOH 大对象分配
            if (existing != null &&
                existing.Grid != null &&
                existing.GridPtr == ptr &&
                existing.ExtraCostPtr == extraCostPtr &&
                existing.InvalidateCounter == inv &&
                existing.Grid.Width == w &&
                existing.Grid.Height == h)
            {
                GlobalPlanGrid reuse = existing.Grid;
                CopyGridArrays(n, srcCost, srcTier, srcStreet, srcComp, srcObs,
                    reuse.BaseCost, reuse.Tier, reuse.Street, reuse.Component, reuse.ObstacleTiles);
                reuse.RefreshStaticFieldsInPlace();
                lock (CacheLock)
                {
                    existing.AppliedStamps = stamps;
                }
                return reuse;
            }

            float[] baseCost = new float[n];
            byte[] tier = new byte[n];
            byte[] street = new byte[n];
            int[] comp = new int[n];
            byte[] obs = new byte[n];

            CopyGridArrays(n, srcCost, srcTier, srcStreet, srcComp, srcObs, baseCost, tier, street, comp, obs);

            float[] hardDist = GlobalPlanGrid.BuildHardDistanceField(w, h, baseCost);
            float[] roadDist = GlobalPlanGrid.BuildRoadDistanceField(w, h, baseCost, tier, street);

            Vector2 cell0 = AutopilotRoutePlanner.CellCenter(snap, baseGrid, 0);
            var grid = new GlobalPlanGrid(w, h, cell0.x, cell0.y, baseCost, tier, street, comp, obs, hardDist, roadDist);

            lock (CacheLock)
            {
                s_cache = new CachedFieldData
                {
                    GridPtr = ptr,
                    ExtraCostPtr = extraCostPtr,
                    InvalidateCounter = inv,
                    AppliedStamps = stamps,
                    Grid = grid
                };
            }
            return grid;
        }

        private static void CopyGridArrays(
            int n,
            Il2CppInterop.Runtime.InteropTypes.Arrays.Il2CppStructArray<float> srcCost,
            Il2CppInterop.Runtime.InteropTypes.Arrays.Il2CppStructArray<byte> srcTier,
            Il2CppInterop.Runtime.InteropTypes.Arrays.Il2CppStructArray<byte> srcStreet,
            Il2CppInterop.Runtime.InteropTypes.Arrays.Il2CppStructArray<int> srcComp,
            Il2CppInterop.Runtime.InteropTypes.Arrays.Il2CppStructArray<byte> srcObs,
            float[] dstCost,
            byte[] dstTier,
            byte[] dstStreet,
            int[] dstComp,
            byte[] dstObs)
        {
            // Il2CppStructArray<T>[i] 每次逐元素索引都会两次调用 il2cpp_gchandle_get_target 抢占 libil2cpp 全局锁，
            // 百万级大地图上会把游戏主线程活活饿死数秒；改用单次 AsSpan().CopyTo 走 SIMD 整块内存拷贝。
            srcCost.AsSpan().Slice(0, n).CopyTo(dstCost);

            if (srcTier != null && srcTier.Length >= n)
                srcTier.AsSpan().Slice(0, n).CopyTo(dstTier);
            else
                Array.Clear(dstTier, 0, n);

            if (srcStreet != null && srcStreet.Length >= n)
                srcStreet.AsSpan().Slice(0, n).CopyTo(dstStreet);
            else
                Array.Clear(dstStreet, 0, n);

            if (srcComp != null && srcComp.Length >= n)
                srcComp.AsSpan().Slice(0, n).CopyTo(dstComp);
            else
                Array.Clear(dstComp, 0, n);

            if (srcObs != null && srcObs.Length >= n)
                srcObs.AsSpan().Slice(0, n).CopyTo(dstObs);
            else
                Array.Clear(dstObs, 0, n);
        }

        internal static bool TryPlanGlobalOptimal(
            AutopilotRoutePlanner.Snapshot snap,
            Vector2 start,
            Vector2 goal,
            out AutopilotPlanResult result)
        {
            result = null;
            if (snap == null || snap.profile != PlanProfile.Car)
                return false;

            var token = snap.token;
            if (token.IsCancellationRequested)
            {
                Plugin.LogVerbose("[Plan] snap.token was already cancelled on entry; deferring to vanilla.");
                return false;
            }

            // 后台线程串行保护原地复用缓冲，完全不阻塞 Unity 主线程
            lock (PlanExecLock)
            {
                if (token.IsCancellationRequested)
                {
                    result = MakeCancelledResult(0f);
                    return true;
                }

                var prepSw = Stopwatch.StartNew();

                // 注：AutopilotRoutePlanner.ComputeCell 已将 snap.extraCost（例如二岛铁路避让倍率）直接烘焙进 baseGrid.cost，
                // 因此不再因 extraCost != null 放弃全局最优规划器。
                AutopilotRoutePlanner.Grid baseGrid;
                InGlobalPlannerDepth++;
                try
                {
                    baseGrid = AutopilotRoutePlanner.GetBaseGrid(snap);
                }
                finally
                {
                    InGlobalPlannerDepth--;
                }
                if (baseGrid == null)
                {
                    Plugin.LogVerbose("[Plan] GetBaseGrid returned null; deferring to vanilla.");
                    return false;
                }

                GlobalPlanGrid grid = GetOrBuildFields(snap, baseGrid);
                if (grid == null)
                {
                    Plugin.LogVerbose("[Plan] GetOrBuildFields returned null; deferring to vanilla.");
                    return false;
                }

                LivePhysicsMap liveMap = LivePhysicsScanner.TryGetForStart(start);
                WorldKnowledgeCache.WaitForInitialDiskScan(1500, () => token.IsCancellationRequested);
                if (token.IsCancellationRequested)
                {
                    result = MakeCancelledResult((float)prepSw.Elapsed.TotalMilliseconds);
                    return true;
                }
                WorldKnowledgeSnapshot worldSnap = WorldKnowledgeCache.TryGetSnapshot();

                List<int> penaltyList = null;
                var srcPen = snap.penaltyCells;
                if (srcPen != null && srcPen.Length > 0)
                {
                    ReadOnlySpan<int> penSpan = srcPen.AsSpan();
                    penaltyList = new List<int>(penSpan.Length);
                    for (int i = 0; i < penSpan.Length; i++)
                        penaltyList.Add(penSpan[i]);
                }

                AutopilotRoutePlanner.CenterIndex centerIdx = null;
                try
                {
                    centerIdx = AutopilotRoutePlanner.GetCenterIndex(snap);
                }
                catch
                {
                    // CenterIndex 不可用时仅依靠双距离场居中
                }

                CenterSnapFunc snapCenter = null;
                if (centerIdx != null)
                {
                    snapCenter = (Vec2 wp, float maxRadius, out Vec2 snapped) =>
                    {
                        Vector2 c = Vector2.zero;
                        if (centerIdx.TryNearest(new Vector2(wp.X, wp.Y), maxRadius, out c))
                        {
                            snapped = new Vec2(c.x, c.y);
                            return true;
                        }
                        snapped = default;
                        return false;
                    };
                }

                prepSw.Stop();
                float prepMs = (float)prepSw.Elapsed.TotalMilliseconds;

                float rawHwy = Plugin.HighwayCruiseSpeed != null ? Math.Clamp(Plugin.HighwayCruiseSpeed.Value, 8f, 24f) : 20.0f;
                float rawSec = Plugin.SecondaryCruiseSpeed != null ? Math.Clamp(Plugin.SecondaryCruiseSpeed.Value, 7f, 22f) : 18.0f;
                var cfg = new GlobalPlanConfig
                {
                    VehicleTopSpeed = LivePhysicsScanner.TryGetLastVehicleTopSpeed(),
                    HighwaySpeed = Math.Max(rawHwy, rawSec),
                    SecondarySpeed = rawSec,
                    DirtSpeed = Plugin.DirtCruiseSpeed != null ? Math.Clamp(Plugin.DirtCruiseSpeed.Value, 6f, 18f) : 14.0f,
                    FieldSpeed = Plugin.FieldCruiseSpeed != null ? Math.Clamp(Plugin.FieldCruiseSpeed.Value, 4f, 16f) : 12.5f,
                    PreferRoads = Plugin.PreferRoadsOverForest == null || Plugin.PreferRoadsOverForest.Value,
                    OffroadMult = Plugin.FieldCostMultiplier != null ? Math.Clamp(Plugin.FieldCostMultiplier.Value, 1.0f, 12.0f) : 4.0f,
                    ClearanceWeight = Plugin.ClearancePreferenceWeight != null ? Math.Clamp(Plugin.ClearancePreferenceWeight.Value, 0.2f, 3.0f) : 1.0f,
                    PlanningBudgetMs = Plugin.PlanningBudgetMs != null ? Math.Clamp(Plugin.PlanningBudgetMs.Value, 50f, 1200f) : 650f,
                    BackwardsHeadingPenaltySec = UnityAutopilotBridge.GetBackwardsPenaltySecForGoal(goal),
                    BreakableFenceDetourSec = Plugin.BreakableFenceDetourThresholdSec != null
                        ? Math.Clamp(Plugin.BreakableFenceDetourThresholdSec.Value, 0f, 300f)
                        : 0f
                };

                GlobalPlanResult planRes = GlobalOptimalCore.Plan(
                    grid,
                    new Vec2(start.x, start.y),
                    new Vec2(goal.x, goal.y),
                    cfg,
                    liveMap,
                    worldSnap,
                    penaltyList,
                    snapCenter,
                    () => token.IsCancellationRequested);

                if (planRes == null)
                {
                    Plugin.LogVerbose("[Plan] GlobalOptimalCore.Plan returned null (out of grid or unreachable); deferring to vanilla.");
                    return false;
                }

                if (planRes.Cancelled)
                {
                    result = MakeCancelledResult(planRes.ElapsedMs);
                    return true;
                }

                if (planRes.TimedOut)
                {
                    if (UnityAutopilotBridge.TryGetActiveReplanContext(goal, out _, out _, out _, out bool activeForce, out _) && !activeForce)
                    {
                        Plugin.LogVerbose($"Global optimal planner exceeded {cfg.PlanningBudgetMs:0}ms budget (expanded={planRes.Expanded}); retaining active route.");
                        result = MakeCancelledResult(planRes.ElapsedMs);
                        return true;
                    }
                    Plugin.LogVerbose($"Global optimal planner exceeded {cfg.PlanningBudgetMs:0}ms budget (expanded={planRes.Expanded}); falling back to vanilla.");
                    return false;
                }

                if (planRes.Route == null || planRes.Route.Points.Count < 2)
                {
                    Plugin.LogVerbose("[Plan] GlobalOptimalCore returned empty/short route; deferring to vanilla.");
                    return false;
                }

                // 行驶中重算先经统一替代防抖评估：若未偏航且未被堵死，且新路线更差/反方向掉头则取消此次覆盖；
                // 若原路线因封闭围墙停在外围而新路线恢复直达或明显更靠近真实终点，则无条件放行替换。
                if (UnityAutopilotBridge.TryGetActiveReplanContext(goal, out var activeRoute, out float progressS, out Vec2 activeFwd, out bool forceReplace, out bool activeIsPartial))
                {
                    Vec2 vehFwd = (liveMap != null && liveMap.VehicleForward.sqrMagnitude > 0.25f)
                        ? new Vec2(liveMap.VehicleForward.x, liveMap.VehicleForward.y)
                        : activeFwd;
                    Vec2 rawGoalCore = new Vec2(goal.x, goal.y);
                    float goalImproveM = Vec2.Distance(activeRoute.Goal, rawGoalCore) - Vec2.Distance(planRes.AdjustedGoal, rawGoalCore);
                    if (!GlobalOptimalCore.ShouldAcceptReplacement(
                        activeRoute,
                        progressS,
                        new Vec2(start.x, start.y),
                        vehFwd,
                        planRes.Route,
                        forceReplace,
                        activeIsPartial,
                        planRes.IsPartial,
                        goalImproveM))
                    {
                        Plugin.LogVerbose(
                            $"[Plan] Rejecting worse mid-drive replan: cand={planRes.Route.Length:F0}m ({planRes.EstimatedSeconds:F1}s), " +
                            $"active={activeRoute.Length:F0}m (s={progressS:F0}, est={activeRoute.EstimatedSeconds:F1}s), force={forceReplace}.");
                        result = MakeCancelledResult(planRes.ElapsedMs);
                        return true;
                    }
                }

                var route = new AutopilotRoute();
                route.destination = new Vector2(planRes.AdjustedGoal.X, planRes.AdjustedGoal.Y);
                var pts = planRes.Route.Points;
                var tiers = planRes.Route.RoadTiers;
                for (int i = 0; i < pts.Count; i++)
                    route.Add(new Vector2(pts[i].X, pts[i].Y), tiers[i]);
                route.RebuildArc();

                UnityAutopilotBridge.NotifyPlannedDuration(
                    goal, route.points.Count, planRes.EstimatedSeconds,
                    planRes.Route.AllowBreakableCrossing, planRes.IsPartial, planRes.WorldRevision);

                Plugin.LogVerbose(
                    $"Global optimal route ready: {route.Length:F0}m, {route.points.Count} pts, partial={planRes.IsPartial}, " +
                    $"pass2={planRes.UsedPass2}, breakable={planRes.Route.AllowBreakableCrossing}, " +
                    $"estTime={planRes.EstimatedSeconds:F1}s, topSpd={cfg.VehicleTopSpeed:F1}, expanded={planRes.Expanded}, liveHard={liveMap?.HardBlockedCount ?? 0}, " +
                    $"worldCells={worldSnap?.CellCount ?? 0}, extraCost={snap.extraCost != null}, prep={prepMs:F1}ms, plan={planRes.ElapsedMs:F1}ms.");

                result = new AutopilotPlanResult
                {
                    success = true,
                    partial = planRes.IsPartial,
                    cancelled = false,
                    route = route,
                    error = null,
                    planMilliseconds = planRes.ElapsedMs,
                    expanded = planRes.Expanded,
                    corridorPass = 0
                };
                return true;
            }
        }

        private static AutopilotPlanResult MakeCancelledResult(float ms)
        {
            return new AutopilotPlanResult
            {
                success = false,
                partial = false,
                cancelled = true,
                route = null,
                error = null,
                planMilliseconds = ms,
                expanded = 0,
                corridorPass = 0
            };
        }
    }

    /// <summary>
    /// 接管车辆规划主入口 AutopilotRoutePlanner.Plan（仅 PlanProfile.Car 生效），
    /// 启用全局时间最优宽净空寻路；超时、取消或步行路线无缝放行原版规划器。
    /// </summary>
    [HarmonyPatch(typeof(AutopilotRoutePlanner), nameof(AutopilotRoutePlanner.Plan),
        typeof(AutopilotRoutePlanner.Snapshot), typeof(Vector2), typeof(Vector2))]
    internal static class Patch_AutopilotRoutePlanner_Plan_GlobalOptimal
    {
        [HarmonyPrefix]
        private static bool Prefix(
            AutopilotRoutePlanner.Snapshot snap,
            Vector2 start,
            Vector2 goal,
            ref AutopilotPlanResult __result)
        {
            if (snap == null || snap.profile != PlanProfile.Car)
                return true;
            if (Plugin.EnableGlobalOptimalPlanner == null || !Plugin.EnableGlobalOptimalPlanner.Value)
                return true;

            try
            {
                Plugin.LogVerbose($"[Plan] enter car plan start=({start.x:F1},{start.y:F1}) -> goal=({goal.x:F1},{goal.y:F1})");
                if (GlobalOptimalPlanner.TryPlanGlobalOptimal(snap, start, goal, out var optimal))
                {
                    __result = optimal;
                    return false;
                }
                Plugin.LogVerbose("[Plan] TryPlanGlobalOptimal returned false; falling back to vanilla.");
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("global_optimal_plan", ex);
            }

            return true;
        }
    }

    [HarmonyPatch(typeof(AutopilotRoutePlanner), nameof(AutopilotRoutePlanner.InvalidateBaseGrid))]
    internal static class Patch_AutopilotRoutePlanner_InvalidateBaseGrid_Cache
    {
        [HarmonyPostfix]
        private static void Postfix()
        {
            GlobalOptimalPlanner.InvalidateCache();
        }
    }
}
