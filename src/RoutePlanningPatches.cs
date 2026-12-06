using System;
using System.Collections.Generic;
using HarmonyLib;
using Il2CppInterop.Runtime;
using Il2CppInterop.Runtime.InteropTypes.Arrays;
using UnityEngine;

namespace ZedZone.BetterAutopilot
{
    /// <summary>
    /// 车辆全局寻路、真实公路边界连通走廊与终态路线防切弯工具：
    /// 所有操作严格隔离在车辆规划分支（PlanProfile.Car / !walk），不污染步行寻路与原版共享底图，
    /// 且完全在规划线程快照上运行，不接触 Unity 物理 API。
    /// </summary>
    internal static class RouteGridHelper
    {
        private static readonly object CarGridLock = new object();
        private static IntPtr s_sourceGridPtr;
        private static int s_sourceInvalidateCounter = -1;
        private static int s_sourceAppliedStamps = -1;
        private static float s_cachedFieldMult = -1f;
        private static AutopilotRoutePlanner.Grid s_carGrid;

        internal static bool IsRoadOrStreet(AutopilotRoutePlanner.Grid grid, int index)
        {
            if (grid == null || index < 0) return false;
            var tiers = grid.tier;
            if (tiers != null && index < tiers.Length && tiers[index] >= 1)
                return true;
            var streets = grid.street;
            if (streets != null && index < streets.Length && streets[index] != 0)
                return true;
            return false;
        }

        internal static bool IsPassableRoad(AutopilotRoutePlanner.Grid grid, int index)
        {
            if (!IsRoadOrStreet(grid, index)) return false;
            var costs = grid.cost;
            if (costs == null || index >= costs.Length) return false;
            float c = costs[index];
            return !float.IsPositiveInfinity(c) && !float.IsNaN(c);
        }

        /// <summary>
        /// 为车辆规划构造派生网格：共享原版全部只读几何与路网层，仅复制并调整车辆专用 cost 与 chunkMinCost。
        /// 步行规划始终直接读取原版共享底图，不受影响。
        /// </summary>
        internal static AutopilotRoutePlanner.Grid GetOrBuildCarGrid(AutopilotRoutePlanner.Grid baseGrid)
        {
            if (baseGrid == null || baseGrid.cost == null) return baseGrid;

            // 回退原版规划器时将野外倍率上限限制在 1.6x，避免原版无时间预算的 A* 在树林起点退化为全图广度遍历卡死在“正在规划中”
            float fieldMult = Plugin.FieldCostMultiplier != null
                ? Math.Clamp(Plugin.FieldCostMultiplier.Value, 1.0f, 1.6f)
                : 1.6f;
            if (fieldMult <= 1.01f)
                return baseGrid;

            IntPtr ptr = IL2CPP.Il2CppObjectBaseToPtr(baseGrid);
            int invCounter = baseGrid.invalidateCounter;
            int stamps = baseGrid.appliedStamps;

            lock (CarGridLock)
            {
                if (s_carGrid != null &&
                    s_sourceGridPtr == ptr &&
                    s_sourceInvalidateCounter == invCounter &&
                    s_sourceAppliedStamps == stamps &&
                    Math.Abs(s_cachedFieldMult - fieldMult) < 0.001f)
                {
                    return s_carGrid;
                }

                int totalCells = baseGrid.cost.Length;
                var carCosts = new Il2CppStructArray<float>(totalCells);
                ReadOnlySpan<float> baseCosts = baseGrid.cost.AsSpan();
                ReadOnlySpan<byte> tiers = baseGrid.tier != null ? baseGrid.tier.AsSpan() : ReadOnlySpan<byte>.Empty;
                ReadOnlySpan<byte> streets = baseGrid.street != null ? baseGrid.street.AsSpan() : ReadOnlySpan<byte>.Empty;
                Span<float> dstCosts = carCosts.AsSpan();

                for (int i = 0; i < totalCells; i++)
                {
                    float c = baseCosts[i];
                    if (!float.IsPositiveInfinity(c) && !float.IsNaN(c))
                    {
                        bool road = (i < tiers.Length && tiers[i] >= 1) ||
                                    (i < streets.Length && streets[i] != 0);
                        if (!road)
                            c *= fieldMult;
                    }
                    dstCosts[i] = c;
                }

                int cw = baseGrid.chunkCountX;
                int chunkCount = baseGrid.chunkMinCost != null ? baseGrid.chunkMinCost.Length : 0;
                var carChunkMin = new Il2CppStructArray<float>(chunkCount);
                Span<float> dstChunkMin = carChunkMin.AsSpan();
                int w = baseGrid.width;
                int h = baseGrid.height;
                ReadOnlySpan<int> minXArr = baseGrid.chunkCellMinX != null ? baseGrid.chunkCellMinX.AsSpan() : ReadOnlySpan<int>.Empty;
                ReadOnlySpan<int> maxXArr = baseGrid.chunkCellMaxX != null ? baseGrid.chunkCellMaxX.AsSpan() : ReadOnlySpan<int>.Empty;
                ReadOnlySpan<int> minYArr = baseGrid.chunkCellMinY != null ? baseGrid.chunkCellMinY.AsSpan() : ReadOnlySpan<int>.Empty;
                ReadOnlySpan<int> maxYArr = baseGrid.chunkCellMaxY != null ? baseGrid.chunkCellMaxY.AsSpan() : ReadOnlySpan<int>.Empty;

                for (int ci = 0; ci < chunkCount; ci++)
                {
                    float best = float.PositiveInfinity;
                    if (cw > 0 && !minXArr.IsEmpty && !maxXArr.IsEmpty && !minYArr.IsEmpty && !maxYArr.IsEmpty)
                    {
                        // chunkCellMinX/MaxX 按区块列号 cx 索引，chunkCellMinY/MaxY 按区块行号 cy 索引
                        int cx = ci % cw;
                        int cy = ci / cw;
                        if (cx < minXArr.Length && cx < maxXArr.Length && cy < minYArr.Length && cy < maxYArr.Length)
                        {
                            int x0 = Math.Max(0, minXArr[cx]);
                            int x1 = Math.Min(w - 1, maxXArr[cx]);
                            int y0 = Math.Max(0, minYArr[cy]);
                            int y1 = Math.Min(h - 1, maxYArr[cy]);

                            for (int y = y0; y <= y1; y++)
                            {
                                int row = y * w;
                                for (int x = x0; x <= x1; x++)
                                {
                                    float c = dstCosts[row + x];
                                    if (c < best) best = c;
                                }
                            }
                        }
                    }
                    dstChunkMin[ci] = best;
                }

                var derived = new AutopilotRoutePlanner.Grid
                {
                    width = baseGrid.width,
                    height = baseGrid.height,
                    cost = carCosts,
                    tier = baseGrid.tier,
                    street = baseGrid.street,
                    component = baseGrid.component,
                    chunkCountX = baseGrid.chunkCountX,
                    chunkCountY = baseGrid.chunkCountY,
                    cellChunkX = baseGrid.cellChunkX,
                    cellChunkY = baseGrid.cellChunkY,
                    chunkCellMinX = baseGrid.chunkCellMinX,
                    chunkCellMaxX = baseGrid.chunkCellMaxX,
                    chunkCellMinY = baseGrid.chunkCellMinY,
                    chunkCellMaxY = baseGrid.chunkCellMaxY,
                    chunkMinCost = carChunkMin,
                    layer = baseGrid.layer,
                    road = baseGrid.road,
                    ocean = baseGrid.ocean,
                    invalidateCounter = invCounter,
                    extraCost = baseGrid.extraCost,
                    appliedStamps = stamps
                };

                s_sourceGridPtr = ptr;
                s_sourceInvalidateCounter = invCounter;
                s_sourceAppliedStamps = stamps;
                s_cachedFieldMult = fieldMult;
                s_carGrid = derived;

                Plugin.LogVerbose($"Built vehicle-only derived grid ({baseGrid.width}x{baseGrid.height}, fieldMult={fieldMult:0.##}, stamps={stamps}).");
                return derived;
            }
        }

        /// <summary>
        /// 检测两个相邻区块的共享边界上是否存在真实首尾相连的可通行道路格，返回该连接的最优道路代价；
        /// 若无道路跨越边界，返回 +Infinity。
        /// </summary>
        internal static float EvaluateRoadBoundaryCost(
            AutopilotRoutePlanner.Grid grid,
            int chunkA,
            int chunkB,
            int dx,
            int dy)
        {
            int w = grid.width;
            int h = grid.height;
            int cw = grid.chunkCountX;
            var minX = grid.chunkCellMinX;
            var maxX = grid.chunkCellMaxX;
            var minY = grid.chunkCellMinY;
            var maxY = grid.chunkCellMaxY;
            if (cw <= 0 || minX == null || maxX == null || minY == null || maxY == null)
                return float.PositiveInfinity;

            int ax = chunkA % cw;
            int ay = chunkA / cw;
            int bx = chunkB % cw;
            int by = chunkB / cw;
            if (ax < 0 || ax >= minX.Length || ax >= maxX.Length ||
                bx < 0 || bx >= minX.Length || bx >= maxX.Length ||
                ay < 0 || ay >= minY.Length || ay >= maxY.Length ||
                by < 0 || by >= minY.Length || by >= maxY.Length)
                return float.PositiveInfinity;

            float bestRoadCost = float.PositiveInfinity;

            if (dx != 0)
            {
                // 左右相邻区块：检查共享竖直边界
                int edgeAx = dx > 0 ? maxX[ax] : minX[ax];
                int edgeBx = edgeAx + dx;
                if (edgeAx < 0 || edgeAx >= w || edgeBx < 0 || edgeBx >= w)
                    return float.PositiveInfinity;

                int y0 = Math.Max(0, Math.Max(minY[ay], minY[by]));
                int y1 = Math.Min(h - 1, Math.Min(maxY[ay], maxY[by]));
                for (int y = y0; y <= y1; y++)
                {
                    int ia = y * w + edgeAx;
                    int ib = y * w + edgeBx;
                    if (IsPassableRoad(grid, ia) && IsPassableRoad(grid, ib))
                    {
                        float pairCost = 0.5f * (grid.cost[ia] + grid.cost[ib]);
                        if (pairCost < bestRoadCost) bestRoadCost = pairCost;
                    }
                }
            }
            else if (dy != 0)
            {
                // 上下相邻区块：检查共享水平边界
                int edgeAy = dy > 0 ? maxY[ay] : minY[ay];
                int edgeBy = edgeAy + dy;
                if (edgeAy < 0 || edgeAy >= h || edgeBy < 0 || edgeBy >= h)
                    return float.PositiveInfinity;

                int x0 = Math.Max(0, Math.Max(minX[ax], minX[bx]));
                int x1 = Math.Min(w - 1, Math.Min(maxX[ax], maxX[bx]));
                for (int x = x0; x <= x1; x++)
                {
                    int ia = edgeAy * w + x;
                    int ib = edgeBy * w + x;
                    if (IsPassableRoad(grid, ia) && IsPassableRoad(grid, ib))
                    {
                        float pairCost = 0.5f * (grid.cost[ia] + grid.cost[ib]);
                        if (pairCost < bestRoadCost) bestRoadCost = pairCost;
                    }
                }
            }

            return bestRoadCost;
        }
    }

    /// <summary>
    /// 仅在车辆规划（PlanProfile.Car）时返回车辆专用派生底图，使提高野外代价不污染步行寻路。
    /// </summary>
    [HarmonyPatch(typeof(AutopilotRoutePlanner), nameof(AutopilotRoutePlanner.GetBaseGrid),
        typeof(AutopilotRoutePlanner.Snapshot))]
    internal static class Patch_AutopilotRoutePlanner_GetBaseGrid
    {
        [HarmonyPostfix]
        private static void Postfix(
            AutopilotRoutePlanner.Snapshot snap,
            ref AutopilotRoutePlanner.Grid __result)
        {
            if (GlobalOptimalPlanner.InGlobalPlannerDepth > 0)
                return;
            if (snap == null || snap.profile != PlanProfile.Car || __result == null)
                return;
            if (Plugin.PreferRoadsOverForest == null || !Plugin.PreferRoadsOverForest.Value)
                return;

            try
            {
                __result = RouteGridHelper.GetOrBuildCarGrid(__result);
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("get_base_grid_car", ex);
            }
        }
    }

    /// <summary>
    /// 车辆粗走廊规划升级：
    /// 原版 CoarsePath 仅看每个区块内的最低单格代价，导致“边缘擦到一格公路的整片树林”看起来和高速公路一样便宜；
    /// 此处改为校验相邻区块共享边界上是否真正存在连通公路，优先构造绕林走公路的真实连通走廊，
    /// 无连通公路或绕行超出上限时平滑退回原版走廊。
    /// </summary>
    [HarmonyPatch(typeof(AutopilotRoutePlanner), nameof(AutopilotRoutePlanner.CoarsePath),
        typeof(AutopilotRoutePlanner.Grid), typeof(int), typeof(int), typeof(bool))]
    internal static class Patch_AutopilotRoutePlanner_CoarsePath
    {
        private static readonly int[] DirX = { 1, -1, 0, 0 };
        private static readonly int[] DirY = { 0, 0, 1, -1 };

        [HarmonyPrefix]
        private static bool Prefix(
            AutopilotRoutePlanner.Grid grid,
            int startChunk,
            int goalChunk,
            bool walk,
            ref Il2CppSystem.Collections.Generic.List<int> __result)
        {
            if (walk) return true;
            if (Plugin.PreferRoadsOverForest == null || !Plugin.PreferRoadsOverForest.Value)
                return true;
            if (grid == null || grid.chunkMinCost == null)
                return true;

            try
            {
                int cw = grid.chunkCountX;
                int ch = grid.chunkCountY;
                int total = cw * ch;
                if (cw <= 0 || ch <= 0 || total <= 0 ||
                    startChunk < 0 || startChunk >= total ||
                    goalChunk < 0 || goalChunk >= total ||
                    startChunk == goalChunk)
                    return true;

                int sx = startChunk % cw;
                int sy = startChunk / cw;
                int gx = goalChunk % cw;
                int gy = goalChunk / cw;
                int manhattan = Math.Abs(gx - sx) + Math.Abs(gy - sy);
                if (manhattan <= 1)
                    return true;

                float fieldMult = Plugin.FieldCostMultiplier != null
                    ? Math.Clamp(Plugin.FieldCostMultiplier.Value, 1.0f, 8.0f)
                    : 2.0f;
                float offroadEdgeCost = 4.0f * fieldMult;

                var dist = new float[total];
                var parent = new int[total];
                var closed = new bool[total];
                for (int i = 0; i < total; i++)
                {
                    dist[i] = float.PositiveInfinity;
                    parent[i] = -1;
                }

                // 区块图节点数通常仅数百个，轻量优先队列 A* 耗时不到 0.2ms
                var heap = new PriorityQueue<int, float>();
                dist[startChunk] = 0f;
                heap.Enqueue(startChunk, manhattan);

                bool reached = false;
                while (heap.Count > 0)
                {
                    int cur = heap.Dequeue();
                    if (closed[cur]) continue;
                    closed[cur] = true;

                    if (cur == goalChunk)
                    {
                        reached = true;
                        break;
                    }

                    int cx = cur % cw;
                    int cy = cur / cw;

                    for (int d = 0; d < 4; d++)
                    {
                        int nx = cx + DirX[d];
                        int ny = cy + DirY[d];
                        if (nx < 0 || nx >= cw || ny < 0 || ny >= ch) continue;

                        int next = ny * cw + nx;
                        if (closed[next]) continue;

                        float nextMin = grid.chunkMinCost[next];
                        if (float.IsPositiveInfinity(nextMin) || float.IsNaN(nextMin))
                            continue;

                        // 优先检查共享边界上是否有真实相连的公路；否则按野外跨区高代价计费（允许起终点附近短接入）
                        float roadEdge = RouteGridHelper.EvaluateRoadBoundaryCost(grid, cur, next, DirX[d], DirY[d]);
                        float stepCost;
                        if (!float.IsPositiveInfinity(roadEdge))
                        {
                            stepCost = roadEdge;
                        }
                        else
                        {
                            stepCost = Math.Max(offroadEdgeCost, nextMin);
                        }

                        float nd = dist[cur] + stepCost;
                        if (nd < dist[next])
                        {
                            dist[next] = nd;
                            parent[next] = cur;
                            float h = Math.Abs(gx - nx) + Math.Abs(gy - ny);
                            heap.Enqueue(next, nd + h);
                        }
                    }
                }

                if (!reached)
                    return true;

                var rev = new List<int>(manhattan * 2);
                int trace = goalChunk;
                int guard = total + 1;
                while (trace >= 0 && guard-- > 0)
                {
                    rev.Add(trace);
                    if (trace == startChunk) break;
                    trace = parent[trace];
                }

                if (rev.Count < 2 || rev[rev.Count - 1] != startChunk)
                    return true;

                // 若纯公路走廊绕行过远超出配置倍率，自动交回原版走廊兜底
                float maxRatio = Plugin.MaxRoadDetourRatio != null
                    ? Math.Clamp(Plugin.MaxRoadDetourRatio.Value, 1.5f, 6.0f)
                    : 3.2f;
                if ((rev.Count - 1) > Math.Max(6f, manhattan * maxRatio))
                    return true;

                var result = new Il2CppSystem.Collections.Generic.List<int>(rev.Count);
                for (int i = rev.Count - 1; i >= 0; i--)
                    result.Add(rev[i]);

                Plugin.LogVerbose($"Connected-road coarse corridor: {result.Count} chunks (direct={manhattan}, totalCost={dist[goalChunk]:0.0}).");
                __result = result;
                return false;
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("coarse_path_road", ex);
                return true;
            }
        }
    }

    /// <summary>
    /// 兜底路线速度等级修复：
    /// 当回退到原版规划器生成车用路线时，将 street!=0 但 tier==0 的铺装城镇街道提升为合理道路等级，
    /// 防止空旷城镇道路被误按野地低速巡航（不再粗暴插回 4m 原始锯齿格心以免触发原版 3m 曲率急刹）。
    /// </summary>
    [HarmonyPatch(typeof(AutopilotRoutePlanner), nameof(AutopilotRoutePlanner.BuildRoute),
        typeof(AutopilotRoutePlanner.Snapshot),
        typeof(AutopilotRoutePlanner.View),
        typeof(Il2CppSystem.Collections.Generic.List<int>),
        typeof(Vector2),
        typeof(Vector2),
        typeof(bool),
        typeof(bool))]
    internal static class Patch_AutopilotRoutePlanner_BuildRoute
    {
        [HarmonyPostfix]
        private static void Postfix(
            AutopilotRoutePlanner.Snapshot snap,
            AutopilotRoutePlanner.View view,
            bool walk,
            AutopilotRoute __result)
        {
            if (walk) return;
            if (__result == null || __result.points == null || __result.tier == null) return;
            if (snap == null || view == null || view.grid == null) return;

            try
            {
                var grid = view.grid;
                var streets = grid.street;
                if (streets == null) return;

                var pts = __result.points;
                var tiers = __result.tier;
                int count = Math.Min(pts.Count, tiers.Count);
                int promoted = 0;

                for (int i = 0; i < count; i++)
                {
                    if (tiers[i] != 0) continue;
                    Vector2 p = pts[i];
                    if (!AutopilotRoutePlanner.InGrid(snap, grid, p)) continue;

                    int cell = AutopilotRoutePlanner.CellOf(snap, grid, p);
                    if (cell >= 0 && cell < streets.Length && streets[cell] != 0)
                    {
                        tiers[i] = 2;
                        promoted++;
                    }
                }

                if (promoted > 0)
                    Plugin.LogVerbose($"BuildRoute promoted {promoted} paved street point(s) from tier 0 to tier 2.");
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("build_route_tier_promote", ex);
            }
        }
    }
}
