using System;

namespace ZedZone.BetterAutopilot.Core;

public sealed class LocalPath
{
    public const float Horizon = 40f;
    private const float Spacing = 2f;
    private const float CommitExtendTriggerM = 34f;
    private const int StationCount = 22, LaneCount = 21;
    // 内侧 13 车道（±4.2m, 0.7m 步长）严守公路与窄门；中侧 6 车道（±5.1..±7.2m）供公路借道与野外绕树；
    // 最外侧 2 车道（±8.6m）仅在野外树林开放，提前拉出大半径不减速绕树弧线。
    private static readonly float[] Lanes =
    {
        -8.6f, -7.2f, -6.0f, -5.1f, -4.2f, -3.5f, -2.8f, -2.1f, -1.4f, -0.7f,
         0.0f,
         0.7f, 1.4f, 2.1f, 2.8f, 3.5f, 4.2f, 5.1f, 6.0f, 7.2f, 8.6f
    };
    private readonly Vec2[] points = new Vec2[StationCount * LaneCount];
    private readonly float[] costs = new float[StationCount * LaneCount];
    private readonly float[] clearance = new float[StationCount * LaneCount];
    private readonly int[] parents = new int[StationCount * LaneCount];
    private readonly float[] previous = new float[StationCount];
    private readonly float[] distance = new float[StationCount];
    private readonly bool[] stationOffroad = new bool[StationCount];
    private readonly bool[] stationPaved = new bool[StationCount];
    private readonly Vec2[] centers = new Vec2[StationCount];
    private readonly Vec2[] tangents = new Vec2[StationCount];
    private readonly Vec2[] normals = new Vec2[StationCount];
    private readonly Vec2[] corridor = new Vec2[StationCount];
    private readonly float[] offsets = new float[StationCount];
    private readonly float[] dpOffsets = new float[StationCount];
    private readonly int[] dpLanes = new int[StationCount];
    private readonly float[] minBounds = new float[StationCount];
    private readonly float[] maxBounds = new float[StationCount];
    private readonly float[] corridorClearance = new float[StationCount];
    private readonly float[] stationCurvature = new float[StationCount];
    private readonly float[] signedCurvature = new float[StationCount];
    private readonly int[] blockedPrefix = new int[LaneCount + 1];
    private readonly bool[] rowBlocked = new bool[LaneCount];

    // 世界空间滚动承诺轨迹：在当前已规划轨迹持续无碰且车体贴线时直接复用，仅在推进约 6m 需要向前延展视野
    // 或新障碍物侵入安全包络时才更新，从根源消除视野内已规划路段的每帧晃动与假曲率/净空跳变。
    private AutopilotRouteData commitRoute;
    private bool commitAllowBreakable;
    private int commitCount;
    private int commitGridRev;
    private readonly float[] commitS = new float[StationCount];
    private readonly Vec2[] commitPts = new Vec2[StationCount];
    private readonly float[] commitOffs = new float[StationCount];
    private readonly float[] commitClear = new float[StationCount];
    private readonly float[] commitCurv = new float[StationCount];
    private readonly float[] commitSignedCurv = new float[StationCount];

    private AutopilotRouteData previousRoute;
    private float previousOrigin;
    private int previousCount;

    public int PointCount { get; private set; }
    public ReadOnlySpan<Vec2> CorridorPoints => corridor.AsSpan(0, PointCount);
    public ReadOnlySpan<float> CorridorOffsets => offsets.AsSpan(0, PointCount);
    public float DistanceAt(int station) => distance[station];
    public float ClearanceAt(int station) => corridorClearance[station];
    public float CurvatureAt(int station) => stationCurvature[Math.Clamp(station, 0, Math.Max(0, PointCount - 1))];
    public float SignedCurvatureAt(int station) => signedCurvature[Math.Clamp(station, 0, Math.Max(0, PointCount - 1))];
    public bool IsBlocked => float.IsFinite(FirstBlockedDistM);
    public float FirstBlockedDistM { get; private set; } = float.PositiveInfinity;
    public Vec2 BlockedPos { get; private set; }
    public float MinClearanceAheadM { get; private set; }

    public void Reset()
    {
        previousRoute = null;
        previousCount = 0;
        commitRoute = null;
        commitCount = 0;
        PointCount = 0;
        FirstBlockedDistM = float.PositiveInfinity;
    }

    public void InvalidateCommit()
    {
        commitCount = 0;
    }

    public void Build(AutopilotRouteData route, float progressS, Pose2D pose, VehicleSpec spec,
        LocalFineGrid grid, DriveConfig config, bool allowBreakable = false, GlobalPlanGrid roadGrid = null)
    {
        // 1. 优先校验并复用当前已承诺的世界坐标轨迹（0.01ms 实时净空复核，无碰且车体贴线则纹丝不动）
        bool canExtend = false;
        int extendStartIdx = 0;
        if (TryReuseCommitted(route, progressS, pose, spec, grid, config, allowBreakable, out canExtend, out extendStartIdx))
            return;

        // 2. 若已承诺轨迹完全无碰、只是车辆向前推进了 ~6m 需要向远端延展 40m 视野：
        // 锁定视野内近中段（前 ~16m）世界站位不动，仅对远端新进入路段平滑延展；若延展段受阻或接头曲率过大则自动退回全量重算
        if (canExtend)
        {
            int oldRemain = commitCount - extendStartIdx;
            int lockCount = Math.Min(9, oldRemain - 2);
            if (lockCount >= 4)
            {
                float buildOrigin = commitS[extendStartIdx];
                Span<float> lockedOffs = stackalloc float[StationCount];
                for (int i = 0; i < lockCount; i++)
                    lockedOffs[i] = commitOffs[extendStartIdx + i];

                SolveUniformCorridor(route, buildOrigin, pose, spec, grid, config, allowBreakable, roadGrid, lockedOffs, lockCount);

                float maxPhysCurv = MathF.Tan(spec.MaxSteerDeg * VehicleModel.DegToRad) / MathF.Max(0.5f, spec.WheelBase);
                bool spliceSmooth = !IsBlocked && PointCount >= lockCount + 2;
                if (spliceSmooth)
                {
                    int checkEnd = Math.Min(PointCount - 2, lockCount + 2);
                    for (int i = Math.Max(1, lockCount - 2); i <= checkEnd; i++)
                    {
                        if (stationCurvature[i] > maxPhysCurv * 1.15f)
                        {
                            spliceSmooth = false;
                            break;
                        }
                    }
                }
                if (spliceSmooth)
                {
                    SaveCommitted(route, buildOrigin, allowBreakable, grid.Revision);
                    SliceCommittedFrom(progressS);
                    return;
                }
            }
        }

        // 3. 首次规划、新障碍物侵入安全包络、车体偏离已承诺线或延展受阻：立即执行全量无约束 40m 规划并提交新世界轨迹
        SolveUniformCorridor(route, progressS, pose, spec, grid, config, allowBreakable, roadGrid, ReadOnlySpan<float>.Empty, 0);
        if (!IsBlocked && PointCount >= 4)
            SaveCommitted(route, progressS, allowBreakable, grid.Revision);
        else
            commitCount = 0;
    }

    private bool TryReuseCommitted(AutopilotRouteData route, float progressS, Pose2D pose, VehicleSpec spec,
        LocalFineGrid grid, DriveConfig config, bool allowBreakable, out bool canExtend, out int extendStartIdx)
    {
        canExtend = false;
        extendStartIdx = 0;
        if (commitRoute != route || commitAllowBreakable != allowBreakable || commitCount < 4)
            return false;
        if (progressS < commitS[0] - 0.5f || progressS > commitS[commitCount - 2])
            return false;

        // 定位车辆当前进度落在已承诺轨迹上的区段
        int seg = 0;
        while (seg + 1 < commitCount - 1 && commitS[seg + 1] <= progressS)
            seg++;
        float segLen = MathF.Max(1e-4f, commitS[seg + 1] - commitS[seg]);
        float segT = Math.Clamp((progressS - commitS[seg]) / segLen, 0f, 1f);
        Vec2 commitPosNow = Vec2.Lerp(commitPts[seg], commitPts[seg + 1], segT);
        Vec2 commitTanNow = (commitPts[seg + 1] - commitPts[seg]).Normalized;

        // 车体偏离已承诺线 > 1.35m 或车头明显歪离轨迹时立即重算，保持全局统一门槛避免中弯跳变
        if ((pose.Pos - commitPosNow).LengthSquared > 1.35f * 1.35f)
            return false;
        if (MathF.Abs(pose.Speed) > 1.5f && commitTanNow.LengthSquared > 0.25f &&
            Vec2.Dot(Vec2.FromAngle(pose.HeadingRad), commitTanNow) < 0.55f)
            return false;

        // 实时复核整段剩余已承诺轨迹的车辆矩形包络净空（含段中点）；任何新障碍侵入即刻失效重算
        bool gridChanged = grid.Revision != commitGridRev;
        float minHardReq = config.HardMargin + 0.02f;
        float minPropReq = config.BreakableMargin + 0.05f;
        float prevGap = LocalFineGrid.ClearanceCap;
        for (int k = seg; k < commitCount; k++)
        {
            Vec2 dir = k == 0
                ? (commitPts[1] - commitPts[0]).Normalized
                : (k == commitCount - 1
                    ? (commitPts[k] - commitPts[k - 1]).Normalized
                    : (commitPts[k + 1] - commitPts[k - 1]).Normalized);
            if (dir.LengthSquared < 1e-4f) dir = commitTanNow;
            float gap = QueryPointClearance(commitPts[k], dir, spec, grid, config, allowBreakable, out float h, out float p);
            if (k > seg && (h < minHardReq || (!allowBreakable && p < minPropReq)))
                return false;
            if (k > seg && MathF.Min(gap, prevGap) < 1.05f)
            {
                Vec2 segDir = (commitPts[k] - commitPts[k - 1]).Normalized;
                if (segDir.LengthSquared < 1e-4f) segDir = dir;
                Vec2 mid = (commitPts[k - 1] + commitPts[k]) * 0.5f;
                QueryPointClearance(mid, segDir, spec, grid, config, allowBreakable, out float mh, out float mp);
                if (mh < config.HardMargin || (!allowBreakable && mp < config.BreakableMargin))
                    return false;
            }
            // 扫描网格更新后若某处新现障碍导致净空骤降到狭窄区间，主动触发重算以便提前拉出更宽绕行弧
            if (gridChanged && k > seg && gap < 0.55f && gap < commitClear[k] - 0.16f)
                return false;
            commitClear[k] = gap;
            prevGap = gap;
        }
        commitGridRev = grid.Revision;

        float remHorizon = commitS[commitCount - 1] - progressS;
        bool reachesGoal = commitS[commitCount - 1] >= route.Length - 0.15f;
        if (remHorizon < CommitExtendTriggerM && !reachesGoal)
        {
            canExtend = true;
            extendStartIdx = seg;
            return false;
        }

        SliceCommittedFrom(progressS);
        return true;
    }

    private void SaveCommitted(AutopilotRouteData route, float buildOrigin, bool allowBreakable, int gridRev)
    {
        commitRoute = route;
        commitAllowBreakable = allowBreakable;
        commitGridRev = gridRev;
        commitCount = PointCount;
        for (int i = 0; i < PointCount; i++)
        {
            commitS[i] = buildOrigin + distance[i];
            commitPts[i] = corridor[i];
            commitOffs[i] = offsets[i];
            commitClear[i] = corridorClearance[i];
            commitCurv[i] = stationCurvature[i];
            commitSignedCurv[i] = signedCurvature[i];
        }
    }

    private void SliceCommittedFrom(float progressS)
    {
        int seg = 0;
        while (seg + 1 < commitCount - 1 && commitS[seg + 1] <= progressS)
            seg++;
        float segLen = MathF.Max(1e-4f, commitS[seg + 1] - commitS[seg]);
        float t = Math.Clamp((progressS - commitS[seg]) / segLen, 0f, 1f);

        int outIdx = 0;
        distance[outIdx] = 0f;
        corridor[outIdx] = Vec2.Lerp(commitPts[seg], commitPts[seg + 1], t);
        offsets[outIdx] = commitOffs[seg] + (commitOffs[seg + 1] - commitOffs[seg]) * t;
        corridorClearance[outIdx] = commitClear[seg] + (commitClear[seg + 1] - commitClear[seg]) * t;
        stationCurvature[outIdx] = 0f;
        signedCurvature[outIdx] = commitSignedCurv[seg] + (commitSignedCurv[seg + 1] - commitSignedCurv[seg]) * t;
        outIdx++;

        // 若下一已承诺站距离当前进度不足 0.35m 则跳过该微短段，同时全程保留各站原始均匀 2m 真实曲率，杜绝短弦假曲率尖峰
        int firstNode = seg + 1;
        if (firstNode < commitCount - 1 && commitS[firstNode] - progressS < 0.35f)
            firstNode++;

        MinClearanceAheadM = LocalFineGrid.ClearanceCap;
        for (int k = firstNode; k < commitCount && outIdx < StationCount; k++)
        {
            float ahead = commitS[k] - progressS;
            if (ahead <= distance[outIdx - 1] + 0.05f) continue;
            distance[outIdx] = ahead;
            corridor[outIdx] = commitPts[k];
            offsets[outIdx] = commitOffs[k];
            corridorClearance[outIdx] = commitClear[k];
            stationCurvature[outIdx] = commitCurv[k];
            signedCurvature[outIdx] = commitSignedCurv[k];
            if (ahead <= 18f)
                MinClearanceAheadM = MathF.Min(MinClearanceAheadM, commitClear[k]);
            outIdx++;
        }

        PointCount = outIdx;
        FirstBlockedDistM = float.PositiveInfinity;
        previousRoute = commitRoute;
        previousOrigin = progressS;
        previousCount = PointCount;
    }

    private void SolveUniformCorridor(AutopilotRouteData route, float originS, Pose2D pose, VehicleSpec spec,
        LocalFineGrid grid, DriveConfig config, bool allowBreakable, GlobalPlanGrid roadGrid,
        ReadOnlySpan<float> lockedPrefixOffs, int lockedPrefixCount)
    {
        int prevCount = previousRoute == route && MathF.Abs(previousOrigin - originS) < 8f ? previousCount : 0;
        if (prevCount > 0)
            offsets.AsSpan(0, prevCount).CopyTo(previous);
        float totalRemaining = MathF.Max(0f, route.Length - originS);
        float length = Math.Min(Horizon, totalRemaining);
        int stations = Math.Min(StationCount, 1 + (int)MathF.Ceiling(length / Spacing));
        FirstBlockedDistM = float.PositiveInfinity;
        MinClearanceAheadM = LocalFineGrid.ClearanceCap;
        PointCount = 0;
        int best = LaneCount / 2;
        float actual0 = 0f;
        bool startOnPaved = roadGrid != null && roadGrid.IsPavedRoadWorld(pose.Pos);

        // 阶段 1：21 车道动态规划选取无碰撞同伦通道：
        // Pass 0 保持公路内侧 ±4.2m 严守车道线（杜绝急弯切路肩蹭护栏）；
        // 仅当 Pass 0 在公路段被车残骸/路障封死时，Pass 1 才临时解锁 ±5.1..±7.2m 路肩借道绕行。
        for (int dpPass = 0; dpPass < 2; dpPass++)
        {
            bool roadShoulderBypass = dpPass == 1;
            FirstBlockedDistM = float.PositiveInfinity;
            PointCount = 0;
            best = LaneCount / 2;
            bool blockedOnRoad = false;

            for (int station = 0; station < stations; station++)
            {
                float ahead = distance[station] = MathF.Min(station * Spacing, length);
                float along = originS + ahead;
                byte routeTier = route.TierAt(along);
                bool isOffroad = stationOffroad[station] = routeTier == 0;
                bool isPaved = stationPaved[station] = routeTier >= 3;
                Vec2 center = centers[station] = route.PointAt(along);
                Vec2 tangent = (route.PointAt(along + 1.5f) - route.PointAt(along - 1.5f)).Normalized;
                if (tangent.LengthSquared == 0) tangent = route.TangentAt(along);
                tangents[station] = tangent;
                Vec2 normal = normals[station] = tangent.Left;
                float actual = Vec2.Dot(pose.Pos - center, normal);
                if (station == 0) actual0 = actual;

                bool isLockedPrefix = station < lockedPrefixCount;
                bool hasPersisted = isLockedPrefix || (prevCount > 0 && station < prevCount);
                float persisted;
                bool persistedInRange;
                if (isLockedPrefix)
                {
                    persisted = lockedPrefixOffs[station];
                    persistedInRange = true;
                }
                else
                {
                    float oldIndex = hasPersisted ? Math.Clamp((along - previousOrigin) / Spacing, 0, Math.Max(0, prevCount - 1)) : 0f;
                    int oldStart = (int)oldIndex;
                    persisted = !hasPersisted ? 0f : previous[oldStart] +
                        (previous[Math.Min(oldStart + 1, prevCount - 1)] - previous[oldStart]) * (oldIndex - oldStart);
                    persistedInRange = prevCount > 0 && (along - previousOrigin) <= (prevCount - 1) * Spacing;
                }

                int row = station * LaneCount, rowBest = -1;
                bool allowOffroadUltra = isOffroad && (totalRemaining - ahead > 18f || MathF.Abs(actual0) > 7.2f);
                bool allowWide = roadShoulderBypass
                    ? ((totalRemaining - ahead > 16f) || MathF.Abs(actual0) > 4.2f)
                    : ((isOffroad && totalRemaining - ahead > 18f) || MathF.Abs(actual0) > 4.2f);
                int minLane = allowOffroadUltra ? 0 : (allowWide ? 1 : 4);
                int maxLane = allowOffroadUltra ? LaneCount - 1 : (allowWide ? LaneCount - 2 : LaneCount - 5);
                bool nearGoalConverge = totalRemaining - ahead <= 16f;
                float maxLaneStep = isOffroad ? 2.6f : 2.2f;

                // 预计算本行净空与阻塞前缀和，支持 O(1) 判断是否跨障碍物切换绕行侧（同伦滞回，消除树林左右闪跳）
                blockedPrefix[0] = 0;
                int persistedLane = LaneCount / 2;
                float bestPersistDiff = float.PositiveInfinity;
                for (int lane = 0; lane < LaneCount; lane++)
                {
                    int node = row + lane;
                    costs[node] = float.PositiveInfinity;
                    parents[node] = -1;
                    clearance[node] = -1f;
                    float offset = Lanes[lane];
                    if (hasPersisted)
                    {
                        float d = MathF.Abs(offset - persisted);
                        if (d < bestPersistDiff) { bestPersistDiff = d; persistedLane = lane; }
                    }
                    if (lane < minLane || lane > maxLane)
                    {
                        rowBlocked[lane] = true;
                        blockedPrefix[lane + 1] = blockedPrefix[lane] + 1;
                        continue;
                    }
                    Vec2 point = points[node] = center + normal * offset;
                    float gap = QueryPointClearance(point, tangent, spec, grid, config, allowBreakable, out float hard, out float prop);
                    clearance[node] = gap;
                    bool blocked = station > 0 && (hard < config.HardMargin || !allowBreakable && prop < config.BreakableMargin);
                    rowBlocked[lane] = blocked;
                    blockedPrefix[lane + 1] = blockedPrefix[lane] + (blocked ? 1 : 0);
                }

                // 在 8m..36m 范围内且旧侧仍留有充足净空（>= 0.78m）时启用跨障同伦滞回，
                // 消除面对树干与路面残骸/铁桶/电线杆时的左右快速闪跳，同时保持近身 0..6m 的避障敏捷度。
                bool oldSideOpen = false;
                if (persistedInRange && station >= 4 && station <= 18)
                {
                    if (!rowBlocked[persistedLane] && clearance[row + persistedLane] >= 0.78f)
                        oldSideOpen = true;
                    else if (persistedLane > minLane && !rowBlocked[persistedLane - 1] && clearance[row + persistedLane - 1] >= 0.78f)
                        oldSideOpen = true;
                    else if (persistedLane < maxLane && !rowBlocked[persistedLane + 1] && clearance[row + persistedLane + 1] >= 0.78f)
                        oldSideOpen = true;
                }

                for (int lane = minLane; lane <= maxLane; lane++)
                {
                    if (rowBlocked[lane]) continue;
                    int node = row + lane;
                    float offset = Lanes[lane];
                    Vec2 point = points[node];
                    float gap = clearance[node];
                    float absOff = MathF.Abs(offset);
                    float offCost;
                    if (nearGoalConverge)
                    {
                        offCost = absOff <= 4.25f
                            ? 0.55f * absOff
                            : 12.0f + 2.8f * (absOff - 4.2f);
                    }
                    else if (!isOffroad)
                    {
                        offCost = absOff <= 1.45f
                            ? 0.10f * absOff
                            : (absOff <= 4.25f
                                ? 0.145f + 0.24f * (absOff - 1.45f)
                                : 12.0f + 2.8f * (absOff - 4.2f));
                    }
                    else
                    {
                        offCost = absOff <= 4.5f ? 0.032f * absOff : 0.032f * 4.5f + 0.10f * (absOff - 4.5f);
                    }
                    float baseCost = offCost + 1.35f * MathF.Pow(MathF.Max(0, 0.85f - gap), 2);
                    // 宽阔主干大马路上优先留在路面/路肩内，禁止无故切出马路到野地电线杆旁蹭边；仅当路面真被堵死时仍可借道绕行
                    if (isPaved && roadGrid != null && station > 0 && (startOnPaved || station >= 3) && !roadGrid.IsPavedRoadWorld(point))
                        baseCost += 1.65f;
                    if (isLockedPrefix)
                    {
                        baseCost += 3.5f * MathF.Abs(offset - persisted);
                    }
                    else if (prevCount > 0 && station <= 14)
                    {
                        float persistWeight = nearGoalConverge ? 0.15f : (isOffroad ? 0.46f : 0.50f);
                        baseCost += persistWeight * MathF.Abs(offset - persisted);
                    }
                    // 若上次路线侧依然宽裕畅通且候选车道跨过了树木/障碍到另一侧，施加温和同伦滞回，消除左右来回跳变
                    if (oldSideOpen)
                    {
                        int lo = Math.Min(lane, persistedLane);
                        int hi = Math.Max(lane, persistedLane);
                        if (hi - lo >= 2 && (blockedPrefix[hi] - blockedPrefix[lo + 1]) > 0)
                            baseCost += station <= 14 ? 0.90f : 0.70f;
                    }
                    if (station == 0)
                        costs[node] = baseCost + 3.0f * MathF.Abs(offset - (isLockedPrefix ? persisted : actual));
                    else
                    {
                        float stepWeight = isOffroad ? 0.62f : 0.50f;
                        float bendWeight = isOffroad ? 1.45f : 1.15f;
                        for (int priorLane = 0; priorLane < LaneCount; priorLane++)
                        {
                            int prior = node - lane - LaneCount + priorLane;
                            if (!float.IsFinite(costs[prior])) continue;
                            float shift = offset - Lanes[priorLane], step = MathF.Abs(shift);
                            if (step > maxLaneStep) continue;
                            int earlier = parents[prior];
                            float bend = earlier < 0 ? 0 : shift - Lanes[priorLane] + Lanes[earlier % LaneCount];
                            float score = costs[prior] + baseCost + stepWeight * step * step +
                                bendWeight * bend * bend + 7.5f * MathF.Max(0, step - 1.5f);
                            if (score >= costs[node]) continue;
                            if (MathF.Min(gap, clearance[prior]) < 0.65f && station > 1)
                            {
                                Vec2 segment = point - points[prior];
                                if (segment.LengthSquared > 0.01f && grid.Contains(point - segment * 0.5f))
                                {
                                    float midHard = grid.QueryFootprintClearance(point - segment * 0.5f,
                                        segment.Normalized, spec, out float midProp);
                                    if (midHard < config.HardMargin || !allowBreakable && midProp < config.BreakableMargin)
                                        continue;
                                }
                            }
                            costs[node] = score;
                            parents[node] = prior;
                        }
                    }
                    if (float.IsFinite(costs[node]) && (rowBest < 0 || costs[node] < costs[rowBest])) rowBest = node;
                }
                if (rowBest < 0)
                {
                    FirstBlockedDistM = ahead;
                    BlockedPos = center;
                    blockedOnRoad = !isOffroad && (totalRemaining - ahead > 14f);
                    break;
                }
                best = rowBest;
                PointCount++;
            }

            if (!IsBlocked || !blockedOnRoad)
                break;
        }

        for (int station = PointCount - 1; station >= 0; station--)
        {
            corridor[station] = points[best];
            int laneIdx = best % LaneCount;
            dpLanes[station] = laneIdx;
            float off = Lanes[laneIdx];
            offsets[station] = dpOffsets[station] = off;
            corridorClearance[station] = clearance[best];
            best = parents[best];
        }

        // 阶段 2：在已验证无碰的可行驶走廊内执行连续最小曲率平滑（Elastic Band + 赛车切弯线优化），
        // 彻底消除离散车道阶梯造成的假曲率尖峰与无谓降速。
        if (PointCount >= 4)
            SmoothCorridorInFreeTube(actual0, totalRemaining, spec, grid, config, allowBreakable, roadGrid, lockedPrefixOffs, lockedPrefixCount);

        // 阶段 3：重算平滑走廊的真实逐站曲率与前方最小净空
        RecomputeCorridorMetrics(spec, grid, config, allowBreakable);

        previousRoute = route;
        previousOrigin = originS;
        previousCount = PointCount;
    }

    private void SmoothCorridorInFreeTube(float actual0, float totalRemaining, VehicleSpec spec,
        LocalFineGrid grid, DriveConfig config, bool allowBreakable, GlobalPlanGrid roadGrid,
        ReadOnlySpan<float> lockedPrefixOffs, int lockedPrefixCount)
    {
        bool hasObstacles = grid.ObstacleCount != 0 || grid.StampedCount != 0;
        const float hardTubePad = 0.22f;
        const float propTubePad = 0.18f;
        const float probeStep = 0.35f;

        float hardFloor = config.HardMargin + hardTubePad;
        float propFloor = config.BreakableMargin + propTubePad;
        float tubeFloor = allowBreakable ? hardFloor : MathF.Max(hardFloor, propFloor);

        for (int i = 0; i < PointCount; i++)
        {
            // 视野延展模式：已验证无碰的近中段前缀严格保持原世界坐标不动，仅对远端新入视野路段执行弹性带松弛
            if (i < lockedPrefixCount)
            {
                float lockedOff = lockedPrefixOffs[i];
                minBounds[i] = maxBounds[i] = lockedOff;
                offsets[i] = lockedOff;
                corridor[i] = centers[i] + normals[i] * lockedOff;
                continue;
            }

            float baseOff = dpOffsets[i];
            float rem = totalRemaining - distance[i];
            // 靠近终点最后 4 米收束到参考线中心，保证精准停靠
            if (rem <= 4.0f)
            {
                minBounds[i] = maxBounds[i] = baseOff;
                continue;
            }

            bool offroad = stationOffroad[i] && rem > 18f;
            bool paved = stationPaved[i];
            float maxAbsOff = offroad ? 8.6f : (MathF.Abs(baseOff) > 4.25f ? 7.2f : 4.2f);
            if (rem < 18f)
                maxAbsOff = MathF.Min(maxAbsOff, MathF.Max(MathF.Abs(baseOff), 0.30f * (rem - 2.0f)));
            float maxProbeSpan = offroad ? 5.2f : 2.45f;
            Vec2 c = centers[i];
            Vec2 n = normals[i];
            Vec2 t = tangents[i];
            bool clampToPaved = paved && roadGrid != null && roadGrid.IsPavedRoadWorld(c + n * baseOff);

            if (!hasObstacles && !clampToPaved)
            {
                minBounds[i] = MathF.Max(-maxAbsOff, baseOff - maxProbeSpan);
                maxBounds[i] = MathF.Min(maxAbsOff, baseOff + maxProbeSpan);
                continue;
            }

            // 复用阶段 1 已算好的精确净空表 O(1) 外扩，仅在边界做单次 0.35m 细化探测，显著降低高密度城镇 CPU 耗时
            int row = i * LaneCount;
            int baseLane = dpLanes[i];
            float lo = baseOff;
            float hi = baseOff;

            for (int lane = baseLane + 1; lane < LaneCount; lane++)
            {
                float cand = Lanes[lane];
                if (cand > maxAbsOff || cand - baseOff > maxProbeSpan) break;
                if (clampToPaved && !roadGrid.IsPavedRoadWorld(c + n * cand))
                {
                    float midCand = hi + probeStep;
                    if (midCand < cand && midCand <= maxAbsOff && midCand - baseOff <= maxProbeSpan &&
                        roadGrid.IsPavedRoadWorld(c + n * midCand))
                    {
                        if (!hasObstacles)
                            hi = midCand;
                        else
                        {
                            QueryPointClearance(c + n * midCand, t, spec, grid, config, allowBreakable, out float h, out float p);
                            if (h >= hardFloor && (allowBreakable || p >= propFloor))
                                hi = midCand;
                        }
                    }
                    break;
                }
                if (hasObstacles && clearance[row + lane] < tubeFloor)
                {
                    float midCand = hi + probeStep;
                    if (midCand < cand && midCand <= maxAbsOff && midCand - baseOff <= maxProbeSpan &&
                        (!clampToPaved || roadGrid.IsPavedRoadWorld(c + n * midCand)))
                    {
                        QueryPointClearance(c + n * midCand, t, spec, grid, config, allowBreakable, out float h, out float p);
                        if (h >= hardFloor && (allowBreakable || p >= propFloor))
                            hi = midCand;
                    }
                    break;
                }
                hi = cand;
            }
            for (int lane = baseLane - 1; lane >= 0; lane--)
            {
                float cand = Lanes[lane];
                if (cand < -maxAbsOff || baseOff - cand > maxProbeSpan) break;
                if (clampToPaved && !roadGrid.IsPavedRoadWorld(c + n * cand))
                {
                    float midCand = lo - probeStep;
                    if (midCand > cand && midCand >= -maxAbsOff && baseOff - midCand <= maxProbeSpan &&
                        roadGrid.IsPavedRoadWorld(c + n * midCand))
                    {
                        if (!hasObstacles)
                            lo = midCand;
                        else
                        {
                            QueryPointClearance(c + n * midCand, t, spec, grid, config, allowBreakable, out float h, out float p);
                            if (h >= hardFloor && (allowBreakable || p >= propFloor))
                                lo = midCand;
                        }
                    }
                    break;
                }
                if (hasObstacles && clearance[row + lane] < tubeFloor)
                {
                    float midCand = lo - probeStep;
                    if (midCand > cand && midCand >= -maxAbsOff && baseOff - midCand <= maxProbeSpan &&
                        (!clampToPaved || roadGrid.IsPavedRoadWorld(c + n * midCand)))
                    {
                        QueryPointClearance(c + n * midCand, t, spec, grid, config, allowBreakable, out float h, out float p);
                        if (h >= hardFloor && (allowBreakable || p >= propFloor))
                            lo = midCand;
                    }
                    break;
                }
                lo = cand;
            }

            minBounds[i] = lo;
            maxBounds[i] = hi;
        }

        // 非延展模式下起点站对齐车辆当前实测横向偏移（钳制在安全走廊内），避免起步瞬间折角
        if (lockedPrefixCount == 0)
        {
            offsets[0] = Math.Clamp(actual0, minBounds[0], maxBounds[0]);
            corridor[0] = centers[0] + normals[0] * offsets[0];
        }

        // 22 轮一致 Gauss-Seidel 投影最小曲率松弛：避免公路/野外切换瞬间产生走廊跳变，同时在 40m 走廊内把林间绕树充分拉成大半径缓弧
        int relaxStart = Math.Max(1, lockedPrefixCount);
        for (int iter = 0; iter < 22; iter++)
        {
            for (int i = relaxStart; i < PointCount - 1; i++)
            {
                if (maxBounds[i] - minBounds[i] < 0.02f) continue;

                Vec2 mid2 = (corridor[i - 1] + corridor[i + 1]) * 0.5f;
                Vec2 targetPt;
                if (i >= 2 && i <= PointCount - 3)
                {
                    Vec2 cubic = ((corridor[i - 1] + corridor[i + 1]) * 4f - (corridor[i - 2] + corridor[i + 2])) * (1f / 6f);
                    targetPt = mid2 * 0.58f + cubic * 0.42f;
                }
                else
                {
                    targetPt = mid2;
                }

                float desiredOff = Vec2.Dot(targetPt - centers[i], normals[i]);
                // 公路及临近终点保轻微回中；野外中段树林极轻回中，让弹性带在林间自由拉出最直顺的无减速线
                float pull = (stationOffroad[i] && totalRemaining - distance[i] > 18f) ? 0.01f : 0.04f;
                desiredOff = desiredOff * (1f - pull) + dpOffsets[i] * pull;
                float clamped = Math.Clamp(desiredOff, minBounds[i], maxBounds[i]);
                float nextOff = offsets[i] + 0.72f * (clamped - offsets[i]);
                offsets[i] = nextOff;
                corridor[i] = centers[i] + normals[i] * nextOff;
            }
        }

        // 安全校验：确保平滑后的每一站及相邻段中点都严格满足车辆矩形包络净空；不满足则单站回退到 DP 安全点
        if (hasObstacles)
        {
            float prevGap = QueryPointClearance(corridor[0], tangents[0], spec, grid, config, allowBreakable, out _, out _);
            for (int i = 1; i < PointCount; i++)
            {
                Vec2 seg = corridor[i] - corridor[i - 1];
                float segLenSq = seg.LengthSquared;
                Vec2 dir = segLenSq > 1e-4f ? seg / MathF.Sqrt(segLenSq) : tangents[i];
                float gap = QueryPointClearance(corridor[i], dir, spec, grid, config, allowBreakable, out float h, out float p);
                bool ok = h >= config.HardMargin && (allowBreakable || p >= config.BreakableMargin);
                if (ok && MathF.Min(gap, prevGap) < 1.05f && segLenSq > 0.04f)
                {
                    Vec2 mid = (corridor[i - 1] + corridor[i]) * 0.5f;
                    QueryPointClearance(mid, dir, spec, grid, config, allowBreakable, out float mh, out float mp);
                    if (mh < config.HardMargin || (!allowBreakable && mp < config.BreakableMargin))
                        ok = false;
                }
                if (!ok)
                {
                    offsets[i] = dpOffsets[i];
                    corridor[i] = centers[i] + normals[i] * dpOffsets[i];
                    gap = corridorClearance[i];
                }
                prevGap = gap;
            }
        }
    }

    private void RecomputeCorridorMetrics(VehicleSpec spec, LocalFineGrid grid, DriveConfig config, bool allowBreakable)
    {
        MinClearanceAheadM = LocalFineGrid.ClearanceCap;
        for (int i = 0; i < PointCount; i++)
        {
            Vec2 dir = i == 0
                ? (PointCount > 1 ? (corridor[1] - corridor[0]).Normalized : tangents[0])
                : (i == PointCount - 1
                    ? (corridor[i] - corridor[i - 1]).Normalized
                    : (corridor[i + 1] - corridor[i - 1]).Normalized);
            if (dir.LengthSquared < 1e-4f) dir = tangents[i];
            float gap = QueryPointClearance(corridor[i], dir, spec, grid, config, allowBreakable, out _, out _);
            corridorClearance[i] = gap;
            if (i > 0 && distance[i] <= 18f)
                MinClearanceAheadM = MathF.Min(MinClearanceAheadM, gap);
        }

        int span = PointCount >= 5 ? 2 : 1;
        for (int i = 0; i < PointCount; i++)
        {
            if (i == 0 || i == PointCount - 1)
            {
                stationCurvature[i] = 0f;
                signedCurvature[i] = 0f;
                continue;
            }
            int prev = Math.Max(0, i - span);
            int next = Math.Min(PointCount - 1, i + span);
            float sk2 = SignedCurvature(corridor[prev], corridor[i], corridor[next]);
            float sk1 = span > 1 ? SignedCurvature(corridor[i - 1], corridor[i], corridor[i + 1]) : sk2;
            // 宽平滑弯道上 k1 与 k2 几乎相等，放轻 2m 局部采样抖动权重避免误触曲率限速；
            // 遇到窄门洞或急直角弯（净空 < 0.72m）保留高权重 k1，防止 8m 弦长抹平急弯导致入弯推头。
            float localWeight = corridorClearance[i] < 0.72f ? 0.90f : (corridorClearance[i] < 0.95f ? 0.68f : 0.54f);
            signedCurvature[i] = sk2;
            stationCurvature[i] = MathF.Max(MathF.Abs(sk2), localWeight * MathF.Abs(sk1));
        }
    }

    private static float QueryPointClearance(Vec2 point, Vec2 tangent, VehicleSpec spec, LocalFineGrid grid,
        DriveConfig config, bool allowBreakable, out float hard, out float prop)
    {
        hard = LocalFineGrid.ClearanceCap;
        prop = hard;
        if (grid.Contains(point) && (grid.ObstacleCount != 0 || grid.StampedCount != 0))
        {
            int cell = (int)(point.Y - grid.OriginY) * LocalFineGrid.Size + (int)(point.X - grid.OriginX);
            hard = grid.HardClearanceM[cell];
            prop = grid.PropClearanceM[cell];
            float usable = allowBreakable ? hard : MathF.Min(hard, prop);
            if (usable < spec.Length * 0.5f + 1.8f)
                hard = grid.QueryFootprintClearance(point, tangent, spec, out prop);
            else { hard -= spec.Length * 0.5f; prop -= spec.Length * 0.5f; }
        }
        return allowBreakable ? hard : MathF.Min(hard, prop);
    }

    public Vec2 SamplePoint(float aheadDistM, out Vec2 tangent)
    {
        tangent = default;
        if (PointCount < 2) return PointCount == 0 ? default : corridor[0];
        int segment;
        if (aheadDistM <= distance[1] || PointCount == 2)
            segment = 0;
        else
            segment = Math.Clamp(1 + (int)((aheadDistM - distance[1]) / Spacing), 1, PointCount - 2);
        while (segment > 0 && aheadDistM < distance[segment]) segment--;
        while (segment < PointCount - 2 && aheadDistM > distance[segment + 1]) segment++;
        float blend = Math.Clamp((aheadDistM - distance[segment]) /
            MathF.Max(0.001f, distance[segment + 1] - distance[segment]), 0, 1);
        tangent = (corridor[segment + 1] - corridor[segment]).Normalized;
        return Vec2.Lerp(corridor[segment], corridor[segment + 1], blend);
    }

    public float SampleSignedCurvature(float aheadDistM)
    {
        if (PointCount < 3) return 0f;
        int i0;
        if (aheadDistM <= distance[1])
            i0 = 0;
        else
            i0 = Math.Clamp(1 + (int)((aheadDistM - distance[1]) / Spacing), 1, PointCount - 2);
        while (i0 > 0 && aheadDistM < distance[i0]) i0--;
        while (i0 < PointCount - 2 && aheadDistM > distance[i0 + 1]) i0++;
        int i1 = Math.Min(PointCount - 1, i0 + 1);
        float t = Math.Clamp((aheadDistM - distance[i0]) / MathF.Max(0.001f, distance[i1] - distance[i0]), 0f, 1f);
        return signedCurvature[i0] + (signedCurvature[i1] - signedCurvature[i0]) * t;
    }

    public float MaxCurvatureInWindow(float startDistM, float endDistM)
    {
        float maximum = 0;
        for (int index = 1; index < PointCount - 1; index++)
        {
            if (distance[index] < startDistM || distance[index] > endDistM) continue;
            maximum = MathF.Max(maximum, stationCurvature[index]);
        }
        return maximum;
    }

    internal static float Curvature(Vec2 before, Vec2 center, Vec2 after) => MathF.Abs(SignedCurvature(before, center, after));

    internal static float SignedCurvature(Vec2 before, Vec2 center, Vec2 after)
    {
        Vec2 first = center - before, second = after - center;
        float denominator = first.Length * second.Length * (after - before).Length;
        return denominator > 0.001f ? 2f * Vec2.Cross(first, second) / denominator : 0f;
    }
}
