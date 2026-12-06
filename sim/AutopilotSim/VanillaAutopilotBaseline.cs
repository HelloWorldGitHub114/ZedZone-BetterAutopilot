using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot.Sim;

/// <summary>
/// 1:1 还原反编译自 GameAssembly.dll 的原版自动驾驶规划与驾驶基线，用于与 v3.3 在同一 50 Hz 物理引擎下公平对比。
/// </summary>
internal sealed class VanillaRoutePlanner
{
    private const float CellSize = 4f;
    private const float DiagCost = 1.41421356f;
    private const float HeuristicWeight = 1.25f;
    private const float ResampleStep = 3.0f;
    private const float ExtraPenaltyCost = 25.0f;
    private const int ChunkCells = 24; // 96m / 4m

    private static readonly int[] Dx = { 1, 1, 0, -1, -1, -1, 0, 1 };
    private static readonly int[] Dy = { 0, 1, 1, 1, 0, -1, -1, -1 };
    private static readonly ConditionalWeakTable<WorldMap, CachedBaseGrid> BaseCache = new();

    private sealed class CachedBaseGrid
    {
        public int W, H, N, OriginX, OriginY;
        public byte[] RawTier;
        public byte[] DrivableTiles;
        public float[] BaseCost;
        public byte[] StaticBuilding;
    }

    private readonly WorldMap map;
    private readonly CachedBaseGrid baseGrid;
    private readonly byte[] buildingCells;
    private readonly ushort[] obsTileMasks;
    private readonly bool[] stamped;
    private readonly float[] gCost;
    private readonly int[] parent;
    private readonly int[] closedGen;
    private readonly PriorityQueue<int, float> open = new(4096);
    private int astarGen;
    private int stampedRemovedCount;

    public VanillaRoutePlanner(WorldMap map)
    {
        this.map = map;
        baseGrid = BaseCache.GetValue(map, BuildBaseGrid);
        int n = baseGrid.N;
        buildingCells = (byte[])baseGrid.StaticBuilding.Clone();
        obsTileMasks = new ushort[n];
        stamped = new bool[map.Obstacles.Length];
        gCost = new float[n];
        parent = new int[n];
        closedGen = new int[n];
    }

    private static CachedBaseGrid BuildBaseGrid(WorldMap map)
    {
        int w = (map.Width + 3) / 4;
        int h = (map.Height + 3) / 4;
        int n = w * h;
        var rawTier = new byte[n];
        var drivableTiles = new byte[n];
        var baseCost = new float[n];
        var staticBuilding = new byte[n];

        Span<int> samples = stackalloc int[4];
        for (int yy = 0; yy < h; yy++)
        {
            for (int xx = 0; xx < w; xx++)
            {
                samples.Clear();
                int streets = 0;
                int drivable = 0;
                for (int dy = 0; dy < 4 && yy * 4 + dy < map.Height; dy++)
                {
                    int row = (yy * 4 + dy) * map.Width;
                    for (int dx = 0; dx < 4 && xx * 4 + dx < map.Width; dx++)
                    {
                        int tile = row + xx * 4 + dx;
                        byte rt = map.RoadTiers[tile];
                        samples[rt]++;
                        if (map.Streets[tile] != 0) streets++;
                        if (rt >= 1 || map.Streets[tile] != 0) drivable++;
                    }
                }

                // 原版保留原始 roadTier（街道格子维持 tier = 0），仅在寻路代价中降低街道权重
                byte tier = samples[3] >= 5 ? (byte)3 : samples[2] >= 5 ? (byte)2 : samples[1] >= 5 ? (byte)1 : (byte)0;
                int idx = yy * w + xx;
                rawTier[idx] = tier;
                drivableTiles[idx] = (byte)Math.Min(16, drivable);
                baseCost[idx] = tier == 3 ? 1.0f : tier == 2 ? 1.25f : (tier == 1 || streets >= 4) ? 1.6f : 2.2f;
            }
        }

        for (int i = 0; i < map.Obstacles.Length; i++)
        {
            WorldObstacle wo = map.Obstacles[i];
            if (!wo.InitiallyKnown) continue;
            ObstacleBox box = wo.Box;
            int minX = Math.Max(0, (int)MathF.Floor((box.Center.X - box.Bounds.X - map.OriginX) * 0.25f));
            int maxX = Math.Min(w - 1, (int)MathF.Floor((box.Center.X + box.Bounds.X - map.OriginX) * 0.25f));
            int minY = Math.Max(0, (int)MathF.Floor((box.Center.Y - box.Bounds.Y - map.OriginY) * 0.25f));
            int maxY = Math.Min(h - 1, (int)MathF.Floor((box.Center.Y + box.Bounds.Y - map.OriginY) * 0.25f));
            for (int yy = minY; yy <= maxY; yy++)
            {
                for (int xx = minX; xx <= maxX; xx++)
                {
                    Vec2 cc = new(map.OriginX + xx * CellSize + 2f, map.OriginY + yy * CellSize + 2f);
                    if (VehicleModel.Overlaps(box, new ObstacleBox(cc, new Vec2(3.8f, 3.8f), 0f)))
                        staticBuilding[yy * w + xx] = 1;
                }
            }
        }

        return new CachedBaseGrid
        {
            W = w,
            H = h,
            N = n,
            OriginX = map.OriginX,
            OriginY = map.OriginY,
            RawTier = rawTier,
            DrivableTiles = drivableTiles,
            BaseCost = baseCost,
            StaticBuilding = staticBuilding
        };
    }

    public int CellOf(Vec2 pos)
    {
        int xx = (int)MathF.Floor((pos.X - baseGrid.OriginX) * 0.25f);
        int yy = (int)MathF.Floor((pos.Y - baseGrid.OriginY) * 0.25f);
        return (uint)xx < (uint)baseGrid.W && (uint)yy < (uint)baseGrid.H ? yy * baseGrid.W + xx : -1;
    }

    private Vec2 CellCenter(int idx) =>
        new(baseGrid.OriginX + (idx % baseGrid.W) * CellSize + 2f,
            baseGrid.OriginY + (idx / baseGrid.W) * CellSize + 2f);

    private void SyncObstacles(bool[] known, bool[] removed)
    {
        int removedCount = 0;
        for (int i = 0; i < removed.Length; i++)
            if (removed[i]) removedCount++;

        if (removedCount != stampedRemovedCount)
        {
            Buffer.BlockCopy(baseGrid.StaticBuilding, 0, buildingCells, 0, baseGrid.N);
            Array.Clear(obsTileMasks);
            Array.Clear(stamped);
            stampedRemovedCount = removedCount;
        }

        int w = baseGrid.W;
        int h = baseGrid.H;
        for (int i = 0; i < map.Obstacles.Length; i++)
        {
            if (stamped[i] || !known[i] || removed[i]) continue;
            stamped[i] = true;

            WorldObstacle wo = map.Obstacles[i];
            ObstacleBox box = wo.Box;
            if (!box.Hard) continue;

            float minDim = 2f * MathF.Min(box.HalfSize.X, box.HalfSize.Y);
            float maxDim = 2f * MathF.Max(box.HalfSize.X, box.HalfSize.Y);
            int minX = Math.Max(0, (int)MathF.Floor((box.Center.X - box.Bounds.X - baseGrid.OriginX) * 0.25f));
            int maxX = Math.Min(w - 1, (int)MathF.Floor((box.Center.X + box.Bounds.X - baseGrid.OriginX) * 0.25f));
            int minY = Math.Max(0, (int)MathF.Floor((box.Center.Y - box.Bounds.Y - baseGrid.OriginY) * 0.25f));
            int maxY = Math.Min(h - 1, (int)MathF.Floor((box.Center.Y + box.Bounds.Y - baseGrid.OriginY) * 0.25f));

            for (int yy = minY; yy <= maxY; yy++)
            {
                float wy0 = baseGrid.OriginY + yy * CellSize;
                for (int xx = minX; xx <= maxX; xx++)
                {
                    int idx = yy * w + xx;
                    float wx0 = baseGrid.OriginX + xx * CellSize;
                    if (wo.Kind == "building")
                    {
                        buildingCells[idx] = 1;
                        continue;
                    }

                    ushort localMask = 0;
                    for (int ty = 0; ty < 4; ty++)
                    {
                        float cy = wy0 + ty + 0.5f;
                        for (int tx = 0; tx < 4; tx++)
                        {
                            float cx = wx0 + tx + 0.5f;
                            if (VehicleModel.Overlaps(box, new ObstacleBox(new Vec2(cx, cy), new Vec2(0.90f, 0.90f), 0f)))
                                localMask |= (ushort)(1 << (ty * 4 + tx));
                        }
                    }

                    if (localMask == 0) continue;
                    obsTileMasks[idx] |= localMask;
                    int singleObsTiles = BitOperations.PopCount(localMask);

                    // 对齐 AutopilotStreetLayer.StampObstacles（0xAEE170）的建筑标记阈值
                    if ((minDim >= 1.5f && singleObsTiles >= 8) ||
                        (minDim < 1.0f && maxDim >= 2.0f && baseGrid.DrivableTiles[idx] < 6))
                    {
                        buildingCells[idx] = 1;
                    }
                }
            }
        }
    }

    public AutopilotRouteData Plan(Vec2 start, Vec2 goal, bool[] known, bool[] removed, HashSet<int> penaltyCells, out Vec2 effectiveGoal)
    {
        effectiveGoal = goal;
        SyncObstacles(known, removed);

        int startCell = NearestPassable(start, 12);
        int goalCell = NearestPassable(goal, 12);
        if (startCell < 0 || goalCell < 0) return null;

        int exactGoalCell = CellOf(goal);
        bool keepExactGoal = exactGoalCell == goalCell && exactGoalCell >= 0 && buildingCells[exactGoalCell] == 0;
        effectiveGoal = keepExactGoal ? goal : CellCenter(goalCell);

        int sx = startCell % baseGrid.W, sy = startCell / baseGrid.W;
        int gx = goalCell % baseGrid.W, gy = goalCell / baseGrid.W;

        // 对齐 AutopilotRoutePlanner.Plan（0xAE9642）：按 1 区块 -> 2 区块 -> 全图三轮扩展并在首次连通时立即返回
        int[] paddings = { ChunkCells, ChunkCells * 2, int.MaxValue / 4 };
        for (int pass = 0; pass < paddings.Length; pass++)
        {
            int pad = paddings[pass];
            int minX = Math.Max(0, Math.Min(sx, gx) - pad);
            int maxX = Math.Min(baseGrid.W - 1, Math.Max(sx, gx) + pad);
            int minY = Math.Max(0, Math.Min(sy, gy) - pad);
            int maxY = Math.Min(baseGrid.H - 1, Math.Max(sy, gy) + pad);

            if (!RunAStar(startCell, goalCell, gx, gy, minX, maxX, minY, maxY, penaltyCells))
                continue;

            var cells = new List<int>(128);
            for (int cur = goalCell; cur >= 0; cur = parent[cur])
            {
                cells.Add(cur);
                if (cur == startCell) break;
            }
            cells.Reverse();

            var rawPts = new List<Vec2>(cells.Count + 2) { start };
            for (int i = 0; i < cells.Count; i++)
            {
                Vec2 c = CellCenter(cells[i]);
                if ((c - rawPts[^1]).LengthSquared > 0.25f)
                    rawPts.Add(c);
            }
            if ((effectiveGoal - rawPts[^1]).LengthSquared > 0.04f)
                rawPts.Add(effectiveGoal);
            if (rawPts.Count == 1)
                rawPts.Add(effectiveGoal);

            return Resample(rawPts);
        }

        return null;
    }

    private bool RunAStar(int startCell, int goalCell, int gx, int gy, int minX, int maxX, int minY, int maxY, HashSet<int> penaltyCells)
    {
        int gen = ++astarGen;
        int w = baseGrid.W;
        open.Clear();

        gCost[startCell] = 0f;
        parent[startCell] = -1;
        open.Enqueue(startCell, OctileHeuristic(startCell % w, startCell / w, gx, gy));

        while (open.TryDequeue(out int current, out float fScore))
        {
            if (current == goalCell) return true;
            if (closedGen[current] == gen) continue;
            closedGen[current] = gen;

            int xx = current % w;
            int yy = current / w;
            float curG = gCost[current];

            for (int dir = 0; dir < Dx.Length; dir++)
            {
                int nx = xx + Dx[dir];
                int ny = yy + Dy[dir];
                if (nx < minX || nx > maxX || ny < minY || ny > maxY) continue;

                int next = ny * w + nx;
                if (closedGen[next] == gen || buildingCells[next] != 0) continue;

                if ((dir & 1) != 0 && (buildingCells[yy * w + nx] != 0 || buildingCells[ny * w + xx] != 0))
                    continue;

                float stepDist = (dir & 1) == 0 ? 1.0f : DiagCost;
                int tiles = BitOperations.PopCount(obsTileMasks[next]);
                float cellCost = baseGrid.BaseCost[next] * (1.0f + 0.4f * tiles);
                if (penaltyCells != null && penaltyCells.Contains(next))
                    cellCost += ExtraPenaltyCost;

                float candG = curG + stepDist * cellCost;
                if (parent[next] >= 0 && closedGen[next] == -gen && candG >= gCost[next])
                    continue;
                if (closedGen[next] == gen)
                    continue;

                if (closedGen[next] != -gen || candG < gCost[next])
                {
                    gCost[next] = candG;
                    parent[next] = current;
                    closedGen[next] = -gen;
                    open.Enqueue(next, candG + OctileHeuristic(nx, ny, gx, gy));
                }
            }
        }

        return false;
    }

    private static float OctileHeuristic(int x, int y, int gx, int gy)
    {
        int dx = Math.Abs(x - gx);
        int dy = Math.Abs(y - gy);
        int minD = Math.Min(dx, dy);
        return (dx + dy + (DiagCost - 2f) * minD) * HeuristicWeight;
    }

    private int NearestPassable(Vec2 pos, int maxRadiusCells)
    {
        int ox = Math.Clamp((int)MathF.Floor((pos.X - baseGrid.OriginX) * 0.25f), 0, baseGrid.W - 1);
        int oy = Math.Clamp((int)MathF.Floor((pos.Y - baseGrid.OriginY) * 0.25f), 0, baseGrid.H - 1);
        int startIdx = oy * baseGrid.W + ox;
        if (buildingCells[startIdx] == 0) return startIdx;

        int bestIdx = -1;
        float bestDistSq = float.PositiveInfinity;
        for (int r = 1; r <= maxRadiusCells; r++)
        {
            int y0 = Math.Max(0, oy - r), y1 = Math.Min(baseGrid.H - 1, oy + r);
            int x0 = Math.Max(0, ox - r), x1 = Math.Min(baseGrid.W - 1, ox + r);
            for (int yy = y0; yy <= y1; yy++)
            {
                for (int xx = x0; xx <= x1; xx++)
                {
                    int idx = yy * baseGrid.W + xx;
                    if (buildingCells[idx] != 0) continue;
                    float dSq = (CellCenter(idx) - pos).LengthSquared;
                    if (dSq < bestDistSq)
                    {
                        bestDistSq = dSq;
                        bestIdx = idx;
                    }
                }
            }
            if (bestIdx >= 0) return bestIdx;
        }
        return -1;
    }

    private AutopilotRouteData Resample(List<Vec2> raw)
    {
        var pts = new List<Vec2>(raw.Count * 2) { raw[0] };
        var tiers = new List<byte>(raw.Count * 2) { RawTierAt(raw[0]) };
        float accum = 0f, nextSample = ResampleStep;

        for (int i = 1; i < raw.Count; i++)
        {
            Vec2 a = raw[i - 1], b = raw[i];
            float len = Vec2.Distance(a, b);
            if (len < 0.05f) continue;
            while (nextSample < accum + len)
            {
                Vec2 pt = Vec2.Lerp(a, b, (nextSample - accum) / len);
                pts.Add(pt);
                tiers.Add(RawTierAt(pt));
                nextSample += ResampleStep;
            }
            accum += len;
        }

        Vec2 tail = raw[^1];
        if ((pts[^1] - tail).LengthSquared > 0.04f)
        {
            pts.Add(tail);
            tiers.Add(RawTierAt(tail));
        }
        else
        {
            pts[^1] = tail;
            tiers[^1] = RawTierAt(tail);
        }

        if (pts.Count < 2)
        {
            pts.Add(tail + new Vec2(0.05f, 0f));
            tiers.Add(RawTierAt(tail));
        }
        return new AutopilotRouteData(pts.ToArray(), tiers.ToArray(), 0f);
    }

    private byte RawTierAt(Vec2 pos)
    {
        int c = CellOf(pos);
        return c >= 0 ? baseGrid.RawTier[c] : (byte)0;
    }
}

internal sealed class VanillaAutopilotDriver
{
    private static readonly float[] SensorSteers = { 0f, -0.15f, 0.15f, -0.35f, 0.35f, -0.65f, 0.65f, -1.0f, 1.0f };
    private const float SteerSlewPerSec = 4.0f;
    private const float LateralAccel = 3.0f;
    private const float RolloutStep = 1.5f;
    private const float BoxLenPad = 0.4f;
    private const float BoxWidthPad = 0.5f;
    private const float RamSpeedCap = 4.0f;
    private const float ArriveRadius = 2.5f;
    private const float WrongWayCos = -0.17364818f; // cos(100 deg)
    private const float RealignCos = 0.42261826f;   // cos(65 deg)

    private readonly WorldMap map;
    private readonly WorldMap.ObstacleQuery sensorQuery;
    private readonly VanillaRoutePlanner planner;
    private readonly VehicleSpec spec;
    private readonly bool[] known;
    private readonly bool[] removed;
    private readonly SimPhysicsEngine physics;
    private readonly List<ObstacleBox> dynamicActors = new(8);
    private readonly HashSet<int> softSeen = new();
    private readonly List<(float Time, Vec2 Pos)> stuckEvents = new(16);

    public readonly HashSet<int> PenaltyCells = new();
    public AutopilotRouteData Route { get; private set; }
    public Vec2 EffectiveGoal { get; private set; }
    public float Progress { get; private set; }

    private float clock;
    private float steerOut;
    private float wrongWayTimer;
    private float stuckTimer;
    private float nextReplanTime = -10f;
    private int senseCounter;
    private float chosenSteer;
    private float lastClearDistance = 8.0f;
    private int lastSoftCount;

    private bool turnaroundActive;
    private bool turnaroundForwardLeg;
    private float turnaroundLegTimer;
    private int turnaroundLegs;
    private float turnSign = 1f;

    private bool recoveryActive;
    private float recoveryTimer;
    private Vec2 recoveryStartPos;
    private float recoverySteer;

    public VanillaAutopilotDriver(
        Scenario scenario,
        VanillaRoutePlanner planner,
        bool[] known,
        bool[] removed,
        SimPhysicsEngine physics)
    {
        map = scenario.Map;
        sensorQuery = map.NewQuery();
        this.planner = planner;
        spec = scenario.Spec;
        this.known = known;
        this.removed = removed;
        this.physics = physics;
    }

    public void Install(AutopilotRouteData route, Vec2 effectiveGoal, Pose2D pose)
    {
        Route = route;
        EffectiveGoal = effectiveGoal;
        Progress = route != null ? route.Project(pose.Pos, 0f, MathF.Min(route.Length, 48f)).S : 0f;
    }

    public DriveCommand Step(
        Pose2D pose,
        float dt,
        out bool requestReplan,
        out bool directAccelMode,
        out float directAccel,
        out bool directHandbrake)
    {
        clock += dt;
        requestReplan = false;
        directAccelMode = false;
        directAccel = 0f;
        directHandbrake = false;

        if (Route == null)
        {
            if (clock >= nextReplanTime)
            {
                nextReplanTime = clock + 3.0f;
                requestReplan = true;
                return new DriveCommand(0f, 0f, DriveState.GlobalReplan, emergencyBrake: true);
            }
            return new DriveCommand(0f, 0f, DriveState.Failed);
        }

        RouteProjection proj = Route.Project(pose.Pos, Progress - 12f, Progress + 36f);
        Progress = proj.S;

        float absSpeed = MathF.Abs(pose.Speed);
        float goalDist = Vec2.Distance(pose.Pos, EffectiveGoal);
        if (goalDist <= ArriveRadius)
        {
            if (absSpeed < 0.8f)
                return new DriveCommand(0f, 0f, DriveState.Arrived);
            steerOut = VehicleModel.MoveTowards(steerOut, 0f, SteerSlewPerSec * dt);
            return new DriveCommand(steerOut, 0f, DriveState.Cruising, emergencyBrake: true);
        }

        if (proj.DistanceSquared > 64f && clock >= nextReplanTime)
        {
            nextReplanTime = clock + 3.0f;
            requestReplan = true;
        }

        Vec2 heading = Vec2.FromAngle(pose.HeadingRad);
        float lookAhead = Math.Clamp(4.5f + 0.9f * absSpeed, 5f, 16f);
        Vec2 aim = Route.PointAt(Progress + lookAhead) - pose.Pos;
        float aimFwdDot = Vec2.Dot(heading, aim);
        float aimCross = Vec2.Cross(heading, aim);
        float alignCos = aim.LengthSquared > 1e-4f ? aimFwdDot / aim.Length : 1f;

        if (recoveryActive)
        {
            recoveryTimer += dt;
            if (recoveryTimer >= 1.8f || (recoveryTimer >= 0.8f && Vec2.Distance(pose.Pos, recoveryStartPos) >= 2.6f))
            {
                recoveryActive = false;
                wrongWayTimer = 0f;
                stuckTimer = 0f;
            }
            else
            {
                directAccelMode = true;
                directAccel = -0.6f;
                steerOut = VehicleModel.MoveTowards(steerOut, recoverySteer, SteerSlewPerSec * dt);
                return new DriveCommand(steerOut, -2.5f, DriveState.LocalManeuver);
            }
        }

        if (turnaroundActive)
        {
            turnaroundLegTimer += dt;
            if (alignCos >= RealignCos && turnaroundLegTimer >= 0.35f)
            {
                turnaroundActive = false;
                wrongWayTimer = 0f;
            }
            else
            {
                if (turnaroundLegTimer >= 1.8f)
                {
                    turnaroundForwardLeg = !turnaroundForwardLeg;
                    turnaroundLegTimer = 0f;
                    turnaroundLegs++;
                    if (turnaroundLegs >= 8)
                    {
                        turnaroundActive = false;
                        wrongWayTimer = 0f;
                        if (clock >= nextReplanTime)
                        {
                            nextReplanTime = clock + 3.0f;
                            requestReplan = true;
                        }
                    }
                }

                if (turnaroundActive)
                {
                    directAccelMode = true;
                    directAccel = turnaroundForwardLeg ? 0.6f : -0.6f;
                    float desiredTurnSteer = turnaroundForwardLeg ? turnSign : -turnSign;
                    steerOut = VehicleModel.MoveTowards(steerOut, desiredTurnSteer, SteerSlewPerSec * dt);
                    return new DriveCommand(steerOut, directAccel * 3f, DriveState.LocalManeuver);
                }
            }
        }

        float preferredSteer = VehicleModel.WheelSteerForCurvature(
            2f * aimCross / MathF.Max(1f, aim.LengthSquared), pose.Speed, spec);

        if (alignCos < WrongWayCos && goalDist > 5.0f)
        {
            wrongWayTimer += dt;
            if (wrongWayTimer >= 2.0f)
            {
                turnaroundActive = true;
                turnaroundForwardLeg = false;
                turnaroundLegTimer = 0f;
                turnaroundLegs = 0;
                turnSign = aimCross >= 0f ? 1f : -1f;
                directAccelMode = true;
                directAccel = -0.6f;
                steerOut = VehicleModel.MoveTowards(steerOut, -turnSign, SteerSlewPerSec * dt);
                return new DriveCommand(steerOut, -2.5f, DriveState.LocalManeuver);
            }
        }
        else
        {
            wrongWayTimer = 0f;
        }

        float horizon = Math.Clamp(7.0f + 1.8f * absSpeed, 8.0f, 26.0f);
        if ((senseCounter++ & 1) == 0)
            EvaluateSensors(pose, preferredSteer, absSpeed, horizon);

        bool hardCloseBlocked = lastClearDistance < 2.2f && absSpeed < 0.5f;
        if (absSpeed < 0.4f || hardCloseBlocked)
        {
            stuckTimer += dt;
            float threshold = hardCloseBlocked ? 1.2f : 2.5f;
            if (stuckTimer >= threshold)
            {
                stuckTimer = 0f;
                int recentInSpot = 0;
                for (int i = stuckEvents.Count - 1; i >= 0; i--)
                {
                    if (clock - stuckEvents[i].Time <= 120f &&
                        Vec2.Distance(pose.Pos, stuckEvents[i].Pos) <= 20f)
                    {
                        recentInSpot++;
                    }
                }
                stuckEvents.Add((clock, pose.Pos));
                if (recentInSpot >= 7) // 120s / 20m 内第 8 次触发 -> 判定无法到达
                    return new DriveCommand(0f, 0f, DriveState.Failed);

                int c0 = planner.CellOf(pose.Pos);
                if (c0 >= 0) PenaltyCells.Add(c0);
                int c1 = planner.CellOf(pose.Pos + heading * 3.5f);
                if (c1 >= 0) PenaltyCells.Add(c1);

                requestReplan = true;
                nextReplanTime = clock + 3.0f;
                recoveryActive = true;
                recoveryTimer = 0f;
                recoveryStartPos = pose.Pos;
                recoverySteer = chosenSteer >= 0f ? -0.8f : 0.8f;

                directAccelMode = true;
                directAccel = -0.6f;
                steerOut = VehicleModel.MoveTowards(steerOut, recoverySteer, SteerSlewPerSec * dt);
                return new DriveCommand(steerOut, -2.5f, DriveState.LocalManeuver, requestGlobalReplan: true);
            }
        }
        else
        {
            stuckTimer = 0f;
        }

        steerOut = VehicleModel.MoveTowards(steerOut, chosenSteer, SteerSlewPerSec * dt);

        byte tier = Route.TierAt(Progress);
        float topSpeed = MathF.Min(spec.MaxSpeed, tier >= 3 ? 11.0f : tier == 2 ? 10.5f : tier == 1 ? 8.0f : 6.0f);
        float targetSpeed = topSpeed;

        // 对齐 Drive 中的 MaxCurvature（s-3 / s / s+3 三点曲率）限速
        float maxCurv = 0f;
        float windowEnd = Progress + MathF.Max(14f, absSpeed * 2.2f);
        for (float s = Progress + 3.0f; s <= windowEnd; s += 3.0f)
        {
            Vec2 a = Route.PointAt(s - 3.0f);
            Vec2 b = Route.PointAt(s);
            Vec2 c = Route.PointAt(s + 3.0f);
            float la = Vec2.Distance(a, b);
            float lb = Vec2.Distance(b, c);
            float lc = Vec2.Distance(a, c);
            float denom = la * lb * lc;
            if (denom > 1e-4f)
            {
                float k = MathF.Abs(2f * Vec2.Cross(b - a, c - b)) / denom;
                if (k > maxCurv) maxCurv = k;
            }
        }
        if (maxCurv > 1e-4f)
            targetSpeed = MathF.Min(targetSpeed, MathF.Max(3.0f, MathF.Sqrt(LateralAccel / maxCurv)));

        // 原版 0xAF172C 无条件按 rollout freeDistance 限制目标车速（空旷直路也会受 horizon 制约）
        targetSpeed = MathF.Min(targetSpeed, 0.75f * MathF.Max(0f, lastClearDistance - 2.5f));

        if (lastClearDistance < horizon || MathF.Abs(chosenSteer - preferredSteer) > 0.10f)
            targetSpeed = MathF.Min(targetSpeed, topSpeed + (4.0f - topSpeed) * MathF.Abs(chosenSteer));

        if (lastSoftCount > 0)
            targetSpeed = MathF.Min(targetSpeed, RamSpeedCap);

        float remDist = Route.Length - Progress;
        targetSpeed = MathF.Min(targetSpeed, MathF.Sqrt(4.0f * MathF.Max(0f, remDist - 2.0f)));

        if (alignCos < WrongWayCos)
            targetSpeed = MathF.Min(targetSpeed, 3.0f);

        return new DriveCommand(steerOut, targetSpeed, DriveState.Cruising,
            emergencyBrake: targetSpeed < 0.3f, requestGlobalReplan: requestReplan);
    }

    private void EvaluateSensors(Pose2D pose, float preferredSteer, float absSpeed, float horizon)
    {
        float safe = MathF.Min(horizon, absSpeed / 0.75f + 2.5f);
        List<int> nearby = sensorQuery.At(pose.Pos, new Vec2(horizon + spec.Length, horizon + spec.Length));
        physics.GetActiveActorBoxes(dynamicActors);

        float bestScore = float.NegativeInfinity;
        float bestSteer = preferredSteer;
        float bestClear = 0f;
        int bestSoft = 0;

        for (int c = 0; c < SensorSteers.Length; c++)
        {
            float steer = SensorSteers[c];
            float curvature = VehicleModel.Curvature(spec, MathF.Max(0f, pose.Speed), steer);
            float clear = horizon;
            softSeen.Clear();

            for (float dist = RolloutStep; dist <= horizon; dist += RolloutStep)
            {
                Pose2D pt = VehicleModel.StepArc(pose.Pos, pose.HeadingRad, dist, curvature);
                ObstacleBox box = new(pt.Pos, new Vec2(spec.Length + BoxLenPad, spec.Width + BoxWidthPad), pt.HeadingRad);

                bool hardHit = false;
                for (int i = 0; i < nearby.Count; i++)
                {
                    int id = nearby[i];
                    if (removed[id] || !known[id]) continue;
                    ObstacleBox obs = map.Obstacles[id].Box;
                    if (!VehicleModel.Overlaps(box, obs)) continue;
                    if (obs.Hard)
                    {
                        hardHit = true;
                        break;
                    }
                    softSeen.Add(id);
                }

                if (!hardHit)
                {
                    for (int i = 0; i < dynamicActors.Count; i++)
                    {
                        ObstacleBox act = dynamicActors[i];
                        if (!VehicleModel.Overlaps(box, act)) continue;
                        if (act.Hard)
                        {
                            hardHit = true;
                            break;
                        }
                        softSeen.Add(-1 - i);
                    }
                }

                if (hardHit)
                {
                    clear = dist - RolloutStep;
                    break;
                }
            }

            int softCount = softSeen.Count;
            float score = MathF.Min(clear, safe) - 1.5f * MathF.Abs(steer - preferredSteer) - 0.15f * softCount;
            if (score > bestScore)
            {
                bestScore = score;
                bestSteer = steer;
                bestClear = clear;
                bestSoft = softCount;
            }
        }

        chosenSteer = bestSteer;
        lastClearDistance = bestClear;
        lastSoftCount = bestSoft;
    }
}
