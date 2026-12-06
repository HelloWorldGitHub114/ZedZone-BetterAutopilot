using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot.Sim;

internal sealed class SimLivePhysicsView : ILiveObstacleView
{
    private const float CellSizeM = 4.0f;
    private const float DiagSizeM = 5.656854f;
    private const float LocalMaxDistM = 20.0f;
    private const int RadiusCells = 18;

    private readonly WorldMap map;
    private readonly WorldMap.ObstacleQuery query;
    private readonly LiveGridDownsampler downsampler = new();
    private readonly Dictionary<long, byte> persistentStatic = new(2048);
    private HashSet<long> memoryHard;
    private Dictionary<long, byte> memorySoft;
    private Dictionary<long, byte> memoryEdges;
    private byte[] flags;
    private float[] localHardM;
    private float originX, originY;
    private int minGX, minGY;
    private int sizeX, sizeY;

    public int HardBlockedCount { get; private set; }
    public bool WasActivelyDriving { get; private set; }
    public Vec2 VehicleForward { get; private set; }

    public SimLivePhysicsView(WorldMap map, bool fullVisibility)
    {
        this.map = map;
        query = map.NewQuery();
        if (fullVisibility)
        {
            for (int i = 0; i < map.Obstacles.Length; i++)
            {
                ObstacleBox box = map.Obstacles[i].Box;
                int minGx = (int)MathF.Floor((box.Center.X - box.Bounds.X) / CellSizeM);
                int maxGx = (int)MathF.Floor((box.Center.X + box.Bounds.X) / CellSizeM);
                int minGy = (int)MathF.Floor((box.Center.Y - box.Bounds.Y) / CellSizeM);
                int maxGy = (int)MathF.Floor((box.Center.Y + box.Bounds.Y) / CellSizeM);
                for (int gy = minGy; gy <= maxGy; gy++)
                for (int gx = minGx; gx <= maxGx; gx++)
                {
                    Vec2 c = new((gx + 0.5f) * CellSizeM, (gy + 0.5f) * CellSizeM);
                    if (VehicleModel.Overlaps(box, new ObstacleBox(c, new Vec2(3.85f, 3.85f), 0f)))
                        persistentStatic[PackKey(gx, gy)] = 3;
                }
            }
        }
    }

    public void Refresh(Vec2 startWorld, Vec2 goalWorld, Vec2 vehicleFwd, bool activelyDriving, bool[] removedProps)
    {
        VehicleForward = vehicleFwd;
        WasActivelyDriving = activelyDriving;

        int baseGX = (int)MathF.Floor(startWorld.X / CellSizeM);
        int baseGY = (int)MathF.Floor(startWorld.Y / CellSizeM);
        minGX = baseGX - RadiusCells;
        minGY = baseGY - RadiusCells;
        originX = minGX * CellSizeM;
        originY = minGY * CellSizeM;
        int size = RadiusCells * 2 + 1;
        sizeX = size;
        sizeY = size;

        int total = size * size;
        if (flags == null || flags.Length != total)
        {
            flags = new byte[total];
            localHardM = new float[total];
        }
        else
        {
            Array.Clear(flags);
        }
        Array.Fill(localHardM, LocalMaxDistM);

        // 统一 1m 精确碰撞体光栅化 -> 4m 降采样（单次宽域空间查询，零多点探针盲区）
        downsampler.BeginWindow(minGX, minGY, size);
        float halfSpan = size * CellSizeM * 0.5f + 2f;
        Vec2 winCenter = new(originX + size * CellSizeM * 0.5f, originY + size * CellSizeM * 0.5f);
        List<int> ids = query.At(winCenter, new Vec2(halfSpan, halfSpan));
        for (int i = 0; i < ids.Count; i++)
        {
            int id = ids[i];
            if (removedProps != null && removedProps[id]) continue;
            WorldObstacle wo = map.Obstacles[id];
            bool isStatic = wo.Box.Hard && wo.Kind != "vehicle";
            bool isStructural = wo.Kind is "building" or "vehicle" or "wreck" or "fence" ||
                LiveGridDownsampler.IsStructuralDimensions(wo.Box.HalfSize.X * 2f, wo.Box.HalfSize.Y * 2f);
            downsampler.StampBox(wo.Box, isStructural, isStatic);
        }

        int hardCount = 0;
        for (int ly = 0; ly < size; ly++)
        {
            int gy = minGY + ly;
            float cy = originY + (ly + 0.5f) * CellSizeM;
            int rowOff = ly * size;
            for (int lx = 0; lx < size; lx++)
            {
                int gx = minGX + lx;
                float cx = originX + (lx + 0.5f) * CellSizeM;
                Vec2 center = new(cx, cy);

                byte cellFlag = downsampler.ClassifyCell4m(lx, ly, out bool isStaticHard);
                int idx = rowOff + lx;
                flags[idx] = cellFlag;
                long key = PackKey(gx, gy);
                if (!isStaticHard || cellFlag == 0) persistentStatic.Remove(key);
                else persistentStatic[key] = cellFlag;
            }
        }

        downsampler.PopulateDiagBridgeBits(flags);

        // 与游戏本体保持 1:1 一致：仅在精确车位/终点单格做 1m 精细侧向封墙放松，不误擦 2.5m 邻格的公路护栏
        downsampler.RelaxCellAndSealUnreachableExits(startWorld.X, startWorld.Y, flags, allowRelaxIfInWall: true);
        downsampler.RelaxCellAndSealUnreachableExits(goalWorld.X, goalWorld.Y, flags, allowRelaxIfInWall: false);

        for (int idx = 0; idx < flags.Length; idx++)
        {
            if ((flags[idx] & 0x03) >= 3)
            {
                localHardM[idx] = 0f;
                hardCount++;
            }
        }

        HardBlockedCount = hardCount;
        if (hardCount > 0)
            RunLocalChamfer(size, size, localHardM);

        int maxGX = minGX + size - 1;
        int maxGY = minGY + size - 1;
        memoryHard = null;
        memorySoft = null;
        memoryEdges = null;
        foreach (var kv in persistentStatic)
        {
            int gx = (int)(kv.Key >> 32);
            int gy = (int)(uint)(kv.Key & 0xFFFFFFFFL);
            if (gx >= minGX && gx <= maxGX && gy >= minGY && gy <= maxGY) continue;

            byte interior = (byte)(kv.Value & 0x03);
            byte edge = (byte)(kv.Value & 0x0C);
            if (interior >= 3)
            {
                memoryHard ??= new HashSet<long>();
                memoryHard.Add(kv.Key);
            }
            else if (interior >= 1)
            {
                memorySoft ??= new Dictionary<long, byte>();
                memorySoft[kv.Key] = interior == 2 ? (byte)3 : (byte)1;
            }
            if (edge != 0)
            {
                memoryEdges ??= new Dictionary<long, byte>();
                memoryEdges[kv.Key] = edge;
            }
        }
    }

    public bool IsHardBlockedWorld(float wx, float wy)
    {
        if (TryWorldToLocal(wx, wy, out int lx, out int ly))
            return (flags[ly * sizeX + lx] & 0x03) >= 3;

        if (memoryHard != null && memoryHard.Count > 0)
        {
            int gx = (int)MathF.Floor(wx / CellSizeM);
            int gy = (int)MathF.Floor(wy / CellSizeM);
            return memoryHard.Contains(PackKey(gx, gy));
        }
        return false;
    }

    private byte GetEdgeBitsCell(int gx, int gy)
    {
        int lx = gx - minGX;
        int ly = gy - minGY;
        if ((uint)lx < (uint)sizeX && (uint)ly < (uint)sizeY)
            return (byte)(flags[ly * sizeX + lx] & 0x0C);
        if (memoryEdges != null && memoryEdges.TryGetValue(PackKey(gx, gy), out byte eb))
            return eb;
        return 0;
    }

    private bool IsCardinalEdgeBlocked(int gx, int gy, int dx, int dy)
    {
        if (dx > 0) return (GetEdgeBitsCell(gx, gy) & 0x08) != 0;
        if (dx < 0) return (GetEdgeBitsCell(gx - 1, gy) & 0x08) != 0;
        if (dy > 0) return (GetEdgeBitsCell(gx, gy) & 0x04) != 0;
        if (dy < 0) return (GetEdgeBitsCell(gx, gy - 1) & 0x04) != 0;
        return false;
    }

    public bool IsEdgeBlockedWorld(float fromWX, float fromWY, int dx, int dy)
    {
        int gx = (int)MathF.Floor(fromWX / CellSizeM);
        int gy = (int)MathF.Floor(fromWY / CellSizeM);
        if (dx == 0 || dy == 0)
            return IsCardinalEdgeBlocked(gx, gy, dx, dy);
        return IsCardinalEdgeBlocked(gx, gy, dx, 0) ||
               IsCardinalEdgeBlocked(gx, gy, 0, dy) ||
               IsCardinalEdgeBlocked(gx + dx, gy, 0, dy) ||
               IsCardinalEdgeBlocked(gx, gy + dy, dx, 0);
    }

    public byte GetSoftDensityWorld(float wx, float wy)
    {
        if (TryWorldToLocal(wx, wy, out int lx, out int ly))
        {
            byte f = (byte)(flags[ly * sizeX + lx] & 0x03);
            return f == 2 ? (byte)3 : f == 1 ? (byte)1 : (byte)0;
        }

        if (memorySoft != null && memorySoft.Count > 0)
        {
            int gx = (int)MathF.Floor(wx / CellSizeM);
            int gy = (int)MathF.Floor(wy / CellSizeM);
            if (memorySoft.TryGetValue(PackKey(gx, gy), out byte d))
                return d;
        }
        return 0;
    }

    public float GetLocalHardDistWorld(float wx, float wy, float fallback)
    {
        if (TryWorldToLocal(wx, wy, out int lx, out int ly))
        {
            float d = localHardM[ly * sizeX + lx];
            return d < fallback ? d : fallback;
        }

        if (memoryHard != null && memoryHard.Count > 0)
        {
            int gx = (int)MathF.Floor(wx / CellSizeM);
            int gy = (int)MathF.Floor(wy / CellSizeM);
            if (memoryHard.Contains(PackKey(gx, gy)))
                return 0f;
        }
        return fallback;
    }

    public void BakeToGrid(
        GlobalPlanGrid grid,
        int gen,
        int[] liveGen,
        byte[] liveFlags,
        byte[] liveSoft,
        float[] liveHardDist)
    {
        int w = grid.Width;
        int h = grid.Height;
        int baseGx = grid.BaseGx;
        int baseGy = grid.BaseGy;

        for (int ly = 0; ly < sizeY; ly++)
        {
            int gy = (minGY + ly) - baseGy;
            if ((uint)gy >= (uint)h) continue;
            int localRow = ly * sizeX;
            int gridRow = gy * w;
            for (int lx = 0; lx < sizeX; lx++)
            {
                int gx = (minGX + lx) - baseGx;
                if ((uint)gx >= (uint)w) continue;

                int lIdx = localRow + lx;
                byte raw = flags[lIdx];
                byte interior = (byte)(raw & 0x03);
                byte lf = (byte)((raw & 0xEC) | 0x10); // 实时窗口内物理已精确核验（含 0x20/0x40 对角桥与 0x80 不可撞碎硬结构标记）
                if (interior >= 3) lf |= 0x01;

                int gIdx = gridRow + gx;
                liveGen[gIdx] = gen;
                liveFlags[gIdx] = lf;
                liveSoft[gIdx] = interior == 2 ? (byte)3 : interior == 1 ? (byte)1 : (byte)0;
                liveHardDist[gIdx] = localHardM[lIdx];
            }
        }

        if (memoryHard != null)
        {
            foreach (long key in memoryHard)
            {
                int gx = (int)(key >> 32) - baseGx;
                int gy = (int)key - baseGy;
                if ((uint)gx >= (uint)w || (uint)gy >= (uint)h) continue;
                int gIdx = gy * w + gx;
                if (liveGen[gIdx] != gen)
                {
                    liveGen[gIdx] = gen;
                    liveFlags[gIdx] = 0x81;
                    liveSoft[gIdx] = 0;
                    liveHardDist[gIdx] = 0f;
                }
            }
        }

        if (memorySoft != null)
        {
            foreach (var kv in memorySoft)
            {
                int gx = (int)(kv.Key >> 32) - baseGx;
                int gy = (int)kv.Key - baseGy;
                if ((uint)gx >= (uint)w || (uint)gy >= (uint)h) continue;
                int gIdx = gy * w + gx;
                if (liveGen[gIdx] != gen)
                {
                    liveGen[gIdx] = gen;
                    liveFlags[gIdx] = 0;
                    liveSoft[gIdx] = kv.Value;
                    liveHardDist[gIdx] = float.PositiveInfinity;
                }
                else
                {
                    liveSoft[gIdx] = kv.Value;
                }
            }
        }

        if (memoryEdges != null)
        {
            foreach (var kv in memoryEdges)
            {
                int gx = (int)(kv.Key >> 32) - baseGx;
                int gy = (int)kv.Key - baseGy;
                if ((uint)gx >= (uint)w || (uint)gy >= (uint)h) continue;
                int gIdx = gy * w + gx;
                if (liveGen[gIdx] != gen)
                {
                    liveGen[gIdx] = gen;
                    liveFlags[gIdx] = (byte)((kv.Value & 0x0C) | 0x80);
                    liveSoft[gIdx] = 0;
                    liveHardDist[gIdx] = float.PositiveInfinity;
                }
                else
                {
                    liveFlags[gIdx] |= (byte)((kv.Value & 0x0C) | 0x80);
                }
            }
        }
    }

    private bool TryWorldToLocal(float wx, float wy, out int lx, out int ly)
    {
        lx = (int)MathF.Floor((wx - originX) / CellSizeM);
        ly = (int)MathF.Floor((wy - originY) / CellSizeM);
        return (uint)lx < (uint)sizeX && (uint)ly < (uint)sizeY;
    }

    private static long PackKey(int gx, int gy) => ((long)gx << 32) | (uint)gy;

    private static void RunLocalChamfer(int w, int h, float[] d)
    {
        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            int prev = row - w;
            for (int x = 0; x < w; x++)
            {
                int i = row + x;
                float best = d[i];
                if (best <= 0f) continue;
                if (x > 0) best = Math.Min(best, d[i - 1] + CellSizeM);
                if (y > 0)
                {
                    best = Math.Min(best, d[prev + x] + CellSizeM);
                    if (x > 0) best = Math.Min(best, d[prev + x - 1] + DiagSizeM);
                    if (x + 1 < w) best = Math.Min(best, d[prev + x + 1] + DiagSizeM);
                }
                d[i] = best;
            }
        }

        for (int y = h - 1; y >= 0; y--)
        {
            int row = y * w;
            int next = row + w;
            for (int x = w - 1; x >= 0; x--)
            {
                int i = row + x;
                float best = d[i];
                if (best <= 0f) continue;
                if (x + 1 < w) best = Math.Min(best, d[i + 1] + CellSizeM);
                if (y + 1 < h)
                {
                    best = Math.Min(best, d[next + x] + CellSizeM);
                    if (x + 1 < w) best = Math.Min(best, d[next + x + 1] + DiagSizeM);
                    if (x > 0) best = Math.Min(best, d[next + x - 1] + DiagSizeM);
                }
                d[i] = best;
            }
        }
    }
}

internal static class SimGlobalAdapter
{
    internal sealed class CachedMapAssets
    {
        public GlobalPlanGrid Grid;
        public WorldKnowledgeSnapshot FullChunkSnapshot;
        public Dictionary<long, WorldCellInfo> ExploredCells;
        public HashSet<long> ExploredChunkKeys;
        public Dictionary<long, List<(int wx, int wy)>> StreetsByChunk;
        public Dictionary<long, List<WorldObstacle>> ObstaclesByChunk;
    }

    public sealed class SimWorldKnowledge
    {
        private readonly CachedMapAssets assets;
        private readonly bool dynamicReveal;
        private readonly Dictionary<long, WorldCellInfo> cells;
        private readonly HashSet<long> revealedChunks;
        private int lastChunkX = int.MinValue;
        private int lastChunkY = int.MinValue;
        private long revision = 1;

        public WorldKnowledgeSnapshot Snapshot { get; private set; }

        internal SimWorldKnowledge(WorldMap map, CachedMapAssets assets, bool fullVisibility)
        {
            this.assets = assets;
            if (fullVisibility)
            {
                Snapshot = assets.FullChunkSnapshot;
            }
            else if (map.Chunks.Length > 0)
            {
                dynamicReveal = true;
                cells = new Dictionary<long, WorldCellInfo>(assets.ExploredCells);
                revealedChunks = new HashSet<long>(assets.ExploredChunkKeys);
                Snapshot = new WorldKnowledgeSnapshot(
                    new Dictionary<long, WorldCellInfo>(cells),
                    new HashSet<long>(revealedChunks),
                    revision);
            }
        }

        public bool RevealAround(Vec2 pos)
        {
            if (!dynamicReveal) return false;
            int vcx = (int)MathF.Floor((pos.X + 48f) / WorldChunkDecoder.ChunkSize);
            int vcy = (int)MathF.Floor((pos.Y + 48f) / WorldChunkDecoder.ChunkSize);
            if (vcx == lastChunkX && vcy == lastChunkY) return false;
            lastChunkX = vcx;
            lastChunkY = vcy;

            bool changed = false;
            for (int dy = -1; dy <= 1; dy++)
            {
                for (int dx = -1; dx <= 1; dx++)
                {
                    int cx = vcx + dx;
                    int cy = vcy + dy;
                    long ck = WorldChunkDecoder.PackCellKey(cx, cy);
                    if (!revealedChunks.Add(ck)) continue;

                    bool anyData = false;
                    if (assets.StreetsByChunk.TryGetValue(ck, out var streetList))
                    {
                        for (int i = 0; i < streetList.Count; i++)
                            WorldChunkDecoder.AddStreetCell(cells, streetList[i].wx, streetList[i].wy);
                        anyData = true;
                    }
                    if (assets.ObstaclesByChunk.TryGetValue(ck, out var obsList))
                    {
                        for (int i = 0; i < obsList.Count; i++)
                            StampWorldObstacle(cells, obsList[i]);
                        anyData = true;
                    }
                    if (anyData) changed = true;
                }
            }

            if (changed)
                Snapshot = new WorldKnowledgeSnapshot(
                    new Dictionary<long, WorldCellInfo>(cells),
                    new HashSet<long>(revealedChunks),
                    ++revision);
            return changed;
        }
    }

    private static readonly ConditionalWeakTable<WorldMap, CachedMapAssets> MapCache = new();

    public static SimWorldKnowledge CreateRunKnowledge(
        WorldMap map,
        bool fullVisibility,
        out GlobalPlanGrid grid)
    {
        CachedMapAssets assets = MapCache.GetValue(map, BuildMapAssets);
        grid = assets.Grid;
        return new SimWorldKnowledge(map, assets, fullVisibility);
    }

    public static void GetAssets(
        WorldMap map,
        bool fullVisibility,
        out GlobalPlanGrid grid,
        out WorldKnowledgeSnapshot worldSnap)
    {
        CachedMapAssets assets = MapCache.GetValue(map, BuildMapAssets);
        grid = assets.Grid;
        worldSnap = (fullVisibility || map.Chunks.Length > 0)
            ? (fullVisibility ? assets.FullChunkSnapshot : new WorldKnowledgeSnapshot(new Dictionary<long, WorldCellInfo>(assets.ExploredCells), new HashSet<long>(assets.ExploredChunkKeys)))
            : null;
    }

    public static GlobalPlanConfig ToGlobalConfig(DriveConfig cfg, float vehicleTopSpeed = 0f,
        float offroadMult = 4.0f, float breakableFenceDetourSec = 0f) => new()
    {
        VehicleTopSpeed = vehicleTopSpeed,
        HighwaySpeed = cfg.HighwaySpeed,
        SecondarySpeed = cfg.SecondarySpeed,
        DirtSpeed = cfg.DirtSpeed,
        FieldSpeed = cfg.FieldSpeed,
        PreferRoads = true,
        OffroadMult = offroadMult,
        ClearanceWeight = 1.0f,
        PlanningBudgetMs = 450.0f,
        BreakableFenceDetourSec = breakableFenceDetourSec
    };

    public static CenterSnapFunc CreateCenterSnapper(WorldMap map)
    {
        if (map.Centerlines == null || map.Centerlines.Length == 0) return null;
        return (Vec2 wp, float maxRadius, out Vec2 snapped) =>
        {
            float bestDistSq = maxRadius * maxRadius;
            Vec2 best = default;
            bool found = false;
            Vec2[][] lines = map.Centerlines;
            for (int li = 0; li < lines.Length; li++)
            {
                Vec2[] pts = lines[li];
                for (int i = 1; i < pts.Length; i++)
                {
                    Vec2 a = pts[i - 1];
                    Vec2 b = pts[i];
                    Vec2 ab = b - a;
                    float lenSq = ab.LengthSquared;
                    if (lenSq < 1e-4f) continue;
                    float t = Math.Clamp(Vec2.Dot(wp - a, ab) / lenSq, 0f, 1f);
                    Vec2 cand = a + ab * t;
                    float dSq = (wp - cand).LengthSquared;
                    if (dSq < bestDistSq)
                    {
                        bestDistSq = dSq;
                        best = cand;
                        found = true;
                    }
                }
            }
            snapped = best;
            return found;
        };
    }

    private static CachedMapAssets BuildMapAssets(WorldMap map)
    {
        int w = (map.Width + 3) / 4;
        int h = (map.Height + 3) / 4;
        int n = w * h;

        float[] baseCost = new float[n];
        byte[] tier = new byte[n];
        byte[] street = new byte[n];
        byte[] obsTiles = new byte[n];

        Span<int> samples = stackalloc int[5];
        for (int yy = 0; yy < h; yy++)
        {
            for (int xx = 0; xx < w; xx++)
            {
                samples.Clear();
                for (int dy = 0; dy < 4 && yy * 4 + dy < map.Height; dy++)
                {
                    int row = (yy * 4 + dy) * map.Width;
                    for (int dx = 0; dx < 4 && xx * 4 + dx < map.Width; dx++)
                    {
                        int tile = row + xx * 4 + dx;
                        samples[map.RoadTiers[tile]]++;
                        if (map.Streets[tile] != 0) samples[4]++;
                    }
                }
                byte t = samples[3] >= 5 ? (byte)3 : samples[2] >= 5 ? (byte)2 : samples[1] >= 5 ? (byte)1 : (byte)0;
                byte st = samples[4] >= 4 ? (byte)1 : (byte)0;
                int idx = yy * w + xx;
                tier[idx] = t;
                street[idx] = st;
                baseCost[idx] = t >= 2 ? 1.0f : st != 0 ? 1.2f : t == 1 ? 1.6f : 4.0f;
            }
        }

        var exploredChunkSet = new HashSet<long>(Math.Max(16, map.Chunks.Length));
        var exploredCells = new Dictionary<long, WorldCellInfo>(8192);
        for (int i = 0; i < map.Chunks.Length; i++)
        {
            MapChunk ch = map.Chunks[i];
            exploredChunkSet.Add(WorldChunkDecoder.PackCellKey(ch.Cx, ch.Cy));
            if (ch.HidesMainRoad)
            {
                int cwx = ch.Cx * WorldChunkDecoder.ChunkSize;
                int cwy = ch.Cy * WorldChunkDecoder.ChunkSize;
                for (int ly = -48; ly < 48; ly += 4)
                    for (int lx = -48; lx < 48; lx += 4)
                        WorldChunkDecoder.SetHidesMainRoad(exploredCells, cwx + lx, cwy + ly);
            }
        }

        // 将已探索区块的街道瓦片写入 WorldKnowledgeSnapshot
        var streetsByChunk = new Dictionary<long, List<(int wx, int wy)>>(64);
        for (int tileY = 0; tileY < map.Height; tileY++)
        {
            int wy = map.OriginY + tileY;
            int cy = (int)MathF.Floor((wy + 48f) / WorldChunkDecoder.ChunkSize);
            int row = tileY * map.Width;
            for (int tileX = 0; tileX < map.Width; tileX++)
            {
                if (map.Streets[row + tileX] == 0) continue;
                int wx = map.OriginX + tileX;
                int cx = (int)MathF.Floor((wx + 48f) / WorldChunkDecoder.ChunkSize);
                long ck = WorldChunkDecoder.PackCellKey(cx, cy);
                if (map.Chunks.Length == 0 || exploredChunkSet.Contains(ck))
                    WorldChunkDecoder.AddStreetCell(exploredCells, wx, wy);
                else
                {
                    if (!streetsByChunk.TryGetValue(ck, out var list))
                    {
                        list = new List<(int, int)>(256);
                        streetsByChunk[ck] = list;
                    }
                    list.Add((wx, wy));
                }
            }
        }

        var allCells = new Dictionary<long, WorldCellInfo>(exploredCells);
        var obstaclesByChunk = new Dictionary<long, List<WorldObstacle>>(64);

        for (int i = 0; i < map.Obstacles.Length; i++)
        {
            WorldObstacle wo = map.Obstacles[i];
            ObstacleBox box = wo.Box;

            if (wo.InitiallyKnown)
            {
                int lowX = Math.Max(0, (int)MathF.Floor((box.Center.X - box.Bounds.X - map.OriginX) * 0.25f));
                int highX = Math.Min(w - 1, (int)MathF.Floor((box.Center.X + box.Bounds.X - map.OriginX) * 0.25f));
                int lowY = Math.Max(0, (int)MathF.Floor((box.Center.Y - box.Bounds.Y - map.OriginY) * 0.25f));
                int highY = Math.Min(h - 1, (int)MathF.Floor((box.Center.Y + box.Bounds.Y - map.OriginY) * 0.25f));
                for (int yy = lowY; yy <= highY; yy++)
                for (int xx = lowX; xx <= highX; xx++)
                {
                    int idx = yy * w + xx;
                    Vec2 cc = new(map.OriginX + xx * 4 + 2f, map.OriginY + yy * 4 + 2f);
                    if (VehicleModel.SignedDistance(cc, box) < 0.95f)
                        baseCost[idx] = float.PositiveInfinity;
                }
            }

            StampWorldObstacle(allCells, wo);
            int ocx = (int)MathF.Floor((box.Center.X + 48f) / WorldChunkDecoder.ChunkSize);
            int ocy = (int)MathF.Floor((box.Center.Y + 48f) / WorldChunkDecoder.ChunkSize);
            long ock = WorldChunkDecoder.PackCellKey(ocx, ocy);
            if (map.Chunks.Length == 0 ? wo.InitiallyKnown : exploredChunkSet.Contains(ock))
                StampWorldObstacle(exploredCells, wo);
            else if (map.Chunks.Length > 0)
            {
                if (!obstaclesByChunk.TryGetValue(ock, out var list))
                {
                    list = new List<WorldObstacle>(64);
                    obstaclesByChunk[ock] = list;
                }
                list.Add(wo);
            }
        }

        int[] comp = GlobalPlanGrid.ComputeConnectedComponents(w, h, baseCost);
        float[] hardDist = GlobalPlanGrid.BuildHardDistanceField(w, h, baseCost);
        float[] roadDist = GlobalPlanGrid.BuildRoadDistanceField(w, h, baseCost, tier, street);

        var grid = new GlobalPlanGrid(
            w, h,
            map.OriginX + 2f,
            map.OriginY + 2f,
            baseCost, tier, street, comp, obsTiles, hardDist, roadDist);

        return new CachedMapAssets
        {
            Grid = grid,
            FullChunkSnapshot = new WorldKnowledgeSnapshot(allCells, exploredChunkSet.Count > 0 ? exploredChunkSet : null),
            ExploredCells = exploredCells,
            ExploredChunkKeys = exploredChunkSet,
            StreetsByChunk = streetsByChunk,
            ObstaclesByChunk = obstaclesByChunk
        };
    }

    private static void StampWorldObstacle(Dictionary<long, WorldCellInfo> dst, WorldObstacle wo)
    {
        ObstacleBox box = wo.Box;
        if (wo.Kind == "building")
        {
            int minX = (int)MathF.Floor(box.Center.X - box.HalfSize.X + 0.01f);
            int maxX = (int)MathF.Floor(box.Center.X + box.HalfSize.X - 0.01f);
            int minY = (int)MathF.Floor(box.Center.Y - box.HalfSize.Y + 0.01f);
            int maxY = (int)MathF.Floor(box.Center.Y + box.HalfSize.Y - 0.01f);
            for (int ty = minY; ty <= maxY; ty++)
                for (int tx = minX; tx <= maxX; tx++)
                    WorldChunkDecoder.AddHardStructuralTile(dst, tx, ty);
        }
        else if (wo.Kind == "vehicle")
        {
            float angDeg = MathF.Atan2(box.Sin, box.Cos) / VehicleModel.DegToRad;
            WorldChunkDecoder.StampVehicleBox(dst, box.Center.X, box.Center.Y, wo.AttrId > 0 ? wo.AttrId : 1, angDeg);
        }
        else if (wo.Kind == "wreck")
        {
            StampRotatedHardBox(dst, box, isWreck: true);
        }
        else if (wo.Kind == "prop" && wo.AttrId <= -10)
        {
            StampRotatedHardBox(dst, box, isWreck: false, setWallIfLarge: Math.Min(box.HalfSize.X, box.HalfSize.Y) >= 1.0f);
        }
        else if (!box.Hard && (wo.Kind == "fence" || LiveGridDownsampler.IsStructuralDimensions(box.HalfSize.X * 2f, box.HalfSize.Y * 2f)))
        {
            WorldChunkDecoder.StampRotatedBreakableBox(
                dst,
                box.Center.X,
                box.Center.Y,
                box.HalfSize.X * 2f,
                box.HalfSize.Y * 2f,
                box.Cos,
                box.Sin);
        }
        else
        {
            int dir = MathF.Abs(box.Sin) > MathF.Abs(box.Cos) ? 2 : 0;
            float w = dir == 2 ? box.HalfSize.Y * 2f : box.HalfSize.X * 2f;
            float h = dir == 2 ? box.HalfSize.X * 2f : box.HalfSize.Y * 2f;
            WorldChunkDecoder.StampObjectBox(
                dst,
                box.Center.X,
                box.Center.Y,
                dir,
                new TerrainAttrSpec(true, !box.Hard, w, h));
        }
    }

    private static void StampRotatedHardBox(Dictionary<long, WorldCellInfo> dst, ObstacleBox box, bool isWreck, bool setWallIfLarge = false)
    {
        float cellOnAxis = (MathF.Abs(box.Cos) + MathF.Abs(box.Sin)) * 0.38f;
        int minTx = (int)MathF.Floor(box.Center.X - box.Bounds.X);
        int maxTx = (int)MathF.Floor(box.Center.X + box.Bounds.X);
        int minTy = (int)MathF.Floor(box.Center.Y - box.Bounds.Y);
        int maxTy = (int)MathF.Floor(box.Center.Y + box.Bounds.Y);
        Dictionary<long, int> cellCounts = null;
        for (int ty = minTy; ty <= maxTy; ty++)
        {
            for (int tx = minTx; tx <= maxTx; tx++)
            {
                Vec2 d = new Vec2(tx + 0.5f, ty + 0.5f) - box.Center;
                if (MathF.Abs(Vec2.Dot(d, box.Axis)) > box.HalfSize.X + cellOnAxis ||
                    MathF.Abs(Vec2.Cross(box.Axis, d)) > box.HalfSize.Y + cellOnAxis)
                    continue;
                WorldChunkDecoder.AddHardStructuralTile(dst, tx, ty);
                long k = WorldChunkDecoder.PackCellKey(tx >> 2, ty >> 2);
                cellCounts ??= new Dictionary<long, int>(4);
                cellCounts.TryGetValue(k, out int cnt);
                cellCounts[k] = cnt + 1;
            }
        }
        if (cellCounts != null && (isWreck || setWallIfLarge))
        {
            foreach (var kv in cellCounts)
            {
                dst.TryGetValue(kv.Key, out var info);
                if (isWreck) info.HasWreck = true;
                if (setWallIfLarge && kv.Value >= 4) info.WallFlags |= 0x01;
                dst[kv.Key] = info;
            }
        }
    }
}
