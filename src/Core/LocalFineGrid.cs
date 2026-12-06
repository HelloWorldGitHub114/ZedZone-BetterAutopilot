using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace ZedZone.BetterAutopilot.Core;

public sealed class LocalFineGrid
{
    public const int Size = 96;
    public const float ClearanceCap = 20f;
    private const int BucketSize = 6, BucketSide = Size / BucketSize;
    private const int MemoryCapacity = 32768;

    public readonly byte[] CellFlags = new byte[Size * Size];
    public readonly float[] HardClearanceM = new float[Size * Size];
    public readonly float[] PropClearanceM = new float[Size * Size];
    private readonly byte[] stamped = new byte[Size * Size];
    private readonly bool[] propCells = new bool[Size * Size];
    private readonly int[] buckets = new int[BucketSide * BucketSide];
    private ObstacleBox[] obstacles = new ObstacleBox[1024];
    private int[] seen = new int[1024];
    private BucketEntry[] entries = new BucketEntry[4096];
    private readonly int[] bfsQueue = new int[Size * Size];
    private readonly int[] bfsVisited = new int[Size * Size];
    private readonly int[] bfsTargets = new int[Size * Size];
    private int obstacleCount, entryCount, queryGeneration, stampedCount, bfsGen;
    private bool hasProps;

    private readonly Dictionary<long, int> memory = new(MemoryCapacity);
    private readonly Dictionary<long, int> macroMemory = new();
    private readonly MemoryEntry[] memoryEntries = new MemoryEntry[MemoryCapacity];
    private int newest = -1, oldest = -1;
    private struct MemoryEntry { public long Key; public int Older, Newer; }
    private struct BucketEntry { public int Obstacle, Next; }

    public int OriginX { get; private set; }
    public int OriginY { get; private set; }
    public int Revision { get; private set; }
    public int ObstacleCount => obstacleCount;
    public int StampedCount => stampedCount;
    public IReadOnlyDictionary<long, int> RememberedMacroCells => macroMemory;
    public static long CellKey(int x, int y) => ((long)x << 32) | (uint)y;
    public static int KeyX(long key) => (int)(key >> 32);
    public static int KeyY(long key) => (int)key;

    public void BeginWindow(int originX, int originY)
    {
        OriginX = originX; OriginY = originY;
        Array.Clear(CellFlags);
        Array.Clear(stamped);
        Array.Clear(propCells);
        Array.Fill(buckets, -1);
        obstacleCount = entryCount = stampedCount = 0;
        hasProps = false;
        if (memory.Count == 0) return;

        // 按 4m 粗格先行过滤，未命中的粗格整块跳过 16 次哈希查表
        int minMx = originX >> 2;
        int maxMx = (originX + Size - 1) >> 2;
        int minMy = originY >> 2;
        int maxMy = (originY + Size - 1) >> 2;
        for (int my = minMy; my <= maxMy; my++)
        {
            int y0 = Math.Max(originY, my << 2);
            int y1 = Math.Min(originY + Size - 1, (my << 2) + 3);
            for (int mx = minMx; mx <= maxMx; mx++)
            {
                if (!macroMemory.ContainsKey(CellKey(mx, my))) continue;
                int x0 = Math.Max(originX, mx << 2);
                int x1 = Math.Min(originX + Size - 1, (mx << 2) + 3);
                for (int wy = y0; wy <= y1; wy++)
                {
                    int row = (wy - originY) * Size;
                    for (int wx = x0; wx <= x1; wx++)
                    {
                        if (!memory.ContainsKey(CellKey(wx, wy))) continue;
                        int idx = row + (wx - originX);
                        CellFlags[idx] = stamped[idx] = 3;
                        stampedCount++;
                    }
                }
            }
        }
    }

    public bool IsCellStampedHard(int worldX, int worldY)
    {
        int xx = worldX - OriginX, yy = worldY - OriginY;
        if ((uint)xx >= Size || (uint)yy >= Size) return false;
        return stamped[yy * Size + xx] >= 2;
    }

    public void StampCell(int worldX, int worldY, byte flag, bool remember = true)
    {
        if (flag >= 2 && remember) Remember(worldX, worldY);
        int xx = worldX - OriginX, yy = worldY - OriginY;
        if ((uint)xx >= Size || (uint)yy >= Size) return;
        int index = yy * Size + xx;
        if (stamped[index] != 0) stampedCount--;
        stamped[index] = flag;
        if (flag != 0) stampedCount++;
        propCells[index] = flag == 1;
        CellFlags[index] = flag;
        hasProps |= flag == 1;
    }

    private void Remember(int worldX, int worldY)
    {
        long key = CellKey(worldX, worldY);
        if (memory.TryGetValue(key, out int index))
        {
            if (index == newest) return;
            UnlinkMemory(index);
        }
        else
        {
            if (memory.Count == MemoryCapacity)
            {
                index = oldest;
                long expired = memoryEntries[index].Key;
                memory.Remove(expired);
                long oldMacro = CellKey(KeyX(expired) >> 2, KeyY(expired) >> 2);
                if (macroMemory[oldMacro] == 1) macroMemory.Remove(oldMacro);
                else macroMemory[oldMacro]--;
                UnlinkMemory(index);
            }
            else index = memory.Count;
            memory[key] = index;
            long macroKey = CellKey(worldX >> 2, worldY >> 2);
            macroMemory.TryGetValue(macroKey, out int count);
            macroMemory[macroKey] = count + 1;
        }
        memoryEntries[index] = new MemoryEntry { Key = key, Older = newest, Newer = -1 };
        if (newest >= 0) memoryEntries[newest].Newer = index;
        else oldest = index;
        newest = index;
    }

    private void UnlinkMemory(int index)
    {
        MemoryEntry entry = memoryEntries[index];
        if (entry.Older < 0) oldest = entry.Newer;
        else memoryEntries[entry.Older].Newer = entry.Newer;
        if (entry.Newer < 0) newest = entry.Older;
        else memoryEntries[entry.Newer].Older = entry.Older;
    }

    public void AddObstacle(ObstacleBox box, bool remember = false)
    {
        Vec2 bounds = box.Bounds, local = box.Center - new Vec2(OriginX, OriginY);
        int minX = Math.Max(0, (int)MathF.Floor(local.X - bounds.X));
        int minY = Math.Max(0, (int)MathF.Floor(local.Y - bounds.Y));
        int maxX = Math.Min(Size - 1, (int)MathF.Floor(local.X + bounds.X));
        int maxY = Math.Min(Size - 1, (int)MathF.Floor(local.Y + bounds.Y));
        if (maxX < minX || maxY < minY) return;

        int id = obstacleCount++;
        if (id == obstacles.Length)
        {
            Array.Resize(ref obstacles, id * 2);
            Array.Resize(ref seen, id * 2);
        }
        obstacles[id] = box;
        hasProps |= !box.Hard;
        for (int yy = minY / BucketSize; yy <= maxY / BucketSize; yy++)
        for (int xx = minX / BucketSize; xx <= maxX / BucketSize; xx++)
        {
            int bucket = yy * BucketSide + xx;
            if (entryCount == entries.Length) Array.Resize(ref entries, entryCount * 2);
            entries[entryCount] = new BucketEntry { Obstacle = id, Next = buckets[bucket] };
            buckets[bucket] = entryCount++;
        }
        float cellOnAxis = (MathF.Abs(box.Cos) + MathF.Abs(box.Sin)) * 0.5f;
        for (int yy = minY; yy <= maxY; yy++)
        for (int xx = minX; xx <= maxX; xx++)
        {
            Vec2 delta = new Vec2(xx + 0.5f, yy + 0.5f) - local;
            if (MathF.Abs(Vec2.Dot(delta, box.Axis)) > box.HalfSize.X + cellOnAxis ||
                MathF.Abs(Vec2.Cross(box.Axis, delta)) > box.HalfSize.Y + cellOnAxis) continue;
            int index = yy * Size + xx;
            if (!box.Hard)
            {
                // 栅格上硬障碍和小道具可能占同一格，两张距离图都需要保留这格。
                propCells[index] = true;
                if (CellFlags[index] == 0) CellFlags[index] = 1;
                continue;
            }
            CellFlags[index] = 2;
            if (stamped[index] == 3) { stamped[index] = 0; stampedCount--; }
            if (remember) Remember(OriginX + xx, OriginY + yy);
        }
    }

    public void FinalizeClearanceField()
    {
        for (int index = 0; index < CellFlags.Length; index++)
        {
            byte flag = CellFlags[index];
            HardClearanceM[index] = flag >= 2 ? 0 : ClearanceCap;
            PropClearanceM[index] = propCells[index] ? 0 : ClearanceCap;
        }
        Chamfer(HardClearanceM, Size, Size, 1);
        if (hasProps) Chamfer(PropClearanceM, Size, Size, 1);
        Revision++;
    }

    internal static void Chamfer(float[] values, int width, int height, float unit)
    {
        float diagonal = unit * 1.41421356f;
        for (int yy = 0; yy < height; yy++)
        {
            int start = yy * width, end = start + width - 1;
            for (int index = start; index <= end; index++)
            {
                float value = values[index];
                if (value == 0) continue;
                if (index > start) value = MathF.Min(value, values[index - 1] + unit);
                if (yy > 0)
                {
                    int above = index - width;
                    value = MathF.Min(value, values[above] + unit);
                    if (index > start) value = MathF.Min(value, values[above - 1] + diagonal);
                    if (index < end) value = MathF.Min(value, values[above + 1] + diagonal);
                }
                values[index] = value;
            }
        }
        for (int yy = height - 1; yy >= 0; yy--)
        {
            int start = yy * width, end = start + width - 1;
            for (int index = end; index >= start; index--)
            {
                float value = values[index];
                if (value == 0) continue;
                if (index < end) value = MathF.Min(value, values[index + 1] + unit);
                if (yy + 1 < height)
                {
                    int below = index + width;
                    value = MathF.Min(value, values[below] + unit);
                    if (index > start) value = MathF.Min(value, values[below - 1] + diagonal);
                    if (index < end) value = MathF.Min(value, values[below + 1] + diagonal);
                }
                values[index] = value;
            }
        }
    }

    public bool Contains(Vec2 point, float margin = 0) =>
        point.X >= OriginX + margin && point.X < OriginX + Size - margin &&
        point.Y >= OriginY + margin && point.Y < OriginY + Size - margin;

    private static float Sample(float[] values, Vec2 point)
    {
        float sx = Math.Clamp(point.X - 0.5f, 0, Size - 1.001f);
        float sy = Math.Clamp(point.Y - 0.5f, 0, Size - 1.001f);
        int xx = (int)sx, yy = (int)sy, index = yy * Size + xx;
        float tx = sx - xx, ty = sy - yy;
        float lower = values[index] + (values[index + 1] - values[index]) * tx;
        float upper = values[index + Size] + (values[index + Size + 1] - values[index + Size]) * tx;
        return lower + (upper - lower) * ty;
    }

    public float PointClearance(Vec2 pos) => Contains(pos) ? Sample(HardClearanceM, pos - new Vec2(OriginX, OriginY)) : 0;

    public float QueryFootprintClearance(Vec2 pos, float headingRad, VehicleSpec spec, out float flimsyDistM) =>
        QueryFootprintClearance(pos, Vec2.FromAngle(headingRad), spec, out flimsyDistM);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal float QueryFootprintClearance(Vec2 pos, Vec2 forward, VehicleSpec spec, out float flimsyDistM)
    {
        Vec2 local = pos - new Vec2(OriginX, OriginY);
        int xx = (int)local.X, yy = (int)local.Y;
        flimsyDistM = ClearanceCap;
        if (local.X < 0 || local.Y < 0 || xx >= Size || yy >= Size) return -1;
        int index = yy * Size + xx;
        float hard = HardClearanceM[index], prop = PropClearanceM[index];
        float broad = spec.Length * 0.5f + 3f;
        if (hard > broad && prop > broad) return hard - spec.Length * 0.5f - 1;

        VehicleModel.HullCircles(local, forward, spec, out Vec2 rear, out Vec2 front, out float radius);
        hard = hard > broad ? hard - spec.Length * 0.5f - 1 :
            MathF.Min(Sample(HardClearanceM, local), MathF.Min(Sample(HardClearanceM, rear), Sample(HardClearanceM, front))) - radius;
        prop = prop > broad ? prop - spec.Length * 0.5f - 1 :
            MathF.Min(Sample(PropClearanceM, local), MathF.Min(Sample(PropClearanceM, rear), Sample(PropClearanceM, front))) - radius;

        // 栅格用于快速排除远处障碍。近处补做矩形分离检查，保留窄门净宽并检查三个圆没覆盖的车角。
        if (hard > 1.75f && prop > 1.75f) { flimsyDistM = prop; return hard; }
        var hull = new ObstacleBox(pos, new Vec2(spec.Length, spec.Width), forward);
        Vec2 range = hull.Bounds + new Vec2(2f, 2f);
        int loX = Math.Max(0, (int)MathF.Floor(local.X - range.X));
        int loY = Math.Max(0, (int)MathF.Floor(local.Y - range.Y));
        int hiX = Math.Min(Size - 1, (int)(local.X + range.X));
        int hiY = Math.Min(Size - 1, (int)(local.Y + range.Y));
        float exactHard = 2.1f, exactProp = 2.1f;
        int generation = ++queryGeneration;
        for (int by = loY / BucketSize; by <= hiY / BucketSize; by++)
        for (int bx = loX / BucketSize; bx <= hiX / BucketSize; bx++)
        for (int entry = buckets[by * BucketSide + bx]; entry >= 0; entry = entries[entry].Next)
        {
            int id = entries[entry].Obstacle;
            if (seen[id] == generation) continue;
            seen[id] = generation;
            ObstacleBox obstacle = obstacles[id];
            if (obstacle.Hard) exactHard = MathF.Min(exactHard, VehicleModel.BoxSeparation(hull, obstacle));
            else exactProp = MathF.Min(exactProp, VehicleModel.BoxSeparation(hull, obstacle));
        }
        if (stampedCount > 0)
        {
            for (int cy = loY; cy <= hiY; cy++)
            for (int cx = loX; cx <= hiX; cx++)
            {
                byte flag = stamped[cy * Size + cx];
                if (flag == 0) continue;
                var tile = new ObstacleBox(new Vec2(OriginX + cx + 0.5f, OriginY + cy + 0.5f), new Vec2(1, 1), 0, flag >= 2);
                if (flag >= 2) exactHard = MathF.Min(exactHard, VehicleModel.BoxSeparation(hull, tile));
                else exactProp = MathF.Min(exactProp, VehicleModel.BoxSeparation(hull, tile));
            }
        }
        flimsyDistM = prop > 1.75f ? prop : exactProp;
        return hard > 1.75f ? hard : exactHard;
    }

    public bool HasLocalCorridorAround(Vec2 fromPos, ReadOnlySpan<Vec2> futureRoutePoints,
        float minClearance, bool allowBreakable, float maxRadiusM = 44f)
    {
        if (futureRoutePoints.Length == 0) return false;
        int sx = Math.Clamp((int)MathF.Floor(fromPos.X - OriginX), 0, Size - 1);
        int sy = Math.Clamp((int)MathF.Floor(fromPos.Y - OriginY), 0, Size - 1);

        int gen = ++bfsGen;
        if (gen == int.MaxValue)
        {
            Array.Clear(bfsVisited);
            Array.Clear(bfsTargets);
            gen = bfsGen = 1;
        }

        int targetCount = 0;
        for (int i = 0; i < futureRoutePoints.Length; i++)
        {
            Vec2 pt = futureRoutePoints[i];
            int tx = (int)MathF.Floor(pt.X - OriginX);
            int ty = (int)MathF.Floor(pt.Y - OriginY);
            if ((uint)tx >= Size || (uint)ty >= Size) continue;
            for (int dy = -2; dy <= 2; dy++)
            for (int dx = -2; dx <= 2; dx++)
            {
                if (dx * dx + dy * dy > 5) continue;
                int nx = tx + dx, ny = ty + dy;
                if ((uint)nx >= Size || (uint)ny >= Size) continue;
                int tidx = ny * Size + nx;
                float clr = allowBreakable ? HardClearanceM[tidx] : MathF.Min(HardClearanceM[tidx], PropClearanceM[tidx]);
                if (clr < minClearance) continue;
                bfsTargets[tidx] = gen;
                targetCount++;
            }
        }
        if (targetCount == 0) return false;

        int head = 0, tail = 0;
        for (int dy = -2; dy <= 2; dy++)
        for (int dx = -2; dx <= 2; dx++)
        {
            if (dx * dx + dy * dy > 6) continue;
            int nx = sx + dx, ny = sy + dy;
            if ((uint)nx >= Size || (uint)ny >= Size) continue;
            int idx = ny * Size + nx;
            float clr = allowBreakable ? HardClearanceM[idx] : MathF.Min(HardClearanceM[idx], PropClearanceM[idx]);
            if (clr < minClearance) continue;
            if (bfsTargets[idx] == gen) return true;
            bfsVisited[idx] = gen;
            bfsQueue[tail++] = idx;
        }

        if (tail == 0)
        {
            int bestIdx = -1;
            float bestClr = 0.05f;
            for (int dy = -2; dy <= 2; dy++)
            for (int dx = -2; dx <= 2; dx++)
            {
                int nx = sx + dx, ny = sy + dy;
                if ((uint)nx >= Size || (uint)ny >= Size) continue;
                int idx = ny * Size + nx;
                float clr = allowBreakable ? HardClearanceM[idx] : MathF.Min(HardClearanceM[idx], PropClearanceM[idx]);
                if (clr > bestClr) { bestClr = clr; bestIdx = idx; }
            }
            if (bestIdx < 0) return false;
            bfsVisited[bestIdx] = gen;
            bfsQueue[tail++] = bestIdx;
        }

        float maxRadSq = maxRadiusM * maxRadiusM;
        while (head < tail)
        {
            int cur = bfsQueue[head++];
            int cx = cur % Size, cy = cur / Size;
            for (int d = 0; d < 8; d++)
            {
                int nx = cx + (d is 0 or 1 or 7 ? 1 : d is 3 or 4 or 5 ? -1 : 0);
                int ny = cy + (d is 1 or 2 or 3 ? 1 : d is 5 or 6 or 7 ? -1 : 0);
                if ((uint)nx >= Size || (uint)ny >= Size) continue;
                int next = ny * Size + nx;
                if (bfsVisited[next] == gen) continue;
                float dx = nx - sx, dy = ny - sy;
                if (dx * dx + dy * dy > maxRadSq) continue;
                float clr = allowBreakable ? HardClearanceM[next] : MathF.Min(HardClearanceM[next], PropClearanceM[next]);
                if (clr < minClearance) continue;
                if (bfsTargets[next] == gen) return true;
                bfsVisited[next] = gen;
                bfsQueue[tail++] = next;
            }
        }
        return false;
    }

    public bool IsLocallyEnclosed(Vec2 fromPos, float minClearance, bool allowBreakable, float escapeRadiusM = 16f)
    {
        int sx = Math.Clamp((int)MathF.Floor(fromPos.X - OriginX), 0, Size - 1);
        int sy = Math.Clamp((int)MathF.Floor(fromPos.Y - OriginY), 0, Size - 1);

        int gen = ++bfsGen;
        if (gen == int.MaxValue)
        {
            Array.Clear(bfsVisited);
            Array.Clear(bfsTargets);
            gen = bfsGen = 1;
        }

        int head = 0, tail = 0;
        for (int dy = -2; dy <= 2; dy++)
        for (int dx = -2; dx <= 2; dx++)
        {
            if (dx * dx + dy * dy > 6) continue;
            int nx = sx + dx, ny = sy + dy;
            if ((uint)nx >= Size || (uint)ny >= Size) continue;
            int idx = ny * Size + nx;
            float clr = allowBreakable ? HardClearanceM[idx] : MathF.Min(HardClearanceM[idx], PropClearanceM[idx]);
            if (clr < minClearance) continue;
            bfsVisited[idx] = gen;
            bfsQueue[tail++] = idx;
        }

        if (tail == 0)
        {
            int bestIdx = -1;
            float bestClr = 0.05f;
            for (int dy = -2; dy <= 2; dy++)
            for (int dx = -2; dx <= 2; dx++)
            {
                int nx = sx + dx, ny = sy + dy;
                if ((uint)nx >= Size || (uint)ny >= Size) continue;
                int idx = ny * Size + nx;
                float clr = allowBreakable ? HardClearanceM[idx] : MathF.Min(HardClearanceM[idx], PropClearanceM[idx]);
                if (clr > bestClr) { bestClr = clr; bestIdx = idx; }
            }
            if (bestIdx < 0) return true;
            bfsVisited[bestIdx] = gen;
            bfsQueue[tail++] = bestIdx;
        }

        float escRadSq = escapeRadiusM * escapeRadiusM;
        while (head < tail)
        {
            int cur = bfsQueue[head++];
            int cx = cur % Size, cy = cur / Size;
            for (int d = 0; d < 8; d++)
            {
                int stepX = d is 0 or 1 or 7 ? 1 : d is 3 or 4 or 5 ? -1 : 0;
                int stepY = d is 1 or 2 or 3 ? 1 : d is 5 or 6 or 7 ? -1 : 0;
                int nx = cx + stepX, ny = cy + stepY;
                if ((uint)nx >= Size || (uint)ny >= Size) return false;
                int next = ny * Size + nx;
                if (bfsVisited[next] == gen) continue;
                float clr = allowBreakable ? HardClearanceM[next] : MathF.Min(HardClearanceM[next], PropClearanceM[next]);
                if (clr < minClearance) continue;
                if (stepX != 0 && stepY != 0)
                {
                    int oa = cy * Size + nx, ob = ny * Size + cx;
                    float clrA = allowBreakable ? HardClearanceM[oa] : MathF.Min(HardClearanceM[oa], PropClearanceM[oa]);
                    float clrB = allowBreakable ? HardClearanceM[ob] : MathF.Min(HardClearanceM[ob], PropClearanceM[ob]);
                    if (clrA < minClearance || clrB < minClearance) continue;
                }
                float dx = nx - sx, dy = ny - sy;
                if (dx * dx + dy * dy >= escRadSq) return false;
                bfsVisited[next] = gen;
                bfsQueue[tail++] = next;
            }
        }
        return true;
    }
}
