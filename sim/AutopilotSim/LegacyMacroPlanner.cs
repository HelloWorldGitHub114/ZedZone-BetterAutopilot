using System;
using System.Collections.Generic;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot.Sim;

public sealed class MacroRoadGrid
{
    public const int CellSize = 4;
    private readonly byte[] occupancy;
    private readonly byte[] softCost, propCost;
    private readonly bool[] staticBlocked, memoryBlocked;
    private readonly List<ObstacleBox>[] geometry;
    private bool dirty = true;
    public readonly int Width, Height, OriginX, OriginY;
    public readonly byte[] RoadTiers;
    public readonly float[] RoadDistM, HardDistM;
    public int Revision { get; private set; }

    public MacroRoadGrid(int originX, int originY, int width, int height, byte[] roadTier, byte[] streetMask)
    {
        OriginX = originX; OriginY = originY;
        Width = (width + 3) / 4; Height = (height + 3) / 4;
        int count = Width * Height;
        RoadTiers = new byte[count]; occupancy = new byte[count]; softCost = new byte[count]; propCost = new byte[count];
        staticBlocked = new bool[count]; memoryBlocked = new bool[count];
        RoadDistM = new float[count]; HardDistM = new float[count];
        geometry = new List<ObstacleBox>[count];
        Span<int> samples = stackalloc int[5];
        for (int yy = 0; yy < Height; yy++)
        for (int xx = 0; xx < Width; xx++)
        {
            samples.Clear();
            for (int dy = 0; dy < 4 && yy * 4 + dy < height; dy++)
            for (int dx = 0; dx < 4 && xx * 4 + dx < width; dx++)
            {
                int tile = (yy * 4 + dy) * width + xx * 4 + dx;
                samples[roadTier[tile]]++;
                if (streetMask[tile] != 0) samples[4]++;
            }
            byte tier = samples[3] >= 5 ? (byte)3 : samples[2] >= 5 ? (byte)2 :
                samples[4] >= 5 ? (byte)4 : samples[1] >= 5 ? (byte)1 : (byte)0;
            int index = yy * Width + xx;
            RoadTiers[index] = tier;
            RoadDistM[index] = tier == 0 ? 48 : 0;
        }
        LocalFineGrid.Chamfer(RoadDistM, Width, Height, CellSize);
    }

    public int IndexAt(Vec2 point)
    {
        int xx = (int)MathF.Floor((point.X - OriginX) * 0.25f);
        int yy = (int)MathF.Floor((point.Y - OriginY) * 0.25f);
        return (uint)xx < Width && (uint)yy < Height ? yy * Width + xx : -1;
    }
    public Vec2 Center(int index) => new(OriginX + index % Width * 4 + 2f, OriginY + index / Width * 4 + 2f);
    public byte TierAt(Vec2 point) { int index = IndexAt(point); return index < 0 ? (byte)0 : RoadTiers[index]; }
    public bool Blocked(int index) => index < 0 || staticBlocked[index] || memoryBlocked[index] || occupancy[index] >= 9;
    internal float SurfacePenalty(int index, bool coarseOnly) => 0.015f * Math.Min((int)softCost[index], 10) +
        (coarseOnly ? 0 : 0.018f * Math.Min((int)propCost[index], 6)) +
        (RoadTiers[index] == 0 ? 0.105f + 0.004f * Math.Min(20f, RoadDistM[index]) : 0);

    public void AddObstacle(ObstacleBox box, bool structural)
    {
        dirty |= box.Hard;
        Vec2 bounds = box.Bounds;
        int lowX = Math.Max(0, (int)MathF.Floor((box.Center.X - bounds.X - OriginX) * 0.25f));
        int highX = Math.Min(Width - 1, (int)MathF.Floor((box.Center.X + bounds.X - OriginX) * 0.25f));
        int lowY = Math.Max(0, (int)MathF.Floor((box.Center.Y - bounds.Y - OriginY) * 0.25f));
        int highY = Math.Min(Height - 1, (int)MathF.Floor((box.Center.Y + bounds.Y - OriginY) * 0.25f));
        for (int yy = lowY; yy <= highY; yy++)
        for (int xx = lowX; xx <= highX; xx++)
        {
            int index = yy * Width + xx;
            Vec2 center = Center(index);
            if (!VehicleModel.Overlaps(box, new ObstacleBox(center, new Vec2(4, 4), 0))) continue;
            if (!box.Hard)
            {
                int weight = VehicleModel.SignedDistance(center, box) < 1.6f ? 3 : 1;
                propCost[index] = (byte)Math.Min(12, propCost[index] + weight);
                continue;
            }
            (geometry[index] ??= new List<ObstacleBox>(3)).Add(box);
            if (structural && VehicleModel.SignedDistance(center, box) < 0.95f) staticBlocked[index] = true;
            softCost[index] = (byte)Math.Min(12, softCost[index] + 1);
            if (structural && box.HalfSize.X * box.HalfSize.Y < 1.0f) continue;
            for (int dy = 0; dy < 4; dy++)
            for (int dx = 0; dx < 4; dx++)
                if (VehicleModel.SignedDistance(center + new Vec2(dx - 1.5f, dy - 1.5f), box) <= 0)
                    occupancy[index] = (byte)Math.Min(16, occupancy[index] + 1);
        }
    }

    public void ApplyMemory(LocalFineGrid grid)
    {
        Array.Clear(memoryBlocked);
        foreach (var entry in grid.RememberedMacroCells)
        {
            if (entry.Value < 7) continue;
            int index = IndexAt(new Vec2(LocalFineGrid.KeyX(entry.Key) * 4 + 2, LocalFineGrid.KeyY(entry.Key) * 4 + 2));
            if (index >= 0) memoryBlocked[index] = true;
        }
        dirty = true;
    }

    public void Refresh()
    {
        if (!dirty) return;
        for (int index = 0; index < HardDistM.Length; index++) HardDistM[index] = Blocked(index) ? 0 : 24;
        LocalFineGrid.Chamfer(HardDistM, Width, Height, CellSize);
        dirty = false;
        Revision++;
    }

    public float PointClearance(Vec2 point, float max = 3.2f)
    {
        int index = IndexAt(point);
        if (index < 0) return -1;
        int xx = index % Width, yy = index / Width;
        float best = max;
        for (int cy = Math.Max(0, yy - 1); cy <= Math.Min(Height - 1, yy + 1); cy++)
        for (int cx = Math.Max(0, xx - 1); cx <= Math.Min(Width - 1, xx + 1); cx++)
        {
            List<ObstacleBox> boxes = geometry[cy * Width + cx];
            if (boxes == null) continue;
            for (int id = 0; id < boxes.Count; id++)
                best = MathF.Min(best, VehicleModel.SignedDistance(point, boxes[id]));
        }
        return best;
    }
}

public sealed class GlobalRoadPlanner
{
    private static readonly int[] Dx = { 1, 1, 0, -1, -1, -1, 0, 1 };
    private static readonly int[] Dy = { 0, 1, 1, 1, 0, -1, -1, -1 };
    private readonly MacroRoadGrid grid;
    private readonly DriveConfig config;
    private readonly float[] costs, pointClearance;
    private readonly int[] parent, closed;
    private readonly PriorityQueue<int, float> open = new();
    private int generation, clearanceRevision = -1;

    public GlobalRoadPlanner(MacroRoadGrid grid, DriveConfig config)
    {
        this.grid = grid; this.config = config;
        int count = grid.Width * grid.Height;
        costs = new float[count]; parent = new int[count]; closed = new int[count]; pointClearance = new float[count];
    }

    public bool ShouldReplace(AutopilotRouteData active, float progress, AutopilotRouteData next, bool blocked)
    {
        if (active == null || blocked) return true;
        float remaining = active.EstimatedSeconds * (1f - Math.Clamp(progress / MathF.Max(1, active.Length), 0, 1));
        return remaining - next.EstimatedSeconds >= MathF.Max(3f, remaining * 0.12f);
    }

    public AutopilotRouteData Plan(Vec2 start, Vec2 goal, VehicleSpec spec, out Vec2 effectiveGoal, Vec2? jam = null,
        bool coarseOnly = false, float? initialHeading = null)
    {
        effectiveGoal = goal;
        grid.Refresh();
        float radius = spec.Width * 0.5f;
        int source = NearestCell(start, 12, coarseOnly ? 0 : radius + 0.08f);
        int target = NearestCell(goal, config.NearbyArrivalRadius, coarseOnly ? 0 : radius + 0.35f);
        if (source < 0 || target < 0)
            return !coarseOnly ? Plan(start, goal, spec, out effectiveGoal, jam, true, initialHeading) : null;
        bool openGoal = coarseOnly ? !grid.Blocked(grid.IndexAt(goal)) : grid.PointClearance(goal) >= radius + 0.65f;
        effectiveGoal = openGoal ? goal : grid.Center(target);
        ++generation;
        if (clearanceRevision != grid.Revision)
        {
            Array.Fill(pointClearance, float.NaN);
            clearanceRevision = grid.Revision;
        }
        Array.Fill(costs, float.PositiveInfinity);
        open.Clear();
        costs[source] = 0; parent[source] = -1;
        open.Enqueue(source, 0);
        Vec2 targetPoint = grid.Center(target);
        float alternateDistance = config.NearbyArrivalRadius;
        int alternate = -1;
        float highestSpeed = MathF.Min(spec.MaxSpeed, config.HighwaySpeed);
        while (open.TryDequeue(out int current, out _))
        {
            if (closed[current] == generation) continue;
            if (current == target) break;
            closed[current] = generation;
            int xx = current % grid.Width, yy = current / grid.Width;
            Vec2 from = grid.Center(current);
            if (!openGoal)
            {
                float distance = Vec2.Distance(from, goal);
                if (distance < alternateDistance && (coarseOnly || grid.PointClearance(from) >= radius + 0.35f))
                {
                    alternate = current;
                    alternateDistance = distance;
                }
            }
            for (int dir = 0; dir < Dx.Length; dir++)
            {
                int nx = xx + Dx[dir], ny = yy + Dy[dir];
                if ((uint)nx >= grid.Width || (uint)ny >= grid.Height) continue;
                int next = ny * grid.Width + nx;
                if (closed[next] == generation || grid.Blocked(next)) continue;
                Vec2 to = grid.Center(next);
                float clearance = 3.2f;
                if (!coarseOnly)
                {
                    clearance = pointClearance[next];
                    if (float.IsNaN(clearance)) pointClearance[next] = clearance = grid.PointClearance(to);
                    if (clearance < radius + 0.06f) continue;
                    clearance = MathF.Min(clearance, grid.PointClearance((from + to) * 0.5f));
                    if (clearance < radius + 0.03f ||
                        grid.PointClearance(Vec2.Lerp(from, to, 0.25f), radius + 0.05f) < radius + 0.03f ||
                        grid.PointClearance(Vec2.Lerp(from, to, 0.75f), radius + 0.05f) < radius + 0.03f) continue;
                }
                float meters = (dir & 1) == 0 ? 4f : 5.656854f;
                float penalty = grid.SurfacePenalty(next, coarseOnly) + 0.22f * MathF.Max(0, radius + 1.4f - clearance);
                if (jam.HasValue) penalty += 0.42f * MathF.Max(0, 1f - Vec2.Distance(to, jam.Value) / 9f);
                int previous = parent[current];
                float turn = previous < 0 ? 0 : 0.16f * (1f - Vec2.Dot((from - grid.Center(previous)).Normalized, (to - from) / meters));
                if (previous < 0 && initialHeading.HasValue) turn += 1.35f * (1f - Vec2.Dot(Vec2.FromAngle(initialHeading.Value), (to - from) / meters));
                float candidate = costs[current] + meters * (1f / MathF.Min(spec.MaxSpeed, config.RoadSpeed(grid.RoadTiers[next])) + penalty) + turn;
                if (candidate >= costs[next]) continue;
                costs[next] = candidate; parent[next] = current;
                open.Enqueue(next, candidate + Vec2.Distance(to, targetPoint) / highestSpeed);
            }
        }
        if (float.IsPositiveInfinity(costs[target]))
        {
            if (alternate >= 0) target = alternate;
            else return !coarseOnly ? Plan(start, goal, spec, out effectiveGoal, jam, true, initialHeading) : null;
        }
        var raw = new List<Vec2>();
        targetPoint = grid.Center(target);
        if (!openGoal) effectiveGoal = targetPoint;
        if (openGoal && (effectiveGoal - targetPoint).LengthSquared > 0.02f) raw.Add(effectiveGoal);
        for (int index = target; index >= 0; index = parent[index]) raw.Add(grid.Center(index));
        if ((raw[^1] - start).LengthSquared > 0.02f) raw.Add(start);
        raw.Reverse();
        if (raw.Count == 1) raw.Add(effectiveGoal);
        return Shape(raw, radius, spec, coarseOnly);
    }

    private int NearestCell(Vec2 point, float maxDist, float clearance)
    {
        int centerX = (int)MathF.Floor((point.X - grid.OriginX) * 0.25f);
        int centerY = (int)MathF.Floor((point.Y - grid.OriginY) * 0.25f);
        int range = (int)MathF.Ceiling(maxDist * 0.25f);
        float best = float.PositiveInfinity;
        int chosen = -1;
        for (int yy = Math.Max(0, centerY - range); yy <= Math.Min(grid.Height - 1, centerY + range); yy++)
        for (int xx = Math.Max(0, centerX - range); xx <= Math.Min(grid.Width - 1, centerX + range); xx++)
        {
            int index = yy * grid.Width + xx;
            if (grid.Blocked(index)) continue;
            Vec2 center = grid.Center(index);
            float distance = Vec2.Distance(point, center);
            float score = distance + (clearance <= 0 || grid.RoadTiers[index] != 0 ? 0 : 0.35f);
            if (distance > maxDist || score >= best || grid.PointClearance(center) < clearance) continue;
            best = score; chosen = index;
        }
        return chosen;
    }

    private AutopilotRouteData Shape(List<Vec2> raw, float radius, VehicleSpec spec, bool coarseOnly)
    {
        var corners = new List<Vec2> { raw[0] };
        int start = 0;
        while (start < raw.Count - 1)
        {
            int choice = start + 1;
            for (int end = Math.Min(raw.Count - 1, start + 16); end > choice; end--)
            {
                if (!Shortcut(raw, start, end, radius, coarseOnly)) continue;
                choice = end;
                break;
            }
            corners.Add(raw[choice]); start = choice;
        }
        var shaped = new List<Vec2> { corners[0] };
        float turnRadius = 1f / MathF.Abs(VehicleModel.Curvature(spec, 0, 1));
        for (int index = 1; index < corners.Count - 1; index++)
        {
            Vec2 point = corners[index], before = point - corners[index - 1], after = corners[index + 1] - point;
            Vec2 inAxis = before.Normalized, outAxis = after.Normalized;
            float turn = MathF.Atan2(Vec2.Cross(inAxis, outAxis), Vec2.Dot(inAxis, outAxis));
            if (MathF.Abs(turn) < 0.018f) { shaped.Add(point); continue; }
            float tangent = MathF.Tan(MathF.Abs(turn) * 0.5f);
            float cut = MathF.Min(MathF.Max(13f, turnRadius * 1.35f * tangent), MathF.Min(before.Length, after.Length) * 0.48f);
            bool inserted = false;
            for (int attempt = 0; attempt < 3 && cut > 0.45f; attempt++, cut *= 0.67f)
            {
                Vec2 entry = point - inAxis * cut;
                float curvature = MathF.CopySign(tangent / cut, turn);
                float arcLength = turn / curvature;
                int count = Math.Max(3, (int)MathF.Ceiling(arcLength));
                bool clear = true;
                bool paved = grid.TierAt(point) != 0 && grid.TierAt(entry) != 0 && grid.TierAt(point + outAxis * cut) != 0;
                for (int sample = 0; clear && sample <= count; sample++)
                {
                    Vec2 pos = VehicleModel.StepArc(entry, inAxis.Angle, arcLength * sample / count, curvature).Pos;
                    clear = !grid.Blocked(grid.IndexAt(pos)) && (!paved || grid.TierAt(pos) != 0) &&
                        (coarseOnly || grid.PointClearance(pos) > radius + 0.22f);
                }
                if (!clear) continue;
                for (int sample = 0; sample <= count; sample++)
                    shaped.Add(VehicleModel.StepArc(entry, inAxis.Angle, arcLength * sample / count, curvature).Pos);
                inserted = true;
                break;
            }
            if (!inserted) shaped.Add(point);
        }
        shaped.Add(corners[^1]);
        return Resample(shaped, spec);
    }

    private bool Shortcut(List<Vec2> raw, int start, int end, float radius, bool coarseOnly)
    {
        Vec2 from = raw[start], to = raw[end];
        float direct = Vec2.Distance(from, to), originalCost = 0, originalLength = 0;
        if (direct < 0.02f) return false;
        for (int index = start + 1; index <= end; index++)
        {
            float length = Vec2.Distance(raw[index - 1], raw[index]);
            originalCost += length * RouteCost(grid.IndexAt(raw[index]), coarseOnly);
            originalLength += length;
        }
        if (direct < 0.62f * originalLength) return false;
        int samples = (int)MathF.Ceiling(direct);
        float cost = 0;
        for (int sample = 1; sample <= samples; sample++)
        {
            Vec2 point = Vec2.Lerp(from, to, (float)sample / samples);
            int index = grid.IndexAt(point);
            if (grid.Blocked(index) || !coarseOnly && grid.PointClearance(point) < radius + 0.3f) return false;
            cost += RouteCost(index, coarseOnly);
        }
        return cost * direct / samples <= originalCost * 1.075f + 0.25f;
    }

    private float RouteCost(int index, bool coarseOnly) => index < 0 ? 1 :
        1f / config.RoadSpeed(grid.RoadTiers[index]) + grid.SurfacePenalty(index, coarseOnly);

    private AutopilotRouteData Resample(List<Vec2> source, VehicleSpec spec)
    {
        var points = new List<Vec2> { source[0] };
        var tiers = new List<byte> { grid.TierAt(source[0]) };
        float accumulated = 0, next = 2, seconds = 0;
        for (int index = 1; index < source.Count; index++)
        {
            Vec2 from = source[index - 1], to = source[index];
            float length = Vec2.Distance(from, to);
            while (next < accumulated + length)
            {
                Vec2 point = Vec2.Lerp(from, to, (next - accumulated) / length);
                points.Add(point); tiers.Add(grid.TierAt(point));
                next += 2;
            }
            accumulated += length;
            seconds += length / MathF.Min(spec.MaxSpeed, config.RoadSpeed(grid.TierAt((from + to) * 0.5f)));
        }
        points.Add(source[^1]); tiers.Add(grid.TierAt(source[^1]));
        return new AutopilotRouteData(points.ToArray(), tiers.ToArray(), seconds);
    }
}

