using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace ZedZone.BetterAutopilot.Core;

public readonly struct ManeuverPoint
{
    public readonly Vec2 Pos;
    public readonly float HeadingRad;
    public readonly bool IsReverse;
    public ManeuverPoint(Vec2 pos, float headingRad, bool isReverse)
    { Pos = pos; HeadingRad = headingRad; IsReverse = isReverse; }
}

public sealed class ManeuverPath
{
    public IReadOnlyList<ManeuverPoint> Points { get; }
    internal readonly AutopilotRouteData[] Sections;
    internal readonly AutopilotRouteData[] RearSections;
    internal readonly bool[] Reverse;
    public float Length { get; }
    public bool AllowBreakable { get; }

    internal ManeuverPath(ManeuverPoint[] points, float rearAxleOffset = 0f, bool allowBreakable = false)
    {
        Points = points;
        AllowBreakable = allowBreakable;
        var sections = new List<AutopilotRouteData>();
        var rearSections = new List<AutopilotRouteData>();
        var reverse = new List<bool>();
        int start = 0;
        float length = 0;
        while (start < points.Length - 1)
        {
            bool backing = points[start + 1].IsReverse;
            int end = start + 1;
            while (end + 1 < points.Length && points[end + 1].IsReverse == backing) end++;
            var positions = new Vec2[end - start + 1];
            var rearPositions = new Vec2[end - start + 1];
            for (int index = start; index <= end; index++)
            {
                Vec2 pos = points[index].Pos;
                positions[index - start] = pos;
                rearPositions[index - start] = pos - Vec2.FromAngle(points[index].HeadingRad) * rearAxleOffset;
            }
            var route = new AutopilotRouteData(positions, new byte[positions.Length]);
            var rearRoute = new AutopilotRouteData(rearPositions, new byte[rearPositions.Length]);
            length += route.Length;
            sections.Add(route); rearSections.Add(rearRoute); reverse.Add(backing);
            start = end;
        }
        Sections = sections.ToArray(); RearSections = rearSections.ToArray(); Reverse = reverse.ToArray(); Length = length;
    }
}

public sealed class LocalHybridAStar
{
    public const int ExpansionBudget = 3500;
    private const int HeadingBins = 16, Cells = LocalFineGrid.Size;
    private const float Stride = 1.6f;
    private static readonly float[] Steers = { 0, -0.5f, 0.5f, -1, 1 };
    private readonly int[] visitedGen = new int[Cells * Cells * HeadingBins * 2];
    private readonly int[] bestNode = new int[Cells * Cells * HeadingBins * 2];
    private readonly Node[] nodes = new Node[ExpansionBudget * 10 + 1];
    private readonly PriorityQueue<int, float> open = new(ExpansionBudget * 3);
    private int generation, count;
    private struct Node { public Pose2D Pose; public float Cost, Travel, Steer; public int Parent, Key; public bool Reverse; public byte Gears, SegSteps; }

    public int LastExpansions { get; private set; }

    public ManeuverPath Find(LocalFineGrid grid, Pose2D start, Vec2 anchor, float targetHeading, VehicleSpec spec,
        DriveConfig config, bool allowPartial = true, bool finalAnchor = false, bool allowBreakable = false,
        int forbiddenFirstGear = -1, long deadlineTicks = 0)
        => Find(grid, start, anchor, targetHeading, spec, config, out _, out _, allowPartial, finalAnchor,
            allowBreakable, forbiddenFirstGear, deadlineTicks);

    public ManeuverPath Find(LocalFineGrid grid, Pose2D start, Vec2 anchor, float targetHeading, VehicleSpec spec,
        DriveConfig config, out bool reachedExact, out bool hitDeadline, bool allowPartial = true,
        bool finalAnchor = false, bool allowBreakable = false, int forbiddenFirstGear = -1, long deadlineTicks = 0,
        bool allowEscapeFallback = false)
    {
        reachedExact = false;
        hitDeadline = false;
        LastExpansions = 0;
        int firstKey = Key(grid, start, start.Speed < -0.25f);
        if (firstKey < 0 || !grid.Contains(anchor, 2)) return null;
        ++generation;
        count = 0; open.Clear();
        Add(new Node { Pose = start, Parent = -1, Key = firstKey, Reverse = start.Speed < -0.25f }, 0);
        float maxCurvature = VehicleModel.Curvature(spec, 0, 1);
        float rearAxleOffset = 0.5f * spec.WheelBase;
        float margin = config.HardMargin;
        float propMargin = allowBreakable ? 0f : MathF.Max(margin, config.BreakableMargin + 0.08f);
        float startHard = grid.QueryFootprintClearance(start.Pos, start.HeadingRad, spec, out float startProp);
        float startClearance = allowBreakable ? startHard : MathF.Min(startHard, startProp);
        bool startTouching = startHard < margin || (!allowBreakable && startProp < propMargin);
        bool startNearFenceOnly = !allowBreakable && startHard >= margin && startProp >= config.BreakableMargin && startProp < propMargin;
        int partial = -1;
        int escapePartial = -1;
        float startDistance = Vec2.Distance(start.Pos, anchor);
        float startAlign = MathF.Abs(VehicleModel.WrapAngle(targetHeading - start.HeadingRad));
        float bestPartial = float.PositiveInfinity;
        float bestEscape = float.PositiveInfinity;
        while (LastExpansions < ExpansionBudget && open.TryDequeue(out int id, out _))
        {
            if (deadlineTicks != 0 && (LastExpansions & 127) == 0 && Stopwatch.GetTimestamp() >= deadlineTicks)
            {
                hitDeadline = true;
                break;
            }
            Node node = nodes[id];
            if (bestNode[node.Key] != id) continue;
            LastExpansions++;
            float distance = Vec2.Distance(node.Pose.Pos, anchor);
            float alignment = MathF.Abs(VehicleModel.WrapAngle(targetHeading - node.Pose.HeadingRad));
            if (id != 0 && (!node.Reverse || finalAnchor || node.Gears == 0) &&
                distance < (finalAnchor ? 1.7f : 2.45f) && (finalAnchor || alignment < 0.52f))
            {
                reachedExact = true;
                return Reconstruct(id, spec, maxCurvature, allowBreakable);
            }
            bool pureReversePartial = node.Reverse && node.Gears == 0 && node.Travel >= 8f;
            float partialAlign = pureReversePartial
                ? MathF.Min(alignment, MathF.Abs(VehicleModel.WrapAngle(targetHeading - VehicleModel.WrapAngle(node.Pose.HeadingRad + MathF.PI))))
                : alignment;
            if (allowPartial && (!node.Reverse || pureReversePartial) &&
                distance < startDistance - 7f && distance < 15f && partialAlign < 0.64f)
            {
                float nodeHard = grid.QueryFootprintClearance(node.Pose.Pos, node.Pose.HeadingRad, spec, out float nodeProp);
                float nodeClr = allowBreakable ? nodeHard : MathF.Min(nodeHard, nodeProp);
                float score = distance + partialAlign * 4f + node.Travel * 0.12f + (pureReversePartial ? 3f : 0f);
                if (nodeClr > 0.75f && score < bestPartial)
                {
                    partial = id; bestPartial = score;
                }
            }
            else if (allowEscapeFallback && id != 0 && node.Travel >= 4.8f && partial < 0)
            {
                // 仅在背向路线或多次重算后仍受预算截断时，保留显著改善朝向或安全倒出死角的脱困弧；
                // 正向遇封闭围栏院落时保持返回 null，由上层立刻触发全局重算绕出大门
                bool betterHeading = startAlign > 1.55f && alignment < startAlign - 0.60f && distance < startDistance + 8f;
                bool closerPos = distance < startDistance - 4.0f && partialAlign < 1.15f;
                bool safeBackout = startAlign > 1.55f && node.Reverse && node.Gears == 0 && node.Travel >= 6.4f && distance < startDistance + 9f;
                if (betterHeading || closerPos || safeBackout)
                {
                    float nodeHard = grid.QueryFootprintClearance(node.Pose.Pos, node.Pose.HeadingRad, spec, out float nodeProp);
                    float nodeClr = allowBreakable ? nodeHard : MathF.Min(nodeHard, nodeProp);
                    if (nodeClr > 0.48f)
                    {
                        float score = distance + alignment * 5.0f + node.Travel * 0.10f + (node.Reverse ? 4.5f : 0f) + node.Gears * 3.5f;
                        if (score < bestEscape)
                        {
                            escapePartial = id;
                            bestEscape = score;
                        }
                    }
                }
            }
            if (node.Travel >= Math.Clamp(startDistance * 1.6f + 18f, 40f, 58f)) continue;

            for (int gear = 0; gear < 2; gear++)
            {
                if (id == 0 && gear == forbiddenFirstGear) continue;
                bool reverse = gear == 1;
                float distanceStep = reverse ? -Stride : Stride;
                foreach (float steer in Steers)
                {
                    float curvature = maxCurvature * steer;
                    Pose2D next;
                    float hard = 20f, prop = 20f, effMin = 20f, endEff;
                    bool firstStepBlocked = false;
                    if (id == 0)
                    {
                        float subDt = Stride * 0.125f / 2.2f;
                        // 静止起步时控制器会先原地回正前轮再挪车，避免旧舵角在首步剪掉反向脱困弧。
                        float curSteer = MathF.Abs(start.Speed) < 0.25f ? steer : start.SlewedSteer;
                        float runningClear = startClearance;
                        Pose2D stepPose = node.Pose;
                        endEff = startClearance;
                        for (int sample = 1; sample <= 8; sample++)
                        {
                            float nextSteer = VehicleModel.Slew(curSteer, steer, spec, subDt);
                            float midSteer = 0.5f * (curSteer + nextSteer);
                            curSteer = nextSteer;
                            stepPose = VehicleModel.StepArc(stepPose.Pos, stepPose.HeadingRad,
                                distanceStep * 0.125f, VehicleModel.Curvature(spec, 0, midSteer), rearAxleOffset: rearAxleOffset);
                            float h = grid.QueryFootprintClearance(stepPose.Pos, stepPose.HeadingRad, spec, out float soft);
                            hard = MathF.Min(hard, h);
                            prop = MathF.Min(prop, soft);
                            float eff = allowBreakable ? h : MathF.Min(h, soft);
                            effMin = MathF.Min(effMin, eff);
                            endEff = eff;
                            if (h < margin || (!allowBreakable && soft < propMargin))
                            {
                                // 仅贴近护栏/可破坏物（0.24..0.32m 且远离硬墙）时允许在 BreakableMargin 以上顺势倒出，避免平行贴栏锁死；
                                // 真正贴硬墙/过近时仍严格禁止净空恶化。
                                if (startNearFenceOnly && h >= margin && soft >= config.BreakableMargin)
                                    runningClear = MathF.Max(runningClear, eff);
                                else if (startTouching && eff >= runningClear - 0.012f)
                                    runningClear = MathF.Max(runningClear, eff);
                                else { firstStepBlocked = true; break; }
                            }
                            else
                            {
                                runningClear = eff;
                            }
                        }
                        next = stepPose;
                        if (firstStepBlocked || (effMin < margin && endEff < margin && endEff < startClearance + 0.05f))
                            continue;
                    }
                    else
                    {
                        next = VehicleModel.StepArc(node.Pose.Pos, node.Pose.HeadingRad, distanceStep, curvature, rearAxleOffset: rearAxleOffset);
                    }
                    int key = Key(grid, next, reverse);
                    if (key < 0) continue;
                    bool gearSwitch = reverse != node.Reverse && (id != 0 || MathF.Abs(start.Speed) > 0.25f);
                    int nextGears = node.Gears + (gearSwitch ? 1 : 0);
                    if (nextGears > 5) continue;
                    byte nextSegSteps = (id == 0 || gearSwitch) ? (byte)1 : (byte)Math.Min(255, node.SegSteps + 1);
                    float cost = node.Cost + Stride * (reverse ? 1.55f : 1f) + MathF.Abs(steer) * 0.28f;
                    if (gearSwitch)
                    {
                        // 1–2 次换挡代价温和（鼓励在死胡同就地利落三点掉头），3 次及以上递增惩戒（抑制窄巷碎步多把挪车）
                        cost += node.Gears == 0 ? 5.2f : (8.5f + 6.5f * node.Gears);
                        if (id != 0 && node.SegSteps < 2) cost += 3.5f;
                    }
                    if (visitedGen[key] == generation && nodes[bestNode[key]].Cost <= cost) continue;
                    if (id != 0)
                    {
                        float stepHardMargin = margin;
                        bool contactEscapeStep = startTouching && node.Travel < (startNearFenceOnly ? 6.4f : 3.2f);
                        float parentEff = contactEscapeStep
                            ? (allowBreakable
                                ? grid.QueryFootprintClearance(node.Pose.Pos, node.Pose.HeadingRad, spec, out _)
                                : MathF.Min(grid.QueryFootprintClearance(node.Pose.Pos, node.Pose.HeadingRad, spec, out float pp), pp))
                            : 0f;
                        bool nodeBlocked = false;
                        float endSampleEff = 20f;
                        for (int sample = 1; sample <= 4; sample++)
                        {
                            Pose2D pose = sample == 4 ? next : VehicleModel.StepArc(node.Pose.Pos, node.Pose.HeadingRad,
                                distanceStep * sample * 0.25f, curvature, rearAxleOffset: rearAxleOffset);
                            float h = grid.QueryFootprintClearance(pose.Pos, pose.HeadingRad, spec, out float soft);
                            hard = MathF.Min(hard, h);
                            prop = MathF.Min(prop, soft);
                            float eff = allowBreakable ? h : MathF.Min(h, soft);
                            effMin = MathF.Min(effMin, eff);
                            endSampleEff = eff;
                            if (contactEscapeStep)
                            {
                                if (startNearFenceOnly
                                    ? (h < stepHardMargin || soft < config.BreakableMargin)
                                    : eff < MathF.Min(margin, parentEff) - 0.01f)
                                {
                                    nodeBlocked = true;
                                    break;
                                }
                            }
                            else if (h < stepHardMargin || (!allowBreakable && soft < propMargin))
                            {
                                nodeBlocked = true;
                                break;
                            }
                        }
                        if (contactEscapeStep && !nodeBlocked && endSampleEff < margin && endSampleEff <= parentEff + 0.01f)
                            nodeBlocked = true;
                        if (nodeBlocked) continue;
                    }
                    cost += (reverse ? 3.8f : 2.6f) * MathF.Max(0, 0.70f - effMin);
                    if (reverse && effMin < 0.36f) cost += 6.0f * (0.36f - effMin);
                    if (allowBreakable) cost += 14f * MathF.Max(0, 0.25f - prop);
                    if (visitedGen[key] == generation && nodes[bestNode[key]].Cost <= cost) continue;
                    float headingError = finalAnchor ? 0 : MathF.Abs(VehicleModel.WrapAngle(targetHeading - next.HeadingRad));
                    float heuristic = MathF.Max(Vec2.Distance(next.Pos, anchor), headingError / maxCurvature);
                    Add(new Node { Pose = next, Parent = id, Key = key, Reverse = reverse, Cost = cost, Travel = node.Travel + Stride, Steer = steer, Gears = (byte)nextGears, SegSteps = nextSegSteps },
                        cost + 1.68f * heuristic + headingError * 1.8f);
                }
            }
        }
        int chosenPartial = partial >= 0 ? partial : (allowEscapeFallback ? escapePartial : -1);
        return chosenPartial >= 0 ? Reconstruct(chosenPartial, spec, maxCurvature, allowBreakable) : null;
    }

    private void Add(Node node, float priority)
    {
        int id = count++;
        nodes[id] = node;
        visitedGen[node.Key] = generation;
        bestNode[node.Key] = id;
        open.Enqueue(id, priority);
    }

    private static int Key(LocalFineGrid grid, Pose2D pose, bool reverse)
    {
        int xx = (int)MathF.Floor(pose.Pos.X - grid.OriginX), yy = (int)MathF.Floor(pose.Pos.Y - grid.OriginY);
        if (xx < 2 || xx >= Cells - 2 || yy < 2 || yy >= Cells - 2) return -1;
        int heading = (int)MathF.Floor((pose.HeadingRad + MathF.PI) * (HeadingBins / (2f * MathF.PI)) + 0.5f) & (HeadingBins - 1);
        return ((yy * Cells + xx) * HeadingBins + heading) * 2 + (reverse ? 1 : 0);
    }

    private ManeuverPath Reconstruct(int id, VehicleSpec spec, float maxCurvature, bool allowBreakable)
    {
        float rearAxleOffset = 0.5f * spec.WheelBase;
        var chain = new List<int>();
        for (int cursor = id; cursor > 0; cursor = nodes[cursor].Parent) chain.Add(cursor);
        var points = new ManeuverPoint[chain.Count * 3 + 1];
        points[0] = new ManeuverPoint(nodes[0].Pose.Pos, nodes[0].Pose.HeadingRad, nodes[chain[^1]].Reverse);
        int output = 1;
        for (int index = chain.Count - 1; index >= 0; index--)
        {
            Node child = nodes[chain[index]], parent = nodes[child.Parent];
            float distStep = (child.Reverse ? -Stride : Stride) / 3f;
            if (child.Parent == 0)
            {
                float subDt = Stride / (3f * 2.2f);
                float curSteer = MathF.Abs(nodes[0].Pose.Speed) < 0.25f ? child.Steer : nodes[0].Pose.SlewedSteer;
                Pose2D p = parent.Pose;
                for (int step = 1; step <= 3; step++)
                {
                    float nextSteer = VehicleModel.Slew(curSteer, child.Steer, spec, subDt);
                    float midSteer = 0.5f * (curSteer + nextSteer);
                    curSteer = nextSteer;
                    p = VehicleModel.StepArc(p.Pos, p.HeadingRad, distStep, VehicleModel.Curvature(spec, 0, midSteer), rearAxleOffset: rearAxleOffset);
                    points[output++] = new ManeuverPoint(p.Pos, p.HeadingRad, child.Reverse);
                }
            }
            else
            {
                for (int step = 1; step <= 3; step++)
                {
                    Pose2D pose = VehicleModel.StepArc(parent.Pose.Pos, parent.Pose.HeadingRad,
                        distStep * step, child.Steer * maxCurvature, rearAxleOffset: rearAxleOffset);
                    points[output++] = new ManeuverPoint(pose.Pos, pose.HeadingRad, child.Reverse);
                }
            }
        }
        return new ManeuverPath(points, rearAxleOffset, allowBreakable);
    }
}
