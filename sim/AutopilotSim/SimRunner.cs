using System.Diagnostics;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot.Sim;

internal enum RunnerMode { V4, LegacyV23, Vanilla }

internal readonly record struct TracePoint(Pose2D Pose, float Time, DriveCommand Command, float Progress);
internal readonly record struct Impact(Vec2 Position, int Obstacle, bool Hard, float Time, DriveCommand Command, Pose2D Before);

internal sealed class SimResult
{
    public readonly Scenario Scenario;
    public readonly List<TracePoint> Trace = new();
    public readonly List<Impact> Impacts = new();
    public readonly List<AutopilotRouteData> Routes = new();
    public readonly List<string> RouteMeta = new();
    public readonly List<ManeuverPath> Maneuvers = new();
    public DriveState State;
    public Vec2 EffectiveGoal;
    public int Collisions, Scrapes, FenceCrossings, Steps, Replans, PlanTimeouts, Pass2Plans;
    public int ThrottleTicks, CoastTicks, BrakeTicks;
    public int CorridorSideFlips, CruiseTicks, SlowCruiseTicks;
    public float PredErr6Mean, PredErr6P95, PredErr6Gt15Pct;
    public float PredErr10Mean, PredErr10P95, PredErr10Gt15Pct;
    public float WorldSwayMean, WorldSwayP95, WorldSwayGt04Pct;
    public float VisObsHitPct, OverCurvPct;
    public int HudModeFlips, HudFastFlips;
    public readonly Dictionary<(int From, int To), int> HudFlipPairs = new();
    public float HudFlipsPerMin => Time > 1f ? HudModeFlips * 60f / Time : 0f;
    public readonly int[] CapCounts = new int[Enum.GetValues<SpeedCapReason>().Length];
    public float Distance, Time, JitterRms, ReverseMeters, GoalError, MaxPlanMs, PeakSpeed;
    public double StepMs;
    public float ThrottlePct => 100f * ThrottleTicks / Math.Max(1, Steps);
    public float CoastPct => 100f * CoastTicks / Math.Max(1, Steps);
    public float BrakePct => 100f * BrakeTicks / Math.Max(1, Steps);
    public float DetourRatio => Distance / MathF.Max(1f, Vec2.Distance(Scenario.Start.Pos, Scenario.Goal));
    public float AvgSpeed => Distance / MathF.Max(SimPhysicsEngine.Dt, Time);
    public bool Arrived => State == DriveState.Arrived;
    public bool SafeArrived => State == DriveState.Arrived &&
        Collisions == 0 &&
        (Scenario.ExpectBreakable || (Scrapes == 0 && FenceCrossings == 0)) &&
        GoalError <= (Scenario.ObstructedGoal ? 24f : 2.55f);
    public bool Passed => State == DriveState.Arrived &&
        Collisions == 0 &&
        PlanTimeouts == 0 &&
        (Scenario.ExpectBreakable || (Scrapes == 0 && FenceCrossings == 0)) &&
        AvgSpeed >= Scenario.MinAvgSpeed &&
        JitterRms < Scenario.MaxJitter &&
        (!Scenario.RequiresMultiGear || (ReverseMeters >= 0.75f && GearChanges >= 2)) &&
        (Scenario.RequiresMultiGear || GearChanges <= 4) &&
        Replans <= Scenario.MaxReplans &&
        Time < Scenario.MaxTime &&
        PeakSpeed >= Scenario.MinPeakSpeed &&
        GoalError <= (Scenario.ObstructedGoal ? 24f : 2.55f);
    public int GearChanges;
    public SimResult(Scenario scenario) => Scenario = scenario;
}

internal sealed class ObstacleStream
{
    private const float RevealDistance = 72f;
    private readonly WorldMap world;
    private readonly WorldMap.ObstacleQuery query;
    private readonly bool[] removed;
    private readonly List<ObstacleBox> activeActors = new(8);
    private Vec2 lastScan, lastWindow;
    private float lastWindowTime = -100f;
    private float lastShieldDistance = float.PositiveInfinity;
    private bool first = true;
    public readonly bool[] Known;
    public readonly MacroRoadGrid Macro;
    public readonly LocalFineGrid Fine;

    public ObstacleStream(WorldMap world, bool fullVisibility, bool[] removed, bool fineGrid, bool buildMacro)
    {
        this.world = world;
        this.removed = removed;
        query = world.NewQuery();
        Known = new bool[world.Obstacles.Length];
        Macro = buildMacro ? world.NewMacro() : null;
        Fine = fineGrid ? new LocalFineGrid() : null;
        for (int id = 0; id < world.Obstacles.Length; id++)
            if (fullVisibility || world.Obstacles[id].InitiallyKnown) Reveal(id);
    }

    private void Reveal(int id)
    {
        Known[id] = true;
        if (Macro != null)
        {
            WorldObstacle obstacle = world.Obstacles[id];
            Macro.AddObstacle(obstacle.Box, obstacle.Structural);
        }
    }

    public void Update(Vec2 pos, float time, bool inManeuver, bool propRemoved, SimPhysicsEngine physics,
        SafetyShieldResult shield = default)
    {
        if (first || (pos - lastScan).LengthSquared >= 6.25f)
        {
            lastScan = pos;
            foreach (int id in query.At(pos, new Vec2(RevealDistance, RevealDistance)))
            {
                if (Known[id] || VehicleModel.SignedDistance(pos, world.Obstacles[id].Box) > RevealDistance) continue;
                Reveal(id);
            }
        }
        float interval = inManeuver ? 0.12f : 0.25f;
        bool closer = shield.HitDetected && shield.FreeDistM < lastShieldDistance - 0.25f;
        if (Fine != null && (first || propRemoved || (pos - lastWindow).LengthSquared > 12.25f ||
            time - lastWindowTime >= interval || closer && time - lastWindowTime >= 0.08f))
        {
            lastWindow = pos;
            lastWindowTime = time;
            lastShieldDistance = shield.HitDetected ? shield.FreeDistM : float.PositiveInfinity;
            int ox = (int)MathF.Floor(pos.X) - LocalFineGrid.Size / 2;
            int oy = (int)MathF.Floor(pos.Y) - LocalFineGrid.Size / 2;
            Fine.BeginWindow(ox, oy);
            float scanHalf = Math.Clamp(38f + MathF.Max(0f, MathF.Abs(physics.Pose.Speed) - 16.0f) * 1.5f, 38f, 42f);
            Vec2 scanExtents = new(scanHalf, scanHalf);
            foreach (int id in query.At(pos, scanExtents))
            {
                if (Known[id] && !removed[id])
                {
                    ObstacleBox box = world.Obstacles[id].Box;
                    Vec2 bounds = box.Bounds + scanExtents;
                    if (MathF.Abs(box.Center.X - pos.X) > bounds.X || MathF.Abs(box.Center.Y - pos.Y) > bounds.Y) continue;
                    Fine.AddObstacle(box, remember: box.Hard);
                }
            }
            physics.GetActiveActorBoxes(activeActors);
            for (int i = 0; i < activeActors.Count; i++)
            {
                ObstacleBox actor = activeActors[i];
                if (actor.Hard && (actor.Center - pos).LengthSquared <= 32f * 32f)
                    Fine.AddObstacle(actor, remember: false);
            }
            Fine.FinalizeClearanceField();
        }
        first = false;
    }
}

internal static class SimRunner
{
    private const int AsyncReplanDelayTicks = 6;

    public static SimResult Run(Scenario scenario, bool legacy, bool fullVisibility) =>
        Run(scenario, legacy ? RunnerMode.LegacyV23 : RunnerMode.V4, fullVisibility);

    public static SimResult Run(Scenario scenario, RunnerMode mode, bool fullVisibility,
        float offroadMult = 4.0f, float breakableFenceDetourSec = 0f)
    {
        bool v4 = mode == RunnerMode.V4;
        bool legacy = mode == RunnerMode.LegacyV23;
        bool vanilla = mode == RunnerMode.Vanilla;

        var result = new SimResult(scenario);
        var nominalConfig = new DriveConfig();
        float topSpeed = scenario.Spec.MaxSpeed;
        var brainConfig = new DriveConfig
        {
            HighwaySpeed = Math.Min(nominalConfig.HighwaySpeed, topSpeed),
            SecondarySpeed = Math.Min(nominalConfig.SecondarySpeed, topSpeed),
            StreetSpeed = Math.Min(nominalConfig.StreetSpeed, topSpeed),
            DirtSpeed = Math.Min(nominalConfig.DirtSpeed, topSpeed),
            FieldSpeed = Math.Min(nominalConfig.FieldSpeed, topSpeed),
            LateralAcceleration = nominalConfig.LateralAcceleration,
            PlanningBrake = nominalConfig.PlanningBrake,
            HardMargin = nominalConfig.HardMargin,
            BreakableMargin = nominalConfig.BreakableMargin,
            ArrivalRadius = nominalConfig.ArrivalRadius,
            NearbyArrivalRadius = nominalConfig.NearbyArrivalRadius
        };

        var physics = new SimPhysicsEngine(scenario.Map, scenario.Start, scenario.Spec, scenario.Actors);
        var stream = new ObstacleStream(scenario.Map, fullVisibility, physics.RemovedProps, fineGrid: v4, buildMacro: legacy);
        var legacyPlanner = legacy ? new GlobalRoadPlanner(stream.Macro, nominalConfig) : null;
        var brain = v4 ? new DriveBrain(scenario.Spec, brainConfig) : null;
        var baseline = legacy ? new LegacyV23Baseline(scenario, brainConfig) : null;
        var vanillaPlanner = vanilla ? new VanillaRoutePlanner(scenario.Map) : null;
        var vanillaDriver = vanilla ? new VanillaAutopilotDriver(scenario, vanillaPlanner, stream.Known, physics.RemovedProps, physics) : null;

        GlobalPlanGrid globalGrid = null;
        SimGlobalAdapter.SimWorldKnowledge worldKnowledge = null;
        GlobalPlanConfig globalCfg = null;
        CenterSnapFunc snapCenter = null;
        SimLivePhysicsView liveView = null;
        var penaltyCells = new List<int>();

        if (v4)
        {
            worldKnowledge = SimGlobalAdapter.CreateRunKnowledge(scenario.Map, fullVisibility, out globalGrid);
            globalCfg = SimGlobalAdapter.ToGlobalConfig(nominalConfig, topSpeed, offroadMult, breakableFenceDetourSec);
            snapCenter = SimGlobalAdapter.CreateCenterSnapper(scenario.Map);
            liveView = new SimLivePhysicsView(scenario.Map, fullVisibility);
        }

        stream.Update(scenario.Start.Pos, 0f, false, false, physics);

        Vec2 initialStart = scenario.InitialRouteStart ?? scenario.Start.Pos;
        worldKnowledge?.RevealAround(initialStart);
        AutopilotRouteData route = null;
        Vec2 effective = scenario.Goal;

        GlobalPlanResult PlanWithCore(Vec2 p, Vec2 fwd, bool driving)
        {
            liveView.Refresh(p, scenario.Goal, fwd, driving, physics.RemovedProps);
            var res = GlobalOptimalCore.Plan(globalGrid, p, scenario.Goal, globalCfg, liveView, worldKnowledge?.Snapshot, penaltyCells, snapCenter);
            if (res != null)
            {
                if (res.ElapsedMs > result.MaxPlanMs) result.MaxPlanMs = res.ElapsedMs;
                if (res.TimedOut) result.PlanTimeouts++;
                if (res.UsedPass2) result.Pass2Plans++;
            }
            return res;
        }

        bool activeRouteIsPartial = false;
        long lastWorldCheckRev = -1;
        float lastWorldCheckCheckedToS = -1f;
        string initialMeta = null;
        if (legacy)
        {
            route = legacyPlanner.Plan(initialStart, scenario.Goal, scenario.Spec, out effective, coarseOnly: true, initialHeading: null);
        }
        else if (vanilla)
        {
            route = vanillaPlanner.Plan(initialStart, scenario.Goal, stream.Known, physics.RemovedProps, vanillaDriver.PenaltyCells, out effective);
        }
        else
        {
            GlobalPlanResult initRes = PlanWithCore(initialStart, Vec2.FromAngle(scenario.Start.HeadingRad), false);
            if (initRes?.Route != null)
            {
                route = initRes.Route;
                effective = initRes.AdjustedGoal;
                activeRouteIsPartial = initRes.IsPartial;
                lastWorldCheckRev = initRes.WorldRevision;
                lastWorldCheckCheckedToS = initRes.WorldRevision > 0 ? route.Length : -1f;
                initialMeta = $"pass={(initRes.UsedPass2 ? 2 : 1)} exp={initRes.Expanded} ms={initRes.ElapsedMs:F1}";
            }
            else
            {
                // 同格超短程或微位移兜底：保持与 Unity 退回一致，不因 4m 同格拒规划
                var fallbackMacro = new GlobalRoadPlanner(scenario.Map.NewMacro(), nominalConfig);
                route = fallbackMacro.Plan(initialStart, scenario.Goal, scenario.Spec, out effective,
                    coarseOnly: false, initialHeading: scenario.Start.HeadingRad);
                initialMeta = "fallback";
            }
        }

        result.EffectiveGoal = effective;
        if (route != null) { result.Routes.Add(route); result.RouteMeta.Add(initialMeta ?? ""); }
        brain?.SetDestination(scenario.Goal);
        brain?.InstallRoute(route, effective, scenario.Start);
        baseline?.Install(route);
        vanillaDriver?.Install(route, effective, scenario.Start);

        float routeDist = MathF.Max(Vec2.Distance(scenario.Start.Pos, scenario.Goal), route?.Length ?? 0f);
        int steps = (int)(Math.Clamp(routeDist * 0.45f + 60f, 60f, 260f) / SimPhysicsEngine.Dt);
        int maneuvers = 0, jitterSamples = 0, lastGear = 0;
        float prevSteer = 0, jitterSquared = 0, lastReplan = -100;
        long computeTicks = 0;
        bool propRemoved = false;
        AutopilotRouteData prevDiagRoute = null;
        float prevDiagProgress = -100f;
        float[] prevDiagOffs = new float[24];
        int prevDiagOffCount = 0;
        var predSamples = new List<(Vec2 PredPos, float TargetS, int StartTick)>(512);
        var predSamples10 = new List<(Vec2 PredPos, float TargetS, int StartTick)>(512);
        var actualPoses = new List<(Vec2 Pos, float S)>(2048);
        Vec2[] visBuf = new Vec2[32];
        var swayHistory = new Dictionary<int, (int Tick, Vec2 Pos, AutopilotRouteData Route)>();
        var swaySamples = new List<float>(1024);
        int visObsSamples = 0, visObsHits = 0;
        int curvSamples = 0, overCurvHits = 0;
        int lastHudMode = -1;
        float lastHudFlipTime = -100f;
        float maxPhysCurv = MathF.Tan(scenario.Spec.MaxSteerDeg * VehicleModel.DegToRad) / MathF.Max(0.5f, scenario.Spec.WheelBase);

        GlobalPlanResult pendingPlan = null;
        AutopilotRouteData pendingVanillaRoute = null;
        Vec2 pendingVanillaGoal = default;
        int pendingDeliverTick = -1;
        bool pendingForce = false;
        float lastTarget = 0;
        bool manualOverrideApplied = false;
        float lastRadarCheckTime = -100f;
        Vec2 lastRadarCheckPos = scenario.Start.Pos;
        float lastRadarReplanTime = -100f;
        Vec2 lastRadarReplanPos = new(float.NaN, float.NaN);
        float lastUTurnTime = -100f;
        float progressSinceUTurnM = 0f;
        int recentUTurnCount = 0;
        WorldMap.ObstacleQuery radarQuery = v4 ? scenario.Map.NewQuery() : null;

        float[] radarSideOffsets = { -4.8f, -3.2f, -1.6f, 1.6f, 3.2f, 4.8f };
        float[] radarOffroadSideOffsets = { -8.0f, -6.4f, -4.8f, -3.2f, -1.6f, 1.6f, 3.2f, 4.8f, 6.4f, 8.0f };

        bool IsRadarHardBlocked(Vec2 pt, Vec2 boxSize, float angleRad)
        {
            ObstacleBox probe = new(pt, boxSize, angleRad);
            float queryRad = MathF.Max(boxSize.X, boxSize.Y) * 0.5f + 2f;
            List<int> ids = radarQuery.At(pt, new Vec2(queryRad, queryRad));
            for (int i = 0; i < ids.Count; i++)
            {
                int id = ids[i];
                if (!stream.Known[id] || physics.RemovedProps[id]) continue;
                WorldObstacle wo = scenario.Map.Obstacles[id];
                if (!wo.Box.Hard) continue;
                if (VehicleModel.Overlaps(wo.Box, probe))
                    return true;
            }
            return false;
        }

        for (int tick = 0; tick < steps; tick++)
        {
            float time = tick * SimPhysicsEngine.Dt;
            if (v4 && !manualOverrideApplied && scenario.ManualOverride != null && time >= scenario.ManualOverride.AtTimeSec)
            {
                manualOverrideApplied = true;
                Vec2 prevJam = brain.JammedPosition;
                physics.ApplyManualOverride(scenario.ManualOverride.TargetPose);
                Pose2D mp = physics.Pose;
                worldKnowledge?.RevealAround(mp.Pos);
                brain.OnManualIntervention(mp);
                if (penaltyCells.Count > 0 && (mp.Pos - prevJam).LengthSquared > 100f)
                    penaltyCells.Clear();
                recentUTurnCount = 0;
                progressSinceUTurnM = 0f;
                globalCfg.BackwardsHeadingPenaltySec = 24.0f;
                bool headingDiv = route != null &&
                    Vec2.Dot(Vec2.FromAngle(mp.HeadingRad), route.TangentAt(brain.RouteProgress)) < 0.65f;
                if ((brain.OffRouteDistance > 5.0f || headingDiv) && pendingPlan == null)
                {
                    pendingForce = true;
                    pendingPlan = PlanWithCore(mp.Pos, Vec2.FromAngle(mp.HeadingRad), MathF.Abs(mp.Speed) > 1.2f);
                    pendingDeliverTick = tick + AsyncReplanDelayTicks;
                }
            }
            Pose2D before = physics.Pose;
            worldKnowledge?.RevealAround(before.Pos);
            long begin = Stopwatch.GetTimestamp();

            if (v4 && pendingPlan != null && tick >= pendingDeliverTick)
            {
                bool forceNow = pendingForce || brain.IsOffRoute || brain.ForwardPathBlocked || MathF.Abs(before.Speed) < 0.7f;
                float goalImproveM = route != null
                    ? Vec2.Distance(route.Goal, scenario.Goal) - Vec2.Distance(pendingPlan.AdjustedGoal, scenario.Goal)
                    : 0f;
                if (pendingPlan.Route != null &&
                    GlobalOptimalCore.ShouldAcceptReplacement(
                        route,
                        brain.RouteProgress,
                        before.Pos,
                        Vec2.FromAngle(before.HeadingRad),
                        pendingPlan.Route,
                        forceNow,
                        activeRouteIsPartial,
                        pendingPlan.IsPartial,
                        goalImproveM))
                {
                    if (route != null)
                    {
                        Vec2 newChord = pendingPlan.Route.PointAt(MathF.Min(18f, pendingPlan.Route.Length * 0.5f)) - before.Pos;
                        if (newChord.LengthSquared > 9f && Vec2.Dot(Vec2.FromAngle(before.HeadingRad), newChord.Normalized) < -0.35f)
                        {
                            recentUTurnCount = (time - lastUTurnTime) <= 60f ? Math.Min(3, recentUTurnCount + 1) : 1;
                            lastUTurnTime = time;
                            progressSinceUTurnM = 0f;
                            globalCfg.BackwardsHeadingPenaltySec = recentUTurnCount >= 2 ? 135.0f : 75.0f;
                        }
                    }
                    route = pendingPlan.Route;
                    effective = pendingPlan.AdjustedGoal;
                    activeRouteIsPartial = pendingPlan.IsPartial;
                    lastWorldCheckRev = pendingPlan.WorldRevision;
                    lastWorldCheckCheckedToS = pendingPlan.WorldRevision > 0 ? route.Length : -1f;
                    result.EffectiveGoal = effective;
                    result.Routes.Add(route);
                    result.RouteMeta.Add($"pass={(pendingPlan.UsedPass2 ? 2 : 1)} exp={pendingPlan.Expanded} ms={pendingPlan.ElapsedMs:F1} pen={penaltyCells.Count} jam=({brain.JammedPosition.X:F1},{brain.JammedPosition.Y:F1})");
                    brain.InstallRoute(route, effective, before);
                    result.Replans++;
                }
                pendingPlan = null;
            }
            else if (vanilla && pendingVanillaRoute != null && tick >= pendingDeliverTick)
            {
                route = pendingVanillaRoute;
                effective = pendingVanillaGoal;
                result.EffectiveGoal = effective;
                result.Routes.Add(route);
                vanillaDriver.Install(route, effective, before);
                result.Replans++;
                pendingVanillaRoute = null;
            }

            SafetyShieldResult shield = v4 ? physics.EvaluateSafetyShield(before, prevSteer, lastTarget, brain.AllowBreakableEscape) : default;
            stream.Update(before.Pos, time, brain?.State == DriveState.LocalManeuver, propRemoved, physics, shield);
            bool directAccelMode = false, directHandbrake = false;
            float directAccel = 0f;
            bool vanillaReplan = false;
            DriveCommand incoming = legacy
                ? baseline.Update(before, stream.Known, physics.RemovedProps)
                : vanilla
                    ? vanillaDriver.Step(before, SimPhysicsEngine.Dt, out vanillaReplan, out directAccelMode, out directAccel, out directHandbrake)
                    : brain.Update(before, stream.Fine, SimPhysicsEngine.Dt, shield, replanPending: pendingPlan != null, roadGrid: globalGrid);

            if (v4 && recentUTurnCount > 0)
            {
                if (before.Speed > 1.0f) progressSinceUTurnM += before.Speed * SimPhysicsEngine.Dt;
                if ((time - lastUTurnTime) > 45f && progressSinceUTurnM > 80f)
                {
                    recentUTurnCount = 0;
                    progressSinceUTurnM = 0f;
                    globalCfg.BackwardsHeadingPenaltySec = 24.0f;
                }
            }

            if ((incoming.RequestGlobalReplan || vanillaReplan) && (v4 || time - lastReplan >= 2.7f))
            {
                lastReplan = time;
                if (legacy)
                {
                    AutopilotRouteData plan = legacyPlanner.Plan(before.Pos, scenario.Goal, scenario.Spec, out effective, null, true, null);
                    if (plan != null && (legacyPlanner.ShouldReplace(route, 0f, plan, true) || MathF.Abs(before.Speed) < 0.7f))
                    {
                        route = plan;
                        result.EffectiveGoal = effective;
                        result.Routes.Add(plan);
                        baseline.Install(plan);
                        result.Replans++;
                    }
                }
                else if (vanilla)
                {
                    if (pendingVanillaRoute == null)
                    {
                        pendingVanillaRoute = vanillaPlanner.Plan(before.Pos, scenario.Goal, stream.Known, physics.RemovedProps, vanillaDriver.PenaltyCells, out pendingVanillaGoal);
                        pendingDeliverTick = tick + AsyncReplanDelayTicks;
                    }
                }
                else if (pendingPlan == null)
                {
                    if (incoming.ShouldPenalizeJam)
                    {
                        Vec2 jamFwd = Vec2.FromAngle(before.HeadingRad);
                        int pc = globalGrid.CellOf(brain.JammedPosition);
                        if (pc >= 0 && !penaltyCells.Contains(pc))
                            penaltyCells.Add(pc);
                        int next = globalGrid.CellOf(brain.JammedPosition + jamFwd * 3.5f);
                        if (next >= 0 && !penaltyCells.Contains(next))
                            penaltyCells.Add(next);
                        if (brain.JamSeverity >= 2)
                        {
                            Vec2 jamLeft = jamFwd.Left;
                            int lIdx = globalGrid.CellOf(brain.JammedPosition + jamLeft * 4.0f);
                            int rIdx = globalGrid.CellOf(brain.JammedPosition - jamLeft * 4.0f);
                            int farIdx = globalGrid.CellOf(brain.JammedPosition + jamFwd * 7.0f);
                            if (lIdx >= 0 && !penaltyCells.Contains(lIdx)) penaltyCells.Add(lIdx);
                            if (rIdx >= 0 && !penaltyCells.Contains(rIdx)) penaltyCells.Add(rIdx);
                            if (farIdx >= 0 && !penaltyCells.Contains(farIdx)) penaltyCells.Add(farIdx);
                        }
                    }
                    pendingForce = incoming.ShouldPenalizeJam || brain.IsOffRoute ||
                                   (brain.ForwardPathBlocked && incoming.EmergencyBrake);
                    pendingPlan = PlanWithCore(before.Pos, Vec2.FromAngle(before.HeadingRad), MathF.Abs(before.Speed) > 1.2f);
                    pendingDeliverTick = tick + AsyncReplanDelayTicks;
                }
            }
            else if (v4 && route != null && pendingPlan == null &&
                     brain.State == DriveState.Cruising && !brain.IsOffRoute)
            {
                bool triggeredWorldReplan = false;
                var wsSnap = worldKnowledge?.Snapshot;
                if (wsSnap != null)
                {
                    float wEndS = MathF.Min(route.Length - 6f, brain.RouteProgress + 112f);
                    bool revChanged = wsSnap.Revision != lastWorldCheckRev;
                    if (revChanged || wEndS > lastWorldCheckCheckedToS + 8f)
                    {
                        if (revChanged)
                        {
                            lastWorldCheckRev = wsSnap.Revision;
                            lastWorldCheckCheckedToS = -1f;
                        }
                        float wStartS = lastWorldCheckCheckedToS > 0f
                            ? MathF.Max(brain.RouteProgress + 12f, lastWorldCheckCheckedToS - 4f)
                            : brain.RouteProgress + 12f;
                        lastWorldCheckCheckedToS = MathF.Max(lastWorldCheckCheckedToS, wEndS);
                        if (wEndS > wStartS &&
                            GlobalOptimalCore.IsRouteBlockedByWorldHard(route, wStartS, wEndS, wsSnap, globalGrid, out _, out _))
                        {
                            pendingForce = true;
                            pendingPlan = PlanWithCore(before.Pos, Vec2.FromAngle(before.HeadingRad), MathF.Abs(before.Speed) > 1.2f);
                            pendingDeliverTick = tick + AsyncReplanDelayTicks;
                            triggeredWorldReplan = true;
                        }
                    }
                }

                if (!triggeredWorldReplan &&
                    (route.Length - brain.RouteProgress) > 18f &&
                    MathF.Abs(before.Speed) >= 1.5f)
                {
                    bool checkCadence = (time - lastRadarCheckTime) >= 0.30f ||
                                        (before.Pos - lastRadarCheckPos).LengthSquared >= 100f;
                    bool replanReady = lastRadarReplanTime < -50f ||
                                       ((time - lastRadarReplanTime) >= 3.0f &&
                                        (before.Pos - lastRadarReplanPos).LengthSquared >= 324f);
                    if (checkCadence && replanReady)
                    {
                        lastRadarCheckTime = time;
                        lastRadarCheckPos = before.Pos;
                        float startS = brain.RouteProgress + 16f;
                        float endS = MathF.Min(route.Length - 12f, brain.RouteProgress + 56f);
                        Vec2 roadProbeSize = new(2.2f, scenario.Spec.Width + 0.25f);
                        Vec2 offroadProbeSize = new(1.8f, scenario.Spec.Width + 0.25f);
                        int offroadStreak = 0;
                        for (float s = startS; s <= endS; s += 4.0f)
                        {
                            Vec2 pt = route.PointAt(s);
                            Vec2 tan = route.TangentAt(s);
                            float ang = MathF.Atan2(tan.Y, tan.X);
                            bool isOffroad = route.TierAt(s) == 0;
                            Vec2 probeSize = isOffroad ? offroadProbeSize : roadProbeSize;
                            float[] sideOffsets = isOffroad ? radarOffroadSideOffsets : radarSideOffsets;
                            if (!IsRadarHardBlocked(pt, probeSize, ang))
                            {
                                offroadStreak = 0;
                                continue;
                            }
                            Vec2 left = tan.Left;
                            bool hasClearLane = false;
                            for (int k = 0; k < sideOffsets.Length; k++)
                            {
                                if (!IsRadarHardBlocked(pt + left * sideOffsets[k], probeSize, ang))
                                {
                                    hasClearLane = true;
                                    break;
                                }
                            }
                            if (hasClearLane)
                            {
                                offroadStreak = 0;
                                continue;
                            }
                            if (isOffroad)
                            {
                                offroadStreak++;
                                if (offroadStreak < 2)
                                    continue;
                            }
                            {
                                lastRadarReplanTime = time;
                                lastRadarReplanPos = before.Pos;
                                int pc = globalGrid.CellOf(pt);
                                if (pc >= 0 && !penaltyCells.Contains(pc))
                                    penaltyCells.Add(pc);
                                int pcL = globalGrid.CellOf(pt + left * 3.8f);
                                if (pcL >= 0 && !penaltyCells.Contains(pcL))
                                    penaltyCells.Add(pcL);
                                int pcR = globalGrid.CellOf(pt - left * 3.8f);
                                if (pcR >= 0 && !penaltyCells.Contains(pcR))
                                    penaltyCells.Add(pcR);
                                pendingForce = true;
                                pendingPlan = PlanWithCore(before.Pos, Vec2.FromAngle(before.HeadingRad), true);
                                pendingDeliverTick = tick + AsyncReplanDelayTicks;
                                break;
                            }
                        }
                    }
                }
            }

            if (v4 && MathF.Abs(incoming.TargetSpeed) >= 0.20f)
            {
                float commanded = incoming.TargetSpeed;
                if (incoming.DebugState == DriveState.LocalManeuver || shield.HitDetected || MathF.Abs(incoming.SteerCmd - prevSteer) > 0.12f ||
                    incoming.TargetSpeed * lastTarget <= 0)
                {
                    var verified = physics.EvaluateSafetyShield(before, incoming.SteerCmd, incoming.TargetSpeed, incoming.AllowBreakable);
                    if (verified.HitDetected)
                    {
                        float limit = verified.IsHuman ? 0 : MathF.CopySign(
                            MathF.Min(MathF.Abs(incoming.TargetSpeed), verified.MaxSafeSpeed), incoming.TargetSpeed);
                        bool realShieldCap = verified.EmergencyBrake || verified.FreeDistM < 5.5f ||
                            MathF.Abs(limit) < MathF.Abs(incoming.TargetSpeed) - 0.65f;
                        SpeedCapReason shieldReason = realShieldCap
                            ? SpeedCapReason.Shield
                            : (MathF.Abs(limit) < MathF.Abs(incoming.TargetSpeed) - 0.01f &&
                               (incoming.CapReason == SpeedCapReason.None || incoming.CapReason == SpeedCapReason.RoadCap)
                                ? SpeedCapReason.StationClearance
                                : incoming.CapReason);
                        incoming = new DriveCommand(incoming.SteerCmd, limit, incoming.DebugState,
                            incoming.EmergencyBrake || verified.EmergencyBrake, allowBreakable: incoming.AllowBreakable, capReason: shieldReason);
                    }
                }
                lastTarget = commanded;
            }
            computeTicks += Stopwatch.GetTimestamp() - begin;
            if (brain != null && brain.ManeuverRevision != maneuvers)
            {
                maneuvers = brain.ManeuverRevision;
                if (brain.ActiveManeuver != null) result.Maneuvers.Add(brain.ActiveManeuver);
            }
            float progressNow = v4 ? brain.RouteProgress : (vanilla ? vanillaDriver.Progress : 0f);
            if (v4)
            {
                actualPoses.Add((before.Pos, progressNow));
                float maxCorridorOff = 0f;
                ReadOnlySpan<float> diagOffsNow = brain.CorridorOffsets;
                for (int k = 0; k < diagOffsNow.Length; k++)
                {
                    float ao = MathF.Abs(diagOffsNow[k]);
                    if (ao > maxCorridorOff) maxCorridorOff = ao;
                }
                int hudMode = ClassifyBaselineHudMode(incoming, shield, route, progressNow, topSpeed, maxCorridorOff,
                    pendingPlan != null, lastRadarReplanTime, time, brain);
                if (lastHudMode >= 0 && hudMode != lastHudMode)
                {
                    result.HudModeFlips++;
                    if (time - lastHudFlipTime < 0.80f)
                        result.HudFastFlips++;
                    var pair = (lastHudMode, hudMode);
                    result.HudFlipPairs[pair] = result.HudFlipPairs.GetValueOrDefault(pair) + 1;
                    lastHudFlipTime = time;
                }
                lastHudMode = hudMode;

                if (incoming.DebugState == DriveState.Cruising)
                {
                    if (incoming.CapReason != SpeedCapReason.Arrival && incoming.CapReason != SpeedCapReason.HeadingAlign &&
                        incoming.CapReason != SpeedCapReason.RoadCap)
                    {
                        result.CruiseTicks++;
                        if (incoming.TargetSpeed < topSpeed * 0.94f)
                            result.SlowCruiseTicks++;
                    }
                    ReadOnlySpan<float> offs = brain.CorridorOffsets;
                    ReadOnlySpan<Vec2> pts = brain.CorridorPoints;
                    for (int ci = 1; ci < pts.Length - 1; ci++)
                    {
                        float kc = LocalPath.Curvature(pts[ci - 1], pts[ci], pts[ci + 1]);
                        curvSamples++;
                        if (kc > maxPhysCurv * 1.15f) overCurvHits++;
                    }
                    if (prevDiagRoute == route && prevDiagOffCount >= 5 && offs.Length >= 5 &&
                        MathF.Abs(progressNow - prevDiagProgress) < 4f)
                    {
                        bool flipped = false;
                        for (int sIdx = 2; sIdx < offs.Length; sIdx++)
                        {
                            float worldS = progressNow + sIdx * 2f;
                            float oldF = (worldS - prevDiagProgress) * 0.5f;
                            int oi = (int)MathF.Round(oldF);
                            if (oi < 1 || oi >= prevDiagOffCount) continue;
                            float po = prevDiagOffs[oi];
                            float co = offs[sIdx];
                            if (po * co < -0.6f && MathF.Abs(co - po) >= 2.2f)
                            {
                                flipped = true;
                                break;
                            }
                        }
                        if (flipped) result.CorridorSideFlips++;
                    }
                    prevDiagRoute = route;
                    prevDiagProgress = progressNow;
                    prevDiagOffCount = Math.Min(prevDiagOffs.Length, offs.Length);
                    for (int k = 0; k < prevDiagOffCount; k++) prevDiagOffs[k] = offs[k];
                    if (tick % 3 == 0 && pts.Length >= 5 && before.Speed >= 2.0f &&
                        route != null && route.Length - progressNow > 12f)
                    {
                        int vn = brain.BuildVisualTrajectory(before, incoming, stream.Fine, visBuf);
                        if (vn >= 2)
                        {
                            float accArc = 0f;
                            for (int vi = 1; vi < vn; vi++)
                            {
                                float segL = Vec2.Distance(visBuf[vi - 1], visBuf[vi]);
                                float prevArc = accArc;
                                accArc += segL;
                                if (prevArc < 6f && accArc >= 6f && segL > 1e-4f)
                                {
                                    float ft = (6f - prevArc) / segL;
                                    predSamples.Add((Vec2.Lerp(visBuf[vi - 1], visBuf[vi], ft), progressNow + 6f, actualPoses.Count - 1));
                                }
                                if (prevArc < 10f && accArc >= 10f && segL > 1e-4f)
                                {
                                    float ft = (10f - prevArc) / segL;
                                    predSamples10.Add((Vec2.Lerp(visBuf[vi - 1], visBuf[vi], ft), progressNow + 10f, actualPoses.Count - 1));
                                }
                                if (accArc >= 4f && accArc <= 26f && stream.Fine.Contains(visBuf[vi]))
                                {
                                    Vec2 vdir = segL > 1e-4f ? (visBuf[vi] - visBuf[vi - 1]) / segL : Vec2.FromAngle(before.HeadingRad);
                                    float vh = stream.Fine.QueryFootprintClearance(visBuf[vi], vdir, scenario.Spec, out float vp);
                                    visObsSamples++;
                                    if (vh < 0.08f || (!incoming.AllowBreakable && vp < 0.08f))
                                        visObsHits++;
                                }
                            }

                            // 量化“视野内同一段路在 0.5 秒内的世界坐标横移晃动”：
                            // 在固定 4m 世界里程桶（sBucket = 4m * k，落在车前 6m..26m 内）上比较本次与约 0.5s 前的绘制点位置
                            int firstBucket = (int)MathF.Ceiling((progressNow + 6f) / 4f);
                            int lastBucket = (int)MathF.Floor(MathF.Min(route.Length - 4f, progressNow + 26f) / 4f);
                            for (int b = firstBucket; b <= lastBucket; b++)
                            {
                                float targetWorldS = b * 4f;
                                if (TrySamplePolylineAtRouteS(visBuf, vn, route, progressNow, targetWorldS, out Vec2 worldPt))
                                {
                                    if (swayHistory.TryGetValue(b, out var prevH) && prevH.Route == route)
                                    {
                                        int dtTicks = tick - prevH.Tick;
                                        if (dtTicks >= 12 && dtTicks <= 18)
                                        {
                                            swaySamples.Add(Vec2.Distance(worldPt, prevH.Pos));
                                            swayHistory[b] = (tick, worldPt, route);
                                        }
                                        else if (dtTicks > 18)
                                        {
                                            swayHistory[b] = (tick, worldPt, route);
                                        }
                                    }
                                    else
                                    {
                                        swayHistory[b] = (tick, worldPt, route);
                                    }
                                }
                            }
                        }
                    }
                }
                else
                {
                    prevDiagOffCount = 0;
                    swayHistory.Clear();
                }
            }
            if (tick % 5 == 0 || incoming.Arrived || incoming.Failed)
                result.Trace.Add(new TracePoint(before, time, incoming, progressNow));
            result.State = incoming.DebugState;
            result.Steps++;
            result.Time = time;
            if (incoming.Arrived || incoming.Failed) break;
            int collisions = physics.Collisions;
            if (vanilla)
                physics.StepVanillaApplySpeed(incoming.TargetSpeed, incoming.SteerCmd, directAccelMode, directAccel, directHandbrake);
            else
            {
                physics.Step(incoming);
                if (physics.LastAccelCmd > 0.5f) result.ThrottleTicks++;
                else if (physics.LastHandbrakeCmd || physics.LastServiceBrakeCmd > 0f) result.BrakeTicks++;
                else result.CoastTicks++;
                SpeedCapReason reason = incoming.DebugState == DriveState.LocalManeuver ? SpeedCapReason.Maneuver : incoming.CapReason;
                result.CapCounts[(int)reason]++;
            }
            float distance = Vec2.Distance(before.Pos, physics.Pose.Pos);
            result.PeakSpeed = MathF.Max(result.PeakSpeed, MathF.Abs(physics.Pose.Speed));
            result.Distance += distance;
            if (physics.Pose.Speed < 0) result.ReverseMeters += distance;
            if (MathF.Abs(physics.Pose.Speed) > 0.15f)
            {
                int gear = MathF.Sign(physics.Pose.Speed);
                if (lastGear != 0 && gear != lastGear) result.GearChanges++;
                lastGear = gear;
            }
            if (physics.Collisions != collisions)
            {
                result.Impacts.Add(new Impact(physics.LastImpact, physics.LastHardObstacle, true, time, incoming, before));
                if (physics.LastHardObstacle >= 0 && physics.LastHardObstacle < scenario.Map.Obstacles.Length)
                {
                    WorldObstacle hitObs = scenario.Map.Obstacles[physics.LastHardObstacle];
                    if (hitObs.Kind == "fence" || hitObs.AttrId == 410)
                        result.FenceCrossings++;
                }
            }
            propRemoved = physics.ScrapedThisStep.Count > 0;
            foreach (int id in physics.ScrapedThisStep)
            {
                result.Impacts.Add(new Impact(physics.Pose.Pos, id, false, time, incoming, before));
                WorldObstacle scrapeObs = scenario.Map.Obstacles[id];
                if (scrapeObs.Kind == "fence" || scrapeObs.AttrId == 410)
                    result.FenceCrossings++;
            }
            if (MathF.Abs(before.Speed) > 4f)
            {
                float stepDelta = incoming.SteerCmd - prevSteer;
                jitterSquared += stepDelta * stepDelta;
                jitterSamples++;
            }
            prevSteer = incoming.SteerCmd;
        }
        result.Collisions = physics.Collisions;
        result.Scrapes = physics.Scrapes;
        result.GoalError = Vec2.Distance(physics.Pose.Pos, scenario.Goal);
        result.JitterRms = MathF.Sqrt(jitterSquared / Math.Max(1, jitterSamples));
        result.StepMs = computeTicks * (1000d / Stopwatch.Frequency) / Math.Max(1, result.Steps);
        if (predSamples.Count > 0 && actualPoses.Count > 0)
            ComputePredErr(predSamples, actualPoses, out result.PredErr6Mean, out result.PredErr6P95, out result.PredErr6Gt15Pct);
        if (predSamples10.Count > 0 && actualPoses.Count > 0)
            ComputePredErr(predSamples10, actualPoses, out result.PredErr10Mean, out result.PredErr10P95, out result.PredErr10Gt15Pct);
        if (swaySamples.Count > 0)
        {
            swaySamples.Sort();
            float sum = 0f; int gt04 = 0;
            for (int k = 0; k < swaySamples.Count; k++) { sum += swaySamples[k]; if (swaySamples[k] > 0.40f) gt04++; }
            result.WorldSwayMean = sum / swaySamples.Count;
            result.WorldSwayP95 = swaySamples[(int)(0.95f * (swaySamples.Count - 1))];
            result.WorldSwayGt04Pct = 100f * gt04 / swaySamples.Count;
        }
        result.VisObsHitPct = visObsSamples > 0 ? 100f * visObsHits / visObsSamples : 0f;
        result.OverCurvPct = curvSamples > 0 ? 100f * overCurvHits / curvSamples : 0f;
        return result;
    }

    private static void ComputePredErr(List<(Vec2 PredPos, float TargetS, int StartTick)> samples,
        List<(Vec2 Pos, float S)> actualPoses, out float mean, out float p95, out float gt15Pct)
    {
        mean = p95 = gt15Pct = 0f;
        var errs = new List<float>(samples.Count);
        foreach (var ps in samples)
        {
            float bestDist = float.PositiveInfinity;
            int endIdx = Math.Min(actualPoses.Count, ps.StartTick + 210);
            bool reachedTarget = false;
            for (int k = ps.StartTick + 1; k < endIdx; k++)
            {
                float d = Vec2.Distance(actualPoses[k].Pos, ps.PredPos);
                if (d < bestDist) bestDist = d;
                if (actualPoses[k].S >= ps.TargetS + 4f) { reachedTarget = true; break; }
            }
            if (reachedTarget && float.IsFinite(bestDist))
                errs.Add(bestDist);
        }
        if (errs.Count > 0)
        {
            errs.Sort();
            float sum = 0f; int gt15 = 0;
            for (int k = 0; k < errs.Count; k++) { sum += errs[k]; if (errs[k] > 1.5f) gt15++; }
            mean = sum / errs.Count;
            p95 = errs[(int)(0.95f * (errs.Count - 1))];
            gt15Pct = 100f * gt15 / errs.Count;
        }
    }

    private static bool TrySamplePolylineAtRouteS(Vec2[] pts, int count, AutopilotRouteData route, float baseS, float targetS, out Vec2 result)
    {
        result = default;
        if (count < 2) return false;
        float prevS = route.Project(pts[0], MathF.Max(0f, baseS - 6f), MathF.Min(route.Length, baseS + 46f)).S;
        for (int i = 1; i < count; i++)
        {
            float curS = route.Project(pts[i], MathF.Max(0f, prevS - 2f), MathF.Min(route.Length, prevS + 12f)).S;
            if (prevS <= targetS && curS >= targetS && curS - prevS > 0.05f)
            {
                float t = Math.Clamp((targetS - prevS) / (curS - prevS), 0f, 1f);
                result = Vec2.Lerp(pts[i - 1], pts[i], t);
                return true;
            }
            prevS = curS;
        }
        return false;
    }

    private static int ClassifyBaselineHudMode(DriveCommand cmd, SafetyShieldResult shield, AutopilotRouteData route,
        float progress, float topSpeed, float maxCorridorOff, bool replanPending, float lastRadarReplanTime, float now, DriveBrain brain)
    {
        if (shield.IsHuman) return 7;
        if (brain.IsFenceRunupActive) return 8;
        if (brain.AllowBreakableEscape || cmd.AllowBreakable || brain.IsFenceRamBoostActive) return 9;
        if (cmd.DebugState == DriveState.LocalManeuver) return brain.IsManeuverReversing ? 10 : 11;
        bool shieldCapped = cmd.CapReason == SpeedCapReason.Shield;
        if (cmd.EmergencyBrake || shieldCapped || cmd.CapReason == SpeedCapReason.EmergencyBrake) return 6;
        if (replanPending || cmd.DebugState == DriveState.GlobalReplan || (lastRadarReplanTime > -50f && now - lastRadarReplanTime < 2.4f)) return 12;
        float rem = route != null ? MathF.Max(0f, route.Length - progress) : 999f;
        if (cmd.CapReason == SpeedCapReason.Arrival || (route != null && rem < 18f)) return 13;
        if (cmd.CapReason == SpeedCapReason.Curvature || cmd.CapReason == SpeedCapReason.HeadingAlign) return 3;
        if (cmd.CapReason == SpeedCapReason.StationClearance || cmd.CapReason == SpeedCapReason.HairpinClearance ||
            cmd.CapReason == SpeedCapReason.TightGapSpiral || cmd.CapReason == SpeedCapReason.CorridorBlocked || cmd.CapReason == SpeedCapReason.AltSteerCap) return 4;
        byte tier = route != null ? route.TierAt(progress) : (byte)0;
        if (tier == 0 && maxCorridorOff >= 1.1f) return 2;
        if (tier >= 3) return 1;
        return 0;
    }
}
