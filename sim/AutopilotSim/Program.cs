using System.Globalization;
using System.Text.Json;
using ZedZone.BetterAutopilot.Core;
using ZedZone.BetterAutopilot.Sim;

CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
CultureInfo.CurrentUICulture = CultureInfo.InvariantCulture;

try
{
    return Run(args);
}
catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or ArgumentException or JsonException)
{
    Console.Error.WriteLine(ex.Message);
    return 2;
}

static int Run(string[] arguments)
{
    bool compare = false, compareVanilla = false, full = false, trace = false, denseTrace = false;
    bool? svgFlag = null;
    string filter = null;
    int stressCount = 0;
    string verifyChunksDir = null;
    string customRoute = null;
    float offroadMult = 4.0f;
    float fenceDetourSec = 0f;
    string directory = SaveFixtureLoader.SimDirectory();
    string fixture = Path.Combine(directory, "fixtures", "test_world.json.gz");
    for (int index = 0; index < arguments.Length; index++)
    {
        switch (arguments[index])
        {
            case "--compare-legacy": compare = true; break;
            case "--compare-vanilla": compareVanilla = true; break;
            case "--no-svg": svgFlag = false; break;
            case "--svg": svgFlag = true; break;
            case "--full-visibility": full = true; break;
            case "--trace": trace = true; break;
            case "--dense": denseTrace = true; trace = true; break;
            case "--only" when index + 1 < arguments.Length: filter = arguments[++index]; break;
            case "--fixture" when index + 1 < arguments.Length: fixture = Path.GetFullPath(arguments[++index]); break;
            case "--route" when index + 1 < arguments.Length: customRoute = arguments[++index]; break;
            case "--offroad-mult" when index + 1 < arguments.Length && float.TryParse(arguments[index + 1], NumberStyles.Float, CultureInfo.InvariantCulture, out float om):
                offroadMult = om; index++; break;
            case "--fence-detour" when index + 1 < arguments.Length && float.TryParse(arguments[index + 1], NumberStyles.Float, CultureInfo.InvariantCulture, out float fd):
                fenceDetourSec = fd; index++; break;
            case "--stress" when index + 1 < arguments.Length && int.TryParse(arguments[index + 1], out int sc):
                stressCount = Math.Max(1, sc);
                index++;
                break;
            case "--verify-chunks" when index + 1 < arguments.Length: verifyChunksDir = Path.GetFullPath(arguments[++index]); break;
            case "--help":
                Console.WriteLine("AutopilotSim [--compare-legacy] [--compare-vanilla] [--only <substring>] [--no-svg] [--svg] [--fixture <file>] [--full-visibility] [--trace] [--stress <N>] [--verify-chunks <dir>]");
                return 0;
            default: throw new ArgumentException($"Unknown or incomplete option: {arguments[index]}");
        }
    }

    CheckInvariants();

    if (verifyChunksDir != null)
    {
        string attrsPath = Path.Combine(directory, "fixtures", "terrain_attrs.json");
        if (!File.Exists(attrsPath)) throw new FileNotFoundException("terrain_attrs.json not found", attrsPath);
        var attrMap = LoadTerrainAttrs(attrsPath);
        WorldKnowledgeSnapshot snap = WorldChunkDecoder.BuildSnapshotFromDirectory(verifyChunksDir, attrMap, out int loadedChunks);
        Console.WriteLine($"Verified raw chunks dir={verifyChunksDir}: attrs={attrMap.Count}, chunks={loadedChunks}, worldCells={snap.CellCount}");
        if (loadedChunks <= 0 || snap.CellCount <= 0)
            throw new InvalidDataException("Raw chunk decoder verification returned empty results.");
        if (stressCount == 0 && filter == null && !compare && !compareVanilla) return 0;
    }

    if (customRoute != null)
    {
        var p = customRoute.Split(',').Select(s => float.Parse(s, CultureInfo.InvariantCulture)).ToArray();
        if (p.Length < 4) throw new ArgumentException("--route requires sx,sy,gx,gy[,headingDeg]");
        float hdg = p.Length >= 5 ? p[4] : 90f;
        WorldMap cmap = SaveFixtureLoader.Load(fixture);
        var sc = new Scenario($"custom_m{offroadMult:F1}", cmap,
            new Pose2D(new Vec2(p[0], p[1]), hdg * VehicleModel.DegToRad),
            new Vec2(p[2], p[3]), VehicleSpec.ElectricVan, Real: true);
        SimResult r = SimRunner.Run(sc, RunnerMode.V4, full, offroadMult, fenceDetourSec);
        Console.WriteLine($"Route ({p[0]:F0},{p[1]:F0})->({p[2]:F0},{p[3]:F0}) [offroadMult={offroadMult:F1}]: {Row(r)} | dist={r.Distance:F0}m straight={Vec2.Distance(sc.Start.Pos, sc.Goal):F0}m detour={r.DetourRatio:F2}x");
        float slowPct = 100f * r.SlowCruiseTicks / Math.Max(1, r.CruiseTicks);
        Console.WriteLine($"  Diag: SlowCruise={slowPct:F1}% ({r.SlowCruiseTicks}/{r.CruiseTicks}) | SideFlips={r.CorridorSideFlips} | Pred6mErr mean={r.PredErr6Mean:F2}m p95={r.PredErr6P95:F2}m >1.5m={r.PredErr6Gt15Pct:F1}%");
        PrintSpeedAttribution(new List<SimResult> { r });
        if (r.Routes.Count > 0)
        {
            var rt = r.Routes[0];
            var pts = new List<string>();
            for (float s = 0; s <= rt.Length; s += MathF.Max(200f, rt.Length / 10f))
            {
                Vec2 wp = rt.PointAt(s);
                pts.Add($"({wp.X:F0},{wp.Y:F0})");
            }
            Console.WriteLine($"  InitRoute len={rt.Length:F0}m est={rt.EstimatedSeconds:F1}s waypoints: {string.Join(" -> ", pts)}");
        }
        PrintDetails(r, trace, denseTrace);
        return 0;
    }

    if (stressCount > 0)
    {
        bool svgStress = svgFlag ?? false;
        WorldMap stressMap = SaveFixtureLoader.Load(fixture);
        Console.WriteLine($"Fixture: {stressMap.Width}x{stressMap.Height}, {stressMap.Chunks.Length} chunks, {stressMap.Obstacles.Length} obstacles");
        var stressScenarios = Scenarios.FullMapStress(stressMap, stressCount).ToList();
        if (stressScenarios.Count == 0) throw new InvalidOperationException("No full-map stress scenarios generated.");
        string stressOut = Path.Combine(directory, "out", "svg");
        if (svgStress) Directory.CreateDirectory(stressOut);
        Console.WriteLine($"Full-map stress suite ({stressScenarios.Count} routes, Physics: 30 Hz | AsyncReplan: 200 ms, multi-vehicle)");
        var vanillaResults = compareVanilla ? new List<SimResult>(stressScenarios.Count) : null;
        var results = new List<SimResult>(stressScenarios.Count);
        foreach (Scenario sc in stressScenarios)
        {
            if (filter != null && !sc.Name.Contains(filter, StringComparison.OrdinalIgnoreCase)) continue;
            if (vanillaResults != null)
                vanillaResults.Add(SimRunner.Run(sc, RunnerMode.Vanilla, full));
            SimResult r = SimRunner.Run(sc, RunnerMode.V4, full, offroadMult, fenceDetourSec);
            results.Add(r);
            if (!r.Passed || r.Collisions > 0 || trace)
            {
                Console.WriteLine($"{sc.Name,-34} | {Row(r)}");
                PrintDetails(r, trace, denseTrace);
            }
            if (svgStress) SvgReplayWriter.Write(Path.Combine(stressOut, sc.Name + ".svg"), r);
        }
        if (results.Count == 0) throw new ArgumentException($"No stress scenario matches '{filter}'.");
        if (vanillaResults != null)
        {
            Console.WriteLine();
            Console.WriteLine($"{"Suite",-12} | {"Version",-11} | {"Arrived",-7} | {"Safe",-7} | {"Strict",-7} | {"Hits",4} | {"Scrapes",7} | {"Avg m/s",7} | {"Jitter",7} | {"Step ms",7} | {"Plan ms",7}");
            AggregateExtended(true, "Vanilla", vanillaResults);
            AggregateExtended(true, "After v4.0", results);
        }
        else
        {
            Aggregate(true, "Stress v4.0", results);
        }
        int failCount = results.Count(r => !r.Passed || r.Collisions > 0);
        int timeouts = results.Sum(r => r.PlanTimeouts);
        float maxPlanMs = results.Max(r => r.MaxPlanMs);
        bool stressOk = failCount == 0 && timeouts == 0 && StepMean(results) < 0.5;
        Console.WriteLine($"Stress Scorecard: {(stressOk ? "PASS" : "FAIL")} (failures={failCount}/{results.Count}, maxPlan={maxPlanMs:F1}ms, timeouts={timeouts})");
        PrintSpeedAttribution(results);
        return stressOk ? 0 : 1;
    }

    bool svg = svgFlag ?? true;
    bool Matches(string name) => filter == null || name.Contains(filter, StringComparison.OrdinalIgnoreCase);
    var scenarios = Scenarios.Synthetic().Where(scenario => Matches(scenario.Name)).ToList();
    if (filter == null || !"syn_".Equals(filter, StringComparison.OrdinalIgnoreCase) &&
        (scenarios.Count == 0 || !filter.StartsWith("syn_", StringComparison.OrdinalIgnoreCase)))
    {
        WorldMap map = SaveFixtureLoader.Load(fixture);
        scenarios.AddRange(Scenarios.Real(map).Where(scenario => Matches(scenario.Name)));
        if (filter == null || !filter.StartsWith("real_", StringComparison.OrdinalIgnoreCase))
        {
            string shapes = Path.Combine(directory, "..", "lab", "out", "20261126_114022_vanilla", "shapes.json");
            scenarios.AddRange(Scenarios.LabScenarios(map, shapes).Where(scenario => Matches(scenario.Name)));
        }
        Console.WriteLine($"Fixture: {map.Width}x{map.Height}, {map.Chunks.Length} chunks, {map.Obstacles.Length} obstacles");
    }
    if (scenarios.Count == 0) throw new ArgumentException($"No scenario matches '{filter}'.");
    string outDir = Path.Combine(directory, "out", "svg");
    if (svg) Directory.CreateDirectory(outDir);
    bool hasBaseline = compare || compareVanilla;
    string baselineHeader = compareVanilla ? "Vanilla (1:1)                             | " : compare ? "Before v2.3                               | " : "";
    Console.WriteLine($"Physics: 30 Hz | AsyncReplan: 200 ms | Visibility: {(full ? "full" : "72 m fog")} | Per-case: result, seconds, m/s, collisions, scrapes, jitter, ms/step");
    Console.WriteLine($"{"Scenario",-34} | {baselineHeader}After v4.0");
    var before = new List<SimResult>();
    var after = new List<SimResult>();
    foreach (Scenario scenario in scenarios)
    {
        SimResult baseline = compareVanilla
            ? SimRunner.Run(scenario, RunnerMode.Vanilla, full)
            : (compare ? SimRunner.Run(scenario, RunnerMode.LegacyV23, full) : null);
        if (baseline != null) before.Add(baseline);
        SimResult result = SimRunner.Run(scenario, RunnerMode.V4, full);
        after.Add(result);
        Console.WriteLine($"{scenario.Name,-34} | {(baseline == null ? "" : Row(baseline) + " | ")}{Row(result)}");
        if (svg) SvgReplayWriter.Write(Path.Combine(outDir, scenario.Name + ".svg"), result);
        if (trace || !result.Passed || result.Scrapes > 0 || result.FenceCrossings > 0)
            PrintDetails(result, trace, denseTrace);
    }
    Console.WriteLine();
    if (compareVanilla)
    {
        Console.WriteLine($"{"Suite",-12} | {"Version",-11} | {"Arrived",-7} | {"Safe",-7} | {"Strict",-7} | {"Hits",4} | {"Scrapes",7} | {"Avg m/s",7} | {"Jitter",7} | {"Step ms",7} | {"Plan ms",7}");
        foreach (bool real in new[] { false, true })
        {
            if (!after.Any(result => result.Scenario.Real == real)) continue;
            AggregateExtended(real, "Vanilla", before);
            AggregateExtended(real, "After v4.0", after);
        }
        AggregateExtended(null, "Vanilla", before);
        AggregateExtended(null, "After v4.0", after);
    }
    else
    {
        Console.WriteLine($"{"Suite",-12} | {"Version",-11} | {"Pass",-7} | {"Hits",4} | {"Scrapes",7} | {"Avg m/s",7} | {"Jitter",7} | {"Step ms",7} | {"Plan ms",7}");
        foreach (bool real in new[] { false, true })
        {
            if (!after.Any(result => result.Scenario.Real == real)) continue;
            if (compare) Aggregate(real, "Before v2.3", before);
            Aggregate(real, "After v4.0", after);
        }
        if (compare) Aggregate(null, "Before v2.3", before);
        Aggregate(null, "After v4.0", after);
    }
    SimResult[] synthetic = after.Where(result => !result.Scenario.Real).ToArray();
    SimResult[] realRuns = after.Where(result => result.Scenario.Real).ToArray();
    int totalTimeouts = after.Sum(result => result.PlanTimeouts);
    float peakPlanMs = after.Max(result => result.MaxPlanMs);
    bool scorecard = synthetic.All(result => result.Passed) &&
        synthetic.Where(result => !result.Scenario.ExpectBreakable).Sum(result => result.Scrapes + result.FenceCrossings) == 0 &&
        totalTimeouts == 0 &&
        (realRuns.Length == 0 || (realRuns.All(result => result.Passed) &&
            realRuns.All(result => result.Collisions == 0 && result.Scrapes == 0 && result.FenceCrossings == 0) &&
            StepMean(realRuns) < 0.5));
    Console.WriteLine($"Scorecard: {(scorecard ? "PASS" : "FAIL")} (maxPlan={peakPlanMs:F1}ms, timeouts={totalTimeouts})");
    PrintSpeedAttribution(after);
    return scorecard ? 0 : 1;
}

static void PrintSpeedAttribution(List<SimResult> rows)
{
    int totalSteps = Math.Max(1, rows.Sum(r => r.Steps));
    int thr = rows.Sum(r => r.ThrottleTicks);
    int coast = rows.Sum(r => r.CoastTicks);
    int brk = rows.Sum(r => r.BrakeTicks);
    float meanDetour = rows.Average(r => r.DetourRatio);
    int totalReplans = rows.Sum(r => r.Replans);
    int totalManeuvers = rows.Sum(r => r.Maneuvers.Count);
    Console.WriteLine($"Drive Duty: ThrottleOn={100f * thr / totalSteps:F1}%  Coast={100f * coast / totalSteps:F1}%  Brake={100f * brk / totalSteps:F1}%  | MeanDetour={meanDetour:F2}x  Replans={totalReplans}  Maneuvers={totalManeuvers}");
    var names = Enum.GetNames<SpeedCapReason>();
    var totals = new (string Name, int Count)[names.Length];
    for (int i = 0; i < names.Length; i++)
        totals[i] = (names[i], rows.Sum(r => r.CapCounts[i]));
    var top = totals.Where(x => x.Count > 0).OrderByDescending(x => x.Count)
        .Select(x => $"{x.Name}={100f * x.Count / totalSteps:F1}%");
    Console.WriteLine("SpeedCap Attribution: " + string.Join(" | ", top));
    int cruiseTicks = rows.Sum(r => r.CruiseTicks);
    int slowTicks = rows.Sum(r => r.SlowCruiseTicks);
    int flips = rows.Sum(r => r.CorridorSideFlips);
    float meanErr = rows.Average(r => r.PredErr6Mean);
    float p95Err = rows.Average(r => r.PredErr6P95);
    float gt15 = rows.Average(r => r.PredErr6Gt15Pct);
    float meanErr10 = rows.Average(r => r.PredErr10Mean);
    float p95Err10 = rows.Average(r => r.PredErr10P95);
    float gt15_10 = rows.Average(r => r.PredErr10Gt15Pct);
    float swayMean = rows.Average(r => r.WorldSwayMean);
    float swayP95 = rows.Average(r => r.WorldSwayP95);
    float swayGt04 = rows.Average(r => r.WorldSwayGt04Pct);
    float visObs = rows.Average(r => r.VisObsHitPct);
    float overCurv = rows.Average(r => r.OverCurvPct);
    int hudFlips = rows.Sum(r => r.HudModeFlips);
    int hudFast = rows.Sum(r => r.HudFastFlips);
    float totalMin = MathF.Max(0.01f, rows.Sum(r => r.Time) / 60f);
    Console.WriteLine($"Quality Diag: SlowCruise={100f * slowTicks / Math.Max(1, cruiseTicks):F1}% | SideFlips={flips} | Pred6m mean={meanErr:F2}m p95={p95Err:F2}m >1.5m={gt15:F1}% | Pred10m mean={meanErr10:F2}m p95={p95Err10:F2}m >1.5m={gt15_10:F1}%");
    Console.WriteLine($"Stability Diag: WorldSway0.5s mean={swayMean:F3}m p95={swayP95:F3}m >0.4m={swayGt04:F1}% | VisObsHit={visObs:F2}% | OverCurv={overCurv:F2}% | HUDFlips={hudFlips} ({hudFlips / totalMin:F1}/min, fast<0.8s={hudFast})");
    string[] modeNames = { "Cruise", "Highway", "ForestWeave", "CurvePace", "TightGap", "ChunkWait", "Shield", "Yield", "FenceRun", "FenceBr", "ManRev", "ManFwd", "Replan", "Approach", "Manual" };
    var pairTotals = new Dictionary<(int From, int To), int>();
    foreach (var r in rows)
        foreach (var kv in r.HudFlipPairs)
            pairTotals[kv.Key] = pairTotals.GetValueOrDefault(kv.Key) + kv.Value;
    var topPairs = pairTotals.OrderByDescending(kv => kv.Value).Take(10)
        .Select(kv => $"{modeNames[kv.Key.From]}->{modeNames[kv.Key.To]}={kv.Value}");
    Console.WriteLine("Top State Flips: " + string.Join(" | ", topPairs));
}

static Dictionary<int, TerrainAttrSpec> LoadTerrainAttrs(string jsonPath)
{
    using var stream = File.OpenRead(jsonPath);
    using var doc = JsonDocument.Parse(stream);
    var map = new Dictionary<int, TerrainAttrSpec>(512);
    foreach (JsonProperty prop in doc.RootElement.EnumerateObject())
    {
        if (!int.TryParse(prop.Name, out int id)) continue;
        JsonElement el = prop.Value;
        bool hasCollision = el.GetProperty("hasCollision").GetBoolean();
        bool flimsy = el.GetProperty("flimsy").GetBoolean();
        float colX = el.GetProperty("colX").GetSingle();
        float colY = el.GetProperty("colY").GetSingle();
        map[id] = new TerrainAttrSpec(hasCollision, flimsy, colX, colY);
    }
    return map;
}

static string Row(SimResult result) =>
    $"{(result.Passed ? "PASS" : "FAIL")} {result.Time,6:F1} {result.AvgSpeed,6:F2} {result.ThrottlePct,4:F0}% {result.Collisions,2} {result.Scrapes,2} {result.JitterRms,7:F4} {result.StepMs,6:F3} r{result.Replans}";

static double StepMean(IEnumerable<SimResult> results) =>
    results.Sum(result => result.StepMs * result.Steps) / results.Sum(result => result.Steps);

static void Aggregate(bool? real, string version, List<SimResult> all)
{
    SimResult[] rows = all.Where(result => !real.HasValue || result.Scenario.Real == real).ToArray();
    string name = real == true ? "Real save" : real == false ? "Synthetic" : "Total";
    string pass = $"{rows.Count(result => result.Passed)}/{rows.Length}";
    Console.WriteLine($"{name,-12} | {version,-11} | {pass,7} | {rows.Sum(result => result.Collisions),4} | {rows.Sum(result => result.Scrapes),7} | {rows.Sum(result => result.Distance) / MathF.Max(0.02f, rows.Sum(result => result.Time)),7:F2} | {rows.Average(result => result.JitterRms),7:F4} | {StepMean(rows),7:F3} | {rows.Max(result => result.MaxPlanMs),7:F1}");
}

static void AggregateExtended(bool? real, string version, List<SimResult> all)
{
    SimResult[] rows = all.Where(result => !real.HasValue || result.Scenario.Real == real).ToArray();
    string name = real == true ? (rows.Length >= 50 ? "Stress" : "Real save") : real == false ? "Synthetic" : "Total";
    string arrived = $"{rows.Count(result => result.Arrived)}/{rows.Length}";
    string safe = $"{rows.Count(result => result.SafeArrived)}/{rows.Length}";
    string strict = $"{rows.Count(result => result.Passed)}/{rows.Length}";
    Console.WriteLine($"{name,-12} | {version,-11} | {arrived,7} | {safe,7} | {strict,7} | {rows.Sum(result => result.Collisions),4} | {rows.Sum(result => result.Scrapes),7} | {rows.Sum(result => result.Distance) / MathF.Max(0.02f, rows.Sum(result => result.Time)),7:F2} | {rows.Average(result => result.JitterRms),7:F4} | {StepMean(rows),7:F3} | {rows.Max(result => result.MaxPlanMs),7:F1}");
}

static void PrintDetails(SimResult result, bool trace, bool dense = false)
{
    if (result.Trace.Count == 0) return;
    TracePoint last = result.Trace[^1];
    Console.WriteLine($"  {result.State} {last.Pose.Pos} -> {result.Scenario.Goal} (effective {result.EffectiveGoal}), error={result.GoalError:F1} m, peak={result.PeakSpeed:F2} m/s, plans={result.Routes.Count}, pass2={result.Pass2Plans}, maxPlan={result.MaxPlanMs:F1}ms, timeouts={result.PlanTimeouts}, maneuvers={result.Maneuvers.Count}, reverse={result.ReverseMeters:F1} m, fences={result.FenceCrossings}, gears={result.GearChanges}, replans={result.Replans}");
    foreach (Impact impact in result.Impacts.Take(10))
    {
        if (impact.Obstacle >= 0 && impact.Obstacle < result.Scenario.Map.Obstacles.Length)
        {
            WorldObstacle box = result.Scenario.Map.Obstacles[impact.Obstacle];
            Console.WriteLine($"  {(impact.Hard ? "Collision" : "Scrape")} at {impact.Position} with {box.Kind}/{box.AttrId} at {box.Box.Center}");
            if (trace) Console.WriteLine($"    t={impact.Time:F2}s heading={impact.Before.HeadingRad / VehicleModel.DegToRad:F1} speed={impact.Before.Speed:F2} steer={impact.Command.SteerCmd:F2} target={impact.Command.TargetSpeed:F2} {impact.Command.DebugState}");
        }
        else
        {
            Console.WriteLine($"  {(impact.Hard ? "Collision" : "Scrape")} at {impact.Position} with dynamic actor");
        }
    }
    if (!trace) return;
    int lastDirection = 0;
    foreach (TracePoint point in result.Trace)
    {
        if (MathF.Abs(point.Pose.Speed) <= 0.15f) continue;
        int direction = MathF.Sign(point.Pose.Speed);
        if (lastDirection != 0 && lastDirection != direction)
            Console.WriteLine($"  Gear at {point.Time:F1}s {point.Pose.Pos}: {(direction < 0 ? "reverse" : "forward")}");
        lastDirection = direction;
    }
    for (int ri = 0; ri < result.Routes.Count; ri++)
    {
        var route = result.Routes[ri];
        string meta = ri < result.RouteMeta.Count && !string.IsNullOrEmpty(result.RouteMeta[ri]) ? $" [{result.RouteMeta[ri]}]" : "";
        Console.WriteLine($"  Route {route.Length:F1} m{meta}: {string.Join(" ", route.Points.Where((_, index) => index % 5 == 0).Append(route.Goal))}");
    }
    foreach (var plan in result.Maneuvers)
        Console.WriteLine($"  Maneuver {plan.Length:F1} m: {string.Join(" ", plan.Sections.Select((section, index) => $"{(plan.Reverse[index] ? "R" : "F")}:{section.Points[0]}->{section.Goal}"))}");
    int stride = dense ? 1 : 15;
    int limit = dense ? 600 : int.MaxValue;
    int printed = 0;
    foreach (TracePoint point in result.Trace.Where((_, index) => index % stride == 0))
    {
        if (printed++ >= limit) break;
        Console.WriteLine($"  {point.Time,6:F2} {point.Pose.Pos} h={point.Pose.HeadingRad / VehicleModel.DegToRad,5:F0} v={point.Pose.Speed,5:F1} steer={point.Command.SteerCmd,5:F2} target={point.Command.TargetSpeed,5:F1} s={point.Progress,6:F1} {point.Command.DebugState} [{point.Command.CapReason}]{(point.Command.EmergencyBrake ? " brake" : "")}");
    }
}

static void CheckInvariants()
{
    VehicleSpec sedan = VehicleSpec.Sedan;
    if (VehicleModel.EffectiveMaxSteerDeg(sedan, 24) != 6.5f || VehicleModel.EffectiveMaxSteerDeg(sedan, -8) != 26f)
        throw new InvalidOperationException("Steering fade invariant failed.");
    Pose2D fwd = VehicleModel.StepBicycle(0, 0, 0, 2, 1, sedan, SimPhysicsEngine.Dt);
    Pose2D reverse = VehicleModel.StepBicycle(0, 0, 0, -2, 1, sedan, SimPhysicsEngine.Dt);
    if (fwd.HeadingRad <= 0 || reverse.HeadingRad >= 0 || reverse.Pos.X >= 0)
        throw new InvalidOperationException("Signed bicycle integration invariant failed.");
    var rotated = new ObstacleBox(new Vec2(0, 0), new Vec2(6, 0.2f), MathF.PI / 4);
    var clear = new ObstacleBox(new Vec2(2, -2), new Vec2(0.8f, 0.8f), 0);
    var touching = new ObstacleBox(new Vec2(1, 1), new Vec2(0.8f, 0.8f), 0);
    if (VehicleModel.Overlaps(rotated, clear) || !VehicleModel.Overlaps(rotated, touching) ||
        VehicleModel.SignedDistance(default, rotated) >= 0)
        throw new InvalidOperationException("Rotated SAT or signed distance invariant failed.");
    var fine = new LocalFineGrid();
    fine.BeginWindow(-48, -48);
    fine.AddObstacle(rotated);
    fine.StampCell(20, 20, 2);
    fine.FinalizeClearanceField();
    if (fine.QueryFootprintClearance(default, 0, sedan, out _) > 0 || fine.PointClearance(new Vec2(7, -7)) < 7)
        throw new InvalidOperationException("Fine-grid raster invariant failed.");
    fine.BeginWindow(-28, -28);
    fine.FinalizeClearanceField();
    if (fine.CellFlags[48 * 96 + 48] != 3 || fine.RememberedMacroCells.Count != 1)
        throw new InvalidOperationException("Fine-grid persistent cell invariant failed.");

    // WorldChunkDecoder integer span invariants (1m tree -> 1 tile, 5m wreck -> 25 tiles)
    var cells1 = new Dictionary<long, WorldCellInfo>();
    WorldChunkDecoder.StampObjectBox(cells1, 300f, -75f, 0, new TerrainAttrSpec(true, false, 1f, 1f));
    if (cells1.Values.Sum(v => v.HardTiles) != 1)
        throw new InvalidOperationException("WorldChunkDecoder 1m tree tile count invariant failed.");
    var cells5 = new Dictionary<long, WorldCellInfo>();
    WorldChunkDecoder.StampObjectBox(cells5, 318f, -92f, 0, new TerrainAttrSpec(true, false, 5f, 5f));
    if (cells5.Values.Sum(v => v.HardTiles) != 25)
        throw new InvalidOperationException("WorldChunkDecoder 5m wreck tile count invariant failed.");

    // GlobalOptimalCore.ShouldAcceptReplacement backwards/worse replan guard invariant
    var active = new AutopilotRouteData(new[] { new Vec2(0, 0), new Vec2(200, 0) }, new byte[] { 3, 3 }, 20f);
    var van = VehicleSpec.ElectricVan;
    var config = new DriveConfig();
    var corridor = new LocalPath();
    fine.BeginWindow(-48, -48);
    fine.FinalizeClearanceField();
    corridor.Build(active, 0, default, van, fine, config);
    if (corridor.PointCount != 21 || corridor.IsBlocked || MathF.Abs(corridor.SamplePoint(40, out var tangent).X - 40f) > 1e-3f ||
        MathF.Abs(tangent.X - 1f) > 1e-4f || corridor.MaxCurvatureInWindow(0, 40) != 0 ||
        SpeedProfile.Evaluate(config, van, active, 0, corridor, 200).TargetSpeed != van.MaxSpeed)
        throw new InvalidOperationException("Open-road local corridor and speed invariant failed.");
    var danger = SafetyShieldResult.FromHit(0.45f, true, true);
    var limited = SpeedProfile.Evaluate(config, van, active, 0, corridor, 200, danger);
    if (!danger.Active || !danger.HitDetected || !danger.IsHard || !danger.IsHuman ||
        !limited.EmergencyBrake || MathF.Abs(limited.TargetSpeed - 1f) > 0.001f ||
        SpeedProfile.Evaluate(config, van, active, 199, corridor, 1).TargetSpeed != 0)
        throw new InvalidOperationException("Shield and arrival speed invariant failed.");
    var reverseCand = new AutopilotRouteData(new[] { new Vec2(100, 0), new Vec2(0, 0), new Vec2(200, 0) }, new byte[] { 3, 3, 3 }, 25f);
    if (GlobalOptimalCore.ShouldAcceptReplacement(active, 100f, new Vec2(100, 0), new Vec2(1, 0), reverseCand, false))
        throw new InvalidOperationException("ShouldAcceptReplacement must reject slower reverse replan when not forced.");
    if (!GlobalOptimalCore.ShouldAcceptReplacement(active, 100f, new Vec2(100, 0), new Vec2(1, 0), reverseCand, true))
        throw new InvalidOperationException("ShouldAcceptReplacement must accept when forced by block/offroute.");
    var sideThenBack = new AutopilotRouteData(new[] { new Vec2(100, 0), new Vec2(100, 4), new Vec2(82, 4), new Vec2(200, 0) }, new byte[] { 3, 3, 3, 3 }, 20f);
    if (GlobalOptimalCore.ShouldAcceptReplacement(active, 100f, new Vec2(100, 0), new Vec2(1, 0), sideThenBack, false))
        throw new InvalidOperationException("ShouldAcceptReplacement must reject side-then-U-turn replan.");
    var inflatedActive = new AutopilotRouteData(new[] { new Vec2(0, 0), new Vec2(200, 0) }, new byte[] { 3, 3 }, 100f);
    var longDetour = new AutopilotRouteData(new[] { new Vec2(100, 0), new Vec2(150, 60), new Vec2(200, 0) }, new byte[] { 3, 3, 3 }, 28f);
    if (GlobalOptimalCore.ShouldAcceptReplacement(inflatedActive, 100f, new Vec2(100, 0), new Vec2(1, 0), longDetour, false))
        throw new InvalidOperationException("ShouldAcceptReplacement must reject unforced long detour despite inflated remaining time.");

    // Thin linear wall (2.0x0.2 electric fence) and sub-cell blind-strip highway fence detection invariants
    var efCells = new Dictionary<long, WorldCellInfo>();
    WorldChunkDecoder.StampObjectBox(efCells, 20f, 12f, 0, new TerrainAttrSpec(true, false, 2.0f, 0.2f));
    if (!efCells.Values.Any(v => (v.WallFlags & 0x01) != 0 || (v.EdgeBits & 0x0C) != 0))
        throw new InvalidOperationException("WorldChunkDecoder 2m solid fence linear wall invariant failed.");

    var fenceObs = new List<WorldObstacle>();
    // Place continuous 0.2m RoadFence along y = 11.66 (spans 11.56..11.76, squarely inside former 11.55..11.72 blind strip)
    for (float fx = 8.5f; fx <= 43.5f; fx += 1.0f)
        fenceObs.Add(new WorldObstacle(new ObstacleBox(new Vec2(fx, 11.66f), new Vec2(1.0f, 0.2f), 0f, false), "prop", 410));
    byte[] fenceRoad = new byte[128 * 64];
    byte[] fenceStreet = new byte[128 * 64];
    for (int y = 12; y <= 24; y++)
    for (int x = 0; x < 128; x++)
        fenceRoad[y * 128 + x] = 3;
    var fenceMap = new WorldMap(0, 0, 128, 64, fenceRoad, fenceStreet, fenceObs.ToArray(),
        Array.Empty<Vec2[]>(), Array.Empty<MapChunk>());
    var fenceLive = new SimLivePhysicsView(fenceMap, fullVisibility: false);
    fenceLive.Refresh(new Vec2(20f, 6f), new Vec2(80f, 18f), new Vec2(1f, 0f), false, null);
    if (!fenceLive.IsEdgeBlockedWorld(20f, 10f, 0, 1) && !fenceLive.IsHardBlockedWorld(20f, 10f))
        throw new InvalidOperationException("LivePhysicsScanner blind-strip highway fence detection invariant failed.");
    SimGlobalAdapter.GetAssets(fenceMap, false, out var fenceGrid, out _);
    var fencePlan = GlobalOptimalCore.Plan(fenceGrid, new Vec2(20f, 6f), new Vec2(80f, 18f), new GlobalPlanConfig(), fenceLive);
    if (fencePlan?.Route == null || fencePlan.Route.Points.Count < 2)
        throw new InvalidOperationException("Fenced highway entry plan invariant failed.");
    for (int pi = 0; pi < fencePlan.Route.Points.Count; pi++)
    {
        Vec2 pt = fencePlan.Route.Points[pi];
        if (pt.X >= 10f && pt.X <= 42f && MathF.Abs(pt.Y - 11.66f) < 0.8f)
            throw new InvalidOperationException($"Fenced highway entry route crossed fence at {pt} instead of using opening.");
    }

    // Open gate decoder invariant (oid=361 FortressGate & oid=626 BlastDoor, including field 28 before field 1)
    if (!WorldChunkDecoder.IsOpenGateObject(361, true, false) ||
        !WorldChunkDecoder.IsOpenGateObject(361, false, true) ||
        WorldChunkDecoder.IsOpenGateObject(361, false, false) ||
        !WorldChunkDecoder.IsOpenGateObject(626, true, false) ||
        WorldChunkDecoder.IsOpenGateObject(626, false, true))
        throw new InvalidOperationException("WorldChunkDecoder.IsOpenGateObject invariant failed.");

    // Synthetic protobuf chunk (cx=9, cy=1) with field 28 properties[1]='1' BEFORE field 1 oid=361
    static byte[] BuildSingleObjChunk(int cx, int cy, int oid, string prop1)
    {
        using var objMs = new MemoryStream();
        // f28[0] = "" (tag 0xE2 0x01, len 0)
        objMs.Write(new byte[] { 0xE2, 0x01, 0x00 });
        // f28[1] = prop1
        byte[] p1Bytes = System.Text.Encoding.UTF8.GetBytes(prop1);
        objMs.Write(new byte[] { 0xE2, 0x01, (byte)p1Bytes.Length });
        objMs.Write(p1Bytes);
        // f1 = oid (varint), f3 = hp=1000000f (fixed32)
        objMs.WriteByte(0x08);
        int v = oid;
        while (v >= 0x80) { objMs.WriteByte((byte)((v & 0x7F) | 0x80)); v >>= 7; }
        objMs.WriteByte((byte)v);
        objMs.WriteByte(0x1D);
        objMs.Write(BitConverter.GetBytes(1000000f));
        byte[] objBytes = objMs.ToArray();

        using var ms = new MemoryStream();
        ms.Write(new byte[] { 0x08, (byte)cx, 0x10, (byte)cy }); // cx, cy
        ms.Write(new byte[] { 0x52, (byte)objBytes.Length });    // fn=10 wire=2
        ms.Write(objBytes);
        return ms.ToArray();
    }
    var gateAttrs = new Dictionary<int, TerrainAttrSpec>
    {
        [361] = new TerrainAttrSpec(true, false, 8f, 4f),
        [626] = new TerrainAttrSpec(true, false, 8f, 2f)
    };
    if (!WorldChunkDecoder.ParseChunkProtobuf(BuildSingleObjChunk(9, 1, 361, "1"), gateAttrs, out _, out _, out var open361Cells, true, false) ||
        open361Cells.Values.Any(c => c.HardMask != 0 || (c.WallFlags & 0x01) != 0))
        throw new InvalidOperationException("Open oid=361 (properties[1]='1') must not stamp hard tiles.");
    if (!WorldChunkDecoder.ParseChunkProtobuf(BuildSingleObjChunk(9, 1, 361, "0"), gateAttrs, out _, out _, out var closed361Cells, true, false) ||
        !closed361Cells.Values.Any(c => c.HardMask != 0))
        throw new InvalidOperationException("Closed oid=361 must still stamp hard tiles.");
    if (!WorldChunkDecoder.ParseChunkProtobuf(BuildSingleObjChunk(9, 1, 361, "0"), gateAttrs, out _, out _, out var prog361Cells, true, true) ||
        prog361Cells.Values.Any(c => c.HardMask != 0 || (c.WallFlags & 0x01) != 0))
        throw new InvalidOperationException("Area 61 oid=361 with facilityGateOpened=true must not stamp hard tiles.");
    if (!WorldChunkDecoder.ParseChunkProtobuf(BuildSingleObjChunk(1, 1, 626, "1"), gateAttrs, out _, out _, out var open626Cells, true, false) ||
        open626Cells.Values.Any(c => c.HardMask != 0 || (c.WallFlags & 0x01) != 0))
        throw new InvalidOperationException("Open oid=626 blast door must not stamp hard tiles.");

    // Sealed solid compound on a large map: must snap cleanly outside in Pass 1 (<50ms, zero timeout, zero wall crossing)
    const int swW = 240, swH = 240; // 960m x 960m grid (57,600 cells)
    int swN = swW * swH;
    float[] swBase = new float[swN];
    Array.Fill(swBase, 4.0f);
    byte[] swTier = new byte[swN];
    byte[] swStreet = new byte[swN];
    byte[] swObs = new byte[swN];
    for (int x = 10; x < 230; x++)
    for (int y = 118; y <= 122; y++)
    {
        swBase[y * swW + x] = 1.0f;
        swTier[y * swW + x] = 3;
    }
    int[] swComp = GlobalPlanGrid.ComputeConnectedComponents(swW, swH, swBase);
    var swGrid = new GlobalPlanGrid(swW, swH, 2f, 2f, swBase, swTier, swStreet, swComp, swObs,
        GlobalPlanGrid.BuildHardDistanceField(swW, swH, swBase),
        GlobalPlanGrid.BuildRoadDistanceField(swW, swH, swBase, swTier, swStreet));
    // Build a 40m x 40m solid concrete fortress around (800, 480) in WorldKnowledgeSnapshot (x=780..820, y=460..500)
    var sealedCells = new Dictionary<long, WorldCellInfo>(512);
    for (int wx = 780; wx <= 820; wx++)
    {
        for (int t = 0; t < 3; t++)
        {
            WorldChunkDecoder.AddHardStructuralTile(sealedCells, wx, 460 + t);
            WorldChunkDecoder.AddHardStructuralTile(sealedCells, wx, 498 + t);
        }
    }
    for (int wy = 460; wy <= 500; wy++)
    {
        for (int t = 0; t < 3; t++)
        {
            WorldChunkDecoder.AddHardStructuralTile(sealedCells, 780 + t, wy);
            WorldChunkDecoder.AddHardStructuralTile(sealedCells, 818 + t, wy);
        }
    }
    var sealedSnap = new WorldKnowledgeSnapshot(sealedCells, new HashSet<long> { WorldChunkDecoder.PackCellKey(8, 5) }, 1);
    var sealedRes = GlobalOptimalCore.Plan(swGrid, new Vec2(80f, 480f), new Vec2(800f, 480f), new GlobalPlanConfig(), null, sealedSnap);
    if (sealedRes?.Route == null || sealedRes.TimedOut || sealedRes.UsedPass2 || !sealedRes.IsPartial || sealedRes.Expanded > 15000)
        throw new InvalidOperationException($"Sealed solid compound invariant failed: timedOut={sealedRes?.TimedOut} pass2={sealedRes?.UsedPass2} partial={sealedRes?.IsPartial} exp={sealedRes?.Expanded} ms={sealedRes?.ElapsedMs:F1}.");
    for (int pi = 0; pi < sealedRes.Route.Points.Count; pi++)
    {
        Vec2 pt = sealedRes.Route.Points[pi];
        if (pt.X > 780.5f && pt.X < 819.5f && pt.Y > 460.5f && pt.Y < 499.5f)
            throw new InvalidOperationException($"Sealed solid compound route illegally penetrated fortress wall at {pt}.");
    }

    // Corner-cutting invariant (P1 repro): 4m grid [0..24]x[0..24], start=(3.70, 3.95) in (0,0), goal=(6, 6) in (1,1),
    // NW cell (0,1) [0..4, 4..8] is solid hard; constructed polyline must NEVER enter (0,1) on any continuous segment.
    const int ccW = 6, ccH = 6;
    float[] ccBase = new float[ccW * ccH];
    Array.Fill(ccBase, 1.0f);
    ccBase[1 * ccW + 0] = float.PositiveInfinity; // cell (0, 1) hard
    byte[] ccTier = new byte[ccW * ccH];
    Array.Fill(ccTier, (byte)2);
    byte[] ccStreet = new byte[ccW * ccH];
    byte[] ccObs = new byte[ccW * ccH];
    int[] ccComp = GlobalPlanGrid.ComputeConnectedComponents(ccW, ccH, ccBase);
    var ccGrid = new GlobalPlanGrid(ccW, ccH, 2f, 2f, ccBase, ccTier, ccStreet, ccComp, ccObs,
        GlobalPlanGrid.BuildHardDistanceField(ccW, ccH, ccBase),
        GlobalPlanGrid.BuildRoadDistanceField(ccW, ccH, ccBase, ccTier, ccStreet));
    var ccRes = GlobalOptimalCore.Plan(ccGrid, new Vec2(3.70f, 3.95f), new Vec2(6.0f, 6.0f), new GlobalPlanConfig());
    if (ccRes?.Route == null || ccRes.Route.Points.Count < 2)
        throw new InvalidOperationException("Corner-cut invariant failed to produce route.");
    for (int pi = 0; pi + 1 < ccRes.Route.Points.Count; pi++)
    {
        Vec2 a = ccRes.Route.Points[pi];
        Vec2 b = ccRes.Route.Points[pi + 1];
        for (int s = 0; s <= 40; s++)
        {
            Vec2 q = Vec2.Lerp(a, b, s / 40f);
            if (q.X > 0.01f && q.X < 3.99f && q.Y > 4.01f && q.Y < 7.99f)
                throw new InvalidOperationException($"Route segment {a}->{b} cut through hard corner cell (0,1) at {q}.");
        }
    }

    // Thin hard-seam boundary invariant for AR GlobalAheadPoints segment check
    var seamCells = new Dictionary<long, WorldCellInfo>(8);
    for (int wy = 0; wy < 8; wy++)
        WorldChunkDecoder.AddHardStructuralTile(seamCells, 4, wy); // thin 1m hard wall at x=4..5 on east edge of cell (0,0)
    var seamSnap = new WorldKnowledgeSnapshot(seamCells, new HashSet<long> { WorldChunkDecoder.PackCellKey(0, 0) }, 1);
    if (!GlobalOptimalCore.IsWorldHardSegmentBlocked(new Vec2(3.2f, 2.0f), new Vec2(5.6f, 2.0f), seamSnap, ccGrid))
        throw new InvalidOperationException("IsWorldHardSegmentBlocked failed to catch hard seam wall between (3.2,2) and (5.6,2).");
}
