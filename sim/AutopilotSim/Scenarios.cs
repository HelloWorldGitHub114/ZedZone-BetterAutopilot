using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot.Sim;

internal sealed record ManualOverrideEvent(float AtTimeSec, Pose2D TargetPose);

internal sealed record Scenario(string Name, WorldMap Map, Pose2D Start, Vec2 Goal, VehicleSpec Spec,
    bool Real = false, bool ObstructedGoal = false, float MinAvgSpeed = 0, float MaxJitter = float.PositiveInfinity,
    bool RequiresMultiGear = false, bool ExpectBreakable = false, Vec2? InitialRouteStart = null,
    DynamicActor[] Actors = null, int MaxReplans = 6,
    float MaxTime = float.PositiveInfinity, float MinPeakSpeed = 0,
    ManualOverrideEvent ManualOverride = null);

internal static class Scenarios
{
    private static VehicleSpec Sedan => VehicleSpec.Sedan;
    private static VehicleSpec CamperVan => VehicleSpec.CamperVan;
    private static VehicleSpec Truck => VehicleSpec.Truck;
    private static Vec2 V(float x, float y) => new(x, y);
    private static Pose2D P(float x, float y, float angle = 0) => new(V(x, y), angle * VehicleModel.DegToRad);

    public static IEnumerable<Scenario> LabScenarios(WorldMap map, string shapesJsonPath)
    {
        var overlays = SaveFixtureLoader.LoadLabMapOverlay(map, shapesJsonPath);
        WorldMap Overlay(string id) => overlays.TryGetValue(id, out var loaded) ? loaded : map;
        VehicleSpec van = VehicleSpec.ElectricVan;
        yield return new("lab_t1_straight_stop", Overlay("t1_straight_stop"), P(-71.5f, -293.5f, 2.9f),
            V(46.5f, -287.5f), van, Real: true, MinAvgSpeed: 7.5f, MinPeakSpeed: 10.85f);
        yield return new("lab_t2_fenced_corner", Overlay("t2_fenced_corner"), P(-50f, 97f, 180f),
            V(-101f, 68f), van, Real: true);
        yield return new("lab_t3_wall_gate_town", Overlay("t3_wall_gate_town"), P(-95f, -35f, -90f),
            V(-132f, -75f), van, Real: true, MaxTime: 23f);
        yield return new("lab_t4_chunk_boundary", Overlay("t4_chunk_boundary"), P(47.5f, 194.5f, -90f),
            V(-30f, 100f), van, Real: true);
    }

    public static IEnumerable<Scenario> Synthetic()
    {
        var highway = new SyntheticMap(-32, -44, 496, 124);
        var arc = new List<Vec2> { V(-15, 0), V(85, 0) };
        for (int x = 95; x <= 335; x += 10)
            arc.Add(V(x, 18f * (1f - MathF.Cos(MathF.PI * (x - 85) / 250)) * 0.5f));
        arc.Add(V(447, 18));
        highway.Road(3, 15, arc.ToArray());
        yield return new("syn_highway_cruise", highway.Build(), P(0, 0), V(420, 18), Sedan,
            MinAvgSpeed: 14.5f, MaxJitter: 0.04f);

        var corner = new SyntheticMap(-28, -32, 172, 172).Road(3, 12, V(-18, 0), V(92, 0))
            .Road(4, 12, V(77, 0), V(100, 0), V(100, 109));
        corner.Fence(V(55, 5.8f), V(94.2f, 5.8f), true).Fence(V(94.2f, 5.8f), V(94.2f, 73), true)
            .Fence(V(55, -5.8f), V(105.8f, -5.8f), true).Fence(V(105.8f, -5.8f), V(105.8f, 73), true);
        yield return new("syn_90deg_fenced_corner", corner.Build(), P(0, 0), V(100, 103), Sedan);

        var gate = new SyntheticMap(-28, -52, 160, 128)
            .Road(4, 10, V(-15, -9), V(19, -9), V(48, 0), V(83, 0), V(83, 21));
        gate.Fence(V(48, -32), V(48, -1.6f)).Fence(V(48, 1.6f), V(48, 35))
            .Fence(V(48, -32), V(100, -32)).Fence(V(48, 35), V(100, 35)).Fence(V(100, -32), V(100, 35));
        yield return new("syn_narrow_gate_3m2", gate.Build(), P(0, -9), V(83, 20), Sedan);

        var slalom = new SyntheticMap(-36, -44, 264, 96);
        var dirtTrack = new List<Vec2> { V(-18, 0), V(8, 0) };
        for (int tree = 0; tree < 12; tree++)
        {
            float side = tree % 2 == 0 ? 1 : -1;
            float x = 27 + 13.5f * tree;
            dirtTrack.Add(V(x, -2.65f * side));
            slalom.Box(x, 0.95f * side, 2.45f, 2.75f, "tree", 13 * tree);
        }
        dirtTrack.Add(V(205, 0));
        slalom.Road(1, 5f, dirtTrack.ToArray());
        yield return new("syn_tree_slalom", slalom.Build(), P(0, 0), V(193, 0), Sedan);

        var alley = new SyntheticMap(-120, -44, 176, 88).Road(4, 11, V(-104, 0), V(4.8f, 0));
        alley.Fence(V(-34, -5.65f), V(4.8f, -5.65f)).Fence(V(-34, 5.65f), V(4.8f, 5.65f))
            .Fence(V(4.8f, -5.65f), V(4.8f, 5.65f));
        yield return new("syn_culdesac_3pt_turn", alley.Build(), P(0, 0), V(-90, 0), Sedan, RequiresMultiGear: true);

        var barricade = new SyntheticMap(-28, -56, 304, 132)
            .Road(3, 12, V(-10, 0), V(252, 0))
            .Road(2, 10, V(74, 0), V(104, 17), V(148, 17), V(178, 0));
        barricade.Box(124, 1.9f, 4.8f, 2.5f, "wreck", 28)
            .Fence(V(126, -11), V(126, 9)).Fence(V(123, -10), V(138, -10));
        yield return new("syn_fog_surprise_barricade", barricade.Build(), P(0, 0), V(235, 0), Sedan);

        var parked = new SyntheticMap(-28, -52, 208, 104).Road(4, 10, V(-15, 0), V(163, 0));
        parked.Fence(V(15, -5.15f), V(136, -5.15f)).Fence(V(15, 5.15f), V(136, 5.15f))
            .Box(54, -1.2f, 5.6f, 2.7f, "vehicle", 17).Box(65.5f, 1.2f, 5.4f, 2.6f, "vehicle", -13);
        yield return new("syn_parked_car_lane_block", parked.Build(), P(0, 0), V(149, 0), Sedan);

        var woods = new SyntheticMap(-52, -44, 344, 152).Road(3, 14, V(-32, 0), V(270, 0));
        for (int row = 0; row < 6; row++)
        for (int col = 0; col < 10; col++)
        {
            float x = col * 9 - 27 + (row * 7 + col * 3) % 5;
            float y = row * 7 + 10 + (row * 3 + col * 7) % 4;
            if (Vec2.Distance(V(x, y), V(0, 45)) > 4.9f) woods.Box(x, y, 1.8f, 2.7f, "tree", 11 * col);
        }
        yield return new("syn_offroad_to_highway", woods.Build(), P(0, 45, -45), V(253, 0), Sedan);

        var truck = new SyntheticMap(-36, -40, 176, 168)
            .Road(4, 15.5f, V(-18, 0), V(88, 0), V(88, 100), V(97, 111));
        truck.Fence(V(45, 7.75f), V(80.25f, 7.75f), true).Fence(V(80.25f, 7.75f), V(80.25f, 75), true)
            .Fence(V(45, -7.75f), V(95.75f, -7.75f), true).Fence(V(95.75f, -7.75f), V(95.75f, 75), true)
            .Box(95, 104, 5, 2, "vehicle", 42);
        yield return new("syn_heavy_truck_corner", truck.Build(), P(0, 0), V(91, 107), VehicleSpec.Truck);

        var compound = new SyntheticMap(-44, -32, 120, 216).Road(4, 12, V(0, -1), V(5, 0), V(5, 163));
        compound.Fence(V(-11, -9), V(11, -9)).Fence(V(-11, -9), V(-11, 9)).Fence(V(11, -9), V(11, 9))
            .Fence(V(-11, 9), V(2.9f, 9)).Fence(V(7.1f, 9), V(11, 9));
        yield return new("syn_tight_compound_exit", compound.Build(), P(-7.5f, -5.25f, -34), V(5, 149), Sedan);

        var chicane = new SyntheticMap(-28, -44, 196, 92).Road(4, 12, V(-16, 0), V(148, 0));
        chicane.Fence(V(21, -6.15f), V(122, -6.15f)).Fence(V(21, 6.15f), V(122, 6.15f))
            .Fence(V(56, -6.1f), V(56, 0.9f)).Fence(V(69, 6.1f), V(69, -0.9f))
            .Box(52, -0.8f, 0.65f, 0.65f, "prop", hard: false)
            .Box(73, 1.3f, 0.65f, 0.65f, "prop", hard: false);
        yield return new("syn_double_chicane", chicane.Build(), P(0, 0), V(139, 0), Sedan);

        var blocked = new SyntheticMap(-28, -36, 180, 108)
            .Road(4, 12, V(-16, 0), V(106, 0), V(129, 0)).Road(4, 9, V(82, 0), V(82, 27));
        blocked.Box(104, 20, 22, 19, "building", 0)
            .Fence(V(90, 6), V(117, 6)).Fence(V(117, 6), V(117, 35)).Fence(V(117, 35), V(90, 35))
            .Fence(V(90, 35), V(90, 22)).Fence(V(90, 18), V(90, 6));
        yield return new("syn_goal_inside_wall", blocked.Build(), P(0, 0), V(102, 16), Sedan, ObstructedGoal: true);

        var contactTree = new SyntheticMap(-25, -24, 96, 48)
            .Road(3, 12, V(-25, 0), V(65, 0))
            .Box(2.90f, 0f, 1.2f, 1.2f, "tree", 0, hard: true);
        yield return new("syn_contact_escape_tree", contactTree.Build(), P(0, 0), V(50, 0), Sedan);

        var trappedFence = new SyntheticMap(-20, -24, 96, 48)
            .Road(3, 12, V(-15, 0), V(70, 0))
            .Fence(V(-4, -4), V(4, -4), hard: false)
            .Fence(V(4, -4), V(4, 4), hard: false)
            .Fence(V(4, 4), V(-4, 4), hard: false)
            .Fence(V(-4, 4), V(-4, -4), hard: false);
        yield return new("syn_trapped_in_wooden_fence", trappedFence.Build(), P(0, 0), V(55, 0), Sedan, ExpectBreakable: true);

        var wrongWay = new SyntheticMap(-48, -24, 148, 48)
            .Road(3, 12, V(-40, 0), V(90, 0))
            .Fence(V(-35, 6.2f), V(85, 6.2f))
            .Fence(V(-35, -6.2f), V(85, -6.2f));
        yield return new("syn_wrong_way_moving_replan", wrongWay.Build(), new Pose2D(V(0, 0), MathF.PI, 6.0f),
            V(65, 0), Sedan, RequiresMultiGear: true);

        var parallel = new SyntheticMap(-48, -28, 148, 64)
            .Road(4, 10, V(-40, -10), V(85, -10))
            .Road(4, 10, V(-40, 16), V(85, 16))
            .Road(4, 10, V(40, -14), V(40, 20))
            .Box(-5, 3, 28, 12, "building")
            .Box(24, 3, 18, 12, "building");
        yield return new("syn_parallel_street_offroute", parallel.Build(), new Pose2D(V(0, -10), MathF.PI, 4.5f),
            V(70, 16), Sedan, InitialRouteStart: V(0, 16));

        var npcCross = new SyntheticMap(-32, -24, 128, 48)
            .Road(4, 10, V(-30, 0), V(85, 0));
        yield return new("syn_moving_human_npc_crossing", npcCross.Build(), P(0, 0), V(70, 0), Sedan,
            Actors: new[] { new DynamicActor(V(22, -6), V(22, 6), 1.4f, 0.45f, IsHuman: true) });

        // 密林高速穿行：220m 野外松树林（真实 ~1.0m 树干错落排布），验证宽走廊高速顺滑穿林且不乱重算
        var denseForest = new SyntheticMap(-32, -56, 288, 112);
        var forestRng = new Random(20261129);
        for (int gx = 16; gx <= 212; gx += 9)
        for (int gy = -42; gy <= 42; gy += 9)
        {
            float tx = gx + (float)(forestRng.NextDouble() * 5.2 - 2.6);
            float ty = gy + (float)(forestRng.NextDouble() * 5.2 - 2.6);
            if (Vec2.Distance(V(tx, ty), V(0, 0)) < 7.0f || Vec2.Distance(V(tx, ty), V(220, 0)) < 7.0f) continue;
            denseForest.Box(tx, ty, 1.05f, 1.05f, "tree", (float)(forestRng.NextDouble() * 90.0));
        }
        yield return new("syn_dense_forest_sprint", denseForest.Build(), P(0, 0), V(220, 0), VehicleSpec.ElectricVan,
            MinAvgSpeed: 6.5f, MaxReplans: 1);

        // 密林末段遇树丛（复现主地图末段 130m 场景）：直线上两处横向树丛阻挡、远方有诱饵公路，验证局部轻绕而不 200m 大掉头
        var forestApproach = new SyntheticMap(-140, -120, 320, 220)
            .Road(3, 12, V(-120, -90), V(160, -90));
        var appRng = new Random(20261130);
        for (int gx = -24; gx <= 156; gx += 10)
        for (int gy = -60; gy <= 76; gy += 10)
        {
            float tx = gx + (float)(appRng.NextDouble() * 4.4 - 2.2);
            float ty = gy + (float)(appRng.NextDouble() * 4.4 - 2.2);
            if (Vec2.Distance(V(tx, ty), V(0, 0)) < 7.5f || Vec2.Distance(V(tx, ty), V(130, 20)) < 7.5f) continue;
            forestApproach.Box(tx, ty, 1.05f, 1.05f, "tree", (float)(appRng.NextDouble() * 90.0));
        }
        // 在车前 38m 与 78m 处额外布置横向 3 棵树丛制造典型阻挡
        forestApproach.Box(38, 4.0f, 1.15f, 1.15f, "tree", 12)
            .Box(38, 6.2f, 1.15f, 1.15f, "tree", 27)
            .Box(38, 8.4f, 1.15f, 1.15f, "tree", 44)
            .Box(78, 10.2f, 1.15f, 1.15f, "tree", 19)
            .Box(78, 12.4f, 1.15f, 1.15f, "tree", 33)
            .Box(78, 14.6f, 1.15f, 1.15f, "tree", 51);
        yield return new("syn_forest_final_approach", forestApproach.Build(), P(0, 0, 8), V(130, 20), VehicleSpec.ElectricVan,
            MaxReplans: 2, MaxTime: 28f);

        // 急发卡弯+湖岸背向脱困（复现 testbig tb3 在 (531.5, 8.5) 的发卡弯外侧水岸场景）：
        // 车辆背向路线停在急弯死角处，验证 Mini-MPC 不冲出路面且 FindManeuver 在有限预算内稳定完成部分/三点掉头脱困
        var hairpinEscape = new SyntheticMap(-48, -40, 112, 96)
            .Road(3, 10, V(10, 40), V(0, 4))
            .Road(3, 10, V(0, 4), V(-34, 34))
            .Fence(V(-14, -8), V(18, -8))
            .Fence(V(14, -8), V(14, 24))
            .Box(-2, 12, 1.4f, 1.4f, "tree", 15)
            .Box(5, 6, 1.4f, 1.4f, "tree", 30);
        yield return new("syn_hairpin_deadend_escape", hairpinEscape.Build(), P(8, -2, -91), V(-30, 30), VehicleSpec.ElectricVan,
            MaxReplans: 2, MaxTime: 35f);

        // 45° 斜向满围栏公路上路（复现联机二岛“遇到满围栏公路上不了路就原地反复重算抽风”）：
        // 公路两侧架设连续斜向护栏，仅东南侧留 14m 入口缺口，验证 1m->4m 精确碰撞降采样无斜向盲区且顺利沿护栏外侧找口上路
        var diagFence = new SyntheticMap(-48, -48, 256, 256)
            .Road(3, 12, V(-20, -20), V(180, 180));
        // 45° 法向量为 (-0.7071, 0.7071)，两侧护栏偏移 ±6.6m -> (±4.67, ∓4.67)
        float nOff = 6.6f * 0.70710678f;
        // 西北侧连续护栏
        diagFence.Fence(V(-10 - nOff, -10 + nOff), V(170 - nOff, 170 + nOff), segmented: true, hard: false);
        // 东南侧护栏：(-10..43) 段 + (57..170) 段，在 (43..57) 留出 19.8m 沿路宽口
        diagFence.Fence(V(-10 + nOff, -10 - nOff), V(43 + nOff, 43 - nOff), segmented: true, hard: false)
            .Fence(V(57 + nOff, 57 - nOff), V(170 + nOff, 170 - nOff), segmented: true, hard: false);
        yield return new("syn_mp_diagonal_fenced_road", diagFence.Build(), P(26, 2, 45), V(160, 160), VehicleSpec.ElectricVan,
            MaxReplans: 2, MaxTime: 40f);

        // 已探索开阔平地遇大房子 + 远距前瞻雷达提前平滑变线（复现联机二岛“遇大房子不走空近路反绕大远路，且开到脸上才急停重算”）：
        // 起点到终点直线 360m，北侧外圈公路环线 ~1200m；中段 cx=2 区块在行进至 72m 时加载并显露 26x22m 大房子，
        // 验证 24–70m 前瞻雷达巡航中无感后台重算并走开阔近路绕房，绝不急停也绝不绕 1200m 公路远路
        var houseShortcut = new SyntheticMap(-64, -128, 512, 560)
            .Road(3, 12, V(-24, 0), V(-24, 392), V(384, 392), V(384, 0))
            .Box(180, 0, 26, 22, "wall", 0, hard: true);
        for (int cx = 0; cx <= 4; cx++)
        {
            if (cx == 2) continue; // 中段房屋所在列初始未探索，车辆接近时动态解锁并触发前瞻雷达
            for (int cy = -1; cy <= 4; cy++)
                houseShortcut.ExploredChunk(cx, cy);
        }
        yield return new("syn_mp_house_open_shortcut", houseShortcut.Build(), P(0, 0, 0), V(360, 0), VehicleSpec.ElectricVan,
            MaxReplans: 2, MaxTime: 55f);

        // 巡航中玩家手动 WASD 接管偏航后的导航式自动重算：
        // 车辆沿南大道驶向东侧路口，t=4.0s 被手动接管偏离至隔楼平行的北大道 (55, 26)，验证无停顿无缝重规划直达终点
        var manualMap = new SyntheticMap(-40, -32, 300, 96)
            .Road(4, 10, V(-24, 0), V(230, 0))
            .Road(4, 10, V(-24, 26), V(230, 26))
            .Road(4, 10, V(120, -6), V(120, 32))
            .Road(4, 10, V(200, -6), V(200, 32))
            .Box(64, 13, 88, 10, "building")
            .Box(160, 13, 56, 10, "building");
        yield return new("syn_mp_manual_override_reroute", manualMap.Build(), P(0, 0, 0), V(215, 26), Sedan,
            MaxReplans: 2, MaxTime: 30f,
            ManualOverride: new ManualOverrideEvent(4.0f, new Pose2D(V(55, 26), 0f, 6.0f)));

        // 相邻双路防乱跳（复现两条贴近的平行公路间被吸偏或横穿绿化带卡死）：
        // 南侧二级路 (y=0) 与北侧主干道 (y=18) 仅隔 6m 树带，验证沿当前畅通公路稳定直行不横穿隔离带换道
        var closeParallel = new SyntheticMap(-32, -32, 320, 96)
            .Road(2, 10, V(-16, 0), V(260, 0))
            .Road(3, 12, V(-16, 18), V(260, 18));
        for (int tx = 18; tx <= 230; tx += 7)
            closeParallel.Box(tx, 9.0f, 1.3f, 1.3f, "tree", (tx * 17) % 90);
        yield return new("syn_close_parallel_roads_no_hop", closeParallel.Build(), P(0, 0, 0), V(240, 0), VehicleSpec.ElectricVan,
            MinAvgSpeed: 10.0f, MaxReplans: 0, MaxTime: 26f);

        // 公路双车残骸占满路面 -> 局部走廊自动借路肩绕行不停死：
        // 8m 宽公路中心横停两辆残骸封死 ±4.2m 内侧车道，北侧路肩空旷，验证不急停不重算丝滑借路肩绕过并回归路面
        var wreckShoulder = new SyntheticMap(-32, -32, 260, 80)
            .Road(3, 10, V(-16, 0), V(200, 0))
            .Box(92, -1.6f, 4.6f, 2.0f, "wreck", 18)
            .Box(94, 1.9f, 4.6f, 2.0f, "wreck", -12);
        yield return new("syn_wreck_pileup_shoulder_bypass", wreckShoulder.Build(), P(0, 0, 0), V(180, 0), VehicleSpec.ElectricVan,
            MinAvgSpeed: 8.0f, MaxReplans: 1, MaxTime: 26f);

        // 迷雾中公路被残骸堆+路边密树全截面堵死 -> 前瞻雷达提前不减速后台重算绕行：
        // 南公路 (y=0) 在 x=136 处由残骸+路边树彻底封死 [-9..+9]m 全截面，北侧留有连通平行支路 (y=36)
        var wreckRadar = new SyntheticMap(-32, -40, 340, 120)
            .Road(3, 10, V(-16, 0), V(270, 0))
            .Road(2, 10, V(40, 0), V(40, 36), V(220, 36), V(220, 0))
            .Road(2, 10, V(92, 0), V(92, 36))
            .Box(136, -3.2f, 4.8f, 2.2f, "wreck", 10)
            .Box(136, 0.2f, 4.8f, 2.2f, "wreck", -8)
            .Box(136, 3.6f, 4.8f, 2.2f, "wreck", 15)
            .Box(136, -6.5f, 2.0f, 2.0f, "tree", 20)
            .Box(136, 6.8f, 2.0f, 2.0f, "tree", 35);
        yield return new("syn_wreck_choke_radar_reroute", wreckRadar.Build(), P(0, 0, 0), V(250, 0), VehicleSpec.ElectricVan,
            MinAvgSpeed: 7.0f, MaxReplans: 2, MaxTime: 45f);
    }

    private readonly record struct RealRoute(string Name, Vec2 Start, Vec2 End, string Surface,
        Vec2? StartDirection = null, float MinAvgSpeed = 0, VehicleSpec? Spec = null);

    public static IEnumerable<Scenario> Real(WorldMap map)
    {
        RealRoute[] routes =
        {
            new("real_town_west_avenue", V(-136, 4), V(-98, 42), "street"),
            new("real_town_center_cross", V(-43, 7), V(39, -14), "street"),
            new("real_town_east_avenue", V(55, 26), V(126, 24), "street"),
            new("real_town_east_to_center", V(117, -30), V(18, 21), "street"),
            new("real_highway_west_fences", V(-365, -57), V(-326, -101), "road"),
            new("real_highway_south_bend", V(-151, -159), V(-111, -277), "road"),
            new("real_highway_south_east_curve", V(-102, -286), V(44, -285), "road"),
            new("real_west_forest_road", V(-600, 63), V(-481, 44), "road"),
            new("real_military_minus1_minus1", V(-118, -71), V(-81, -106), "street"),
            new("real_compound_minus4_0_exit", V(-377, 22), V(-347, -76), "street", V(0, -1)),
            new("real_hospital_minus5_1", V(-475, 78), V(-408, 125), "street"),
            new("real_facility_minus3_minus2", V(-290, -157), V(-258, -195), "street"),
            new("real_gas_station_approach", V(-637, 96), V(-670, 127), "road"),
            new("real_cross_town_west_east", V(-422, -89), V(34, -83), "street"),
            new("real_cross_town_east_west", V(124, 10), V(-326, -38), "street"),
            new("real_compound_safe_parking", V(-128, -94), V(-104, -84), "building"),
            new("real_user_highway_82_minus200", V(45, -242), V(102, -135), "road", MinAvgSpeed: 5.5f),
            new("real_user_long_haul_west_to_east", V(-476, 52), V(101, -137), "street"),
            new("real_user_1539_van_east_route", V(136, -96), V(489, 168), "field", Spec: CamperVan),
            new("real_explored_to_unexplored_east", V(488, 16), V(538, 220), "road", Spec: CamperVan)
        };
        WorldMap.ObstacleQuery query = map.NewQuery();
        foreach (RealRoute route in routes)
        {
            VehicleSpec spec = route.Spec ?? Sedan;
            Vec2 hintDirection = route.StartDirection ?? (route.End - route.Start).Normalized;
            Pose2D start = Place(map, query, route.Start, hintDirection, route.Surface == "road", spec);
            bool blocked = route.Surface == "building";
            Vec2 goal = blocked ? BuildingNear(map, route.End) :
                route.Surface == "field" ? route.End :
                Place(map, query, route.End, (route.End - route.Start).Normalized, route.Surface == "road", spec).Pos;
            yield return new Scenario(route.Name, map, start, goal, spec, Real: true, ObstructedGoal: blocked,
                MinAvgSpeed: route.MinAvgSpeed);
        }

        yield return new Scenario(
            "real_user_1750_full_west_route",
            map,
            Place(map, query, new(115, -142), new(-1, 0), false, CamperVan),
            new Vec2(-674.2f, 123.4f),
            CamperVan,
            Real: true);
        yield return new Scenario(
            "real_user_1750_checkpoint_approach",
            map,
            Place(map, query, new(-190, -156), new(0, 1), true, CamperVan),
            Place(map, query, new(-420, -20), new(-1, 0), true, CamperVan).Pos,
            CamperVan,
            Real: true);
        yield return new Scenario(
            "real_user_checkpoint_guardhouse",
            map,
            Place(map, query, new(-365, -72), new(-1, 1), true, CamperVan),
            Place(map, query, new(-384, -22), new(0, 1), false, CamperVan).Pos,
            CamperVan,
            Real: true);
        yield return new Scenario(
            "real_user_2051_yard_fence_exit",
            map,
            new Pose2D(new Vec2(27.1f, 254.1f), -110f * VehicleModel.DegToRad),
            Place(map, query, new(37, 194), new(0, -1), true, CamperVan).Pos,
            CamperVan,
            Real: true);
        yield return new Scenario(
            "real_user_2051_full_route",
            map,
            new Pose2D(new Vec2(27.1f, 254.1f), -110f * VehicleModel.DegToRad),
            new Vec2(-677.8f, -291.1f),
            CamperVan,
            Real: true);
        yield return new Scenario(
            "real_user_2051_gate_building_approach",
            map,
            Place(map, query, new(-93, -43), new(0, -1), false, CamperVan),
            Place(map, query, new(-135, -75), new(-1, 0), false, CamperVan).Pos,
            CamperVan,
            Real: true);
    }

    public static IEnumerable<Scenario> FullMapStress(WorldMap map, int count, int seed = 320)
    {
        bool[] reachableByTruck = ComputeTruckReachableMask(map);
        WorldMap.ObstacleQuery query = map.NewQuery();
        var anchors = new List<(Pose2D Pose, byte Tier, int Cx, int Cy)>();

        foreach (MapChunk chunk in map.Chunks)
        {
            int cwx = chunk.Cx * 96;
            int cwy = chunk.Cy * 96;
            for (int oy = -40; oy <= 40; oy += 16)
            for (int ox = -40; ox <= 40; ox += 16)
            {
                Vec2 p = new(cwx + ox + 0.5f, cwy + oy + 0.5f);
                int tx = (int)MathF.Floor(p.X) - map.OriginX;
                int ty = (int)MathF.Floor(p.Y) - map.OriginY;
                if ((uint)tx >= (uint)map.Width || (uint)ty >= (uint)map.Height || !reachableByTruck[ty * map.Width + tx])
                    continue;
                byte t = map.TierAt(p);
                if (t < 2) continue; // road (>=2) or paved street (4)
                Vec2 tan = FindTangent(map, p, new Vec2(1, 0));
                Pose2D pose = new(p, tan.Angle);
                if (!EndpointClear(map, query, pose, 1.35f, Truck)) continue;
                anchors.Add((pose, t, chunk.Cx, chunk.Cy));
                goto nextChunkSample;
            }
            nextChunkSample:;
        }

        // 若少数区块中心步进未命中，补采次优锚点并允许同图随机选点
        foreach (MapChunk chunk in map.Chunks)
        {
            int cwx = chunk.Cx * 96;
            int cwy = chunk.Cy * 96;
            for (int oy = -40; oy <= 40; oy += 8)
            for (int ox = -40; ox <= 40; ox += 8)
            {
                Vec2 p = new(cwx + ox + 0.5f, cwy + oy + 0.5f);
                int tx = (int)MathF.Floor(p.X) - map.OriginX;
                int ty = (int)MathF.Floor(p.Y) - map.OriginY;
                if ((uint)tx >= (uint)map.Width || (uint)ty >= (uint)map.Height || !reachableByTruck[ty * map.Width + tx])
                    continue;
                byte t = map.TierAt(p);
                if (t < 2) continue;
                Vec2 tan = FindTangent(map, p, new Vec2(1, 0));
                Pose2D pose = new(p, tan.Angle);
                if (!EndpointClear(map, query, pose, 1.25f, Truck)) continue;
                anchors.Add((pose, t, chunk.Cx, chunk.Cy));
                if (anchors.Count(a => a.Cx == chunk.Cx && a.Cy == chunk.Cy) >= 2) break;
            }
        }

        if (anchors.Count < 4) yield break;

        var rng = new Random(seed);
        var seenPairs = new HashSet<(int, int)>();
        int emitted = 0;
        int attempts = 0;

        while (emitted < count && attempts++ < count * 40)
        {
            int i0 = rng.Next(anchors.Count);
            int i1 = rng.Next(anchors.Count);
            if (i0 == i1 || !seenPairs.Add((i0, i1))) continue;

            var a0 = anchors[i0];
            var a1 = anchors[i1];
            float dist = Vec2.Distance(a0.Pose.Pos, a1.Pose.Pos);
            if (dist < 120f || dist > 850f) continue;

            VehicleSpec spec = (emitted % 3) switch
            {
                0 => Sedan,
                1 => CamperVan,
                _ => Truck
            };
            if (!EndpointClear(map, query, a0.Pose, 1.2f, spec) ||
                !EndpointClear(map, query, a1.Pose, 1.2f, spec))
                continue;

            emitted++;
            string vehTag = emitted % 3 == 1 ? "sedan" : emitted % 3 == 2 ? "van" : "truck";
            yield return new Scenario($"stress_{emitted:D2}_{vehTag}", map, a0.Pose, a1.Pose.Pos, spec, Real: true);
        }
    }

    private static Vec2 BuildingNear(WorldMap map, Vec2 hint)
    {
        ObstacleBox box = map.Obstacles.Where(obstacle => obstacle.InitiallyKnown && obstacle.Box.Hard)
            .MinBy(obstacle => VehicleModel.SignedDistance(hint, obstacle.Box)).Box;
        float lateral = Vec2.Dot(hint - box.Center, box.Axis);
        return box.Center + box.Axis * Math.Clamp(lateral, -box.HalfSize.X + 0.25f, box.HalfSize.X - 0.25f);
    }

    private static Pose2D Place(WorldMap map, WorldMap.ObstacleQuery query, Vec2 hint, Vec2 direction, bool preferRoad, VehicleSpec? spec = null)
    {
        VehicleSpec s = spec ?? Sedan;
        float bestScore = float.PositiveInfinity;
        Pose2D bestPose = default;
        for (int dy = -22; dy <= 22; dy++)
        for (int dx = -22; dx <= 22; dx++)
        {
            Vec2 pos = new(MathF.Floor(hint.X) + dx + 0.5f, MathF.Floor(hint.Y) + dy + 0.5f);
            byte tier = map.TierAt(pos);
            if (tier == 0) continue;
            float tierPenalty = preferRoad ? tier == 3 ? 0 : tier == 2 ? 2.5f : 13f : tier == 4 ? 0 : 5f;
            float baseScore = Vec2.Distance(pos, hint) + tierPenalty;
            if (baseScore >= bestScore) continue;
            Vec2 tangent = FindTangent(map, pos, direction);
            for (int index = 0; index < 8; index++)
            {
                Vec2 axis = index == 0 ? tangent : index == 1 ? direction :
                    Vec2.FromAngle((index - 2) * MathF.PI / 3);
                if (Vec2.Dot(axis, direction) < -0.10f) continue;
                if (!EndpointClear(map, query, new Pose2D(pos, axis.Angle), 1.2f, s)) continue;
                float score = baseScore + 3.2f * (1f - Vec2.Dot(axis, direction)) + (index == 0 ? 0 : 1.6f);
                if (map.TierAt(pos + axis * 4f) == 0) score += 3;
                if (!EndpointClear(map, query, new Pose2D(pos + axis * 3.5f, axis.Angle), 0.5f, s)) score += 5;
                if (score >= bestScore) continue;
                bestScore = score; bestPose = new Pose2D(pos, axis.Angle);
            }
        }
        if (float.IsPositiveInfinity(bestScore) || !EndpointClear(map, query, bestPose, 1.2f, s))
            throw new InvalidDataException($"No verified road or street pose near {hint}.");
        return bestPose;
    }

    private static Vec2 FindTangent(WorldMap map, Vec2 pos, Vec2 fallback)
    {
        float best = 100f;
        Vec2 tangent = fallback;
        foreach (Vec2[] line in map.Centerlines)
        for (int index = 1; index < line.Length; index++)
        {
            Vec2 delta = line[index] - line[index - 1];
            Vec2 offset = pos - line[index - 1];
            if (delta.LengthSquared < 0.05f) continue;
            float distance = (offset - delta * Math.Clamp(Vec2.Dot(offset, delta) / delta.LengthSquared, 0, 1)).LengthSquared;
            if (distance >= best) continue;
            best = distance; tangent = delta.Normalized;
        }
        return Vec2.Dot(tangent, fallback) < 0 ? -tangent : tangent;
    }

    private static bool EndpointClear(WorldMap map, WorldMap.ObstacleQuery query, Pose2D pose, float margin, VehicleSpec? spec = null)
    {
        VehicleSpec s = spec ?? Sedan;
        ObstacleBox hull = VehicleModel.HullBox(pose, s, margin);
        ObstacleBox exact = VehicleModel.HullBox(pose, s);
        foreach (int id in query.At(hull.Center, hull.Bounds))
        {
            ObstacleBox obstacle = map.Obstacles[id].Box;
            if (VehicleModel.Overlaps(obstacle.Hard ? hull : exact, obstacle)) return false;
        }
        return true;
    }

    private static bool[] ComputeTruckReachableMask(WorldMap map)
    {
        int w = map.Width;
        int h = map.Height;
        int n = w * h;
        float[] clr = new float[n];
        Array.Fill(clr, 20f);

        for (int i = 0; i < map.Obstacles.Length; i++)
        {
            ObstacleBox box = map.Obstacles[i].Box;
            if (!box.Hard) continue;
            Vec2 bounds = box.Bounds;
            Vec2 local = box.Center - new Vec2(map.OriginX, map.OriginY);
            int minX = Math.Max(0, (int)MathF.Floor(local.X - bounds.X));
            int minY = Math.Max(0, (int)MathF.Floor(local.Y - bounds.Y));
            int maxX = Math.Min(w - 1, (int)MathF.Floor(local.X + bounds.X));
            int maxY = Math.Min(h - 1, (int)MathF.Floor(local.Y + bounds.Y));
            if (maxX < minX || maxY < minY) continue;

            float cellOnAxis = (MathF.Abs(box.Cos) + MathF.Abs(box.Sin)) * 0.5f;
            for (int yy = minY; yy <= maxY; yy++)
            for (int xx = minX; xx <= maxX; xx++)
            {
                Vec2 delta = new Vec2(xx + 0.5f, yy + 0.5f) - local;
                if (MathF.Abs(Vec2.Dot(delta, box.Axis)) > box.HalfSize.X + cellOnAxis ||
                    MathF.Abs(Vec2.Cross(box.Axis, delta)) > box.HalfSize.Y + cellOnAxis)
                    continue;
                clr[yy * w + xx] = 0f;
            }
        }

        const float diag = 1.41421356f;
        for (int yy = 0; yy < h; yy++)
        {
            int start = yy * w, end = start + w - 1;
            for (int idx = start; idx <= end; idx++)
            {
                float v = clr[idx];
                if (v == 0f) continue;
                if (idx > start) v = MathF.Min(v, clr[idx - 1] + 1f);
                if (yy > 0)
                {
                    int above = idx - w;
                    v = MathF.Min(v, clr[above] + 1f);
                    if (idx > start) v = MathF.Min(v, clr[above - 1] + diag);
                    if (idx < end) v = MathF.Min(v, clr[above + 1] + diag);
                }
                clr[idx] = v;
            }
        }
        for (int yy = h - 1; yy >= 0; yy--)
        {
            int start = yy * w, end = start + w - 1;
            for (int idx = end; idx >= start; idx--)
            {
                float v = clr[idx];
                if (v == 0f) continue;
                if (idx < end) v = MathF.Min(v, clr[idx + 1] + 1f);
                if (yy + 1 < h)
                {
                    int below = idx + w;
                    v = MathF.Min(v, clr[below] + 1f);
                    if (idx > start) v = MathF.Min(v, clr[below - 1] + diag);
                    if (idx < end) v = MathF.Min(v, clr[below + 1] + diag);
                }
                clr[idx] = v;
            }
        }

        int[] comp = new int[n];
        int[] queue = new int[65536];
        int cid = 0, bestCid = 0, bestRoads = -1;

        for (int start = 0; start < n; start++)
        {
            if (comp[start] != 0 || clr[start] < 1.55f) continue;
            cid++;
            int head = 0, tail = 0, roadCount = 0;
            comp[start] = cid;
            queue[tail++] = start;

            while (head != tail)
            {
                int cur = queue[head++];
                if (head == queue.Length) head = 0;
                if (map.RoadTiers[cur] >= 2) roadCount++;

                int cx = cur % w, cy = cur / w;
                for (int dy = -1; dy <= 1; dy++)
                {
                    int ny = cy + dy;
                    if ((uint)ny >= (uint)h) continue;
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        if (dx == 0 && dy == 0) continue;
                        int nx = cx + dx;
                        if ((uint)nx >= (uint)w) continue;
                        int nxt = ny * w + nx;
                        if (comp[nxt] != 0 || clr[nxt] < 1.55f) continue;
                        if (dx != 0 && dy != 0 && (clr[cy * w + nx] < 1.55f || clr[ny * w + cx] < 1.55f))
                            continue;
                        comp[nxt] = cid;
                        if ((tail + 1) % queue.Length == head)
                            Array.Resize(ref queue, queue.Length * 2);
                        queue[tail++] = nxt;
                        if (tail == queue.Length) tail = 0;
                    }
                }
            }

            if (roadCount > bestRoads)
            {
                bestRoads = roadCount;
                bestCid = cid;
            }
        }

        bool[] mask = new bool[n];
        if (bestCid > 0)
        {
            for (int i = 0; i < n; i++)
                mask[i] = comp[i] == bestCid;
        }
        return mask;
    }
}
