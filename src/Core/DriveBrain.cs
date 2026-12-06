using System;
using System.Diagnostics;

namespace ZedZone.BetterAutopilot.Core;

public sealed class DriveBrain
{
    private readonly VehicleSpec spec;
    private readonly DriveConfig config;
    private readonly LocalPath corridor = new();
    private readonly DriveControl control;
    private LocalHybridAStar hybrid;
    private AutopilotRouteData route;
    private ManeuverPath maneuver;
    private Vec2 requestedGoal, effectiveGoal, recoveryPos;
    private int failedReplans, recoveryCount, blockedGear = -1;
    private float clock, progress, replanAt, recoverAt, maneuverAge, stopped, wrongWay, offRoute;
    private float watchAge, watchProgress, humanAge, maneuverBlocked;
    private float maneuverStartProgress;
    private float recoveryProgress;
    private float lastReverseProgress;
    private int reverseRecoveries;
    private float lastManeuverExit;
    private Vec2 watchPos;
    private float corridorAt, corridorClosedAge;
    private float fencePushStallAge, fenceRunupRemainM, fenceRunupAge, fenceRamBoostAge;
    private Vec2 fenceRunupStartPos;
    private int corridorRevision = -1;
    private SpeedCapReason lastProfileReason = SpeedCapReason.None;
    private bool hasGoal, obstructedGoal, stalled, lastCorridorClosed, cruiseAllowBreakable;

    /// <summary>
    /// 实时游戏内用于限制主线程单次 FindManeuver 搜索耗时的墙钟预算（毫秒）；0 表示不限时（供离线仿真保持 100% 确定性）。
    /// </summary>
    public float ManeuverSearchBudgetMs { get; set; }
    public DriveState State { get; private set; }
    public float RouteProgress => progress;
    public ManeuverPath ActiveManeuver => maneuver;
    public int ManeuverRevision { get; private set; }
    public bool ForwardPathBlocked => corridor.IsBlocked;
    public Vec2 JammedPosition { get; private set; }
    public bool IsOffRoute => OffRouteDistance > (route != null && route.TierAt(progress) == 0 ? 16f : 12f);
    public float OffRouteDistance { get; private set; }
    public bool AllowBreakableEscape => (maneuver?.AllowBreakable ?? false) || cruiseAllowBreakable;
    public int JamSeverity => Math.Max(failedReplans, recoveryCount);

    // 仅供只读 AR 路径渲染与 AI 状态面板读取当前局部走廊与机动快照，不影响任何驾驶决策。
    public ReadOnlySpan<Vec2> CorridorPoints => corridor.CorridorPoints;
    public ReadOnlySpan<float> CorridorOffsets => corridor.CorridorOffsets;
    public float CorridorMinClearanceM => corridor.MinClearanceAheadM;
    public float CorridorFirstBlockedDistM => corridor.FirstBlockedDistM;
    public bool IsFenceRunupActive => fenceRunupRemainM > 0f;
    public bool IsFenceRamBoostActive => fenceRamBoostAge > 0f;
    public bool IsManeuverReversing => maneuver != null && control.ManeuverReverse(maneuver);
    public int ActiveManeuverSection => maneuver != null ? control.ManeuverSection : 0;
    public float ActiveManeuverProgress => maneuver != null ? control.ManeuverProgress : 0f;
    public AutopilotRouteData ActiveRoute => route;

    /// <summary>
    /// 统一规划-执行-可视化轨迹导出：
    /// 1. 正常跟线巡航且车体贴合世界承诺走廊时，仅从车头以短距物理弧顺滑切入，之后直接原样输出未畸变的世界承诺走廊（与控制追踪目标 100% 同源、零摇摆）；
    /// 2. 仅当车体存在明显偏航/朝向夹角或 Mini-MPC 主动改舵避障时，才沿真实自行车模型推演过渡弧，并对合并回走廊的每一个点逐一复核障碍净空，彻底杜绝画出穿树/穿墙的假线。
    /// </summary>
    public int BuildVisualTrajectory(Pose2D pose, DriveCommand cmd, LocalFineGrid grid, Span<Vec2> output) =>
        BuildVisualTrajectory(pose, cmd, grid, output, out _);

    public int BuildVisualTrajectory(Pose2D pose, DriveCommand cmd, LocalFineGrid grid, Span<Vec2> output, out bool stoppedByObstacle)
    {
        stoppedByObstacle = false;
        if (output.Length < 4 || corridor.PointCount < 2)
            return 0;

        int cn = corridor.PointCount;
        ReadOnlySpan<Vec2> cPts = corridor.CorridorPoints;
        float speedRef = MathF.Max(MathF.Abs(pose.Speed), MathF.Min(MathF.Max(0f, cmd.TargetSpeed), 4.5f));
        if (speedRef < 0.8f || cmd.TargetSpeed < -0.1f)
        {
            int copy = Math.Min(cn, output.Length);
            cPts.Slice(0, copy).CopyTo(output);
            return copy;
        }

        // 正常跟线且车体紧贴世界承诺走廊、且前方 12m 为缓直路（无明显弯道偏移）时，
        // 直接原样输出已承诺的世界轨迹；弯道或车体偏航时做短距真实自行车弧切入再原样接回世界承诺走廊，
        // 既保持视野内路线纹丝不动，又兼顾高速弯道 6m/10m 实车轨迹的精准重合。
        bool overrideSteer = cmd.CapReason == SpeedCapReason.AltSteerCap ||
                             cmd.CapReason == SpeedCapReason.Shield ||
                             cmd.CapReason == SpeedCapReason.EmergencyBrake;
        Vec2 refStart = corridor.SamplePoint(0f, out Vec2 refStartTan);
        Vec2 vehFwd = Vec2.FromAngle(pose.HeadingRad);
        float startDistSq = (pose.Pos - refStart).LengthSquared;
        float startAlign = refStartTan.LengthSquared > 0.25f ? Vec2.Dot(vehFwd, refStartTan) : 1f;
        float nearCurv = corridor.MaxCurvatureInWindow(0f, 12f);
        if (!overrideSteer && startDistSq <= 0.28f * 0.28f && startAlign >= 0.985f && nearCurv < 0.025f)
        {
            int outIdx = 0;
            output[outIdx++] = pose.Pos;
            for (int i = 1; i < cn && outIdx < output.Length; i++)
            {
                if ((cPts[i] - output[outIdx - 1]).LengthSquared < 0.36f && i < cn - 1)
                    continue;
                output[outIdx++] = cPts[i];
            }
            return outIdx;
        }

        float totalCorridorLen = corridor.DistanceAt(cn - 1);
        float maxRollout = overrideSteer ? 10.5f : 7.5f;
        float rolloutLen = MathF.Min(maxRollout, totalCorridorLen);
        if (rolloutLen < 2.5f)
        {
            int copy = Math.Min(cn, output.Length);
            cPts.Slice(0, copy).CopyTo(output);
            return copy;
        }

        const float stepLen = 1.5f;
        int steps = Math.Clamp((int)MathF.Ceiling(rolloutLen / stepLen), 2, 7);
        float actualStep = rolloutLen / steps;
        float stepDt = actualStep / MathF.Max(2.5f, speedRef);
        float rear = VehicleModel.RearAxleOffset(spec, speedRef);
        float baseLook = Math.Clamp(3.6f + 0.44f * speedRef, 3.6f, 11.5f);
        int lockedSteerSteps = overrideSteer ? 2 : 1;

        int outCount = 0;
        Pose2D sim = pose;
        float simSteer = pose.SlewedSteer;
        output[outCount++] = pose.Pos;
        float startHardClear = (grid != null && grid.Contains(pose.Pos))
            ? grid.QueryFootprintClearance(pose.Pos, pose.HeadingRad, spec, out _)
            : float.PositiveInfinity;

        float traveled = 0f;
        for (int s = 1; s <= steps && outCount < output.Length; s++)
        {
            float targetSteer;
            if (s <= lockedSteerSteps)
            {
                targetSteer = cmd.SteerCmd;
            }
            else
            {
                float bendAhead = corridor.MaxCurvatureInWindow(traveled, traveled + baseLook + 3f);
                float simLook = MathF.Min(baseLook, Math.Clamp(11.5f / (1f + 8.0f * bendAhead), 3.2f, 11.5f));
                if (corridor.MinClearanceAheadM < 0.55f) simLook = MathF.Min(simLook, 4.0f);
                Vec2 simFwd = Vec2.FromAngle(sim.HeadingRad);
                Vec2 aim = corridor.SamplePoint(traveled + simLook, out Vec2 aimTan);
                Vec2 simRef = corridor.SamplePoint(traveled, out Vec2 refTan);
                Vec2 delta = aim - sim.Pos;
                float ppCurv = 2f * Vec2.Cross(simFwd, delta) / MathF.Max(2f, delta.LengthSquared);
                if (Vec2.Dot(simFwd, delta) < 0f && delta.LengthSquared > 4f)
                    ppCurv = MathF.CopySign(0.45f, ppCurv);
                float ffCurv = corridor.SampleSignedCurvature(traveled + MathF.Min(simLook * 0.50f, 4.8f));
                Vec2 tan = refTan.LengthSquared > 0.1f ? refTan : aimTan;
                float hErr = VehicleModel.WrapAngle(tan.Angle - sim.HeadingRad);
                float xTrack = Vec2.Cross(tan, sim.Pos - simRef);
                float stanley = hErr - MathF.Atan2(0.75f * xTrack, speedRef + 2.8f);
                float combCurv = 0.76f * ppCurv + 0.14f * (stanley / spec.WheelBase) + 0.12f * ffCurv;
                targetSteer = VehicleModel.WheelSteerForCurvature(combCurv, speedRef, spec);
            }

            simSteer = VehicleModel.Slew(simSteer, targetSteer, spec, stepDt);
            float k = VehicleModel.Curvature(spec, speedRef, simSteer);
            Pose2D next = VehicleModel.StepArc(sim.Pos, sim.HeadingRad, actualStep, k, speedRef, simSteer, rear);

            // 若推演的真实物理弧前方（含首步与段中点）遇到不可通行的硬障，立即在障碍前收敛，不画穿障假线
            if (grid != null && grid.Contains(next.Pos))
            {
                float h = grid.QueryFootprintClearance(next.Pos, next.HeadingRad, spec, out float p);
                bool hardBlocked = h < 0.10f && (s >= 2 || startHardClear >= 0.15f || h < startHardClear - 0.02f);
                bool breakBlocked = !cmd.AllowBreakable && p < 0.10f && s >= 2;
                if (hardBlocked || breakBlocked)
                {
                    stoppedByObstacle = true;
                    break;
                }
                Vec2 midPos = (sim.Pos + next.Pos) * 0.5f;
                if (grid.Contains(midPos))
                {
                    float mh = grid.QueryFootprintClearance(midPos, next.HeadingRad, spec, out _);
                    if (mh < 0.10f && (s >= 2 || startHardClear >= 0.15f))
                    {
                        stoppedByObstacle = true;
                        break;
                    }
                }
            }

            sim = next;
            traveled += actualStep;
            output[outCount++] = sim.Pos;

            // 一旦真实物理弧已顺滑汇合回世界承诺走廊，立刻交接给未畸变的承诺走廊，避免多此一举地偏置后段
            Vec2 cNow = corridor.SamplePoint(traveled, out _);
            if (s >= 2 && (sim.Pos - cNow).LengthSquared <= 0.22f * 0.22f)
                break;
        }

        if (stoppedByObstacle)
            return outCount;

        // 顺滑接回世界承诺走廊，并对每一个过渡点执行实体净空校验：严禁将走廊强行平移进树木/障碍物内部
        int joinIdx = 1;
        while (joinIdx < cn - 1 && corridor.DistanceAt(joinIdx) < traveled + 0.75f)
            joinIdx++;

        Vec2 corridorAtEnd = corridor.SamplePoint(traveled, out _);
        Vec2 endDiff = sim.Pos - corridorAtEnd;
        const float mergeSpan = 8.0f;
        for (int i = joinIdx; i < cn && outCount < output.Length; i++)
        {
            float dBeyond = MathF.Max(0f, corridor.DistanceAt(i) - traveled);
            float u = Math.Clamp(dBeyond / mergeSpan, 0f, 1f);
            float w = (1f - u) * (1f - u) * (1f + 2f * u);
            Vec2 candPt = w > 0.01f ? (cPts[i] + endDiff * w) : cPts[i];
            if (w > 0.01f && grid != null && grid.Contains(candPt))
            {
                Vec2 segPrev = output[outCount - 1];
                Vec2 segDir = (candPt - segPrev).Normalized;
                if (segDir.LengthSquared < 0.25f) segDir = Vec2.FromAngle(sim.HeadingRad);
                float mh = grid.QueryFootprintClearance(candPt, segDir, spec, out float mp);
                Vec2 midPt = (segPrev + candPt) * 0.5f;
                float midH = grid.Contains(midPt)
                    ? grid.QueryFootprintClearance(midPt, segDir, spec, out _)
                    : mh;
                if (mh < config.HardMargin * 0.75f || midH < config.HardMargin * 0.75f || (!cmd.AllowBreakable && mp < config.BreakableMargin * 0.75f))
                    candPt = cPts[i];
            }
            output[outCount++] = candPt;
        }
        return outCount;
    }

    public DriveBrain(VehicleSpec spec, DriveConfig config, LocalHybridAStar sharedHybrid = null)
    {
        this.spec = spec;
        this.config = config;
        this.hybrid = sharedHybrid;
        control = new DriveControl(spec, config);
    }

    public void SetDestination(Vec2 goal)
    {
        requestedGoal = effectiveGoal = goal;
        hasGoal = true;
        route = null;
        maneuver = null;
        corridor.Reset();
        State = DriveState.Idle;
        failedReplans = recoveryCount = reverseRecoveries = 0;
        blockedGear = -1;
        progress = replanAt = recoverAt = offRoute = wrongWay = stopped = watchAge = humanAge = corridorClosedAge = 0;
        fencePushStallAge = fenceRunupRemainM = fenceRunupAge = fenceRamBoostAge = 0;
        recoveryProgress = 0;
        lastReverseProgress = 0;
        lastManeuverExit = -100f;
        OffRouteDistance = 0;
        lastProfileReason = SpeedCapReason.None;
        stalled = obstructedGoal = lastCorridorClosed = cruiseAllowBreakable = false;
    }

    /// <summary>
    /// 玩家手动介入接管方向盘后恢复自动驾驶时调用：立即清掉陈旧的揉库路径与旧堵点计数，
    /// 并以当前车位重新投影到现行路线，为导航式无缝自动重算做好准备。
    /// </summary>
    public void OnManualIntervention(Pose2D pose)
    {
        if (maneuver != null) EndManeuver(pose);
        failedReplans = recoveryCount = reverseRecoveries = 0;
        blockedGear = -1;
        replanAt = recoverAt = stopped = wrongWay = offRoute = corridorClosedAge = 0;
        fencePushStallAge = fenceRunupRemainM = fenceRunupAge = fenceRamBoostAge = 0;
        lastProfileReason = SpeedCapReason.None;
        lastCorridorClosed = cruiseAllowBreakable = false;
        corridor.Reset();
        control.Reset(pose.SlewedSteer);
        if (route != null)
        {
            RouteProjection proj = route.Project(pose.Pos);
            progress = proj.S;
            OffRouteDistance = MathF.Sqrt(proj.DistanceSquared);
            lastReverseProgress = progress;
        }
        ResetWatch(pose);
        State = DriveState.Cruising;
    }

    public void InstallRoute(AutopilotRouteData next, Vec2 goal, Pose2D pose)
    {
        if (next == null) { failedReplans++; return; }
        if (!hasGoal) SetDestination(goal);
        if (maneuver != null) EndManeuver(pose);
        route = next;
        effectiveGoal = goal;
        obstructedGoal = Vec2.Distance(goal, requestedGoal) > config.ArrivalRadius;
        progress = route.Project(pose.Pos).S;
        lastReverseProgress = progress;
        corridor.Reset();
        control.Reset(pose.SlewedSteer);
        ResetWatch(pose);
        wrongWay = offRoute = stopped = corridorClosedAge = 0;
        fencePushStallAge = fenceRunupRemainM = fenceRunupAge = fenceRamBoostAge = 0;
        lastProfileReason = SpeedCapReason.None;
        lastCorridorClosed = cruiseAllowBreakable = false;
        State = DriveState.Cruising;
    }

    public DriveCommand Update(Pose2D pose, LocalFineGrid grid, float dt, SafetyShieldResult shield = default, bool replanPending = false, GlobalPlanGrid roadGrid = null)
    {
        clock += dt;
        if (!hasGoal || State is DriveState.Arrived or DriveState.Failed) return new DriveCommand(0, 0, State);
        if (route == null) return Replan(pose, default, false);
        float speed = MathF.Abs(pose.Speed);
        RouteProjection onRoute = route.Project(pose.Pos, progress - 10f, progress + 26f);
        if (onRoute.DistanceSquared > 36f)
        {
            RouteProjection nearest = route.Project(pose.Pos);
            if (nearest.DistanceSquared < onRoute.DistanceSquared * 0.5f) onRoute = nearest;
        }
        OffRouteDistance = MathF.Sqrt(onRoute.DistanceSquared);
        progress = onRoute.S;
        float remaining = route.Length - progress;
        float goalDist = Vec2.Distance(pose.Pos, effectiveGoal);
        // 仅在真正驶离原受阻区 > 18m 或沿路线推进 > 16m 后才重置受阻计数，防止倒车 5m 反复清零引发原地无限重算抽风
        if (recoveryCount > 0 && (Vec2.Distance(pose.Pos, recoveryPos) > 18.0f || progress - recoveryProgress > 16.0f))
        {
            failedReplans = recoveryCount = 0;
            blockedGear = -1;
        }
        // 离开上次倒车点顺利巡航推进 25m 后清零倒车计数，避免出发点倒过一次车导致数百米外树林一停就强行全局重算
        if (reverseRecoveries > 0 && maneuver == null && recoveryCount == 0 && progress - lastReverseProgress > 25f)
            reverseRecoveries = 0;
        if (goalDist <= config.ArrivalRadius && (remaining < 12f || obstructedGoal || maneuver != null) && speed < 0.55f)
            return Finish(DriveState.Arrived);

        humanAge = shield.IsHuman ? humanAge + dt : 0;
        if (shield.IsHuman)
        {
            // 行人让行不计入卡住时间，停车期间不尝试倒车绕人。
            ResetWatch(pose);
            stopped = wrongWay = offRoute = fencePushStallAge = fenceRunupRemainM = fenceRunupAge = 0;
            if (humanAge > 2.5f && speed < 0.28f && maneuver == null && clock >= replanAt)
                return Replan(pose, default, false);
            return new DriveCommand(pose.SlewedSteer, 0, State, shield.EmergencyBrake);
        }

        // 真机可破坏护栏（如道路围栏）具备耐久血量，贴脸 0 m/s 推顶无法撞碎；
        // 当倒车助跑阶段激活时，沿安全直退线拉开约 4.2m 助跑距离，随后交回前向冲破逻辑一把撞穿。
        if (fenceRunupRemainM > 0f)
        {
            fenceRunupAge += dt;
            Vec2 runFwd = Vec2.FromAngle(pose.HeadingRad);
            float backedM = Vec2.Distance(pose.Pos, fenceRunupStartPos);
            float rearHard = grid.QueryFootprintClearance(pose.Pos - runFwd * 1.4f, runFwd, spec, out _);
            bool rearShieldBlocked = shield.HitDetected && shield.IsHard && pose.Speed < -0.15f && shield.FreeDistM < 0.70f;
            if (!route.AllowBreakableCrossing || IsOffRoute || backedM >= fenceRunupRemainM ||
                fenceRunupAge >= 2.2f || rearHard < config.HardMargin + 0.12f || rearShieldBlocked)
            {
                fenceRunupRemainM = fenceRunupAge = fencePushStallAge = stopped = 0f;
                fenceRamBoostAge = backedM >= 1.5f ? 3.0f : 0f;
                ResetWatch(pose);
            }
            else
            {
                stopped = 0f;
                ResetWatch(pose);
                State = DriveState.Cruising;
                return new DriveCommand(0f, -2.8f, DriveState.Cruising, allowBreakable: false, capReason: SpeedCapReason.Maneuver);
            }
        }

        if (maneuver != null)
        {
            cruiseAllowBreakable = false;
            maneuverAge += dt;
            float maxExitOff = route.TierAt(progress) == 0 ? 11.8f : 5.6f;
            if (maneuverAge >= 0.70f && pose.Speed >= 0f && !control.ManeuverReverse(maneuver) &&
                remaining > 8f && OffRouteDistance < maxExitOff && progress > maneuverStartProgress + 3.0f)
            {
                Vec2 vehFwd = Vec2.FromAngle(pose.HeadingRad);
                bool isOffroad = route.TierAt(progress) == 0;
                bool wideOff = OffRouteDistance >= 3.6f;
                bool aligned = Vec2.Dot(vehFwd, onRoute.Tangent) > (wideOff ? 0.80f : 0.78f);
                if (!aligned && isOffroad)
                {
                    Vec2 aheadDelta = route.PointAt(MathF.Min(route.Length, progress + (wideOff ? 20f : 14f))) - pose.Pos;
                    if (aheadDelta.LengthSquared > 9f)
                        aligned = Vec2.Dot(vehFwd, aheadDelta.Normalized) > (wideOff ? 0.80f : 0.78f);
                }
                if (aligned)
                {
                    corridor.Build(route, progress, pose, spec, grid, config, roadGrid: roadGrid);
                    float reqBlocked = wideOff ? 16f : 14f;
                    float reqClear = wideOff ? 0.52f : 0.46f;
                    if (corridor.FirstBlockedDistM > reqBlocked && corridor.MinClearanceAheadM >= reqClear &&
                        (!shield.HitDetected || shield.FreeDistM > 4.0f))
                    {
                        EndManeuver(pose);
                        return new DriveCommand(pose.SlewedSteer, MathF.Max(pose.Speed, 4.5f), State);
                    }
                }
            }
            int currentSection = control.ManeuverSection;
            DriveCommand command = control.Maneuver(pose, grid, maneuver, dt, out bool done);
            if (currentSection != control.ManeuverSection) ResetWatch(pose);
            if (maneuver.AllowBreakable && !control.ManeuverReverse(maneuver) && speed < 0.55f &&
                command.TargetSpeed >= 1.2f && !command.EmergencyBrake)
            {
                float mh = grid.QueryFootprintClearance(pose.Pos, Vec2.FromAngle(pose.HeadingRad), spec, out float mp);
                fencePushStallAge = (mh >= config.HardMargin + 0.05f && mp < config.BreakableMargin + 0.25f)
                    ? fencePushStallAge + dt
                    : 0f;
                if (fencePushStallAge >= 0.80f && TryStartFenceRunup(pose, grid, out DriveCommand runupCmd))
                {
                    EndManeuver(pose);
                    return runupCmd;
                }
            }
            else
            {
                fencePushStallAge = 0f;
            }
            // 将安全护盾近距刹停反馈并入 maneuverBlocked，消除护盾 0.35m 停住但揉库未判急刹导致的 4.5s 原地发呆
            bool shieldHeld = shield.HitDetected && shield.FreeDistM < 0.50f && speed < 0.30f;
            maneuverBlocked = (command.EmergencyBrake || shieldHeld) && speed < 0.35f ? maneuverBlocked + dt : 0;
            if (done || maneuverBlocked > 0.75f)
            {
                if (!done) blockedGear = control.ManeuverReverse(maneuver) ? 1 : 0;
                float failureAdvance = !done ? 6.5f + 2.5f * Math.Min(2, reverseRecoveries) : 0f;
                EndManeuver(pose);
                if (!done) return Replan(pose, default, true, failureAdvance);
                return new DriveCommand(command.SteerCmd, 0, State);
            }
            if (maneuverAge >= 0.9f && WatchStall(pose, dt, true))
            {
                blockedGear = control.ManeuverReverse(maneuver) ? 1 : 0;
                EndManeuver(pose);
                return Replan(pose, default, true);
            }
            return command;
        }

        cruiseAllowBreakable = false;
        corridor.Build(route, progress, pose, spec, grid, config, allowBreakable: false, roadGrid: roadGrid);
        Vec2 travel = (route.PointAt(progress + 3f) - onRoute.Pos).Normalized;
        if (travel.LengthSquared == 0) travel = onRoute.Tangent;
        float headingAlignment = Vec2.Dot(Vec2.FromAngle(pose.HeadingRad), travel);
        bool facingAway = headingAlignment < -0.342f;
        wrongWay = facingAway && speed < 2.2f ? wrongWay + dt : 0;
        offRoute = IsOffRoute ? offRoute + dt : 0;
        if (IsOffRoute && offRoute >= 0.25f && clock >= replanAt)
        {
            DriveCommand safeGlide = BuildSafeOffRouteGlide(pose, grid, shield);
            return Replan(pose, safeGlide, false);
        }
        // 当全局二阶段明确确认路线必须穿过可撞碎护栏/轻围栏时，仅在前方确实被可破坏护栏阻挡且允许穿过能立刻打通走廊时临时放行，
        // 驶离护栏后自动恢复零刮擦巡航，既彻底解决高速护栏+残骸死循环，也不在其他路段随意碰擦杂物。
        if (route.AllowBreakableCrossing && !facingAway && !IsOffRoute)
        {
            bool propBlocksAhead = corridor.IsBlocked && corridor.FirstBlockedDistM < 18f;
            float curHard = grid.QueryFootprintClearance(pose.Pos, Vec2.FromAngle(pose.HeadingRad), spec, out float curProp);
            bool propNearHull = (shield.HitDetected && !shield.IsHard && !shield.IsHuman && shield.FreeDistM < 5.5f) ||
                (curHard >= config.HardMargin && curProp < config.BreakableMargin + 0.35f);
            if (propBlocksAhead || propNearHull)
            {
                float prevBlocked = corridor.FirstBlockedDistM;
                corridor.Build(route, progress, pose, spec, grid, config, allowBreakable: true, roadGrid: roadGrid);
                bool opened = !corridor.IsBlocked || corridor.FirstBlockedDistM > prevBlocked + 3.5f ||
                    (propNearHull && (!corridor.IsBlocked || corridor.FirstBlockedDistM > 6.0f));
                if (opened)
                    cruiseAllowBreakable = true;
                else
                    corridor.Build(route, progress, pose, spec, grid, config, allowBreakable: false, roadGrid: roadGrid);
            }
        }
        // 当车体距终点仍大于到达半径时，不因路线弧长提前耗尽而把车刹停在到达圈外几分米处引发多余揉库
        float stopDist = goalDist > config.ArrivalRadius * 0.80f
            ? MathF.Max(remaining, goalDist)
            : (remaining > 0.2f ? remaining : MathF.Min(goalDist, 1.1f));
        SafetyShieldResult profileShield = (cruiseAllowBreakable && shield.HitDetected && !shield.IsHard && !shield.IsHuman)
            ? default
            : shield;
        var profile = SpeedProfile.Evaluate(config, spec, route, progress, corridor, stopDist, profileShield, lastProfileReason);
        lastProfileReason = profile.Reason;
        float cruiseTarget = profile.TargetSpeed;
        SpeedCapReason capReason = profile.Reason;
        if (fenceRamBoostAge > 0f)
            fenceRamBoostAge = MathF.Max(0f, fenceRamBoostAge - dt);
        float breakableSpeedCap = fenceRamBoostAge > 0f ? 7.4f : 6.0f;
        if (cruiseAllowBreakable && cruiseTarget > breakableSpeedCap)
            cruiseTarget = breakableSpeedCap;
        if (headingAlignment < 0.65f)
        {
            float alignCap = Math.Clamp(2.5f + 5.0f * MathF.Max(0f, headingAlignment), 2.5f, 5.75f);
            if (alignCap < cruiseTarget) { cruiseTarget = alignCap; capReason = SpeedCapReason.HeadingAlign; }
        }
        bool isOffroadHere = route.TierAt(progress) == 0;
        float offCapStart = isOffroadHere ? 5.8f : 4.5f;
        if (OffRouteDistance > offCapStart)
        {
            bool cleanDetour = headingAlignment > (isOffroadHere ? 0.55f : 0.72f) && !corridor.IsBlocked && corridor.PointCount >= 5;
            if (!cleanDetour || OffRouteDistance > (isOffroadHere ? 7.2f : 5.4f))
            {
                float offCap = cleanDetour ? (OffRouteDistance > 9.5f ? 6.0f : 8.8f) : (isOffroadHere ? 5.0f : 4.0f);
                if (offCap < cruiseTarget) { cruiseTarget = offCap; capReason = SpeedCapReason.OffRoute; }
            }
        }
        bool pastGoal = remaining < 0.35f && Vec2.Dot(effectiveGoal - pose.Pos, Vec2.FromAngle(pose.HeadingRad)) <= 0;
        bool glideForPendingReplan = replanPending && !pastGoal && (OffRouteDistance > 4.5f || headingAlignment < 0.65f);
        DriveCommand drive = (IsOffRoute || glideForPendingReplan) && !pastGoal
            ? BuildSafeOffRouteGlide(pose, grid, shield)
            : (facingAway || pastGoal
                ? new DriveCommand(pose.SlewedSteer, 0, DriveState.Cruising, capReason: SpeedCapReason.HeadingAlign)
                : control.Cruise(pose, grid, corridor, cruiseTarget, profile.EmergencyBrake, dt, capReason, cruiseAllowBreakable));
        if (drive.EmergencyBrake && speed < 1.5f)
            corridor.InvalidateCommit();
        if (cruiseAllowBreakable && speed < 0.55f && drive.TargetSpeed >= 1.5f && !drive.EmergencyBrake)
        {
            float ch = grid.QueryFootprintClearance(pose.Pos, Vec2.FromAngle(pose.HeadingRad), spec, out float cp);
            fencePushStallAge = (ch >= config.HardMargin + 0.05f && cp < config.BreakableMargin + 0.25f)
                ? fencePushStallAge + dt
                : 0f;
            if (fencePushStallAge >= 0.80f && TryStartFenceRunup(pose, grid, out DriveCommand runupCmd))
                return runupCmd;
        }
        else
        {
            fencePushStallAge = 0f;
        }
        bool closeBlock = corridor.FirstBlockedDistM <= 4f || drive.EmergencyBrake ||
            drive.TargetSpeed < 0.2f && goalDist > config.ArrivalRadius;
        stopped = closeBlock && speed < 0.55f ? stopped + dt : 0;
        WatchStall(pose, dt, false);
        bool contact = speed < 1f && (drive.EmergencyBrake || drive.TargetSpeed < 0.4f) &&
            grid.QueryFootprintClearance(pose.Pos, pose.HeadingRad, spec, out _) < config.HardMargin;
        if (reverseRecoveries >= 2 && speed < 0.55f && !shield.IsHuman && closeBlock &&
            stopped >= 0.6f && remaining > 24f && clock >= replanAt && failedReplans == 0)
        {
            RecordRecovery(pose.Pos);
            recoverAt = clock + 1.2f;
            return Replan(pose, default, true, 18f);
        }
        // 背向路线时不再把畅通道路误标为堵点反复重算（避免死胡同原地空等或强行绕远路），直接由局部混合 A* 利落掉头。
        if (!shield.IsHuman && !IsOffRoute && speed < 2.2f && clock >= recoverAt &&
            (wrongWay >= 0.35f || contact || stopped >= 0.70f || stalled))
        {
            RecordRecovery(pose.Pos);
            if (recoveryCount >= 2 && failedReplans == 0 && !facingAway)
                return Replan(pose, default, true);
            if (reverseRecoveries > 0 && !facingAway && !contact && clock - lastManeuverExit > 2.5f &&
                clock >= replanAt && failedReplans == 0 && remaining > 18f &&
                (!isOffroadHere || CorridorClosed(grid, pose)))
            {
                recoverAt = clock + 1.2f;
                return Replan(pose, default, true);
            }
            if (FindManeuver(pose, grid)) return new DriveCommand(pose.SlewedSteer, 0, State, allowBreakable: AllowBreakableEscape, capReason: SpeedCapReason.Maneuver);
            recoverAt = clock + 2.5f;
            return Replan(pose, default, true);
        }

        if (corridor.IsBlocked && corridor.FirstBlockedDistM is > 6f and < 32f && speed >= 2.0f)
        {
            if (clock >= corridorAt || corridorRevision != grid.Revision)
            {
                corridorAt = clock + 0.15f;
                corridorRevision = grid.Revision;
                lastCorridorClosed = CorridorClosed(grid, pose);
            }
            corridorClosedAge = lastCorridorClosed ? corridorClosedAge + dt : 0f;
            if (corridorClosedAge >= 0.15f && clock >= replanAt)
            {
                corridorClosedAge = 0f;
                lastCorridorClosed = false;
                return Replan(pose, drive, true);
            }
        }
        else
        {
            corridorClosedAge = 0f;
            lastCorridorClosed = false;
        }
        State = DriveState.Cruising;
        return drive;
    }

    private DriveCommand BuildSafeOffRouteGlide(Pose2D pose, LocalFineGrid grid, SafetyShieldResult shield)
    {
        // 偏航或手动接管后等待后台导航重算期间，按前方实测自由净空距离平滑保速滑行；
        // 宽阔无障时维持当前车速（最高 13.5 m/s）不突兀急刹，遇近障立即按安全制动包络减速停靠。
        if (shield.IsHuman || (shield.HitDetected && shield.FreeDistM < 4.8f))
            return new DriveCommand(pose.SlewedSteer, 0f, DriveState.Cruising, shield.EmergencyBrake, capReason: SpeedCapReason.OffRoute);

        float curFwd = pose.Speed;
        Vec2 fwd = Vec2.FromAngle(pose.HeadingRad);
        float minHard = config.HardMargin + 0.35f;
        float minProp = config.BreakableMargin + 0.25f;
        float maxProbeDist = Math.Clamp(MathF.Max(7.2f, curFwd * 0.95f), 7.2f, 16.8f);
        float freeAheadM = 0f;
        for (float d = 2.4f; d <= maxProbeDist + 0.1f; d += 2.4f)
        {
            Vec2 probePos = pose.Pos + fwd * d;
            float h = grid.QueryFootprintClearance(probePos, fwd, spec, out float p);
            if (h < minHard || p < minProp)
                break;
            freeAheadM = d;
        }
        if (freeAheadM < 4.8f)
            return new DriveCommand(pose.SlewedSteer, 0f, DriveState.Cruising, capReason: SpeedCapReason.OffRoute);

        float distCap = MathF.Sqrt(2f * 3.6f * MathF.Max(0f, freeAheadM - 2.2f));
        float glideCap = MathF.Min(MathF.Min(13.5f, config.HighwaySpeed), distCap);
        float glideSpd = curFwd >= 1.0f ? MathF.Min(MathF.Max(curFwd, 2.8f), glideCap) : 0f;
        if (shield.HitDetected)
            glideSpd = MathF.Min(glideSpd, shield.MaxSafeSpeed);
        return new DriveCommand(pose.SlewedSteer * 0.4f, glideSpd, DriveState.Cruising, capReason: SpeedCapReason.OffRoute);
    }

    private void RecordRecovery(Vec2 position)
    {
        if (recoveryCount > 0 && (position - recoveryPos).LengthSquared <= 8.0f * 8.0f)
        {
            recoveryCount++;
        }
        else
        {
            recoveryCount = 1;
            recoveryPos = position;
            recoveryProgress = progress;
        }
    }

    private bool WatchStall(Pose2D pose, float dt, bool movingManeuver)
    {
        watchAge += dt;
        if (watchAge < 2.2f) return false;
        bool noMovement = (pose.Pos - watchPos).LengthSquared < 0.7f * 0.7f;
        bool noProgress = progress - watchProgress < 0.7f;
        ResetWatch(pose);
        stalled = movingManeuver ? noMovement : noProgress && (noMovement || MathF.Abs(pose.Speed) < 0.55f);
        return stalled;
    }

    private void ResetWatch(Pose2D pose)
    {
        watchPos = pose.Pos;
        watchProgress = progress;
        watchAge = 0;
        stalled = false;
    }

    private bool FindManeuver(Pose2D pose, LocalFineGrid grid)
    {
        // 先完成工作区初始化再开始计时，避免首次分配 4MB 搜索数组吃光预算导致误判无解
        hybrid ??= new LocalHybridAStar();
        bool locallyEnclosedByBreakable =
            grid.IsLocallyEnclosed(pose.Pos, spec.Width * 0.5f + config.HardMargin, false) &&
            !grid.IsLocallyEnclosed(pose.Pos, spec.Width * 0.5f + config.HardMargin, true);
        bool globallyRequiresBreakable = route != null && route.AllowBreakableCrossing;
        bool canRunPass1 = locallyEnclosedByBreakable || globallyRequiresBreakable;

        long startTicks = ManeuverSearchBudgetMs > 0f ? Stopwatch.GetTimestamp() : 0L;
        long totalBudgetTicks = ManeuverSearchBudgetMs > 0f
            ? (long)(ManeuverSearchBudgetMs * Stopwatch.Frequency / 1000.0)
            : 0L;
        long hardDeadlineTicks = totalBudgetTicks > 0 ? startTicks + totalBudgetTicks : 0L;
        double pass0Share = (locallyEnclosedByBreakable || (globallyRequiresBreakable && (recoveryCount >= 1 || cruiseAllowBreakable)))
            ? 0.35
            : 0.48;
        long pass0HardDeadlineTicks = (totalBudgetTicks > 0 && canRunPass1)
            ? startTicks + (long)(totalBudgetTicks * pass0Share)
            : hardDeadlineTicks;

        float first = corridor.IsBlocked ? Math.Clamp(corridor.FirstBlockedDistM + 6f, 8f, 29f) : 12f;
        Vec2 forward = Vec2.FromAngle(pose.HeadingRad);
        float routeAlignDot = Vec2.Dot(forward, route.TangentAt(progress));
        bool tryForwardFirst = (routeAlignDot > 0.45f || reverseRecoveries > 0) && blockedGear != 0;
        bool facingAwayRoute = routeAlignDot < -0.25f;
        ManeuverPath best = null;
        float bestCost = float.PositiveInfinity;
        ManeuverPath bestPartialPass0 = null;
        float bestPartialPass0Cost = float.PositiveInfinity;
        ManeuverPath bestPartialPass1 = null;
        float bestPartialPass1Cost = float.PositiveInfinity;
        for (int pass = 0; pass < 2; pass++)
        {
            bool allowBreakable = pass == 1;
            if (allowBreakable && !canRunPass1)
                break;

            long passStartTicks = totalBudgetTicks > 0 ? Stopwatch.GetTimestamp() : 0L;
            long passHardDeadline = (pass == 0 && canRunPass1) ? pass0HardDeadlineTicks : hardDeadlineTicks;
            long passBudgetTicks = totalBudgetTicks > 0 ? Math.Max(1L, passHardDeadline - passStartTicks) : 0L;
            long passSoftDeadline = totalBudgetTicks > 0 ? passStartTicks + (long)(passBudgetTicks * 0.50) : 0L;
            long passSliceTicks = totalBudgetTicks > 0
                ? Math.Max((long)(3.5 * Stopwatch.Frequency / 1000.0), (long)(passBudgetTicks * 0.32))
                : 0L;

            for (int attempt = 0; attempt < 7; attempt++)
            {
                if (passHardDeadline != 0)
                {
                    long nowTicks = Stopwatch.GetTimestamp();
                    if (nowTicks >= passHardDeadline || (best != null && nowTicks >= passSoftDeadline))
                        break;
                }
                float offset = attempt switch { 0 => first, 1 => first + 5f, 2 => first + 12f,
                    3 => first - 4f, 4 => first + 18f, 5 => first + 24f, _ => first + 30f };
                float anchorS = MathF.Min(route.Length, progress + offset);
                Vec2 anchor = route.PointAt(anchorS), direction = route.TangentAt(anchorS);
                bool final = anchorS >= route.Length - 0.05f;
                if (!grid.Contains(anchor, 2f)) continue;
                float hard = grid.QueryFootprintClearance(anchor, direction, spec, out float prop);
                if (!final && (hard < config.HardMargin || !allowBreakable && prop < config.BreakableMargin)) continue;
                int forbiddenGear = blockedGear >= 0 ? blockedGear : tryForwardFirst && attempt < 3 ? 1 : -1;
                // 按单次时间片限制每个锚点的搜索时长，防止首个困难锚点耗光全部预算饿死后续锚点与可破护栏 Pass 1
                long attemptDeadline = passHardDeadline;
                if (passHardDeadline != 0 && passSliceTicks > 0 && !final)
                {
                    long sliced = Stopwatch.GetTimestamp() + passSliceTicks;
                    if (sliced < attemptDeadline) attemptDeadline = sliced;
                }
                bool allowEscape = facingAwayRoute || failedReplans >= 1 || allowBreakable;
                bool wantPartial = best == null && (attempt == 4 || allowEscape || passHardDeadline != 0);
                maneuver = hybrid.Find(grid, pose, anchor, direction.Angle, spec, config,
                    out bool reachedExact, out bool hitDeadline,
                    allowPartial: wantPartial, finalAnchor: final, allowBreakable: allowBreakable,
                    forbiddenFirstGear: forbiddenGear, deadlineTicks: attemptDeadline,
                    allowEscapeFallback: allowEscape);
                if ((!reachedExact) && (passHardDeadline == 0 || Stopwatch.GetTimestamp() < passHardDeadline) &&
                    (blockedGear >= 0 || final || (attempt == 4 && best == null)))
                {
                    if (maneuver != null && best == null && (attempt == 4 || facingAwayRoute || allowBreakable || (hitDeadline && failedReplans >= 1)))
                    {
                        float pCost = ScoreManeuver(maneuver, final, offset);
                        if (allowBreakable)
                        {
                            if (pCost < bestPartialPass1Cost) { bestPartialPass1 = maneuver; bestPartialPass1Cost = pCost; }
                        }
                        else
                        {
                            if (pCost < bestPartialPass0Cost) { bestPartialPass0 = maneuver; bestPartialPass0Cost = pCost; }
                        }
                    }
                    long fallbackDeadline = passHardDeadline;
                    if (passHardDeadline != 0 && passSliceTicks > 0 && !final)
                    {
                        long sliced = Stopwatch.GetTimestamp() + passSliceTicks;
                        if (sliced < fallbackDeadline) fallbackDeadline = sliced;
                    }
                    maneuver = hybrid.Find(grid, pose, anchor, direction.Angle, spec, config,
                        out reachedExact, out hitDeadline,
                        allowPartial: best == null && (attempt == 4 || allowEscape), finalAnchor: final,
                        allowBreakable: allowBreakable, deadlineTicks: fallbackDeadline,
                        allowEscapeFallback: allowEscape);
                }
                if (maneuver != null)
                {
                    float cost = ScoreManeuver(maneuver, final, offset);
                    if (reachedExact)
                    {
                        if (cost < bestCost) { best = maneuver; bestCost = cost; }
                        int changes = maneuver.Reverse.Length - 1 + (maneuver.Reverse[0] ? 1 : 0);
                        if (changes == 0) break;
                    }
                    else if (best == null && (attempt == 4 || facingAwayRoute || allowBreakable || (hitDeadline && failedReplans >= 1)))
                    {
                        if (allowBreakable)
                        {
                            if (cost < bestPartialPass1Cost) { bestPartialPass1 = maneuver; bestPartialPass1Cost = cost; }
                        }
                        else
                        {
                            if (cost < bestPartialPass0Cost) { bestPartialPass0 = maneuver; bestPartialPass0Cost = cost; }
                        }
                    }
                }
                if (final) break;
            }
            if (best != null) break;
            if (pass == 0 && !canRunPass1) break;
        }
        maneuver = best ?? bestPartialPass1 ?? bestPartialPass0;
        if (maneuver == null) return false;
        if (maneuver.Reverse.Length > 1 || maneuver.Reverse[0])
        {
            reverseRecoveries++;
            lastReverseProgress = progress;
        }
        State = DriveState.LocalManeuver;
        ManeuverRevision++;
        maneuverAge = maneuverBlocked = 0;
        maneuverStartProgress = progress;
        control.Reset(pose.SlewedSteer);
        ResetWatch(pose);
        return true;
    }

    private static float ScoreManeuver(ManeuverPath path, bool final, float offset)
    {
        int changes = path.Reverse.Length - 1 + (path.Reverse[0] ? 1 : 0);
        float reverseLen = 0f;
        for (int s = 0; s < path.Reverse.Length; s++)
            if (path.Reverse[s]) reverseLen += path.Sections[s].Length;
        bool endsReverse = path.Reverse[^1] && !final;
        // 按真实耗时折算：倒车慢于前进，优先就地利落掉头而非倒车几十米退出死胡同
        return path.Length + reverseLen * 1.25f + changes * 9.0f +
            (endsReverse ? 42f : 0f) - MathF.Min(24f, offset) * 0.30f;
    }

    private void EndManeuver(Pose2D pose)
    {
        maneuver = null;
        lastManeuverExit = clock;
        recoverAt = clock + 1.2f;
        stopped = wrongWay = corridorClosedAge = 0;
        lastCorridorClosed = false;
        ResetWatch(pose);
        corridor.Reset();
        State = DriveState.Cruising;
    }

    private bool CorridorClosed(LocalFineGrid grid, Pose2D pose)
    {
        Span<Vec2> anchors = stackalloc Vec2[5];
        int count = 0;
        for (int index = 0; index < anchors.Length; index++)
        {
            float along = progress + corridor.FirstBlockedDistM + 6f + 3.5f * index;
            Vec2 candidate = route.PointAt(along);
            if (grid.Contains(candidate, 2f)) anchors[count++] = candidate;
            if (along >= route.Length) break;
        }
        bool allowBreakable = route != null && route.AllowBreakableCrossing;
        return count > 0 && !grid.HasLocalCorridorAround(pose.Pos, anchors[..count],
            spec.Width * 0.45f, allowBreakable);
    }

    private bool TryStartFenceRunup(Pose2D pose, LocalFineGrid grid, out DriveCommand cmd)
    {
        Vec2 fwd = Vec2.FromAngle(pose.HeadingRad);
        float h1 = grid.QueryFootprintClearance(pose.Pos - fwd * 1.5f, fwd, spec, out _);
        float h2 = grid.QueryFootprintClearance(pose.Pos - fwd * 2.8f, fwd, spec, out _);
        if (h1 < config.HardMargin + 0.12f || h2 < config.HardMargin + 0.12f)
        {
            cmd = default;
            return false;
        }
        fenceRunupStartPos = pose.Pos;
        fenceRunupRemainM = 4.2f;
        fenceRunupAge = 0f;
        fencePushStallAge = 0f;
        stopped = 0f;
        ResetWatch(pose);
        State = DriveState.Cruising;
        cmd = new DriveCommand(0f, -2.8f, DriveState.Cruising, allowBreakable: false, capReason: SpeedCapReason.Maneuver);
        return true;
    }

    private DriveCommand Finish(DriveState state)
    {
        State = state;
        maneuver = null;
        cruiseAllowBreakable = false;
        fencePushStallAge = fenceRunupRemainM = fenceRunupAge = fenceRamBoostAge = 0f;
        return new DriveCommand(0, 0, state);
    }

    private DriveCommand Replan(Pose2D pose, DriveCommand drive, bool penalize, float minimumAdvance = 0)
    {
        float remaining = route != null ? MathF.Max(0f, route.Length - progress) : float.PositiveInfinity;
        bool nearbyOk = obstructedGoal
            ? recoveryCount >= 2
            : (failedReplans >= 2 && recoveryCount >= 2 && (corridor.IsBlocked || remaining < config.NearbyArrivalRadius));
        if (penalize && nearbyOk &&
            Vec2.Distance(pose.Pos, requestedGoal) <= config.NearbyArrivalRadius &&
            MathF.Abs(pose.Speed) < 0.85f)
            return Finish(DriveState.Arrived);
        if (failedReplans >= 12) return Finish(DriveState.Failed);
        State = DriveState.GlobalReplan;
        if (clock < replanAt)
            return new DriveCommand(drive.SteerCmd, drive.TargetSpeed, State, drive.EmergencyBrake);
        replanAt = clock + 2.5f;
        if (penalize || route == null) failedReplans++;
        if (penalize && recoveryCount == 0) RecordRecovery(pose.Pos);
        // 堵点精确锚定在真实受阻距离（避免向前过度投影 10..18m 落到围栏后的空路上导致围栏漏罚）
        float jamAdvance;
        if (route == null)
        {
            jamAdvance = 0f;
        }
        else if (corridor.IsBlocked)
        {
            float baseBlock = Math.Clamp(corridor.FirstBlockedDistM, 3.5f, 14.0f);
            // 同一受阻点连续多次重算仍停在原位时逐步前推堵点锚定距离，避免重复落回 startCell 或已罚格
            float repeatPush = failedReplans >= 2 ? MathF.Min(6.0f, (failedReplans - 1) * 2.5f) : 0f;
            jamAdvance = MathF.Min(16.0f, MathF.Max(baseBlock + repeatPush, MathF.Min(12.0f, minimumAdvance)));
        }
        else
        {
            jamAdvance = MathF.Max(minimumAdvance, Math.Clamp(4.3f + 2.5f * Math.Min(2, recoveryCount), 4.3f, 10.0f));
        }
        JammedPosition = route == null ? pose.Pos : route.PointAt(progress + jamAdvance);
        return new DriveCommand(drive.SteerCmd, drive.TargetSpeed, State, drive.EmergencyBrake, true, requestedGoal, penalize);
    }
}
