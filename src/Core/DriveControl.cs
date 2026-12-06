using System;

namespace ZedZone.BetterAutopilot.Core;

internal sealed class DriveControl
{
    private static readonly float[] RolloutOffsets = { 0.09f, 0.19f, 0.32f, 0.48f, 0.68f, 0.88f, 1.0f };
    private readonly VehicleSpec spec;
    private readonly DriveConfig config;
    private float steer, sectionProgress;
    private int section;
    private bool brakeLatched;

    public DriveControl(VehicleSpec spec, DriveConfig config)
    {
        this.spec = spec;
        this.config = config;
    }

    public void Reset(float currentSteer)
    {
        steer = currentSteer;
        section = 0;
        sectionProgress = 0;
        brakeLatched = false;
    }

    public bool ManeuverReverse(ManeuverPath path) => path.Reverse[section];
    public int ManeuverSection => section;
    public float ManeuverProgress => sectionProgress;

    public DriveCommand Cruise(Pose2D pose, LocalFineGrid grid, LocalPath path, float target, bool emergency, float dt,
        SpeedCapReason capReason = SpeedCapReason.None, bool allowBreakable = false)
    {
        float speed = MathF.Abs(pose.Speed);
        float look = Math.Clamp(3.6f + 0.44f * speed, 3.6f, 11.5f);
        float bend = path.MaxCurvatureInWindow(0, look + 3f);
        look = MathF.Min(look, Math.Clamp(11.5f / (1f + 8.0f * bend), 3.2f, 11.5f));
        if (path.MinClearanceAheadM < 0.55f) look = MathF.Min(look, 4.0f);

        Vec2 forward = Vec2.FromAngle(pose.HeadingRad);
        Vec2 aim = path.SamplePoint(look, out Vec2 tangent);
        Vec2 reference = path.SamplePoint(0, out Vec2 refTan);
        Vec2 delta = aim - pose.Pos;
        float pursuit = 2f * Vec2.Cross(forward, delta) / MathF.Max(2f, delta.LengthSquared);
        if (Vec2.Dot(forward, delta) < 0 && delta.LengthSquared > 4f)
            pursuit = MathF.CopySign(0.45f, pursuit);

        // 融合 Pure Pursuit + 前瞻曲率前馈 + Stanley 横向航向反馈（总增益严格归一，过弯跟线顺滑不震荡）
        float ffCurv = path.SampleSignedCurvature(MathF.Min(look * 0.50f, 4.8f));
        float heading = VehicleModel.WrapAngle((refTan.LengthSquared > 0.1f ? refTan : tangent).Angle - pose.HeadingRad);
        float crossTrack = Vec2.Cross(refTan.LengthSquared > 0.1f ? refTan : tangent, pose.Pos - reference);
        float stanley = heading - MathF.Atan2(0.75f * crossTrack, speed + 2.8f);
        float combinedCurv = 0.76f * pursuit + 0.14f * (stanley / spec.WheelBase) + 0.12f * ffCurv;
        float requested = VehicleModel.WheelSteerForCurvature(combinedCurv, speed, spec);

        // 按车辆真实转向速率释放舵机响应（直道柔顺抗抖，弯道即时入弯）
        float maxRate = MathF.Min(spec.SteerSlewPerSec, 2.8f + 7.0f * MathF.Min(1f, bend * 9f));
        float limited = VehicleModel.MoveTowards(steer, requested, maxRate * dt);

        bool stoppingNow = emergency || target < 0.04f;
        // 预测扫掠长度计入即将加速的速度余量，防止低速满舵回正时满油门冲向近处树木；
        // 若上一帧低速触发了紧急制动，要求前方净空多出 0.65m 释放滞回后再解除制动，
        // 彻底消除“刹车→速度降→扫掠弧缩短→松刹加速→扫掠弧伸长→再急刹”的 30Hz 抽搐震荡。
        float arcSpeed = stoppingNow ? speed : MathF.Max(speed, MathF.Min(target, speed + 1.8f));
        float arc = Math.Clamp(arcSpeed * 0.74f + 2.6f, 3.6f, 10.6f);
        if (brakeLatched && !stoppingNow && speed < 1.2f)
            arc = MathF.Max(arc, MathF.Min(4.65f, arc + 0.38f));
        if (stoppingNow)
        {
            if (speed < 0.28f)
            {
                if (emergency) brakeLatched = true;
                return new DriveCommand(steer = limited, 0, DriveState.Cruising, emergency, allowBreakable: allowBreakable, capReason: emergency ? SpeedCapReason.EmergencyBrake : capReason);
            }
            arc = MathF.Max(0.4f, speed * speed / (2f * VehicleModel.BrakeDeceleration) + speed * dt);
        }
        else if (path.IsBlocked)
        {
            arc = MathF.Min(arc, MathF.Max(2.6f, path.FirstBlockedDistM - 0.6f));
        }

        int arcSteps = Math.Clamp((int)MathF.Ceiling(arc / 0.90f), 6, 12);
        float hard = grid.QueryFootprintClearance(pose.Pos, forward, spec, out float prop);
        if (ArcSafe(pose, grid, limited, arc, arcSteps, hard, prop, allowBreakable, out float limClr))
        {
            if (!emergency) brakeLatched = false;
            target = ApplySteerGripCap(limited, speed, limClr, target, ref capReason);
            return new DriveCommand(steer = limited, target, DriveState.Cruising, emergency, allowBreakable: allowBreakable, capReason: capReason);
        }

        // 若仅因平滑限速滞后导致 limited 未通过验车而 requested 本身安全，直接放行 requested；极窄或大舵角按物理抓地力控速
        if (ArcSafe(pose, grid, requested, arc, arcSteps, hard, prop, allowBreakable, out float reqClr))
        {
            if (!emergency) brakeLatched = false;
            target = ApplySteerGripCap(requested, speed, reqClr, target, ref capReason);
            if (reqClr < 0.36f)
            {
                float reqCurv = MathF.Abs(VehicleModel.Curvature(spec, pose.Speed, requested));
                float tightCap = reqCurv > 0.04f ? MathF.Sqrt(5.0f / reqCurv) : target;
                if (tightCap < target)
                {
                    if (tightCap < target - 0.45f || capReason == SpeedCapReason.None || capReason == SpeedCapReason.RoadCap)
                        capReason = SpeedCapReason.AltSteerCap;
                    target = tightCap;
                }
            }
            return new DriveCommand(steer = requested, target, DriveState.Cruising, emergency, allowBreakable: allowBreakable, capReason: capReason);
        }

        // 树林连续 S 弯或交错路障下，恒定舵角长圆弧会扫到反方向第二棵树；改用闭环走廊跟线推演验证真实变舵轨迹，
        // 若近距安全且整条 S 弯包络全程无碰撞，直接顺滑沿走廊跟线通过，彻底消除林间无故急刹。
        if (!stoppingNow && arc > 3.8f && path.PointCount >= 5 &&
            (!path.IsBlocked || path.FirstBlockedDistM > arc + 1.5f))
        {
            float immArc = MathF.Min(2.4f, arc);
            if (ArcSafe(pose, grid, requested, immArc, 4, hard, prop, allowBreakable, out float immClr) &&
                PathRolloutSafe(pose, grid, path, requested, arc, MathF.Max(speed, 3.0f), hard, prop, allowBreakable, out float rollClr))
            {
                float effClr = MathF.Min(immClr, rollClr);
                if (effClr >= config.HardMargin + 0.04f)
                {
                    brakeLatched = false;
                    target = ApplySteerGripCap(requested, speed, effClr, target, ref capReason);
                    if (effClr < 0.42f)
                    {
                        float tightCap = 5.8f + 12.0f * MathF.Max(0f, effClr - config.HardMargin);
                        if (tightCap < target)
                        {
                            if (tightCap < target - 0.45f || capReason == SpeedCapReason.None || capReason == SpeedCapReason.RoadCap)
                                capReason = SpeedCapReason.AltSteerCap;
                            target = tightCap;
                        }
                    }
                    return new DriveCommand(steer = requested, target, DriveState.Cruising, false, allowBreakable: allowBreakable, capReason: capReason);
                }
            }
        }

        // 滚动预测多候选轨迹评估（Mini-MPC）：沿真实转向过渡曲线扫掠评分，寻找净空充足且最贴合走廊的高速安全舵角
        float bestScore = float.PositiveInfinity, best = limited, bestMinClr = 0f;
        float absCrossTrack = MathF.Abs(crossTrack);
        foreach (float amount in RolloutOffsets)
        for (int sign = -1; sign <= 1; sign += 2)
        for (int absolute = 0; absolute <= 1; absolute++)
        {
            float candidate = Math.Clamp((absolute == 0 ? requested : 0) + sign * amount, -1f, 1f);
            float curvature = VehicleModel.Curvature(spec, pose.Speed, candidate);
            Pose2D end = VehicleModel.StepArc(pose.Pos, pose.HeadingRad, arc, curvature,
                rearAxleOffset: VehicleModel.RearAxleOffset(spec, pose.Speed));
            Vec2 referenceEnd = path.SamplePoint(arc, out Vec2 endTangent);
            float lateral = Vec2.Cross(endTangent, end.Pos - referenceEnd);
            float headingErr = MathF.Abs(VehicleModel.WrapAngle(end.HeadingRad - endTangent.Angle));
            // 上公路/急发卡弯/路口内侧遇障时，禁止 Mini-MPC 选出越跑越偏且大角度背离（> 50°）的逃逸弧冲出路面 10–30m，
            // 同时不干扰高速直道 10–30° 的正常避障绕行
            if (MathF.Abs(candidate - requested) > 0.55f &&
                MathF.Abs(lateral) > MathF.Max(5.2f, absCrossTrack + 1.0f) &&
                headingErr > 0.88f)
            {
                continue;
            }
            float baseScore = 0.55f * MathF.Abs(candidate - requested) + 0.22f * MathF.Abs(candidate - steer) +
                0.32f * MathF.Abs(lateral) + 0.35f * headingErr;
            if (baseScore >= bestScore) continue;
            if (!ArcSafe(pose, grid, candidate, arc, arcSteps, hard, prop, allowBreakable, out float minClr)) continue;
            float clrPenalty = 0.45f * MathF.Max(0f, 0.70f - minClr);
            float score = baseScore + clrPenalty;
            if (score >= bestScore) continue;
            best = candidate;
            bestScore = score;
            bestMinClr = minClr;
        }

        if (float.IsFinite(bestScore))
        {
            if (!emergency) brakeLatched = false;
            // 按实际选中舵角的物理侧向抓地力上限控速，而非机械断崖掉速
            float chosenCurv = MathF.Abs(VehicleModel.Curvature(spec, pose.Speed, best));
            float dev = MathF.Abs(best - requested);
            float physLat = bestMinClr > 0.50f ? 6.0f : 4.6f;
            float altCap = chosenCurv > 0.025f ? MathF.Sqrt(physLat / chosenCurv) : target;
            if (dev > 0.35f)
                altCap = MathF.Min(altCap, MathF.Max(3.8f, target * (1.0f - 0.42f * (dev - 0.35f))));
            if (altCap < target)
            {
                if (altCap < target - 0.45f || capReason == SpeedCapReason.None || capReason == SpeedCapReason.RoadCap)
                    capReason = SpeedCapReason.AltSteerCap;
                target = altCap;
            }
            return new DriveCommand(steer = best, target, DriveState.Cruising, emergency, allowBreakable: allowBreakable, capReason: capReason);
        }

        // 树林/连续 S 弯巡航下，单一恒定曲率长弧（8–10.6m）可能扫到第二个弯的树干：
        // 仅当前方平滑走廊在制动距离之外畅通、非满舵急折、当前速度按保守制动减速度仍可在短于完整长弧的距离内稳妥刹停、
        // 且沿原跟线舵角 requested 在该中短弧内留有充足净空（>= 0.45m）时，平滑降速通过而不触发无故急刹至 0 m/s。
        if (!stoppingNow && arc > 5.8f && speed >= 3.5f && MathF.Abs(requested) < 0.75f &&
            (!path.IsBlocked || path.FirstBlockedDistM > arc + 2.5f))
        {
            float physStopArc = speed * speed / (2f * (VehicleModel.BrakeDeceleration * 0.65f)) + speed * dt + 1.0f;
            if (physStopArc < arc - 0.55f)
            {
                float midArc = Math.Clamp(MathF.Max(arc * 0.62f, physStopArc), 4.8f, arc - 0.40f);
                int midSteps = Math.Clamp((int)MathF.Ceiling(midArc / 0.85f), 6, 10);
                if (ArcSafe(pose, grid, requested, midArc, midSteps, hard, prop, allowBreakable, out float reqMidClr) &&
                    reqMidClr >= 0.45f)
                {
                    brakeLatched = false;
                    float safeStopSpd = MathF.Sqrt(2f * (VehicleModel.BrakeDeceleration * 0.55f) * MathF.Max(0.3f, midArc - 1.40f));
                    float chosenCurv = MathF.Abs(VehicleModel.Curvature(spec, pose.Speed, requested));
                    float curvCap = chosenCurv > 0.025f ? MathF.Sqrt((reqMidClr > 0.60f ? 5.8f : 4.6f) / chosenCurv) : target;
                    float midTarget = MathF.Min(target, MathF.Min(speed, MathF.Min(safeStopSpd, curvCap)));
                    SpeedCapReason midReason = (midTarget < target - 0.45f || capReason == SpeedCapReason.None || capReason == SpeedCapReason.RoadCap)
                        ? SpeedCapReason.AltSteerCap
                        : capReason;
                    return new DriveCommand(steer = requested, midTarget, DriveState.Cruising, false, allowBreakable: allowBreakable, capReason: midReason);
                }
            }
        }

        // 长弧都不通时，寻找安全刹停方向，避免反方向甩车头
        brakeLatched = true;
        float stopping = MathF.Max(0.15f, speed * speed / (2f * VehicleModel.BrakeDeceleration) + speed * dt);
        int stopSteps = Math.Clamp((int)MathF.Ceiling(stopping / 0.85f), 6, 10);
        for (int index = 0; index < RolloutOffsets.Length; index++)
        for (int side = -1; side <= 1; side += 2)
        {
            float candidate = RolloutOffsets[index] * side;
            if (!ArcSafe(pose, grid, candidate, stopping, stopSteps, hard, prop, allowBreakable, out _)) continue;
            return new DriveCommand(steer = candidate, 0, DriveState.Cruising, true, allowBreakable: allowBreakable, capReason: SpeedCapReason.EmergencyBrake);
        }
        return new DriveCommand(steer = limited, 0, DriveState.Cruising, true, allowBreakable: allowBreakable, capReason: SpeedCapReason.EmergencyBrake);
    }

    public DriveCommand Maneuver(Pose2D pose, LocalFineGrid grid, ManeuverPath path, float dt, out bool done)
    {
        done = false;
        AutopilotRouteData rear = path.RearSections[section];
        bool reverse = path.Reverse[section];
        float sign = reverse ? -1f : 1f;
        Vec2 forward = Vec2.FromAngle(pose.HeadingRad);
        Vec2 rearPos = pose.Pos - forward * (0.5f * spec.WheelBase);
        RouteProjection projection = rear.Project(rearPos, sectionProgress - 1.5f, sectionProgress + 5f);
        sectionProgress = MathF.Max(sectionProgress, projection.S);
        float remaining = rear.Length - sectionProgress;
        Vec2 endDelta = rear.Goal - rearPos;
        if (endDelta.Length <= 0.45f || remaining < 0.5f && Vec2.Dot(endDelta, rear.TangentAt(rear.Length)) <= 0.08f)
        {
            if (MathF.Abs(pose.Speed) < 0.28f)
            {
                done = section + 1 == path.RearSections.Length;
                if (!done) { section++; sectionProgress = 0; }
            }
            return new DriveCommand(steer, 0, DriveState.LocalManeuver, allowBreakable: path.AllowBreakable, capReason: SpeedCapReason.Maneuver);
        }

        float baseLook = (!reverse && remaining > 3.0f) ? 1.75f : 1.30f;
        Vec2 aim = rear.PointAt(sectionProgress + Math.Clamp(baseLook + 0.28f * MathF.Abs(pose.Speed), baseLook, 2.55f));
        Vec2 delta = aim - rearPos;
        float curvature = 2f * Vec2.Cross(forward, delta) / MathF.Max(0.22f, delta.LengthSquared);
        float desired = VehicleModel.WheelSteerForCurvature(curvature, pose.Speed, spec);
        float hard = grid.QueryFootprintClearance(pose.Pos, forward, spec, out float prop);
        float clearNow = path.AllowBreakable ? hard : MathF.Min(hard, prop);
        // 倒车与窄缝揉库严格保持低速可控；前向净空充足的开阔绕树弧平稳提速至 4–7.2 m/s，彻底消除脱困后 2.5 m/s 长时间龟爬；
        // 当全局授权穿越可破坏围栏且硬墙净空充足时，给予 5.8 m/s 足够动能一把撞穿道路围栏，避免 2.5 m/s 贴栏推不动。
        float maxSectionSpeed = reverse ? 2.30f : 2.50f;
        if (!reverse && path.AllowBreakable && remaining > 1.5f && hard >= config.HardMargin + 0.18f &&
            prop < config.BreakableMargin + 0.35f && MathF.Abs(desired) < 0.78f)
        {
            maxSectionSpeed = MathF.Max(maxSectionSpeed, 5.8f);
        }
        if (!reverse && remaining > 3.5f && clearNow >= 0.44f && MathF.Abs(desired) < 0.72f)
        {
            float clearFactor = Math.Clamp((clearNow - 0.44f) / 0.46f, 0f, 1f);
            Vec2 curTan = rear.TangentAt(sectionProgress);
            float aheadAlign = remaining > 6.0f
                ? MathF.Min(Vec2.Dot(curTan, rear.TangentAt(sectionProgress + 3.0f)),
                            Vec2.Dot(curTan, rear.TangentAt(sectionProgress + 6.0f)))
                : Vec2.Dot(curTan, rear.TangentAt(sectionProgress + MathF.Min(3.0f, remaining * 0.5f)));
            if (aheadAlign > 0.74f)
            {
                float turnCurv = MathF.Abs(VehicleModel.Curvature(spec, MathF.Max(3.2f, MathF.Abs(pose.Speed)), desired));
                float gripCap = turnCurv > 0.04f ? MathF.Sqrt(4.2f / turnCurv) : 7.4f;
                float straightness = Math.Clamp(1f - MathF.Abs(desired) / 0.72f, 0f, 1f);
                float alignFactor = Math.Clamp((aheadAlign - 0.74f) / 0.22f, 0f, 1f);
                float openCap = 3.2f + (2.3f + 2.0f * straightness * alignFactor) * clearFactor;
                maxSectionSpeed = MathF.Max(maxSectionSpeed, MathF.Min(gripCap, openCap));
            }
        }
        float target = MathF.Min(maxSectionSpeed, MathF.Sqrt(3.2f * MathF.Max(0.07f, remaining - 0.16f)));
        if (pose.Speed * sign < -0.12f)
            return new DriveCommand(steer, 0, DriveState.LocalManeuver, allowBreakable: path.AllowBreakable, capReason: SpeedCapReason.Maneuver);
        float arc = MathF.Min(MathF.Max(0.25f, remaining - 0.2f), MathF.Max(0.42f, MathF.Abs(pose.Speed) * 0.37f + 0.22f));
        float candidate = VehicleModel.Slew(pose.SlewedSteer, desired, spec, dt);
        bool safe = ArcSafe(pose, grid, candidate, sign * arc, 4, hard, prop, path.AllowBreakable, out _, 0.65f);
        if (!safe && ArcSafe(pose, grid, desired, sign * arc, 4, hard, prop, path.AllowBreakable, out _, 0.65f))
        {
            return new DriveCommand(steer = desired, 0, DriveState.LocalManeuver, allowBreakable: path.AllowBreakable, capReason: SpeedCapReason.Maneuver);
        }
        if (!safe)
        {
            float best = float.PositiveInfinity, escape = desired;
            foreach (float value in RolloutOffsets)
            for (int side = -1; side <= 1; side += 2)
            {
                float alternative = value * side;
                float deltaSteer = MathF.Abs(desired - alternative);
                if (deltaSteer >= best || !ArcSafe(pose, grid, alternative, sign * arc, 4, hard, prop, path.AllowBreakable, out _, 0.65f))
                    continue;
                best = deltaSteer;
                escape = alternative;
            }
            if (float.IsFinite(best))
            {
                desired = escape;
                safe = ArcSafe(pose, grid, VehicleModel.Slew(pose.SlewedSteer, escape, spec, dt),
                    sign * arc, 4, hard, prop, path.AllowBreakable, out _, 0.65f);
                target = MathF.Min(target, 1.4f);
            }
        }
        // 多把揉库的非终段在接近墙面时无需死等超时触发整段中止，停稳后顺滑切入下一反向挡位继续完成掉头
        if (!safe && MathF.Abs(pose.Speed) < 0.30f && section + 1 < path.RearSections.Length &&
            path.Reverse[section + 1] != reverse && sectionProgress >= 0.85f && remaining < 2.6f)
        {
            section++;
            sectionProgress = 0;
            return new DriveCommand(steer, 0, DriveState.LocalManeuver, allowBreakable: path.AllowBreakable, capReason: SpeedCapReason.Maneuver);
        }
        return new DriveCommand(steer = desired, safe ? sign * target : 0, DriveState.LocalManeuver, !safe,
            allowBreakable: path.AllowBreakable, capReason: SpeedCapReason.Maneuver);
    }

    private float ApplySteerGripCap(float chosenSteer, float speed, float minClr, float target, ref SpeedCapReason capReason)
    {
        // 仅在极端满舵（> 0.78，如脱困刚切回巡航或大偏航回正）时按真实轮胎侧向极限限速，避免低速满舵猛踩油门推头撞树
        if (MathF.Abs(chosenSteer) <= 0.78f) return target;
        float cmdCurv = MathF.Abs(VehicleModel.Curvature(spec, MathF.Max(speed, 4.0f), chosenSteer));
        if (cmdCurv <= 0.05f) return target;
        float latLimit = minClr > 0.90f ? 6.8f : (minClr > 0.45f ? 5.6f : 4.5f);
        float cap = MathF.Sqrt(latLimit / cmdCurv);
        if (cap < target)
        {
            capReason = SpeedCapReason.Curvature;
            return cap;
        }
        return target;
    }

    private bool ArcSafe(Pose2D pose, LocalFineGrid grid, float candidate, float arc, int steps,
        float startHard, float startProp, bool allowBreakable, out float minClearance, float marginScale = 1f)
    {
        minClearance = LocalFineGrid.ClearanceCap;
        float curvature = VehicleModel.Curvature(spec, pose.Speed, candidate);
        float rear = VehicleModel.RearAxleOffset(spec, pose.Speed);
        float hardFloor = MathF.Min(config.HardMargin * marginScale, startHard);
        float propFloor = MathF.Min(config.BreakableMargin * marginScale, startProp);
        float firstDistance = MathF.CopySign(MathF.Min(MathF.Abs(arc) / steps, 0.25f), arc);
        if (MathF.Min(startHard, startProp) < 1.5f)
        {
            float immediateSteer = VehicleModel.Slew(pose.SlewedSteer, candidate, spec, 1f / 30f);
            float immediateCurvature = VehicleModel.Curvature(spec, pose.Speed, immediateSteer);
            Pose2D first = VehicleModel.StepArc(pose.Pos, pose.HeadingRad, firstDistance, immediateCurvature, rearAxleOffset: rear);
            float fh = grid.QueryFootprintClearance(first.Pos, first.HeadingRad, spec, out float firstProp);
            if (fh < hardFloor - 0.005f || !allowBreakable && firstProp < propFloor - 0.005f) return false;
            minClearance = MathF.Min(minClearance, allowBreakable ? fh : MathF.Min(fh, firstProp));
        }
        for (int step = 1; step <= steps; step++)
        {
            float distance = arc * step / steps;
            float sweptSteer = VehicleModel.Slew(pose.SlewedSteer, candidate, spec, MathF.Abs(distance) /
                (2f * MathF.Max(1f, MathF.Abs(pose.Speed))));
            float sweptCurvature = sweptSteer == candidate ? curvature : VehicleModel.Curvature(spec, pose.Speed, sweptSteer);
            Pose2D sample = VehicleModel.StepArc(pose.Pos, pose.HeadingRad, distance, sweptCurvature, rearAxleOffset: rear);
            float hard = grid.QueryFootprintClearance(sample.Pos, sample.HeadingRad, spec, out float prop);
            if (hard < hardFloor - 0.005f || !allowBreakable && prop < propFloor - 0.005f) return false;
            minClearance = MathF.Min(minClearance, allowBreakable ? hard : MathF.Min(hard, prop));
            hardFloor = MathF.Max(hardFloor, MathF.Min(config.HardMargin, hard));
            propFloor = MathF.Max(propFloor, MathF.Min(config.BreakableMargin, prop));
        }
        return true;
    }

    /// <summary>
    /// 沿平滑局部走廊执行闭环自行车模型前向推演：逐步更新真实舵机转向（含转向速率上限）并检查全车矩形包络净空，
    /// 用于在树林 S 弯与交错路障场景下准确放行需要连续反打方向的安全轨迹，避免被恒定曲率长圆弧误判为必撞。
    /// </summary>
    private bool PathRolloutSafe(Pose2D pose, LocalFineGrid grid, LocalPath path, float firstSteer, float arc,
        float speedRef, float startHard, float startProp, bool allowBreakable, out float minClearance)
    {
        minClearance = LocalFineGrid.ClearanceCap;
        int steps = Math.Clamp((int)MathF.Ceiling(arc / 0.85f), 6, 12);
        float stepLen = arc / steps;
        float stepDt = stepLen / MathF.Max(2.5f, speedRef);
        float rear = VehicleModel.RearAxleOffset(spec, speedRef);
        float hardFloor = MathF.Min(config.HardMargin, startHard);
        float propFloor = MathF.Min(config.BreakableMargin, startProp);
        float look = Math.Clamp(3.6f + 0.36f * speedRef, 3.6f, 8.5f);

        Pose2D sim = pose;
        float simSteer = pose.SlewedSteer;
        float traveled = 0f;
        for (int step = 1; step <= steps; step++)
        {
            float targetSteer;
            if (step == 1)
            {
                targetSteer = firstSteer;
            }
            else
            {
                Vec2 simFwd = Vec2.FromAngle(sim.HeadingRad);
                Vec2 aim = path.SamplePoint(traveled + look, out _);
                Vec2 delta = aim - sim.Pos;
                float ppCurv = 2f * Vec2.Cross(simFwd, delta) / MathF.Max(2f, delta.LengthSquared);
                targetSteer = VehicleModel.WheelSteerForCurvature(ppCurv, speedRef, spec);
            }

            simSteer = VehicleModel.Slew(simSteer, targetSteer, spec, stepDt);
            float k = VehicleModel.Curvature(spec, speedRef, simSteer);
            sim = VehicleModel.StepArc(sim.Pos, sim.HeadingRad, stepLen, k, speedRef, simSteer, rear);
            traveled += stepLen;

            float hard = grid.QueryFootprintClearance(sim.Pos, sim.HeadingRad, spec, out float prop);
            if (hard < hardFloor - 0.005f || (!allowBreakable && prop < propFloor - 0.005f))
                return false;

            minClearance = MathF.Min(minClearance, allowBreakable ? hard : MathF.Min(hard, prop));
            hardFloor = MathF.Max(hardFloor, MathF.Min(config.HardMargin, hard));
            propFloor = MathF.Max(propFloor, MathF.Min(config.BreakableMargin, prop));
        }
        return true;
    }
}
