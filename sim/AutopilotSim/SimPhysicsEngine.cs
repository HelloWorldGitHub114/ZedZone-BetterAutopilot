using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot.Sim;

internal sealed record DynamicActor(Vec2 StartPos, Vec2 EndPos, float SpeedMps, float Radius = 0.45f, bool IsHuman = true);

internal sealed class SimPhysicsEngine
{
    public const float Dt = 1f / 30f;
    private const float MaxStepSpeedGain = 1.2f;
    private const float MaxAngularSpeedRad = 540f * VehicleModel.DegToRad;
    private const float Gravity = 9.81f;
    private const float StaticGripCoeff = 1.1f;
    private const float RearGripBias = 1.35f;
    private const float HandbrakeKineticGrip = 0.30f;
    private const float ShiftCutTime = 0.28f;

    private readonly WorldMap map;
    private readonly WorldMap.ObstacleQuery query;
    private readonly VehicleSpec spec;
    private readonly DynamicActor[] actors;
    private readonly List<ObstacleBox> actorBoxes = new(8);
    private Vec2 vel;
    private float omegaRad;
    private bool hardContact;
    private float elapsedTime;
    private int gearIndex = 1;
    private float lastShiftTime = -10f;
    public readonly bool[] RemovedProps;
    public readonly List<int> ScrapedThisStep = new(8);
    public int Collisions { get; private set; }
    public int Scrapes { get; private set; }
    public Pose2D Pose { get; private set; }
    public Vec2 LastImpact { get; private set; }
    public int LastHardObstacle { get; private set; } = -1;

    public SimPhysicsEngine(WorldMap map, Pose2D start, VehicleSpec spec, DynamicActor[] actors = null)
    {
        this.map = map;
        this.spec = spec;
        this.actors = actors;
        Pose = start;
        vel = Vec2.FromAngle(start.HeadingRad) * start.Speed;
        omegaRad = 0f;
        query = map.NewQuery();
        RemovedProps = new bool[map.Obstacles.Length];
    }

    public void GetActiveActorBoxes(List<ObstacleBox> dst)
    {
        dst.Clear();
        if (actors == null || actors.Length == 0) return;
        for (int i = 0; i < actors.Length; i++)
        {
            DynamicActor a = actors[i];
            Vec2 delta = a.EndPos - a.StartPos;
            float dist = delta.Length;
            Vec2 pos = a.StartPos;
            if (dist > 0.05f && a.SpeedMps > 0.01f)
            {
                float halfPeriod = dist / a.SpeedMps;
                float cycle = elapsedTime % (2f * halfPeriod);
                float t = cycle <= halfPeriod ? cycle / halfPeriod : 2f - cycle / halfPeriod;
                pos = Vec2.Lerp(a.StartPos, a.EndPos, t);
            }
            float diam = a.Radius * 2f;
            dst.Add(new ObstacleBox(pos, new Vec2(diam, diam), 0f, hard: a.IsHuman));
        }
    }

    public float LastAccelCmd { get; private set; }
    public bool LastHandbrakeCmd { get; private set; }
    public float LastServiceBrakeCmd { get; private set; }

    public void ApplyManualOverride(Pose2D pose)
    {
        Pose = pose;
        vel = Vec2.FromAngle(pose.HeadingRad) * pose.Speed;
        omegaRad = 0f;
        hardContact = false;
    }

    public void Step(DriveCommand input)
    {
        float signedFwdSpeed = Vec2.Dot(vel, Vec2.FromAngle(Pose.HeadingRad));
        ComputeLongitudinalCommand(
            input.TargetSpeed,
            signedFwdSpeed,
            input.EmergencyBrake,
            out float accel,
            out bool handbrake,
            out float serviceBrake01);
        LastAccelCmd = accel;
        LastHandbrakeCmd = handbrake;
        LastServiceBrakeCmd = serviceBrake01;
        StepActuators(accel, input.SteerCmd, handbrake, serviceBrake01);
    }

    public SafetyShieldResult EvaluateSafetyShield(Pose2D pose, float steerCmd, float targetSpeed, bool allowBreakable)
    {
        float sign = MathF.Abs(pose.Speed) >= 0.15f ? MathF.Sign(pose.Speed) : targetSpeed < 0 ? -1f : 1f;
        bool tightManeuver = MathF.Abs(pose.Speed) < 3.0f && MathF.Abs(steerCmd) > 0.20f;
        float horizon = tightManeuver ? MathF.Min(VehicleModel.ShieldHorizon(pose.Speed), 3.0f) : VehicleModel.ShieldHorizon(pose.Speed);
        Vec2 size = new(spec.Length * 0.96f, tightManeuver ? spec.Width + 0.06f : spec.Width + 0.14f);
        Vec2 forward = Vec2.FromAngle(pose.HeadingRad);
        GetActiveActorBoxes(actorBoxes);
        SafetyShieldResult coarse = Cast(new ObstacleBox(pose.Pos, size, forward), forward * sign, horizon, allowBreakable);
        float curvature = VehicleModel.Curvature(spec, pose.Speed, steerCmd);
        if ((!coarse.HitDetected && (MathF.Abs(pose.Speed) < 1.8f || MathF.Abs(curvature * horizon) < 0.55f)) ||
            (MathF.Abs(steerCmd) <= 0.05f && MathF.Abs(pose.SlewedSteer) <= 0.05f) ||
            MathF.Abs(curvature * horizon) < 0.035f)
            return coarse;
        float rear = VehicleModel.RearAxleOffset(spec, pose.Speed);
        float step = horizon / 4f;
        float speedRef = MathF.Max(1.5f, MathF.Abs(pose.Speed));
        Pose2D start = pose;
        for (int index = 0; index < 4; index++)
        {
            float segMidDist = (index + 0.5f) * step;
            float sweptSteer = VehicleModel.Slew(pose.SlewedSteer, steerCmd, spec, segMidDist / speedRef);
            float segCurv = VehicleModel.Curvature(spec, pose.Speed, sweptSteer);
            Pose2D end = VehicleModel.StepArc(start.Pos, start.HeadingRad, sign * step, segCurv, rearAxleOffset: rear);
            Vec2 chord = end.Pos - start.Pos;
            float distance = chord.Length;
            float heading = start.HeadingRad + 0.5f * VehicleModel.WrapAngle(end.HeadingRad - start.HeadingRad);
            var hit = Cast(new ObstacleBox(start.Pos, size, heading), chord / MathF.Max(distance, 0.001f), distance, allowBreakable);
            if (hit.HitDetected)
                return SafetyShieldResult.FromHit(index * step + step * hit.FreeDistM / MathF.Max(distance, 0.001f), hit.IsHard, hit.IsHuman);
            start = end;
        }
        return new SafetyShieldResult(true, false, false, false, float.PositiveInfinity, float.PositiveInfinity, false);
    }

    private SafetyShieldResult Cast(ObstacleBox hull, Vec2 direction, float distance, bool allowBreakable)
    {
        Vec2 halfTravel = direction * (distance * 0.5f);
        float nearest = float.PositiveInfinity;
        bool hard = false, human = false;
        foreach (int id in query.At(hull.Center + halfTravel,
            hull.Bounds + new Vec2(MathF.Abs(halfTravel.X), MathF.Abs(halfTravel.Y))))
        {
            ObstacleBox obstacle = map.Obstacles[id].Box;
            if (RemovedProps[id] || allowBreakable && !obstacle.Hard) continue;
            float hit = SweepDistance(hull, obstacle, direction, distance);
            if (hit >= nearest) continue;
            nearest = hit;
            hard = obstacle.Hard;
        }
        foreach (ObstacleBox actor in actorBoxes)
        {
            if (!actor.Hard) continue;
            float hit = SweepDistance(hull, actor, direction, distance);
            if (!float.IsFinite(hit) || hit > nearest) continue;
            nearest = hit;
            hard = human = true;
        }
        return float.IsFinite(nearest) ? SafetyShieldResult.FromHit(nearest, hard, human) :
            new SafetyShieldResult(true, false, false, false, float.PositiveInfinity, float.PositiveInfinity, false);
    }

    private static float SweepDistance(ObstacleBox hull, ObstacleBox obstacle, Vec2 direction, float distance)
    {
        // 每个分离轴都给出一段重叠时间；取交集得到连续扫掠的首次碰撞。
        float enter = 0, exit = distance;
        Vec2 offset = obstacle.Center - hull.Center;
        ReadOnlySpan<Vec2> axes = stackalloc Vec2[] { hull.Axis, hull.Axis.Left, obstacle.Axis, obstacle.Axis.Left };
        foreach (Vec2 axis in axes)
        {
            float radius = MathF.Abs(Vec2.Dot(axis, hull.Axis)) * hull.HalfSize.X +
                MathF.Abs(Vec2.Cross(axis, hull.Axis)) * hull.HalfSize.Y +
                MathF.Abs(Vec2.Dot(axis, obstacle.Axis)) * obstacle.HalfSize.X +
                MathF.Abs(Vec2.Cross(axis, obstacle.Axis)) * obstacle.HalfSize.Y;
            float separation = Vec2.Dot(offset, axis), rate = Vec2.Dot(direction, axis);
            if (MathF.Abs(rate) < 1e-5f)
            {
                if (MathF.Abs(separation) > radius) return float.PositiveInfinity;
                continue;
            }
            float near = (separation - radius) / rate, far = (separation + radius) / rate;
            enter = MathF.Max(enter, MathF.Min(near, far));
            exit = MathF.Min(exit, MathF.Max(near, far));
            if (enter > exit) return float.PositiveInfinity;
        }
        return enter;
    }

    public void StepVanillaApplySpeed(
        float targetSpeed,
        float steerCmd,
        bool directAccelMode = false,
        float directAccel = 0f,
        bool directHandbrake = false)
    {
        if (directAccelMode)
        {
            StepActuators(directAccel, steerCmd, directHandbrake, 0f);
            return;
        }

        float signedFwdSpeed = Vec2.Dot(vel, Vec2.FromAngle(Pose.HeadingRad));
        float accel;
        bool handbrake;
        if (targetSpeed < 0.3f)
        {
            if (signedFwdSpeed <= 0.6f)
            {
                accel = 0f;
                handbrake = true;
            }
            else
            {
                accel = -0.5f;
                handbrake = false;
            }
        }
        else
        {
            float top = MathF.Max(1f, spec.MaxSpeed);
            float err = targetSpeed - signedFwdSpeed;
            accel = err < -2f ? 0f : (targetSpeed / top + 0.35f * err);
            if (err < -4f && signedFwdSpeed < 7f)
                accel = -0.35f;
            accel = Math.Clamp(accel, -0.6f, 1.0f);
            handbrake = false;
        }

        StepActuators(accel, steerCmd, handbrake, 0f);
    }

    public void StepActuators(float accel, float steerCmd, bool handbrake, float serviceBrake01 = 0f)
    {
        elapsedTime += Dt;
        float headingRad = Pose.HeadingRad;
        Vec2 fwd = Vec2.FromAngle(headingRad);

        float speedMag = vel.Length;
        float fadeT = Math.Clamp((speedMag - 8f) / 16f, 0f, 1f);
        float steerFade = 1f - 0.75f * fadeT;
        float slewedSteer = VehicleModel.Slew(Pose.SlewedSteer, Math.Clamp(steerCmd, -1f, 1f), spec, Dt);
        float frontSteerRad = slewedSteer * spec.MaxSteerDeg * steerFade * VehicleModel.DegToRad;

        Vec2 prevVel = vel;

        // 1. 滚动阻力与实机 BasicVehicle.UpdateDriving 二值油门 / 换挡断油 / Break 制动
        if (speedMag > 1e-4f && accel == 0f && !handbrake && serviceBrake01 == 0f)
        {
            float dragDecel = 0.35f + 0.36f * speedMag;
            vel -= vel * (MathF.Min(speedMag, dragDecel * Dt) / speedMag);
        }

        float curFwd = Vec2.Dot(vel, fwd);
        if (accel > 0f)
        {
            if (gearIndex == 0)
            {
                gearIndex = 1;
                lastShiftTime = elapsedTime;
            }
            if (elapsedTime - lastShiftTime >= ShiftCutTime)
            {
                if (curFwd >= -0.05f)
                {
                    float headroom = Math.Clamp((spec.MaxSpeed - MathF.Max(0f, curFwd)) / 0.55f, 0f, 1f);
                    float taper = headroom * (2f - headroom);
                    vel += fwd * (spec.Acceleration * taper * Dt);
                }
                else
                {
                    vel += fwd * (spec.Acceleration * Dt);
                }
            }
        }
        else if (accel < 0f)
        {
            if (gearIndex != 0)
            {
                gearIndex = 0;
                lastShiftTime = elapsedTime;
            }
            if (elapsedTime - lastShiftTime >= ShiftCutTime)
            {
                if (curFwd <= 0.05f)
                {
                    float revTop = VehicleModel.ReverseSpeed;
                    float revSpd = MathF.Max(0f, -curFwd);
                    float headroom = Math.Clamp((revTop - revSpd) / MathF.Max(0.8f, revTop * 0.35f), 0f, 1f);
                    float taper = headroom * (2f - headroom);
                    vel -= fwd * (spec.Acceleration * taper * Dt);
                }
                else
                {
                    vel -= fwd * (spec.Acceleration * Dt);
                }
            }
        }

        if (serviceBrake01 > 0f && MathF.Abs(curFwd) > 1e-4f)
        {
            float brakeMag = VehicleModel.BrakeDeceleration * Math.Clamp(serviceBrake01, 0f, 1f) * Dt;
            float dirSign = gearIndex == 0 ? 1f : -1f;
            if ((gearIndex == 0 && curFwd > 0f) || (gearIndex != 0 && curFwd < 0f))
                dirSign = -MathF.Sign(curFwd);
            float maxDelta = dirSign * curFwd < 0f ? MathF.Abs(curFwd) : brakeMag;
            vel += fwd * (dirSign * MathF.Min(maxDelta, brakeMag));
        }

        if (handbrake)
        {
            float postDriveSpd = vel.Length;
            if (postDriveSpd > 1e-4f)
                vel -= vel * (MathF.Min(postDriveSpd, VehicleModel.BrakeDeceleration * Dt) / postDriveSpd);
        }

        Vec2 dvLong = vel - prevVel;
        float dvLongMag = dvLong.Length;
        if (dvLongMag > MaxStepSpeedGain)
            vel = prevVel + dvLong * (MaxStepSpeedGain / dvLongMag);

        // 2. 双轴 2D 刚体侧偏角与轮胎摩擦圆（对齐 Tire.UpdateTire + BasicVehicle）
        float a = 0.5f * spec.WheelBase;
        float b = -0.5f * spec.WheelBase;
        float inertia = (spec.Length * spec.Length + spec.Width * spec.Width) / 12f;

        Vec2 vF = vel + new Vec2(-omegaRad * a * fwd.Y, omegaRad * a * fwd.X);
        Vec2 vR = vel + new Vec2(-omegaRad * b * fwd.Y, omegaRad * b * fwd.X);

        float thetaF = headingRad + frontSteerRad;
        Vec2 latF = new(-MathF.Sin(thetaF), MathF.Cos(thetaF));
        Vec2 latR = new(-fwd.Y, fwd.X);

        float vLatF = Vec2.Dot(vF, latF);
        float vLatR = Vec2.Dot(vR, latR);

        float relax = MathF.Min(0.48f, 0.44f * inertia / (a * a + b * b));
        float muF = StaticGripCoeff * Gravity * steerFade * 0.5f;
        float muR = StaticGripCoeff * Gravity * RearGripBias * steerFade * (handbrake ? HandbrakeKineticGrip : 1.0f) * 0.5f;

        float aLatF = Math.Clamp(-vLatF / Dt * relax, -muF, muF);
        float aLatR = Math.Clamp(-vLatR / Dt * relax, -muR, muR);

        Vec2 forceF = latF * aLatF;
        Vec2 forceR = latR * aLatR;
        vel += (forceF + forceR) * Dt;

        Vec2 rF = fwd * a;
        Vec2 rR = fwd * b;
        float torque = Vec2.Cross(rF, forceF) + Vec2.Cross(rR, forceR);
        omegaRad += (torque / inertia) * Dt;

        // 3. 高速横摆阻尼与静止低速抑制（对齐 BasicVehicle.FixedUpdate）
        if (speedMag > 8f)
        {
            float yawRetain = 1f - 0.10f * fadeT;
            float steadyOmega = curFwd * MathF.Tan(frontSteerRad) / MathF.Max(0.5f, spec.WheelBase);
            omegaRad = steadyOmega + (omegaRad - steadyOmega) * yawRetain;
        }
        if (vel.Length < 0.5f && MathF.Abs(accel) <= 0.01f && MathF.Abs(steerCmd) < 0.05f)
        {
            omegaRad *= 0.1f;
            if (vel.Length < 0.05f && handbrake)
            {
                vel = default;
                omegaRad = 0f;
            }
        }
        omegaRad = Math.Clamp(omegaRad, -MaxAngularSpeedRad, MaxAngularSpeedRad);

        float nextHeading = WrapAngle(headingRad + omegaRad * Dt);
        Vec2 nextPos = Pose.Pos + vel * Dt;
        float nextFwdSpeed = Vec2.Dot(vel, Vec2.FromAngle(nextHeading));
        Pose2D next = new(nextPos, nextHeading, nextFwdSpeed, slewedSteer);

        if (serviceBrake01 > 0f || !handbrake || vel.Length > 0.05f)
        {
            float driveSpeed = Vec2.Dot(vel - (forceF + forceR) * Dt, fwd);
            next = VehicleModel.StepBicycle(Pose.Pos.X, Pose.Pos.Y, headingRad, driveSpeed, slewedSteer, spec, Dt);
            vel = Vec2.FromAngle(next.HeadingRad) * driveSpeed;
        }
        ObstacleBox hull = VehicleModel.HullBox(next, spec);
        ScrapedThisStep.Clear();
        bool hit = false;
        foreach (int id in query.At(hull.Center, hull.Bounds))
        {
            if (RemovedProps[id] || !VehicleModel.Overlaps(hull, map.Obstacles[id].Box)) continue;
            if (map.Obstacles[id].Box.Hard)
            {
                hit = true;
                LastHardObstacle = id;
            }
            else
            {
                RemovedProps[id] = true;
                ScrapedThisStep.Add(id);
                Scrapes++;
            }
        }
        if (actors != null && actors.Length > 0)
        {
            GetActiveActorBoxes(actorBoxes);
            for (int i = 0; i < actorBoxes.Count; i++)
            {
                if (!VehicleModel.Overlaps(hull, actorBoxes[i])) continue;
                if (actorBoxes[i].Hard) hit = true;
            }
        }
        if (hit)
        {
            if (!hardContact) { Collisions++; LastImpact = next.Pos; }
            vel = default;
            omegaRad = 0f;
            Pose = new Pose2D(Pose.Pos, Pose.HeadingRad, 0f, slewedSteer);
        }
        else Pose = next;
        hardContact = hit || hardContact && (handbrake || MathF.Abs(Pose.Speed) < 0.3f);
    }

    private void ComputeLongitudinalCommand(
        float targetSpeed,
        float signedFwdSpeed,
        bool emergencyBrake,
        out float accel,
        out bool handbrake,
        out float serviceBrake01)
    {
        if (emergencyBrake || MathF.Abs(targetSpeed) < 0.20f)
        {
            ComputeServiceBrake(signedFwdSpeed, 1.0f, out accel, out handbrake, out serviceBrake01);
            return;
        }

        if (targetSpeed <= -0.20f)
        {
            if (signedFwdSpeed > 0.22f)
            {
                ComputeServiceBrake(signedFwdSpeed, 0.85f, out accel, out handbrake, out serviceBrake01);
                return;
            }

            float revTarget = -targetSpeed;
            float revSpd = -signedFwdSpeed;
            if (revSpd < revTarget - 0.08f)
            {
                accel = -1f;
                handbrake = false;
                serviceBrake01 = 0f;
            }
            else if (revSpd > revTarget + 0.18f)
            {
                float brakeStrength = Math.Clamp((revSpd - revTarget) * 0.75f, 0.40f, 1.0f);
                ComputeServiceBrake(
                    signedFwdSpeed,
                    brakeStrength,
                    out accel,
                    out handbrake,
                    out serviceBrake01);
            }
            else
            {
                accel = 0f;
                handbrake = false;
                serviceBrake01 = 0f;
            }
            return;
        }

        if (signedFwdSpeed < -0.22f)
        {
            ComputeServiceBrake(signedFwdSpeed, 0.85f, out accel, out handbrake, out serviceBrake01);
            return;
        }

        // 面向二值油门的「满油优先 + 滑行优先 + 精准制动」策略：
        // 1. 目标速度贴近极速时持续满油，不切 PWM 抖动；
        // 2. 巡航段允许略高于目标 0.08 m/s 继续保油，减少滚阻拉低均速；
        // 3. 高速时滚阻自然减速度大（4~5.5 m/s²），优先滑行降速；低中速时收紧制动门槛，确保精准入弯与停靠不冲过头。
        float holdMargin = targetSpeed < 3.5f ? -0.05f : 0.08f;
        float brakeThresh = targetSpeed < 3.5f ? 0.28f : Math.Clamp(0.25f + 0.06f * signedFwdSpeed, 0.28f, 0.85f);
        if (targetSpeed >= spec.MaxSpeed - 0.25f && signedFwdSpeed <= spec.MaxSpeed + 0.6f ||
            signedFwdSpeed < targetSpeed + holdMargin)
        {
            accel = 1f;
            handbrake = false;
            serviceBrake01 = 0f;
        }
        else if (signedFwdSpeed > targetSpeed + brakeThresh)
        {
            float brakeStrength = Math.Clamp((signedFwdSpeed - targetSpeed) * 0.65f, 0.35f, 1.0f);
            ComputeServiceBrake(
                signedFwdSpeed,
                brakeStrength,
                out accel,
                out handbrake,
                out serviceBrake01);
        }
        else
        {
            accel = 0f;
            handbrake = false;
            serviceBrake01 = 0f;
        }
    }

    private void ComputeServiceBrake(
        float signedFwdSpeed,
        float brakeStrength,
        out float accel,
        out bool handbrake,
        out float serviceBrake01)
    {
        accel = 0f;
        float absSpeed = MathF.Abs(signedFwdSpeed);
        bool gearMatchesVelocity =
            (signedFwdSpeed > 0f && gearIndex != 0) ||
            (signedFwdSpeed < 0f && gearIndex == 0);

        if (absSpeed > 1.25f && gearMatchesVelocity)
        {
            serviceBrake01 = Math.Clamp(brakeStrength, 0.15f, 1.0f);
            handbrake = false;
            return;
        }

        serviceBrake01 = 0f;
        handbrake = true;
    }

    private static float WrapAngle(float angle)
    {
        while (angle > MathF.PI) angle -= MathF.Tau;
        while (angle < -MathF.PI) angle += MathF.Tau;
        return angle;
    }
}
