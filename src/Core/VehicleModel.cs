using System;

namespace ZedZone.BetterAutopilot.Core;

public static class VehicleModel
{
    public const float DegToRad = MathF.PI / 180f;
    public const float BrakeDeceleration = 5.75f;
    public const float ReverseSpeed = 3.6f;

    public static float EffectiveMaxSteerDeg(VehicleSpec spec, float speed)
    {
        float fade = Math.Clamp((MathF.Abs(speed) - 8f) * 0.0625f, 0f, 1f);
        return MathF.Max(1f, spec.MaxSteerDeg * (1f - 0.75f * fade));
    }

    public static float Curvature(VehicleSpec spec, float speed, float steer)
    {
        float k = MathF.Tan(steer * EffectiveMaxSteerDeg(spec, speed) * DegToRad) / MathF.Max(0.5f, spec.WheelBase);
        float absV = MathF.Abs(speed);
        if (absV > 5.5f)
        {
            // 对齐真实轮胎侧向摩擦上限，避免高速前瞻高估极限转弯能力。
            float maxK = 8.2f / (absV * absV);
            if (MathF.Abs(k) > maxK) k = MathF.CopySign(maxK, k);
        }
        return k;
    }

    public static Pose2D StepBicycle(float x, float y, float heading, float speed, float slewedSteer,
        VehicleSpec spec, float dt)
    {
        return StepArc(new Vec2(x, y), heading, speed * dt,
            Curvature(spec, speed, slewedSteer), speed, slewedSteer, RearAxleOffset(spec, speed));
    }

    public static float RearAxleOffset(VehicleSpec spec, float speed)
    {
        float over = MathF.Max(0f, MathF.Abs(speed) - 2.5f);
        return 0.5f * spec.WheelBase / (1f + 0.045f * over * over);
    }

    public static float ShieldHorizon(float speed) => Math.Clamp(speed * speed / 10.4f + 2.3f, 2.5f, 15.5f);

    public static Pose2D StepArc(Vec2 pos, float heading, float distance, float curvature,
        float speed = 0, float steer = 0, float rearAxleOffset = 0f)
    {
        // 用后轴圆弧中点积分再推回车体中心，精确刻画前轮转向车辆的中心横摆与低速倒车轨迹；
        // 有符号的距离同时决定前进和倒车的旋转方向。
        float turn = distance * curvature;
        float half = 0.5f * turn;
        float chord = MathF.Abs(half) < 0.001f ? distance : distance * MathF.Sin(half) / half;
        float nextHeading = WrapAngle(heading + turn);
        Vec2 nextPos = pos + Vec2.FromAngle(heading + half) * chord;
        if (rearAxleOffset != 0f)
            nextPos += (Vec2.FromAngle(nextHeading) - Vec2.FromAngle(heading)) * rearAxleOffset;
        return new Pose2D(nextPos, nextHeading, speed, steer);
    }
    public static float WrapAngle(float angle) => angle > MathF.PI ? angle - 2f * MathF.PI :
        angle < -MathF.PI ? angle + 2f * MathF.PI : angle;
    public static float MoveTowards(float value, float target, float delta) => value + Math.Clamp(target - value, -delta, delta);
    public static float Slew(float current, float target, VehicleSpec spec, float dt) =>
        MoveTowards(current, target, spec.SteerSlewPerSec * dt);

    public static float LongitudinalSpeed(float current, float target, bool emergency, VehicleSpec spec, float dt)
    {
        if (emergency || current * target < 0)
            return MoveTowards(current, 0, BrakeDeceleration * dt);
        float speed = MathF.Abs(current);
        float desired = Math.Clamp(MathF.Abs(target), 0, target < 0 ? ReverseSpeed : spec.MaxSpeed);
        // 滚阻随速度增大；小幅松油靠滑行，明显降速才主动踩刹车。
        float rate = desired > speed ? spec.Acceleration :
            speed - desired < 0.45f && desired > 0 ? 0.35f + 0.36f * speed : BrakeDeceleration;
        return MoveTowards(speed, desired, rate * dt) * (target < 0 || target == 0 && current < 0 ? -1 : 1);
    }

    public static float WheelSteerForCurvature(float curvature, float speed, VehicleSpec spec) =>
        Math.Clamp(MathF.Atan(curvature * spec.WheelBase) / (EffectiveMaxSteerDeg(spec, speed) * DegToRad), -1, 1);

    public static void HullCircles(Vec2 pos, Vec2 forward, VehicleSpec spec, out Vec2 rear, out Vec2 front,
        out float radius)
    {
        radius = spec.Width * 0.5f;
        Vec2 offset = forward * MathF.Max(0, spec.Length * 0.5f - radius);
        rear = pos - offset;
        front = pos + offset;
    }
    public static ObstacleBox HullBox(Pose2D pose, VehicleSpec spec, float margin = 0) =>
        new(pose.Pos, new Vec2(spec.Length + 2 * margin, spec.Width + 2 * margin), pose.HeadingRad);

    public static float SignedDistance(Vec2 point, ObstacleBox box)
    {
        Vec2 local = (point - box.Center).Rotated(box.Cos, -box.Sin);
        float dx = MathF.Abs(local.X) - box.HalfSize.X;
        float dy = MathF.Abs(local.Y) - box.HalfSize.Y;
        float ox = MathF.Max(dx, 0), oy = MathF.Max(dy, 0);
        return MathF.Sqrt(ox * ox + oy * oy) + MathF.Min(MathF.Max(dx, dy), 0);
    }

    public static bool Overlaps(ObstacleBox first, ObstacleBox second) =>
        BoxSeparation(first, second) <= 0;

    public static float BoxSeparation(ObstacleBox first, ObstacleBox second)
    {
        Vec2 offset = second.Center - first.Center;
        Vec2 axisA = first.Axis, axisB = second.Axis;
        float cos = MathF.Abs(Vec2.Dot(axisA, axisB));
        float sin = MathF.Abs(Vec2.Cross(axisA, axisB));
        float alongA = MathF.Abs(Vec2.Dot(offset, axisA)) - first.HalfSize.X - cos * second.HalfSize.X - sin * second.HalfSize.Y;
        float acrossA = MathF.Abs(Vec2.Cross(axisA, offset)) - first.HalfSize.Y - sin * second.HalfSize.X - cos * second.HalfSize.Y;
        float alongB = MathF.Abs(Vec2.Dot(offset, axisB)) - second.HalfSize.X - cos * first.HalfSize.X - sin * first.HalfSize.Y;
        float acrossB = MathF.Abs(Vec2.Cross(axisB, offset)) - second.HalfSize.Y - sin * first.HalfSize.X - cos * first.HalfSize.Y;
        return MathF.Max(MathF.Max(alongA, acrossA), MathF.Max(alongB, acrossB));
    }
}
