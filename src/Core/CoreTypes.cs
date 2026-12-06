using System;
using System.Collections.Generic;

namespace ZedZone.BetterAutopilot.Core;

public readonly struct Vec2
{
    public readonly float X, Y;
    public Vec2(float x, float y) { X = x; Y = y; }
    public float LengthSquared => Dot(this, this);
    public float Length => MathF.Sqrt(LengthSquared);
    public float Angle => MathF.Atan2(Y, X);
    public Vec2 Normalized => LengthSquared > 1e-10f ? this / Length : default;
    public Vec2 Left => new(-Y, X);
    public Vec2 Rotated(float angle) => Rotated(MathF.Cos(angle), MathF.Sin(angle));
    public Vec2 Rotated(float cos, float sin) => new(X * cos - Y * sin, X * sin + Y * cos);
    public static Vec2 FromAngle(float angle) => new(MathF.Cos(angle), MathF.Sin(angle));
    public static float Dot(Vec2 a, Vec2 b) => a.X * b.X + a.Y * b.Y;
    public static float Cross(Vec2 a, Vec2 b) => a.X * b.Y - a.Y * b.X;
    public static float Distance(Vec2 a, Vec2 b) => (a - b).Length;
    public static Vec2 Lerp(Vec2 a, Vec2 b, float t) => a + (b - a) * t;
    public static Vec2 operator +(Vec2 a, Vec2 b) => new(a.X + b.X, a.Y + b.Y);
    public static Vec2 operator -(Vec2 a, Vec2 b) => new(a.X - b.X, a.Y - b.Y);
    public static Vec2 operator -(Vec2 a) => new(-a.X, -a.Y);
    public static Vec2 operator *(Vec2 a, float b) => new(a.X * b, a.Y * b);
    public static Vec2 operator /(Vec2 a, float b) => new(a.X / b, a.Y / b);
    public override string ToString() => $"({X:0.0}, {Y:0.0})";
}

public readonly struct Pose2D
{
    public readonly Vec2 Pos;
    public readonly float HeadingRad, Speed, SlewedSteer;
    public Pose2D(Vec2 pos, float headingRad, float speed = 0, float slewedSteer = 0)
    {
        Pos = pos; HeadingRad = headingRad; Speed = speed; SlewedSteer = slewedSteer;
    }
}

public readonly struct ObstacleBox
{
    public readonly Vec2 Center, HalfSize;
    public readonly float Cos, Sin;
    public readonly bool Hard;
    public ObstacleBox(Vec2 center, Vec2 fullSize, float headingRad, bool hard = true)
        : this(center, fullSize, Vec2.FromAngle(headingRad), hard) { }
    internal ObstacleBox(Vec2 center, Vec2 fullSize, Vec2 axis, bool hard = true)
    {
        Center = center; HalfSize = fullSize * 0.5f;
        Cos = axis.X; Sin = axis.Y; Hard = hard;
    }
    public Vec2 Axis => new(Cos, Sin);
    public Vec2 Bounds => new(MathF.Abs(Cos) * HalfSize.X + MathF.Abs(Sin) * HalfSize.Y,
        MathF.Abs(Sin) * HalfSize.X + MathF.Abs(Cos) * HalfSize.Y);
}

public readonly struct VehicleSpec
{
    public readonly float Length, Width, WheelBase, MaxSteerDeg, SteerSlewPerSec, MaxSpeed, Acceleration;
    public VehicleSpec(float length, float width, float wheelBase, float maxSteerDeg,
        float steerSlewPerSec, float maxSpeed, float acceleration = 6f)
    {
        Length = length; Width = width; WheelBase = wheelBase; MaxSteerDeg = maxSteerDeg;
        SteerSlewPerSec = steerSlewPerSec; MaxSpeed = maxSpeed; Acceleration = acceleration;
    }
    public static VehicleSpec Sedan => new(4.4f, 1.8f, 2.65f, 26f, 3.0f, 20f, 6.5f);
    public static VehicleSpec ElectricVan => new(4.4f, 2.0f, 3.0f, 32f, 30f, 11.0f, 6.55f);
    public static VehicleSpec CamperVan => new(5.4f, 2.1f, 3.15f, 28f, 3.0f, 11.0f, 5.5f);
    public static VehicleSpec Pickup => new(4.8f, 1.9f, 2.95f, 28f, 3.0f, 18f, 6f);
    public static VehicleSpec Truck => new(5.7f, 2.2f, 3.55f, 30f, 3.0f, 14.5f, 5.5f);
}

public sealed class DriveConfig
{
    public float HighwaySpeed { get; init; } = 20.0f;
    public float SecondarySpeed { get; init; } = 18.0f;
    public float StreetSpeed { get; init; } = 16.0f;
    public float DirtSpeed { get; init; } = 14.0f;
    public float FieldSpeed { get; init; } = 12.5f;
    public float LateralAcceleration { get; init; } = 5.2f;
    public float PlanningBrake { get; init; } = 4.65f;
    public float HardMargin { get; init; } = 0.22f;
    public float BreakableMargin { get; init; } = 0.24f;
    public float ArrivalRadius { get; init; } = 2.5f;
    public float NearbyArrivalRadius { get; init; } = 26f;
    public float SteeringChangeWeight { get; init; } = 1.15f;
    public float SteeringWeight { get; init; } = 0.18f;
    public float ClearanceWeight { get; init; } = 0.6f;
    public float MayPassPropMargin { get; init; } = 0.10f;
    public float RoadSpeed(byte tier) => tier switch
    {
        3 => HighwaySpeed, 2 => SecondarySpeed, 4 => StreetSpeed, 1 => DirtSpeed, _ => FieldSpeed
    };
}

public enum DriveState { Idle, Cruising, LocalManeuver, GlobalReplan, Arrived, Failed }

public enum SpeedCapReason : byte
{
    None,
    RoadCap,
    Curvature,
    HairpinClearance,
    StationClearance,
    CorridorBlocked,
    Arrival,
    Shield,
    HeadingAlign,
    OffRoute,
    TightGapSpiral,
    AltSteerCap,
    Maneuver,
    EmergencyBrake
}

public readonly struct SafetyShieldResult
{
    public readonly bool Active, HitDetected, IsHard, IsHuman;
    public readonly float FreeDistM, MaxSafeSpeed;
    public readonly bool EmergencyBrake;

    public SafetyShieldResult(bool active, bool hitDetected, bool isHard, bool isHuman,
        float freeDistM, float maxSafeSpeed, bool emergencyBrake)
    {
        Active = active;
        HitDetected = hitDetected;
        IsHard = isHard;
        IsHuman = isHuman;
        FreeDistM = freeDistM;
        MaxSafeSpeed = maxSafeSpeed;
        EmergencyBrake = emergencyBrake;
    }

    public static SafetyShieldResult FromHit(float distance, bool hard, bool human) =>
        new(true, true, hard, human, MathF.Max(0, distance),
            MathF.Sqrt(10f * MathF.Max(0, distance - 0.35f)), human ? distance < 1.2f : distance < 0.32f);
}

public readonly struct DriveCommand
{
    public readonly float SteerCmd, TargetSpeed;
    public readonly bool EmergencyBrake, RequestGlobalReplan, Arrived, Failed, ShouldPenalizeJam;
    public readonly bool AllowBreakable;
    public readonly Vec2 SuggestedReplanGoal;
    public readonly DriveState DebugState;
    public readonly SpeedCapReason CapReason;
    public DriveCommand(float steerCmd, float targetSpeed, DriveState state, bool emergencyBrake = false,
        bool requestGlobalReplan = false, Vec2 suggestedReplanGoal = default, bool shouldPenalizeJam = false,
        bool allowBreakable = false, SpeedCapReason capReason = SpeedCapReason.None)
    {
        SteerCmd = Math.Clamp(steerCmd, -1, 1); TargetSpeed = targetSpeed; DebugState = state;
        EmergencyBrake = emergencyBrake; RequestGlobalReplan = requestGlobalReplan;
        SuggestedReplanGoal = suggestedReplanGoal;
        ShouldPenalizeJam = shouldPenalizeJam;
        AllowBreakable = allowBreakable;
        CapReason = capReason;
        Arrived = state == DriveState.Arrived; Failed = state == DriveState.Failed;
    }
}

public readonly struct RouteProjection
{
    public readonly float S, DistanceSquared;
    public readonly int Segment;
    public readonly Vec2 Pos, Tangent;
    public RouteProjection(float s, float distanceSquared, int segment, Vec2 pos, Vec2 tangent)
    { S = s; DistanceSquared = distanceSquared; Segment = segment; Pos = pos; Tangent = tangent; }
}

public sealed class AutopilotRouteData
{
    private readonly Vec2[] points, tangents;
    private readonly byte[] tiers;
    private readonly float[] lengths, inverseLength;
    public IReadOnlyList<Vec2> Points => points;
    public IReadOnlyList<byte> RoadTiers => tiers;
    public IReadOnlyList<float> ArcLengths => lengths;
    public Vec2 Goal => points[^1];
    public float Length => lengths[^1];
    public float EstimatedSeconds { get; }
    /// <summary>
    /// 仅当全局规划 Pass 1 穷尽整图确认不存在免破障通路，且 Pass 2 规划出穿越可撞碎护栏/木栅栏的脱困路线时为 true，
    /// 允许局部混合 A* 在无法绕行时破开该单处薄护栏，杜绝在被残骸封死两端的长护栏公路内死锁。
    /// </summary>
    public bool AllowBreakableCrossing { get; set; }

    public AutopilotRouteData(Vec2[] points, byte[] roadTiers, float estimatedSeconds = 0, bool allowBreakableCrossing = false)
    {
        if (points.Length < 2 || roadTiers.Length != points.Length)
            throw new ArgumentException("A route requires at least two points and one tier per point.");
        this.points = (Vec2[])points.Clone();
        tiers = (byte[])roadTiers.Clone();
        EstimatedSeconds = estimatedSeconds;
        AllowBreakableCrossing = allowBreakableCrossing;
        lengths = new float[points.Length];
        tangents = new Vec2[points.Length - 1];
        inverseLength = new float[tangents.Length];
        for (int index = 0; index < tangents.Length; index++)
        {
            Vec2 delta = points[index + 1] - points[index];
            float length = delta.Length;
            lengths[index + 1] = lengths[index] + length;
            inverseLength[index] = 1f / MathF.Max(length, 1e-5f);
            tangents[index] = delta * inverseLength[index];
        }
    }

    public int SegmentAt(float s)
    {
        int index = Array.BinarySearch(lengths, s);
        return Math.Clamp(index >= 0 ? index : ~index - 1, 0, tangents.Length - 1);
    }
    public Vec2 PointAt(float s)
    {
        int index = SegmentAt(s);
        return Vec2.Lerp(points[index], points[index + 1], Math.Clamp((s - lengths[index]) * inverseLength[index], 0, 1));
    }
    public Vec2 TangentAt(float s) => tangents[SegmentAt(s)];
    public byte TierAt(float s) => tiers[SegmentAt(s)];

    public RouteProjection Project(Vec2 pos, float minS = 0, float maxS = float.MaxValue)
    {
        int start = SegmentAt(minS), end = SegmentAt(maxS);
        return ProjectSegments(pos, start, end);
    }

    public RouteProjection ProjectSegments(Vec2 pos, int start, int end)
    {
        float best = float.PositiveInfinity, bestS = 0;
        int bestIndex = 0;
        Vec2 bestPos = default;
        for (int index = Math.Max(0, start); index <= Math.Min(end, tangents.Length - 1); index++)
        {
            Vec2 offset = pos - points[index];
            float along = Math.Clamp(Vec2.Dot(offset, tangents[index]), 0, lengths[index + 1] - lengths[index]);
            Vec2 closest = points[index] + tangents[index] * along;
            float dist = (pos - closest).LengthSquared;
            if (dist >= best) continue;
            best = dist; bestS = lengths[index] + along; bestIndex = index; bestPos = closest;
        }
        return new RouteProjection(bestS, best, bestIndex, bestPos, tangents[bestIndex]);
    }
}
