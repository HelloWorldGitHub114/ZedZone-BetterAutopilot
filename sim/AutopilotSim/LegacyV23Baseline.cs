using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot.Sim;

internal sealed class LegacyV23Baseline
{
    private static readonly float[] SensorSteers = { -1, -0.75f, -0.5f, -0.25f, 0, 0.25f, 0.5f, 0.75f, 1 };
    private readonly WorldMap map;
    private readonly WorldMap.ObstacleQuery sensor;
    private readonly VehicleSpec spec;
    private readonly DriveConfig config;
    private float progress, clock, nextStuckCheck = 2.2f, reverseUntil;
    private float reverseSteer;
    private Vec2 lastPosition;
    public AutopilotRouteData Route { get; private set; }

    public LegacyV23Baseline(Scenario scenario, DriveConfig config)
    {
        map = scenario.Map; sensor = map.NewQuery(); spec = scenario.Spec;
        this.config = config; lastPosition = scenario.Start.Pos;
    }

    public void Install(AutopilotRouteData route) { Route = route; progress = 0; }

    public DriveCommand Update(Pose2D pose, bool[] known, bool[] removed)
    {
        if (Route == null) return new DriveCommand(0, 0, DriveState.Failed);
        clock += SimPhysicsEngine.Dt;
        var projection = Route.Project(pose.Pos, progress - 10, progress + 25);
        progress = projection.S;
        float goalDist = Vec2.Distance(pose.Pos, Route.Goal);
        if (goalDist < config.ArrivalRadius && MathF.Abs(pose.Speed) < 0.6f)
            return new DriveCommand(0, 0, DriveState.Arrived);
        if (clock < reverseUntil) return new DriveCommand(reverseSteer, -2.8f, DriveState.LocalManeuver);

        float lookAhead = Math.Clamp(4f + MathF.Abs(pose.Speed) * 0.55f, 4, 13);
        Vec2 aim = Route.PointAt(progress + lookAhead) - pose.Pos;
        Vec2 heading = Vec2.FromAngle(pose.HeadingRad);
        float targetSpeed = MathF.Min(spec.MaxSpeed, config.RoadSpeed(Route.TierAt(progress)));
        targetSpeed = MathF.Min(targetSpeed, MathF.Sqrt(6f * MathF.Max(0, goalDist - config.ArrivalRadius + 0.35f)));
        float purePursuit = VehicleModel.WheelSteerForCurvature(
            2 * Vec2.Cross(heading, aim) / MathF.Max(1, aim.LengthSquared), pose.Speed, spec);
        if (clock >= nextStuckCheck || clock < 0.03f)
        {
            bool stuck = clock >= nextStuckCheck && Vec2.Distance(lastPosition, pose.Pos) < 0.9f;
            if ((stuck || Vec2.Dot(heading, aim.Normalized) < -0.58f) && goalDist > config.ArrivalRadius)
            {
                reverseUntil = clock + 1.45f;
                reverseSteer = purePursuit > 0.01f ? -0.9f : 0.9f;
                return new DriveCommand(reverseSteer, -2.8f, DriveState.LocalManeuver,
                    requestGlobalReplan: stuck && clock > 8);
            }
            nextStuckCheck = clock + 2.2f; lastPosition = pose.Pos;
        }

        float scan = Math.Clamp(2.2f + MathF.Abs(pose.Speed) * 0.43f, 3, 9);
        List<int> nearby = sensor.At(pose.Pos, new Vec2(scan + spec.Length, scan + spec.Length));
        float bestSteer = purePursuit;
        float safe = SensorDistance(pose, purePursuit, scan, nearby, known, removed);
        if (safe < scan)
        {
            float bestScore = float.NegativeInfinity;
            foreach (float steer in SensorSteers)
            {
                float reach = SensorDistance(pose, steer, scan, nearby, known, removed);
                float score = reach - 0.9f * MathF.Abs(steer - purePursuit);
                if (score <= bestScore) continue;
                bestScore = score; safe = reach; bestSteer = steer;
            }
            targetSpeed = MathF.Min(targetSpeed, 0.4f + safe * 1.6f);
        }
        return new DriveCommand(bestSteer, targetSpeed, DriveState.Cruising, safe < 0.85f);
    }

    private float SensorDistance(Pose2D pose, float steer, float length, List<int> nearby, bool[] known, bool[] removed)
    {
        float curvature = VehicleModel.Curvature(spec, pose.Speed, steer);
        for (float step = 1; step <= length; step += 1)
        {
            Pose2D point = VehicleModel.StepArc(pose.Pos, pose.HeadingRad, step, curvature);
            ObstacleBox hull = VehicleModel.HullBox(point, spec);
            foreach (int id in nearby)
                if (!removed[id] && known[id] && VehicleModel.Overlaps(hull, map.Obstacles[id].Box)) return step - 1;
        }
        return length;
    }
}
