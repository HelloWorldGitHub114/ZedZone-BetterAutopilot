using System.Globalization;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot.Sim;

internal static class SvgReplayWriter
{
    private static readonly string[] RoadColors = { "", "#514637", "#4c5770", "#606e88", "#333945" };
    private static readonly string[] SpeedColors = { "#4ba3e3", "#59b9ac", "#77c66e", "#bdd35f", "#ffd166" };

    public static void Write(string path, SimResult result)
    {
        CultureInfo culture = CultureInfo.InvariantCulture;
        WorldMap map = result.Scenario.Map;
        Vec2 start = result.Scenario.Start.Pos, goal = result.Scenario.Goal;
        float minX = MathF.Min(start.X, goal.X), maxX = MathF.Max(start.X, goal.X);
        float minY = MathF.Min(start.Y, goal.Y), maxY = MathF.Max(start.Y, goal.Y);
        foreach (TracePoint step in result.Trace)
        {
            minX = MathF.Min(minX, step.Pose.Pos.X); maxX = MathF.Max(maxX, step.Pose.Pos.X);
            minY = MathF.Min(minY, step.Pose.Pos.Y); maxY = MathF.Max(maxY, step.Pose.Pos.Y);
        }
        foreach (AutopilotRouteData route in result.Routes)
        foreach (Vec2 point in route.Points)
        {
            minX = MathF.Min(minX, point.X); maxX = MathF.Max(maxX, point.X);
            minY = MathF.Min(minY, point.Y); maxY = MathF.Max(maxY, point.Y);
        }
        minX -= 18; minY -= 18; maxX += 18; maxY += 18;
        float scale = Math.Clamp(MathF.Min(1200 / (maxX - minX), 765 / (maxY - minY)), 0.8f, 11f);
        float X(float x) => 20 + (x - minX) * scale;
        float Y(float y) => 76 + (maxY - y) * scale;
        string Format(FormattableString value) => value.ToString(culture);
        using var writer = new StreamWriter(path);
        float svgWidth = MathF.Ceiling(MathF.Max(1000, X(maxX) + 20));
        float svgHeight = MathF.Ceiling(Y(minY) + 35);
        writer.WriteLine(Format($"<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{svgWidth:F0}\" height=\"{svgHeight:F0}\" viewBox=\"0 0 {svgWidth:F0} {svgHeight:F0}\">"));
        writer.WriteLine(Format($"<rect width=\"{svgWidth:F0}\" height=\"{svgHeight:F0}\" fill=\"#141416\"/>"));
        writer.WriteLine(Format($"<rect width=\"{svgWidth:F0}\" height=\"56\" fill=\"#202127\"/>"));
        writer.WriteLine($"<text x=\"20\" y=\"21\" fill=\"#f1f1f3\" font-family=\"monospace\" font-size=\"15\">{result.Scenario.Name}</text>");
        string status = result.Passed ? "PASS" : "FAIL";
        writer.WriteLine(Format($"<text x=\"20\" y=\"42\" fill=\"#c8cad0\" font-family=\"monospace\" font-size=\"12\">{status} | Dist {result.Distance:F1} m | Time {result.Time:F1} s | AvgSpd {result.AvgSpeed:F2} m/s | Collisions {result.Collisions} | Scrapes {result.Scrapes} | JitterRMS {result.JitterRms:F4} | StepMs {result.StepMs:F3}</text>"));

        int bottom = Math.Max(map.OriginY, (int)MathF.Floor(minY)), top = Math.Min(map.OriginY + map.Height, (int)MathF.Ceiling(maxY));
        int left = Math.Max(map.OriginX, (int)MathF.Floor(minX)), right = Math.Min(map.OriginX + map.Width, (int)MathF.Ceiling(maxX));
        for (int yy = bottom; yy < top; yy++)
        {
            int xx = left;
            while (xx < right)
            {
                int from = xx++;
                byte tier = map.TierAt(new Vec2(from + 0.5f, yy + 0.5f));
                while (xx < right && map.TierAt(new Vec2(xx + 0.5f, yy + 0.5f)) == tier) xx++;
                if (tier == 0) continue;
                writer.WriteLine(Format($"<rect x=\"{X(from):F2}\" y=\"{Y(yy + 1):F2}\" width=\"{(xx - from) * scale:F2}\" height=\"{scale + 0.03f:F2}\" fill=\"{RoadColors[tier]}\"/>"));
            }
        }

        foreach (WorldObstacle obstacle in map.Obstacles)
        {
            ObstacleBox box = obstacle.Box;
            Vec2 point = box.Center, bounds = box.Bounds;
            if (point.X + bounds.X < minX || point.X - bounds.X > maxX ||
                point.Y + bounds.Y < minY || point.Y - bounds.Y > maxY) continue;
            string color = obstacle.Kind switch
            {
                "building" => "#a85448", "fence" => "#e69f45", "tree" => "#3c8a56", "wreck" => "#9d6bd8",
                "vehicle" => "#4ba3e3", _ => "#8e817e"
            };
            float xx = X(point.X), yy = Y(point.Y), angle = -box.Axis.Angle / VehicleModel.DegToRad;
            float width = MathF.Max(0.75f, box.HalfSize.X * 2 * scale), height = MathF.Max(0.75f, box.HalfSize.Y * 2 * scale);
            writer.WriteLine(Format($"<rect x=\"{xx - width / 2:F2}\" y=\"{yy - height / 2:F2}\" width=\"{width:F2}\" height=\"{height:F2}\" transform=\"rotate({angle:F2} {xx:F2} {yy:F2})\" fill=\"{color}\" opacity=\"{(box.Hard ? 0.9f : 0.52f):F2}\"/>"));
        }

        foreach (AutopilotRouteData route in result.Routes)
        {
            writer.Write("<polyline fill=\"none\" stroke=\"#49dafa\" stroke-width=\"1.4\" stroke-dasharray=\"5 5\" opacity=\"0.72\" points=\"");
            foreach (Vec2 point in route.Points) writer.Write(Format($"{X(point.X):F2},{Y(point.Y):F2} "));
            writer.WriteLine("\"/>");
        }
        foreach (ManeuverPath maneuver in result.Maneuvers)
            foreach (ManeuverPoint point in maneuver.Points)
                writer.WriteLine(Format($"<circle cx=\"{X(point.Pos.X):F2}\" cy=\"{Y(point.Pos.Y):F2}\" r=\"1.35\" fill=\"#ffb95b\" opacity=\"0.85\"/>"));
        for (int index = 1; index < result.Trace.Count; index++)
        {
            Pose2D from = result.Trace[index - 1].Pose, to = result.Trace[index].Pose;
            if ((from.Pos - to.Pos).LengthSquared < 0.0025f) continue;
            string color = to.Speed < -0.05f ? "#ff5869" : SpeedColors[Math.Clamp((int)(to.Speed / 3.3f), 0, 4)];
            string dash = to.Speed < -0.05f ? " stroke-dasharray=\"2 2\"" : "";
            writer.WriteLine(Format($"<line x1=\"{X(from.Pos.X):F2}\" y1=\"{Y(from.Pos.Y):F2}\" x2=\"{X(to.Pos.X):F2}\" y2=\"{Y(to.Pos.Y):F2}\" stroke=\"{color}\" stroke-width=\"2.5\" stroke-linecap=\"round\"{dash}/>"));
        }
        writer.WriteLine(Format($"<circle cx=\"{X(start.X):F2}\" cy=\"{Y(start.Y):F2}\" r=\"4\" fill=\"#75e99a\"/><circle cx=\"{X(goal.X):F2}\" cy=\"{Y(goal.Y):F2}\" r=\"5\" fill=\"none\" stroke=\"#ffffff\"/>"));
        Vec2 effective = result.EffectiveGoal;
        if (Vec2.Distance(goal, effective) > 1)
            writer.WriteLine(Format($"<circle cx=\"{X(effective.X):F2}\" cy=\"{Y(effective.Y):F2}\" r=\"4\" fill=\"none\" stroke=\"#ffb95b\"/>"));
        foreach (Impact impact in result.Impacts)
        {
            float xx = X(impact.Position.X), yy = Y(impact.Position.Y);
            writer.WriteLine(Format($"<path d=\"M {xx - 5:F2} {yy - 5:F2} l 10 10 m -10 0 l 10 -10\" stroke=\"{(impact.Hard ? "#ff5468" : "#fcc66c")}\" stroke-width=\"2\"/>"));
        }
        writer.WriteLine("</svg>");
    }
}
