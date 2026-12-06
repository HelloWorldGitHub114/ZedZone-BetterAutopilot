using System.IO.Compression;
using System.Text.Json;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot.Sim;

internal static class SaveFixtureLoader
{
    public static string SimDirectory()
    {
        for (var folder = new DirectoryInfo(AppContext.BaseDirectory); folder != null; folder = folder.Parent)
            if (Directory.Exists(Path.Combine(folder.FullName, "fixtures")) &&
                Directory.Exists(Path.Combine(folder.FullName, "AutopilotSim")))
                return folder.FullName;
        return AppContext.BaseDirectory;
    }

    public static WorldMap Load(string filePath)
    {
        using var stream = File.OpenRead(filePath);
        using var gzip = new GZipStream(stream, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(gzip);
        JsonElement root = json.RootElement;
        int ox = root.GetProperty("worldOriginX").GetInt32(), oy = root.GetProperty("worldOriginY").GetInt32();
        int width = root.GetProperty("width").GetInt32(), height = root.GetProperty("height").GetInt32();
        byte[] road = root.GetProperty("roadTierBase64").GetBytesFromBase64();
        byte[] streets = root.GetProperty("streetMaskBase64").GetBytesFromBase64();
        if (width <= 0 || height <= 0 || road.Length != (long)width * height || streets.Length != road.Length ||
            road.Any(tier => tier > 3) || streets.Any(value => value > 1) || root.GetProperty("chunkSize").GetInt32() != 96)
            throw new InvalidDataException("Unexpected fixture dimensions or tile encoding.");
        var chunks = root.GetProperty("chunks").EnumerateArray().Select(chunk => new MapChunk(
            chunk.GetProperty("cx").GetInt32(), chunk.GetProperty("cy").GetInt32(),
            chunk.GetProperty("chunkType").GetInt32(), chunk.GetProperty("hidesMainRoad").GetBoolean())).ToArray();
        WorldObstacle[] obstacles = root.GetProperty("obstacles").EnumerateArray().Select(item => new WorldObstacle(
            new ObstacleBox(new Vec2(item.GetProperty("x").GetSingle(), item.GetProperty("y").GetSingle()),
                new Vec2(item.GetProperty("w").GetSingle(), item.GetProperty("h").GetSingle()),
                item.GetProperty("angleDeg").GetSingle() * VehicleModel.DegToRad, item.GetProperty("hard").GetBoolean()),
            item.GetProperty("kind").GetString(), item.GetProperty("attrId").GetInt32())).ToArray();
        Vec2[][] lines = root.GetProperty("centerlines").EnumerateArray().Select(line => line.EnumerateArray()
            .Select(point => new Vec2(point[0].GetSingle(), point[1].GetSingle())).ToArray()).ToArray();
        return new WorldMap(ox, oy, width, height, road, streets, obstacles, lines, chunks);
    }

    public static IReadOnlyDictionary<string, WorldMap> LoadLabMapOverlay(WorldMap map, string shapesJsonPath)
    {
        var overlays = new Dictionary<string, WorldMap>(StringComparer.Ordinal);
        if (!File.Exists(shapesJsonPath)) return overlays;
        using var stream = File.OpenRead(shapesJsonPath);
        using var json = JsonDocument.Parse(stream);
        var query = map.NewQuery();
        foreach (JsonElement test in json.RootElement.EnumerateArray())
        {
            var replaced = new HashSet<int>();
            var captured = new HashSet<WorldObstacle>();
            var wallCoverage = new Dictionary<int, (Vec2 Min, Vec2 Max)>();
            foreach (JsonElement shape in test.GetProperty("Shapes").EnumerateArray())
            {
                int layer = shape.GetProperty("Layer").GetInt32();
                bool hard = shape.GetProperty("IsHard").GetBoolean();
                bool breakable = shape.GetProperty("IsBreakable").GetBoolean();
                if (shape.GetProperty("IsChar").GetBoolean() || layer is 9 or 10 || !hard && !breakable) continue;
                string name = shape.GetProperty("Name").GetString() ?? "";
                Vec2 min = new(shape.GetProperty("MinX").GetSingle(), shape.GetProperty("MinY").GetSingle());
                Vec2 max = new(shape.GetProperty("MaxX").GetSingle(), shape.GetProperty("MaxY").GetSingle());
                Vec2 center = (min + max) * 0.5f, size = max - min;
                if (size.X < 0.01f || size.Y < 0.01f) continue;
                string kind = name.Contains("围栏") ? "fence" : name.Contains("Tilemap_Wall") ? "building" :
                    name.Contains("树") ? "tree" : name.Contains("残骸") || name.Contains("Vehicle") ? "vehicle" :
                    breakable ? "prop" : "solid";
                if (kind == "building")
                {
                    int instance = shape.GetProperty("InstanceId").GetInt32();
                    if (wallCoverage.TryGetValue(instance, out var coverage))
                    {
                        min = new Vec2(MathF.Min(min.X, coverage.Min.X), MathF.Min(min.Y, coverage.Min.Y));
                        max = new Vec2(MathF.Max(max.X, coverage.Max.X), MathF.Max(max.Y, coverage.Max.Y));
                    }
                    wallCoverage[instance] = (min, max);
                    min = center - size * 0.5f;
                    max = center + size * 0.5f;
                }
                foreach (int id in query.At(center, size * 0.5f + new Vec2(1, 1)))
                {
                    WorldObstacle source = map.Obstacles[id];
                    if (source.Kind != kind && !(kind == "fence" && source.AttrId == 410)) continue;
                    Vec2 extent = source.Box.Bounds;
                    Vec2 low = source.Box.Center - extent, high = source.Box.Center + extent;
                    float intersection = MathF.Max(0, MathF.Min(high.X, max.X) - MathF.Max(low.X, min.X)) *
                        MathF.Max(0, MathF.Min(high.Y, max.Y) - MathF.Max(low.Y, min.Y));
                    float union = size.X * size.Y + 4f * extent.X * extent.Y - intersection;
                    if (intersection >= union * 0.55f ||
                        (source.Box.Center - center).LengthSquared <= 0.25f &&
                        MathF.Abs(2f * extent.X - size.X) <= 0.8f && MathF.Abs(2f * extent.Y - size.Y) <= 0.8f)
                        replaced.Add(id);
                }
                captured.Add(new WorldObstacle(new ObstacleBox(center, size, 0f, hard && !breakable),
                    kind, name == "道路围栏" ? 410 : 0));
            }
            // 只有录制了该测试区域的地图使用实测形状，其他场景仍共享原始存档。
            // Tilemap 的存档占地是整栋填充，录制的薄墙和门洞才是该区域的碰撞边界。
            foreach (var (min, max) in wallCoverage.Values)
                foreach (int id in query.At((min + max) * 0.5f, (max - min) * 0.5f))
                {
                    var source = map.Obstacles[id];
                    Vec2 center = source.Box.Center;
                    if (source.Kind == "building" && center.X >= min.X - 0.5f && center.X <= max.X + 0.5f &&
                        center.Y >= min.Y - 0.5f && center.Y <= max.Y + 0.5f)
                        replaced.Add(id);
                }
            WorldObstacle[] obstacles = map.Obstacles.Where((_, index) => !replaced.Contains(index)).Concat(captured).ToArray();
            overlays.Add(test.GetProperty("TestId").GetString(), new WorldMap(map.OriginX, map.OriginY,
                map.Width, map.Height, map.RoadTiers, map.Streets, obstacles, map.Centerlines, map.Chunks));
        }
        return overlays;
    }
}
