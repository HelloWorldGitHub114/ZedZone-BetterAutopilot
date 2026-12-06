using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot.Sim;

internal readonly record struct WorldObstacle(ObstacleBox Box, string Kind, int AttrId = 0)
{
    public bool InitiallyKnown => Kind == "building";
    public bool Structural => InitiallyKnown || Kind is "wall" or "fence" && Box.Hard;
}

internal readonly record struct MapChunk(int Cx, int Cy, int ChunkType, bool HidesMainRoad);

internal sealed class WorldMap
{
    private const int BucketMeter = 16;
    private readonly List<int>[] buckets;
    private readonly int bucketWidth, bucketHeight;
    public int OriginX { get; }
    public int OriginY { get; }
    public int Width { get; }
    public int Height { get; }
    public byte[] RoadTiers { get; }
    public byte[] Streets { get; }
    public WorldObstacle[] Obstacles { get; }
    public Vec2[][] Centerlines { get; }
    public MapChunk[] Chunks { get; }

    public WorldMap(int ox, int oy, int width, int height, byte[] road, byte[] street,
        WorldObstacle[] obstacles, Vec2[][] centerlines, MapChunk[] chunks)
    {
        OriginX = ox; OriginY = oy; Width = width; Height = height;
        RoadTiers = road; Streets = street; Obstacles = obstacles; Centerlines = centerlines; Chunks = chunks;
        bucketWidth = (width + BucketMeter - 1) / BucketMeter;
        bucketHeight = (height + BucketMeter - 1) / BucketMeter;
        buckets = new List<int>[bucketWidth * bucketHeight];
        for (int id = 0; id < obstacles.Length; id++)
        {
            ObstacleBox box = obstacles[id].Box;
            Vec2 min = box.Center - box.Bounds, max = box.Center + box.Bounds;
            for (int yy = BucketY(min.Y); yy <= BucketY(max.Y); yy++)
            for (int xx = BucketX(min.X); xx <= BucketX(max.X); xx++)
                (buckets[yy * bucketWidth + xx] ??= new List<int>()).Add(id);
        }
    }

    public MacroRoadGrid NewMacro() => new(OriginX, OriginY, Width, Height, RoadTiers, Streets);
    public ObstacleQuery NewQuery() => new(this);
    private int BucketX(float x) => Math.Clamp((int)((x - OriginX) / BucketMeter), 0, bucketWidth - 1);
    private int BucketY(float y) => Math.Clamp((int)((y - OriginY) / BucketMeter), 0, bucketHeight - 1);
    public byte TierAt(Vec2 point)
    {
        int xx = (int)MathF.Floor(point.X) - OriginX, yy = (int)MathF.Floor(point.Y) - OriginY;
        if ((uint)xx >= Width || (uint)yy >= Height) return 0;
        int index = yy * Width + xx;
        byte tier = RoadTiers[index];
        return tier >= 2 ? tier : Streets[index] != 0 ? (byte)4 : tier;
    }

    public sealed class ObstacleQuery
    {
        private readonly WorldMap map;
        private readonly int[] seen;
        private int generation;
        public readonly List<int> Ids = new(512);
        internal ObstacleQuery(WorldMap map) { this.map = map; seen = new int[map.Obstacles.Length]; }

        public List<int> At(Vec2 pos, Vec2 extent)
        {
            Ids.Clear();
            generation++;
            int minX = map.BucketX(pos.X - extent.X), maxX = map.BucketX(pos.X + extent.X);
            int minY = map.BucketY(pos.Y - extent.Y), maxY = map.BucketY(pos.Y + extent.Y);
            for (int yy = minY; yy <= maxY; yy++)
            for (int xx = minX; xx <= maxX; xx++)
            {
                List<int> bucket = map.buckets[yy * map.bucketWidth + xx];
                if (bucket == null) continue;
                foreach (int id in bucket)
                {
                    if (seen[id] == generation) continue;
                    seen[id] = generation;
                    Ids.Add(id);
                }
            }
            return Ids;
        }
    }
}

internal sealed class SyntheticMap
{
    private readonly int ox, oy, width, height;
    private readonly byte[] road, streets;
    private readonly List<WorldObstacle> obstacles = new();
    private readonly List<Vec2[]> lines = new();
    private readonly List<MapChunk> chunks = new();

    public SyntheticMap(int ox, int oy, int width, int height)
    {
        this.ox = ox; this.oy = oy; this.width = width; this.height = height;
        road = new byte[width * height]; streets = new byte[road.Length];
    }

    public SyntheticMap Road(byte tier, float fullWidth, params Vec2[] points)
    {
        lines.Add(points);
        float radius = fullWidth * 0.5f;
        for (int i = 1; i < points.Length; i++)
        {
            Vec2 from = points[i - 1], to = points[i], delta = to - from;
            int minX = Math.Max(ox, (int)MathF.Floor(MathF.Min(from.X, to.X) - radius));
            int minY = Math.Max(oy, (int)MathF.Floor(MathF.Min(from.Y, to.Y) - radius));
            int maxX = Math.Min(ox + width - 1, (int)MathF.Ceiling(MathF.Max(from.X, to.X) + radius));
            int maxY = Math.Min(oy + height - 1, (int)MathF.Ceiling(MathF.Max(from.Y, to.Y) + radius));
            for (int yy = minY; yy <= maxY; yy++)
            for (int xx = minX; xx <= maxX; xx++)
            {
                Vec2 point = new(xx + 0.5f, yy + 0.5f);
                Vec2 closest = from + delta * Math.Clamp(Vec2.Dot(point - from, delta) / delta.LengthSquared, 0, 1);
                if ((point - closest).LengthSquared > radius * radius) continue;
                int index = (yy - oy) * width + xx - ox;
                if (tier == 4) streets[index] = 1;
                else road[index] = Math.Max(road[index], tier);
            }
        }
        return this;
    }

    public SyntheticMap Box(float x, float y, float w, float h, string kind, float deg = 0, bool hard = true)
    {
        obstacles.Add(new WorldObstacle(new ObstacleBox(new Vec2(x, y), new Vec2(w, h), deg * VehicleModel.DegToRad, hard), kind));
        return this;
    }
    public SyntheticMap Fence(Vec2 from, Vec2 to, bool segmented = false, bool hard = true)
    {
        Vec2 delta = to - from;
        int count = segmented ? (int)MathF.Ceiling(delta.Length / 4) : 1;
        for (int index = 0; index < count; index++)
        {
            Vec2 pos = from + delta * ((index + 0.5f) / count);
            Box(pos.X, pos.Y, delta.Length / count, 0.30f, "fence", delta.Angle / VehicleModel.DegToRad, hard);
        }
        return this;
    }
    public SyntheticMap ExploredChunk(int cx, int cy, bool hidesMainRoad = false)
    {
        chunks.Add(new MapChunk(cx, cy, 0, hidesMainRoad));
        return this;
    }
    public WorldMap Build() => new(ox, oy, width, height, road, streets, obstacles.ToArray(), lines.ToArray(), chunks.ToArray());
}
