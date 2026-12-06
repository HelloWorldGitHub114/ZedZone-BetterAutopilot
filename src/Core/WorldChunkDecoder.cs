using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Numerics;

namespace ZedZone.BetterAutopilot.Core;

public struct WorldCellInfo
{
    public byte HardTiles;
    public byte BreakableTiles;
    public byte StreetTiles;
    public byte EdgeBits;     // bit2 (0x04)=North boundary wall, bit3 (0x08)=East boundary wall
    public byte WallFlags;    // bit0 (0x01)=Solid linear wall/fence, bit1 (0x02)=Breakable linear fence/guardrail
    public byte VehicleCount;
    public ushort HardMask;      // 4x4 (16-bit) 1m 精细硬结构障碍掩码（建筑/残骸/停放车/实墙/大件硬结构，不含独立单树）
    public ushort BreakableMask; // 4x4 (16-bit) 1m 精细线性可破坏护栏/围栏占用掩码（行优先 bit = (ly<<2)|lx）
    public bool HasVehicle;
    public bool HasWreck;
    public bool HasAccidentPlan;
    public bool HidesMainRoad;
}

public readonly struct TerrainAttrSpec
{
    public readonly bool HasCollision;
    public readonly bool IsBreakable;
    public readonly float Width;
    public readonly float Height;

    public TerrainAttrSpec(bool hasCollision, bool isBreakable, float width, float height)
    {
        HasCollision = hasCollision;
        IsBreakable = isBreakable;
        Width = width;
        Height = height;
    }
}

public sealed class WorldKnowledgeSnapshot
{
    private readonly Dictionary<long, WorldCellInfo> _cells;
    private readonly HashSet<long> _exploredChunks;

    public long Revision { get; }
    public int CellCount => _cells.Count;
    public IReadOnlyDictionary<long, WorldCellInfo> Cells => _cells;
    public IReadOnlyCollection<long> ExploredChunks => _exploredChunks;
    public bool HasExploredChunkIndex => _exploredChunks != null && _exploredChunks.Count > 0;

    public WorldKnowledgeSnapshot(Dictionary<long, WorldCellInfo> cells, HashSet<long> exploredChunks = null, long revision = 0)
    {
        _cells = cells;
        _exploredChunks = exploredChunks;
        Revision = revision;
    }

    public static long PackCellKey(int gx, int gy) => ((long)gx << 32) | (uint)gy;

    public bool IsChunkExplored(int cx, int cy) =>
        _exploredChunks != null && _exploredChunks.Contains(PackCellKey(cx, cy));

    public bool IsChunkExploredWorld(float worldX, float worldY)
    {
        if (_exploredChunks == null || _exploredChunks.Count == 0) return false;
        int cx = (int)MathF.Floor((worldX + 48f) / WorldChunkDecoder.ChunkSize);
        int cy = (int)MathF.Floor((worldY + 48f) / WorldChunkDecoder.ChunkSize);
        return _exploredChunks.Contains(PackCellKey(cx, cy));
    }

    public bool TryGetCellGrid(int gx, int gy, out WorldCellInfo info) =>
        _cells.TryGetValue(PackCellKey(gx, gy), out info);

    public bool TryGetCellWorld(float worldX, float worldY, out WorldCellInfo info)
    {
        int gx = (int)MathF.Floor(worldX * 0.25f);
        int gy = (int)MathF.Floor(worldY * 0.25f);
        return _cells.TryGetValue(PackCellKey(gx, gy), out info);
    }

    // 已生成的实体残骸/车辆/实墙在具备 1m 精细掩码（HardMask != 0）时严格按 4x4 拓扑判定，
    // 防止单个靠边车残骸把整片 8m x 8m 公路误封成实墙；未写掩码的旧路径沿用保守回退。
    public static bool IsHardBlockedCell(in WorldCellInfo wc, bool isRoad)
    {
        if (wc.HardMask != 0)
        {
            int cnt = BitOperations.PopCount(wc.HardMask);
            if (cnt >= (isRoad ? 7 : 5)) return true;
            if (!isRoad && (wc.HasWreck || wc.HasVehicle)) return true;
            if (cnt >= 3 && LiveGridDownsampler.IsBisected4x4(wc.HardMask, cnt)) return true;
            return (wc.WallFlags & 0x01) != 0 || wc.HardTiles >= (isRoad ? 10 : 8);
        }
        return wc.HasWreck || wc.HasVehicle || (wc.WallFlags & 0x01) != 0 || wc.HardTiles >= (isRoad ? 10 : 8);
    }

    /// <summary>
    /// 判定 4m 格内部是否被可破坏护栏/围栏真正阻断：
    /// 公路格（isRoad=true）严格复用 16-bit 4 连通分割判定，避免路肩护栏仅蹭到 3-4 格就被误封；
    /// 野外/院落非道路格（isRoad=false）在占用 >= 3 格围栏时即判定阻断，防止在院墙夹缝与残骸间误钻 2.6m 死缝。
    /// </summary>
    public static bool IsBreakableBarrierCell(in WorldCellInfo wc, bool isRoad = false)
    {
        if (wc.BreakableMask != 0)
        {
            int cnt = BitOperations.PopCount(wc.BreakableMask);
            if (cnt >= (isRoad ? 7 : 3)) return true;
            if (cnt >= 3 && LiveGridDownsampler.IsBisected4x4(wc.BreakableMask, cnt)) return true;
            return false;
        }
        return ((wc.WallFlags & 0x02) != 0 && wc.BreakableTiles >= 2) || wc.BreakableTiles >= 3;
    }

    public ushort GetHardMaskCell(int gx, int gy) =>
        TryGetCellGrid(gx, gy, out var wc) ? wc.HardMask : (ushort)0;

    public bool HasHardOnNorthSeam(int gx, int gy)
    {
        ushort m0 = GetHardMaskCell(gx, gy);
        ushort mN = GetHardMaskCell(gx, gy + 1);
        return (((m0 >> 12) & 0xF) | (mN & 0xF)) != 0;
    }

    public bool HasHardOnEastSeam(int gx, int gy)
    {
        ushort m0 = GetHardMaskCell(gx, gy);
        ushort mE = GetHardMaskCell(gx + 1, gy);
        return ((m0 & 0x8888) | (mE & 0x1111)) != 0;
    }

    public ushort GetBreakableMaskCell(int gx, int gy) =>
        TryGetCellGrid(gx, gy, out var wc) ? wc.BreakableMask : (ushort)0;

    /// <summary>
    /// 返回第 (gx, gy) 格的合并 1m 结构性掩码（硬结构 HardMask | 可破坏护栏 BreakableMask），与 LiveGridDownsampler.BitStruct 1:1 对应。
    /// </summary>
    public ushort GetStructMaskCell(int gx, int gy) =>
        TryGetCellGrid(gx, gy, out var wc) ? (ushort)(wc.HardMask | wc.BreakableMask) : (ushort)0;

    /// <summary>
    /// 检查指定 4m 格的合并 1m 结构掩码是否存在内部行/列夹窄（含跨格 1m 接缝连续性，保留 >= 2m 窄门洞）。
    /// </summary>
    public bool HasStructInteriorPinch(int gx, int gy, ushort mask)
    {
        if (mask == 0) return false;
        int cnt = BitOperations.PopCount(mask);
        if (cnt < 3) return false;

        int r1Cnt = BitOperations.PopCount((uint)(mask & 0x00F0));
        int r2Cnt = BitOperations.PopCount((uint)(mask & 0x0F00));
        if (r1Cnt >= 3 && !LiveGridDownsampler.HasTwoWideOpeningInSeam(GetStructRowClearMask(gx, gy, 1, mask))) return true;
        if (r2Cnt >= 3 && !LiveGridDownsampler.HasTwoWideOpeningInSeam(GetStructRowClearMask(gx, gy, 2, mask))) return true;
        if (r1Cnt >= 1 && r2Cnt >= 1 &&
            !LiveGridDownsampler.HasThreeWideOpeningInSeam(GetStructRowClearMask(gx, gy, 1, mask)) &&
            !LiveGridDownsampler.HasThreeWideOpeningInSeam(GetStructRowClearMask(gx, gy, 2, mask)))
            return true;

        int c1Cnt = BitOperations.PopCount((uint)(mask & 0x2222));
        int c2Cnt = BitOperations.PopCount((uint)(mask & 0x4444));
        if (c1Cnt >= 3 && !LiveGridDownsampler.HasTwoWideOpeningInSeam(GetStructColClearMask(gx, gy, 1, mask))) return true;
        if (c2Cnt >= 3 && !LiveGridDownsampler.HasTwoWideOpeningInSeam(GetStructColClearMask(gx, gy, 2, mask))) return true;
        if (c1Cnt >= 1 && c2Cnt >= 1 &&
            !LiveGridDownsampler.HasThreeWideOpeningInSeam(GetStructColClearMask(gx, gy, 1, mask)) &&
            !LiveGridDownsampler.HasThreeWideOpeningInSeam(GetStructColClearMask(gx, gy, 2, mask)))
            return true;

        return false;
    }

    private int GetStructRowClearMask(int gx, int gy, int row, ushort m0)
    {
        int shift = row * 4;
        ushort mW = GetStructMaskCell(gx - 1, gy);
        ushort mE = GetStructMaskCell(gx + 1, gy);
        int clear = 0;
        if (((mW >> (shift + 3)) & 1) == 0) clear |= 1 << 0;
        for (int c = 0; c < 4; c++)
            if (((m0 >> (shift + c)) & 1) == 0) clear |= 1 << (c + 1);
        if (((mE >> shift) & 1) == 0) clear |= 1 << 5;
        return clear;
    }

    private int GetStructColClearMask(int gx, int gy, int col, ushort m0)
    {
        ushort mS = GetStructMaskCell(gx, gy - 1);
        ushort mN = GetStructMaskCell(gx, gy + 1);
        int clear = 0;
        if (((mS >> (12 + col)) & 1) == 0) clear |= 1 << 0;
        for (int r = 0; r < 4; r++)
            if (((m0 >> (r * 4 + col)) & 1) == 0) clear |= 1 << (r + 1);
        if (((mN >> col) & 1) == 0) clear |= 1 << 5;
        return clear;
    }

    /// <summary>
    /// 判定 (gx, gy) 与北邻 (gx, gy+1) 接缝是否被结构障碍/护栏封死（不存在 >= 2m 通车开口）。
    /// </summary>
    public bool IsStructNorthSeamBlocked(int gx, int gy)
    {
        ushort m0 = GetStructMaskCell(gx, gy);
        ushort mN = GetStructMaskCell(gx, gy + 1);
        int top0 = (m0 >> 12) & 0xF;
        int botN = mN & 0xF;
        if ((top0 | botN) == 0) return false;

        ushort mW = GetStructMaskCell(gx - 1, gy);
        ushort mNW = GetStructMaskCell(gx - 1, gy + 1);
        ushort mE = GetStructMaskCell(gx + 1, gy);
        ushort mNE = GetStructMaskCell(gx + 1, gy + 1);

        int clear = 0;
        if ((((mW >> 15) | (mNW >> 3)) & 1) == 0) clear |= 1 << 0;
        int mid = top0 | botN;
        for (int c = 0; c < 4; c++)
            if (((mid >> c) & 1) == 0) clear |= 1 << (c + 1);
        if ((((mE >> 12) | mNE) & 1) == 0) clear |= 1 << 5;
        return !LiveGridDownsampler.HasTwoWideOpeningInSeam(clear);
    }

    /// <summary>
    /// 判定 (gx, gy) 与东邻 (gx+1, gy) 接缝是否被结构障碍/护栏封死（不存在 >= 2m 通车开口）。
    /// </summary>
    public bool IsStructEastSeamBlocked(int gx, int gy)
    {
        ushort m0 = GetStructMaskCell(gx, gy);
        ushort mE = GetStructMaskCell(gx + 1, gy);
        bool any = false;
        int clear = 0;

        ushort mS = GetStructMaskCell(gx, gy - 1);
        ushort mSE = GetStructMaskCell(gx + 1, gy - 1);
        ushort mN = GetStructMaskCell(gx, gy + 1);
        ushort mNE = GetStructMaskCell(gx + 1, gy + 1);

        if ((((mS >> 15) | (mSE >> 12)) & 1) == 0) clear |= 1 << 0;
        for (int r = 0; r < 4; r++)
        {
            int b = ((m0 >> (r * 4 + 3)) & 1) | ((mE >> (r * 4)) & 1);
            if (b != 0) any = true;
            else clear |= 1 << (r + 1);
        }
        if (!any) return false;
        if ((((mN >> 3) | mNE) & 1) == 0) clear |= 1 << 5;
        return !LiveGridDownsampler.HasTwoWideOpeningInSeam(clear);
    }

    /// <summary>
    /// 在世界静态快照的 1m 合并结构掩码上对精确坐标 (worldX, worldY) 所在 4m 格执行 6x6 BFS 侧向封口检测，
    /// 使远距离全局规划（>72m 实时窗口外）也能在起点与终点精确区分护栏/残骸内外侧，避免绕到护栏错误一侧。
    /// </summary>
    public bool TryComputeStructPointSideSeals(float worldX, float worldY, out byte blockedDirs)
    {
        blockedDirs = 0;
        int fx = (int)MathF.Floor(worldX);
        int fy = (int)MathF.Floor(worldY);
        int gx = fx >> 2;
        int gy = fy >> 2;
        int localX = fx - (gx << 2);
        int localY = fy - (gy << 2);

        ushort m0 = GetStructMaskCell(gx, gy);
        ushort mN = GetStructMaskCell(gx, gy + 1);
        ushort mS = GetStructMaskCell(gx, gy - 1);
        ushort mE = GetStructMaskCell(gx + 1, gy);
        ushort mW = GetStructMaskCell(gx - 1, gy);
        if ((m0 | mN | mS | mE | mW) == 0)
            return false;

        int baseX = (gx << 2) - 1;
        int baseY = (gy << 2) - 1;
        ulong freeMask = 0UL;
        for (int wy = 0; wy < 6; wy++)
        {
            int ty = baseY + wy;
            int tgy = ty >> 2;
            int ly = ty - (tgy << 2);
            for (int wx = 0; wx < 6; wx++)
            {
                int tx = baseX + wx;
                int tgx = tx >> 2;
                int lx = tx - (tgx << 2);
                ushort cm = (tgx == gx && tgy == gy) ? m0 : GetStructMaskCell(tgx, tgy);
                if (((cm >> ((ly << 2) | lx)) & 1) == 0)
                    freeMask |= 1UL << (wy * 6 + wx);
            }
        }
        return LiveGridDownsampler.ComputeSideSeals6x6(freeMask, localX, localY, out blockedDirs);
    }

    private byte GetEdgeBitsCell(int gx, int gy) =>
        TryGetCellGrid(gx, gy, out var wc) ? (byte)(wc.EdgeBits & 0x0C) : (byte)0;

    private bool IsCardinalEdgeBlocked(int gx, int gy, int dx, int dy)
    {
        if (dx > 0) return (GetEdgeBitsCell(gx, gy) & 0x08) != 0 || IsStructEastSeamBlocked(gx, gy);
        if (dx < 0) return (GetEdgeBitsCell(gx - 1, gy) & 0x08) != 0 || IsStructEastSeamBlocked(gx - 1, gy);
        if (dy > 0) return (GetEdgeBitsCell(gx, gy) & 0x04) != 0 || IsStructNorthSeamBlocked(gx, gy);
        if (dy < 0) return (GetEdgeBitsCell(gx, gy - 1) & 0x04) != 0 || IsStructNorthSeamBlocked(gx, gy - 1);
        return false;
    }

    public bool IsEdgeBlockedWorld(float fromWX, float fromWY, int dx, int dy)
    {
        int gx = (int)MathF.Floor(fromWX * 0.25f);
        int gy = (int)MathF.Floor(fromWY * 0.25f);
        if (dx == 0 || dy == 0)
            return IsCardinalEdgeBlocked(gx, gy, dx, dy);
        return IsCardinalEdgeBlocked(gx, gy, dx, 0) ||
               IsCardinalEdgeBlocked(gx, gy, 0, dy) ||
               IsCardinalEdgeBlocked(gx + dx, gy, 0, dy) ||
               IsCardinalEdgeBlocked(gx, gy + dy, dx, 0);
    }
}

/// <summary>
/// 纯 C# 区块二进制与路网知识解码器：供游戏本体缓存层与离线 2D 仿真器共用，保证双方对 .chunk 地形、
/// 建筑轮廓、停放车辆与可驾驶路面瓦片的解析完全一致。
/// </summary>
public static class WorldChunkDecoder
{
    public const int ChunkSize = 96;

    // 1-based Vehicle1..15 collider dimensions extracted from resources.assets
    private static readonly (float Length, float Width)[] VehicleDimensions =
    {
        (4.40f, 1.80f), // Vehicle1 (id=1, wreck idx=0)
        (4.40f, 1.80f), // Vehicle2
        (4.00f, 1.80f), // Vehicle3
        (4.00f, 1.80f), // Vehicle4
        (5.70f, 2.20f), // Vehicle5
        (5.40f, 2.10f), // Vehicle6
        (4.40f, 1.80f), // Vehicle7
        (4.00f, 1.60f), // Vehicle8
        (4.00f, 1.60f), // Vehicle9
        (4.80f, 1.90f), // Vehicle10
        (5.00f, 1.80f), // Vehicle11 (wreck idx=10)
        (3.75f, 1.25f), // Vehicle12 Forklift
        (4.40f, 2.00f), // Vehicle13 AutoCar
        (2.64f, 1.43f), // Vehicle14 PetrolKart
        (2.64f, 1.77f), // Vehicle15 ElectricKart
    };

    public static (float Length, float Width) GetVehicleSize(int vehicleId)
    {
        int idx = vehicleId - 1;
        return (uint)idx < (uint)VehicleDimensions.Length ? VehicleDimensions[idx] : (4.40f, 2.00f);
    }

    public static long PackCellKey(int gx, int gy) => ((long)gx << 32) | (uint)gy;

    public static bool HidesMainRoadChunkType(int ctype) =>
        ctype == 1 || ctype == 10 || ctype == 27 || ctype == 38;

    /// <summary>
    /// 镜像原版 SecondIslandSites.OwnsSurface(Vector2Int)（由 SecondIslandFacilityWorld.Handles 调用），
    /// 供后台离线扫描与仿真器精确隐藏二岛围栏设施与车站区块内的假主干道支线。
    /// </summary>
    public static bool IsSecondIslandFacilityChunk(int cx, int cy)
    {
        // 外圈边界区块
        if (cx == -16 || cx == 15 || cy == -10 || cy == 9)
            return true;

        // SecondIslandSites.All 中 ownsSurface == true 的地表设施区
        if (cx >= -16 && cx <= -15 && cy >= -1 && cy <= 0) return true; // Port
        if (cx >= -8 && cx <= -6 && cy >= 1 && cy <= 2) return true;    // Lab / LabCompound
        if (cx == 1 && cy == 1) return true;                            // Factory
        if (cx == 9 && cy == 1) return true;                            // Area61
        if (cx >= -12 && cx <= -10 && cy >= -8 && cy <= -7) return true;// Mall
        if (cx >= -4 && cx <= -2 && cy >= -8 && cy <= -7) return true;  // Armory
        if (cx >= 4 && cx <= 6 && cy >= -9 && cy <= -7) return true;    // NuclearPlant

        // SecondIslandSites.StationChunks（10 座地面车站）
        return (cx, cy) switch
        {
            (-15, -1) or (-11, -6) or (-7, 0) or (-3, -6) or (1, 0) or
            (5, -6) or (9, 0) or (-11, 2) or (11, -7) or (-2, 5) => true,
            _ => false
        };
    }

    public static bool IsDrivableTileId(int tileId) =>
        tileId == 1 || tileId == 2 || tileId == 3 || tileId == 13 || tileId == 200;

    public static byte[] ReadAndMaybeDecompress(string path, ref byte[] scratch)
    {
        try
        {
            using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite);
            if (fs.Length < 4 || fs.Length > 8 * 1024 * 1024) return null;

            int rawLen = (int)fs.Length;
            if (scratch == null || scratch.Length < rawLen)
                scratch = new byte[Math.Max(rawLen, (scratch?.Length ?? 32768) * 2)];

            int read = 0;
            while (read < rawLen)
            {
                int n = fs.Read(scratch, read, rawLen - read);
                if (n <= 0) break;
                read += n;
            }
            if (read < 4) return null;

            if (scratch[0] == 0x1F && scratch[1] == 0x8B)
            {
                using var msIn = new MemoryStream(scratch, 0, read, writable: false);
                using var gz = new GZipStream(msIn, CompressionMode.Decompress);
                using var msOut = new MemoryStream(read * 3);
                gz.CopyTo(msOut);
                return msOut.ToArray();
            }

            byte[] exact = new byte[read];
            Buffer.BlockCopy(scratch, 0, exact, 0, read);
            return exact;
        }
        catch
        {
            return null;
        }
    }

    public static bool TryExtractChunkCoords(byte[] buf, out int cx, out int cy, out int ctype)
    {
        cx = 0;
        cy = 0;
        ctype = 0;
        if (buf == null || buf.Length == 0) return false;

        // Protobuf 默认省略值为 0 的字段，因此 cx == 0 或 cy == 0 的中央十字区块在字节流中不会写入 tag 1/2。
        bool sawChunkField = false;
        int scanIdx = 0, len = buf.Length;
        while (scanIdx < len)
        {
            if (!TryReadVarint(buf, len, ref scanIdx, out ulong key)) break;
            int fn = (int)(key >> 3);
            int wt = (int)(key & 7);
            if (wt == 0)
            {
                if (!TryReadVarint(buf, len, ref scanIdx, out ulong v)) break;
                if (fn == 1) { cx = unchecked((int)(uint)v); sawChunkField = true; }
                else if (fn == 2) { cy = unchecked((int)(uint)v); sawChunkField = true; }
                else if (fn == 3) { ctype = unchecked((int)(uint)v); sawChunkField = true; }
            }
            else if (wt == 1) { scanIdx += 8; }
            else if (wt == 5) { scanIdx += 4; }
            else if (wt == 2)
            {
                if (!TryReadVarint(buf, len, ref scanIdx, out ulong slen)) break;
                int subLen = (int)slen;
                if (subLen < 0 || scanIdx + subLen > len) break;
                if (fn == 10 || fn == 11 || fn == 13 || fn == 17 || fn == 51)
                    sawChunkField = true;
                scanIdx += subLen;
            }
            else break;
        }

        return sawChunkField;
    }

    /// <summary>
    /// 判定游戏运行时已禁用物理碰撞体的开启大门/防爆门：
    /// 361（61 区堡垒大门，8m×4m）与 626（金库防爆门，8m×2m）在开启后仍以高血量留存区块对象列表，
    /// 由 TerrainObjectData.properties[1] == "1"（及 61 区全局 gateOpened 进度）控制关闭碰撞体。
    /// </summary>
    public static bool IsOpenGateObject(int oid, bool prop1IsOpen, bool area61GateOpened = false) =>
        (oid == 361 && (prop1IsOpen || area61GateOpened)) ||
        (oid == 626 && prop1IsOpen);

    public static bool ParseChunkProtobuf(
        byte[] buf,
        Dictionary<int, TerrainAttrSpec> attrMap,
        out int cx,
        out int cy,
        out Dictionary<long, WorldCellInfo> chunkCells,
        bool isSecondIsland = false,
        bool facilityGateOpened = false)
    {
        chunkCells = null;
        if (!TryExtractChunkCoords(buf, out cx, out cy, out int ctype))
            return false;

        bool area61GateOpened = isSecondIsland && facilityGateOpened && cx == 9 && cy == 1;
        chunkCells = new Dictionary<long, WorldCellInfo>(256);
        int cwx = cx * ChunkSize;
        int cwy = cy * ChunkSize;
        if (HidesMainRoadChunkType(ctype) || (isSecondIsland && IsSecondIslandFacilityChunk(cx, cy)))
        {
            for (int ly = -48; ly < 48; ly += 4)
                for (int lx = -48; lx < 48; lx += 4)
                    SetHidesMainRoad(chunkCells, cwx + lx, cwy + ly);
        }

        HashSet<long> tile1Local = null;
        List<KeyValuePair<string, string>> propPairs = null;

        int idx = 0, len = buf.Length;
        while (idx < len)
        {
            if (!TryReadVarint(buf, len, ref idx, out ulong key)) break;
            int fn = (int)(key >> 3);
            int wt = (int)(key & 7);
            if (wt == 0)
            {
                if (!TryReadVarint(buf, len, ref idx, out _)) break;
            }
            else if (wt == 1) { idx += 8; }
            else if (wt == 5) { idx += 4; }
            else if (wt == 2)
            {
                if (!TryReadVarint(buf, len, ref idx, out ulong slen)) break;
                int subLen = (int)slen;
                if (subLen < 0 || idx + subLen > len) break;

                if (fn == 10)
                    ParseTerrainObjectBytes(buf, idx, idx + subLen, cwx, cwy, attrMap, chunkCells, area61GateOpened);
                else if (fn == 11)
                    ParseSurfaceTileBytes(buf, idx, idx + subLen, cwx, cwy, chunkCells, ref tile1Local);
                else if (fn == 13)
                    ParseBuildingBytes(buf, idx, idx + subLen, cwx, cwy, attrMap, chunkCells, area61GateOpened);
                else if (fn == 17)
                    ParseVehicleBytes(buf, idx, idx + subLen, chunkCells);
                else if (fn == 40)
                    ParsePropertyPairBytes(buf, idx, idx + subLen, ref propPairs);
                else if (fn == 51)
                    DecodePackedSurfaceTileBytes(buf, idx, subLen, cwx, cwy, chunkCells, ref tile1Local);

                idx += subLen;
            }
            else break;
        }

        if (propPairs != null && propPairs.Count > 0)
            StampChunkProperties(chunkCells, cwx, cwy, propPairs, tile1Local);

        return true;
    }

    public static void DecodePackedSurfaceTileBytes(
        byte[] data,
        int len,
        int cwx,
        int cwy,
        Dictionary<long, WorldCellInfo> dst)
    {
        HashSet<long> unused = null;
        DecodePackedSurfaceTileBytes(data, 0, len, cwx, cwy, dst, ref unused);
    }

    public static void DecodePackedSurfaceTileBytes(
        byte[] data,
        int offset,
        int len,
        int cwx,
        int cwy,
        Dictionary<long, WorldCellInfo> dst)
    {
        HashSet<long> unused = null;
        DecodePackedSurfaceTileBytes(data, offset, len, cwx, cwy, dst, ref unused);
    }

    private static void DecodePackedSurfaceTileBytes(
        byte[] data,
        int offset,
        int len,
        int cwx,
        int cwy,
        Dictionary<long, WorldCellInfo> dst,
        ref HashSet<long> tile1Local)
    {
        int idx = offset;
        int end = offset + len;
        if (!TryReadVarint(data, end, ref idx, out ulong uw) ||
            !TryReadVarint(data, end, ref idx, out ulong uh) ||
            !TryReadVarint(data, end, ref idx, out ulong uMinX) ||
            !TryReadVarint(data, end, ref idx, out ulong uMinY))
            return;

        int w = (int)uw;
        int h = (int)uh;
        if (w <= 0 || h <= 0 || w > 128 || h > 128) return;

        int minX = unchecked((int)(long)uMinX);
        int minY = unchecked((int)(long)uMinY);
        int remain = end - idx;

        if (remain == w * h)
        {
            for (int px = 0; px < w; px++)
            {
                int lx = minX + px;
                int wx = cwx + lx;
                int pcol = idx + px * h;
                for (int py = 0; py < h; py++)
                {
                    byte v = data[pcol + py];
                    if (v == 0) continue;
                    int tid = v - 1;
                    int ly = minY + py;
                    if (tid == 1)
                    {
                        tile1Local ??= new HashSet<long>(512);
                        tile1Local.Add(PackCellKey(lx, ly));
                    }
                    if (IsDrivableTileId(tid))
                        AddStreetCell(dst, wx, cwy + ly);
                }
            }
        }
        else if (remain > w * h)
        {
            for (int px = 0; px < w; px++)
            {
                int lx = minX + px;
                int wx = cwx + lx;
                for (int py = 0; py < h; py++)
                {
                    if (!TryReadVarint(data, end, ref idx, out ulong uv)) return;
                    int v = unchecked((int)(uint)uv);
                    if (v <= 0) continue;
                    int tid = v - 1;
                    int ly = minY + py;
                    if (tid == 1)
                    {
                        tile1Local ??= new HashSet<long>(512);
                        tile1Local.Add(PackCellKey(lx, ly));
                    }
                    if (IsDrivableTileId(tid))
                        AddStreetCell(dst, wx, cwy + ly);
                }
            }
        }
    }

    public static WorldKnowledgeSnapshot BuildSnapshotFromDirectory(
        string chunkDir,
        Dictionary<int, TerrainAttrSpec> attrMap,
        out int loadedChunks,
        bool isSecondIsland = false,
        bool facilityGateOpened = false)
    {
        loadedChunks = 0;
        var allCells = new Dictionary<long, WorldCellInfo>(8192);
        var exploredChunks = new HashSet<long>(256);
        if (string.IsNullOrEmpty(chunkDir) || !Directory.Exists(chunkDir))
            return new WorldKnowledgeSnapshot(allCells, exploredChunks);

        string[] files = Directory.GetFiles(chunkDir, "*.chunk");
        byte[] scratch = new byte[65536];
        for (int i = 0; i < files.Length; i++)
        {
            byte[] payload = ReadAndMaybeDecompress(files[i], ref scratch);
            if (payload == null || payload.Length == 0) continue;
            if (!ParseChunkProtobuf(payload, attrMap, out int cx, out int cy, out var chunkCells, isSecondIsland, facilityGateOpened) || chunkCells == null) continue;
            loadedChunks++;
            exploredChunks.Add(PackCellKey(cx, cy));
            foreach (var kv in chunkCells)
                allCells[kv.Key] = kv.Value;
        }
        return new WorldKnowledgeSnapshot(allCells, exploredChunks);
    }

    public static void StampRoadFence410(Dictionary<long, WorldCellInfo> dst, float wx, float wy, int direction, TerrainAttrSpec spec)
    {
        float w = spec.Width > 0.01f ? spec.Width : 1.0f;
        float h = spec.Height > 0.01f ? spec.Height : 0.2f;
        float rad = -(direction % 32) * 11.25f * (MathF.PI / 180f);
        StampRotatedBreakableBox(dst, wx, wy, w, h, MathF.Cos(rad), MathF.Sin(rad));
    }

    public static void StampRotatedBreakableBox(
        Dictionary<long, WorldCellInfo> dst,
        float wx,
        float wy,
        float w,
        float h,
        float cos,
        float sin)
    {
        // 与 LiveGridDownsampler.StampBox 保持 1:1 一致的薄护栏加厚与 1m 光栅化参数，确保远距静态图与近距实测图零偏差
        float halfX = w * 0.5f;
        float halfY = h * 0.5f;
        float hx = halfX + (halfX < 0.35f ? 0.22f : 0f);
        float hy = halfY + (halfY < 0.35f ? 0.22f : 0f);
        float absCos = MathF.Abs(cos);
        float absSin = MathF.Abs(sin);
        float bx = absCos * hx + absSin * hy;
        float by = absSin * hx + absCos * hy;
        float cellOnAxis = (absCos + absSin) * 0.38f;
        float limX = hx + cellOnAxis;
        float limY = hy + cellOnAxis;

        int minTx = (int)MathF.Floor(wx - bx);
        int maxTx = (int)MathF.Floor(wx + bx);
        int minTy = (int)MathF.Floor(wy - by);
        int maxTy = (int)MathF.Floor(wy + by);
        for (int ty = minTy; ty <= maxTy; ty++)
        {
            float dy = (ty + 0.5f) - wy;
            for (int tx = minTx; tx <= maxTx; tx++)
            {
                float dx = (tx + 0.5f) - wx;
                float projX = dx * cos + dy * sin;
                float projY = cos * dy - sin * dx;
                if (MathF.Abs(projX) <= limX && MathF.Abs(projY) <= limY)
                    AddBreakableLinearTile(dst, tx, ty);
            }
        }
    }

    public static void StampObjectBox(Dictionary<long, WorldCellInfo> dst, float wx, float wy, int dir, TerrainAttrSpec spec)
    {
        if (spec.Width <= 0.01f || spec.Height <= 0.01f) return;
        float w = spec.Width;
        float h = spec.Height;
        if (dir == 2 || dir == 3)
        {
            float tmp = w; w = h; h = tmp;
        }

        if (spec.IsBreakable && LiveGridDownsampler.IsStructuralDimensions(w, h))
        {
            StampRotatedBreakableBox(dst, wx, wy, w, h, 1f, 0f);
            return;
        }

        int spanX = Math.Max(1, (int)MathF.Round(w));
        int spanY = Math.Max(1, (int)MathF.Round(h));
        int minX = (int)MathF.Floor(wx - (spanX - 1) * 0.5f + 0.5f);
        int maxX = minX + spanX - 1;
        int minY = (int)MathF.Floor(wy - (spanY - 1) * 0.5f + 0.5f);
        int maxY = minY + spanY - 1;
        bool isHardStruct = !spec.IsBreakable && LiveGridDownsampler.IsStructuralDimensions(w, h);
        for (int ty = minY; ty <= maxY; ty++)
        {
            for (int tx = minX; tx <= maxX; tx++)
            {
                if (spec.IsBreakable)
                    AddBreakableTile(dst, tx, ty);
                else if (isHardStruct)
                    AddHardStructuralTile(dst, tx, ty);
                else
                    AddHardTile(dst, tx, ty);
            }
        }

        if (!spec.IsBreakable && MathF.Max(w, h) >= 1.85f && MathF.Min(w, h) <= 1.25f)
        {
            if (w >= h)
            {
                int gy = (int)MathF.Floor(wy * 0.25f);
                float gyFrac = wy - gy * 4f;
                int minGx = (int)MathF.Floor((wx - w * 0.5f + 0.35f) * 0.25f);
                int maxGx = (int)MathF.Floor((wx + w * 0.5f - 0.35f) * 0.25f);
                for (int gx = minGx; gx <= maxGx; gx++)
                {
                    if (gyFrac <= 0.65f) AddEdgeBit(dst, gx, gy - 1, 0x04);
                    else if (gyFrac >= 3.35f) AddEdgeBit(dst, gx, gy, 0x04);
                    else AddWallFlag(dst, gx, gy, 0x01);
                }
            }
            else
            {
                int gx = (int)MathF.Floor(wx * 0.25f);
                float gxFrac = wx - gx * 4f;
                int minGy = (int)MathF.Floor((wy - h * 0.5f + 0.35f) * 0.25f);
                int maxGy = (int)MathF.Floor((wy + h * 0.5f - 0.35f) * 0.25f);
                for (int gy = minGy; gy <= maxGy; gy++)
                {
                    if (gxFrac <= 0.65f) AddEdgeBit(dst, gx - 1, gy, 0x08);
                    else if (gxFrac >= 3.35f) AddEdgeBit(dst, gx, gy, 0x08);
                    else AddWallFlag(dst, gx, gy, 0x01);
                }
            }
        }
        else if (!spec.IsBreakable && MathF.Max(w, h) >= 1.95f && MathF.Min(w, h) >= 1.35f)
        {
            int minGx = (int)MathF.Floor((wx - w * 0.5f + 0.95f) * 0.25f);
            int maxGx = (int)MathF.Floor((wx + w * 0.5f - 0.95f) * 0.25f);
            int minGy = (int)MathF.Floor((wy - h * 0.5f + 0.95f) * 0.25f);
            int maxGy = (int)MathF.Floor((wy + h * 0.5f - 0.95f) * 0.25f);
            for (int gy = minGy; gy <= maxGy; gy++)
                for (int gx = minGx; gx <= maxGx; gx++)
                    AddWallFlag(dst, gx, gy, 0x01);
        }
    }

    private static void AddEdgeBit(Dictionary<long, WorldCellInfo> dst, int gx, int gy, byte bit)
    {
        long k = PackCellKey(gx, gy);
        dst.TryGetValue(k, out var info);
        info.EdgeBits |= bit;
        dst[k] = info;
    }

    private static void AddWallFlag(Dictionary<long, WorldCellInfo> dst, int gx, int gy, byte flag)
    {
        long k = PackCellKey(gx, gy);
        dst.TryGetValue(k, out var info);
        info.WallFlags |= flag;
        dst[k] = info;
    }

    public static void AddStreetCell(Dictionary<long, WorldCellInfo> dst, int wx, int wy)
    {
        long k = PackCellKey((int)MathF.Floor(wx * 0.25f), (int)MathF.Floor(wy * 0.25f));
        dst.TryGetValue(k, out var info);
        if (info.StreetTiles < 255) info.StreetTiles++;
        dst[k] = info;
    }

    public static void AddHardTile(Dictionary<long, WorldCellInfo> dst, int wx, int wy)
    {
        long k = PackCellKey((int)MathF.Floor(wx * 0.25f), (int)MathF.Floor(wy * 0.25f));
        dst.TryGetValue(k, out var info);
        if (info.HardTiles < 255) info.HardTiles++;
        dst[k] = info;
    }

    public static void AddHardStructuralTile(Dictionary<long, WorldCellInfo> dst, int wx, int wy)
    {
        int gx = wx >> 2;
        int gy = wy >> 2;
        int lx = wx - (gx << 2);
        int ly = wy - (gy << 2);
        long k = PackCellKey(gx, gy);
        dst.TryGetValue(k, out var info);
        ushort bit = (ushort)(1 << ((ly << 2) | lx));
        if ((info.HardMask & bit) == 0)
        {
            info.HardMask |= bit;
            if (info.HardTiles < 255) info.HardTiles++;
        }
        dst[k] = info;
    }

    public static void AddBreakableTile(Dictionary<long, WorldCellInfo> dst, int wx, int wy)
    {
        long k = PackCellKey((int)MathF.Floor(wx * 0.25f), (int)MathF.Floor(wy * 0.25f));
        dst.TryGetValue(k, out var info);
        if (info.BreakableTiles < 255) info.BreakableTiles++;
        dst[k] = info;
    }

    public static void AddBreakableLinearTile(Dictionary<long, WorldCellInfo> dst, int wx, int wy)
    {
        int gx = wx >> 2;
        int gy = wy >> 2;
        int lx = wx - (gx << 2);
        int ly = wy - (gy << 2);
        long k = PackCellKey(gx, gy);
        dst.TryGetValue(k, out var info);
        ushort bit = (ushort)(1 << ((ly << 2) | lx));
        if ((info.BreakableMask & bit) == 0)
        {
            info.BreakableMask |= bit;
            if (info.BreakableTiles < 255) info.BreakableTiles++;
        }
        info.WallFlags |= 0x02;
        dst[k] = info;
    }

    public static void AddVehicleCell(Dictionary<long, WorldCellInfo> dst, float wx, float wy)
    {
        long k = PackCellKey((int)MathF.Floor(wx * 0.25f), (int)MathF.Floor(wy * 0.25f));
        dst.TryGetValue(k, out var info);
        info.HasVehicle = true;
        if (info.VehicleCount < 255) info.VehicleCount++;
        info.HardTiles = (byte)Math.Min(255, Math.Max((int)info.HardTiles + 4, 10));
        dst[k] = info;
    }

    public static void AddAccidentWreck(Dictionary<long, WorldCellInfo> dst, int wx, int wy)
    {
        long k = PackCellKey((int)MathF.Floor(wx * 0.25f), (int)MathF.Floor(wy * 0.25f));
        dst.TryGetValue(k, out var info);
        info.HasAccidentPlan = true;
        dst[k] = info;
    }

    public static void StampWreck228(Dictionary<long, WorldCellInfo> dst, float wx, float wy, int spriteIndex)
    {
        int vIdx = Math.Clamp(spriteIndex / 16, 0, 10);
        int aIdx = spriteIndex % 16;
        if (aIdx < 0) aIdx += 16;
        var sz = VehicleDimensions[vIdx];
        float w = MathF.Max(0.5f, sz.Length - 1.0f);
        float h = MathF.Max(0.5f, sz.Width - 0.2f);
        float rad = -22.5f * aIdx * (MathF.PI / 180f);
        float cos = MathF.Cos(rad);
        float sin = MathF.Sin(rad);
        float hw = w * 0.5f;
        float hh = h * 0.5f;
        float boundX = MathF.Abs(cos) * hw + MathF.Abs(sin) * hh;
        float boundY = MathF.Abs(sin) * hw + MathF.Abs(cos) * hh;
        float cellOnAxis = (MathF.Abs(cos) + MathF.Abs(sin)) * 0.38f;

        int minTx = (int)MathF.Floor(wx - boundX);
        int maxTx = (int)MathF.Floor(wx + boundX);
        int minTy = (int)MathF.Floor(wy - boundY);
        int maxTy = (int)MathF.Floor(wy + boundY);
        HashSet<long> wreckCells = null;

        for (int ty = minTy; ty <= maxTy; ty++)
        {
            for (int tx = minTx; tx <= maxTx; tx++)
            {
                float dx = tx + 0.5f - wx;
                float dy = ty + 0.5f - wy;
                if (MathF.Abs(dx * cos + dy * sin) > hw + cellOnAxis ||
                    MathF.Abs(-dx * sin + dy * cos) > hh + cellOnAxis)
                    continue;
                AddHardStructuralTile(dst, tx, ty);
                wreckCells ??= new HashSet<long>(4);
                wreckCells.Add(PackCellKey(tx >> 2, ty >> 2));
            }
        }

        if (wreckCells != null)
        {
            foreach (long k in wreckCells)
            {
                dst.TryGetValue(k, out var info);
                info.HasWreck = true;
                dst[k] = info;
            }
        }
    }

    public static void StampVehicleBox(Dictionary<long, WorldCellInfo> dst, float wx, float wy, int vehicleId, float angleDeg)
    {
        var sz = GetVehicleSize(vehicleId);
        float rad = angleDeg * (MathF.PI / 180f);
        float cos = MathF.Cos(rad);
        float sin = MathF.Sin(rad);
        float hw = sz.Length * 0.5f;
        float hh = sz.Width * 0.5f;
        float boundX = MathF.Abs(cos) * hw + MathF.Abs(sin) * hh;
        float boundY = MathF.Abs(sin) * hw + MathF.Abs(cos) * hh;
        float cellOnAxis = (MathF.Abs(cos) + MathF.Abs(sin)) * 0.38f;

        int minTx = (int)MathF.Floor(wx - boundX);
        int maxTx = (int)MathF.Floor(wx + boundX);
        int minTy = (int)MathF.Floor(wy - boundY);
        int maxTy = (int)MathF.Floor(wy + boundY);
        HashSet<long> touched = null;

        for (int ty = minTy; ty <= maxTy; ty++)
        {
            for (int tx = minTx; tx <= maxTx; tx++)
            {
                float dx = tx + 0.5f - wx;
                float dy = ty + 0.5f - wy;
                if (MathF.Abs(dx * cos + dy * sin) > hw + cellOnAxis ||
                    MathF.Abs(-dx * sin + dy * cos) > hh + cellOnAxis)
                    continue;
                AddHardStructuralTile(dst, tx, ty);
                touched ??= new HashSet<long>(4);
                touched.Add(PackCellKey(tx >> 2, ty >> 2));
            }
        }
        if (touched != null)
        {
            foreach (long k in touched)
            {
                dst.TryGetValue(k, out var info);
                info.HasVehicle = true;
                if (info.VehicleCount < 255) info.VehicleCount++;
                dst[k] = info;
            }
        }
        else
        {
            AddVehicleCell(dst, wx, wy);
        }
    }

    public static void StampChunkProperties(
        Dictionary<long, WorldCellInfo> dst,
        int cwx,
        int cwy,
        IReadOnlyList<KeyValuePair<string, string>> props,
        HashSet<long> tile1Local)
    {
        if (props == null || props.Count == 0) return;
        bool didMil = false, didBorn = false, didCp = false;

        for (int i = 0; i < props.Count; i++)
        {
            string key = props[i].Key;
            string val = props[i].Value;
            if (string.IsNullOrEmpty(val)) continue;

            if (key == "milV1" && !didMil)
            {
                didMil = true;
                string[] entries = val.Split(';');
                for (int e = 0; e < entries.Length; e++)
                {
                    string seg = entries[e].Trim();
                    if (seg.Length == 0) continue;
                    string[] parts = seg.Split(',');
                    char tag = seg[0];
                    if (parts.Length >= 3 &&
                        float.TryParse(parts[1], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float lx) &&
                        float.TryParse(parts[2], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float ly))
                    {
                        switch (tag)
                        {
                            case 'B': StampSolidFootRect(dst, cwx, cwy, lx, ly, -1.3f, 0.3f, 2.6f, 2.4f); break;
                            case 'F': StampSolidFootRect(dst, cwx, cwy, lx, ly, -1.1f, 0.0f, 2.2f, 1.4f); break;
                            case 'J': StampSolidFootRect(dst, cwx, cwy, lx, ly, -1.0f, 0.1f, 2.0f, 0.6f); break;
                            case 'L':
                            case 'M': StampSolidFootRect(dst, cwx, cwy, lx, ly, -1.4f, 0.1f, 2.8f, 2.8f); break;
                            case 'R': StampSolidFootRect(dst, cwx, cwy, lx, ly, -0.6f, 0.3f, 0.7f, 0.5f); break;
                            case 'W': StampSolidFootRect(dst, cwx, cwy, lx, ly, -1.5f, 0.2f, 3.0f, 2.8f); break;
                        }
                    }
                    if (tag == 'P' && parts.Length >= 5 &&
                        int.TryParse(parts[1], out int prx) &&
                        int.TryParse(parts[2], out int pry) &&
                        int.TryParse(parts[3], out int prw) &&
                        int.TryParse(parts[4], out int prh))
                    {
                        StampCarParkLamps(dst, cwx, cwy, prx, pry, prw, prh, tile1Local);
                    }
                }
            }
            else if (key == "bornLZ" && !didBorn)
            {
                didBorn = true;
                string[] entries = val.Split(';');
                for (int e = 0; e < entries.Length; e++)
                {
                    string seg = entries[e].Trim();
                    if (seg.Length == 0) continue;
                    string[] parts = seg.Split(',');
                    if (parts.Length < 3 ||
                        !float.TryParse(parts[1], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float lx) ||
                        !float.TryParse(parts[2], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float ly))
                        continue;
                    switch (seg[0])
                    {
                        case 'B': StampSolidFootRect(dst, cwx, cwy, lx, ly, -1.3f, 0.3f, 2.6f, 2.4f); break;
                        case 'F': StampSolidFootRect(dst, cwx, cwy, lx, ly, -1.1f, 0.0f, 2.2f, 1.4f); break;
                        case 'J': StampSolidFootRect(dst, cwx, cwy, lx, ly, -1.0f, 0.1f, 2.0f, 0.6f); break;
                        case 'M': StampSolidFootRect(dst, cwx, cwy, lx, ly, -1.4f, 0.1f, 2.8f, 2.8f); break;
                        case 'P': StampSolidFootRect(dst, cwx, cwy, lx, ly, -0.45f, 0.1f, 0.9f, 0.8f); break;
                        case 'R': StampSolidFootRect(dst, cwx, cwy, lx, ly, -0.6f, 0.3f, 0.7f, 0.5f); break;
                    }
                }
            }
            else if (key == "cpI2" && !didCp)
            {
                didCp = true;
                string[] entries = val.Split(';');
                for (int e = 0; e < entries.Length; e++)
                {
                    string seg = entries[e].Trim();
                    if (seg.Length == 0) continue;
                    string[] parts = seg.Split(',');
                    if (parts.Length >= 4 &&
                        int.TryParse(parts[0], out int prx) &&
                        int.TryParse(parts[1], out int pry) &&
                        int.TryParse(parts[2], out int prw) &&
                        int.TryParse(parts[3], out int prh))
                    {
                        StampCarParkLamps(dst, cwx, cwy, prx, pry, prw, prh, tile1Local);
                    }
                }
            }
        }
    }

    private static void StampSolidFootRect(
        Dictionary<long, WorldCellInfo> dst,
        int cwx,
        int cwy,
        float lx,
        float ly,
        float rx,
        float ry,
        float rw,
        float rh)
    {
        float minX = cwx + lx + rx;
        float minY = cwy + ly + ry;
        float maxX = minX + rw;
        float maxY = minY + rh;
        int minTx = (int)MathF.Floor(minX);
        int maxTx = (int)MathF.Floor(maxX - 1e-4f);
        int minTy = (int)MathF.Floor(minY);
        int maxTy = (int)MathF.Floor(maxY - 1e-4f);
        Dictionary<long, int> cellCounts = null;
        bool isStructFoot = LiveGridDownsampler.IsStructuralDimensions(rw, rh);
        for (int ty = minTy; ty <= maxTy; ty++)
        {
            for (int tx = minTx; tx <= maxTx; tx++)
            {
                if (isStructFoot) AddHardStructuralTile(dst, tx, ty);
                else AddHardTile(dst, tx, ty);
                if (rw >= 2.0f && rh >= 2.0f)
                {
                    long k = PackCellKey((int)MathF.Floor(tx * 0.25f), (int)MathF.Floor(ty * 0.25f));
                    cellCounts ??= new Dictionary<long, int>(4);
                    cellCounts.TryGetValue(k, out int cnt);
                    cellCounts[k] = cnt + 1;
                }
            }
        }
        if (cellCounts != null)
        {
            foreach (var kv in cellCounts)
            {
                if (kv.Value >= 4)
                {
                    dst.TryGetValue(kv.Key, out var info);
                    info.WallFlags |= 0x01;
                    dst[kv.Key] = info;
                }
            }
        }
    }

    private static void StampCarParkLamps(
        Dictionary<long, WorldCellInfo> dst,
        int cwx,
        int cwy,
        int rx,
        int ry,
        int rw,
        int rh,
        HashSet<long> tile1Local)
    {
        float wf = rw;
        float hf = rh;
        if (wf < 6f || hf < 7.5f) return;

        float bestScore = float.NegativeInfinity;
        int bestTop = -1, bestBot = 0, bestDoubles = 0;
        float bestAisle = 0f, bestLeftover = 0f;

        for (int r14 = -1; r14 <= 0; r14++)
        {
            int r12 = r14 == -1 ? 1 : 0;
            for (int edi = r12; r14 + edi <= 1; edi++)
            {
                for (int ebx = 0, esi = edi; ebx <= 8; ebx++, esi += 2)
                {
                    if (edi + ebx == 0) continue;
                    float baysD = edi * 5f + ebx * 10f;
                    float rawAisle = (hf - baysD) / (ebx + 1);
                    if (rawAisle < 5f) continue;
                    float aisle = MathF.Min(8f, MathF.Round(rawAisle * 2f) * 0.5f);
                    if (aisle < 6f) continue;
                    float leftover = hf - baysD - (ebx + 1) * aisle;
                    float pen = (hf >= 20f && aisle < 6f) ? 1.1f : 0f;
                    float score = esi - pen - MathF.Abs(aisle - 7f) * 0.05f - leftover * 0.02f;
                    if (score > bestScore + 0.0001f)
                    {
                        bestScore = score;
                        bestTop = r12;
                        bestBot = r14 + edi;
                        bestDoubles = ebx;
                        bestAisle = aisle;
                        bestLeftover = leftover;
                    }
                }
            }
        }
        if (bestTop < 0) return;

        var rows = new List<(int Kind, float Y0)>(bestDoubles + 2);
        var kinds = new List<int>(bestDoubles + 2);
        if (bestTop == 1) kinds.Add(1);
        for (int i = 0; i < bestDoubles; i++) kinds.Add(0);
        if (bestBot == 1) kinds.Add(2);

        float y = Math.Max(ry, ry + rh) - MathF.Round(bestLeftover) * 0.5f;
        for (int i = 0; i < kinds.Count; i++)
        {
            int k = kinds[i];
            if (i > 0 || k != 1) y -= bestAisle;
            float depth = k == 0 ? 10f : 5f;
            float y0 = y - depth;
            rows.Add((k, y0));
            y = y0;
        }

        float bestSegScore = float.NegativeInfinity;
        int bestS = 0, bestBays = 0;
        for (int s = 1; s <= 8; s++)
        {
            float endM = s == 1 ? 2f : 0f;
            int bays = (int)MathF.Floor((wf - (s - 1) * 5f - 0.125f - endM) / 2.5f + 0.0001f);
            if (bays < 2) continue;
            if (s > 1 && bays < 3 * s) continue;
            float sc = bays - MathF.Abs(bays / (float)s - 3f) * 0.8f + (s - 1) * 1.2f;
            if (sc > bestSegScore + 0.0001f)
            {
                bestSegScore = sc;
                bestS = s;
                bestBays = bays;
            }
        }
        if (bestS == 0) return;

        int baseB = bestBays / bestS;
        int remB = bestBays % bestS;
        int remStart = (bestS - remB) / 2;
        float spanX = (bestS - 1) * 5f + bestBays * 2.5f + 0.125f;
        float x0Min = Math.Min(rx, rx + rw);
        float x0Max = Math.Max(rx, rx + rw);
        float curX = x0Min + MathF.Round((wf - spanX) * 2f) * 0.25f;
        float firstSegX0 = curX;
        var gapXs = new List<float>(bestS);
        for (int idx = 0; idx < bestS; idx++)
        {
            if (idx == 0) firstSegX0 = curX;
            int cnt = baseB + (idx >= remStart && idx < remStart + remB ? 1 : 0);
            curX += cnt * 2.5f;
            if (idx < bestS - 1)
            {
                gapXs.Add(curX + 2.5625f);
                curX += 5f;
            }
        }

        bool endLamps = bestS == 1 && (firstSegX0 - x0Min) >= 0.95f && (x0Max - (curX + 0.125f)) > 0.95f;
        float leftEndX = (x0Min + firstSegX0) * 0.5f;
        float rightEndX = (x0Max + curX + 0.125f) * 0.5f;

        for (int r = 0; r < rows.Count; r++)
        {
            var row = rows[r];
            float ly = row.Y0 + (row.Kind == 0 ? 4.5f : row.Kind == 1 ? 3.9f : 0.2f);
            for (int g = 0; g < gapXs.Count; g++)
            {
                float gx = gapXs[g];
                if (IsLotAsphaltSurface(gx - 0.45f, ly + 0.1f, 0.9f, 0.8f, tile1Local))
                    StampSolidFootRect(dst, cwx, cwy, gx, ly, -0.45f, 0.1f, 0.9f, 0.8f);
            }
            if (endLamps)
            {
                if (IsLotAsphaltSurface(leftEndX - 0.45f, ly + 0.1f, 0.9f, 0.8f, tile1Local))
                    StampSolidFootRect(dst, cwx, cwy, leftEndX, ly, -0.45f, 0.1f, 0.9f, 0.8f);
                if (IsLotAsphaltSurface(rightEndX - 0.45f, ly + 0.1f, 0.9f, 0.8f, tile1Local))
                    StampSolidFootRect(dst, cwx, cwy, rightEndX, ly, -0.45f, 0.1f, 0.9f, 0.8f);
            }
        }
    }

    private static bool IsLotAsphaltSurface(float minX, float minY, float w, float h, HashSet<long> tile1Local)
    {
        if (tile1Local == null || tile1Local.Count == 0) return false;
        int ix0 = (int)MathF.Floor(minX + 0.01f);
        int ix1 = (int)MathF.Ceiling(minX + w - 0.01f);
        int iy0 = (int)MathF.Floor(minY + 0.01f);
        int iy1 = (int)MathF.Ceiling(minY + h - 0.01f);
        int total = 0, hits = 0;
        for (int ix = ix0; ix < ix1; ix++)
        {
            for (int iy = iy0; iy < iy1; iy++)
            {
                total++;
                if (tile1Local.Contains(PackCellKey(ix, iy))) hits++;
            }
        }
        return total > 0 && hits == total;
    }

    public static void SetHidesMainRoad(Dictionary<long, WorldCellInfo> dst, int wx, int wy)
    {
        long k = PackCellKey((int)MathF.Floor(wx * 0.25f), (int)MathF.Floor(wy * 0.25f));
        dst.TryGetValue(k, out var info);
        info.HidesMainRoad = true;
        dst[k] = info;
    }

    private static void ParseTerrainObjectBytes(
        byte[] buf, int start, int end, float originWX, float originWY,
        Dictionary<int, TerrainAttrSpec> attrMap, Dictionary<long, WorldCellInfo> dst,
        bool area61GateOpened)
    {
        int oid = 0, spriteIdx = 0, dir = 0;
        float hp = float.NaN, lx = 0f, ly = 0f;
        int propIdx = 0;
        bool prop1IsOpen = false;
        int idx = start;
        while (idx < end)
        {
            if (!TryReadVarint(buf, end, ref idx, out ulong key)) break;
            int fn = (int)(key >> 3);
            int wt = (int)(key & 7);
            if (wt == 0)
            {
                if (!TryReadVarint(buf, end, ref idx, out ulong v)) break;
                if (fn == 1) oid = unchecked((int)(uint)v);
                else if (fn == 2) spriteIdx = unchecked((int)(uint)v);
                else if (fn == 4) dir = unchecked((int)(uint)v);
            }
            else if (wt == 5)
            {
                if (idx + 4 > end) break;
                float fv = BitConverter.ToSingle(buf, idx);
                if (fn == 3) hp = fv;
                else if (fn == 20) lx = fv;
                else if (fn == 21) ly = fv;
                idx += 4;
            }
            else if (wt == 1) { idx += 8; }
            else if (wt == 2)
            {
                if (!TryReadVarint(buf, end, ref idx, out ulong slen)) break;
                int subLen = (int)slen;
                if (subLen < 0 || idx + subLen > end) break;
                if (fn == 28)
                {
                    if (propIdx == 1 && subLen == 1 && buf[idx] == (byte)'1')
                        prop1IsOpen = true;
                    propIdx++;
                }
                idx += subLen;
            }
            else break;
        }

        if (!float.IsNaN(hp) && hp <= 0f) return;
        if (IsOpenGateObject(oid, prop1IsOpen, area61GateOpened)) return;
        if (oid == 228)
        {
            StampWreck228(dst, originWX + lx, originWY + ly, spriteIdx);
            return;
        }
        if (attrMap == null || !attrMap.TryGetValue(oid, out var spec) || !spec.HasCollision) return;
        if (oid == 410)
        {
            StampRoadFence410(dst, originWX + lx, originWY + ly, dir, spec);
            return;
        }
        StampObjectBox(dst, originWX + lx, originWY + ly, dir, spec);
    }

    private static void ParseSurfaceTileBytes(byte[] buf, int start, int end, int cwx, int cwy, Dictionary<long, WorldCellInfo> dst, ref HashSet<long> tile1Local)
    {
        int lx = 0, ly = 0, tid = -1;
        int idx = start;
        while (idx < end)
        {
            if (!TryReadVarint(buf, end, ref idx, out ulong key)) break;
            int fn = (int)(key >> 3);
            int wt = (int)(key & 7);
            if (wt == 0)
            {
                if (!TryReadVarint(buf, end, ref idx, out ulong v)) break;
                int iv = unchecked((int)(uint)v);
                if (fn == 1) lx = iv;
                else if (fn == 2) ly = iv;
                else if (fn == 3) tid = iv;
            }
            else if (wt == 1) idx += 8;
            else if (wt == 5) idx += 4;
            else if (wt == 2)
            {
                if (!TryReadVarint(buf, end, ref idx, out ulong slen)) break;
                int subLen = (int)slen;
                if (subLen < 0) break;
                idx += subLen;
            }
            else break;
        }

        if (tid == 1)
        {
            tile1Local ??= new HashSet<long>(512);
            tile1Local.Add(PackCellKey(lx, ly));
        }
        if (IsDrivableTileId(tid))
            AddStreetCell(dst, cwx + lx, cwy + ly);
    }

    private static void ParseBuildingBytes(
        byte[] buf, int start, int end, int cwx, int cwy,
        Dictionary<int, TerrainAttrSpec> attrMap, Dictionary<long, WorldCellInfo> dst,
        bool area61GateOpened)
    {
        int bx = 0, by = 0;
        bool parsedFloor0 = false;
        int idx = start;

        int s = start;
        while (s < end)
        {
            if (!TryReadVarint(buf, end, ref s, out ulong key)) break;
            int fn = (int)(key >> 3);
            int wt = (int)(key & 7);
            if (wt == 0)
            {
                if (!TryReadVarint(buf, end, ref s, out ulong v)) break;
                if (fn == 1) bx = unchecked((int)(uint)v);
                else if (fn == 2) by = unchecked((int)(uint)v);
            }
            else if (wt == 1) s += 8;
            else if (wt == 5) s += 4;
            else if (wt == 2)
            {
                if (!TryReadVarint(buf, end, ref s, out ulong slen)) break;
                int subLen = (int)slen;
                if (subLen < 0) break;
                s += subLen;
            }
            else break;
        }

        int obX = cwx + bx;
        int obY = cwy + by;
        while (idx < end)
        {
            if (!TryReadVarint(buf, end, ref idx, out ulong key)) break;
            int fn = (int)(key >> 3);
            int wt = (int)(key & 7);
            if (wt == 0) { if (!TryReadVarint(buf, end, ref idx, out _)) break; }
            else if (wt == 1) idx += 8;
            else if (wt == 5) idx += 4;
            else if (wt == 2)
            {
                if (!TryReadVarint(buf, end, ref idx, out ulong slen)) break;
                int subLen = (int)slen;
                if (subLen < 0 || idx + subLen > end) break;
                if (fn == 20 && !parsedFloor0)
                {
                    parsedFloor0 = true;
                    ParseBuildingFloorBytes(buf, idx, idx + subLen, obX, obY, dst);
                }
                else if (fn == 10)
                {
                    ParseTerrainObjectBytes(buf, idx, idx + subLen, obX, obY, attrMap, dst, area61GateOpened);
                }
                idx += subLen;
            }
            else break;
        }
    }

    private static void ParseBuildingFloorBytes(byte[] buf, int start, int end, int obX, int obY, Dictionary<long, WorldCellInfo> dst)
    {
        int idx = start;
        while (idx < end)
        {
            if (!TryReadVarint(buf, end, ref idx, out ulong key)) break;
            int fn = (int)(key >> 3);
            int wt = (int)(key & 7);
            if (wt == 0) { if (!TryReadVarint(buf, end, ref idx, out _)) break; }
            else if (wt == 1) idx += 8;
            else if (wt == 5) idx += 4;
            else if (wt == 2)
            {
                if (!TryReadVarint(buf, end, ref idx, out ulong slen)) break;
                int subLen = (int)slen;
                if (subLen < 0 || idx + subLen > end) break;
                if (fn == 32 || fn == 33 || fn == 36 || fn == 37)
                {
                    int tx = 0, ty = 0;
                    int t = idx, tend = idx + subLen;
                    while (t < tend)
                    {
                        if (!TryReadVarint(buf, tend, ref t, out ulong tk)) break;
                        int tfn = (int)(tk >> 3);
                        int twt = (int)(tk & 7);
                        if (twt == 0)
                        {
                            if (!TryReadVarint(buf, tend, ref t, out ulong tv)) break;
                            if (tfn == 1) tx = unchecked((int)(uint)tv);
                            else if (tfn == 2) ty = unchecked((int)(uint)tv);
                        }
                        else if (twt == 1) t += 8;
                        else if (twt == 5) t += 4;
                        else if (twt == 2) { if (!TryReadVarint(buf, tend, ref t, out ulong ts)) break; t += (int)ts; }
                        else break;
                    }
                    AddHardStructuralTile(dst, obX + tx, obY + ty);
                }
                idx += subLen;
            }
            else break;
        }
    }

    private static void ParseVehicleBytes(byte[] buf, int start, int end, Dictionary<long, WorldCellInfo> dst)
    {
        int vid = 1;
        float vx = 0f, vy = 0f, ang = 0f;
        bool hx = false, hy = false;
        int idx = start;
        while (idx < end)
        {
            if (!TryReadVarint(buf, end, ref idx, out ulong key)) break;
            int fn = (int)(key >> 3);
            int wt = (int)(key & 7);
            if (wt == 0)
            {
                if (!TryReadVarint(buf, end, ref idx, out ulong v)) break;
                if (fn == 1) vid = unchecked((int)(uint)v);
            }
            else if (wt == 1) idx += 8;
            else if (wt == 5)
            {
                if (idx + 4 > end) break;
                float fv = BitConverter.ToSingle(buf, idx);
                if (fn == 10) { vx = fv; hx = true; }
                else if (fn == 11) { vy = fv; hy = true; }
                else if (fn == 15) { ang = fv; }
                idx += 4;
            }
            else if (wt == 2)
            {
                if (!TryReadVarint(buf, end, ref idx, out ulong slen)) break;
                int subLen = (int)slen;
                if (subLen < 0) break;
                idx += subLen;
            }
            else break;
        }

        if (hx && hy)
            StampVehicleBox(dst, vx, vy, vid, ang);
    }

    private static void ParsePropertyPairBytes(byte[] buf, int start, int end, ref List<KeyValuePair<string, string>> props)
    {
        string pk = null, pv = null;
        int idx = start;
        while (idx < end)
        {
            if (!TryReadVarint(buf, end, ref idx, out ulong key)) break;
            int fn = (int)(key >> 3);
            int wt = (int)(key & 7);
            if (wt == 0) { if (!TryReadVarint(buf, end, ref idx, out _)) break; }
            else if (wt == 1) idx += 8;
            else if (wt == 5) idx += 4;
            else if (wt == 2)
            {
                if (!TryReadVarint(buf, end, ref idx, out ulong slen)) break;
                int subLen = (int)slen;
                if (subLen < 0 || idx + subLen > end) break;
                if (fn == 1) pk = System.Text.Encoding.UTF8.GetString(buf, idx, subLen);
                else if (fn == 2) pv = System.Text.Encoding.UTF8.GetString(buf, idx, subLen);
                idx += subLen;
            }
            else break;
        }
        if (pk == "milV1" || pk == "bornLZ" || pk == "cpI2")
        {
            props ??= new List<KeyValuePair<string, string>>(4);
            props.Add(new KeyValuePair<string, string>(pk, pv ?? ""));
        }
    }

    private static bool TryReadVarint(byte[] buf, int end, ref int idx, out ulong value)
    {
        value = 0;
        int shift = 0;
        while (idx < end)
        {
            byte b = buf[idx++];
            value |= (ulong)(b & 0x7F) << shift;
            if ((b & 0x80) == 0) return true;
            shift += 7;
            if (shift >= 70) return false;
        }
        return false;
    }
}
