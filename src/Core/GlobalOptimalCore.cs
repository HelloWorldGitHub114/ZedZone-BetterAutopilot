using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace ZedZone.BetterAutopilot.Core;

public interface ILiveObstacleView
{
    int HardBlockedCount { get; }
    bool WasActivelyDriving { get; }
    Vec2 VehicleForward { get; }
    bool IsHardBlockedWorld(float wx, float wy);
    bool IsEdgeBlockedWorld(float fromWX, float fromWY, int dx, int dy);
    byte GetSoftDensityWorld(float wx, float wy);
    float GetLocalHardDistWorld(float wx, float wy, float fallback);
    void BakeToGrid(GlobalPlanGrid grid, int gen, int[] liveGen, byte[] liveFlags, byte[] liveSoft, float[] liveHardDist);
}

public delegate bool CenterSnapFunc(Vec2 worldPos, float maxRadius, out Vec2 snapped);

public sealed class BakedWorldOverlay
{
    public readonly float[] EffHardDist;   // 全障碍距离场（供野外避障、安全贴边偏移与净空检查）
    public readonly float[] RoadHardDist;  // 仅统计路面自身硬障碍的距离场（隔离路旁林木对公路速度的误杀）
    public readonly byte[] Flags;          // 0x01=HardBlocked, 0x02=BreakableBarrier, 0x04=NorthEdge, 0x08=EastEdge, 0x10=PromotesStreet, 0x20=HasWreck, 0x40=HidesMainRoad, 0x80=ExploredCell
    public readonly byte[] DiagBridge;     // 0x04=硬北边界, 0x08=硬东边界, 0x20=NE(+1,+1) 3m十字对角桥, 0x40=NW(-1,+1) 3m十字对角桥, 0x80=2x2宏块已评估标记
    public readonly byte[] ExtraObs;
    public readonly float[] ExtraSec;

    public BakedWorldOverlay(float[] effHardDist, float[] roadHardDist, byte[] flags, byte[] diagBridge, byte[] extraObs, float[] extraSec)
    {
        EffHardDist = effHardDist;
        RoadHardDist = roadHardDist;
        Flags = flags;
        DiagBridge = diagBridge;
        ExtraObs = extraObs;
        ExtraSec = extraSec;
    }
}

public sealed class GlobalPlanGrid
{
    public const float CellSizeM = 4.0f;
    public const float DiagSizeM = 5.656854f;
    public const float MaxDistFieldM = 24.0f;
    public const int StreetPromotionMinTiles = 7;

    public readonly int Width;
    public readonly int Height;
    public readonly float OriginWX;
    public readonly float OriginWY;
    public readonly int BaseGx;
    public readonly int BaseGy;
    public readonly float[] BaseCost;
    public readonly byte[] Tier;
    public readonly byte[] Street;
    public readonly int[] Component;
    public readonly byte[] ObstacleTiles;
    public readonly float[] HardDistM;
    public readonly float[] RoadHardDistM;
    public readonly float[] RoadDistM;
    private readonly object _worldDistLock = new object();
    private WorldKnowledgeSnapshot _cachedWorldSnap;
    private BakedWorldOverlay _cachedOverlay;
    private ushort[] _overlayHardMask;
    private ushort[] _overlayStructMask;

    public GlobalPlanGrid(
        int width,
        int height,
        float originWX,
        float originWY,
        float[] baseCost,
        byte[] tier,
        byte[] street,
        int[] component,
        byte[] obstacleTiles,
        float[] hardDistM,
        float[] roadDistM)
    {
        Width = width;
        Height = height;
        OriginWX = originWX;
        OriginWY = originWY;
        BaseGx = (int)MathF.Floor(originWX * 0.25f);
        BaseGy = (int)MathF.Floor(originWY * 0.25f);
        BaseCost = baseCost;
        Tier = tier;
        Street = street;
        Component = component;
        ObstacleTiles = obstacleTiles;
        HardDistM = hardDistM;
        RoadHardDistM = BuildRoadHardDistanceField(width, height, baseCost, tier, street);
        RoadDistM = roadDistM;
    }

    public void RefreshStaticFieldsInPlace()
    {
        FillHardDistanceField(Width, Height, BaseCost, HardDistM);
        FillRoadHardDistanceField(Width, Height, BaseCost, Tier, Street, RoadHardDistM);
        FillRoadDistanceField(Width, Height, BaseCost, Tier, Street, RoadDistM);
        lock (_worldDistLock)
        {
            _cachedWorldSnap = null;
        }
    }

    public static bool IsHardBlocked(float cost) => float.IsPositiveInfinity(cost) || float.IsNaN(cost);

    public bool InGrid(Vec2 p)
    {
        int cx = (int)MathF.Floor((p.X - (OriginWX - 2f)) * 0.25f);
        int cy = (int)MathF.Floor((p.Y - (OriginWY - 2f)) * 0.25f);
        return (uint)cx < (uint)Width && (uint)cy < (uint)Height;
    }

    public bool IsPavedRoadWorld(Vec2 p)
    {
        int cx = (int)MathF.Floor((p.X - (OriginWX - 2f)) * 0.25f);
        int cy = (int)MathF.Floor((p.Y - (OriginWY - 2f)) * 0.25f);
        if ((uint)cx >= (uint)Width || (uint)cy >= (uint)Height) return false;
        int idx = cy * Width + cx;
        return Tier[idx] >= 1 || Street[idx] != 0;
    }

    public int CellOf(Vec2 p)
    {
        int cx = (int)MathF.Floor((p.X - (OriginWX - 2f)) * 0.25f);
        int cy = (int)MathF.Floor((p.Y - (OriginWY - 2f)) * 0.25f);
        return (uint)cx < (uint)Width && (uint)cy < (uint)Height ? cy * Width + cx : -1;
    }

    public Vec2 CellCenter(int idx) => new(OriginWX + (idx % Width) * CellSizeM, OriginWY + (idx / Width) * CellSizeM);

    public static float[] BuildHardDistanceField(int w, int h, float[] baseCost)
    {
        float[] dist = new float[w * h];
        FillHardDistanceField(w, h, baseCost, dist);
        return dist;
    }

    public static void FillHardDistanceField(int w, int h, float[] baseCost, float[] dist)
    {
        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            bool edgeY = (y == 0 || y == h - 1);
            for (int x = 0; x < w; x++)
            {
                int idx = row + x;
                dist[idx] = (edgeY || x == 0 || x == w - 1 || IsHardBlocked(baseCost[idx])) ? 0f : MaxDistFieldM;
            }
        }
        RunChamfer2Pass(w, h, dist);
    }

    public static float[] BuildRoadHardDistanceField(int w, int h, float[] baseCost, byte[] tier, byte[] street)
    {
        float[] dist = new float[w * h];
        FillRoadHardDistanceField(w, h, baseCost, tier, street, dist);
        return dist;
    }

    public static void FillRoadHardDistanceField(int w, int h, float[] baseCost, byte[] tier, byte[] street, float[] dist)
    {
        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            bool edgeY = (y == 0 || y == h - 1);
            for (int x = 0; x < w; x++)
            {
                int idx = row + x;
                bool isRoad = tier[idx] >= 1 || street[idx] != 0;
                dist[idx] = (edgeY || x == 0 || x == w - 1 || (isRoad && IsHardBlocked(baseCost[idx]))) ? 0f : MaxDistFieldM;
            }
        }
        RunChamfer2Pass(w, h, dist);
    }

    public BakedWorldOverlay GetBakedWorldOverlay(WorldKnowledgeSnapshot worldSnap)
    {
        if (worldSnap == null || (worldSnap.CellCount == 0 && !worldSnap.HasExploredChunkIndex))
            return null;

        int n = Width * Height;
        BakedWorldOverlay overlay;
        lock (_worldDistLock)
        {
            if (ReferenceEquals(_cachedWorldSnap, worldSnap) && _cachedOverlay != null)
                return _cachedOverlay;

            // 同图复用已分配的全图缓冲区，彻底消除每次新区块加载后重规划产生 ~20MB LOH 大对象垃圾
            overlay = _cachedOverlay != null && _cachedOverlay.EffHardDist.Length == n
                ? _cachedOverlay
                : new BakedWorldOverlay(new float[n], new float[n], new byte[n], new byte[n], new byte[n], new float[n]);

            float[] d = overlay.EffHardDist;
            float[] dRoad = overlay.RoadHardDist;
            byte[] flags = overlay.Flags;
            byte[] diagBridge = overlay.DiagBridge;
            byte[] extraObs = overlay.ExtraObs;
            float[] extraSec = overlay.ExtraSec;

            Array.Clear(flags, 0, n);
            Array.Clear(diagBridge, 0, n);
            Array.Clear(extraObs, 0, n);
            Array.Clear(extraSec, 0, n);

            for (int y = 0; y < Height; y++)
            {
                int row = y * Width;
                bool edgeY = (y == 0 || y == Height - 1);
                for (int x = 0; x < Width; x++)
                {
                    int idx = row + x;
                    bool border = edgeY || x == 0 || x == Width - 1;
                    bool staticBlocked = IsHardBlocked(BaseCost[idx]);
                    bool staticRoad = Tier[idx] >= 1 || Street[idx] != 0;
                    d[idx] = (border || staticBlocked) ? 0f : MaxDistFieldM;
                    dRoad[idx] = (border || (staticRoad && staticBlocked)) ? 0f : MaxDistFieldM;
                }
            }

            int baseGx = BaseGx;
            int baseGy = BaseGy;

            // 标记已探索区块覆盖的全部 4m 网格，区分已探明开阔地与未知林地迷雾
            if (worldSnap.HasExploredChunkIndex)
            {
                foreach (long ck in worldSnap.ExploredChunks)
                {
                    int cx = (int)(ck >> 32);
                    int cy = (int)ck;
                    int cwx = cx * WorldChunkDecoder.ChunkSize;
                    int cwy = cy * WorldChunkDecoder.ChunkSize;
                    int x0 = Math.Max(0, (int)MathF.Floor((cwx - 48f) * 0.25f) - baseGx);
                    int x1 = Math.Min(Width - 1, (int)MathF.Floor((cwx + 47f) * 0.25f) - baseGx);
                    int y0 = Math.Max(0, (int)MathF.Floor((cwy - 48f) * 0.25f) - baseGy);
                    int y1 = Math.Min(Height - 1, (int)MathF.Floor((cwy + 47f) * 0.25f) - baseGy);
                    for (int y = y0; y <= y1; y++)
                    {
                        int row = y * Width;
                        for (int x = x0; x <= x1; x++)
                            flags[row + x] |= 0x80;
                    }
                }
            }

            if (_overlayHardMask == null || _overlayHardMask.Length != n)
            {
                _overlayHardMask = new ushort[n];
                _overlayStructMask = new ushort[n];
            }
            else
            {
                Array.Clear(_overlayHardMask, 0, n);
                Array.Clear(_overlayStructMask, 0, n);
            }
            ushort[] hardMaskGrid = _overlayHardMask;
            ushort[] structMaskGrid = _overlayStructMask;
            int wGrid = Width;
            int hGrid = Height;

            ushort GetStructAt(int gxL, int gyL) =>
                ((uint)gxL < (uint)wGrid && (uint)gyL < (uint)hGrid) ? structMaskGrid[gyL * wGrid + gxL] : (ushort)0;
            ushort GetHardAt(int gxL, int gyL) =>
                ((uint)gxL < (uint)wGrid && (uint)gyL < (uint)hGrid) ? hardMaskGrid[gyL * wGrid + gxL] : (ushort)0;

            bool HasInteriorPinchFast(int xL, int yL, ushort mask)
            {
                int cnt = BitOperations.PopCount(mask);
                if (cnt < 3) return false;

                int r1Cnt = BitOperations.PopCount((uint)(mask & 0x00F0));
                int r2Cnt = BitOperations.PopCount((uint)(mask & 0x0F00));
                if (r1Cnt >= 1 || r2Cnt >= 1)
                {
                    ushort mW = GetStructAt(xL - 1, yL);
                    ushort mE = GetStructAt(xL + 1, yL);
                    int RowClear(int row)
                    {
                        int sh = row * 4;
                        int cl = (((mW >> (sh + 3)) & 1) == 0 ? 1 : 0);
                        for (int c = 0; c < 4; c++)
                            if (((mask >> (sh + c)) & 1) == 0) cl |= 1 << (c + 1);
                        if (((mE >> sh) & 1) == 0) cl |= 1 << 5;
                        return cl;
                    }
                    int rc1 = r1Cnt >= 1 ? RowClear(1) : 0x3F;
                    int rc2 = r2Cnt >= 1 ? RowClear(2) : 0x3F;
                    if (r1Cnt >= 3 && !LiveGridDownsampler.HasTwoWideOpeningInSeam(rc1)) return true;
                    if (r2Cnt >= 3 && !LiveGridDownsampler.HasTwoWideOpeningInSeam(rc2)) return true;
                    if (r1Cnt >= 1 && r2Cnt >= 1 &&
                        !LiveGridDownsampler.HasThreeWideOpeningInSeam(rc1) &&
                        !LiveGridDownsampler.HasThreeWideOpeningInSeam(rc2))
                        return true;
                }

                int c1Cnt = BitOperations.PopCount((uint)(mask & 0x2222));
                int c2Cnt = BitOperations.PopCount((uint)(mask & 0x4444));
                if (c1Cnt >= 1 || c2Cnt >= 1)
                {
                    ushort mS = GetStructAt(xL, yL - 1);
                    ushort mN = GetStructAt(xL, yL + 1);
                    int ColClear(int col)
                    {
                        int cl = (((mS >> (12 + col)) & 1) == 0 ? 1 : 0);
                        for (int r = 0; r < 4; r++)
                            if (((mask >> (r * 4 + col)) & 1) == 0) cl |= 1 << (r + 1);
                        if (((mN >> col) & 1) == 0) cl |= 1 << 5;
                        return cl;
                    }
                    int cc1 = c1Cnt >= 1 ? ColClear(1) : 0x3F;
                    int cc2 = c2Cnt >= 1 ? ColClear(2) : 0x3F;
                    if (c1Cnt >= 3 && !LiveGridDownsampler.HasTwoWideOpeningInSeam(cc1)) return true;
                    if (c2Cnt >= 3 && !LiveGridDownsampler.HasTwoWideOpeningInSeam(cc2)) return true;
                    if (c1Cnt >= 1 && c2Cnt >= 1 &&
                        !LiveGridDownsampler.HasThreeWideOpeningInSeam(cc1) &&
                        !LiveGridDownsampler.HasThreeWideOpeningInSeam(cc2))
                        return true;
                }
                return false;
            }

            bool IsNorthSeamBlockedFast(int xL, int yL)
            {
                ushort m0 = GetStructAt(xL, yL);
                ushort mN = GetStructAt(xL, yL + 1);
                int mid = ((m0 >> 12) & 0xF) | (mN & 0xF);
                if (mid == 0) return false;
                ushort mW = GetStructAt(xL - 1, yL);
                ushort mNW = GetStructAt(xL - 1, yL + 1);
                ushort mE = GetStructAt(xL + 1, yL);
                ushort mNE = GetStructAt(xL + 1, yL + 1);
                int cl = ((((mW >> 15) | (mNW >> 3)) & 1) == 0 ? 1 : 0);
                for (int c = 0; c < 4; c++)
                    if (((mid >> c) & 1) == 0) cl |= 1 << (c + 1);
                if ((((mE >> 12) | mNE) & 1) == 0) cl |= 1 << 5;
                return !LiveGridDownsampler.HasTwoWideOpeningInSeam(cl);
            }

            bool IsEastSeamBlockedFast(int xL, int yL)
            {
                ushort m0 = GetStructAt(xL, yL);
                ushort mE = GetStructAt(xL + 1, yL);
                bool any = false;
                int cl = 0;
                for (int r = 0; r < 4; r++)
                {
                    int b = ((m0 >> (r * 4 + 3)) & 1) | ((mE >> (r * 4)) & 1);
                    if (b != 0) any = true;
                    else cl |= 1 << (r + 1);
                }
                if (!any) return false;
                ushort mS = GetStructAt(xL, yL - 1);
                ushort mSE = GetStructAt(xL + 1, yL - 1);
                ushort mN = GetStructAt(xL, yL + 1);
                ushort mNE = GetStructAt(xL + 1, yL + 1);
                if ((((mS >> 15) | (mSE >> 12)) & 1) == 0) cl |= 1 << 0;
                if ((((mN >> 3) | mNE) & 1) == 0) cl |= 1 << 5;
                return !LiveGridDownsampler.HasTwoWideOpeningInSeam(cl);
            }

            void EvalDiagBlock(int bx, int by)
            {
                if ((uint)bx >= (uint)(wGrid - 1) || (uint)by >= (uint)(hGrid - 1)) return;
                int bIdx = by * wGrid + bx;
                if ((diagBridge[bIdx] & 0x80) != 0) return;
                diagBridge[bIdx] |= 0x80;
                ushort m00 = structMaskGrid[bIdx];
                ushort m10 = structMaskGrid[bIdx + 1];
                ushort m01 = structMaskGrid[bIdx + wGrid];
                ushort m11 = structMaskGrid[bIdx + wGrid + 1];
                if ((m00 | m10 | m01 | m11) == 0) return;
                if (LiveGridDownsampler.Has2x2DiagonalBridge(m00, m10, m01, m11, isNE: true))
                    diagBridge[bIdx] |= 0x20;
                if (LiveGridDownsampler.Has2x2DiagonalBridge(m00, m10, m01, m11, isNE: false))
                    diagBridge[bIdx + 1] |= 0x40;
            }

            HashSet<int> wreckWallCells = null;
            var structCells = new List<int>(4096);

            foreach (var kv in worldSnap.Cells)
            {
                int gx = (int)(kv.Key >> 32);
                int gy = (int)kv.Key;
                int x = gx - baseGx;
                int y = gy - baseGy;
                if ((uint)x >= (uint)wGrid || (uint)y >= (uint)hGrid) continue;

                int idx = y * wGrid + x;
                WorldCellInfo wc = kv.Value;
                bool hidesRoad = wc.HidesMainRoad;
                byte effTier = hidesRoad ? (byte)0 : Tier[idx];
                bool promotesStreet = wc.StreetTiles >= StreetPromotionMinTiles && Street[idx] == 0;
                bool isRoad = effTier >= 1 || Street[idx] != 0 || promotesStreet;
                ushort structMask = (ushort)(wc.HardMask | wc.BreakableMask);
                bool hardCell = WorldKnowledgeSnapshot.IsHardBlockedCell(wc, isRoad);
                bool breakWall = WorldKnowledgeSnapshot.IsBreakableBarrierCell(wc, isRoad);
                if (structMask != 0)
                {
                    hardMaskGrid[idx] = wc.HardMask;
                    structMaskGrid[idx] = structMask;
                    structCells.Add(idx);
                    if (!hardCell && !breakWall)
                    {
                        int sc = BitOperations.PopCount(structMask);
                        if (sc >= 7 || (sc >= 3 && LiveGridDownsampler.IsBisected4x4(structMask, sc)))
                        {
                            if (wc.HardMask != 0) hardCell = true;
                            else breakWall = true;
                        }
                    }
                }

                byte f = (byte)(flags[idx] | (wc.EdgeBits & 0x0C));
                if ((wc.EdgeBits & 0x0C) != 0) diagBridge[idx] |= (byte)(wc.EdgeBits & 0x0C);
                if (hardCell) f |= 0x01;
                if (breakWall) f |= 0x02;
                if (promotesStreet) f |= 0x10;
                if (wc.HasAccidentPlan) f |= 0x20;
                if (hidesRoad) f |= 0x40;
                flags[idx] = f;

                int eo = 0;
                float es = 0f;
                if (wc.HardTiles > 0)
                {
                    eo += Math.Min(8, (int)wc.HardTiles);
                    // 野外非道路 4m 格内聚集 3 棵及以上实体树干时实际净空极窄，施加软阻力引导优先取道邻近空地或大路（不封死，林内目标仍可达）
                    if (!isRoad && !hardCell && wc.HardMask == 0 && wc.HardTiles >= 3)
                        es += 3.5f * Math.Min(4, wc.HardTiles - 2);
                }
                if (wc.HasWreck)
                {
                    eo += 6;
                    es += 2.5f;
                }
                else if (wc.HasAccidentPlan && isRoad && (flags[idx] & 0x80) == 0)
                {
                    // 未探索区块预设事故点仅作轻度权重提示，避免在相邻平行公路间无故横穿隔离带换道
                    eo += 1;
                    es += 0.6f;
                }
                if (wc.HasVehicle)
                {
                    eo += 5;
                    es += 2.5f;
                }
                if ((wc.HasWreck || wc.HasVehicle) && BitOperations.PopCount(wc.HardMask) >= 5)
                {
                    wreckWallCells ??= new HashSet<int>(256);
                    wreckWallCells.Add(idx);
                }
                if (wc.BreakableTiles > 0)
                {
                    if (breakWall)
                        es += 2.5f * Math.Min(6, (int)wc.BreakableTiles);
                    else if (isRoad)
                        es += 0.15f * Math.Min(4, (int)wc.BreakableTiles);
                    else
                        es += 0.65f * Math.Min(4, (int)wc.BreakableTiles);
                }
                extraObs[idx] = (byte)Math.Min(255, eo);
                extraSec[idx] = es;

                if (d[idx] > 0f)
                {
                    if (hardCell || breakWall)
                        d[idx] = 0f;
                    else if (wc.HasWreck || wc.HasVehicle)
                        d[idx] = MathF.Min(d[idx], 2.0f);
                    else if ((f & 0x0C) != 0)
                        d[idx] = MathF.Min(d[idx], 2.5f);
                    else if (!isRoad && wc.HardMask == 0 && wc.HardTiles >= 3)
                        d[idx] = MathF.Min(d[idx], 1.5f);
                    else if (!isRoad && wc.HardMask == 0 && wc.HardTiles == 2)
                        d[idx] = MathF.Min(d[idx], 3.5f);
                }

                if (isRoad && dRoad[idx] > 0f)
                {
                    if (hardCell || breakWall)
                        dRoad[idx] = 0f;
                    else if (wc.HasWreck || wc.HasVehicle)
                        dRoad[idx] = MathF.Min(dRoad[idx], 2.0f);
                    else if ((f & 0x0C) != 0)
                        dRoad[idx] = MathF.Min(dRoad[idx], 2.5f);
                }
            }

            // 第二遍仅扫描含 1m 结构掩码的稀疏网格，基于连续内存数组 O(1) 计算跨格接缝、内部夹窄与对角桥（消除百万级字典哈希查找）
            for (int si = 0; si < structCells.Count; si++)
            {
                int idx = structCells[si];
                int x = idx % wGrid;
                int y = idx / wGrid;
                ushort sm = structMaskGrid[idx];
                ushort hm = hardMaskGrid[idx];
                byte f = flags[idx];
                if ((f & 0x03) == 0 && HasInteriorPinchFast(x, y, sm))
                {
                    if (hm != 0) f |= 0x01;
                    else f |= 0x02;
                    d[idx] = 0f;
                    bool isRoad = ((f & 0x40) == 0 && Tier[idx] >= 1) || Street[idx] != 0 || (f & 0x10) != 0;
                    if (isRoad) dRoad[idx] = 0f;
                }

                if (IsNorthSeamBlockedFast(x, y))
                {
                    f |= 0x04;
                    if ((((hm >> 12) & 0xF) | (GetHardAt(x, y + 1) & 0xF)) != 0)
                        diagBridge[idx] |= 0x04;
                }
                if (IsEastSeamBlockedFast(x, y))
                {
                    f |= 0x08;
                    if (((hm & 0x8888) | (GetHardAt(x + 1, y) & 0x1111)) != 0)
                        diagBridge[idx] |= 0x08;
                }
                if (y > 0 && IsNorthSeamBlockedFast(x, y - 1))
                {
                    flags[idx - wGrid] |= 0x04;
                    if ((((GetHardAt(x, y - 1) >> 12) & 0xF) | (hm & 0xF)) != 0)
                        diagBridge[idx - wGrid] |= 0x04;
                }
                if (x > 0 && IsEastSeamBlockedFast(x - 1, y))
                {
                    flags[idx - 1] |= 0x08;
                    if (((GetHardAt(x - 1, y) & 0x8888) | (hm & 0x1111)) != 0)
                        diagBridge[idx - 1] |= 0x08;
                }
                flags[idx] = f;
                if ((f & 0x0C) != 0)
                {
                    if (d[idx] > 2.5f) d[idx] = 2.5f;
                    bool isRoad = ((f & 0x40) == 0 && Tier[idx] >= 1) || Street[idx] != 0 || (f & 0x10) != 0;
                    if (isRoad && dRoad[idx] > 2.5f) dRoad[idx] = 2.5f;
                }

                EvalDiagBlock(x, y);
                EvalDiagBlock(x - 1, y);
                EvalDiagBlock(x, y - 1);
                EvalDiagBlock(x - 1, y - 1);
            }

            // 仅遍历稀疏车墙集合（通常约数百至千余格，耗时 <0.1ms），识别停车场/广场（effTier == 0）中
            // 被左右或上下密集车墙夹出的单格窄车位缝，施加高软代价比（等效约 280m 绕行，仍低于破栏代价），
            // 使全局规划首轮直接绕向宽敞主通道或停车场边缘，不作用于主干公路车祸现场且无路可走时仍可通行。
            if (wreckWallCells != null && wreckWallCells.Count >= 2)
            {
                foreach (int wIdx in wreckWallCells)
                {
                    int wx = wIdx % Width;
                    int wy = wIdx / Width;
                    if (wx + 2 < Width && wreckWallCells.Contains(wIdx + 2))
                    {
                        int mid = wIdx + 1;
                        byte midTier = (flags[mid] & 0x40) != 0 ? (byte)0 : Tier[mid];
                        if ((flags[mid] & 0x01) == 0 && midTier == 0 && extraSec[mid] < 25.0f)
                        {
                            extraObs[mid] = (byte)Math.Min(255, extraObs[mid] + 8);
                            extraSec[mid] += 28.0f;
                        }
                    }
                    if (wy + 2 < Height && wreckWallCells.Contains(wIdx + 2 * Width))
                    {
                        int mid = wIdx + Width;
                        byte midTier = (flags[mid] & 0x40) != 0 ? (byte)0 : Tier[mid];
                        if ((flags[mid] & 0x01) == 0 && midTier == 0 && extraSec[mid] < 25.0f)
                        {
                            extraObs[mid] = (byte)Math.Min(255, extraObs[mid] + 8);
                            extraSec[mid] += 28.0f;
                        }
                    }
                }
            }

            RunChamfer2Pass(Width, Height, d);
            RunChamfer2Pass(Width, Height, dRoad);

            _cachedWorldSnap = worldSnap;
            _cachedOverlay = overlay;
            return overlay;
        }
    }

    public float[] GetEffectiveHardDist(WorldKnowledgeSnapshot worldSnap)
    {
        BakedWorldOverlay overlay = GetBakedWorldOverlay(worldSnap);
        return overlay != null ? overlay.EffHardDist : HardDistM;
    }

    public static float[] BuildRoadDistanceField(int w, int h, float[] baseCost, byte[] tier, byte[] street)
    {
        float[] dist = new float[w * h];
        FillRoadDistanceField(w, h, baseCost, tier, street, dist);
        return dist;
    }

    public static void FillRoadDistanceField(int w, int h, float[] baseCost, byte[] tier, byte[] street, float[] dist)
    {
        int n = w * h;
        for (int i = 0; i < n; i++)
        {
            bool passableRoad = !IsHardBlocked(baseCost[i]) && (tier[i] >= 1 || street[i] != 0);
            dist[i] = passableRoad ? MaxDistFieldM : 0f;
        }
        RunChamfer2Pass(w, h, dist);
    }

    public static void RunChamfer2Pass(int w, int h, float[] d)
    {
        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            int prevRow = row - w;
            for (int x = 0; x < w; x++)
            {
                int i = row + x;
                float best = d[i];
                if (best <= 0f) continue;

                if (x > 0)
                {
                    float c = d[i - 1] + CellSizeM;
                    if (c < best) best = c;
                }
                if (y > 0)
                {
                    float c = d[prevRow + x] + CellSizeM;
                    if (c < best) best = c;
                    if (x > 0)
                    {
                        float cd = d[prevRow + x - 1] + DiagSizeM;
                        if (cd < best) best = cd;
                    }
                    if (x + 1 < w)
                    {
                        float cd = d[prevRow + x + 1] + DiagSizeM;
                        if (cd < best) best = cd;
                    }
                }
                d[i] = best;
            }
        }

        for (int y = h - 1; y >= 0; y--)
        {
            int row = y * w;
            int nextRow = row + w;
            for (int x = w - 1; x >= 0; x--)
            {
                int i = row + x;
                float best = d[i];
                if (best <= 0f) continue;

                if (x + 1 < w)
                {
                    float c = d[i + 1] + CellSizeM;
                    if (c < best) best = c;
                }
                if (y + 1 < h)
                {
                    float c = d[nextRow + x] + CellSizeM;
                    if (c < best) best = c;
                    if (x + 1 < w)
                    {
                        float cd = d[nextRow + x + 1] + DiagSizeM;
                        if (cd < best) best = cd;
                    }
                    if (x > 0)
                    {
                        float cd = d[nextRow + x - 1] + DiagSizeM;
                        if (cd < best) best = cd;
                    }
                }
                d[i] = best;
            }
        }
    }

    public static int[] ComputeConnectedComponents(int w, int h, float[] baseCost)
    {
        int n = w * h;
        int[] comp = new int[n];
        int[] queue = new int[Math.Min(n, 65536)];
        int cid = 0;

        for (int start = 0; start < n; start++)
        {
            if (comp[start] != 0 || IsHardBlocked(baseCost[start])) continue;
            cid++;
            int head = 0, tail = 0;
            comp[start] = cid;
            queue[tail++] = start;

            while (head != tail)
            {
                int cur = queue[head++];
                if (head == queue.Length) head = 0;
                int cx = cur % w, cy = cur / w;

                for (int dy = -1; dy <= 1; dy++)
                {
                    int ny = cy + dy;
                    if ((uint)ny >= (uint)h) continue;
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        if (dx == 0 && dy == 0) continue;
                        int nx = cx + dx;
                        if ((uint)nx >= (uint)w) continue;
                        int nxt = ny * w + nx;
                        if (comp[nxt] != 0 || IsHardBlocked(baseCost[nxt])) continue;
                        if (dx != 0 && dy != 0)
                        {
                            if (IsHardBlocked(baseCost[cy * w + nx]) || IsHardBlocked(baseCost[ny * w + cx]))
                                continue;
                        }
                        comp[nxt] = cid;
                        if ((tail + 1) % queue.Length == head)
                            Array.Resize(ref queue, queue.Length * 2);
                        queue[tail++] = nxt;
                        if (tail == queue.Length) tail = 0;
                    }
                }
            }
        }

        return comp;
    }
}

public sealed class GlobalPlanConfig
{
    public float VehicleTopSpeed = 0f;
    public float HighwaySpeed = 16.0f;
    public float SecondarySpeed = 14.5f;
    public float DirtSpeed = 11.5f;
    public float FieldSpeed = 10.0f;
    public bool PreferRoads = true;
    public float OffroadMult = 4.0f;
    public float ClearanceWeight = 1.0f;
    public float PlanningBudgetMs = 650.0f;
    public float PenaltyCellExtraSec = 35.0f;
    public float BackwardsHeadingPenaltySec = 18.0f;
    /// <summary>
    /// Pass 1 主动撞穿纯可破坏薄围栏的等效绕路秒数门槛；0 表示仅死路 Pass 2 兜底，>= 20 表示绕路超该秒数时允许直接穿薄围栏。
    /// </summary>
    public float BreakableFenceDetourSec = 0f;
}

public sealed class GlobalPlanResult
{
    public AutopilotRouteData Route;
    public Vec2 AdjustedGoal;
    public bool IsPartial;
    public bool UsedPass2;
    public bool TimedOut;
    public bool Cancelled;
    public float EstimatedSeconds;
    public int Expanded;
    public float ElapsedMs;
    public long WorldRevision;
}

/// <summary>
/// 纯 C# 全局时间最优宽净空寻路内核：游戏本体与离线 2D 仿真器完全共用此同一套实现，
/// 确保 A* 路网代价、全图区块知识权重、拉直、圆弧倒角以及重规划替代防抖在两侧完全一致。
/// </summary>
public static class GlobalOptimalCore
{
    private sealed class SearchWorkspace
    {
        public float[] G = Array.Empty<float>();
        public int[] Parent = Array.Empty<int>();
        public byte[] InDir = Array.Empty<byte>();
        public int[] SeenGen = Array.Empty<int>();
        public int[] ClosedGen = Array.Empty<int>();
        public int Generation;

        public int[] PenaltyGen = Array.Empty<int>();
        public int PenaltyStampGen;

        public int[] LiveGen = Array.Empty<int>();
        public byte[] LiveFlags = Array.Empty<byte>();
        public byte[] LiveSoft = Array.Empty<byte>();
        public float[] LiveHardDist = Array.Empty<float>();
        public int LiveStampGen;

        public int[] ProbeGen = Array.Empty<int>();
        public int ProbeStampGen;
        public int[] ProbeQueue = new int[4096];

        public int[] HeapCell = new int[4096];
        public float[] HeapF = new float[4096];
        public int HeapCount;

        public void EnsureCapacity(int cellCount)
        {
            if (G.Length < cellCount)
            {
                G = new float[cellCount];
                Parent = new int[cellCount];
                InDir = new byte[cellCount];
                SeenGen = new int[cellCount];
                ClosedGen = new int[cellCount];
                PenaltyGen = new int[cellCount];
                LiveGen = new int[cellCount];
                LiveFlags = new byte[cellCount];
                LiveSoft = new byte[cellCount];
                LiveHardDist = new float[cellCount];
                ProbeGen = new int[cellCount];
                Generation = 0;
                PenaltyStampGen = 0;
                LiveStampGen = 0;
                ProbeStampGen = 0;
            }

            Generation++;
            if (Generation >= int.MaxValue - 2)
            {
                Array.Clear(SeenGen, 0, SeenGen.Length);
                Array.Clear(ClosedGen, 0, ClosedGen.Length);
                Generation = 1;
            }
            HeapCount = 0;
        }

        public int NextProbeGeneration()
        {
            ProbeStampGen++;
            if (ProbeStampGen >= int.MaxValue - 2)
            {
                Array.Clear(ProbeGen, 0, ProbeGen.Length);
                ProbeStampGen = 1;
            }
            return ProbeStampGen;
        }

        public int NextPenaltyGeneration()
        {
            PenaltyStampGen++;
            if (PenaltyStampGen >= int.MaxValue - 2)
            {
                Array.Clear(PenaltyGen, 0, PenaltyGen.Length);
                PenaltyStampGen = 1;
            }
            return PenaltyStampGen;
        }

        public int NextLiveGeneration()
        {
            LiveStampGen++;
            if (LiveStampGen >= int.MaxValue - 2)
            {
                Array.Clear(LiveGen, 0, LiveGen.Length);
                LiveStampGen = 1;
            }
            return LiveStampGen;
        }

        public void Push(int cell, float f)
        {
            if (HeapCount >= HeapCell.Length)
            {
                int nextCap = HeapCell.Length * 2;
                Array.Resize(ref HeapCell, nextCap);
                Array.Resize(ref HeapF, nextCap);
            }

            int i = HeapCount++;
            while (i > 0)
            {
                int p = (i - 1) >> 1;
                if (HeapF[p] <= f) break;
                HeapCell[i] = HeapCell[p];
                HeapF[i] = HeapF[p];
                i = p;
            }
            HeapCell[i] = cell;
            HeapF[i] = f;
        }

        public int Pop()
        {
            int root = HeapCell[0];
            HeapCount--;
            if (HeapCount > 0)
            {
                int lastCell = HeapCell[HeapCount];
                float lastF = HeapF[HeapCount];
                int i = 0;
                int half = HeapCount >> 1;
                while (i < half)
                {
                    int left = (i << 1) + 1;
                    int right = left + 1;
                    int smallest = (right < HeapCount && HeapF[right] < HeapF[left]) ? right : left;
                    if (lastF <= HeapF[smallest]) break;
                    HeapCell[i] = HeapCell[smallest];
                    HeapF[i] = HeapF[smallest];
                    i = smallest;
                }
                HeapCell[i] = lastCell;
                HeapF[i] = lastF;
            }
            return root;
        }
    }

    private static readonly object WorkspaceLock = new object();
    private static SearchWorkspace s_pooledWorkspace;

    // 8 邻域按逆时针顺序排列（相邻下标相差 45°），便于 O(1) 计算转向角度差
    // 0:E, 1:NE, 2:N, 3:NW, 4:W, 5:SW, 6:S, 7:SE
    private static readonly int[] Dx = { 1, 1, 0, -1, -1, -1, 0, 1 };
    private static readonly int[] Dy = { 0, 1, 1, 1, 0, -1, -1, -1 };
    private static readonly float[] StepLenM = { 4.0f, 5.656854f, 4.0f, 5.656854f, 4.0f, 5.656854f, 4.0f, 5.656854f };

    private static SearchWorkspace RentWorkspace()
    {
        lock (WorkspaceLock)
        {
            if (s_pooledWorkspace != null)
            {
                var ws = s_pooledWorkspace;
                s_pooledWorkspace = null;
                return ws;
            }
        }
        return new SearchWorkspace();
    }

    private static void ReturnWorkspace(SearchWorkspace ws)
    {
        if (ws == null) return;
        lock (WorkspaceLock)
        {
            if (s_pooledWorkspace == null)
                s_pooledWorkspace = ws;
        }
    }

    public static bool ShouldAcceptReplacement(
        AutopilotRouteData active,
        float activeProgressS,
        Vec2 vehiclePos,
        Vec2 vehicleFwd,
        AutopilotRouteData candidate,
        bool forceBlockedOrOffRoute,
        bool activeIsPartial = false,
        bool candidateIsPartial = false,
        float goalImproveM = 0f)
    {
        if (active == null || forceBlockedOrOffRoute) return true;
        if (candidate == null) return false;
        // 大门开启或新区块打通后，新路线从“外围临停”恢复直达或明显更靠近真实目标时立即放行替换
        if ((activeIsPartial && !candidateIsPartial) || goalImproveM >= 6.0f) return true;

        float activeRemLen = MathF.Max(0f, active.Length - activeProgressS);
        float linearRemSec = active.EstimatedSeconds > 0f
            ? active.EstimatedSeconds * (1f - Math.Clamp(activeProgressS / MathF.Max(1f, active.Length), 0f, 1f))
            : activeRemLen / 8f;
        float remainingSec = activeRemLen > 1f
            ? MathF.Min(linearRemSec, activeRemLen / 5.5f + 4f)
            : linearRemSec;

        if (vehicleFwd.LengthSquared > 0.25f)
        {
            Vec2 fwd = vehicleFwd.Normalized;
            Vec2 tan4 = candidate.TangentAt(MathF.Min(4f, candidate.Length * 0.5f));
            Vec2 chord = candidate.PointAt(MathF.Min(18f, candidate.Length * 0.5f)) - vehiclePos;
            bool chordBack = chord.LengthSquared > 9f && Vec2.Dot(fwd, chord.Normalized) < -0.25f;
            if ((Vec2.Dot(fwd, tan4) < -0.25f || chordBack) &&
                candidate.EstimatedSeconds >= remainingSec * 0.55f)
            {
                return false;
            }
        }

        if (candidate.Length > activeRemLen * 1.18f + 16f &&
            candidate.EstimatedSeconds >= remainingSec * 0.72f)
        {
            return false;
        }

        return remainingSec - candidate.EstimatedSeconds >= MathF.Max(3.5f, remainingSec * 0.14f);
    }

    public static GlobalPlanResult Plan(
        GlobalPlanGrid fields,
        Vec2 start,
        Vec2 goal,
        GlobalPlanConfig cfg,
        ILiveObstacleView liveMap = null,
        WorldKnowledgeSnapshot worldSnap = null,
        IReadOnlyList<int> penaltyCells = null,
        CenterSnapFunc trySnapCenter = null,
        Func<bool> isCancelled = null)
    {
        if (fields == null || cfg == null) return null;

        var sw = Stopwatch.StartNew();
        if (isCancelled != null && isCancelled())
        {
            return new GlobalPlanResult { Cancelled = true, ElapsedMs = (float)sw.Elapsed.TotalMilliseconds };
        }

        int w = fields.Width;
        int h = fields.Height;
        int n = w * h;
        if (!fields.InGrid(start) || !fields.InGrid(goal)) return null;

        int rawStart = fields.CellOf(start);
        int rawGoal = fields.CellOf(goal);
        if (rawStart < 0 || rawStart >= n || rawGoal < 0 || rawGoal >= n) return null;

        BakedWorldOverlay worldOverlay = fields.GetBakedWorldOverlay(worldSnap);
        // 单独计量 A* 搜索预算，避免首次新区块烘焙世界距离场抢占寻路时限（总耗时 ElapsedMs 仍如实统计）
        var searchSw = Stopwatch.StartNew();
        float[] effHardDist = worldOverlay != null ? worldOverlay.EffHardDist : fields.HardDistM;
        float[] roadHardDist = worldOverlay != null ? worldOverlay.RoadHardDist : fields.RoadHardDistM;

        int startCell = FindNearestPassable(fields, null, null, rawStart, 10, -1, allowBreakable: true);
        if (startCell < 0) return null;

        int startComp = fields.Component[startCell];
        int goalCell = FindBestArrivalCell(fields, liveMap, worldSnap, effHardDist, rawGoal, 10, startComp);
        if (goalCell < 0) return null;

        long worldRev = worldSnap?.Revision ?? 0L;
        float originWX = fields.OriginWX;
        float originWY = fields.OriginWY;
        bool rawGoalStaticHard = GlobalPlanGrid.IsHardBlocked(fields.BaseCost[rawGoal]);
        bool rawGoalLiveHard = liveMap != null && liveMap.IsHardBlockedWorld(goal.X, goal.Y);
        bool rawGoalWorldHard = false;
        if (worldSnap != null && worldSnap.TryGetCellWorld(goal.X, goal.Y, out var wcGoal))
        {
            rawGoalWorldHard = wcGoal.HasVehicle || (wcGoal.WallFlags & 0x01) != 0 || wcGoal.HardTiles >= 6;
        }
        bool keepExactRoadGoal = !rawGoalStaticHard && !rawGoalLiveHard && !rawGoalWorldHard &&
                                 goalCell != rawGoal &&
                                 IsRoadCell(fields, worldSnap, rawGoal) &&
                                 Vec2.Distance(fields.CellCenter(goalCell), goal) <= 6.0f &&
                                 !IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, goalCell, rawGoal);
        bool goalWasAdjusted = !keepExactRoadGoal && (goalCell != rawGoal || rawGoalStaticHard || rawGoalLiveHard);

        if (startCell == goalCell)
            return null;

        // 按载具真实极速封顶各路面等级的规划巡航速度，防止低速电动车或叉车误估公路耗时
        float vehicleCap = cfg.VehicleTopSpeed > 2.0f ? cfg.VehicleTopSpeed : cfg.HighwaySpeed;
        float hwySpd = Math.Clamp(Math.Min(cfg.HighwaySpeed, vehicleCap), 4.0f, 24.0f);
        float secSpd = Math.Clamp(Math.Min(cfg.SecondarySpeed, hwySpd * 0.96f), 3.6f, hwySpd);
        // 城镇铺装街道严格低于二级公路，作为城镇与终点接入而不替代干线走廊
        float streetSpd = Math.Clamp(Math.Min(secSpd * 0.78f, hwySpd * 0.76f), 3.0f, secSpd * 0.85f);
        // 狭窄土路（Tier 1）按有效极速的 ~0.58x 规划，与二级/主干公路拉开差距
        float dirtSpd = Math.Clamp(Math.Min(cfg.DirtSpeed, hwySpd * 0.58f), 2.5f, secSpd * 0.68f);
        float fieldSpd = Math.Clamp(Math.Min(cfg.FieldSpeed, hwySpd * 0.88f), 2.5f, hwySpd);
        bool preferRoads = cfg.PreferRoads;
        float offroadMult = Math.Clamp(cfg.OffroadMult, 1.0f, 12.0f);
        float clearWeight = Math.Clamp(cfg.ClearanceWeight, 0.2f, 3.0f);
        float budgetMs = Math.Clamp(cfg.PlanningBudgetMs, 50f, 1000f);

        float maxSpeedMps = Math.Max(hwySpd, secSpd) * 1.12f;
        float invMaxSpeed = 1.22f / maxSpeedMps;

        var ws = RentWorkspace();
        try
        {
            ws.EnsureCapacity(n);

            int liveGen = 0;
            bool hasLive = liveMap != null;
            if (hasLive)
            {
                liveGen = ws.NextLiveGeneration();
                liveMap.BakeToGrid(fields, liveGen, ws.LiveGen, ws.LiveFlags, ws.LiveSoft, ws.LiveHardDist);
            }

            int penGen = 0;
            bool hasPenalty = false;
            bool hasNearbyPenalty = false;
            int sx = startCell % w;
            int sy = startCell / w;
            int gxGoal = goalCell % w;
            int gyGoal = goalCell / w;
            if (penaltyCells != null && penaltyCells.Count > 0)
            {
                penGen = ws.NextPenaltyGeneration();
                int[] penGenArr = ws.PenaltyGen;
                for (int i = 0; i < penaltyCells.Count; i++)
                {
                    int pc = penaltyCells[i];
                    if (pc < 0 || pc >= n || pc == startCell || pc == goalCell) continue;
                    penGenArr[pc] = penGen;
                    hasPenalty = true;
                    int px = pc % w;
                    int py = pc / w;
                    if (Math.Abs(px - sx) <= 5 && Math.Abs(py - sy) <= 5)
                        hasNearbyPenalty = true;

                    // 公路/街道堵点仅沿相邻路面格横向封堵（封死被残骸/路障卡死的路面，同时保留路旁开阔路肩与树林绕行出口）；
                    // 野外贴墙/围栏卡口封堵 8 邻格一次封死死胡同口；同一林间袋口连续多次受阻（聚合惩罚 >= 2 处且相邻 <= 2 格）
                    // 也封堵正交 4 邻格，防止重算只横挪 4m 又钻回同一密林死袋口反复扭动。
                    bool isRoadPen = IsRoadCell(fields, worldSnap, pc);
                    bool hasBarrierPen = !isRoadPen &&
                        HasStructuralBarrierNear(fields, worldOverlay, ws.LiveGen, ws.LiveFlags, hasLive, liveGen, pc, px, py, w, h);
                    bool clusteredPocketPen = false;
                    if (!isRoadPen && !hasBarrierPen && penaltyCells.Count >= 3)
                    {
                        for (int j = 0; j < penaltyCells.Count; j++)
                        {
                            if (j == i) continue;
                            int other = penaltyCells[j];
                            if (other < 0 || other >= n || other == pc) continue;
                            if (Math.Abs((other % w) - px) <= 2 && Math.Abs((other / w) - py) <= 2)
                            {
                                clusteredPocketPen = true;
                                break;
                            }
                        }
                    }
                    if (isRoadPen || hasBarrierPen || clusteredPocketPen)
                    {
                        int dirStep = hasBarrierPen ? 1 : 2;
                        for (int nd = 0; nd < 8; nd += dirStep)
                        {
                            int nx = px + Dx[nd];
                            int ny = py + Dy[nd];
                            if ((uint)nx >= (uint)w || (uint)ny >= (uint)h) continue;
                            if (Math.Max(Math.Abs(nx - sx), Math.Abs(ny - sy)) < 2) continue;
                            if (Math.Max(Math.Abs(nx - gxGoal), Math.Abs(ny - gyGoal)) < 2) continue;
                            int nIdx = ny * w + nx;
                            if (isRoadPen && !IsRoadCell(fields, worldSnap, nIdx)) continue;
                            penGenArr[nIdx] = penGen;
                        }
                    }
                }
            }

            bool hasDriveHeading = hasLive && liveMap.VehicleForward.LengthSquared > 0.25f &&
                                   (liveMap.WasActivelyDriving || !hasNearbyPenalty);
            Vec2 driveFwd = hasDriveHeading ? liveMap.VehicleForward : default;
            bool movingLaunch = hasLive && liveMap.WasActivelyDriving;

            // 对尚未进入 72m 实时物理窗口的起点/终点格，在静态护栏 1m 掩码上做 6x6 侧向封口检测，
            // 使远距离规划也能严格区分公路护栏内外侧，杜绝先开到护栏外侧再卡死。
            byte startWorldSeals = 0;
            byte goalWorldSeals = 0;
            bool startSealHard = false;
            bool goalSealHard = false;
            if (worldSnap != null)
            {
                bool startLiveVerified = hasLive && ws.LiveGen[startCell] == liveGen && (ws.LiveFlags[startCell] & 0x10) != 0;
                if (!startLiveVerified && startCell == rawStart)
                {
                    worldSnap.TryComputeStructPointSideSeals(start.X, start.Y, out startWorldSeals);
                    if (startWorldSeals != 0)
                        startSealHard = HasHardStructNearWorldCell(worldSnap, fields.BaseGx + sx, fields.BaseGy + sy);
                }

                bool goalLiveVerified = hasLive && ws.LiveGen[goalCell] == liveGen && (ws.LiveFlags[goalCell] & 0x10) != 0;
                if (!goalLiveVerified && goalCell == rawGoal)
                {
                    worldSnap.TryComputeStructPointSideSeals(goal.X, goal.Y, out goalWorldSeals);
                    if (goalWorldSeals != 0)
                        goalSealHard = HasHardStructNearWorldCell(worldSnap, fields.BaseGx + gxGoal, fields.BaseGy + gyGoal);
                }
            }

            // 起终点有界连通性预检（通常 < 0.5ms）：
            // 1. 起点被困小围栏/堵点袋口时直接跳过必败的 Pass 1，把完整时间预算留给 Pass 2 破栏/绕罚脱困；
            // 2. 终点落入封闭大院/建筑实墙内时提前查明是否仅差可破坏围栏，若被实墙彻底封死则自动吸附到围墙外侧最近可达临停点，
            //    杜绝在大地图上全图洪泛 30 万格超时退回原版寻路，也杜绝硬穿实墙。
            bool skipPass1 = false;
            bool snappedOutsideSealedGoal = false;
            float pass1BreakableCfg = cfg.BreakableFenceDetourSec >= 20f ? cfg.BreakableFenceDetourSec : 0f;
            bool goalCellItselfHard = IsCellHardBlockedPass2(
                goalCell, hasLive, liveGen, ws.LiveGen, ws.LiveFlags, ws.LiveSoft,
                worldOverlay != null, worldOverlay?.Flags);
            ProbeOutcome startProbe = ProbeReachability(
                ws, fields, worldOverlay, hasLive, liveGen, hasPenalty, penGen,
                startCell, goalCell, startWorldSeals, goalWorldSeals, startSealHard, goalSealHard,
                strictLiveAndPenalty: true, pass1BreakableCfg, preferRoads,
                reverseFromGoal: false, maxExpand: 512, out _);

            if (startProbe == ProbeOutcome.Exhausted)
            {
                skipPass1 = true;
            }
            else if (startProbe == ProbeOutcome.HitCap || goalCellItselfHard)
            {
                ProbeOutcome goalStrictProbe = goalCellItselfHard
                    ? ProbeOutcome.Exhausted
                    : ProbeReachability(
                        ws, fields, worldOverlay, hasLive, liveGen, hasPenalty, penGen,
                        startCell, goalCell, startWorldSeals, goalWorldSeals, startSealHard, goalSealHard,
                        strictLiveAndPenalty: true, pass1BreakableCfg, preferRoads,
                        reverseFromGoal: true, maxExpand: 3072, out _);

                if (goalStrictProbe == ProbeOutcome.Exhausted)
                {
                    int solidPocketGen = -1;
                    ProbeOutcome goalRelaxedProbe = goalCellItselfHard
                        ? ProbeOutcome.Exhausted
                        : ProbeReachability(
                            ws, fields, worldOverlay, hasLive, liveGen, hasPenalty, penGen,
                            startCell, goalCell, startWorldSeals, goalWorldSeals, startSealHard, goalSealHard,
                            strictLiveAndPenalty: false, 0f, preferRoads,
                            reverseFromGoal: true, maxExpand: 3072, out solidPocketGen);

                    if (goalRelaxedProbe != ProbeOutcome.Exhausted)
                    {
                        skipPass1 = true;
                    }
                    else if (TryFindReachableExteriorGoal(
                        ws, fields, liveMap, worldSnap, effHardDist, worldOverlay,
                        hasLive, liveGen, hasPenalty, penGen,
                        startCell, rawGoal, startComp, solidPocketGen,
                        startWorldSeals, startSealHard, pass1BreakableCfg, preferRoads,
                        out int exteriorCell))
                    {
                        goalCell = exteriorCell;
                        gxGoal = goalCell % w;
                        gyGoal = goalCell / w;
                        goalWasAdjusted = true;
                        snappedOutsideSealedGoal = true;
                        if (hasPenalty && ws.PenaltyGen[goalCell] == penGen)
                            ws.PenaltyGen[goalCell] = 0;

                        goalWorldSeals = 0;
                        goalSealHard = false;
                        if (worldSnap != null)
                        {
                            bool extLiveVerified = hasLive && ws.LiveGen[goalCell] == liveGen && (ws.LiveFlags[goalCell] & 0x10) != 0;
                            if (!extLiveVerified)
                            {
                                Vec2 extCenter = fields.CellCenter(goalCell);
                                worldSnap.TryComputeStructPointSideSeals(extCenter.X, extCenter.Y, out goalWorldSeals);
                                if (goalWorldSeals != 0)
                                    goalSealHard = HasHardStructNearWorldCell(worldSnap, fields.BaseGx + gxGoal, fields.BaseGy + gyGoal);
                            }
                        }

                        if (startCell == goalCell)
                        {
                            Vec2 extTarget = fields.CellCenter(goalCell);
                            Vec2 endPt = (extTarget - start).LengthSquared >= 0.09f ? extTarget : start + new Vec2(0.4f, 0f);
                            byte t0 = ResolveEffectiveTier(fields, start, worldSnap);
                            byte t1 = ResolveEffectiveTier(fields, endPt, worldSnap);
                            var shortRoute = new AutopilotRouteData(new[] { start, endPt }, new[] { t0, t1 }, 0.5f);
                            sw.Stop();
                            return new GlobalPlanResult
                            {
                                Route = shortRoute,
                                AdjustedGoal = extTarget,
                                IsPartial = true,
                                UsedPass2 = false,
                                EstimatedSeconds = 0.5f,
                                Expanded = 0,
                                ElapsedMs = (float)sw.Elapsed.TotalMilliseconds,
                                WorldRevision = worldRev
                            };
                        }
                    }
                    else
                    {
                        skipPass1 = true;
                    }
                }
            }

            bool reached = false;
            bool cancelled = false;
            bool timedOut = false;
            int bestClosestCell = startCell;
            int bestClosestDistSq = (gxGoal - sx) * (gxGoal - sx) + (gyGoal - sy) * (gyGoal - sy);
            int startDistSq = bestClosestDistSq;
            int expanded1 = 0;

            if (!skipPass1)
            {
                // 第一遍已前置封闭连通性预检且超时后直接返回，将全部搜索时间预算交付第一遍避免白白浪费尾部 18% 预算
                float pass1DeadlineMs = budgetMs;
                reached = RunAStarPass(
                    ws, fields, effHardDist, roadHardDist, worldOverlay, hasLive, liveGen, hasPenalty, penGen, movingLaunch,
                    startCell, goalCell, startWorldSeals, goalWorldSeals, startSealHard, goalSealHard, strictLiveAndPenalty: true, pass1DeadlineMs, searchSw, isCancelled, cfg,
                    hwySpd, secSpd, streetSpd, dirtSpd, fieldSpd, preferRoads, offroadMult, clearWeight, invMaxSpeed,
                    hasDriveHeading, driveFwd,
                    out cancelled, out timedOut,
                    out bestClosestCell, out bestClosestDistSq, out startDistSq, out expanded1);

                if (cancelled)
                {
                    return new GlobalPlanResult
                    {
                        Cancelled = true,
                        Expanded = expanded1,
                        ElapsedMs = (float)sw.Elapsed.TotalMilliseconds,
                        WorldRevision = worldRev
                    };
                }
                if (timedOut)
                {
                    return new GlobalPlanResult
                    {
                        TimedOut = true,
                        Expanded = expanded1,
                        ElapsedMs = (float)sw.Elapsed.TotalMilliseconds,
                        WorldRevision = worldRev
                    };
                }
            }

            int expanded = expanded1;
            bool usedPass2 = false;
            if (!reached)
            {
                usedPass2 = true;
                ws.EnsureCapacity(n);
                reached = RunAStarPass(
                    ws, fields, effHardDist, roadHardDist, worldOverlay, hasLive, liveGen, hasPenalty, penGen, movingLaunch,
                    startCell, goalCell, startWorldSeals, goalWorldSeals, startSealHard, goalSealHard, strictLiveAndPenalty: false, budgetMs, searchSw, isCancelled, cfg,
                    hwySpd, secSpd, streetSpd, dirtSpd, fieldSpd, preferRoads, offroadMult, clearWeight, invMaxSpeed,
                    hasDriveHeading, driveFwd,
                    out cancelled, out timedOut,
                    out bestClosestCell, out bestClosestDistSq, out startDistSq, out int expanded2);
                expanded += expanded2;

                if (cancelled)
                {
                    return new GlobalPlanResult
                    {
                        Cancelled = true,
                        Expanded = expanded,
                        ElapsedMs = (float)sw.Elapsed.TotalMilliseconds,
                        WorldRevision = worldRev
                    };
                }
                if (timedOut)
                {
                    return new GlobalPlanResult
                    {
                        TimedOut = true,
                        Expanded = expanded,
                        ElapsedMs = (float)sw.Elapsed.TotalMilliseconds,
                        WorldRevision = worldRev
                    };
                }
            }

            bool isPartial = snappedOutsideSealedGoal;
            int targetCell = goalCell;
            Vec2 targetWorld = goalWasAdjusted ? fields.CellCenter(goalCell) : goal;
            if (!reached)
            {
                if (((liveMap != null && liveMap.HardBlockedCount > 0) || worldOverlay != null) &&
                    bestClosestCell != startCell &&
                    bestClosestDistSq < startDistSq)
                {
                    isPartial = true;
                    targetCell = bestClosestCell;
                    targetWorld = fields.CellCenter(bestClosestCell);
                }
                else
                {
                    return null;
                }
            }

            int[] parentArr = ws.Parent;
            float[] gArr = ws.G;
            var revCells = new List<int>(256);
            int trace = targetCell;
            int guard = n + 1;
            while (trace >= 0 && guard-- > 0)
            {
                revCells.Add(trace);
                if (trace == startCell) break;
                trace = parentArr[trace];
            }
            if (revCells.Count < 2 || revCells[revCells.Count - 1] != startCell)
                return null;

            revCells.Reverse();
            float estTimeSec = gArr[targetCell];
            AutopilotRouteData routeData = BuildSmoothOptimalRoute(
                fields, liveMap, worldSnap, effHardDist, roadHardDist, usedPass2, revCells, start, targetWorld, estTimeSec, trySnapCenter);
            if (routeData == null)
                return null;

            if ((usedPass2 || cfg.BreakableFenceDetourSec >= 20f) && reached && !isPartial)
            {
                routeData.AllowBreakableCrossing = RouteRequiresBreakableCrossing(
                    revCells, w, startCell, goalCell, startWorldSeals, goalWorldSeals, startSealHard, goalSealHard,
                    worldOverlay, hasLive, liveGen, ws.LiveGen, ws.LiveFlags, ws.LiveSoft, hasPenalty, penGen, ws.PenaltyGen);
            }

            sw.Stop();
            return new GlobalPlanResult
            {
                Route = routeData,
                AdjustedGoal = targetWorld,
                IsPartial = isPartial,
                UsedPass2 = usedPass2,
                EstimatedSeconds = estTimeSec,
                Expanded = expanded,
                ElapsedMs = (float)sw.Elapsed.TotalMilliseconds,
                WorldRevision = worldRev
            };
        }
        finally
        {
            ReturnWorkspace(ws);
        }
    }

    private static bool HasHardStructNearWorldCell(WorldKnowledgeSnapshot worldSnap, int gx, int gy)
    {
        return worldSnap.GetHardMaskCell(gx, gy) != 0 ||
               worldSnap.GetHardMaskCell(gx + 1, gy) != 0 ||
               worldSnap.GetHardMaskCell(gx - 1, gy) != 0 ||
               worldSnap.GetHardMaskCell(gx, gy + 1) != 0 ||
               worldSnap.GetHardMaskCell(gx, gy - 1) != 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsLiveEdgeHard(int[] liveGenArr, byte[] lf, int liveGen, int d, int cur, int next, int cx, int cy, int nx, int ny, int w)
    {
        if ((d & 1) == 0)
        {
            return d switch
            {
                0 => (GetLiveFlags(liveGenArr, lf, liveGen, cur) & 0x88) == 0x88,
                4 => (GetLiveFlags(liveGenArr, lf, liveGen, next) & 0x88) == 0x88,
                2 => (GetLiveFlags(liveGenArr, lf, liveGen, cur) & 0x84) == 0x84,
                _ => (GetLiveFlags(liveGenArr, lf, liveGen, next) & 0x84) == 0x84
            };
        }
        int orthA = cy * w + nx;
        int orthB = ny * w + cx;
        int dx = Dx[d];
        int dy = Dy[d];
        return ((GetLiveFlags(liveGenArr, lf, liveGen, dx > 0 ? cur : orthA) & 0x88) == 0x88) ||
               ((GetLiveFlags(liveGenArr, lf, liveGen, dy > 0 ? cur : orthB) & 0x84) == 0x84) ||
               ((GetLiveFlags(liveGenArr, lf, liveGen, dy > 0 ? orthA : next) & 0x84) == 0x84) ||
               ((GetLiveFlags(liveGenArr, lf, liveGen, dx > 0 ? orthB : next) & 0x88) == 0x88);
    }

    private static bool RouteRequiresBreakableCrossing(
        List<int> cells,
        int w,
        int startCell,
        int goalCell,
        byte startWorldSeals,
        byte goalWorldSeals,
        bool startSealHard,
        bool goalSealHard,
        BakedWorldOverlay worldOverlay,
        bool hasLive,
        int liveGen,
        int[] liveGenArr,
        byte[] liveFlagsArr,
        byte[] liveSoftArr,
        bool hasPenalty,
        int penGen,
        int[] penGenArr)
    {
        byte[] worldFlagsArr = worldOverlay?.Flags;
        byte[] worldDiagBridgeArr = worldOverlay?.DiagBridge;
        bool hasWorld = worldFlagsArr != null;
        bool crossedBreakable = false;
        bool crossedPenalty = false;

        for (int i = 0; i + 1 < cells.Count; i++)
        {
            int cur = cells[i];
            int next = cells[i + 1];
            int cx = cur % w, cy = cur / w;
            int nx = next % w, ny = next / w;
            int dx = nx - cx, dy = ny - cy;
            int d = (dx, dy) switch
            {
                (1, 0) => 0, (1, 1) => 1, (0, 1) => 2, (-1, 1) => 3,
                (-1, 0) => 4, (-1, -1) => 5, (0, -1) => 6, _ => 7
            };
            bool isDiag = (d & 1) != 0;

            if (hasPenalty && penGenArr[next] == penGen)
                crossedPenalty = true;

            byte wf = hasWorld ? worldFlagsArr[next] : (byte)0;
            bool hasLiveNext = hasLive && liveGenArr[next] == liveGen;
            bool liveVerifiedNext = hasLiveNext && (liveFlagsArr[next] & 0x10) != 0;
            bool liveClearedNext = liveVerifiedNext && liveSoftArr[next] == 0 && (liveFlagsArr[next] & 0x0D) == 0;
            bool liveVerifiedCur = hasLive && liveGenArr[cur] == liveGen && (liveFlagsArr[cur] & 0x10) != 0;
            bool worldHardNext = !liveClearedNext && next != goalCell && (wf & 0x01) != 0;
            bool worldBreakableWall = !liveClearedNext && next != goalCell && (wf & 0x02) != 0;
            bool cellLiveBlocked = hasLiveNext && next != goalCell && (liveFlagsArr[next] & 0x01) != 0;
            bool cellLiveHard = cellLiveBlocked && (liveFlagsArr[next] & 0x80) != 0;
            if (!worldHardNext && !cellLiveHard && (worldBreakableWall || cellLiveBlocked))
                crossedBreakable = true;

            bool stepLiveVerified = liveVerifiedCur && liveVerifiedNext;
            int orthA = cy * w + nx;
            int orthB = ny * w + cx;
            if (stepLiveVerified && isDiag)
            {
                stepLiveVerified = (liveGenArr[orthA] == liveGen && (liveFlagsArr[orthA] & 0x10) != 0) &&
                                   (liveGenArr[orthB] == liveGen && (liveFlagsArr[orthB] & 0x10) != 0);
            }

            bool hasDiagBridge = false;
            if (isDiag)
            {
                int bridgeAnchor = (d == 1 || d == 3) ? cur : next;
                byte bridgeBit = (d == 1 || d == 5) ? (byte)0x20 : (byte)0x40;
                if (stepLiveVerified)
                    hasDiagBridge = liveGenArr[bridgeAnchor] == liveGen && (liveFlagsArr[bridgeAnchor] & bridgeBit) != 0;
                else if (worldDiagBridgeArr != null)
                    hasDiagBridge = (worldDiagBridgeArr[bridgeAnchor] & bridgeBit) != 0;
            }

            int startEp = CountEndpointSealedAxes(startCell, startWorldSeals, cur, next, cx, cy, nx, ny);
            int goalEp = CountEndpointSealedAxes(goalCell, goalWorldSeals, cur, next, cx, cy, nx, ny);
            int epSealed = startEp + goalEp;
            bool epBlocked = epSealed > 0 && (!isDiag || epSealed >= 2 || !hasDiagBridge);
            bool epHard = epBlocked && ((startEp > 0 && startSealHard) || (goalEp > 0 && goalSealHard));

            bool rawEdgeBlocked = (hasLive && IsLiveEdgeBlocked(liveGenArr, liveFlagsArr, liveGen, d, cur, next, cx, cy, nx, ny, w)) ||
                                  (!stepLiveVerified && hasWorld && IsWorldEdgeBlocked(worldFlagsArr, d, cur, next, cx, cy, nx, ny, w));
            bool edgeBlocked = epBlocked || (rawEdgeBlocked && !(isDiag && hasDiagBridge));
            if (edgeBlocked)
            {
                bool edgeHard = epHard ||
                    (hasLive && IsLiveEdgeHard(liveGenArr, liveFlagsArr, liveGen, d, cur, next, cx, cy, nx, ny, w)) ||
                    (!stepLiveVerified && worldDiagBridgeArr != null && IsWorldEdgeBlocked(worldDiagBridgeArr, d, cur, next, cx, cy, nx, ny, w));
                if (!edgeHard)
                    crossedBreakable = true;
            }

            if (isDiag && !hasDiagBridge)
            {
                if (hasPenalty && (penGenArr[orthA] == penGen || penGenArr[orthB] == penGen))
                    crossedPenalty = true;
                bool orthBreakable = IsCellBreakableOnly(orthA, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr) ||
                                     IsCellBreakableOnly(orthB, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr);
                if (orthBreakable)
                    crossedBreakable = true;
            }
        }

        return crossedBreakable && !crossedPenalty;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsCellBreakableOnly(
        int idx, bool hasLive, int liveGen, int[] liveGenArr, byte[] liveFlagsArr, byte[] liveSoftArr,
        bool hasWorld, byte[] worldFlagsArr)
    {
        bool lv = hasLive && liveGenArr[idx] == liveGen;
        bool liveBlk = lv && (liveFlagsArr[idx] & 0x01) != 0;
        if (liveBlk) return (liveFlagsArr[idx] & 0x80) == 0;
        bool liveClr = lv && (liveFlagsArr[idx] & 0x10) != 0 && liveSoftArr[idx] == 0 && (liveFlagsArr[idx] & 0x0D) == 0;
        if (!liveClr && hasWorld)
            return (worldFlagsArr[idx] & 0x03) == 0x02;
        return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsCellHardBlockedPass2(
        int idx, bool hasLive, int liveGen, int[] liveGenArr, byte[] liveFlagsArr, byte[] liveSoftArr,
        bool hasWorld, byte[] worldFlagsArr)
    {
        bool lv = hasLive && liveGenArr[idx] == liveGen;
        if (lv && (liveFlagsArr[idx] & 0x81) == 0x81) return true;
        bool liveClr = lv && (liveFlagsArr[idx] & 0x10) != 0 && liveSoftArr[idx] == 0 && (liveFlagsArr[idx] & 0x0D) == 0;
        if (!liveClr && hasWorld && (worldFlagsArr[idx] & 0x01) != 0) return true;
        return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsWorldEdgeBlocked(byte[] wf, int d, int cur, int next, int cx, int cy, int nx, int ny, int w)
    {
        if ((d & 1) == 0)
        {
            return d switch
            {
                0 => (wf[cur] & 0x08) != 0,
                4 => (wf[next] & 0x08) != 0,
                2 => (wf[cur] & 0x04) != 0,
                _ => (wf[next] & 0x04) != 0
            };
        }
        int orthA = cy * w + nx;
        int orthB = ny * w + cx;
        int dx = Dx[d];
        int dy = Dy[d];
        return ((wf[dx > 0 ? cur : orthA] & 0x08) != 0) ||
               ((wf[dy > 0 ? cur : orthB] & 0x04) != 0) ||
               ((wf[dy > 0 ? orthA : next] & 0x04) != 0) ||
               ((wf[dx > 0 ? orthB : next] & 0x08) != 0);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static byte GetLiveFlags(int[] liveGenArr, byte[] lf, int liveGen, int idx) =>
        liveGenArr[idx] == liveGen ? lf[idx] : (byte)0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsLiveEdgeBlocked(int[] liveGenArr, byte[] lf, int liveGen, int d, int cur, int next, int cx, int cy, int nx, int ny, int w)
    {
        if ((d & 1) == 0)
        {
            return d switch
            {
                0 => (GetLiveFlags(liveGenArr, lf, liveGen, cur) & 0x08) != 0,
                4 => (GetLiveFlags(liveGenArr, lf, liveGen, next) & 0x08) != 0,
                2 => (GetLiveFlags(liveGenArr, lf, liveGen, cur) & 0x04) != 0,
                _ => (GetLiveFlags(liveGenArr, lf, liveGen, next) & 0x04) != 0
            };
        }
        int orthA = cy * w + nx;
        int orthB = ny * w + cx;
        int dx = Dx[d];
        int dy = Dy[d];
        return ((GetLiveFlags(liveGenArr, lf, liveGen, dx > 0 ? cur : orthA) & 0x08) != 0) ||
               ((GetLiveFlags(liveGenArr, lf, liveGen, dy > 0 ? cur : orthB) & 0x04) != 0) ||
               ((GetLiveFlags(liveGenArr, lf, liveGen, dy > 0 ? orthA : next) & 0x04) != 0) ||
               ((GetLiveFlags(liveGenArr, lf, liveGen, dx > 0 ? orthB : next) & 0x08) != 0);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static byte GetEffectiveTier(byte[] tierArr, byte[] wf, bool hasWorld, int idx) =>
        (hasWorld && (wf[idx] & 0x40) != 0) ? (byte)0 : tierArr[idx];

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static byte GetEffectiveStreet(byte[] streetArr, byte[] wf, bool hasWorld, int idx) =>
        (streetArr[idx] != 0 || (hasWorld && (wf[idx] & 0x10) != 0)) ? (byte)1 : (byte)0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsRoadCellFast(byte[] tierArr, byte[] streetArr, byte[] wf, bool hasWorld, int idx) =>
        GetEffectiveTier(tierArr, wf, hasWorld, idx) >= 1 || GetEffectiveStreet(streetArr, wf, hasWorld, idx) != 0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsStructuralCellFast(
        GlobalPlanGrid fields, BakedWorldOverlay worldOverlay,
        int[] liveGenArr, byte[] liveFlagsArr, bool hasLive, int liveGen, int idx)
    {
        if (GlobalPlanGrid.IsHardBlocked(fields.BaseCost[idx]))
            return true;
        if (hasLive && liveGenArr[idx] == liveGen && (liveFlagsArr[idx] & 0x0D) != 0)
            return true;
        if (worldOverlay != null && (worldOverlay.Flags[idx] & 0x0F) != 0)
            return true;
        return false;
    }

    private static bool HasStructuralBarrierNear(
        GlobalPlanGrid fields, BakedWorldOverlay worldOverlay,
        int[] liveGenArr, byte[] liveFlagsArr, bool hasLive, int liveGen,
        int pc, int px, int py, int w, int h)
    {
        for (int dy = -2; dy <= 2; dy++)
        {
            int ny = py + dy;
            if ((uint)ny >= (uint)h) continue;
            int row = ny * w;
            for (int dx = -2; dx <= 2; dx++)
            {
                int nx = px + dx;
                if ((uint)nx >= (uint)w) continue;
                if (IsStructuralCellFast(fields, worldOverlay, liveGenArr, liveFlagsArr, hasLive, liveGen, row + nx))
                    return true;
            }
        }
        return false;
    }

    private static float ComputeOnRoadLiveHardDist(
        int idx, int x, int y, int w, int h,
        byte[] tierArr, byte[] streetArr, byte[] worldFlagsArr, bool hasWorld,
        int[] liveGenArr, byte[] liveFlagsArr, int liveGen, float baseRoadHardDist)
    {
        float best = baseRoadHardDist;
        if (liveGenArr[idx] == liveGen && (liveFlagsArr[idx] & 0x01) != 0)
            return 0f;

        // 仅统计相邻路面格内的实时硬障碍，避免路外树林的实时碰撞器压低公路净空距离
        for (int nd = 0; nd < 8; nd++)
        {
            int ax = x + Dx[nd];
            int ay = y + Dy[nd];
            if ((uint)ax >= (uint)w || (uint)ay >= (uint)h) continue;
            int nIdx = ay * w + ax;
            if (liveGenArr[nIdx] != liveGen || (liveFlagsArr[nIdx] & 0x01) == 0) continue;
            if (!IsRoadCellFast(tierArr, streetArr, worldFlagsArr, hasWorld, nIdx)) continue;
            float dist = (nd & 1) == 0 ? GlobalPlanGrid.CellSizeM : GlobalPlanGrid.DiagSizeM;
            if (dist < best) best = dist;
        }
        return best;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CountEndpointSealedAxes(int endpointCell, byte blockedDirs, int cur, int next, int cx, int cy, int nx, int ny)
    {
        if (blockedDirs == 0) return 0;
        int sealedAxes = 0;
        if (cur == endpointCell)
        {
            int dx = nx - cx;
            int dy = ny - cy;
            if ((dy > 0 && (blockedDirs & 0x01) != 0) || (dy < 0 && (blockedDirs & 0x02) != 0)) sealedAxes++;
            if ((dx > 0 && (blockedDirs & 0x04) != 0) || (dx < 0 && (blockedDirs & 0x08) != 0)) sealedAxes++;
        }
        if (next == endpointCell)
        {
            int ex = cx - nx;
            int ey = cy - ny;
            if ((ey > 0 && (blockedDirs & 0x01) != 0) || (ey < 0 && (blockedDirs & 0x02) != 0)) sealedAxes++;
            if ((ex > 0 && (blockedDirs & 0x04) != 0) || (ex < 0 && (blockedDirs & 0x08) != 0)) sealedAxes++;
        }
        return sealedAxes;
    }

    private enum ProbeOutcome
    {
        ReachedTarget,
        HitCap,
        Exhausted
    }

    private struct StepEval
    {
        public bool HasLiveNext;
        public bool LiveClearedNext;
        public bool CellBreakableOnly;
        public bool InPenalty;
        public bool EdgeBlocked;
        public bool UsedDiagBridgeSqueeze;
        public bool Pass1CrossedBreakable;
        public float Pass2DiagOrthPenalty;
        public byte WorldFlagsNext;
        public byte NextTier;
        public byte NextStreet;
        public bool IsNextRoad;
    }

    /// <summary>
    /// 前向转移合法性与惩罚分类的唯一真源：同时供 A* 主循环与有界正/反向连通性预检调用，
    /// 保证两处对实墙、硬边、可破坏护栏、动态惩罚格、对角桥及公路斜切约束 100% 一致。
    /// 实墙、实心建筑与硬边界在 Pass 1 与 Pass 2 中均严格不可穿越。
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool TryEvaluateStep(
        int cur, int cx, int cy, int next, int nx, int ny, int d,
        int w,
        float[] baseCost,
        byte[] tierArr,
        byte[] streetArr,
        bool hasWorld,
        byte[] worldFlagsArr,
        byte[] worldDiagBridgeArr,
        bool hasLive,
        int liveGen,
        int[] liveGenArr,
        byte[] liveFlagsArr,
        byte[] liveSoftArr,
        bool hasPenalty,
        int penGen,
        int[] penGenArr,
        int startCell,
        int goalCell,
        byte startWorldSeals,
        byte goalWorldSeals,
        bool startSealHard,
        bool goalSealHard,
        bool strictLiveAndPenalty,
        float pass1BreakableSec,
        float penaltyCellExtraSec,
        bool preferRoads,
        bool isCurRoad,
        out StepEval ev)
    {
        ev = default;

        float nextBaseCost = baseCost[next];
        if (GlobalPlanGrid.IsHardBlocked(nextBaseCost))
            return false;

        byte wf = hasWorld ? worldFlagsArr[next] : (byte)0;
        bool hasLiveNext = hasLive && liveGenArr[next] == liveGen;
        bool liveVerifiedNext = hasLiveNext && (liveFlagsArr[next] & 0x10) != 0;
        bool liveClearedNext = liveVerifiedNext && liveSoftArr[next] == 0 && (liveFlagsArr[next] & 0x0D) == 0;
        bool liveVerifiedCur = hasLive && liveGenArr[cur] == liveGen && (liveFlagsArr[cur] & 0x10) != 0;
        bool worldHardNext = !liveClearedNext && next != goalCell && (wf & 0x01) != 0;
        bool worldBreakableWall = !liveClearedNext && next != goalCell && (wf & 0x02) != 0;
        bool cellLiveBlocked = hasLiveNext && next != goalCell && (liveFlagsArr[next] & 0x01) != 0;
        bool cellHardBlock = worldHardNext || (cellLiveBlocked && (liveFlagsArr[next] & 0x80) != 0);
        if (cellHardBlock)
            return false;

        bool cellBreakableOnly = worldBreakableWall || cellLiveBlocked;
        bool inPenalty = hasPenalty && penGenArr[next] == penGen;
        bool pass1CrossedBreakable = false;

        if (strictLiveAndPenalty)
        {
            if (inPenalty)
                return false;
            if (cellBreakableOnly)
            {
                if (pass1BreakableSec <= 0f)
                    return false;
                pass1CrossedBreakable = true;
            }
        }

        bool isDiag = (d & 1) != 0;
        bool stepLiveVerified = liveVerifiedCur && liveVerifiedNext;
        int orthA = 0, orthB = 0;
        if (isDiag)
        {
            orthA = cy * w + nx;
            orthB = ny * w + cx;
            if (stepLiveVerified)
            {
                stepLiveVerified = (liveGenArr[orthA] == liveGen && (liveFlagsArr[orthA] & 0x10) != 0) &&
                                   (liveGenArr[orthB] == liveGen && (liveFlagsArr[orthB] & 0x10) != 0);
            }
        }

        bool hasDiagBridge = false;
        if (isDiag)
        {
            int bridgeAnchor = (d == 1 || d == 3) ? cur : next;
            byte bridgeBit = (d == 1 || d == 5) ? (byte)0x20 : (byte)0x40;
            if (stepLiveVerified)
                hasDiagBridge = liveGenArr[bridgeAnchor] == liveGen && (liveFlagsArr[bridgeAnchor] & bridgeBit) != 0;
            else if (worldDiagBridgeArr != null)
                hasDiagBridge = (worldDiagBridgeArr[bridgeAnchor] & bridgeBit) != 0;
        }

        int startEp = CountEndpointSealedAxes(startCell, startWorldSeals, cur, next, cx, cy, nx, ny);
        int goalEp = CountEndpointSealedAxes(goalCell, goalWorldSeals, cur, next, cx, cy, nx, ny);
        int epSealed = startEp + goalEp;
        bool endpointBlocked = epSealed > 0 && (!isDiag || epSealed >= 2 || !hasDiagBridge);
        bool endpointIsHard = endpointBlocked && ((startEp > 0 && startSealHard) || (goalEp > 0 && goalSealHard));

        bool rawEdgeBlocked = (hasLive && IsLiveEdgeBlocked(liveGenArr, liveFlagsArr, liveGen, d, cur, next, cx, cy, nx, ny, w)) ||
                              (!stepLiveVerified && hasWorld && IsWorldEdgeBlocked(worldFlagsArr, d, cur, next, cx, cy, nx, ny, w));
        bool edgeBlocked = endpointBlocked || (rawEdgeBlocked && !(isDiag && hasDiagBridge));

        if (edgeBlocked)
        {
            bool edgeHardBlock = endpointIsHard ||
                (hasLive && IsLiveEdgeHard(liveGenArr, liveFlagsArr, liveGen, d, cur, next, cx, cy, nx, ny, w)) ||
                (!stepLiveVerified && worldDiagBridgeArr != null && IsWorldEdgeBlocked(worldDiagBridgeArr, d, cur, next, cx, cy, nx, ny, w));
            if (edgeHardBlock)
                return false;
            if (strictLiveAndPenalty)
            {
                if (pass1BreakableSec <= 0f)
                    return false;
                pass1CrossedBreakable = true;
            }
        }

        byte nextTier = GetEffectiveTier(tierArr, worldFlagsArr, hasWorld, next);
        byte nextStreet = GetEffectiveStreet(streetArr, worldFlagsArr, hasWorld, next);
        bool isNextRoad = nextTier >= 1 || nextStreet != 0;

        bool usedDiagBridgeSqueeze = false;
        float pass2DiagOrthPenalty = 0f;
        if (isDiag)
        {
            if (GlobalPlanGrid.IsHardBlocked(baseCost[orthA]) || GlobalPlanGrid.IsHardBlocked(baseCost[orthB]))
                return false;

            if (!hasDiagBridge)
            {
                if (IsCellHardBlockedPass2(orthA, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr) ||
                    IsCellHardBlockedPass2(orthB, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr))
                    return false;

                if (strictLiveAndPenalty)
                {
                    if (hasPenalty && (penGenArr[orthA] == penGen || penGenArr[orthB] == penGen))
                        return false;
                    if (IsCellBreakableOnly(orthA, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr) ||
                        IsCellBreakableOnly(orthB, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr))
                    {
                        if (pass1BreakableSec <= 0f)
                            return false;
                        pass1CrossedBreakable = true;
                    }
                }
                else
                {
                    if (IsCellBreakableOnly(orthA, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr) ||
                        IsCellBreakableOnly(orthB, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr))
                        pass2DiagOrthPenalty += 65.0f;

                    if (hasPenalty && (penGenArr[orthA] == penGen || penGenArr[orthB] == penGen))
                        pass2DiagOrthPenalty += Math.Max(45.0f, penaltyCellExtraSec);
                }
            }
            else if (strictLiveAndPenalty)
            {
                if (hasPenalty && (penGenArr[orthA] == penGen || penGenArr[orthB] == penGen))
                    return false;
                bool lvA = hasLive && liveGenArr[orthA] == liveGen;
                bool lvB = hasLive && liveGenArr[orthB] == liveGen;
                bool orthBlocked = (lvA && (liveFlagsArr[orthA] & 0x01) != 0) ||
                                   (lvB && (liveFlagsArr[orthB] & 0x01) != 0);
                if (!orthBlocked && hasWorld)
                {
                    bool clrA = lvA && (liveFlagsArr[orthA] & 0x10) != 0 && liveSoftArr[orthA] == 0 && (liveFlagsArr[orthA] & 0x0D) == 0;
                    bool clrB = lvB && (liveFlagsArr[orthB] & 0x10) != 0 && liveSoftArr[orthB] == 0 && (liveFlagsArr[orthB] & 0x0D) == 0;
                    if ((!clrA && (worldFlagsArr[orthA] & 0x03) != 0) ||
                        (!clrB && (worldFlagsArr[orthB] & 0x03) != 0))
                        orthBlocked = true;
                }
                if (orthBlocked)
                    usedDiagBridgeSqueeze = true;
            }

            // 8–10m 斜向公路在 4m 网格中仅单侧正交邻格落于路面内，只需至少一个正交邻格为可通行道路即可斜向行进
            if (preferRoads && isCurRoad && isNextRoad)
            {
                bool roadA = IsRoadCellFast(tierArr, streetArr, worldFlagsArr, hasWorld, orthA);
                bool roadB = IsRoadCellFast(tierArr, streetArr, worldFlagsArr, hasWorld, orthB);
                if (!roadA && !roadB)
                    return false;
            }
        }
        if (isDiag && rawEdgeBlocked && hasDiagBridge)
            usedDiagBridgeSqueeze = true;

        ev.HasLiveNext = hasLiveNext;
        ev.LiveClearedNext = liveClearedNext;
        ev.CellBreakableOnly = cellBreakableOnly;
        ev.InPenalty = inPenalty;
        ev.EdgeBlocked = edgeBlocked;
        ev.UsedDiagBridgeSqueeze = usedDiagBridgeSqueeze;
        ev.Pass1CrossedBreakable = pass1CrossedBreakable;
        ev.Pass2DiagOrthPenalty = pass2DiagOrthPenalty;
        ev.WorldFlagsNext = wf;
        ev.NextTier = nextTier;
        ev.NextStreet = nextStreet;
        ev.IsNextRoad = isNextRoad;
        return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsCellEnterableInPass(
        int idx, int startCell,
        float[] baseCost,
        bool hasWorld, byte[] worldFlagsArr,
        bool hasLive, int liveGen, int[] liveGenArr, byte[] liveFlagsArr, byte[] liveSoftArr,
        bool hasPenalty, int penGen, int[] penGenArr,
        bool strictLiveAndPenalty, float pass1BreakableSec)
    {
        if (idx == startCell) return true;
        if (GlobalPlanGrid.IsHardBlocked(baseCost[idx])) return false;
        if (IsCellHardBlockedPass2(idx, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr))
            return false;
        if (strictLiveAndPenalty)
        {
            if (hasPenalty && penGenArr[idx] == penGen)
                return false;
            if (pass1BreakableSec <= 0f &&
                IsCellBreakableOnly(idx, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr))
                return false;
        }
        return true;
    }

    private static ProbeOutcome ProbeReachability(
        SearchWorkspace ws,
        GlobalPlanGrid fields,
        BakedWorldOverlay worldOverlay,
        bool hasLive,
        int liveGen,
        bool hasPenalty,
        int penGen,
        int startCell,
        int goalCell,
        byte startWorldSeals,
        byte goalWorldSeals,
        bool startSealHard,
        bool goalSealHard,
        bool strictLiveAndPenalty,
        float pass1BreakableSec,
        bool preferRoads,
        bool reverseFromGoal,
        int maxExpand,
        out int visitStamp)
    {
        int w = fields.Width;
        int h = fields.Height;
        float[] baseCost = fields.BaseCost;
        byte[] tierArr = fields.Tier;
        byte[] streetArr = fields.Street;
        byte[] worldFlagsArr = worldOverlay?.Flags;
        byte[] worldDiagBridgeArr = worldOverlay?.DiagBridge;
        bool hasWorld = worldFlagsArr != null;
        int[] liveGenArr = ws.LiveGen;
        byte[] liveFlagsArr = ws.LiveFlags;
        byte[] liveSoftArr = ws.LiveSoft;
        int[] penGenArr = ws.PenaltyGen;

        visitStamp = ws.NextProbeGeneration();
        int[] probeGen = ws.ProbeGen;
        if (ws.ProbeQueue.Length < maxExpand + 16)
            ws.ProbeQueue = new int[Math.Max(maxExpand + 16, ws.ProbeQueue.Length * 2)];
        int[] queue = ws.ProbeQueue;

        int origin = reverseFromGoal ? goalCell : startCell;
        int target = reverseFromGoal ? startCell : goalCell;
        if (origin == target)
            return ProbeOutcome.ReachedTarget;

        int head = 0, tail = 0;
        probeGen[origin] = visitStamp;
        queue[tail++] = origin;
        int expanded = 0;

        while (head < tail)
        {
            int cur = queue[head++];
            expanded++;
            if (expanded >= maxExpand)
                return ProbeOutcome.HitCap;

            int cx = cur % w;
            int cy = cur / w;
            bool isCurRoad = reverseFromGoal ? false : IsRoadCellFast(tierArr, streetArr, worldFlagsArr, hasWorld, cur);

            for (int d = 0; d < 8; d++)
            {
                int nx = cx + Dx[d];
                int ny = cy + Dy[d];
                if ((uint)nx >= (uint)w || (uint)ny >= (uint)h) continue;

                int nb = ny * w + nx;
                if (probeGen[nb] == visitStamp) continue;

                bool ok;
                if (reverseFromGoal)
                {
                    if (!IsCellEnterableInPass(
                        nb, startCell, baseCost, hasWorld, worldFlagsArr,
                        hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr,
                        hasPenalty, penGen, penGenArr, strictLiveAndPenalty, pass1BreakableSec))
                        continue;

                    int fwdD = (d + 4) & 7;
                    bool isPrevRoad = IsRoadCellFast(tierArr, streetArr, worldFlagsArr, hasWorld, nb);
                    ok = TryEvaluateStep(
                        nb, nx, ny, cur, cx, cy, fwdD, w,
                        baseCost, tierArr, streetArr,
                        hasWorld, worldFlagsArr, worldDiagBridgeArr,
                        hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr,
                        hasPenalty, penGen, penGenArr,
                        startCell, goalCell, startWorldSeals, goalWorldSeals, startSealHard, goalSealHard,
                        strictLiveAndPenalty, pass1BreakableSec, 45f, preferRoads, isPrevRoad, out _);
                }
                else
                {
                    ok = TryEvaluateStep(
                        cur, cx, cy, nb, nx, ny, d, w,
                        baseCost, tierArr, streetArr,
                        hasWorld, worldFlagsArr, worldDiagBridgeArr,
                        hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr,
                        hasPenalty, penGen, penGenArr,
                        startCell, goalCell, startWorldSeals, goalWorldSeals, startSealHard, goalSealHard,
                        strictLiveAndPenalty, pass1BreakableSec, 45f, preferRoads, isCurRoad, out _);
                }

                if (!ok) continue;
                if (nb == target)
                    return ProbeOutcome.ReachedTarget;

                probeGen[nb] = visitStamp;
                if (tail < queue.Length)
                    queue[tail++] = nb;
                else
                    return ProbeOutcome.HitCap;
            }
        }

        return ProbeOutcome.Exhausted;
    }

    private static bool TryFindReachableExteriorGoal(
        SearchWorkspace ws,
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        float[] effHardDist,
        BakedWorldOverlay worldOverlay,
        bool hasLive,
        int liveGen,
        bool hasPenalty,
        int penGen,
        int startCell,
        int rawGoal,
        int startComp,
        int solidPocketGen,
        byte startWorldSeals,
        bool startSealHard,
        float pass1BreakableSec,
        bool preferRoads,
        out int exteriorCell)
    {
        exteriorCell = -1;
        int w = fields.Width;
        int h = fields.Height;
        int ox = rawGoal % w;
        int oy = rawGoal / w;
        int[] probeGen = ws.ProbeGen;
        int[] penGenArr = ws.PenaltyGen;
        byte[] worldFlagsArr = worldOverlay?.Flags;
        bool hasWorld = worldFlagsArr != null;
        int[] liveGenArr = ws.LiveGen;
        byte[] liveFlagsArr = ws.LiveFlags;
        byte[] liveSoftArr = ws.LiveSoft;

        const int maxRadius = 24; // 96m，覆盖 61 区 / 工厂 / 商场等封闭设施大院
        var candidates = new List<(int Cell, float Score)>(64);
        int yMin = Math.Max(0, oy - maxRadius);
        int yMax = Math.Min(h - 1, oy + maxRadius);
        int xMin = Math.Max(0, ox - maxRadius);
        int xMax = Math.Min(w - 1, ox + maxRadius);

        for (int y = yMin; y <= yMax; y++)
        {
            for (int x = xMin; x <= xMax; x++)
            {
                int dx = x - ox;
                int dy = y - oy;
                int dSq = dx * dx + dy * dy;
                if (dSq == 0 || dSq > maxRadius * maxRadius) continue;

                int idx = y * w + x;
                if (probeGen[idx] == solidPocketGen) continue;
                if (startComp >= 0 && fields.Component[idx] != startComp) continue;
                if (GlobalPlanGrid.IsHardBlocked(fields.BaseCost[idx])) continue;
                if (IsCellHardBlockedPass2(idx, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr)) continue;
                if (IsCellBreakableOnly(idx, hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr, hasWorld, worldFlagsArr)) continue;
                if (hasPenalty && penGenArr[idx] == penGen) continue;

                float distCells = MathF.Sqrt(dSq);
                bool isRoad = IsRoadCellFast(fields.Tier, fields.Street, worldFlagsArr, hasWorld, idx);
                float hardDist = GetCombinedHardDist(fields, effHardDist, liveMap, idx);
                byte obs = fields.ObstacleTiles[idx];

                float score = distCells;
                if (isRoad && hardDist > 6.0f) score -= 0.50f;
                else if (isRoad) score -= 0.25f;
                if (hardDist <= 4.1f) score += 0.65f;
                if (obs > 0) score += 0.25f * obs;
                candidates.Add((idx, score));
            }
        }

        if (candidates.Count == 0)
            return false;

        candidates.Sort((a, b) => a.Score.CompareTo(b.Score));
        int verifyBudget = Math.Min(candidates.Count, 24);
        for (int i = 0; i < verifyBudget; i++)
        {
            int cand = candidates[i].Cell;
            if (cand == startCell)
            {
                exteriorCell = cand;
                return true;
            }

            byte candSeals = 0;
            bool candSealHard = false;
            if (worldSnap != null)
            {
                bool candLiveVerified = hasLive && liveGenArr[cand] == liveGen && (liveFlagsArr[cand] & 0x10) != 0;
                if (!candLiveVerified)
                {
                    Vec2 cc = fields.CellCenter(cand);
                    worldSnap.TryComputeStructPointSideSeals(cc.X, cc.Y, out candSeals);
                    if (candSeals != 0)
                        candSealHard = HasHardStructNearWorldCell(worldSnap, fields.BaseGx + (cand % w), fields.BaseGy + (cand / w));
                }
            }

            ProbeOutcome verify = ProbeReachability(
                ws, fields, worldOverlay, hasLive, liveGen, hasPenalty, penGen,
                startCell, cand, startWorldSeals, candSeals, startSealHard, candSealHard,
                strictLiveAndPenalty: true, pass1BreakableSec, preferRoads,
                reverseFromGoal: true, maxExpand: 512, out _);

            if (verify != ProbeOutcome.Exhausted)
            {
                exteriorCell = cand;
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// 在已探索区块的静态世界知识快照上检测前向路线截面是否被新加载建筑/实墙/残骸墙彻底封死（供游戏本体与仿真器共用）：
    /// 仅检测不可破坏硬结构（排除树木与可撞碎围栏），且校验整条横截面避免宽公路单侧残骸误报重算。
    /// </summary>
    public static bool IsRouteBlockedByWorldHard(
        AutopilotRouteData route,
        float startS,
        float endS,
        WorldKnowledgeSnapshot worldSnap,
        GlobalPlanGrid fields,
        out float blockedDistM,
        out Vec2 blockedPos)
    {
        blockedDistM = 0f;
        blockedPos = default;
        if (route == null || worldSnap == null || worldSnap.CellCount == 0 || endS <= startS)
            return false;

        int offroadStreak = 0;
        for (float s = startS; s <= endS; s += 4.0f)
        {
            Vec2 pt = route.PointAt(s);
            if (!worldSnap.IsChunkExploredWorld(pt.X, pt.Y))
            {
                offroadStreak = 0;
                continue;
            }

            bool isOffroad = route.TierAt(s) == 0;
            Vec2 tan = route.TangentAt(s);
            Vec2 left = tan.Left;

            if (!IsWorldHardBlockedAtPoint(pt, tan, worldSnap, fields))
            {
                offroadStreak = 0;
                continue;
            }

            bool hasClearLane = false;
            int maxSide = isOffroad ? 2 : 1;
            for (int k = 1; k <= maxSide; k++)
            {
                float lat = k * 3.9f;
                if (!IsWorldHardBlockedAtPoint(pt + left * lat, tan, worldSnap, fields) ||
                    !IsWorldHardBlockedAtPoint(pt - left * lat, tan, worldSnap, fields))
                {
                    hasClearLane = true;
                    break;
                }
            }

            if (hasClearLane)
            {
                offroadStreak = 0;
                continue;
            }

            if (isOffroad)
            {
                offroadStreak++;
                if (offroadStreak < 2)
                    continue;
            }

            blockedDistM = s - startS;
            blockedPos = pt;
            return true;
        }

        return false;
    }

    /// <summary>
    /// 校验世界空间短线段 a->b 在静态世界知识快照中是否触碰不可破坏硬结构格或跨越硬结构接缝（供 AR 远景段与雷达共用）。
    /// </summary>
    public static bool IsWorldHardSegmentBlocked(Vec2 a, Vec2 b, WorldKnowledgeSnapshot worldSnap, GlobalPlanGrid fields)
    {
        if (worldSnap == null || worldSnap.CellCount == 0)
            return false;

        Vec2 mid = (a + b) * 0.5f;
        int ax = (int)MathF.Floor(a.X * 0.25f);
        int ay = (int)MathF.Floor(a.Y * 0.25f);
        int mx = (int)MathF.Floor(mid.X * 0.25f);
        int my = (int)MathF.Floor(mid.Y * 0.25f);
        int bx = (int)MathF.Floor(b.X * 0.25f);
        int by = (int)MathF.Floor(b.Y * 0.25f);

        static bool IsCellHard(int gx, int gy, Vec2 worldPt, WorldKnowledgeSnapshot ws, GlobalPlanGrid f)
        {
            if (!ws.IsChunkExploredWorld(worldPt.X, worldPt.Y))
                return false;
            if (!ws.TryGetCellGrid(gx, gy, out var wc))
                return false;
            bool isRoad = wc.StreetTiles >= GlobalPlanGrid.StreetPromotionMinTiles;
            if (!isRoad && f != null && f.InGrid(worldPt))
            {
                int idx = f.CellOf(worldPt);
                isRoad = (!wc.HidesMainRoad && f.Tier[idx] >= 1) || f.Street[idx] != 0;
            }
            return WorldKnowledgeSnapshot.IsHardBlockedCell(wc, isRoad);
        }

        if (IsCellHard(mx, my, mid, worldSnap, fields) || IsCellHard(bx, by, b, worldSnap, fields))
            return true;

        static bool IsStepEdgeHard(int fx, int fy, int tx, int ty, WorldKnowledgeSnapshot ws, GlobalPlanGrid f)
        {
            if (fx == tx && fy == ty) return false;
            int dx = Math.Clamp(tx - fx, -1, 1);
            int dy = Math.Clamp(ty - fy, -1, 1);
            if (dx != 0 && IsWorldCardinalHardEdge(ws, fx, fy, dx, 0)) return true;
            if (dy != 0 && IsWorldCardinalHardEdge(ws, fx, fy, 0, dy)) return true;
            if (dx != 0 && dy != 0)
            {
                Vec2 c1Pos = new((fx + dx) * 4f + 2f, fy * 4f + 2f);
                Vec2 c2Pos = new(fx * 4f + 2f, (fy + dy) * 4f + 2f);
                if (IsCellHard(fx + dx, fy, c1Pos, ws, f) || IsCellHard(fx, fy + dy, c2Pos, ws, f) ||
                    IsWorldCardinalHardEdge(ws, fx + dx, fy, 0, dy) ||
                    IsWorldCardinalHardEdge(ws, fx, fy + dy, dx, 0))
                    return true;
            }
            return false;
        }

        return IsStepEdgeHard(ax, ay, mx, my, worldSnap, fields) ||
               IsStepEdgeHard(mx, my, bx, by, worldSnap, fields);
    }

    private static bool IsWorldHardBlockedAtPoint(Vec2 p, Vec2 tan, WorldKnowledgeSnapshot worldSnap, GlobalPlanGrid fields)
    {
        int gx = (int)MathF.Floor(p.X * 0.25f);
        int gy = (int)MathF.Floor(p.Y * 0.25f);
        if (worldSnap.TryGetCellGrid(gx, gy, out var wc))
        {
            bool isRoad = wc.StreetTiles >= GlobalPlanGrid.StreetPromotionMinTiles;
            if (!isRoad && fields != null && fields.InGrid(p))
            {
                int idx = fields.CellOf(p);
                isRoad = (!wc.HidesMainRoad && fields.Tier[idx] >= 1) || fields.Street[idx] != 0;
            }
            if (WorldKnowledgeSnapshot.IsHardBlockedCell(wc, isRoad))
                return true;
        }

        if (tan.LengthSquared > 0.01f)
        {
            Vec2 ahead = p + tan * 3.8f;
            int ngx = (int)MathF.Floor(ahead.X * 0.25f);
            int ngy = (int)MathF.Floor(ahead.Y * 0.25f);
            int dx = Math.Clamp(ngx - gx, -1, 1);
            int dy = Math.Clamp(ngy - gy, -1, 1);
            if (dx != 0 || dy != 0)
            {
                if (IsWorldCardinalHardEdge(worldSnap, gx, gy, dx, 0) ||
                    IsWorldCardinalHardEdge(worldSnap, gx, gy, 0, dy))
                    return true;
            }
        }
        return false;
    }

    private static bool IsWorldCardinalHardEdge(WorldKnowledgeSnapshot worldSnap, int gx, int gy, int dx, int dy)
    {
        if (dx > 0)
        {
            bool explicitEdge = worldSnap.TryGetCellGrid(gx, gy, out var c) && (c.EdgeBits & 0x08) != 0;
            return explicitEdge || (worldSnap.IsStructEastSeamBlocked(gx, gy) && worldSnap.HasHardOnEastSeam(gx, gy));
        }
        if (dx < 0)
        {
            bool explicitEdge = worldSnap.TryGetCellGrid(gx - 1, gy, out var c) && (c.EdgeBits & 0x08) != 0;
            return explicitEdge || (worldSnap.IsStructEastSeamBlocked(gx - 1, gy) && worldSnap.HasHardOnEastSeam(gx - 1, gy));
        }
        if (dy > 0)
        {
            bool explicitEdge = worldSnap.TryGetCellGrid(gx, gy, out var c) && (c.EdgeBits & 0x04) != 0;
            return explicitEdge || (worldSnap.IsStructNorthSeamBlocked(gx, gy) && worldSnap.HasHardOnNorthSeam(gx, gy));
        }
        if (dy < 0)
        {
            bool explicitEdge = worldSnap.TryGetCellGrid(gx, gy - 1, out var c) && (c.EdgeBits & 0x04) != 0;
            return explicitEdge || (worldSnap.IsStructNorthSeamBlocked(gx, gy - 1) && worldSnap.HasHardOnNorthSeam(gx, gy - 1));
        }
        return false;
    }

    private static bool RunAStarPass(
        SearchWorkspace ws,
        GlobalPlanGrid fields,
        float[] effHardDistArr,
        float[] roadHardDistArr,
        BakedWorldOverlay worldOverlay,
        bool hasLive,
        int liveGen,
        bool hasPenalty,
        int penGen,
        bool movingLaunch,
        int startCell,
        int goalCell,
        byte startWorldSeals,
        byte goalWorldSeals,
        bool startSealHard,
        bool goalSealHard,
        bool strictLiveAndPenalty,
        float passDeadlineMs,
        Stopwatch sw,
        Func<bool> isCancelled,
        GlobalPlanConfig cfg,
        float hwySpd,
        float secSpd,
        float streetSpd,
        float dirtSpd,
        float fieldSpd,
        bool preferRoads,
        float offroadMult,
        float clearWeight,
        float invMaxSpeed,
        bool hasDriveHeading,
        Vec2 driveFwd,
        out bool cancelled,
        out bool timedOut,
        out int bestClosestCell,
        out int bestClosestDistSq,
        out int startDistSq,
        out int expanded)
    {
        cancelled = false;
        timedOut = false;

        int w = fields.Width;
        int h = fields.Height;
        float originWX = fields.OriginWX;
        float originWY = fields.OriginWY;
        int gx = goalCell % w;
        int gy = goalCell / w;

        int gen = ws.Generation;
        float[] gArr = ws.G;
        int[] parentArr = ws.Parent;
        byte[] inDirArr = ws.InDir;
        int[] seenArr = ws.SeenGen;
        int[] closedArr = ws.ClosedGen;

        int[] penGenArr = ws.PenaltyGen;
        int[] liveGenArr = ws.LiveGen;
        byte[] liveFlagsArr = ws.LiveFlags;
        byte[] liveSoftArr = ws.LiveSoft;
        float[] liveHardDistArr = ws.LiveHardDist;

        byte[] worldFlagsArr = worldOverlay?.Flags;
        byte[] worldDiagBridgeArr = worldOverlay?.DiagBridge;
        byte[] worldExtraObsArr = worldOverlay?.ExtraObs;
        float[] worldExtraSecArr = worldOverlay?.ExtraSec;
        bool hasWorld = worldFlagsArr != null;

        gArr[startCell] = 0f;
        parentArr[startCell] = -1;
        inDirArr[startCell] = 8;
        seenArr[startCell] = gen;

        int sx = startCell % w;
        int sy = startCell / w;
        float startWX = originWX + sx * GlobalPlanGrid.CellSizeM;
        float startWY = originWY + sy * GlobalPlanGrid.CellSizeM;
        float backLaunchPenaltySec = movingLaunch
            ? MathF.Max(24.0f, cfg.BackwardsHeadingPenaltySec)
            : MathF.Max(12.5f, cfg.BackwardsHeadingPenaltySec * 0.70f);
        float sideLaunchPenaltySec = movingLaunch ? 5.5f : 3.0f;
        float sideLaunchDotLimit = movingLaunch ? 0.50f : 0.10f;
        float startH = Hypot(gx - sx, gy - sy) * GlobalPlanGrid.CellSizeM * invMaxSpeed;
        ws.Push(startCell, startH);

        float[] baseCost = fields.BaseCost;
        byte[] tierArr = fields.Tier;
        byte[] streetArr = fields.Street;
        byte[] obsArr = fields.ObstacleTiles;
        float[] hardDistArr = effHardDistArr;
        float[] roadDistArr = fields.RoadDistM;
        float pass1BreakableSec = (strictLiveAndPenalty && cfg.BreakableFenceDetourSec >= 20f)
            ? cfg.BreakableFenceDetourSec
            : 0f;

        expanded = 0;
        bestClosestCell = startCell;
        bestClosestDistSq = (gx - sx) * (gx - sx) + (gy - sy) * (gy - sy);
        startDistSq = bestClosestDistSq;

        while (ws.HeapCount > 0)
        {
            if ((expanded & 511) == 0)
            {
                if (isCancelled != null && isCancelled())
                {
                    cancelled = true;
                    return false;
                }
                if (sw.Elapsed.TotalMilliseconds > passDeadlineMs)
                {
                    timedOut = true;
                    return false;
                }
            }

            int cur = ws.Pop();
            if (closedArr[cur] == gen) continue;
            closedArr[cur] = gen;
            expanded++;

            if (cur == goalCell)
                return true;

            int cx = cur % w;
            int cy = cur / w;
            int curDistSq = (gx - cx) * (gx - cx) + (gy - cy) * (gy - cy);
            if (curDistSq < bestClosestDistSq)
            {
                bestClosestDistSq = curDistSq;
                bestClosestCell = cur;
            }

            float curG = gArr[cur];
            byte curInDir = inDirArr[cur];
            bool isCurRoad = IsRoadCellFast(tierArr, streetArr, worldFlagsArr, hasWorld, cur);
            float curWX = originWX + cx * GlobalPlanGrid.CellSizeM;
            float curWY = originWY + cy * GlobalPlanGrid.CellSizeM;

            for (int d = 0; d < 8; d++)
            {
                int nx = cx + Dx[d];
                int ny = cy + Dy[d];
                if ((uint)nx >= (uint)w || (uint)ny >= (uint)h) continue;

                int next = ny * w + nx;
                if (closedArr[next] == gen) continue;

                if (!TryEvaluateStep(
                    cur, cx, cy, next, nx, ny, d, w,
                    baseCost, tierArr, streetArr,
                    hasWorld, worldFlagsArr, worldDiagBridgeArr,
                    hasLive, liveGen, liveGenArr, liveFlagsArr, liveSoftArr,
                    hasPenalty, penGen, penGenArr,
                    startCell, goalCell, startWorldSeals, goalWorldSeals, startSealHard, goalSealHard,
                    strictLiveAndPenalty, pass1BreakableSec, cfg.PenaltyCellExtraSec, preferRoads, isCurRoad,
                    out StepEval ev))
                    continue;

                float nextBaseCost = baseCost[next];
                byte wf = ev.WorldFlagsNext;
                bool hasLiveNext = ev.HasLiveNext;
                bool liveClearedNext = ev.LiveClearedNext;
                bool cellBreakableOnly = ev.CellBreakableOnly;
                bool inPenalty = ev.InPenalty;
                bool edgeBlocked = ev.EdgeBlocked;
                bool usedDiagBridgeSqueeze = ev.UsedDiagBridgeSqueeze;
                bool pass1CrossedBreakable = ev.Pass1CrossedBreakable;
                float pass2DiagOrthPenalty = ev.Pass2DiagOrthPenalty;
                byte nextTier = ev.NextTier;
                byte nextStreet = ev.NextStreet;
                bool isNextRoad = ev.IsNextRoad;

                // 公路与野外距离场解耦：公路主代价看路面自身硬障碍净空，同时保留全障碍净空供宽路车道居中微调
                float totalHardDist = hardDistArr[next];
                if (hasLiveNext)
                {
                    float lhd = liveHardDistArr[next];
                    if (lhd < totalHardDist) totalHardDist = lhd;
                }
                float effHardDist;
                if (isNextRoad)
                {
                    effHardDist = roadHardDistArr[next];
                    if (hasLiveNext && liveHardDistArr[next] <= 8.1f)
                    {
                        effHardDist = ComputeOnRoadLiveHardDist(
                            next, nx, ny, w, h,
                            tierArr, streetArr, worldFlagsArr, hasWorld,
                            liveGenArr, liveFlagsArr, liveGen, effHardDist);
                    }
                }
                else
                {
                    effHardDist = totalHardDist;
                }

                // 实时物理扫描与静态区块知识描述的是同一批树木/障碍，取最大值而非叠加，
                // 消除 72m 扫描窗边界处的代价跳变（防止刚进窗林地比刚离开的身后林地突然贵一倍而诱发掉头）。
                // 若实时物理已证实该 4m 格无任何硬障与软障（liveClearedNext），跳过静态缓存里可能已拆除/清障的过时残骸罚时。
                byte effObs = obsArr[next];
                if (hasLiveNext)
                {
                    byte liveSoft = liveSoftArr[next];
                    if (liveSoft > effObs)
                        effObs = liveSoft;
                }
                float worldExtraSec = 0f;
                if (hasWorld)
                {
                    // 若实时物理证实该 4m 格无硬/软障，通常应跳过过时的静态残骸罚时；
                    // 但若其左右或上下两侧在实时物理中依然被硬障碍夹成单格窄缝（如停车场成排报废车之间），必须保留夹缝绕行软代价。
                    bool liveSandwichPinch = liveClearedNext && (
                        (nx > 0 && nx + 1 < w &&
                         liveGenArr[next - 1] == liveGen && (liveFlagsArr[next - 1] & 0x81) == 0x81 &&
                         liveGenArr[next + 1] == liveGen && (liveFlagsArr[next + 1] & 0x81) == 0x81) ||
                        (ny > 0 && ny + 1 < h &&
                         liveGenArr[next - w] == liveGen && (liveFlagsArr[next - w] & 0x81) == 0x81 &&
                         liveGenArr[next + w] == liveGen && (liveFlagsArr[next + w] & 0x81) == 0x81));
                    if (!liveClearedNext || liveSandwichPinch)
                    {
                        byte extraWorldObs = worldExtraObsArr[next];
                        if (extraWorldObs > effObs)
                            effObs = extraWorldObs;
                        worldExtraSec = worldExtraSecArr[next];
                    }
                }

                bool isExploredCell = hasLiveNext || (hasWorld && (wf & 0x80) != 0);

                float stepSec = ComputeStepTimeSeconds(
                    StepLenM[d],
                    nextBaseCost,
                    nextTier,
                    nextStreet,
                    isCurRoad,
                    preferRoads,
                    isExploredCell,
                    effObs,
                    effHardDist,
                    totalHardDist,
                    roadDistArr[next],
                    hwySpd,
                    secSpd,
                    streetSpd,
                    dirtSpd,
                    fieldSpd,
                    offroadMult,
                    clearWeight) + worldExtraSec;

                if (usedDiagBridgeSqueeze)
                    stepSec += 0.35f;
                if (pass1CrossedBreakable)
                    stepSec += pass1BreakableSec;
                if (!strictLiveAndPenalty)
                {
                    // Pass 2 严格禁穿实墙/建筑/硬残骸，仅放行动态惩罚格 (+45s) 与可撞碎护栏/木栅栏 (+65s)
                    if (cellBreakableOnly) stepSec += 65.0f;
                    if (edgeBlocked) stepSec += 65.0f;
                    stepSec += pass2DiagOrthPenalty;
                    if (inPenalty)
                        stepSec += Math.Max(45.0f, cfg.PenaltyCellExtraSec);
                }

                if (curInDir < 8)
                {
                    int diff = Math.Abs(d - curInDir);
                    if (diff > 4) diff = 8 - diff;
                    if (isCurRoad && isNextRoad)
                    {
                        if (diff == 1) stepSec += 0.08f;
                        else if (diff == 2) stepSec += 0.24f;
                        else if (diff >= 3) stepSec += 1.20f;
                    }
                    else
                    {
                        if (diff == 1) stepSec += 0.14f;
                        else if (diff == 2) stepSec += 0.52f;
                        else if (diff >= 3) stepSec += 1.85f;
                    }
                }
                else if (hasDriveHeading)
                {
                    float dirScale = GlobalPlanGrid.CellSizeM / StepLenM[d];
                    float dot = (Dx[d] * driveFwd.X + Dy[d] * driveFwd.Y) * dirScale;
                    if (dot >= -0.35f && dot < sideLaunchDotLimit)
                        stepSec += sideLaunchPenaltySec;
                }

                if (hasDriveHeading)
                {
                    float nextWX = originWX + nx * GlobalPlanGrid.CellSizeM;
                    float nextWY = originWY + ny * GlobalPlanGrid.CellSizeM;
                    // 在车辆最小转弯直径范围内（横偏 < 10.5m）从车前跨入车后半空间时记一次掉头代价，
                    // 避免 4m 网格通过先横迈一格绕开首步朝向检查。
                    float sCur = (curWX - startWX) * driveFwd.X + (curWY - startWY) * driveFwd.Y;
                    float nextDx = nextWX - startWX;
                    float nextDy = nextWY - startWY;
                    float sNext = nextDx * driveFwd.X + nextDy * driveFwd.Y;
                    if (sCur >= -1.35f && sNext < -1.35f)
                    {
                        float latNext = MathF.Abs(-nextDx * driveFwd.Y + nextDy * driveFwd.X);
                        if (latNext < 10.5f)
                            stepSec += backLaunchPenaltySec;
                    }
                }

                float ng = curG + stepSec;
                if (seenArr[next] != gen || ng < gArr[next])
                {
                    seenArr[next] = gen;
                    gArr[next] = ng;
                    parentArr[next] = cur;
                    inDirArr[next] = (byte)d;

                    float hSec = Hypot(gx - nx, gy - ny) * GlobalPlanGrid.CellSizeM * invMaxSpeed;
                    ws.Push(next, ng + hSec);
                }
            }
        }

        return false;
    }

    private static float ComputeStepTimeSeconds(
        float stepDistM,
        float baseCost,
        byte tier,
        byte street,
        bool isCurRoad,
        bool preferRoads,
        bool isExplored,
        byte obsTiles,
        float hardDistM,
        float totalHardDistM,
        float roadDistM,
        float hwySpd,
        float secSpd,
        float streetSpd,
        float dirtSpd,
        float fieldSpd,
        float offroadMult,
        float clearWeight)
    {
        bool isRoad = tier >= 1 || street != 0;

        float effSpeed;
        if (tier >= 3) effSpeed = hwySpd;
        else if (tier == 2) effSpeed = secSpd;
        else if (street != 0) effSpeed = streetSpd;
        else if (tier == 1) effSpeed = dirtSpd;
        else effSpeed = fieldSpd;

        if (isRoad && hardDistM >= 8.0f && roadDistM >= 3.5f)
            effSpeed *= 1f + 0.015f * Math.Min(roadDistM, 8.0f);

        float riskSecPerM = 0f;
        if (isRoad)
        {
            // 路面主代价看路面自身硬障碍净空（避让路中残骸/停放车），仅在多车道宽干线（Tier 3）对路外树木作极轻居中微调，
            // 防止单双车道直小路因路肩外 4–7m 处的树木左右扭摆
            if (hardDistM <= 4.1f)
            {
                effSpeed *= 0.65f;
                riskSecPerM += 0.14f * clearWeight;
            }
            else if (hardDistM <= 8.1f)
            {
                effSpeed *= 0.92f;
                riskSecPerM += 0.02f * clearWeight;
            }
            else if (tier >= 3 && roadDistM >= 6.0f && totalHardDistM <= 4.1f)
            {
                riskSecPerM += 0.015f * clearWeight;
            }

            if (obsTiles > 0)
            {
                if (tier >= 2)
                {
                    float obsFactor = obsTiles <= 2 ? obsTiles * 0.14f : 0.28f + (obsTiles - 2) * 0.24f;
                    effSpeed /= 1f + obsFactor * clearWeight;
                    riskSecPerM += (obsTiles <= 2 ? 0.015f * obsTiles : 0.03f + 0.045f * (obsTiles - 2)) * clearWeight;
                }
                else
                {
                    effSpeed /= 1f + 0.28f * obsTiles * clearWeight;
                    riskSecPerM += 0.055f * obsTiles * clearWeight;
                }
            }

            // Tier 2/3 干线跨铁路合法路口（SecondIslandRailView ExtraTileCost）不再叠加 baseCost 二次降速
            if (tier < 2 && baseCost > 2.6f)
                effSpeed /= Math.Clamp(baseCost / 2.4f, 1.0f, 1.5f);
        }
        else
        {
            if (hardDistM <= 4.1f)
            {
                effSpeed *= 0.44f;
                riskSecPerM += 0.32f * clearWeight;
            }
            else if (hardDistM <= 8.1f)
            {
                effSpeed *= 0.78f;
                riskSecPerM += 0.10f * clearWeight;
            }

            if (obsTiles > 0)
            {
                // 1–2 棵散树/巷壁沿用温和代价（保留城镇院门短穿），3 棵以上密林格陡增阻力避开林海
                float obsFactor = 1f + (obsTiles <= 2
                    ? 0.42f * obsTiles
                    : 0.84f + (obsTiles - 2) * 0.65f) * clearWeight;
                effSpeed /= obsFactor;
                riskSecPerM += (obsTiles <= 2
                    ? 0.095f * obsTiles
                    : 0.19f + (obsTiles - 2) * 0.18f) * clearWeight;
            }

            // 未探索野外施加林地先验阻力，防止已探明公路反而比未知树林更贵
            if (!isExplored)
                effSpeed *= 0.82f;
        }

        effSpeed = Math.Max(1.5f, effSpeed);
        float stepSec;
        if (isRoad)
        {
            stepSec = stepDistM * (1f / effSpeed + riskSecPerM);
            // 狭窄 7m 土路（Tier 1）在 0.58x 基准速度上叠加窄道颠簸倍率（综合约 2.5x 于二级路、仍优于未探索树林约 2.1x），
            // 保证短近路（如 <= 1.8x 绕行）沿土路行进，同时避免 2.3x+ 远距离土路大绕圈
            if (tier == 1 && street == 0)
                stepSec *= 1.48f;
        }
        else
        {
            // 已探索且实测无树无障的开阔平地不再按未探索密林 4x 重罚，避免遇大房子时放着宽阔近路不走反而绕 3 倍远路；
            // 未探索迷雾与真实有树林地保持完整 offroadMult，长途巡航仍稳定走公路。
            float relVanilla = Math.Clamp(baseCost / 4.0f, 1.0f, 2.2f);
            float effOffroadMult = Math.Max(1.0f, offroadMult);
            bool openExploredField = isExplored && obsTiles == 0 && baseCost <= 4.2f;
            if (openExploredField)
            {
                if (hardDistM > 8.1f) effOffroadMult = Math.Min(effOffroadMult, 2.05f);
                else if (hardDistM > 4.1f) effOffroadMult = Math.Min(effOffroadMult, 2.45f);
                else effOffroadMult = Math.Min(effOffroadMult, 3.00f);
            }

            float offPenalty = Math.Min(6.0f, effOffroadMult * relVanilla);
            stepSec = stepDistM * ((1f / effSpeed) * offPenalty + riskSecPerM * 2.8f);

            if (preferRoads && isCurRoad)
            {
                // 提高无故离路穿林/穿隔离带滞回门槛，防止在两条贴近的平行公路之间为省几秒来回横跳卡进绿化带
                stepSec += (openExploredField && hardDistM > 4.1f) ? 3.2f : 5.8f;
                return Math.Min(stepSec, obsTiles >= 4 ? 18.0f : 12.0f);
            }
            return Math.Min(stepSec, obsTiles >= 4 ? 14.0f : 8.0f);
        }

        return Math.Min(stepSec, 8.0f);
    }

    private static bool IsRoadCell(GlobalPlanGrid fields, WorldKnowledgeSnapshot worldSnap, int idx)
    {
        bool hidesRoad = false;
        if (worldSnap != null)
        {
            Vec2 center = fields.CellCenter(idx);
            if (worldSnap.TryGetCellWorld(center.X, center.Y, out var wc))
            {
                hidesRoad = wc.HidesMainRoad;
                if (wc.StreetTiles >= GlobalPlanGrid.StreetPromotionMinTiles)
                    return true;
            }
        }
        if (fields.Street[idx] != 0) return true;
        return !hidesRoad && fields.Tier[idx] >= 1;
    }

    private static bool IsBlockedCombined(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        int idx,
        bool allowBreakable)
    {
        if (idx < 0 || idx >= fields.BaseCost.Length) return true;
        if (GlobalPlanGrid.IsHardBlocked(fields.BaseCost[idx])) return true;
        Vec2 center = fields.CellCenter(idx);
        if (liveMap != null && liveMap.IsHardBlockedWorld(center.X, center.Y))
            return true;
        if (worldSnap != null && worldSnap.TryGetCellWorld(center.X, center.Y, out var wc))
        {
            bool isRoad = (!wc.HidesMainRoad && fields.Tier[idx] >= 1) ||
                          fields.Street[idx] != 0 ||
                          wc.StreetTiles >= GlobalPlanGrid.StreetPromotionMinTiles;
            if (WorldKnowledgeSnapshot.IsHardBlockedCell(wc, isRoad))
                return true;
            if (!allowBreakable && WorldKnowledgeSnapshot.IsBreakableBarrierCell(wc, isRoad))
                return true;
        }
        return false;
    }

    private static float GetCombinedHardDist(
        GlobalPlanGrid fields,
        float[] effHardDist,
        ILiveObstacleView liveMap,
        int idx)
    {
        float baseD = effHardDist != null ? effHardDist[idx] : fields.HardDistM[idx];
        if (liveMap == null) return baseD;
        Vec2 center = fields.CellCenter(idx);
        return liveMap.GetLocalHardDistWorld(center.X, center.Y, baseD);
    }

    private static bool IsOpenRuralRoadCell(GlobalPlanGrid fields, WorldKnowledgeSnapshot worldSnap, int idx)
    {
        if (idx < 0 || idx >= fields.BaseCost.Length) return false;
        if (fields.Street[idx] != 0) return false;
        if (worldSnap != null)
        {
            Vec2 center = fields.CellCenter(idx);
            if (worldSnap.TryGetCellWorld(center.X, center.Y, out var wc))
            {
                if (wc.HidesMainRoad || wc.StreetTiles >= GlobalPlanGrid.StreetPromotionMinTiles)
                    return false;
            }
        }
        return fields.Tier[idx] >= 1;
    }

    private static float GetCombinedHardDistForCell(
        GlobalPlanGrid fields,
        float[] effHardDist,
        float[] roadHardDist,
        ILiveObstacleView liveMap,
        int idx,
        bool useRuralRoadField)
    {
        if (useRuralRoadField && roadHardDist != null)
        {
            float baseD = roadHardDist[idx];
            if (liveMap == null) return baseD;
            Vec2 center = fields.CellCenter(idx);
            if (liveMap.IsHardBlockedWorld(center.X, center.Y)) return 0f;
            return baseD;
        }
        return GetCombinedHardDist(fields, effHardDist, liveMap, idx);
    }

    private static AutopilotRouteData BuildSmoothOptimalRoute(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        float[] effHardDist,
        float[] roadHardDist,
        bool allowBreakable,
        List<int> cells,
        Vec2 start,
        Vec2 goal,
        float estimatedSeconds,
        CenterSnapFunc trySnapCenter)
    {
        int cellCount = cells.Count;
        var rawPts = new List<Vec2>(cellCount + 2) { start };

        for (int i = 0; i < cellCount; i++)
        {
            int c = cells[i];
            Vec2 p = fields.CellCenter(c);
            if (i == 0 && i + 1 < cellCount)
            {
                Vec2 anchor = rawPts[rawPts.Count - 1];
                Vec2 nextC = fields.CellCenter(cells[1]);
                if ((Vec2.Dot(p - anchor, nextC - p) <= 0.25f &&
                     !IsGridRayBlocked(fields, liveMap, worldSnap, allowBreakable, anchor, nextC, checkStartCell: false, checkEndCell: true)) ||
                    IsSegmentSafeAndClear(fields, liveMap, worldSnap, effHardDist, roadHardDist, allowBreakable, anchor, nextC))
                    continue;
            }
            if (i == 1 && i + 1 < cellCount)
            {
                Vec2 anchor = rawPts[rawPts.Count - 1];
                Vec2 nextC = fields.CellCenter(cells[2]);
                if ((p - anchor).LengthSquared < 25f &&
                    Vec2.Dot(p - anchor, nextC - p) <= 0.25f &&
                    IsRoadCell(fields, worldSnap, cells[2]) &&
                    !IsGridRayBlocked(fields, liveMap, worldSnap, allowBreakable, anchor, nextC, checkStartCell: false, checkEndCell: true))
                    continue;
            }
            if (i >= cellCount - 2 && cellCount >= 2 && i > 0)
            {
                Vec2 anchor = rawPts[rawPts.Count - 1];
                Vec2 prevC = fields.CellCenter(cells[i - 1]);
                if (i == cellCount - 2)
                {
                    Vec2 nextC = fields.CellCenter(cells[i + 1]);
                    if (Vec2.Dot(goal - p, p - prevC) <= 0.25f &&
                        !IsGridRayBlocked(fields, liveMap, worldSnap, allowBreakable, anchor, nextC, checkStartCell: false, checkEndCell: true))
                        continue;
                }
                else
                {
                    if ((Vec2.Dot(goal - p, p - prevC) <= 0.25f &&
                         !IsGridRayBlocked(fields, liveMap, worldSnap, allowBreakable, anchor, goal, checkStartCell: false, checkEndCell: false)) ||
                        IsSegmentSafeAndClear(fields, liveMap, worldSnap, effHardDist, roadHardDist, allowBreakable, anchor, goal))
                        continue;
                }
            }
            bool isRoad = IsRoadCell(fields, worldSnap, c);
            bool isRuralRoad = isRoad && IsOpenRuralRoadCell(fields, worldSnap, c);

            if (i > 0 && i < cellCount - 1)
            {
                Vec2 prevP = fields.CellCenter(cells[i - 1]);
                Vec2 nextP = fields.CellCenter(cells[i + 1]);
                Vec2 tangent = nextP - prevP;
                float curHard = GetCombinedHardDistForCell(fields, effHardDist, roadHardDist, liveMap, c, isRuralRoad);

                bool snappedCenter = false;
                if (i > 1 && i < cellCount - 2 && isRoad && trySnapCenter != null && tangent.LengthSquared > 0.25f)
                {
                    float snapRadius = (fields.Tier[c] >= 3 && curHard >= 8.0f) ? 6.4f
                        : (fields.Tier[c] >= 2 && curHard >= 8.0f) ? 4.6f
                        : 3.2f;
                    if (trySnapCenter(p, snapRadius, out Vec2 cand) && fields.InGrid(cand))
                    {
                        int candCell = fields.CellOf(cand);
                        if (candCell >= 0 && candCell < fields.BaseCost.Length &&
                            IsSameRoadCorridorSnap(fields, liveMap, worldSnap, allowBreakable, c, candCell, p, cand, rawPts[^1]) &&
                            !IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, candCell, cells[i + 1]) &&
                            GetCombinedHardDistForCell(fields, effHardDist, roadHardDist, liveMap, candCell, isRuralRoad) >= curHard - 0.5f)
                        {
                            p = cand;
                            snappedCenter = true;
                        }
                    }
                }

                if (TryGateApproach(fields, liveMap, worldSnap, cells[i - 1], c, out Vec2 gatePoint))
                    p = gatePoint;
                else if (i >= 2 && TryGateApproach(fields, liveMap, worldSnap, cells[i - 2], cells[i - 1], out gatePoint))
                {
                    Vec2 gateExit = fields.CellCenter(cells[i - 1]);
                    Vec2 gateEntry = fields.CellCenter(cells[i - 2]);
                    Vec2 beyond = gatePoint + (gateExit - gateEntry) * 0.75f;
                    int beyondCell = fields.CellOf(beyond);
                    if (!IsBlockedCombined(fields, liveMap, worldSnap, beyondCell, allowBreakable) &&
                        !IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, beyondCell, c))
                        rawPts.Add(beyond);
                }
                else if (!snappedCenter && curHard <= 8.1f)
                    p = NudgeTowardHigherClearance(fields, liveMap, worldSnap, isRuralRoad ? roadHardDist : effHardDist, allowBreakable, c, p, isRoad);
            }

            // 单点偏移可通过，不等于与相邻点相连时也能穿过同一条边。
            int adjustedCell = fields.CellOf(p);
            if (adjustedCell != c &&
                (IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, fields.CellOf(rawPts[^1]), adjustedCell) ||
                    i + 1 < cellCount && IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, adjustedCell, cells[i + 1])))
                p = fields.CellCenter(c);

            if ((p - rawPts[rawPts.Count - 1]).LengthSquared > 0.25f)
                rawPts.Add(p);
        }

        if ((goal - rawPts[rawPts.Count - 1]).LengthSquared > 0.04f)
            rawPts.Add(goal);
        else
            rawPts[rawPts.Count - 1] = goal;

        var pulled = PullStringClearanceSafe(fields, liveMap, worldSnap, effHardDist, roadHardDist, allowBreakable, rawPts);
        var filleted = ApplyKinematicCornerFillets(fields, liveMap, worldSnap, effHardDist, roadHardDist, allowBreakable, pulled);
        return ResampleToRouteData(fields, worldSnap, filleted, start, goal, estimatedSeconds);
    }

    /// <summary>
    /// 校验道路中心线吸附候选点是否仍位于同一连续道路走廊内：
    /// 禁止跨公路等级乱吸，并逐米检查 p -> cand 与 prev -> cand 全程留在无障路面上，防止把路点横向拽过绿化带跳到隔壁平行公路。
    /// </summary>
    private static bool IsSameRoadCorridorSnap(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        bool allowBreakable,
        int origCell,
        int candCell,
        Vec2 origPos,
        Vec2 candPos,
        Vec2 prevPos)
    {
        if (IsBlockedCombined(fields, liveMap, worldSnap, candCell, allowBreakable))
            return false;
        if (!IsRoadCell(fields, worldSnap, candCell))
            return false;
        byte origTier = fields.Tier[origCell];
        byte candTier = fields.Tier[candCell];
        if (origTier >= 1 && candTier >= 1 && origTier != candTier)
            return false;
        if (IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, origCell, candCell))
            return false;

        int prevCell = fields.CellOf(prevPos);
        if (prevCell >= 0 && IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, prevCell, candCell))
            return false;

        if (!IsContinuousRoadBridge(fields, liveMap, worldSnap, allowBreakable, origPos, candPos))
            return false;
        if (prevCell >= 0 && IsRoadCell(fields, worldSnap, prevCell) &&
            !IsContinuousRoadBridge(fields, liveMap, worldSnap, allowBreakable, prevPos, candPos))
            return false;
        return true;
    }

    private static bool IsContinuousRoadBridge(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        bool allowBreakable,
        Vec2 a,
        Vec2 b)
    {
        float dist = Vec2.Distance(a, b);
        if (dist <= 0.5f) return true;
        int steps = Math.Clamp((int)MathF.Ceiling(dist / 0.9f), 2, 16);
        int prevIdx = fields.CellOf(a);
        for (int s = 1; s <= steps; s++)
        {
            Vec2 q = Vec2.Lerp(a, b, s / (float)steps);
            if (!fields.InGrid(q)) return false;
            int idx = fields.CellOf(q);
            if (idx != prevIdx)
            {
                if (prevIdx >= 0 && IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, prevIdx, idx))
                    return false;
                prevIdx = idx;
            }
            if (IsBlockedCombined(fields, liveMap, worldSnap, idx, allowBreakable))
                return false;
            if (!IsRoadCell(fields, worldSnap, idx))
                return false;
        }
        return true;
    }

    private static Vec2 NudgeTowardHigherClearance(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        float[] effHardDist,
        bool allowBreakable,
        int cell,
        Vec2 p,
        bool requireRoad)
    {
        int w = fields.Width;
        int h = fields.Height;
        int cx = cell % w;
        int cy = cell / w;
        if (cx <= 0 || cx >= w - 1 || cy <= 0 || cy >= h - 1)
            return p;

        float gx = GetCombinedHardDist(fields, effHardDist, liveMap, cell + 1) - GetCombinedHardDist(fields, effHardDist, liveMap, cell - 1);
        float gy = GetCombinedHardDist(fields, effHardDist, liveMap, cell + w) - GetCombinedHardDist(fields, effHardDist, liveMap, cell - w);
        if (requireRoad)
        {
            gx += 0.5f * (fields.RoadDistM[cell + 1] - fields.RoadDistM[cell - 1]);
            gy += 0.5f * (fields.RoadDistM[cell + w] - fields.RoadDistM[cell - w]);
        }

        Vec2 grad = new Vec2(gx, gy);
        float mag = grad.Length;
        if (mag < 0.5f) return p;

        Vec2 shift = (grad / mag) * 1.25f;
        Vec2 cellC = fields.CellCenter(cell);
        // 禁止把路径点推向已探明的边界墙/围栏一侧。
        if (shift.Y > 0f && IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, cell, cell + w)) shift = new Vec2(shift.X, 0f);
        if (shift.Y < 0f && IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, cell, cell - w)) shift = new Vec2(shift.X, 0f);
        if (shift.X > 0f && IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, cell, cell + 1)) shift = new Vec2(0f, shift.Y);
        if (shift.X < 0f && IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, cell, cell - 1)) shift = new Vec2(0f, shift.Y);
        if (shift.LengthSquared < 0.04f) return p;

        Vec2 nudged = p + shift;
        if (!fields.InGrid(nudged)) return p;

        int nc = fields.CellOf(nudged);
        if (IsBlockedCombined(fields, liveMap, worldSnap, nc, allowBreakable)) return p;
        if (requireRoad && !IsRoadCell(fields, worldSnap, nc)) return p;
        if (GetCombinedHardDist(fields, effHardDist, liveMap, nc) < GetCombinedHardDist(fields, effHardDist, liveMap, cell)) return p;

        return nudged;
    }

    private static List<Vec2> PullStringClearanceSafe(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        float[] effHardDist,
        float[] roadHardDist,
        bool allowBreakable,
        List<Vec2> pts)
    {
        if (pts.Count <= 2) return pts;
        int count = pts.Count;
        bool[] ptIsRoad = new bool[count];
        int[] roadPrefix = new int[count + 1];
        for (int k = 0; k < count; k++)
        {
            int c = fields.CellOf(pts[k]);
            bool r = c >= 0 && IsRoadCell(fields, worldSnap, c);
            ptIsRoad[k] = r;
            roadPrefix[k + 1] = roadPrefix[k] + (r ? 1 : 0);
        }

        var result = new List<Vec2>(count) { pts[0] };

        int i = 0;
        while (i < count - 1)
        {
            // 纯公路段允许最长 20 格拉直（严格校验全程停留在路面上）；涉野外段收紧到 5 格，避免跨林切弦
            int spanLimit = ptIsRoad[i] ? 20 : 5;
            int maxJ = Math.Min(count - 1, i + spanLimit);
            int bestJ = i + 1;

            for (int j = maxJ; j > i + 1; j--)
            {
                bool bothRoad = ptIsRoad[i] && ptIsRoad[j];
                if (!bothRoad)
                {
                    // 只要原折线在 [i..j] 上已经踏入或经过道路走廊，禁止在非双端路面条件下跨林拉直跳过道路点
                    if (j - i > 5) continue;
                    int innerRoads = roadPrefix[j] - roadPrefix[i + 1];
                    int totalRoads = roadPrefix[j + 1] - roadPrefix[i];
                    if (innerRoads >= 1 || totalRoads >= 2)
                        continue;
                }

                if (IsSegmentSafeAndClear(fields, liveMap, worldSnap, effHardDist, roadHardDist, allowBreakable, pts[i], pts[j]))
                {
                    bestJ = j;
                    break;
                }
            }

            result.Add(pts[bestJ]);
            i = bestJ;
        }

        return result;
    }

    private static bool IsBodyCrossingBlockedEdge(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        int centerCell,
        Vec2 p,
        Vec2 unitDir)
    {
        if ((liveMap == null && worldSnap == null) || centerCell < 0 || unitDir.LengthSquared < 0.01f) return false;
        Vec2 side = unitDir.Left * 1.15f;
        int leftCell = fields.CellOf(p + side);
        if (leftCell >= 0 && leftCell != centerCell &&
            IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, centerCell, leftCell))
            return true;
        int rightCell = fields.CellOf(p - side);
        if (rightCell >= 0 && rightCell != centerCell &&
            IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, centerCell, rightCell))
            return true;
        return false;
    }

    private static bool IsCellTransitionBlockedByEdge(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        int fromIdx,
        int toIdx)
    {
        if ((liveMap == null && worldSnap == null) || fromIdx == toIdx || fromIdx < 0 || toIdx < 0) return false;
        int w = fields.Width;
        int fx = fromIdx % w;
        int fy = fromIdx / w;
        int tx = toIdx % w;
        int ty = toIdx / w;
        int pdx = tx - fx;
        int pdy = ty - fy;
        if (Math.Abs(pdx) <= 1 && Math.Abs(pdy) <= 1)
        {
            Vec2 fromC = fields.CellCenter(fromIdx);
            return (liveMap != null && liveMap.IsEdgeBlockedWorld(fromC.X, fromC.Y, pdx, pdy)) ||
                   (worldSnap != null && worldSnap.IsEdgeBlockedWorld(fromC.X, fromC.Y, pdx, pdy));
        }
        int steps = Math.Max(Math.Abs(pdx), Math.Abs(pdy));
        int prev = fromIdx;
        for (int k = 1; k <= steps; k++)
        {
            int cx = fx + (int)MathF.Round(pdx * (k / (float)steps));
            int cy = fy + (int)MathF.Round(pdy * (k / (float)steps));
            int cur = cy * w + cx;
            if (cur != prev)
            {
                if (IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, prev, cur))
                    return true;
                prev = cur;
            }
        }
        return false;
    }

    private static int GetCombinedObsCount(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        int idx)
    {
        int obs = fields.ObstacleTiles[idx];
        Vec2 center = fields.CellCenter(idx);
        if (liveMap != null)
            obs += liveMap.GetSoftDensityWorld(center.X, center.Y);
        if (worldSnap != null && worldSnap.TryGetCellWorld(center.X, center.Y, out var wc))
            obs += wc.HardTiles + wc.BreakableTiles;
        return obs;
    }

    /// <summary>
    /// 精确 2D 网格 DDA 射线检测：逐格遍历连续线段 a->b 经过的全部 4m 网格与接缝（含擦角顶点双邻格校验），
    /// 防止起终点快捷跳过、折线拉直或圆弧倒角斜切穿过 A* 明确避开的硬障格或硬墙边。
    /// </summary>
    private static bool IsGridRayBlocked(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        bool allowBreakable,
        Vec2 a,
        Vec2 b,
        bool checkStartCell,
        bool checkEndCell)
    {
        if (!fields.InGrid(a) || !fields.InGrid(b)) return true;
        int w = fields.Width;
        int h = fields.Height;
        float minX = fields.OriginWX - 2f;
        float minY = fields.OriginWY - 2f;
        float x0 = (a.X - minX) * 0.25f;
        float y0 = (a.Y - minY) * 0.25f;
        float x1 = (b.X - minX) * 0.25f;
        float y1 = (b.Y - minY) * 0.25f;

        int cx = (int)MathF.Floor(x0);
        int cy = (int)MathF.Floor(y0);
        int tx = (int)MathF.Floor(x1);
        int ty = (int)MathF.Floor(y1);
        if ((uint)cx >= (uint)w || (uint)cy >= (uint)h || (uint)tx >= (uint)w || (uint)ty >= (uint)h)
            return true;

        int startIdx = cy * w + cx;
        int endIdx = ty * w + tx;
        if (checkStartCell && IsBlockedCombined(fields, liveMap, worldSnap, startIdx, allowBreakable))
            return true;
        if (cx == tx && cy == ty)
            return checkEndCell && !checkStartCell && IsBlockedCombined(fields, liveMap, worldSnap, endIdx, allowBreakable);

        float dx = x1 - x0;
        float dy = y1 - y0;
        int stepX = cx == tx ? 0 : (dx > 0f ? 1 : -1);
        int stepY = cy == ty ? 0 : (dy > 0f ? 1 : -1);
        float tDeltaX = stepX != 0 ? MathF.Abs(1f / dx) : float.PositiveInfinity;
        float tDeltaY = stepY != 0 ? MathF.Abs(1f / dy) : float.PositiveInfinity;
        float tMaxX = stepX > 0 ? ((cx + 1) - x0) / dx : (stepX < 0 ? (cx - x0) / dx : float.PositiveInfinity);
        float tMaxY = stepY > 0 ? ((cy + 1) - y0) / dy : (stepY < 0 ? (cy - y0) / dy : float.PositiveInfinity);

        int maxIter = Math.Abs(tx - cx) + Math.Abs(ty - cy) + 2;
        int prevIdx = startIdx;
        for (int iter = 0; iter < maxIter && (cx != tx || cy != ty); iter++)
        {
            if (cx == tx) tMaxX = float.PositiveInfinity;
            if (cy == ty) tMaxY = float.PositiveInfinity;

            if (MathF.Abs(tMaxX - tMaxY) < 1e-4f && stepX != 0 && stepY != 0 && cx != tx && cy != ty)
            {
                int nx = cx + stepX;
                int ny = cy + stepY;
                if ((uint)nx >= (uint)w || (uint)ny >= (uint)h) return true;
                int c1 = cy * w + nx;
                int c2 = ny * w + cx;
                int nextIdx = ny * w + nx;
                if (IsBlockedCombined(fields, liveMap, worldSnap, c1, allowBreakable) ||
                    IsBlockedCombined(fields, liveMap, worldSnap, c2, allowBreakable) ||
                    IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, prevIdx, c1) ||
                    IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, prevIdx, c2) ||
                    IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, c1, nextIdx) ||
                    IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, c2, nextIdx) ||
                    IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, prevIdx, nextIdx))
                    return true;
                cx = nx;
                cy = ny;
                tMaxX += tDeltaX;
                tMaxY += tDeltaY;
                prevIdx = nextIdx;
            }
            else if (tMaxX < tMaxY)
            {
                int nx = cx + stepX;
                if ((uint)nx >= (uint)w) return true;
                int nextIdx = cy * w + nx;
                if (IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, prevIdx, nextIdx))
                    return true;
                cx = nx;
                tMaxX += tDeltaX;
                prevIdx = nextIdx;
            }
            else
            {
                int ny = cy + stepY;
                if ((uint)ny >= (uint)h) return true;
                int nextIdx = ny * w + cx;
                if (IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, prevIdx, nextIdx))
                    return true;
                cy = ny;
                tMaxY += tDeltaY;
                prevIdx = nextIdx;
            }

            if ((prevIdx != endIdx || checkEndCell) &&
                IsBlockedCombined(fields, liveMap, worldSnap, prevIdx, allowBreakable))
                return true;
        }

        return false;
    }

    private static bool IsSegmentSafeAndClear(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        float[] effHardDist,
        float[] roadHardDist,
        bool allowBreakable,
        Vec2 a,
        Vec2 b)
    {
        if (!fields.InGrid(a) || !fields.InGrid(b)) return false;

        int cellA = fields.CellOf(a);
        int cellB = fields.CellOf(b);
        int n = fields.BaseCost.Length;
        if (cellA < 0 || cellA >= n || cellB < 0 || cellB >= n) return false;
        if (IsGridRayBlocked(fields, liveMap, worldSnap, allowBreakable, a, b, checkStartCell: false, checkEndCell: false))
            return false;

        bool roadA = IsRoadCell(fields, worldSnap, cellA);
        bool roadB = IsRoadCell(fields, worldSnap, cellB);
        bool bothRoad = roadA && roadB;
        bool bothRuralRoad = bothRoad && IsOpenRuralRoadCell(fields, worldSnap, cellA) && IsOpenRuralRoadCell(fields, worldSnap, cellB);
        bool bothWideHighway = bothRoad && fields.Tier[cellA] >= 3 && fields.Tier[cellB] >= 3 &&
            fields.RoadDistM[cellA] >= 7.5f && fields.RoadDistM[cellB] >= 7.5f;
        bool anyOffroad = !bothRoad;
        float minEndHard = Math.Min(
            GetCombinedHardDistForCell(fields, effHardDist, roadHardDist, liveMap, cellA, bothRuralRoad),
            GetCombinedHardDistForCell(fields, effHardDist, roadHardDist, liveMap, cellB, bothRuralRoad));
        float minRequiredHard = Math.Min(minEndHard, 7.8f);
        int maxEndObs = Math.Max(
            GetCombinedObsCount(fields, liveMap, worldSnap, cellA),
            GetCombinedObsCount(fields, liveMap, worldSnap, cellB));

        float dist = Vec2.Distance(a, b);
        int steps = Math.Clamp((int)Math.Ceiling(dist / 0.85f), 2, 64);
        Vec2 segDir = dist > 0.01f ? (b - a) / dist : new Vec2(1f, 0f);
        Vec2 perp = segDir.Left * 1.4f;
        int prevIdx = cellA;

        for (int s = 1; s <= steps; s++)
        {
            Vec2 p = s == steps ? b : Vec2.Lerp(a, b, s / (float)steps);
            if (!fields.InGrid(p)) return false;

            int idx = fields.CellOf(p);
            if (idx != prevIdx)
            {
                if (IsCellTransitionBlockedByEdge(fields, liveMap, worldSnap, prevIdx, idx))
                    return false;
                prevIdx = idx;
            }
            if (s == steps) break;

            if (IsBlockedCombined(fields, liveMap, worldSnap, idx, allowBreakable)) return false;
            if (IsBodyCrossingBlockedEdge(fields, liveMap, worldSnap, idx, p, segDir)) return false;
            bool stepRural = bothRuralRoad && IsOpenRuralRoadCell(fields, worldSnap, idx);
            float idxHard = GetCombinedHardDistForCell(fields, effHardDist, roadHardDist, liveMap, idx, stepRural);
            if (bothRoad)
            {
                if (!IsRoadCell(fields, worldSnap, idx))
                    return false;
                if (bothWideHighway && fields.RoadDistM[idx] < 6.0f)
                    return false;
                if (!IsRoadAndPassable(fields, liveMap, worldSnap, allowBreakable, p + perp) ||
                    !IsRoadAndPassable(fields, liveMap, worldSnap, allowBreakable, p - perp))
                    return false;
            }
            else if (anyOffroad && dist > 5.0f && idxHard <= 4.5f)
            {
                return false;
            }
            if (idxHard + 0.1f < minRequiredHard) return false;
            if (GetCombinedObsCount(fields, liveMap, worldSnap, idx) > maxEndObs + 1) return false;
        }

        return true;
    }

    private static bool IsRoadAndPassable(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        bool allowBreakable,
        Vec2 p)
    {
        if (!fields.InGrid(p)) return false;
        int idx = fields.CellOf(p);
        if (IsBlockedCombined(fields, liveMap, worldSnap, idx, allowBreakable)) return false;
        return IsRoadCell(fields, worldSnap, idx);
    }

    private static List<Vec2> ApplyKinematicCornerFillets(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        float[] effHardDist,
        float[] roadHardDist,
        bool allowBreakable,
        List<Vec2> pts)
    {
        if (pts.Count < 3) return pts;

        var output = new List<Vec2>(pts.Count * 2) { pts[0] };

        for (int i = 1; i < pts.Count - 1; i++)
        {
            Vec2 prev = output[output.Count - 1];
            Vec2 corner = pts[i];
            Vec2 next = pts[i + 1];

            Vec2 inVec = corner - prev;
            Vec2 outVec = next - corner;
            float lenIn = inVec.Length;
            float lenOut = outVec.Length;
            if (lenIn < 1.8f || lenOut < 1.8f)
            {
                output.Add(corner);
                continue;
            }

            Vec2 dirIn = inVec / lenIn;
            Vec2 dirOut = outVec / lenOut;
            float dot = Math.Clamp(Vec2.Dot(dirIn, dirOut), -1f, 1f);
            float turnRad = MathF.Acos(dot);
            float turnDeg = turnRad / VehicleModel.DegToRad;

            if (turnDeg < 10f || turnDeg > 165f)
            {
                output.Add(corner);
                continue;
            }

            float halfTan = MathF.Tan(turnRad * 0.5f);
            float maxCut = Math.Min(lenIn, lenOut) * 0.46f;
            float maxDesiredRadius = turnDeg < 28f ? 38.0f : turnDeg < 50f ? 24.0f : turnDeg < 75f ? 16.0f : 13.5f;
            float desiredRadius = Math.Min(maxDesiredRadius, maxCut / Math.Max(halfTan, 0.05f));
            float turnSign = Vec2.Cross(dirIn, dirOut) >= 0f ? 1f : -1f;
            Vec2 normalIn = dirIn.Left * turnSign;

            // 使用精确恒定曲率圆弧倒角替代二次贝塞尔（同内切净空下峰值曲率降低 21%），并采用 0.78x 细步长尽量保留最大过弯半径
            bool emittedArc = false;
            for (int attempt = 0; attempt < 6 && desiredRadius >= 3.6f; attempt++)
            {
                float cutDist = desiredRadius * halfTan;
                if (cutDist < 0.8f || cutDist > maxCut)
                {
                    desiredRadius *= 0.78f;
                    continue;
                }

                Vec2 arcStart = corner - dirIn * cutDist;
                Vec2 arcCenter = arcStart + normalIn * desiredRadius;
                Vec2 radiusVec0 = -normalIn * desiredRadius;

                int segs = Math.Clamp((int)Math.Ceiling((desiredRadius * turnRad) / 2.0f), 3, 18);
                bool arcValid = true;
                var arcPts = new List<Vec2>(segs + 1);
                Vec2 prevArcPt = prev;
                for (int k = 0; k <= segs; k++)
                {
                    float t = k / (float)segs;
                    float ang = turnSign * turnRad * t;
                    float ca = MathF.Cos(ang);
                    float sa = MathF.Sin(ang);
                    Vec2 q = arcCenter + radiusVec0.Rotated(ca, sa);
                    Vec2 tan = dirIn.Rotated(ca, sa);
                    if (!IsPointSafeForFillet(fields, liveMap, worldSnap, effHardDist, roadHardDist, allowBreakable, q, tan, corner))
                    {
                        arcValid = false;
                        break;
                    }
                    if (IsGridRayBlocked(fields, liveMap, worldSnap, allowBreakable, prevArcPt, q, checkStartCell: false, checkEndCell: true))
                    {
                        arcValid = false;
                        break;
                    }
                    prevArcPt = q;
                    arcPts.Add(q);
                }

                if (arcValid)
                {
                    for (int k = 0; k < arcPts.Count; k++)
                    {
                        if ((arcPts[k] - output[output.Count - 1]).LengthSquared > 0.16f)
                            output.Add(arcPts[k]);
                    }
                    emittedArc = true;
                    break;
                }

                desiredRadius *= 0.78f;
            }

            if (!emittedArc)
                output.Add(corner);
        }

        Vec2 last = pts[pts.Count - 1];
        if ((last - output[output.Count - 1]).LengthSquared > 0.04f)
            output.Add(last);
        else
            output[output.Count - 1] = last;

        return output;
    }

    private static bool TryGateApproach(GlobalPlanGrid fields, ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap, int previous, int cell, out Vec2 point)
    {
        point = fields.CellCenter(cell);
        if (liveMap == null && worldSnap == null) return false;
        int dx = cell % fields.Width - previous % fields.Width;
        int dy = cell / fields.Width - previous / fields.Width;
        if (Math.Abs(dx) + Math.Abs(dy) != 1) return false;
        Vec2 from = fields.CellCenter(previous);
        Vec2 side = new Vec2(-dy, dx) * GlobalPlanGrid.CellSizeM;
        Vec2 left = from + side, right = from - side;
        bool leftWall = liveMap?.IsEdgeBlockedWorld(left.X, left.Y, dx, dy) == true ||
            worldSnap?.IsEdgeBlockedWorld(left.X, left.Y, dx, dy) == true;
        bool rightWall = liveMap?.IsEdgeBlockedWorld(right.X, right.Y, dx, dy) == true ||
            worldSnap?.IsEdgeBlockedWorld(right.X, right.Y, dx, dy) == true;
        if (!leftWall && !rightWall) return false;
        // 穿门后让车尾也离开边界，再允许下一段开始转向。
        point += new Vec2(dx, dy) * 1.65f;
        return true;
    }

    private static bool IsPointSafeForFillet(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        float[] effHardDist,
        float[] roadHardDist,
        bool allowBreakable,
        Vec2 p,
        Vec2 tangent,
        Vec2 cornerRef)
    {
        if (!fields.InGrid(p)) return false;
        int idx = fields.CellOf(p);
        if (IsBlockedCombined(fields, liveMap, worldSnap, idx, allowBreakable)) return false;
        if (tangent.LengthSquared > 0.01f &&
            IsBodyCrossingBlockedEdge(fields, liveMap, worldSnap, idx, p, tangent.Normalized))
            return false;

        int refIdx = fields.CellOf(cornerRef);
        if (refIdx >= 0 && refIdx < fields.BaseCost.Length)
        {
            bool refRoad = IsRoadCell(fields, worldSnap, refIdx);
            if (refRoad)
            {
                if (!IsRoadCell(fields, worldSnap, idx))
                    return false;
                if (tangent.LengthSquared > 0.01f)
                {
                    Vec2 tn = tangent.Normalized;
                    Vec2 perp = tn.Left * 1.4f;
                    if (!IsRoadAndPassable(fields, liveMap, worldSnap, allowBreakable, p + perp) ||
                        !IsRoadAndPassable(fields, liveMap, worldSnap, allowBreakable, p - perp))
                        return false;
                }
            }
            bool refRuralRoad = refRoad && IsOpenRuralRoadCell(fields, worldSnap, refIdx) && IsOpenRuralRoadCell(fields, worldSnap, idx);
            if (GetCombinedHardDistForCell(fields, effHardDist, roadHardDist, liveMap, idx, refRuralRoad) + 0.1f <
                Math.Min(GetCombinedHardDistForCell(fields, effHardDist, roadHardDist, liveMap, refIdx, refRuralRoad), 4.2f))
                return false;
            if (GetCombinedObsCount(fields, liveMap, worldSnap, idx) > GetCombinedObsCount(fields, liveMap, worldSnap, refIdx) + 1)
                return false;
        }
        return true;
    }

    private static AutopilotRouteData ResampleToRouteData(
        GlobalPlanGrid fields,
        WorldKnowledgeSnapshot worldSnap,
        List<Vec2> pts,
        Vec2 start,
        Vec2 goal,
        float estimatedSeconds)
    {
        const float stepM = 2.0f;
        var outPts = new List<Vec2>(pts.Count * 2) { start };
        var outTiers = new List<byte>(pts.Count * 2) { ResolveEffectiveTier(fields, start, worldSnap) };

        Vec2 prev = start;
        float carry = 0f;

        for (int i = 1; i < pts.Count; i++)
        {
            Vec2 target = pts[i];
            Vec2 delta = target - prev;
            float segLen = delta.Length;
            if (segLen < 0.05f) continue;

            Vec2 dir = delta / segLen;
            float dist = stepM - carry;
            while (dist <= segLen)
            {
                Vec2 sample = prev + dir * dist;
                outPts.Add(sample);
                outTiers.Add(ResolveEffectiveTier(fields, sample, worldSnap));
                dist += stepM;
            }
            carry = segLen - (dist - stepM);

            if (i + 1 < pts.Count)
            {
                Vec2 nextDelta = pts[i + 1] - target;
                if (nextDelta.LengthSquared > 0.04f)
                {
                    float dot = Math.Clamp(Vec2.Dot(dir, nextDelta.Normalized), -1f, 1f);
                    if (dot < 0.95f)
                    {
                        if ((outPts[outPts.Count - 1] - target).LengthSquared > 0.09f)
                        {
                            outPts.Add(target);
                            outTiers.Add(ResolveEffectiveTier(fields, target, worldSnap));
                        }
                        carry = 0f;
                    }
                }
            }

            prev = target;
        }

        if ((outPts[outPts.Count - 1] - goal).LengthSquared > 0.04f)
        {
            outPts.Add(goal);
            outTiers.Add(ResolveEffectiveTier(fields, goal, worldSnap));
        }
        else
        {
            outPts[outPts.Count - 1] = goal;
            outTiers[outTiers.Count - 1] = ResolveEffectiveTier(fields, goal, worldSnap);
        }

        if (outPts.Count < 2) return null;
        return new AutopilotRouteData(outPts.ToArray(), outTiers.ToArray(), estimatedSeconds);
    }

    public static byte ResolveEffectiveTier(GlobalPlanGrid fields, Vec2 worldPos, WorldKnowledgeSnapshot worldSnap = null)
    {
        if (!fields.InGrid(worldPos)) return 0;
        int idx = fields.CellOf(worldPos);
        if (idx < 0 || idx >= fields.Tier.Length) return 0;

        bool hidesRoad = false;
        bool promotedStreet = false;
        if (worldSnap != null && worldSnap.TryGetCellWorld(worldPos.X, worldPos.Y, out var wc))
        {
            hidesRoad = wc.HidesMainRoad;
            promotedStreet = wc.StreetTiles >= GlobalPlanGrid.StreetPromotionMinTiles;
        }

        if (!hidesRoad)
        {
            byte t = fields.Tier[idx];
            if (t >= 1) return t;
        }

        if (fields.Street[idx] != 0 || promotedStreet)
            return fields.ObstacleTiles[idx] == 0 ? (byte)2 : (byte)1;

        return 0;
    }

    private static int FindBestArrivalCell(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        float[] effHardDist,
        int originIdx,
        int maxRadius,
        int requiredComp)
    {
        int w = fields.Width;
        int h = fields.Height;
        int ox = originIdx % w;
        int oy = originIdx / w;

        bool originIsRoad = IsRoadCell(fields, worldSnap, originIdx);
        float originHard = GetCombinedHardDist(fields, effHardDist, liveMap, originIdx);
        Vec2 originC = fields.CellCenter(originIdx);
        bool originHasPavement = originIsRoad ||
            (worldSnap != null && worldSnap.TryGetCellWorld(originC.X, originC.Y, out var wcPave) && wcPave.StreetTiles >= 4);
        bool originBorderBreakableOnly = originHasPavement &&
            !GlobalPlanGrid.IsHardBlocked(fields.BaseCost[originIdx]) &&
            (liveMap == null || !liveMap.IsHardBlockedWorld(originC.X, originC.Y)) &&
            (requiredComp < 0 || fields.Component[originIdx] == requiredComp) &&
            (worldSnap != null && worldSnap.TryGetCellWorld(originC.X, originC.Y, out var wcOrigin) &&
             !wcOrigin.HasVehicle && !wcOrigin.HasWreck && (wcOrigin.WallFlags & 0x01) == 0 && wcOrigin.HardTiles == 0);
        bool originGood =
            originBorderBreakableOnly ||
            (!IsBlockedCombined(fields, liveMap, worldSnap, originIdx, allowBreakable: false) &&
            (requiredComp < 0 || fields.Component[originIdx] == requiredComp) &&
            (originHasPavement || (originHard >= 3.9f && fields.ObstacleTiles[originIdx] == 0)));
        if (originGood)
            return originIdx;

        int bestIdx = -1;
        float bestScore = float.PositiveInfinity;

        int yMin = Math.Max(0, oy - maxRadius);
        int yMax = Math.Min(h - 1, oy + maxRadius);
        int xMin = Math.Max(0, ox - maxRadius);
        int xMax = Math.Min(w - 1, ox + maxRadius);

        for (int y = yMin; y <= yMax; y++)
        {
            for (int x = xMin; x <= xMax; x++)
            {
                int dx = x - ox;
                int dy = y - oy;
                int dSq = dx * dx + dy * dy;
                if (dSq > maxRadius * maxRadius) continue;

                int idx = y * w + x;
                if (IsBlockedCombined(fields, liveMap, worldSnap, idx, allowBreakable: false)) continue;
                if (requiredComp >= 0 && fields.Component[idx] != requiredComp) continue;

                float distCells = MathF.Sqrt(dSq);
                bool isRoad = IsRoadCell(fields, worldSnap, idx);
                float hardDist = GetCombinedHardDist(fields, effHardDist, liveMap, idx);
                byte obs = fields.ObstacleTiles[idx];

                float score = distCells;
                if (isRoad && hardDist > 6.0f) score -= 0.40f;
                else if (isRoad) score -= 0.20f;
                if (hardDist <= 4.1f) score += 0.45f;
                if (obs > 0) score += 0.25f * obs;

                if (score < bestScore)
                {
                    bestScore = score;
                    bestIdx = idx;
                }
            }
        }

        return bestIdx >= 0 ? bestIdx : FindNearestPassable(fields, null, null, originIdx, maxRadius, requiredComp, allowBreakable: true);
    }

    private static int FindNearestPassable(
        GlobalPlanGrid fields,
        ILiveObstacleView liveMap,
        WorldKnowledgeSnapshot worldSnap,
        int originIdx,
        int maxRadius,
        int requiredComp,
        bool allowBreakable)
    {
        int w = fields.Width;
        int h = fields.Height;
        if (!IsBlockedCombined(fields, liveMap, worldSnap, originIdx, allowBreakable) &&
            (requiredComp < 0 || fields.Component[originIdx] == requiredComp))
            return originIdx;

        int ox = originIdx % w;
        int oy = originIdx / w;
        int bestIdx = -1;
        int bestDistSq = int.MaxValue;

        for (int r = 1; r <= maxRadius; r++)
        {
            int yMin = Math.Max(0, oy - r);
            int yMax = Math.Min(h - 1, oy + r);
            int xMin = Math.Max(0, ox - r);
            int xMax = Math.Min(w - 1, ox + r);

            for (int y = yMin; y <= yMax; y++)
            {
                for (int x = xMin; x <= xMax; x++)
                {
                    if (Math.Abs(x - ox) != r && Math.Abs(y - oy) != r) continue;
                    int idx = y * w + x;
                    if (IsBlockedCombined(fields, liveMap, worldSnap, idx, allowBreakable)) continue;
                    if (requiredComp >= 0 && fields.Component[idx] != requiredComp) continue;

                    int dSq = (x - ox) * (x - ox) + (y - oy) * (y - oy);
                    if (dSq < bestDistSq)
                    {
                        bestDistSq = dSq;
                        bestIdx = idx;
                    }
                }
            }
            if (bestIdx >= 0) return bestIdx;
        }
        return -1;
    }

    private static float Hypot(int dx, int dy) => MathF.Sqrt(dx * dx + dy * dy);
}
