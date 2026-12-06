using System;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace ZedZone.BetterAutopilot.Core;

/// <summary>
/// 统一 1m 精确碰撞体光栅化到 4m 全局障碍网格降采样器（游戏本体与离线仿真器共用同一套逻辑）：
/// 1. 直接按真实 OBB / 圆 / 胶囊 / Tilemap 碰撞体写入 1m 栅格，彻底取代传统多点探针，消除斜向围栏、短护栏与双树夹缝盲区；
/// 2. 降采样至 4m 格时，通过 16-bit 4 连通空地分割检测识别斜向/穿心围栏，并通过跨接缝 2m 连续净宽判定精确生成北/东边界墙，
///    同时保证 >= 2m 的窄门洞不被误封、独立散树不被误标成铁丝网。
/// </summary>
public sealed class LiveGridDownsampler
{
    public const float CellSizeM = 4.0f;
    private const byte BitNonStruct = 0x01;
    private const byte BitStruct = 0x02;
    private const byte BitStatic = 0x04;
    private const byte BitHard = 0x08;

    private byte[] _fine = Array.Empty<byte>();
    private int _minGX;
    private int _minGY;
    private int _originX;
    private int _originY;
    private int _sizeCells;
    private int _fineSide;

    public int MinGX => _minGX;
    public int MinGY => _minGY;
    public int OriginX => _originX;
    public int OriginY => _originY;
    public int SizeCells => _sizeCells;
    public int FineSide => _fineSide;

    public void BeginWindow(int minGX, int minGY, int sizeCells)
    {
        _minGX = minGX;
        _minGY = minGY;
        _originX = minGX * 4;
        _originY = minGY * 4;
        _sizeCells = sizeCells;
        _fineSide = sizeCells * 4;

        int needed = _fineSide * _fineSide;
        if (_fine.Length < needed)
            _fine = new byte[needed];
        Array.Clear(_fine, 0, needed);
    }

    /// <summary>
    /// 按与本地分类一致的物理尺寸规则判定一个硬碰撞体是否属于结构性障碍（墙体/建筑/围栏/废车/车辆），而非独立树干/小石块。
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool IsStructuralDimensions(float widthM, float heightM)
    {
        float maxD = MathF.Max(widthM, heightM);
        float minD = MathF.Min(widthM, heightM);
        return maxD >= 1.90f || (maxD >= 0.75f && minD <= 0.48f && maxD >= minD * 1.9f);
    }

    public void StampBox(ObstacleBox box, bool isStructural, bool isStatic)
    {
        // 细薄围栏/护栏（半厚 < 0.35m）适当加厚 0.22m 保证斜向放置时在 1m 栅格上连续成墙、零针孔漏穿；
        // 墙体端头采用 0.38m 有效格半宽，避免仅擦边数厘米就吞掉窄门洞整整 1m 净宽。
        float hx = box.HalfSize.X + (box.HalfSize.X < 0.35f ? 0.22f : 0f);
        float hy = box.HalfSize.Y + (box.HalfSize.Y < 0.35f ? 0.22f : 0f);

        float absCos = MathF.Abs(box.Cos);
        float absSin = MathF.Abs(box.Sin);
        float bx = absCos * hx + absSin * hy;
        float by = absSin * hx + absCos * hy;

        float localCX = box.Center.X - _originX;
        float localCY = box.Center.Y - _originY;
        int minX = Math.Max(0, (int)MathF.Floor(localCX - bx));
        int maxX = Math.Min(_fineSide - 1, (int)MathF.Floor(localCX + bx));
        int minY = Math.Max(0, (int)MathF.Floor(localCY - by));
        int maxY = Math.Min(_fineSide - 1, (int)MathF.Floor(localCY + by));
        if (maxX < minX || maxY < minY) return;

        float cellOnAxis = (absCos + absSin) * 0.38f;
        float limX = hx + cellOnAxis;
        float limY = hy + cellOnAxis;
        byte mask = (byte)((isStructural ? BitStruct : BitNonStruct) | (isStatic ? BitStatic : 0) | (box.Hard ? BitHard : 0));

        float cos = box.Cos;
        float sin = box.Sin;
        int side = _fineSide;
        byte[] fine = _fine;

        for (int yy = minY; yy <= maxY; yy++)
        {
            float dy = (yy + 0.5f) - localCY;
            int row = yy * side;
            for (int xx = minX; xx <= maxX; xx++)
            {
                float dx = (xx + 0.5f) - localCX;
                float projX = dx * cos + dy * sin;
                float projY = cos * dy - sin * dx;
                if (MathF.Abs(projX) <= limX && MathF.Abs(projY) <= limY)
                    fine[row + xx] |= mask;
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void StampTile(int worldX, int worldY, bool isStructural, bool isStatic, bool isHard = true)
    {
        int xx = worldX - _originX;
        int yy = worldY - _originY;
        if ((uint)xx >= (uint)_fineSide || (uint)yy >= (uint)_fineSide) return;
        byte mask = (byte)((isStructural ? BitStruct : BitNonStruct) | (isStatic ? BitStatic : 0) | (isHard ? BitHard : 0));
        _fine[yy * _fineSide + xx] |= mask;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool IsTileStructural(int worldX, int worldY)
    {
        int xx = worldX - _originX;
        int yy = worldY - _originY;
        if ((uint)xx >= (uint)_fineSide || (uint)yy >= (uint)_fineSide) return false;
        return (_fine[yy * _fineSide + xx] & BitStruct) != 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private bool IsLocalStruct(int fx, int fy)
    {
        if ((uint)fx >= (uint)_fineSide || (uint)fy >= (uint)_fineSide) return false;
        return (_fine[fy * _fineSide + fx] & BitStruct) != 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private bool IsLocalStaticStruct(int fx, int fy)
    {
        if ((uint)fx >= (uint)_fineSide || (uint)fy >= (uint)_fineSide) return false;
        byte b = _fine[fy * _fineSide + fx];
        return (b & (BitStruct | BitStatic)) == (BitStruct | BitStatic);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private bool IsLocalHardStruct(int fx, int fy)
    {
        if ((uint)fx >= (uint)_fineSide || (uint)fy >= (uint)_fineSide) return false;
        byte b = _fine[fy * _fineSide + fx];
        return (b & (BitStruct | BitHard)) == (BitStruct | BitHard);
    }

    /// <summary>
    /// 将第 (lx, ly) 个 4m 格内的 4x4 (16 格 1m) 碰撞体精确降采样为全局规划可用的 flags：
    /// bits 0..1 = 内部占用 (0空 / 1轻软障 / 2中软障 / 3硬墙阻断)，bit2 (0x04) = 北边界墙，bit3 (0x08) = 东边界墙，
    /// bit7 (0x80) = 该格或受阻边界包含不可撞碎的硬结构障碍（建筑/残骸/车辆/实墙），用于 Pass 2 优先破开薄护栏而非穿墙。
    /// </summary>
    public byte ClassifyCell4m(int lx, int ly, out bool isStaticHard)
    {
        int fx0 = lx * 4;
        int fy0 = ly * 4;
        int side = _fineSide;
        byte[] fine = _fine;

        int structCount = 0;
        int hardStructCount = 0;
        int hardNonStructCount = 0;
        int totalHard = 0;
        int staticStruct = 0;
        int staticHard = 0;
        int structMask = 0;
        int plugMask = 0;

        for (int r = 0; r < 4; r++)
        {
            int row = (fy0 + r) * side + fx0;
            int bitBase = r * 4;
            for (int c = 0; c < 4; c++)
            {
                byte f = fine[row + c];
                if (f == 0) continue;

                bool isS = (f & BitStruct) != 0;
                bool isH = isS || (f & BitNonStruct) != 0;
                if (!isH) continue;

                totalHard++;
                bool isSt = (f & BitStatic) != 0;
                if (isSt) staticHard++;

                if (isS)
                {
                    structCount++;
                    int bit = 1 << (bitBase + c);
                    structMask |= bit;
                    plugMask |= bit;
                    if (isSt) staticStruct++;
                    if ((f & BitHard) != 0) hardStructCount++;
                }
                else if ((f & BitHard) != 0)
                {
                    hardNonStructCount++;
                    plugMask |= 1 << (bitBase + c);
                }
            }
        }

        byte interior;
        if (structCount >= 7 || totalHard >= 10 || hardNonStructCount >= 6 ||
            (hardNonStructCount >= 4 && !HasFree2x2In4x4(plugMask)))
        {
            interior = 3;
        }
        else if ((structCount >= 3 && (IsBisected4x4(structMask, structCount) || HasInteriorPinchWithSeam(fx0, fy0, structMask))) ||
                 (structCount >= 1 && hardNonStructCount >= 1 && HasPluggedFenceGap(fx0, fy0, plugMask)))
        {
            interior = 3;
        }
        else if (structCount >= 4 || totalHard >= 5 || hardNonStructCount >= 3)
        {
            interior = 2;
        }
        else if (totalHard >= 1)
        {
            interior = 1;
        }
        else
        {
            interior = 0;
        }

        byte edgeBits = 0;
        bool edgeStatic = false;
        bool edgeHard = false;

        // 北边界墙判定：沿 (fy0+3, fy0+4) 接缝检查是否存在连续 >= 2m 的结构净空通道（含左右各 1m 跨格连续性以保留跨格窄门）
        // 注意：即使 interior == 3 也必须计算并保留 edgeBits，防止起点/终点格放松内部占格后丢失边界墙信息。
        if (ly + 1 < _sizeCells)
        {
            int ny0 = fy0 + 3;
            int ny1 = fy0 + 4;
            bool hasAnyStructOnSeam = false;
            int seamClearMask = 0;
            bool anyStaticOnSeam = false;
            bool anyHardOnSeam = false;
            for (int c = -1; c <= 4; c++)
            {
                int fx = fx0 + c;
                bool b0 = IsLocalStruct(fx, ny0);
                bool b1 = IsLocalStruct(fx, ny1);
                if (b0 || b1)
                {
                    if (c >= 0 && c <= 3)
                    {
                        hasAnyStructOnSeam = true;
                        if (IsLocalStaticStruct(fx, ny0) || IsLocalStaticStruct(fx, ny1))
                            anyStaticOnSeam = true;
                        if (IsLocalHardStruct(fx, ny0) || IsLocalHardStruct(fx, ny1))
                            anyHardOnSeam = true;
                    }
                }
                else
                {
                    seamClearMask |= 1 << (c + 1);
                }
            }

            if (hasAnyStructOnSeam && !HasTwoWideOpeningInSeam(seamClearMask))
            {
                edgeBits |= 0x04;
                edgeStatic |= anyStaticOnSeam;
                edgeHard |= anyHardOnSeam;
            }
        }

        // 东边界墙判定：沿 (fx0+3, fx0+4) 接缝检查是否存在连续 >= 2m 的结构净空通道
        if (lx + 1 < _sizeCells)
        {
            int nx0 = fx0 + 3;
            int nx1 = fx0 + 4;
            bool hasAnyStructOnSeam = false;
            int seamClearMask = 0;
            bool anyStaticOnSeam = false;
            bool anyHardOnSeam = false;
            for (int r = -1; r <= 4; r++)
            {
                int fy = fy0 + r;
                bool b0 = IsLocalStruct(nx0, fy);
                bool b1 = IsLocalStruct(nx1, fy);
                if (b0 || b1)
                {
                    if (r >= 0 && r <= 3)
                    {
                        hasAnyStructOnSeam = true;
                        if (IsLocalStaticStruct(nx0, fy) || IsLocalStaticStruct(nx1, fy))
                            anyStaticOnSeam = true;
                        if (IsLocalHardStruct(nx0, fy) || IsLocalHardStruct(nx1, fy))
                            anyHardOnSeam = true;
                    }
                }
                else
                {
                    seamClearMask |= 1 << (r + 1);
                }
            }

            if (hasAnyStructOnSeam && !HasTwoWideOpeningInSeam(seamClearMask))
            {
                edgeBits |= 0x08;
                edgeStatic |= anyStaticOnSeam;
                edgeHard |= anyHardOnSeam;
            }
        }

        if (interior == 3)
            isStaticHard = (structCount > 0 ? staticStruct > 0 : staticHard >= 4) || edgeStatic;
        else
            isStaticHard = edgeStatic || (interior > 0 && staticHard > 0);
        bool hasUnbreakableBlock = (interior == 3 && (hardStructCount > 0 || structCount == 0)) || edgeHard;
        return (byte)(interior | edgeBits | (hasUnbreakableBlock ? 0x80 : 0));
    }

    // 检查 4x4 精栅格内是否存在至少一个 2x2m 无硬障空块（对应 ~2m 车宽最低通过空间）
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool HasFree2x2In4x4(int occMask)
    {
        int pairH = occMask | (occMask >> 1);
        int blk2x2 = pairH | (pairH >> 4);
        return (blk2x2 & 0x0777) != 0x0777;
    }

    /// <summary>
    /// 提取第 (lx, ly) 个 4m 格内的 16-bit 结构性障碍 1m 掩码（行优先 bit = r*4 + c）。
    /// </summary>
    public ushort GetStructMask4x4(int lx, int ly)
    {
        if ((uint)lx >= (uint)_sizeCells || (uint)ly >= (uint)_sizeCells)
            return 0;
        int fx0 = lx * 4;
        int fy0 = ly * 4;
        int side = _fineSide;
        byte[] fine = _fine;
        ushort mask = 0;
        for (int r = 0; r < 4; r++)
        {
            int row = (fy0 + r) * side + fx0;
            int bitBase = r * 4;
            for (int c = 0; c < 4; c++)
                if ((fine[row + c] & BitStruct) != 0)
                    mask |= (ushort)(1 << (bitBase + c));
        }
        return mask;
    }

    /// <summary>
    /// 为窗口内所有相邻 2x2 宏格预计算精确 2x2 净空对角通车桥位（0x20=NE 东北桥，0x40=NW 西北桥）：
    /// 当斜向 45° 护栏公路旁有单个路肩残骸卡住正交邻格，但 1m 精栅格仍存在 >= 2x2m 连续斜向通车走廊时，
    /// 避免 4m 网格的“双正交邻格阻断禁止走斜线”误把可正常绕过的公路完全封死；连续斜向围栏则 100% 阻断 2x2 桥，零漏穿。
    /// </summary>
    public void PopulateDiagBridgeBits(byte[] flags)
    {
        int size = _sizeCells;
        if (size < 2 || flags == null || flags.Length < size * size) return;

        for (int ly = 0; ly < size - 1; ly++)
        {
            int row0 = ly * size;
            int row1 = row0 + size;
            for (int lx = 0; lx < size - 1; lx++)
            {
                ushort m00 = GetStructMask4x4(lx, ly);
                ushort m10 = GetStructMask4x4(lx + 1, ly);
                ushort m01 = GetStructMask4x4(lx, ly + 1);
                ushort m11 = GetStructMask4x4(lx + 1, ly + 1);
                if ((m00 | m10 | m01 | m11) == 0)
                    continue;

                if (Has2x2DiagonalBridge(m00, m10, m01, m11, isNE: true))
                    flags[row0 + lx] |= 0x20;
                if (Has2x2DiagonalBridge(m00, m10, m01, m11, isNE: false))
                    flags[row0 + lx + 1] |= 0x40;
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static ulong Spread4x4To8x8(ushort m, int shift)
    {
        uint u = m;
        ulong v = (u & 0x000Fu)
                | ((ulong)((u >> 4) & 0x000Fu) << 8)
                | ((ulong)((u >> 8) & 0x000Fu) << 16)
                | ((ulong)((u >> 12) & 0x000Fu) << 24);
        return v << shift;
    }

    /// <summary>
    /// 零分配 64-bit 寄存器 3m 十字通车走廊检测（Plus3m）：判断 2x2 个 4m 格（8x8m 精栅格）中，
    /// 是否存在中心及其四正交邻格（3m 跨度十字核）全净空的 4 连通路径将对角两格连通（isNE: m00<->m11；!isNE: m10<->m01）。
    /// 相比 2x2 核，Plus3m 能严格挡住 2.0-2.6m 废车/墙角不可通行针孔，同时无损保留斜向护栏公路上 >= 3m 的合法绕残骸走廊。
    /// </summary>
    public static bool Has2x2DiagonalBridge(ushort m00, ushort m10, ushort m01, ushort m11, bool isNE)
    {
        ulong occ8x8 = Spread4x4To8x8(m00, 0)
                     | Spread4x4To8x8(m10, 4)
                     | Spread4x4To8x8(m01, 32)
                     | Spread4x4To8x8(m11, 36);

        const ulong maskInner6x6 = 0x007E_7E7E_7E7E_7E00UL;
        // 仅允许沿对角主带（|x - y| <= 2 或 |(7-x) - y| <= 2）直穿，严禁绕过墙角端头形成 L 型对角切角穿过围栏尖端
        ulong diagBand = isNE ? 0x0070_787C_3E1E_0E00UL : 0x000E_1E3E_7C78_7000UL;
        ulong occPlus = occ8x8 | (occ8x8 << 1) | (occ8x8 >> 1) | (occ8x8 << 8) | (occ8x8 >> 8);
        ulong freePlus = (~occPlus) & maskInner6x6 & diagBand;

        ulong seedMask = isNE ? 0x0000_0000_0006_0600UL : 0x0000_0000_0060_6000UL;
        ulong targetMask = isNE ? 0x0060_6000_0000_0000UL : 0x0006_0600_0000_0000UL;
        ulong r = freePlus & seedMask;
        if (r == 0 || (freePlus & targetMask) == 0)
            return false;

        for (int iter = 0; iter < 16; iter++)
        {
            ulong next = (r | (r << 1) | (r >> 1) | (r << 8) | (r >> 8)) & freePlus;
            if ((next & targetMask) != 0) return true;
            if (next == r) break;
            r = next;
        }
        return false;
    }

    /// <summary>
    /// 在 1m 精细栅格中从精确世界坐标 (worldX, worldY) 做零分配局部 4 连通可达性检测：
    /// 1. 仅当精确坐标本身处于非结构空地时才放松其所在单格的 interior=3（绝不擦除 2.5m 邻格的公路护栏）；
    /// 2. 对无法从精确坐标在不穿结构墙/护栏的前提下连通至少 2m 宽通车口的北/南/东/西边界，补标边界墙位 (0x04/0x08)，
    ///    彻底杜绝斜向护栏穿过起点或终点格时 A* 穿墙出格或停在护栏错误一侧。
    /// </summary>
    public bool RelaxCellAndSealUnreachableExits(float worldX, float worldY, byte[] flags, bool allowRelaxIfInWall)
    {
        int startFx = (int)MathF.Floor(worldX) - _originX;
        int startFy = (int)MathF.Floor(worldY) - _originY;
        if ((uint)startFx >= (uint)_fineSide || (uint)startFy >= (uint)_fineSide)
            return false;

        int lx = startFx >> 2;
        int ly = startFy >> 2;
        if ((uint)lx >= (uint)_sizeCells || (uint)ly >= (uint)_sizeCells)
            return false;

        int fx0 = lx * 4;
        int fy0 = ly * 4;

        // 寻找精确坐标所在（或紧邻 1m 内同格）的非结构 1m 起点种子
        int seedFx = -1, seedFy = -1;
        if (!IsLocalStruct(startFx, startFy))
        {
            seedFx = startFx;
            seedFy = startFy;
        }
        else
        {
            int bestD = int.MaxValue;
            for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++)
            {
                int tx = startFx + dx;
                int ty = startFy + dy;
                if (tx < fx0 || tx >= fx0 + 4 || ty < fy0 || ty >= fy0 + 4) continue;
                if (IsLocalStruct(tx, ty)) continue;
                int d = dx * dx + dy * dy;
                if (d < bestD) { bestD = d; seedFx = tx; seedFy = ty; }
            }
        }

        int cellIdx = ly * _sizeCells + lx;
        if (seedFx < 0)
        {
            if (allowRelaxIfInWall && (flags[cellIdx] & 0x03) >= 3)
            {
                flags[cellIdx] = (byte)(flags[cellIdx] & 0xFC);
                return true;
            }
            return false;
        }

        // 在以该 4m 格为中心外扩 1m 的 6x6 窗口 [fx0-1..fx0+4] x [fy0-1..fy0+4] 内执行 36-bit 位掩码 BFS
        int baseX = fx0 - 1;
        int baseY = fy0 - 1;
        ulong freeMask = 0UL;
        for (int wy = 0; wy < 6; wy++)
        {
            int fy = baseY + wy;
            for (int wx = 0; wx < 6; wx++)
            {
                int fx = baseX + wx;
                if ((uint)fx < (uint)_fineSide && (uint)fy < (uint)_fineSide && !IsLocalStruct(fx, fy))
                    freeMask |= 1UL << (wy * 6 + wx);
            }
        }

        int seedBit = (seedFy - baseY) * 6 + (seedFx - baseX);
        ulong reached = 1UL << seedBit;
        // 6x6 窗口列掩码（避免行首/行尾跨行回绕）
        const ulong notCol0 = 0b111110_111110_111110_111110_111110_111110UL;
        const ulong notCol5 = 0b011111_011111_011111_011111_011111_011111UL;
        const ulong mask36 = (1UL << 36) - 1UL;
        for (int iter = 0; iter < 16; iter++)
        {
            ulong right = (reached & notCol5) << 1;
            ulong left = (reached & notCol0) >> 1;
            ulong up = (reached << 6) & mask36;
            ulong down = reached >> 6;
            ulong next = (reached | right | left | up | down) & freeMask;
            if (next == reached) break;
            reached = next;
        }

        // 若该格内含结构墙但精确点在空地上，放松该单格的 interior=3 以便 A* 从精确侧进出，同时严格封死墙另一侧的不可达出口
        bool relaxed = false;
        if ((flags[cellIdx] & 0x03) >= 3)
        {
            flags[cellIdx] = (byte)(flags[cellIdx] & 0xFC);
            relaxed = true;
        }

        // 北出口：要求边界两侧 (wy=4 与 wy=5) 存在连续 >= 2m 可达开口
        if (ly + 1 < _sizeCells)
        {
            int mask = 0;
            for (int wx = 0; wx < 6; wx++)
                if (((reached >> (4 * 6 + wx)) & 1UL) != 0 && ((reached >> (5 * 6 + wx)) & 1UL) != 0)
                    mask |= 1 << wx;
            if (!HasTwoWideOpeningInSeam(mask))
                flags[cellIdx] |= 0x04;
        }
        // 南出口：(wy=1 与 wy=0)
        if (ly > 0)
        {
            int mask = 0;
            for (int wx = 0; wx < 6; wx++)
                if (((reached >> (1 * 6 + wx)) & 1UL) != 0 && ((reached >> wx) & 1UL) != 0)
                    mask |= 1 << wx;
            if (!HasTwoWideOpeningInSeam(mask))
                flags[(ly - 1) * _sizeCells + lx] |= 0x04;
        }
        // 东出口：(wx=4 与 wx=5)
        if (lx + 1 < _sizeCells)
        {
            int mask = 0;
            for (int wy = 0; wy < 6; wy++)
                if (((reached >> (wy * 6 + 4)) & 1UL) != 0 && ((reached >> (wy * 6 + 5)) & 1UL) != 0)
                    mask |= 1 << wy;
            if (!HasTwoWideOpeningInSeam(mask))
                flags[cellIdx] |= 0x08;
        }
        // 西出口：(wx=1 与 wx=0)
        if (lx > 0)
        {
            int mask = 0;
            for (int wy = 0; wy < 6; wy++)
                if (((reached >> (wy * 6 + 1)) & 1UL) != 0 && ((reached >> (wy * 6 + 0)) & 1UL) != 0)
                    mask |= 1 << wy;
            if (!HasTwoWideOpeningInSeam(mask))
                flags[ly * _sizeCells + (lx - 1)] |= 0x08;
        }

        return relaxed;
    }

    /// <summary>
    /// 16-bit 位运算 4 连通分割检测：若结构性碰撞体把 4x4 格内的空地切成至少两片（每片 >= 2 格），
    /// 说明有一道直线或斜向围栏/墙体横贯该 4m 格，车辆无法穿过。
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool IsBisected4x4(int structMask, int structCount)
    {
        int freeMask = (~structMask) & 0xFFFF;
        if (freeMask == 0) return true;

        int comp = freeMask & -freeMask;
        for (int iter = 0; iter < 8; iter++)
        {
            int right = (comp & 0x7777) << 1;
            int left = (comp & 0xEEEE) >> 1;
            int up = (comp << 4) & 0xFFFF;
            int down = comp >> 4;
            int next = (comp | right | left | up | down) & freeMask;
            if (next == comp) break;
            comp = next;
        }

        int rem = freeMask & ~comp;
        if (rem == 0) return false;
        int minSide = structCount >= 4 ? 1 : 2;
        return BitOperations.PopCount((uint)comp) >= minSide && BitOperations.PopCount((uint)rem) >= minSide;
    }

    /// <summary>
    /// 在 6x6 局部 1m 掩码（行优先 bit = wy*6 + wx，对应 [fx0-1..fx0+4] x [fy0-1..fy0+4]）上执行零分配 BFS，
    /// 返回从精确 1m 局部坐标 (localX, localY) in [0..3] 出发无法不穿墙连通 >= 2m 通车口的 4 方向封禁掩码：
    /// bit0(0x01)=封北, bit1(0x02)=封南, bit2(0x04)=封东, bit3(0x08)=封西；若种子本身可通行则返回 true。
    /// </summary>
    public static bool ComputeSideSeals6x6(ulong freeMask, int localX, int localY, out byte blockedDirs)
    {
        blockedDirs = 0;
        int sx = localX + 1;
        int sy = localY + 1;
        int seedBit = -1;
        if (((freeMask >> (sy * 6 + sx)) & 1UL) != 0)
        {
            seedBit = sy * 6 + sx;
        }
        else
        {
            int bestD = int.MaxValue;
            for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++)
            {
                int tx = sx + dx;
                int ty = sy + dy;
                if (tx < 1 || tx > 4 || ty < 1 || ty > 4) continue;
                int bit = ty * 6 + tx;
                if (((freeMask >> bit) & 1UL) == 0) continue;
                int d = dx * dx + dy * dy;
                if (d < bestD) { bestD = d; seedBit = bit; }
            }
        }
        if (seedBit < 0) return false;

        ulong reached = 1UL << seedBit;
        const ulong notCol0 = 0b111110_111110_111110_111110_111110_111110UL;
        const ulong notCol5 = 0b011111_011111_011111_011111_011111_011111UL;
        const ulong mask36 = (1UL << 36) - 1UL;
        for (int iter = 0; iter < 16; iter++)
        {
            ulong right = (reached & notCol5) << 1;
            ulong left = (reached & notCol0) >> 1;
            ulong up = (reached << 6) & mask36;
            ulong down = reached >> 6;
            ulong next = (reached | right | left | up | down) & freeMask;
            if (next == reached) break;
            reached = next;
        }

        int nMask = 0, sMask = 0, eMask = 0, wMask = 0;
        for (int i = 0; i < 6; i++)
        {
            if (((reached >> (4 * 6 + i)) & 1UL) != 0 && ((reached >> (5 * 6 + i)) & 1UL) != 0) nMask |= 1 << i;
            if (((reached >> (1 * 6 + i)) & 1UL) != 0 && ((reached >> i) & 1UL) != 0) sMask |= 1 << i;
            if (((reached >> (i * 6 + 4)) & 1UL) != 0 && ((reached >> (i * 6 + 5)) & 1UL) != 0) eMask |= 1 << i;
            if (((reached >> (i * 6 + 1)) & 1UL) != 0 && ((reached >> (i * 6)) & 1UL) != 0) wMask |= 1 << i;
        }
        if (!HasTwoWideOpeningInSeam(nMask)) blockedDirs |= 0x01;
        if (!HasTwoWideOpeningInSeam(sMask)) blockedDirs |= 0x02;
        if (!HasTwoWideOpeningInSeam(eMask)) blockedDirs |= 0x04;
        if (!HasTwoWideOpeningInSeam(wMask)) blockedDirs |= 0x08;
        return true;
    }

    /// <summary>
    /// 检查 4x4 格的内部行（r=1,2）或内部列（c=1,2）是否被结构性墙体封死：
    /// 1. 单行/单列被 >=3 格结构障碍堵死且无 >=2m 连续开口（保留 3.2m 单层窄门洞）；
    /// 2. 连续两行（r=1 与 r=2）或连续两列（c=1 与 c=2）均含结构障碍且均无 >=3m 连续开口（封堵残骸与围栏夹成的 2m 深窄缝）。
    /// </summary>
    private bool HasInteriorPinchWithSeam(int fx0, int fy0, int structMask)
    {
        int r1Cnt = BitOperations.PopCount((uint)(structMask & 0x00F0));
        int r2Cnt = BitOperations.PopCount((uint)(structMask & 0x0F00));
        if (r1Cnt >= 3 && IsRowPinched(fx0, fy0 + 1)) return true;
        if (r2Cnt >= 3 && IsRowPinched(fx0, fy0 + 2)) return true;
        if (r1Cnt >= 1 && r2Cnt >= 1 && !HasThreeWideOpeningInSeam(GetRowClearMask(fx0, fy0 + 1)) &&
            !HasThreeWideOpeningInSeam(GetRowClearMask(fx0, fy0 + 2)))
            return true;

        int c1Cnt = BitOperations.PopCount((uint)(structMask & 0x2222));
        int c2Cnt = BitOperations.PopCount((uint)(structMask & 0x4444));
        if (c1Cnt >= 3 && IsColPinched(fx0 + 1, fy0)) return true;
        if (c2Cnt >= 3 && IsColPinched(fx0 + 2, fy0)) return true;
        if (c1Cnt >= 1 && c2Cnt >= 1 && !HasThreeWideOpeningInSeam(GetColClearMask(fx0 + 1, fy0)) &&
            !HasThreeWideOpeningInSeam(GetColClearMask(fx0 + 2, fy0)))
            return true;

        return false;
    }

    private bool IsLocalStructOrHard(int fx, int fy)
    {
        if ((uint)fx >= (uint)_fineSide || (uint)fy >= (uint)_fineSide) return false;
        return (_fine[fy * _fineSide + fx] & (BitStruct | BitHard)) != 0;
    }

    /// <summary>
    /// 检测护栏/围栏缺口正中被硬质路桩、树干等非结构硬障碍堵死（导致连续 2m 通道消失）的情形：
    /// 严格要求缺口两侧均有结构性墙体/护栏夹持（左+右 或 下+上），避免误封路边单侧围栏旁的行道树/路灯。
    /// </summary>
    private bool HasPluggedFenceGap(int fx0, int fy0, int plugMask)
    {
        int r1Cnt = BitOperations.PopCount((uint)(plugMask & 0x00F0));
        int r2Cnt = BitOperations.PopCount((uint)(plugMask & 0x0F00));
        if (r1Cnt >= 1 || r2Cnt >= 1)
        {
            bool hasLeftStruct = IsLocalStruct(fx0 - 1, fy0 + 1) || IsLocalStruct(fx0 - 1, fy0 + 2) ||
                                 IsLocalStruct(fx0, fy0 + 1) || IsLocalStruct(fx0, fy0 + 2);
            bool hasRightStruct = IsLocalStruct(fx0 + 3, fy0 + 1) || IsLocalStruct(fx0 + 3, fy0 + 2) ||
                                  IsLocalStruct(fx0 + 4, fy0 + 1) || IsLocalStruct(fx0 + 4, fy0 + 2);
            if (hasLeftStruct && hasRightStruct)
            {
                int r1Clear = GetRowPlugClearMask(fx0, fy0 + 1);
                int r2Clear = GetRowPlugClearMask(fx0, fy0 + 2);
                if (!HasTwoWideOpeningInSeam(r1Clear & r2Clear)) return true;
            }
        }

        int c1Cnt = BitOperations.PopCount((uint)(plugMask & 0x2222));
        int c2Cnt = BitOperations.PopCount((uint)(plugMask & 0x4444));
        if (c1Cnt >= 1 || c2Cnt >= 1)
        {
            bool hasBotStruct = IsLocalStruct(fx0 + 1, fy0 - 1) || IsLocalStruct(fx0 + 2, fy0 - 1) ||
                                IsLocalStruct(fx0 + 1, fy0) || IsLocalStruct(fx0 + 2, fy0);
            bool hasTopStruct = IsLocalStruct(fx0 + 1, fy0 + 3) || IsLocalStruct(fx0 + 2, fy0 + 3) ||
                                IsLocalStruct(fx0 + 1, fy0 + 4) || IsLocalStruct(fx0 + 2, fy0 + 4);
            if (hasBotStruct && hasTopStruct)
            {
                int c1Clear = GetColPlugClearMask(fx0 + 1, fy0);
                int c2Clear = GetColPlugClearMask(fx0 + 2, fy0);
                if (!HasTwoWideOpeningInSeam(c1Clear & c2Clear)) return true;
            }
        }
        return false;
    }

    private int GetRowPlugClearMask(int fx0, int fy)
    {
        int clearMask = 0;
        for (int c = -1; c <= 4; c++)
            if (!IsLocalStructOrHard(fx0 + c, fy))
                clearMask |= 1 << (c + 1);
        return clearMask;
    }

    private int GetColPlugClearMask(int fx, int fy0)
    {
        int clearMask = 0;
        for (int r = -1; r <= 4; r++)
            if (!IsLocalStructOrHard(fx, fy0 + r))
                clearMask |= 1 << (r + 1);
        return clearMask;
    }

    private int GetRowClearMask(int fx0, int fy)
    {
        int clearMask = 0;
        for (int c = -1; c <= 4; c++)
            if (!IsLocalStruct(fx0 + c, fy))
                clearMask |= 1 << (c + 1);
        return clearMask;
    }

    private int GetColClearMask(int fx, int fy0)
    {
        int clearMask = 0;
        for (int r = -1; r <= 4; r++)
            if (!IsLocalStruct(fx, fy0 + r))
                clearMask |= 1 << (r + 1);
        return clearMask;
    }

    private bool IsRowPinched(int fx0, int fy) => !HasTwoWideOpeningInSeam(GetRowClearMask(fx0, fy));

    private bool IsColPinched(int fx, int fy0) => !HasTwoWideOpeningInSeam(GetColClearMask(fx, fy0));

    /// <summary>
    /// 6-bit 接缝净空掩码（bit0=c-1, bit1..4=c0..3, bit5=c+4）：
    /// 只要本格边界 c0..3 内存在任意一对相邻净空格（含跨格边界的 (c-1,c0) 或 (c3,c+4)），即存在 >= 2m 的通车门洞。
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool HasTwoWideOpeningInSeam(int seamClearMask)
    {
        int pairs = seamClearMask & (seamClearMask >> 1);
        // 合法的相邻对起点：0 (c-1,c0), 1 (c0,c1), 2 (c1,c2), 3 (c2,c3), 4 (c3,c4) -> bits 0..4 (0x1F)
        return (pairs & 0x1F) != 0;
    }

    /// <summary>
    /// 6-bit 接缝净空掩码中是否存在覆盖本格的连续 3m 净空口（用于区分 3.2m 单层门洞与 >=2m 深的 2m 夹缝陷阱）。
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool HasThreeWideOpeningInSeam(int seamClearMask)
    {
        int triples = seamClearMask & (seamClearMask >> 1) & (seamClearMask >> 2);
        return (triples & 0x0F) != 0;
    }
}
