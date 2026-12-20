using System;
using System.Collections.Generic;
using System.Diagnostics;
using HarmonyLib;
using UnityEngine;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot
{
    /// <summary>
    /// 实时物理障碍快照扫描器：
    /// 1. 仅挂钩零参数 void VehicleAutopilot.StartPlan()，避开带 CancellationToken 结构体的 ABI 风险；
    /// 2. 复用 UnityAutopilotBridge 的单次宽域 Physics2D.OverlapBox + 原生 IntPtr 碰撞体缓存，
    ///    经统一 1m->4m 精确光栅化降采样器（LiveGridDownsampler）生成车周 ±72m 障碍图，彻底消除多点探针性能开销与斜向围栏盲区；
    /// 3. 维护跨规划持久化的世界 4m 格障碍记忆与车辆当前驶向快照，杜绝中途掉头绕回与黑车刷路程。
    /// </summary>
    internal sealed class LivePhysicsMap : ILiveObstacleView
    {
        private const float CellSizeM = 4.0f;
        private readonly float _originX;
        private readonly float _originY;
        private readonly int _minGX;
        private readonly int _minGY;
        private readonly int _sizeX;
        private readonly int _sizeY;
        private readonly byte[] _flags;       // bits 0..1 内部占格 (0空/1软边/2软中/3硬墙), bit2=北边界墙(0x04), bit3=东边界墙(0x08)
        private readonly float[] _localHardM; // 当前窗口局部 Chamfer 净空距离（米）

        // 窗口之外的历史持久化记忆（仅存窗口外已探明的硬/软障碍与边界墙）
        private readonly HashSet<long> _memoryHard;
        private readonly Dictionary<long, byte> _memorySoft;
        private readonly Dictionary<long, byte> _memoryEdges;

        internal Vector2 ScanCenter { get; }
        internal Vector2 VehicleForward { get; }
        internal bool WasActivelyDriving { get; }
        internal long TimestampTicks { get; }
        internal int HardBlockedCount { get; }
        internal int SoftObstacleCount { get; }
        internal int RememberedHardCount => _memoryHard != null ? _memoryHard.Count : 0;
        internal float ScanMilliseconds { get; }

        int ILiveObstacleView.HardBlockedCount => HardBlockedCount;
        bool ILiveObstacleView.WasActivelyDriving => WasActivelyDriving;
        Vec2 ILiveObstacleView.VehicleForward => new Vec2(VehicleForward.x, VehicleForward.y);

        internal LivePhysicsMap(
            Vector2 scanCenter,
            Vector2 vehicleForward,
            bool wasActivelyDriving,
            long timestampTicks,
            float originX,
            float originY,
            int minGX,
            int minGY,
            int sizeX,
            int sizeY,
            byte[] flags,
            float[] localHardM,
            HashSet<long> memoryHard,
            Dictionary<long, byte> memorySoft,
            Dictionary<long, byte> memoryEdges,
            int hardCount,
            int softCount,
            float scanMs)
        {
            ScanCenter = scanCenter;
            VehicleForward = vehicleForward;
            WasActivelyDriving = wasActivelyDriving;
            TimestampTicks = timestampTicks;
            _originX = originX;
            _originY = originY;
            _minGX = minGX;
            _minGY = minGY;
            _sizeX = sizeX;
            _sizeY = sizeY;
            _flags = flags;
            _localHardM = localHardM;
            _memoryHard = memoryHard;
            _memorySoft = memorySoft;
            _memoryEdges = memoryEdges;
            HardBlockedCount = hardCount;
            SoftObstacleCount = softCount;
            ScanMilliseconds = scanMs;
        }

        internal static long PackCellKey(int gx, int gy) => ((long)gx << 32) | (uint)gy;

        private bool TryWorldToLocal(float wx, float wy, out int lx, out int ly)
        {
            lx = (int)Math.Floor((wx - _originX) / CellSizeM);
            ly = (int)Math.Floor((wy - _originY) / CellSizeM);
            return (uint)lx < (uint)_sizeX && (uint)ly < (uint)_sizeY;
        }

        public bool IsHardBlockedWorld(float wx, float wy)
        {
            if (TryWorldToLocal(wx, wy, out int lx, out int ly))
                return (_flags[ly * _sizeX + lx] & 0x03) >= 3;

            if (_memoryHard != null && _memoryHard.Count > 0)
            {
                int gx = (int)Math.Floor(wx / CellSizeM);
                int gy = (int)Math.Floor(wy / CellSizeM);
                return _memoryHard.Contains(PackCellKey(gx, gy));
            }
            return false;
        }

        private byte GetEdgeBitsCell(int gx, int gy)
        {
            int lx = gx - _minGX;
            int ly = gy - _minGY;
            if ((uint)lx < (uint)_sizeX && (uint)ly < (uint)_sizeY)
                return (byte)(_flags[ly * _sizeX + lx] & 0x0C);
            if (_memoryEdges != null && _memoryEdges.TryGetValue(PackCellKey(gx, gy), out byte eb))
                return eb;
            return 0;
        }

        private bool IsCardinalEdgeBlocked(int gx, int gy, int dx, int dy)
        {
            if (dx > 0) return (GetEdgeBitsCell(gx, gy) & 0x08) != 0;
            if (dx < 0) return (GetEdgeBitsCell(gx - 1, gy) & 0x08) != 0;
            if (dy > 0) return (GetEdgeBitsCell(gx, gy) & 0x04) != 0;
            if (dy < 0) return (GetEdgeBitsCell(gx, gy - 1) & 0x04) != 0;
            return false;
        }

        public bool IsEdgeBlockedWorld(float fromWX, float fromWY, int dx, int dy)
        {
            int gx = (int)MathF.Floor(fromWX / CellSizeM);
            int gy = (int)MathF.Floor(fromWY / CellSizeM);
            if (dx == 0 || dy == 0)
                return IsCardinalEdgeBlocked(gx, gy, dx, dy);
            return IsCardinalEdgeBlocked(gx, gy, dx, 0) ||
                   IsCardinalEdgeBlocked(gx, gy, 0, dy) ||
                   IsCardinalEdgeBlocked(gx + dx, gy, 0, dy) ||
                   IsCardinalEdgeBlocked(gx, gy + dy, dx, 0);
        }

        public byte GetSoftDensityWorld(float wx, float wy)
        {
            if (TryWorldToLocal(wx, wy, out int lx, out int ly))
            {
                byte f = (byte)(_flags[ly * _sizeX + lx] & 0x03);
                if (f == 2) return 3;
                if (f == 1) return 1;
                return 0;
            }

            if (_memorySoft != null && _memorySoft.Count > 0)
            {
                int gx = (int)Math.Floor(wx / CellSizeM);
                int gy = (int)Math.Floor(wy / CellSizeM);
                if (_memorySoft.TryGetValue(PackCellKey(gx, gy), out byte d))
                    return d;
            }
            return 0;
        }

        public float GetLocalHardDistWorld(float wx, float wy, float fallback)
        {
            if (TryWorldToLocal(wx, wy, out int lx, out int ly))
            {
                float d = _localHardM[ly * _sizeX + lx];
                return d < fallback ? d : fallback;
            }

            if (_memoryHard != null && _memoryHard.Count > 0)
            {
                int gx = (int)Math.Floor(wx / CellSizeM);
                int gy = (int)Math.Floor(wy / CellSizeM);
                if (_memoryHard.Contains(PackCellKey(gx, gy)))
                    return 0f;
            }
            return fallback;
        }

        public void BakeToGrid(
            GlobalPlanGrid grid,
            int gen,
            int[] liveGen,
            byte[] liveFlags,
            byte[] liveSoft,
            float[] liveHardDist)
        {
            int w = grid.Width;
            int h = grid.Height;
            int baseGx = grid.BaseGx;
            int baseGy = grid.BaseGy;

            for (int ly = 0; ly < _sizeY; ly++)
            {
                int gy = (_minGY + ly) - baseGy;
                if ((uint)gy >= (uint)h) continue;
                int localRow = ly * _sizeX;
                int gridRow = gy * w;
                for (int lx = 0; lx < _sizeX; lx++)
                {
                    int gx = (_minGX + lx) - baseGx;
                    if ((uint)gx >= (uint)w) continue;

                    int lIdx = localRow + lx;
                    byte raw = _flags[lIdx];
                    byte interior = (byte)(raw & 0x03);
                    byte lf = (byte)(raw & 0xFC); // 0x04 北边界 | 0x08 东边界 | 0x10 实时已核验 | 0x20 东北桥 | 0x40 西北桥 | 0x80 含不可撞碎硬结构
                    if (interior >= 3) lf |= 0x01;

                    int gIdx = gridRow + gx;
                    liveGen[gIdx] = gen;
                    liveFlags[gIdx] = lf;
                    liveSoft[gIdx] = interior == 2 ? (byte)3 : interior == 1 ? (byte)1 : (byte)0;
                    liveHardDist[gIdx] = _localHardM[lIdx];
                }
            }

            if (_memoryHard != null)
            {
                foreach (long key in _memoryHard)
                {
                    int gx = (int)(key >> 32) - baseGx;
                    int gy = (int)key - baseGy;
                    if ((uint)gx >= (uint)w || (uint)gy >= (uint)h) continue;
                    int gIdx = gy * w + gx;
                    if (liveGen[gIdx] != gen)
                    {
                        liveGen[gIdx] = gen;
                        liveFlags[gIdx] = 0x81;
                        liveSoft[gIdx] = 0;
                        liveHardDist[gIdx] = 0f;
                    }
                }
            }

            if (_memorySoft != null)
            {
                foreach (var kv in _memorySoft)
                {
                    int gx = (int)(kv.Key >> 32) - baseGx;
                    int gy = (int)kv.Key - baseGy;
                    if ((uint)gx >= (uint)w || (uint)gy >= (uint)h) continue;
                    int gIdx = gy * w + gx;
                    if (liveGen[gIdx] != gen)
                    {
                        liveGen[gIdx] = gen;
                        liveFlags[gIdx] = 0;
                        liveSoft[gIdx] = kv.Value;
                        liveHardDist[gIdx] = float.PositiveInfinity;
                    }
                    else
                    {
                        liveSoft[gIdx] = kv.Value;
                    }
                }
            }

            if (_memoryEdges != null)
            {
                foreach (var kv in _memoryEdges)
                {
                    int gx = (int)(kv.Key >> 32) - baseGx;
                    int gy = (int)kv.Key - baseGy;
                    if ((uint)gx >= (uint)w || (uint)gy >= (uint)h) continue;
                    int gIdx = gy * w + gx;
                    if (liveGen[gIdx] != gen)
                    {
                        liveGen[gIdx] = gen;
                        liveFlags[gIdx] = (byte)((kv.Value & 0x0C) | 0x80);
                        liveSoft[gIdx] = 0;
                        liveHardDist[gIdx] = float.PositiveInfinity;
                    }
                    else
                    {
                        liveFlags[gIdx] |= (byte)((kv.Value & 0x0C) | 0x80);
                    }
                }
            }
        }
    }

    internal static class LivePhysicsScanner
    {
        private const float CellSizeM = 4.0f;
        private const float DiagSizeM = 5.656854f;
        private const float LocalMaxDistM = 20.0f;
        private const int MaxPersistentEntries = 20000;

        private static readonly object MapLock = new object();
        private static LivePhysicsMap s_latestMap;
        private static float s_lastVehicleTopSpeed;
        private static long s_lastTopSpeedTicks;
        private static readonly Dictionary<long, byte> s_persistentCells = new Dictionary<long, byte>(2048);

        // 仅主线程复用的 1m->4m 精确降采样缓冲与更新列表（零热路径 GC 分配）
        private static readonly LiveGridDownsampler s_downsampler = new LiveGridDownsampler();
        private static readonly List<KeyValuePair<long, byte>> s_updates = new List<KeyValuePair<long, byte>>(1500);

        internal static void ClearPersistentMemory()
        {
            lock (MapLock)
            {
                s_persistentCells.Clear();
                s_latestMap = null;
                s_lastVehicleTopSpeed = 0f;
                s_lastTopSpeedTicks = 0;
            }
            s_updates.Clear();
        }

        internal static void InvalidateLatestMap()
        {
            lock (MapLock)
            {
                s_latestMap = null;
            }
        }

        internal static void PublishVehicleTopSpeed(float topSpeed)
        {
            if (topSpeed <= 2f || float.IsNaN(topSpeed) || float.IsInfinity(topSpeed)) return;
            lock (MapLock)
            {
                s_lastVehicleTopSpeed = topSpeed;
                s_lastTopSpeedTicks = Stopwatch.GetTimestamp();
            }
        }

        internal static float TryGetLastVehicleTopSpeed()
        {
            lock (MapLock)
            {
                if (s_lastVehicleTopSpeed <= 2f || s_lastTopSpeedTicks == 0) return 0f;
                double ageSec = (Stopwatch.GetTimestamp() - s_lastTopSpeedTicks) / (double)Stopwatch.Frequency;
                return ageSec <= 30.0 ? s_lastVehicleTopSpeed : 0f;
            }
        }

        internal static void PublishLatest(LivePhysicsMap map)
        {
            if (map == null) return;
            lock (MapLock)
            {
                s_latestMap = map;
            }
        }

        internal static LivePhysicsMap TryGetForStart(Vector2 startWorld)
        {
            LivePhysicsMap map;
            lock (MapLock)
            {
                map = s_latestMap;
            }
            if (map == null) return null;

            double ageSec = (Stopwatch.GetTimestamp() - map.TimestampTicks) / (double)Stopwatch.Frequency;
            if (ageSec > 15.0) return null;
            if ((startWorld - map.ScanCenter).sqrMagnitude > 36.0f * 36.0f) return null;

            return map;
        }

        /// <summary>
        /// 仅允许在 Unity 主线程调用：通过单次宽域 Physics2D.OverlapBox 读取车周真实碰撞体并经 1m->4m 降采样器生成精确障碍图。
        /// </summary>
        internal static LivePhysicsMap ScanAroundVehicle(
            Vector2 startWorld,
            Vector2 goalWorld,
            bool hasGoal,
            Vector2 vehicleForward,
            bool wasActivelyDriving,
            Rigidbody2D selfRb)
        {
            var sw = Stopwatch.StartNew();
            var mapCtrl = MapController.instance;
            if (mapCtrl == null) return null;

            lock (MapLock)
            {
                if (s_latestMap != null &&
                    (startWorld - s_latestMap.ScanCenter).sqrMagnitude <= 4.0f &&
                    (Stopwatch.GetTimestamp() - s_latestMap.TimestampTicks) / (double)Stopwatch.Frequency <= 0.8)
                {
                    return s_latestMap;
                }
            }

            int radiusCells = Plugin.LivePhysicsScanRadiusCells != null
                ? Math.Clamp(Plugin.LivePhysicsScanRadiusCells.Value, 8, 24)
                : 18;

            int baseGX = (int)Math.Floor(startWorld.x / CellSizeM);
            int baseGY = (int)Math.Floor(startWorld.y / CellSizeM);
            int minGX = baseGX - radiusCells;
            int minGY = baseGY - radiusCells;
            float originX = minGX * CellSizeM;
            float originY = minGY * CellSizeM;
            int size = radiusCells * 2 + 1;

            byte[] flags = new byte[size * size];
            float[] localHard = new float[size * size];
            for (int i = 0; i < localHard.Length; i++)
                localHard[i] = LocalMaxDistM;

            // 单次宽域 OverlapBox + 原生 IntPtr 碰撞体缓存光栅化到 1m 精网格
            s_downsampler.BeginWindow(minGX, minGY, size);
            float winSpan = size * CellSizeM;
            Vector2 winCenter = new Vector2(originX + winSpan * 0.5f, originY + winSpan * 0.5f);
            UnityAutopilotBridge.PopulateLiveDownsampler(s_downsampler, winCenter, winSpan + 4f, selfRb);

            int hardCount = 0;
            int softCount = 0;
            s_updates.Clear();

            for (int ly = 0; ly < size; ly++)
            {
                int gy = minGY + ly;
                float cy = originY + (ly + 0.5f) * CellSizeM;
                int rowOff = ly * size;
                for (int lx = 0; lx < size; lx++)
                {
                    int gx = minGX + lx;
                    float cx = originX + (lx + 0.5f) * CellSizeM;
                    Vector2 center = new Vector2(cx, cy);

                    if (!mapCtrl.IsChunkReadyForPhysics(center))
                        continue;

                    byte cellFlag = s_downsampler.ClassifyCell4m(lx, ly, out bool isStaticHard);
                    int localIdx = rowOff + lx;
                    flags[localIdx] = (byte)(cellFlag | 0x10);
                    s_updates.Add(new KeyValuePair<long, byte>(LivePhysicsMap.PackCellKey(gx, gy), isStaticHard ? (byte)(cellFlag & 0x0F) : (byte)0));
                }
            }

            s_downsampler.PopulateDiagBridgeBits(flags);

            // 仅对精确车位单格与（空地上的）终点单格做 1m 精细侧向封墙放松，绝不粗暴擦除车旁 2.5m 邻格的公路护栏
            s_downsampler.RelaxCellAndSealUnreachableExits(startWorld.x, startWorld.y, flags, allowRelaxIfInWall: true);
            if (hasGoal)
                s_downsampler.RelaxCellAndSealUnreachableExits(goalWorld.x, goalWorld.y, flags, allowRelaxIfInWall: false);

            for (int localIdx = 0; localIdx < flags.Length; localIdx++)
            {
                byte interior = (byte)(flags[localIdx] & 0x03);
                if (interior >= 3)
                {
                    localHard[localIdx] = 0f;
                    hardCount++;
                }
                else if (interior >= 1)
                {
                    softCount++;
                }
            }

            if (hardCount > 0)
                RunLocalChamfer(size, size, localHard);

            HashSet<long> memHard = null;
            Dictionary<long, byte> memSoft = null;
            Dictionary<long, byte> memEdges = null;
            int maxGX = minGX + size - 1;
            int maxGY = minGY + size - 1;

            lock (MapLock)
            {
                if (s_persistentCells.Count > MaxPersistentEntries)
                    s_persistentCells.Clear();

                for (int i = 0; i < s_updates.Count; i++)
                {
                    var kv = s_updates[i];
                    if (kv.Value == 0)
                        s_persistentCells.Remove(kv.Key);
                    else
                        s_persistentCells[kv.Key] = kv.Value;
                }

                if (s_persistentCells.Count > 0)
                {
                    foreach (var kv in s_persistentCells)
                    {
                        int gx = (int)(kv.Key >> 32);
                        int gy = (int)(uint)(kv.Key & 0xFFFFFFFFL);
                        if (gx >= minGX && gx <= maxGX && gy >= minGY && gy <= maxGY)
                            continue;

                        byte interior = (byte)(kv.Value & 0x03);
                        byte edge = (byte)(kv.Value & 0x0C);
                        if (interior >= 3)
                        {
                            memHard ??= new HashSet<long>();
                            memHard.Add(kv.Key);
                        }
                        else if (interior >= 1)
                        {
                            memSoft ??= new Dictionary<long, byte>();
                            memSoft[kv.Key] = interior == 2 ? (byte)3 : (byte)1;
                        }
                        if (edge != 0)
                        {
                            memEdges ??= new Dictionary<long, byte>();
                            memEdges[kv.Key] = edge;
                        }
                    }
                }
            }

            sw.Stop();
            float ms = (float)sw.Elapsed.TotalMilliseconds;
            if (Plugin.VerboseLog != null && Plugin.VerboseLog.Value)
                Plugin.LogVerbose(
                    $"[LiveScan] window={size}x{size} ({radiusCells * 4}m), liveHard={hardCount}, liveSoft={softCount}, " +
                    $"memHard={memHard?.Count ?? 0}, driving={wasActivelyDriving}, time={ms:0.0}ms.");

            return new LivePhysicsMap(
                startWorld,
                vehicleForward,
                wasActivelyDriving,
                Stopwatch.GetTimestamp(),
                originX,
                originY,
                minGX,
                minGY,
                size,
                size,
                flags,
                localHard,
                memHard,
                memSoft,
                memEdges,
                hardCount,
                softCount,
                ms);
        }

        private static void RunLocalChamfer(int w, int h, float[] d)
        {
            for (int y = 0; y < h; y++)
            {
                int row = y * w;
                int prev = row - w;
                for (int x = 0; x < w; x++)
                {
                    int i = row + x;
                    float best = d[i];
                    if (best <= 0f) continue;
                    if (x > 0) best = Math.Min(best, d[i - 1] + CellSizeM);
                    if (y > 0)
                    {
                        best = Math.Min(best, d[prev + x] + CellSizeM);
                        if (x > 0) best = Math.Min(best, d[prev + x - 1] + DiagSizeM);
                        if (x + 1 < w) best = Math.Min(best, d[prev + x + 1] + DiagSizeM);
                    }
                    d[i] = best;
                }
            }

            for (int y = h - 1; y >= 0; y--)
            {
                int row = y * w;
                int next = row + w;
                for (int x = w - 1; x >= 0; x--)
                {
                    int i = row + x;
                    float best = d[i];
                    if (best <= 0f) continue;
                    if (x + 1 < w) best = Math.Min(best, d[i + 1] + CellSizeM);
                    if (y + 1 < h)
                    {
                        best = Math.Min(best, d[next + x] + CellSizeM);
                        if (x + 1 < w) best = Math.Min(best, d[next + x + 1] + DiagSizeM);
                        if (x > 0) best = Math.Min(best, d[next + x - 1] + DiagSizeM);
                    }
                    d[i] = best;
                }
            }
        }
    }

    /// <summary>
    /// 在主线程零参数 void VehicleAutopilot.StartPlan() 入口直接执行车周实时物理障碍扫描，
    /// 彻底避免挂钩带 CancellationToken 结构体的 PlanAsync/TakeSnapshot，消除 IL2CPP 参数错位风险。
    /// </summary>
    [HarmonyPatch(typeof(VehicleAutopilot), nameof(VehicleAutopilot.StartPlan))]
    internal static class Patch_VehicleAutopilot_StartPlan_LiveCapture
    {
        [HarmonyPrefix]
        private static void Prefix(VehicleAutopilot __instance)
        {
            if (__instance == null) return;
            ModCompat.EnsureDeconflictedOnce();
            if (Plugin.EnableGlobalOptimalPlanner == null || !Plugin.EnableGlobalOptimalPlanner.Value) return;

            try
            {
                var veh = __instance.vehicle;
                if (veh != null)
                {
                    float topSpeed = UnityAutopilotBridge.ResolveVehicleTopSpeed(veh, __instance);
                    LivePhysicsScanner.PublishVehicleTopSpeed(topSpeed);
                }

                WorldKnowledgeCache.EnsureInitialized();

                if (Plugin.EnableLivePhysicsScan == null || !Plugin.EnableLivePhysicsScan.Value) return;

                var handler = veh?.vehicleCollisionHandler;
                if (handler == null) return;

                Vector3 p3 = handler.transform.position;
                Vector2 startPos = new Vector2(p3.x, p3.y);

                Vector3 right3 = handler.transform.right;
                Vector2 vehFwd = new Vector2(right3.x, right3.y);
                if (vehFwd.sqrMagnitude > 1e-4f) vehFwd.Normalize();
                else vehFwd = Vector2.zero;

                bool hasGoal = UnityAutopilotBridge.TryGetDestination(__instance, out Vector2 goalPos);
                UnityAutopilotBridge.NotifyStartPlanFromVanilla(__instance, hasGoal, goalPos, startPos);
                bool activelyDriving =
                    (__instance.CurrentState == VehicleAutopilot.State.Driving ||
                     (hasGoal && UnityAutopilotBridge.HasActiveRouteForGoal(goalPos))) &&
                    Mathf.Abs(veh.speedFloat) > 1.0f &&
                    vehFwd.sqrMagnitude > 0.5f;

                UnityAutopilotBridge.SyncTowedTrailerRigidbodies(veh);
                var liveMap = LivePhysicsScanner.ScanAroundVehicle(startPos, goalPos, hasGoal, vehFwd, activelyDriving, veh.m_rigidbody);
                if (liveMap != null)
                    LivePhysicsScanner.PublishLatest(liveMap);
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("start_plan_live_scan", ex);
            }
        }

        [HarmonyPostfix]
        private static void Postfix(VehicleAutopilot __instance)
        {
            if (__instance == null) return;
            if (Plugin.VerboseLog != null && Plugin.VerboseLog.Value)
            {
                bool hasTask = __instance.planTask != null;
                Plugin.LogVerbose($"[StartPlan] state={__instance.CurrentState}, hasTask={hasTask}, nextRetry={__instance.nextPlanRetryTime:0.0}");
            }
        }
    }
}
