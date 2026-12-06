using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Threading;
using System.Threading.Tasks;
using HarmonyLib;
using UnityEngine;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot
{
    /// <summary>
    /// 联机安全的全图静态障碍与路网知识缓存 Unity 适配层：
    /// 1. 在单机、联机房主与非房主客户端模式下，统一在主线程接入已加载区块（StampChunk / currentChunkList）与全图预设公路事故残骸；
    /// 2. 仅在非联机客户端（Offline / Host）模式下，后台只读调用纯 C# WorldChunkDecoder 扫描本机存档 .chunk 文件；
    /// 3. 所有跨线程读取均通过不可变 WorldKnowledgeSnapshot 完成，后台线程严禁接触任何 Unity / IL2CPP 对象。
    /// </summary>
    internal static class WorldKnowledgeCache
    {
        private static readonly object CacheLock = new object();
        private static readonly Dictionary<long, WorldCellInfo> Cells = new Dictionary<long, WorldCellInfo>(8192);
        private static readonly Dictionary<long, Dictionary<long, WorldCellInfo>> ChunkLayers = new Dictionary<long, Dictionary<long, WorldCellInfo>>(512);
        private static readonly Dictionary<long, WorldCellInfo> FacilityCells = new Dictionary<long, WorldCellInfo>(4096);
        private static readonly HashSet<long> AccidentCells = new HashSet<long>(512);
        private static readonly HashSet<long> ExploredChunks = new HashSet<long>(256);
        private static readonly HashSet<long> IngestedLiveChunks = new HashSet<long>(256);
        private static readonly Dictionary<long, long> IngestedLiveChunkSigs = new Dictionary<long, long>(256);
        private static readonly HashSet<long> AccidentChunksChecked = new HashSet<long>(256);
        private static Dictionary<int, TerrainAttrSpec> s_attrMap;
        private static WorldKnowledgeSnapshot s_snapshot;

        private static string s_currentMapId;
        private static int s_sessionGen;
        private static long s_geometryRevision;
        private static bool s_isSecondIsland;
        private static bool s_secondIslandFacilitiesStamped;
        private static bool s_lastFacilityGateOpen;
        private static int s_facilityGateGen;
        private static bool s_accidentPlansIngested;
        private static bool s_diskScanStarted;
        private static Task s_diskScanTask;
        private static int s_snapshotDirty;

        internal static long CurrentRevision => Interlocked.Read(ref s_geometryRevision);

        internal static void Invalidate()
        {
            lock (CacheLock)
            {
                s_sessionGen++;
                Interlocked.Increment(ref s_geometryRevision);
                Cells.Clear();
                ChunkLayers.Clear();
                FacilityCells.Clear();
                AccidentCells.Clear();
                ExploredChunks.Clear();
                IngestedLiveChunks.Clear();
                IngestedLiveChunkSigs.Clear();
                AccidentChunksChecked.Clear();
                s_snapshot = null;
                s_currentMapId = null;
                s_isSecondIsland = false;
                s_secondIslandFacilitiesStamped = false;
                s_lastFacilityGateOpen = false;
                s_facilityGateGen++;
                s_accidentPlansIngested = false;
                s_diskScanStarted = false;
                s_diskScanTask = null;
            }
        }

        /// <summary>
        /// 仅在后台寻路线程调用：等待首次进入存档触发的磁盘区块扫描完成（通常约 200–450ms），
        /// 避免全图知识尚未索引完毕时首条路线误走被残骸/护栏封死的高速路段。
        /// </summary>
        internal static void WaitForInitialDiskScan(int maxWaitMs, Func<bool> isCancelled)
        {
            if (Plugin.EnableWorldKnowledgeCache != null && !Plugin.EnableWorldKnowledgeCache.Value)
                return;

            Task task;
            lock (CacheLock)
            {
                task = s_diskScanTask;
            }
            if (task == null || task.IsCompleted) return;

            var sw = Stopwatch.StartNew();
            while (!task.IsCompleted && sw.ElapsedMilliseconds < maxWaitMs)
            {
                if (isCancelled != null && isCancelled())
                    return;
                try
                {
                    if (task.Wait(20))
                        return;
                }
                catch
                {
                    return;
                }
            }
        }

        internal static WorldKnowledgeSnapshot TryGetSnapshot()
        {
            if (Plugin.EnableWorldKnowledgeCache != null && !Plugin.EnableWorldKnowledgeCache.Value)
                return null;

            lock (CacheLock)
            {
                if (s_snapshotDirty != 0 || s_snapshot == null)
                {
                    long rev = Interlocked.Read(ref s_geometryRevision);
                    s_snapshot = (Cells.Count == 0 && ExploredChunks.Count == 0)
                        ? null
                        : new WorldKnowledgeSnapshot(
                            new Dictionary<long, WorldCellInfo>(Cells),
                            ExploredChunks.Count > 0 ? new HashSet<long>(ExploredChunks) : null,
                            rev);
                    Interlocked.Exchange(ref s_snapshotDirty, 0);
                }
                return s_snapshot;
            }
        }

        internal static void OnChunkStamped(ChunkData chunkData)
        {
            if (chunkData == null) return;
            if (Plugin.EnableWorldKnowledgeCache != null && !Plugin.EnableWorldKnowledgeCache.Value) return;

            try
            {
                var gc = GameController.instance;
                EnsureAttrMapOnMainThread(gc);
                IngestLiveChunkData(chunkData, gc);
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("wk_stamp_chunk", ex);
            }
        }

        internal static void EnsureInitialized()
        {
            if (Plugin.EnableWorldKnowledgeCache != null && !Plugin.EnableWorldKnowledgeCache.Value)
                return;

            try
            {
                var mapCtrl = MapController.instance;
                var gc = GameController.instance;
                if (mapCtrl == null || gc == null) return;

                var mapData = mapCtrl.mapData;
                string mapId = mapData != null ? mapData.mapId : null;
                if (!string.IsNullOrEmpty(mapId) && !string.Equals(s_currentMapId, mapId, StringComparison.Ordinal))
                {
                    Invalidate();
                    lock (CacheLock)
                    {
                        s_currentMapId = mapId;
                    }
                }

                bool isSecondIsland = SafeIsSecondIslandMap(mapData);
                bool gateOpen = isSecondIsland && SafeGetSecondIslandGateOpened();
                bool shouldStampFacilities = false;
                bool gateFlippedMidSession = false;
                int curSessionGen;
                int curGateGen;
                lock (CacheLock)
                {
                    curSessionGen = s_sessionGen;
                    s_isSecondIsland = isSecondIsland;
                    if (isSecondIsland && (!s_secondIslandFacilitiesStamped || s_lastFacilityGateOpen != gateOpen))
                    {
                        gateFlippedMidSession = s_secondIslandFacilitiesStamped && s_lastFacilityGateOpen != gateOpen;
                        s_secondIslandFacilitiesStamped = true;
                        s_lastFacilityGateOpen = gateOpen;
                        s_facilityGateGen++;
                        shouldStampFacilities = true;
                    }
                    curGateGen = s_facilityGateGen;
                }

                if (shouldStampFacilities)
                    StampSecondIslandFacilitiesOnMainThread(mapData, gateOpen);

                EnsureAttrMapOnMainThread(gc);

                // Layer 1：单机、房主与非房主联机客户端统一摄入已激活区块与全图预设事故点
                bool area61LoadedLive = false;
                var liveChunks = mapCtrl.currentChunkList;
                if (liveChunks != null)
                {
                    int n = liveChunks.Count;
                    for (int i = 0; i < n; i++)
                    {
                        var bc = liveChunks[i];
                        if (bc != null && bc.chunkData != null)
                        {
                            if (bc.chunkData.coordinateX == 9 && bc.chunkData.coordinateY == 1)
                                area61LoadedLive = true;
                            IngestLiveChunkData(bc.chunkData, gc);
                        }
                    }
                }

                // 若 61 区堡垒大门在局内开启/切换且 (9,1) 当前未在内存加载，同步刷新磁盘缓存中 (9,1) 的大门状态
                if (gateFlippedMidSession && !area61LoadedLive && !IsMultiplayerClient() && !string.IsNullOrEmpty(mapId))
                {
                    string saveDir = ResolveChunkSaveDirectory(mapId);
                    if (!string.IsNullOrEmpty(saveDir))
                    {
                        string area61Path = Path.Combine(saveDir, "9_1.chunk");
                        if (File.Exists(area61Path))
                        {
                            var attrCopy = s_attrMap != null
                                ? new Dictionary<int, TerrainAttrSpec>(s_attrMap)
                                : new Dictionary<int, TerrainAttrSpec>();
                            byte[] scratch = null;
                            byte[] payload = WorldChunkDecoder.ReadAndMaybeDecompress(area61Path, ref scratch);
                            if (payload != null && payload.Length > 0 &&
                                WorldChunkDecoder.ParseChunkProtobuf(payload, attrCopy, out int acx, out int acy, out var aCells, isSecondIsland: true, facilityGateOpened: gateOpen) &&
                                aCells != null)
                            {
                                CommitChunkCells(acx, acy, aCells, isLiveChunk: false, liveSig: 0L, expectedSessionGen: curSessionGen, expectedMapId: mapId, forceReplaceDisk: true, expectedGateGen: curGateGen);
                            }
                        }
                    }
                }

                if (!s_accidentPlansIngested)
                {
                    IngestAccidentPlansOnMainThread(mapCtrl);
                    s_accidentPlansIngested = true;
                }

                // Layer 2：非联机客机模式下，后台只读扫描磁盘已存档区块建立全图索引
                if (!IsMultiplayerClient() && !string.IsNullOrEmpty(mapId))
                {
                    bool shouldStartDiskScan = false;
                    int scanSessionGen;
                    lock (CacheLock)
                    {
                        scanSessionGen = s_sessionGen;
                        if (!s_diskScanStarted)
                        {
                            s_diskScanStarted = true;
                            shouldStartDiskScan = true;
                        }
                    }

                    if (shouldStartDiskScan)
                    {
                        string saveDir = ResolveChunkSaveDirectory(mapId);
                        var attrCopy = s_attrMap != null
                            ? new Dictionary<int, TerrainAttrSpec>(s_attrMap)
                            : new Dictionary<int, TerrainAttrSpec>();

                        if (!string.IsNullOrEmpty(saveDir))
                        {
                            bool secondIslandFlag = isSecondIsland;
                            Task scanTask = Task.Run(() => RunBackgroundDiskScan(mapId, scanSessionGen, saveDir, attrCopy, secondIslandFlag));
                            lock (CacheLock)
                            {
                                s_diskScanTask = scanTask;
                            }
                        }
                    }
                }
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("wk_init", ex);
            }
        }

        private static bool SafeIsSecondIslandMap(MapData mapData)
        {
            if (mapData == null) return false;
            try
            {
                return SecondIslandFacilityLayout.IsMap(mapData);
            }
            catch
            {
                return false;
            }
        }

        private static bool SafeSecondIslandFacilityHandles(MapData mapData, int cx, int cy)
        {
            if (mapData == null) return false;
            try
            {
                return SecondIslandFacilityWorld.Handles(mapData, new Vector2Int(cx, cy));
            }
            catch
            {
                return WorldChunkDecoder.IsSecondIslandFacilityChunk(cx, cy);
            }
        }

        private static bool SafeGetSecondIslandGateOpened()
        {
            try
            {
                var prog = SecondIslandFacilityLayout.Progress;
                return prog != null && prog.gateOpened;
            }
            catch
            {
                return false;
            }
        }

        private static WorldCellInfo MergeCellInfo(WorldCellInfo cur, in WorldCellInfo add)
        {
            cur.HidesMainRoad |= add.HidesMainRoad;
            cur.HasVehicle |= add.HasVehicle;
            cur.HasWreck |= add.HasWreck;
            cur.HasAccidentPlan |= add.HasAccidentPlan;
            cur.WallFlags |= add.WallFlags;
            cur.EdgeBits |= add.EdgeBits;
            if (add.HardMask != 0)
            {
                ushort added = (ushort)(add.HardMask & ~cur.HardMask);
                cur.HardMask |= add.HardMask;
                if (added != 0)
                    cur.HardTiles = (byte)Math.Min(255, cur.HardTiles + System.Numerics.BitOperations.PopCount(added));
            }
            if (add.BreakableMask != 0)
            {
                ushort addedB = (ushort)(add.BreakableMask & ~cur.BreakableMask);
                cur.BreakableMask |= add.BreakableMask;
                if (addedB != 0)
                    cur.BreakableTiles = (byte)Math.Min(255, cur.BreakableTiles + System.Numerics.BitOperations.PopCount(addedB));
            }
            if (add.HardTiles > cur.HardTiles)
                cur.HardTiles = add.HardTiles;
            if (add.BreakableTiles > cur.BreakableTiles)
                cur.BreakableTiles = add.BreakableTiles;
            if (add.StreetTiles > cur.StreetTiles)
                cur.StreetTiles = add.StreetTiles;
            if (add.VehicleCount > cur.VehicleCount)
                cur.VehicleCount = add.VehicleCount;
            return cur;
        }

        private static void RecomposeCellLocked(long cellKey)
        {
            int gx = (int)(cellKey >> 32);
            int gy = (int)cellKey;
            // 一个 4m 格的实体最多可能由所属区块及其 8 个邻接区块（跨区大件碰撞盒）贡献，按层重组合并避免覆写互相破坏
            int cx0 = (int)MathF.Floor((gx * 4f + 48f) / WorldChunkDecoder.ChunkSize);
            int cy0 = (int)MathF.Floor((gy * 4f + 48f) / WorldChunkDecoder.ChunkSize);
            bool hasAny = false;
            WorldCellInfo acc = default;

            for (int dy = -1; dy <= 1; dy++)
            {
                for (int dx = -1; dx <= 1; dx++)
                {
                    long ck = WorldChunkDecoder.PackCellKey(cx0 + dx, cy0 + dy);
                    if (ChunkLayers.TryGetValue(ck, out var layer) && layer.TryGetValue(cellKey, out var cv))
                    {
                        acc = hasAny ? MergeCellInfo(acc, cv) : cv;
                        hasAny = true;
                    }
                }
            }

            if (FacilityCells.TryGetValue(cellKey, out var facInfo))
            {
                acc = hasAny ? MergeCellInfo(acc, facInfo) : facInfo;
                hasAny = true;
            }

            if (AccidentCells.Contains(cellKey))
            {
                acc.HasAccidentPlan = true;
                hasAny = true;
            }

            if (hasAny)
                Cells[cellKey] = acc;
            else
                Cells.Remove(cellKey);
        }

        /// <summary>
        /// 二岛地图初始化时调用原版 SecondIslandFacilityLayout.SampleChunk 与 IsPerimeterWall，
        /// 将程序化生成的设施外墙、建筑实体、冷却水池、大门通路以及全岛 4m 外围边界墙精确写入全图静态索引。
        /// 这类设施由运行时视图生成、不写入 .chunk 存档，预采样后全局规划器可在出发前完整避开封闭大院与死墙。
        /// </summary>
        private static void StampSecondIslandFacilitiesOnMainThread(MapData mapData, bool gateOpen)
        {
            var sw = Stopwatch.StartNew();
            var delta = new Dictionary<long, WorldCellInfo>(4096);
            int hiddenChunks = 0;
            int sampledChunks = 0;
            int solidTiles = 0;

            for (int cy = -10; cy <= 9; cy++)
            {
                for (int cx = -16; cx <= 15; cx++)
                {
                    if (!SafeSecondIslandFacilityHandles(mapData, cx, cy)) continue;
                    hiddenChunks++;
                    int cwx = cx * WorldChunkDecoder.ChunkSize;
                    int cwy = cy * WorldChunkDecoder.ChunkSize;
                    for (int ly = -48; ly < 48; ly += 4)
                        for (int lx = -48; lx < 48; lx += 4)
                            WorldChunkDecoder.SetHidesMainRoad(delta, cwx + lx, cwy + ly);

                    // 采样全部内陆设施/车站区块及港口区块；纯外圈海域边界区块交由下方 IsPerimeterWall 精确条带补齐
                    bool isOuterRing = cx == -16 || cx == 15 || cy == -10 || cy == 9;
                    bool isPortChunk = cx >= -16 && cx <= -15 && cy >= -1 && cy <= 0;
                    if (isOuterRing && !isPortChunk)
                        continue;

                    try
                    {
                        var cells = SecondIslandFacilityLayout.SampleChunk(new Vector2Int(cx, cy), gateOpen);
                        if (cells == null || cells.Length < 96 * 96) continue;
                        sampledChunks++;
                        ReadOnlySpan<SecondIslandFacilityLayout.Cell> span = cells.AsSpan();
                        int baseWX = cwx - 48;
                        int baseWY = cwy - 48;
                        for (int row = 0; row < 96; row++)
                        {
                            int wy = baseWY + row;
                            int rowOff = row * 96;
                            for (int col = 0; col < 96; col++)
                            {
                                var cell = span[rowOff + col];
                                int wx = baseWX + col;
                                if (cell.solid ||
                                    cell.floor == SecondIslandFacilityLayout.TileKind.Water ||
                                    cell.floor == SecondIslandFacilityLayout.TileKind.Platform ||
                                    cell.floor == SecondIslandFacilityLayout.TileKind.PlatformEdge)
                                {
                                    WorldChunkDecoder.AddHardStructuralTile(delta, wx, wy);
                                    solidTiles++;
                                }
                                else if (cell.floor == SecondIslandFacilityLayout.TileKind.Asphalt ||
                                         cell.floor == SecondIslandFacilityLayout.TileKind.Stripe ||
                                         cell.floor == SecondIslandFacilityLayout.TileKind.RailCrossing)
                                {
                                    WorldChunkDecoder.AddStreetCell(delta, wx, wy);
                                }
                            }
                        }
                    }
                    catch (Exception ex)
                    {
                        Plugin.LogOnce("wk_si_sample", ex);
                    }
                }
            }

            // 沿二岛四条外围混凝土边界墙（西/东/南/北各 4m 宽条带）查询 IsPerimeterWall，避开港口船口并封死外围实墙
            try
            {
                int west = SecondIslandFacilityLayout.WestWall;
                int east = SecondIslandFacilityLayout.EastWall;
                int south = SecondIslandFacilityLayout.SouthWall;
                int north = SecondIslandFacilityLayout.NorthWall;

                for (int wx = west; wx <= west + 3; wx++)
                for (int wy = south; wy <= north + 3; wy++)
                    if (SecondIslandFacilityLayout.IsPerimeterWall(wx, wy))
                    {
                        WorldChunkDecoder.AddHardStructuralTile(delta, wx, wy);
                        solidTiles++;
                    }

                for (int wx = east; wx <= east + 3; wx++)
                for (int wy = south; wy <= north + 3; wy++)
                    if (SecondIslandFacilityLayout.IsPerimeterWall(wx, wy))
                    {
                        WorldChunkDecoder.AddHardStructuralTile(delta, wx, wy);
                        solidTiles++;
                    }

                for (int wy = south; wy <= south + 3; wy++)
                for (int wx = west; wx <= east + 3; wx++)
                    if (SecondIslandFacilityLayout.IsPerimeterWall(wx, wy))
                    {
                        WorldChunkDecoder.AddHardStructuralTile(delta, wx, wy);
                        solidTiles++;
                    }

                for (int wy = north; wy <= north + 3; wy++)
                for (int wx = west; wx <= east + 3; wx++)
                    if (SecondIslandFacilityLayout.IsPerimeterWall(wx, wy))
                    {
                        WorldChunkDecoder.AddHardStructuralTile(delta, wx, wy);
                        solidTiles++;
                    }
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("wk_si_perimeter", ex);
            }

            if (delta.Count == 0) return;

            lock (CacheLock)
            {
                var affected = new HashSet<long>(FacilityCells.Count + delta.Count);
                foreach (long k in FacilityCells.Keys) affected.Add(k);
                foreach (long k in delta.Keys) affected.Add(k);

                FacilityCells.Clear();
                foreach (var kv in delta)
                    FacilityCells[kv.Key] = kv.Value;

                foreach (long k in affected)
                    RecomposeCellLocked(k);

                Interlocked.Increment(ref s_geometryRevision);
                Interlocked.Exchange(ref s_snapshotDirty, 1);
            }

            sw.Stop();
            Plugin.LogVerbose(
                $"[WorldCache] Indexed {hiddenChunks} SecondIsland facility/station chunk(s) " +
                $"(sampled={sampledChunks}, solidTiles={solidTiles}, cells={delta.Count}, gateOpen={gateOpen}, time={sw.Elapsed.TotalMilliseconds:0.0}ms).");
        }

        private static bool IsMultiplayerClient()
        {
            try
            {
                return ZedZone.Net.NetworkManager.instance != null && ZedZone.Net.NetworkManager.isClient;
            }
            catch
            {
                return false;
            }
        }

        private static string ResolveChunkSaveDirectory(string mapId)
        {
            try
            {
                var cdm = ChunkDataManager.instance;
                if (cdm == null) return null;
                string raw = cdm.GetChunkSavePath(mapId);
                if (string.IsNullOrEmpty(raw)) return null;

                string sub = Path.Combine(raw, "Chunks");
                if (Directory.Exists(sub)) return sub;
                if (Directory.Exists(raw)) return raw;
            }
            catch
            {
                // 路径未就绪时跳过磁盘扫描，保留全内存实时索引
            }
            return null;
        }

        private static void EnsureAttrMapOnMainThread(GameController gc)
        {
            if (s_attrMap != null || gc == null) return;

            var dict = new Dictionary<int, TerrainAttrSpec>(512);
            for (int id = 0; id < 2048; id++)
            {
                TerrainObjectAttr attr = gc.GetTerrainObjectAttrById(id);
                if (attr == null) continue;
                Vector2 sz = attr.colliderSize;
                dict[id] = new TerrainAttrSpec(attr.hasCollision, ModCompat.IsVanillaFlimsyProp(attr), sz.x, sz.y);
            }
            s_attrMap = dict;
        }

        private static bool TryGetAttrSpecMainThread(int id, GameController gc, out TerrainAttrSpec spec)
        {
            if (s_attrMap != null && s_attrMap.TryGetValue(id, out spec))
                return true;

            if (gc != null)
            {
                TerrainObjectAttr attr = gc.GetTerrainObjectAttrById(id);
                if (attr != null)
                {
                    Vector2 sz = attr.colliderSize;
                    spec = new TerrainAttrSpec(attr.hasCollision, ModCompat.IsVanillaFlimsyProp(attr), sz.x, sz.y);
                    s_attrMap ??= new Dictionary<int, TerrainAttrSpec>(512);
                    s_attrMap[id] = spec;
                    return true;
                }
            }

            spec = default;
            return false;
        }

        private static void IngestAccidentPlansOnMainThread(MapController mapCtrl)
        {
            var planDict = mapCtrl.m_roadAccidentPlanByChunk;
            var roadLists = mapCtrl.RoadCenterLists;
            if (planDict == null || roadLists == null) return;

            var delta = new Dictionary<long, WorldCellInfo>();
            var visitedChunks = new HashSet<long>(128);

            int listCount = roadLists.Count;
            for (int li = 0; li < listCount; li++)
            {
                var line = roadLists[li];
                if (line == null) continue;
                int ptCount = line.Count;
                for (int j = 0; j < ptCount; j += 4)
                {
                    Vector2Int idx = line[j];
                    Vector2 world = mapCtrl.RoadIndexToWorld(idx);
                    Vector2Int cc = MapController.WorldToChunkCoordinate(world);
                    long ckey = WorldChunkDecoder.PackCellKey(cc.x, cc.y);
                    if (!visitedChunks.Add(ckey)) continue;

                    lock (CacheLock)
                    {
                        if (!AccidentChunksChecked.Add(ckey)) continue;
                    }

                    if (!planDict.TryGetValue(cc, out var plans) || plans == null) continue;
                    int pCount = plans.Count;
                    for (int p = 0; p < pCount; p++)
                    {
                        var plan = plans[p];
                        if (plan == null || plan.wreckCells == null) continue;
                        int wCount = plan.wreckCells.Count;
                        for (int k = 0; k < wCount; k++)
                        {
                            Vector2Int wc = plan.wreckCells[k];
                            WorldChunkDecoder.AddAccidentWreck(delta, wc.x, wc.y);
                        }
                    }
                }
            }

            if (delta.Count == 0) return;

            lock (CacheLock)
            {
                bool changed = false;
                foreach (var kv in delta)
                {
                    if (AccidentCells.Add(kv.Key))
                    {
                        RecomposeCellLocked(kv.Key);
                        changed = true;
                    }
                }
                if (changed)
                {
                    Interlocked.Increment(ref s_geometryRevision);
                    Interlocked.Exchange(ref s_snapshotDirty, 1);
                }
            }
        }

        private static bool IsOpenGateLive(TerrainObjectData tod, bool area61GateOpened)
        {
            int oid = tod.objectAttrId;
            if (oid != 361 && oid != 626) return false;
            if (oid == 361 && area61GateOpened) return true;
            try
            {
                return string.Equals(tod.GetProperty(1), "1", StringComparison.Ordinal);
            }
            catch
            {
                return false;
            }
        }

        private static long ComputeGateStateSignature(ChunkData chunk, bool area61GateOpened)
        {
            long hash = area61GateOpened ? 1L : 0L;
            var todList = chunk.terrainObjectList;
            if (todList != null)
            {
                int n = todList.Count;
                for (int i = 0; i < n; i++)
                {
                    var tod = todList[i];
                    if (tod == null) continue;
                    int oid = tod.objectAttrId;
                    if (oid == 361 || oid == 626)
                        hash = (hash * 31L) + (oid << 2) + (tod.hp > 0f ? 2 : 0) + (IsOpenGateLive(tod, area61GateOpened) ? 1 : 0);
                }
            }
            var bldList = chunk.buildingDataList;
            if (bldList != null)
            {
                int bn = bldList.Count;
                for (int i = 0; i < bn; i++)
                {
                    var bld = bldList[i];
                    var oList = bld != null ? bld.outsideTerrainObjectList : null;
                    if (oList == null) continue;
                    int on = oList.Count;
                    for (int k = 0; k < on; k++)
                    {
                        var tod = oList[k];
                        if (tod == null) continue;
                        int oid = tod.objectAttrId;
                        if (oid == 361 || oid == 626)
                            hash = (hash * 31L) + (oid << 2) + (tod.hp > 0f ? 2 : 0) + (IsOpenGateLive(tod, area61GateOpened) ? 1 : 0);
                    }
                }
            }
            return hash;
        }

        private static void IngestLiveChunkData(ChunkData chunk, GameController gc)
        {
            if (chunk == null) return;
            long ckey = WorldChunkDecoder.PackCellKey(chunk.coordinateX, chunk.coordinateY);
            bool isArea61 = chunk.coordinateX == 9 && chunk.coordinateY == 1;
            bool area61GateOpened;
            int expectedSessionGen;
            int expectedGateGen;
            lock (CacheLock)
            {
                area61GateOpened = isArea61 && s_isSecondIsland && s_lastFacilityGateOpen;
                expectedSessionGen = s_sessionGen;
                expectedGateGen = s_facilityGateGen;
            }
            int todCnt = chunk.terrainObjectList != null ? chunk.terrainObjectList.Count : 0;
            int vehCnt = chunk.vehicleDataList != null ? chunk.vehicleDataList.Count : 0;
            int propCnt = chunk.propertyPairs != null ? chunk.propertyPairs.Count : 0;
            long gateHash = ComputeGateStateSignature(chunk, area61GateOpened);
            long sig = ((long)todCnt << 24) ^ ((long)vehCnt << 12) ^ (uint)propCnt ^ (gateHash << 38);
            lock (CacheLock)
            {
                if (IngestedLiveChunkSigs.TryGetValue(ckey, out long oldSig) && oldSig == sig)
                    return;
            }

            var chunkCells = new Dictionary<long, WorldCellInfo>(256);
            int cwx = chunk.coordinateX * WorldChunkDecoder.ChunkSize;
            int cwy = chunk.coordinateY * WorldChunkDecoder.ChunkSize;
            var mapData = MapController.instance != null ? MapController.instance.mapData : null;
            bool hidesMainRoad = WorldChunkDecoder.HidesMainRoadChunkType((int)chunk.chunkType) ||
                                 SafeSecondIslandFacilityHandles(mapData, chunk.coordinateX, chunk.coordinateY);
            if (hidesMainRoad)
            {
                for (int ly = -48; ly < 48; ly += 4)
                    for (int lx = -48; lx < 48; lx += 4)
                        WorldChunkDecoder.SetHidesMainRoad(chunkCells, cwx + lx, cwy + ly);
            }

            HashSet<long> tile1Local = null;
            var packed = chunk.surfaceTilePacked;
            if (packed != null && packed.Length >= 8)
            {
                DecodePackedSurfaceTilesManaged(packed, cwx, cwy, chunkCells, ref tile1Local);
            }
            else if (chunk.surfaceTileDataList != null)
            {
                var stList = chunk.surfaceTileDataList;
                int stCount = stList.Count;
                for (int i = 0; i < stCount; i++)
                {
                    var td = stList[i];
                    if (td == null) continue;
                    if (td.tileId == 1)
                    {
                        tile1Local ??= new HashSet<long>(512);
                        tile1Local.Add(WorldChunkDecoder.PackCellKey(td.coordinateX, td.coordinateY));
                    }
                    if (WorldChunkDecoder.IsDrivableTileId(td.tileId))
                        WorldChunkDecoder.AddStreetCell(chunkCells, cwx + td.coordinateX, cwy + td.coordinateY);
                }
            }

            var todList = chunk.terrainObjectList;
            if (todList != null)
            {
                int todCount = todList.Count;
                for (int i = 0; i < todCount; i++)
                {
                    var tod = todList[i];
                    if (tod == null || tod.hp <= 0f) continue;
                    if (IsOpenGateLive(tod, area61GateOpened)) continue;
                    float lx = (tod.localPositionX * tod.localPositionX + tod.localPositionY * tod.localPositionY) < 1e-6f
                        ? tod.localCoordinateX
                        : tod.localPositionX;
                    float ly = (tod.localPositionX * tod.localPositionX + tod.localPositionY * tod.localPositionY) < 1e-6f
                        ? tod.localCoordinateY
                        : tod.localPositionY;
                    if (tod.objectAttrId == 228)
                    {
                        WorldChunkDecoder.StampWreck228(chunkCells, cwx + lx, cwy + ly, tod.spriteIndex);
                        continue;
                    }
                    if (!TryGetAttrSpecMainThread(tod.objectAttrId, gc, out var spec) || !spec.HasCollision) continue;
                    if (tod.objectAttrId == 410)
                    {
                        WorldChunkDecoder.StampRoadFence410(chunkCells, cwx + lx, cwy + ly, tod.direction, spec);
                        continue;
                    }
                    WorldChunkDecoder.StampObjectBox(chunkCells, cwx + lx, cwy + ly, tod.direction, spec);
                }
            }

            var bldList = chunk.buildingDataList;
            if (bldList != null)
            {
                int bCount = bldList.Count;
                for (int i = 0; i < bCount; i++)
                {
                    var bld = bldList[i];
                    if (bld == null) continue;
                    int bx = cwx + bld.coordinateX;
                    int by = cwy + bld.coordinateY;

                    if (bld.outsideTerrainObjectList != null)
                    {
                        var oList = bld.outsideTerrainObjectList;
                        int oCount = oList.Count;
                        for (int k = 0; k < oCount; k++)
                        {
                            var tod = oList[k];
                            if (tod == null || tod.hp <= 0f) continue;
                            if (IsOpenGateLive(tod, area61GateOpened)) continue;
                            float lx = (tod.localPositionX * tod.localPositionX + tod.localPositionY * tod.localPositionY) < 1e-6f
                                ? tod.localCoordinateX
                                : tod.localPositionX;
                            float ly = (tod.localPositionX * tod.localPositionX + tod.localPositionY * tod.localPositionY) < 1e-6f
                                ? tod.localCoordinateY
                                : tod.localPositionY;
                            if (tod.objectAttrId == 228)
                            {
                                WorldChunkDecoder.StampWreck228(chunkCells, bx + lx, by + ly, tod.spriteIndex);
                                continue;
                            }
                            if (!TryGetAttrSpecMainThread(tod.objectAttrId, gc, out var spec) || !spec.HasCollision) continue;
                            if (tod.objectAttrId == 410)
                            {
                                WorldChunkDecoder.StampRoadFence410(chunkCells, bx + lx, by + ly, tod.direction, spec);
                                continue;
                            }
                            WorldChunkDecoder.StampObjectBox(chunkCells, bx + lx, by + ly, tod.direction, spec);
                        }
                    }

                    if (bld.buildingFloorDataList != null && bld.buildingFloorDataList.Count > 0)
                    {
                        var fl = bld.buildingFloorDataList[0];
                        if (fl != null)
                        {
                            StampBuildingTileList(chunkCells, bx, by, fl.wallTileDataList);
                            StampBuildingTileList(chunkCells, bx, by, fl.topWallTileDataList);
                            StampBuildingTileList(chunkCells, bx, by, fl.floorTileDataList);
                            StampBuildingTileList(chunkCells, bx, by, fl.buildingTileDataList_Inside);
                        }
                    }
                }
            }

            var vehList = chunk.vehicleDataList;
            if (vehList != null)
            {
                int vCount = vehList.Count;
                for (int i = 0; i < vCount; i++)
                {
                    var vd = vehList[i];
                    if (vd == null) continue;
                    WorldChunkDecoder.StampVehicleBox(chunkCells, vd.coordinateX, vd.coordinateY, vd.vehicleId, vd.eularAngleZ);
                }
            }

            if (chunk.propertyPairs != null && chunk.propertyPairs.Count > 0)
            {
                List<KeyValuePair<string, string>> props = null;
                string mil = chunk.GetProperty("milV1");
                if (!string.IsNullOrEmpty(mil))
                {
                    props ??= new List<KeyValuePair<string, string>>(3);
                    props.Add(new KeyValuePair<string, string>("milV1", mil));
                }
                string born = chunk.GetProperty("bornLZ");
                if (!string.IsNullOrEmpty(born))
                {
                    props ??= new List<KeyValuePair<string, string>>(3);
                    props.Add(new KeyValuePair<string, string>("bornLZ", born));
                }
                string cp = chunk.GetProperty("cpI2");
                if (!string.IsNullOrEmpty(cp))
                {
                    props ??= new List<KeyValuePair<string, string>>(3);
                    props.Add(new KeyValuePair<string, string>("cpI2", cp));
                }
                if (props != null)
                    WorldChunkDecoder.StampChunkProperties(chunkCells, cwx, cwy, props, tile1Local);
            }

            CommitChunkCells(chunk.coordinateX, chunk.coordinateY, chunkCells, isLiveChunk: true, liveSig: sig, expectedSessionGen: expectedSessionGen, expectedMapId: null, forceReplaceDisk: false, expectedGateGen: isArea61 ? expectedGateGen : -1);
        }

        private static void StampBuildingTileList(
            Dictionary<long, WorldCellInfo> dst,
            int originX,
            int originY,
            Il2CppSystem.Collections.Generic.List<M_BuildingTileData> list)
        {
            if (list == null) return;
            int cnt = list.Count;
            for (int i = 0; i < cnt; i++)
            {
                var mt = list[i];
                if (mt == null) continue;
                WorldChunkDecoder.AddHardStructuralTile(dst, originX + mt.coordinateX, originY + mt.coordinateY);
            }
        }

        private static void DecodePackedSurfaceTilesManaged(
            Il2CppInterop.Runtime.InteropTypes.Arrays.Il2CppStructArray<int> packed,
            int cwx,
            int cwy,
            Dictionary<long, WorldCellInfo> dst,
            ref HashSet<long> tile1Local)
        {
            if (packed == null || packed.Length < 4) return;
            // 单次 AsSpan() 避免对 96x96 瓦片逐元素读取触发上万次 il2cpp_gchandle_get_target 锁竞争
            ReadOnlySpan<int> span = packed.AsSpan();
            int w = span[0];
            int h = span[1];
            int minX = span[2];
            int minY = span[3];
            if (w <= 0 || h <= 0 || w > 128 || h > 128 || span.Length != 4 + w * h) return;

            for (int px = 0; px < w; px++)
            {
                int lx = minX + px;
                int wx = cwx + lx;
                int pcol = 4 + px * h;
                for (int py = 0; py < h; py++)
                {
                    int v = span[pcol + py];
                    if (v <= 0) continue;
                    int tid = v - 1;
                    int ly = minY + py;
                    if (tid == 1)
                    {
                        tile1Local ??= new HashSet<long>(512);
                        tile1Local.Add(WorldChunkDecoder.PackCellKey(lx, ly));
                    }
                    if (WorldChunkDecoder.IsDrivableTileId(tid))
                        WorldChunkDecoder.AddStreetCell(dst, wx, cwy + ly);
                }
            }
        }

        private static void CommitChunkCells(
            int cx,
            int cy,
            Dictionary<long, WorldCellInfo> chunkCells,
            bool isLiveChunk,
            long liveSig,
            int expectedSessionGen,
            string expectedMapId,
            bool forceReplaceDisk,
            int expectedGateGen = -1)
        {
            long chunkKey = WorldChunkDecoder.PackCellKey(cx, cy);
            lock (CacheLock)
            {
                if (s_sessionGen != expectedSessionGen)
                    return;
                if (!string.IsNullOrEmpty(expectedMapId) && !string.Equals(s_currentMapId, expectedMapId, StringComparison.Ordinal))
                    return;
                if (expectedGateGen >= 0 && s_facilityGateGen != expectedGateGen)
                    return;
                if (!isLiveChunk && !forceReplaceDisk && IngestedLiveChunks.Contains(chunkKey))
                    return;

                bool addedChunk = ExploredChunks.Add(chunkKey);
                ChunkLayers.TryGetValue(chunkKey, out var oldLayer);
                if (chunkCells.Count == 0 && oldLayer == null && !addedChunk)
                {
                    if (isLiveChunk)
                    {
                        IngestedLiveChunks.Add(chunkKey);
                        IngestedLiveChunkSigs[chunkKey] = liveSig;
                    }
                    return;
                }

                var affected = new HashSet<long>((oldLayer?.Count ?? 0) + chunkCells.Count);
                if (oldLayer != null)
                {
                    foreach (long k in oldLayer.Keys) affected.Add(k);
                }
                foreach (long k in chunkCells.Keys) affected.Add(k);

                if (chunkCells.Count > 0)
                    ChunkLayers[chunkKey] = chunkCells;
                else
                    ChunkLayers.Remove(chunkKey);

                foreach (long k in affected)
                    RecomposeCellLocked(k);

                if (isLiveChunk)
                {
                    IngestedLiveChunks.Add(chunkKey);
                    IngestedLiveChunkSigs[chunkKey] = liveSig;
                }

                Interlocked.Increment(ref s_geometryRevision);
                Interlocked.Exchange(ref s_snapshotDirty, 1);
            }
        }

        private static void RunBackgroundDiskScan(string expectedMapId, int expectedSessionGen, string chunkDir, Dictionary<int, TerrainAttrSpec> attrMap, bool isSecondIsland)
        {
            try
            {
                string[] files = Directory.GetFiles(chunkDir, "*.chunk");
                int loaded = 0;
                byte[] scratch = new byte[65536];

                for (int i = 0; i < files.Length; i++)
                {
                    lock (CacheLock)
                    {
                        if (s_sessionGen != expectedSessionGen || !string.Equals(s_currentMapId, expectedMapId, StringComparison.Ordinal))
                            return;
                    }

                    byte[] payload = WorldChunkDecoder.ReadAndMaybeDecompress(files[i], ref scratch);
                    if (payload == null || payload.Length == 0) continue;
                    if (!WorldChunkDecoder.TryExtractChunkCoords(payload, out int cx, out int cy, out _)) continue;

                    long ckey = WorldChunkDecoder.PackCellKey(cx, cy);
                    bool latestGateOpen;
                    int expectedGateGen;
                    lock (CacheLock)
                    {
                        if (s_sessionGen != expectedSessionGen || !string.Equals(s_currentMapId, expectedMapId, StringComparison.Ordinal))
                            return;
                        if (IngestedLiveChunks.Contains(ckey))
                            continue;
                        latestGateOpen = s_lastFacilityGateOpen;
                        expectedGateGen = s_facilityGateGen;
                    }

                    if (!WorldChunkDecoder.ParseChunkProtobuf(payload, attrMap, out cx, out cy, out var chunkCells, isSecondIsland, latestGateOpen) || chunkCells == null)
                        continue;

                    int gateCheck = (isSecondIsland && cx == 9 && cy == 1) ? expectedGateGen : -1;
                    CommitChunkCells(cx, cy, chunkCells, isLiveChunk: false, liveSig: 0L, expectedSessionGen: expectedSessionGen, expectedMapId: expectedMapId, forceReplaceDisk: false, expectedGateGen: gateCheck);
                    loaded++;
                }

                Plugin.LogVerbose($"[WorldCache] Background disk scan finished for map={expectedMapId}: {loaded} chunks indexed.");
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("wk_disk_scan", ex);
            }
        }
    }

    /// <summary>
    /// 拦截地形区块写入街道寻路层事件：无论单机还是多人联机客机，均可在区块到达客户端瞬间增量登记路障与路网信息。
    /// </summary>
    [HarmonyPatch(typeof(AutopilotStreetLayer), nameof(AutopilotStreetLayer.StampChunk), typeof(ChunkData))]
    internal static class Patch_AutopilotStreetLayer_StampChunk
    {
        [HarmonyPostfix]
        private static void Postfix(ChunkData chunkData)
        {
            WorldKnowledgeCache.OnChunkStamped(chunkData);
        }
    }
}
