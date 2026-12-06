using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Reflection;
using HarmonyLib;
using Il2CppInterop.Runtime;
using UnityEngine;
using ZedZone.Net;

namespace ZedZone.AutopilotLab
{
    internal sealed class LabCollisionEvent
    {
        public string Kind { get; set; } = "";
        public int Tick { get; set; }
        public double WallMs { get; set; }
        public float Force { get; set; }
        public string OtherName { get; set; } = "";
        public int Layer { get; set; }
        public bool IsBreakable { get; set; }
        public bool IsDamage { get; set; }
    }

    /// <summary>
    /// 隔离存档写入并挂接游戏原生碰撞回调，充当不依赖自动驾驶感知代码的独立物理真值裁判。
    /// </summary>
    internal static class LabSafetyPatches
    {
        private static readonly Stopwatch s_clock = Stopwatch.StartNew();
        private static readonly Dictionary<int, double> s_lastContactMs = new Dictionary<int, double>();
        private static readonly List<LabCollisionEvent> s_events = new List<LabCollisionEvent>();
        private static readonly object s_lock = new object();

        internal static IntPtr TrackedHandlerPtr { get; set; }
        internal static IntPtr TrackedSelfRbPtr { get; set; }
        internal static bool RefereeArmed { get; set; }
        internal static int CurrentTick { get; set; }
        internal static int HardWallHits { get; private set; }
        internal static int TerrainHits { get; private set; }
        internal static int ScrapeContacts { get; private set; }
        internal static int HumanHits { get; private set; }
        internal static int ZombieHits { get; private set; }
        internal static int SelfDamageEvents { get; private set; }

        internal static void ResetRefereeCounters()
        {
            lock (s_lock)
            {
                s_lastContactMs.Clear();
                s_events.Clear();
                HardWallHits = 0;
                TerrainHits = 0;
                ScrapeContacts = 0;
                HumanHits = 0;
                ZombieHits = 0;
                SelfDamageEvents = 0;
            }
        }

        internal static List<LabCollisionEvent> SnapshotEvents()
        {
            lock (s_lock)
            {
                return new List<LabCollisionEvent>(s_events);
            }
        }

        internal static void Apply(Harmony harmony)
        {
            // 1. 失焦自动暂停与软暂停慢放保护（避免后台跑测或弹窗/界面软暂停将 timeScale 锁死到 0.01x）
            PatchVoidPrefix(harmony, typeof(GameController), nameof(GameController.UpdateFocusAutoPause),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(GameController), nameof(GameController.OnApplicationFocus),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(GameController), nameof(GameController.SetTimeScale),
                nameof(BlockLowTimeScale));
            PatchVoidPrefix(harmony, typeof(GameController), nameof(GameController.ApplyScaledFixedDeltaTime),
                nameof(BlockLowFixedDelta));
            PatchPostfix(harmony, typeof(GameController), "Awake",
                nameof(OnGameControllerAwakePostfix));

            // 2. 全面阻断写盘与云同步，确保实验过程只读消费副本/原档而不落盘污染
            PatchBoolFalsePrefix(harmony, typeof(GameDataManager), nameof(GameDataManager.SaveGameData),
                nameof(BlockBool));
            PatchBoolFalsePrefix(harmony, typeof(GameDataManager), nameof(GameDataManager.RewriteGameDataInPlace),
                nameof(BlockBool));
            PatchVoidPrefix(harmony, typeof(GameDataManager), nameof(GameDataManager.DeleteSlotBackupFolders),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.BackupMapData),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.PruneStaleBackupChunks),
                nameof(BlockVoid));
            PatchPostfix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.InspectSlotBackup),
                nameof(SkipSlotRestorePostfix));
            PatchBoolFalsePrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveChunkData),
                nameof(BlockBool));
            PatchBoolFalsePrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveChunkDataAsync),
                nameof(BlockBool));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveChunkDataImmediately),
                nameof(BlockVoid));
            PatchIntZeroPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.FlushPendingSaves),
                nameof(BlockInt));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveRoadCache),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveChunkTexture),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveChunkTextureAsync),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveChunkFogTexture),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveChunkFogTextureAsync),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveChunkWaterTexture),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveChunkWaterTextureAsync),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveSeawaterTexture),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.SaveSeawaterTextureAsync),
                nameof(BlockVoid));
            PatchVoidPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.WriteTexturePngInBackground),
                nameof(BlockVoid));
            PatchNullObjPrefix(harmony, typeof(ChunkDataManager), nameof(ChunkDataManager.WriteChunkFileWithRetry),
                nameof(BlockNullObject));
            PatchVoidPrefix(harmony, typeof(MapController), nameof(MapController.SaveActiveChunksNear),
                nameof(BlockVoid));
            PatchBoolFalsePrefix(harmony, typeof(NetCharacterSave), nameof(NetCharacterSave.WriteBack),
                nameof(BlockBool));
            PatchBoolFalsePrefix(harmony, typeof(NetCharacterSave), nameof(NetCharacterSave.WriteProfileFile),
                nameof(BlockBool));
            PatchVoidPrefix(harmony, typeof(SteamCloudManager), nameof(SteamCloudManager.SteamCloudSave),
                nameof(BlockVoid));

            // 3. 独立碰撞与伤损裁判钩子（Postfix）
            PatchPostfix(harmony, typeof(VehicleCollisionHandler), nameof(VehicleCollisionHandler.OnHitBuildingWall),
                nameof(OnHitBuildingWallPostfix));
            PatchPostfix(harmony, typeof(VehicleCollisionHandler), nameof(VehicleCollisionHandler.OnHitTerrainObject),
                nameof(OnHitTerrainObjectPostfix));
            PatchPostfix(harmony, typeof(VehicleCollisionHandler), nameof(VehicleCollisionHandler.OnHitCharacter),
                nameof(OnHitCharacterPostfix));
            PatchPostfix(harmony, typeof(VehicleCollisionHandler), nameof(VehicleCollisionHandler.ApplyCollisionSelfDamage),
                nameof(OnSelfDamagePostfix));
            PatchPostfix(harmony, typeof(VehicleCollisionHandler), nameof(VehicleCollisionHandler.OnCollisionEnter2D),
                nameof(OnCollisionEnter2DPostfix));
        }

        private static void PatchVoidPrefix(Harmony harmony, Type targetType, string methodName, string prefixName)
        {
            var m = AccessTools.Method(targetType, methodName);
            if (m == null || m.ReturnType != typeof(void))
            {
                LabPlugin.Logs?.LogWarning($"LabSafetyPatches skip void prefix {targetType.Name}.{methodName}");
                return;
            }
            harmony.Patch(m, prefix: new HarmonyMethod(typeof(LabSafetyPatches), prefixName));
        }

        private static void PatchBoolFalsePrefix(Harmony harmony, Type targetType, string methodName, string prefixName)
        {
            var m = AccessTools.Method(targetType, methodName);
            if (m == null || m.ReturnType != typeof(bool))
            {
                LabPlugin.Logs?.LogWarning($"LabSafetyPatches skip bool prefix {targetType.Name}.{methodName}");
                return;
            }
            harmony.Patch(m, prefix: new HarmonyMethod(typeof(LabSafetyPatches), prefixName));
        }

        private static void PatchIntZeroPrefix(Harmony harmony, Type targetType, string methodName, string prefixName)
        {
            var m = AccessTools.Method(targetType, methodName);
            if (m == null || m.ReturnType != typeof(int))
            {
                LabPlugin.Logs?.LogWarning($"LabSafetyPatches skip int prefix {targetType.Name}.{methodName}");
                return;
            }
            harmony.Patch(m, prefix: new HarmonyMethod(typeof(LabSafetyPatches), prefixName));
        }

        private static void PatchNullObjPrefix(Harmony harmony, Type targetType, string methodName, string prefixName)
        {
            var m = AccessTools.Method(targetType, methodName);
            if (m == null || m.ReturnType.IsValueType)
            {
                LabPlugin.Logs?.LogWarning($"LabSafetyPatches skip ref prefix {targetType.Name}.{methodName}");
                return;
            }
            harmony.Patch(m, prefix: new HarmonyMethod(typeof(LabSafetyPatches), prefixName));
        }

        private static void PatchPostfix(Harmony harmony, Type targetType, string methodName, string postfixName)
        {
            var m = AccessTools.Method(targetType, methodName);
            if (m == null)
            {
                LabPlugin.Logs?.LogWarning($"LabSafetyPatches skip postfix {targetType.Name}.{methodName}");
                return;
            }
            harmony.Patch(m, postfix: new HarmonyMethod(typeof(LabSafetyPatches), postfixName));
        }

        private static bool BlockVoid() => LabDriver.IsJobActive ? false : true;

        private static int s_blockedTimeScaleCount;

        private static bool BlockLowTimeScale(float m_timeScale)
        {
            if (LabDriver.IsJobActive && m_timeScale < 0.99f)
            {
                s_blockedTimeScaleCount++;
                if (s_blockedTimeScaleCount <= 3)
                    LabPlugin.Logs?.LogInfo($"[LabSafety] Blocked GameController.SetTimeScale({m_timeScale:F3}) (#{s_blockedTimeScaleCount})");
                return false;
            }
            return true;
        }

        private static bool BlockLowFixedDelta(float m_targetFixedDeltaTime)
        {
            if (LabDriver.IsJobActive && m_targetFixedDeltaTime < 0.02f)
                return false;
            return true;
        }

        private static void OnGameControllerAwakePostfix()
        {
            if (LabDriver.IsJobActive)
            {
                Application.runInBackground = true;
                LabPlugin.Logs?.LogInfo($"AutopilotLab GameController.Awake postfix: runInBackground={Application.runInBackground}");
            }
        }

        private static bool BlockBool(ref bool __result)
        {
            if (!LabDriver.IsJobActive) return true;
            __result = false;
            return false;
        }

        private static bool BlockInt(ref int __result)
        {
            if (!LabDriver.IsJobActive) return true;
            __result = 0;
            return false;
        }

        private static bool BlockNullObject(ref Il2CppSystem.Exception __result)
        {
            if (!LabDriver.IsJobActive) return true;
            __result = null;
            return false;
        }

        private static void SkipSlotRestorePostfix(ref ChunkDataManager.SlotBackupInspection __result)
        {
            if (LabDriver.IsJobActive && __result != null)
            {
                __result.match = ChunkDataManager.SlotBackupMatch.NoBackup;
                LabPlugin.Logs?.LogInfo("[LabSafety] Forced SlotBackupInspection.match=NoBackup (read-only lab mode).");
            }
        }

        private static bool IsTrackedHandler(VehicleCollisionHandler handler)
        {
            if (!RefereeArmed || handler == null || TrackedHandlerPtr == IntPtr.Zero) return false;
            return IL2CPP.Il2CppObjectBaseToPtr(handler) == TrackedHandlerPtr;
        }

        private static void DescribeOther(Collision2D collision, out string name, out int layer, out bool isChar, out bool isZombie, out bool isBreakable, out int key)
        {
            name = "";
            layer = -1;
            isChar = false;
            isZombie = false;
            isBreakable = false;
            key = 0;

            if (collision == null) return;
            var col = collision.collider;
            if (col == null) return;

            key = col.GetInstanceID();
            var go = col.gameObject;
            if (go != null)
            {
                name = go.name ?? "";
                layer = go.layer;
            }

            if (layer == 9 || layer == 10)
            {
                isChar = true;
                var ch = col.GetComponentInParent<BasicCharacterController>();
                if (ch != null && ch.TryCast<HumanCharacterController>() == null)
                    isZombie = true;
                return;
            }

            var terrain = col.GetComponentInParent<TerrainObject>();
            if (terrain != null && terrain.attr != null)
            {
                if (!string.IsNullOrEmpty(terrain.attr.name))
                    name = terrain.attr.name;
                isBreakable = AutopilotSensors.IsFlimsyProp(terrain.attr);
            }
        }

        private static void RecordEvent(string kind, float force, string otherName, int layer, bool isBreakable, bool isDamage)
        {
            lock (s_lock)
            {
                s_events.Add(new LabCollisionEvent
                {
                    Kind = kind,
                    Tick = CurrentTick,
                    WallMs = s_clock.Elapsed.TotalMilliseconds,
                    Force = force,
                    OtherName = otherName,
                    Layer = layer,
                    IsBreakable = isBreakable,
                    IsDamage = isDamage
                });
            }
        }

        private static void OnHitBuildingWallPostfix(VehicleCollisionHandler __instance, Collision2D collision, Vector2 hitForce)
        {
            if (!IsTrackedHandler(__instance)) return;
            DescribeOther(collision, out string name, out int layer, out _, out _, out _, out _);
            lock (s_lock) { HardWallHits++; }
            RecordEvent("BuildingWall", hitForce.magnitude, name, layer, false, true);
        }

        private static void OnHitTerrainObjectPostfix(VehicleCollisionHandler __instance, Collision2D collision, Vector2 hitForce)
        {
            if (!IsTrackedHandler(__instance)) return;
            DescribeOther(collision, out string name, out int layer, out _, out _, out bool breakable, out _);
            lock (s_lock) { TerrainHits++; }
            RecordEvent("TerrainObject", hitForce.magnitude, name, layer, breakable, false);
        }

        private static void OnHitCharacterPostfix(VehicleCollisionHandler __instance, Collision2D collision, Vector2 hitForce)
        {
            if (!IsTrackedHandler(__instance)) return;
            DescribeOther(collision, out string name, out int layer, out _, out bool isZombie, out _, out _);
            lock (s_lock)
            {
                if (isZombie) ZombieHits++;
                else HumanHits++;
            }
            RecordEvent(isZombie ? "Zombie" : "Human", hitForce.magnitude, name, layer, false, !isZombie);
        }

        private static void OnSelfDamagePostfix(VehicleCollisionHandler __instance, float hitForceMagnitude)
        {
            if (!IsTrackedHandler(__instance)) return;
            lock (s_lock) { SelfDamageEvents++; }
            RecordEvent("SelfDamage", hitForceMagnitude, "", -1, false, true);
        }

        private static void OnCollisionEnter2DPostfix(VehicleCollisionHandler __instance, Collision2D col)
        {
            if (!IsTrackedHandler(__instance) || col == null || col.collider == null) return;
            if (col.collider.isTrigger) return;
            var rb = col.collider.attachedRigidbody;
            if (rb != null && TrackedSelfRbPtr != IntPtr.Zero && IL2CPP.Il2CppObjectBaseToPtr(rb) == TrackedSelfRbPtr)
                return;

            DescribeOther(col, out string name, out int layer, out bool isChar, out bool isZombie, out bool breakable, out int key);
            if (isChar && isZombie) return;

            double nowMs = s_clock.Elapsed.TotalMilliseconds;
            lock (s_lock)
            {
                if (s_lastContactMs.TryGetValue(key, out double prevMs) && nowMs - prevMs < 250.0)
                    return;
                s_lastContactMs[key] = nowMs;
                ScrapeContacts++;
            }
            RecordEvent("ContactEnter", col.relativeVelocity.magnitude, name, layer, breakable, false);
        }
    }
}
