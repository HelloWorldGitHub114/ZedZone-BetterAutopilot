using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using Il2CppInterop.Runtime;
using Il2CppInterop.Runtime.InteropTypes.Arrays;
using UnityEngine;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot
{
    /// <summary>
    /// 连接 ZED ZONE（Unity IL2CPP）与纯 C# 统一驾驶内核的薄适配层：
    /// 1. 将游戏坐标系与转向正负号对齐到内核（游戏 steeringFloat 右转为正，内核为左转逆时针正）；
    /// 2. 按需更新局部碰撞地图，每个物理步直接检查车辆扫掠范围；
    /// 3. 直接接管前向巡航、限速制动与倒挡机动，避免原版 ApplySpeed 无法倒车和状态机互相抢舵。
    /// </summary>
    internal static class UnityAutopilotBridge
    {
        private const int VanillaUnreachableTextId = 0xDC454;
        private const float BroadScanSizeM = 76f;
        private const float DefaultMoveRescanDistM = 3.5f;
        private static readonly string[] StateLabels = Enum.GetNames<DriveState>();

        private sealed class DriveSession
        {
            public DriveBrain Brain;
            public VehicleSpec Spec;
            public readonly LocalFineGrid FineGrid = new LocalFineGrid();
            public float LastSteerCmd, LastShieldDistance = float.PositiveInfinity;
            public float LastTargetSpeed;

            public AutopilotRouteData CoreRoute;
            public IntPtr RoutePtr;
            public int RouteVersion;
            public int RouteCount;
            public bool HasGoal;
            public Vec2 Goal;

            public bool HasScanned;
            public Vec2 LastScanPos;
            public float LastScanTime = -100f;
            public float LastDriveTime = -100f;
            public Vec2 LastDrivePos;
            public float LastRadarCheckTime = -100f;
            public Vec2 LastRadarCheckPos;
            public float LastRadarReplanTime = -100f;
            public Vec2 LastRadarReplanPos;
            public long LastWorldCheckRevision = -1;
            public float LastWorldCheckCheckedToS = -1f;
            public bool ActiveRouteIsPartial;
            public float LastUTurnTime = -100f;
            public float ProgressSinceUTurnM;
            public int RecentUTurnCount;
            public float LastLogTime = -100f;
            public float MaxDriveMsInWindow;
            public float MaxScanMsInWindow;
            public bool Active;
            public bool InManualOverride;
        }

        private enum StaticGeomKind : byte
        {
            Ignore = 0,
            Box = 1,
            Complex = 2,
            Zombie = 3
        }

        private readonly struct StaticColliderRecord
        {
            // 活动窗口内持有包装引用，既复用托管包装避免每帧重建终结器，又防止 Boehm GC 在窗口期内回收复用同一原生指针地址
            public readonly Collider2D KeepAliveRef;
            public readonly StaticGeomKind Kind;
            public readonly bool IsHard;
            public readonly bool IsFlimsy;
            public readonly bool IsStructural;
            public readonly bool Remember;
            public readonly ObstacleBox Box;

            public StaticColliderRecord(
                Collider2D keepAliveRef,
                StaticGeomKind kind,
                bool isHard,
                bool isFlimsy,
                bool isStructural,
                bool remember,
                ObstacleBox box)
            {
                KeepAliveRef = keepAliveRef;
                Kind = kind;
                IsHard = isHard;
                IsFlimsy = isFlimsy;
                IsStructural = isStructural;
                Remember = remember;
                Box = box;
            }
        }

        private const int MaxStaticColliderCache = 4096;
        private static readonly Dictionary<IntPtr, StaticColliderRecord> StaticColliderCache = new Dictionary<IntPtr, StaticColliderRecord>(1024);
        private static Vec2 s_staticCacheOrigin;
        private static bool s_hasStaticCacheOrigin;
        private static Il2CppReferenceArray<Collider2D> s_radarHits;

        // 当前驾驶车辆挂接拖车的刚体原生指针缓存（1.1.0+ 房车/集装箱拖挂支持，零每帧堆分配）
        private static readonly IntPtr[] s_towedRbPtrs = new IntPtr[4];
        private static int s_towedRbCount;

        internal static void ClearStaticColliderCache()
        {
            StaticColliderCache.Clear();
            s_hasStaticCacheOrigin = false;
            s_towedRbCount = 0;
        }

        internal static void SyncTowedTrailerRigidbodies(BasicVehicle veh)
        {
            s_towedRbCount = 0;
            if (veh == null) return;

            IntPtr selfPtr = IL2CPP.Il2CppObjectBaseToPtr(veh);
            BasicVehicle cur = veh.towedTrailer;
            int hops = 0;
            while (cur != null && hops < s_towedRbPtrs.Length)
            {
                hops++;
                IntPtr curPtr = IL2CPP.Il2CppObjectBaseToPtr(cur);
                if (curPtr == IntPtr.Zero || curPtr == selfPtr) break;
                var trb = cur.m_rigidbody;
                if (trb != null)
                {
                    IntPtr rbPtr = IL2CPP.Il2CppObjectBaseToPtr(trb);
                    if (rbPtr != IntPtr.Zero)
                    {
                        bool dup = false;
                        for (int i = 0; i < s_towedRbCount; i++)
                        {
                            if (s_towedRbPtrs[i] == rbPtr) { dup = true; break; }
                        }
                        if (dup) break;
                        s_towedRbPtrs[s_towedRbCount++] = rbPtr;
                    }
                }
                cur = cur.towedTrailer;
            }

            var tractor = veh.towedBy;
            if (tractor != null && s_towedRbCount < s_towedRbPtrs.Length)
            {
                var trb = tractor.m_rigidbody;
                if (trb != null)
                {
                    IntPtr rbPtr = IL2CPP.Il2CppObjectBaseToPtr(trb);
                    if (rbPtr != IntPtr.Zero)
                    {
                        bool dup = false;
                        for (int i = 0; i < s_towedRbCount; i++)
                        {
                            if (s_towedRbPtrs[i] == rbPtr) { dup = true; break; }
                        }
                        if (!dup) s_towedRbPtrs[s_towedRbCount++] = rbPtr;
                    }
                }
            }
        }

        internal static bool IsSelfOrTowedRb(Rigidbody2D hitRb, Rigidbody2D selfRb)
        {
            if (hitRb == null) return false;
            if (selfRb != null && hitRb == selfRb) return true;
            if (s_towedRbCount == 0) return false;
            IntPtr hitPtr = IL2CPP.Il2CppObjectBaseToPtr(hitRb);
            if (hitPtr == IntPtr.Zero) return false;
            for (int i = 0; i < s_towedRbCount; i++)
            {
                if (s_towedRbPtrs[i] == hitPtr) return true;
            }
            return false;
        }

        private static bool IsLikelyMovableStaticName(string goName)
        {
            if (string.IsNullOrEmpty(goName)) return false;
            return goName.IndexOf("Door", StringComparison.OrdinalIgnoreCase) >= 0 ||
                   goName.IndexOf("Gate", StringComparison.OrdinalIgnoreCase) >= 0;
        }

        private static bool TryExtractPrimitiveBox(Collider2D col, bool hard, out ObstacleBox boxOut)
        {
            Transform tf = col.transform;
            Vector3 lossy = tf.lossyScale;
            Vector3 right3 = tf.right;
            float headingRad = MathF.Atan2(right3.y, right3.x);

            BoxCollider2D box = col.TryCast<BoxCollider2D>();
            if (box != null)
            {
                Vector2 off = box.offset;
                Vector3 wc = tf.TransformPoint(new Vector3(off.x, off.y, 0f));
                Vector2 sz = box.size;
                float sx = MathF.Abs(sz.x * lossy.x);
                float sy = MathF.Abs(sz.y * lossy.y);
                if (sx >= 0.05f && sy >= 0.05f && sx <= 60f && sy <= 60f)
                {
                    boxOut = new ObstacleBox(new Vec2(wc.x, wc.y), new Vec2(sx, sy), headingRad, hard);
                    return true;
                }
            }

            CircleCollider2D circle = col.TryCast<CircleCollider2D>();
            if (circle != null)
            {
                Vector2 off = circle.offset;
                Vector3 wc = tf.TransformPoint(new Vector3(off.x, off.y, 0f));
                float scaleMax = MathF.Max(MathF.Abs(lossy.x), MathF.Abs(lossy.y));
                float diam = MathF.Max(0.05f, circle.radius * 2f * scaleMax);
                if (diam <= 60f)
                {
                    boxOut = new ObstacleBox(new Vec2(wc.x, wc.y), new Vec2(diam, diam), 0f, hard);
                    return true;
                }
            }

            CapsuleCollider2D cap = col.TryCast<CapsuleCollider2D>();
            if (cap != null)
            {
                Vector2 off = cap.offset;
                Vector3 wc = tf.TransformPoint(new Vector3(off.x, off.y, 0f));
                Vector2 sz = cap.size;
                float sx = MathF.Abs(sz.x * lossy.x);
                float sy = MathF.Abs(sz.y * lossy.y);
                if (sx >= 0.05f && sy >= 0.05f && sx <= 60f && sy <= 60f)
                {
                    boxOut = new ObstacleBox(new Vec2(wc.x, wc.y), new Vec2(sx, sy), headingRad, hard);
                    return true;
                }
            }

            boxOut = default;
            return false;
        }

        private static StaticColliderRecord BuildAndCacheStaticRecord(IntPtr colPtr, Collider2D col, Rigidbody2D selfRb, bool canCache)
        {
            bool isHard = AutopilotSensors.IsHard(col, selfRb);
            if (!isHard)
            {
                var ign = new StaticColliderRecord(col, StaticGeomKind.Ignore, false, false, false, false, default);
                if (canCache && StaticColliderCache.Count < MaxStaticColliderCache)
                    StaticColliderCache[colPtr] = ign;
                return ign;
            }

            bool isFlimsy = false;
            var terrain = col.GetComponentInParent<TerrainObject>();
            if (terrain != null && terrain.attr != null && ModCompat.IsVanillaFlimsyProp(terrain.attr))
                isFlimsy = true;

            bool hardFlag = !isFlimsy;
            bool remember = !isFlimsy;
            StaticColliderRecord rec;
            if (TryExtractPrimitiveBox(col, hardFlag, out ObstacleBox ob))
            {
                bool isStruct = LiveGridDownsampler.IsStructuralDimensions(ob.HalfSize.X * 2f, ob.HalfSize.Y * 2f);
                rec = new StaticColliderRecord(col, StaticGeomKind.Box, hardFlag, isFlimsy, isStruct, remember, ob);
            }
            else
            {
                rec = new StaticColliderRecord(col, StaticGeomKind.Complex, hardFlag, isFlimsy, true, remember, default);
            }

            if (canCache && StaticColliderCache.Count < MaxStaticColliderCache)
                StaticColliderCache[colPtr] = rec;
            return rec;
        }

        private static readonly Dictionary<IntPtr, DriveSession> Sessions = new Dictionary<IntPtr, DriveSession>();
        private static readonly object DestLock = new object();
        private static readonly Dictionary<IntPtr, Vector2> TrackedDestinations = new Dictionary<IntPtr, Vector2>();
        private static readonly Func<Il2CppArrayBase, IntPtr> s_getArrayStartPointer = CreateArrayStartPointerAccessor();
        private static Il2CppReferenceArray<Collider2D> s_broadHits;

        private static Func<Il2CppArrayBase, IntPtr> CreateArrayStartPointerAccessor()
        {
            try
            {
                var getter = typeof(Il2CppArrayBase).GetProperty(
                    "ArrayStartPointer",
                    System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic)?.GetGetMethod(true);
                if (getter != null)
                    return (Func<Il2CppArrayBase, IntPtr>)Delegate.CreateDelegate(typeof(Func<Il2CppArrayBase, IntPtr>), getter);
            }
            catch
            {
                // 若运行时签名变化则自动回退到标准索引访问
            }
            return null;
        }
        private static Il2CppSystem.Collections.Generic.List<RaycastHit2D> s_shieldHits;
        private static ContactFilter2D s_obstacleFilter;
        private static Il2CppSystem.Collections.Generic.List<Bounds> s_shapeBounds;
        // 主线程全局复用同一份 LocalHybridAStar（约 4.2MB），避免每次换车或首次脱困在 FixedUpdate 内触发大数组 LOH 分配
        private static LocalHybridAStar s_sharedHybrid;

        private static readonly object ReplanCtxLock = new object();
        private static AutopilotRouteData s_activeRoute;
        private static Vec2 s_activeGoal;
        private static Vec2 s_activeForward;
        private static float s_activeProgressS;
        private static int s_activeRecentUTurns;
        private static bool s_hasActiveRoute;
        private static bool s_pendingForceReplace;
        private static long s_forceReplaceUntilTicks;
        private static bool s_activeEmergency;
        private static bool s_activeIsPartial;
        private static bool s_lastPlannedIsPartial;
        private static long s_lastPlannedWorldRev;
        private static Vec2 s_lastPlannedGoal;
        private static int s_lastPlannedPtCount;
        private static float s_lastPlannedEstSec;
        private static bool s_lastPlannedAllowBreakable;

        /// <summary>
        /// 供世界空间 AR 路径渲染与顶部 AI 状态面板只读消费的零 GC 遥测快照：
        /// 仅在 TryDrive 物理步末尾原位覆盖预分配缓冲区，绝不参与任何驾驶或寻路逻辑。
        /// </summary>
        internal sealed class VisualTelemetrySnapshot
        {
            public bool Active;
            public bool HasRoute;
            public IntPtr AutopilotPtr;
            public VehicleAutopilot AutopilotRef;
            public BasicVehicle VehicleRef;
            public Vec2 VehiclePos;
            public float HeadingRad;
            public float VehicleLength;
            public float VehicleWidth;
            public float CurrentSpeedMps;
            public float TargetSpeedMps;
            public float TopSpeedMps;
            public float SteerCmd;
            public DriveState State;
            public SpeedCapReason CapReason;
            public bool ShieldCapped;
            public bool EmergencyBrake;
            public bool IsHumanYield;
            public float ShieldFreeDistM;
            public bool UnreadyChunkCapped;
            public bool AllowBreakableEscape;
            public bool IsFenceRunup;
            public bool IsFenceRamBoost;
            public bool IsReversingPath;
            public bool ReplanPending;
            public bool InManualOverride;
            public float LastRadarReplanTime;
            public float OffRouteDistanceM;
            public float MinClearanceM;
            public float CorridorMaxOffsetM;
            public byte RoadTier;
            public float RemainingDistanceM;
            public float TotalRouteLengthM;
            public float EstimatedRemainingSec;
            public Vec2 Goal;
            public float LastUpdateTime;
            public int RouteVersion;

            public int LocalPointCount;
            public readonly Vec2[] LocalPoints = new Vec2[64];
            public int GlobalAheadCount;
            public readonly Vec2[] GlobalAheadPoints = new Vec2[32];

            public void Clear()
            {
                Active = false;
                HasRoute = false;
                AutopilotPtr = IntPtr.Zero;
                AutopilotRef = null;
                VehicleRef = null;
                LocalPointCount = 0;
                GlobalAheadCount = 0;
                InManualOverride = false;
                ReplanPending = false;
                ShieldCapped = false;
                EmergencyBrake = false;
                IsHumanYield = false;
                UnreadyChunkCapped = false;
                AllowBreakableEscape = false;
                IsFenceRunup = false;
                IsFenceRamBoost = false;
                IsReversingPath = false;
                ShieldFreeDistM = float.PositiveInfinity;
            }
        }

        internal static readonly VisualTelemetrySnapshot VisualTelemetry = new VisualTelemetrySnapshot();

        internal static void ClearVisualTelemetry()
        {
            VisualTelemetry.Clear();
        }

        internal static void NotifyPlannedDuration(Vector2 goal, int ptCount, float estSeconds, bool allowBreakableCrossing = false, bool isPartial = false, long worldRevision = 0)
        {
            lock (ReplanCtxLock)
            {
                s_lastPlannedGoal = new Vec2(goal.x, goal.y);
                s_lastPlannedPtCount = ptCount;
                s_lastPlannedEstSec = estSeconds;
                s_lastPlannedAllowBreakable = allowBreakableCrossing;
                s_lastPlannedIsPartial = isPartial;
                s_lastPlannedWorldRev = worldRevision;
            }
        }

        private static float ConsumePlannedDuration(Vec2 goal, int ptCount, out bool allowBreakableCrossing, out bool isPartial, out long worldRevision)
        {
            lock (ReplanCtxLock)
            {
                if (s_lastPlannedPtCount == ptCount &&
                    s_lastPlannedEstSec > 0f &&
                    (goal - s_lastPlannedGoal).LengthSquared <= 25f)
                {
                    allowBreakableCrossing = s_lastPlannedAllowBreakable;
                    isPartial = s_lastPlannedIsPartial;
                    worldRevision = s_lastPlannedWorldRev;
                    return s_lastPlannedEstSec;
                }
                allowBreakableCrossing = false;
                isPartial = false;
                worldRevision = 0;
                return 0f;
            }
        }

        private static void UpdateActiveRouteSnapshot(Vec2 goal, AutopilotRouteData route, float progressS, Vec2 forward, bool emergency, int recentUTurns, bool isPartial)
        {
            lock (ReplanCtxLock)
            {
                s_activeGoal = goal;
                s_activeRoute = route;
                s_activeProgressS = progressS;
                s_activeForward = forward;
                s_activeEmergency = emergency;
                s_activeRecentUTurns = recentUTurns;
                s_activeIsPartial = isPartial;
                s_hasActiveRoute = route != null;
            }
        }

        internal static float GetBackwardsPenaltySecForGoal(Vector2 goal)
        {
            lock (ReplanCtxLock)
            {
                if (!s_hasActiveRoute || (new Vec2(goal.x, goal.y) - s_activeGoal).LengthSquared > 9f)
                    return 24.0f;
                if (s_activeRecentUTurns >= 2) return 135.0f;
                if (s_activeRecentUTurns == 1) return 75.0f;
                return 24.0f;
            }
        }

        internal static void RecordReplanRequest(Vec2 goal, bool forceReplace)
        {
            lock (ReplanCtxLock)
            {
                s_activeGoal = goal;
                if (forceReplace)
                {
                    s_pendingForceReplace = true;
                    s_forceReplaceUntilTicks = Stopwatch.GetTimestamp() + (long)(3.5 * Stopwatch.Frequency);
                }
            }
        }

        private static void ClearForceReplace()
        {
            lock (ReplanCtxLock)
            {
                s_pendingForceReplace = false;
                s_forceReplaceUntilTicks = 0L;
            }
        }

        private static void ClearActiveRouteSnapshot()
        {
            lock (ReplanCtxLock)
            {
                s_hasActiveRoute = false;
                s_activeRoute = null;
                s_activeProgressS = 0f;
                s_activeForward = default;
                s_pendingForceReplace = false;
                s_forceReplaceUntilTicks = 0L;
                s_activeEmergency = false;
                s_activeIsPartial = false;
                s_activeRecentUTurns = 0;
            }
        }

        internal static bool HasActiveRouteForGoal(Vector2 goal)
        {
            lock (ReplanCtxLock)
            {
                return s_hasActiveRoute && s_activeRoute != null &&
                       (new Vec2(goal.x, goal.y) - s_activeGoal).LengthSquared <= 9f;
            }
        }

        internal static bool TryGetActiveReplanContext(
            Vector2 goal,
            out AutopilotRouteData activeRoute,
            out float progressS,
            out Vec2 activeForward,
            out bool forceReplace,
            out bool activeIsPartial)
        {
            lock (ReplanCtxLock)
            {
                if (!s_hasActiveRoute || s_activeRoute == null ||
                    (new Vec2(goal.x, goal.y) - s_activeGoal).LengthSquared > 9f)
                {
                    activeRoute = null;
                    progressS = 0f;
                    activeForward = default;
                    forceReplace = false;
                    activeIsPartial = false;
                    return false;
                }

                activeRoute = s_activeRoute;
                progressS = s_activeProgressS;
                activeForward = s_activeForward;
                bool forceStillValid = s_pendingForceReplace && Stopwatch.GetTimestamp() <= s_forceReplaceUntilTicks;
                if (!forceStillValid)
                    s_pendingForceReplace = false;
                forceReplace = forceStillValid || s_activeEmergency;
                activeIsPartial = s_activeIsPartial;
                return true;
            }
        }

        private static bool IsFiniteVector(Vector2 v)
        {
            return !float.IsNaN(v.x) && !float.IsInfinity(v.x) &&
                   !float.IsNaN(v.y) && !float.IsInfinity(v.y);
        }

        internal static void RecordDestination(VehicleAutopilot ap, Vector2 world)
        {
            if (ap == null || !IsFiniteVector(world)) return;
            IntPtr ptr = IL2CPP.Il2CppObjectBaseToPtr(ap);
            if (ptr == IntPtr.Zero) return;

            lock (DestLock)
            {
                TrackedDestinations[ptr] = world;
            }
        }

        internal static bool TryGetDestination(VehicleAutopilot ap, out Vector2 dest)
        {
            if (ap == null)
            {
                dest = Vector2.zero;
                return false;
            }

            IntPtr ptr = IL2CPP.Il2CppObjectBaseToPtr(ap);
            if (ptr != IntPtr.Zero)
            {
                lock (DestLock)
                {
                    if (TrackedDestinations.TryGetValue(ptr, out Vector2 tracked) && IsFiniteVector(tracked))
                    {
                        dest = tracked;
                        return true;
                    }
                }
            }

            // 没有挂钩记录时，以已安装路线的终点为准。
            var r = ap.route;
            if (r != null)
            {
                Vector2 routeDest = r.destination;
                if (IsFiniteVector(routeDest))
                {
                    dest = routeDest;
                    return true;
                }
            }

            dest = Vector2.zero;
            return false;
        }

        /// <summary>
        /// 玩家按 WASD 手动介入时原版调用 ReleaseControl：仅标记手动接管状态并清掉瞬态舵角/护盾缓存，
        /// 严禁清空 CoreRoute / Goal / Active，确保松手恢复自动时 OnResumeFromManual 与偏航重算正常触发。
        /// </summary>
        internal static void OnManualRelease(VehicleAutopilot ap)
        {
            if (ap == null) return;
            IntPtr ptr = IL2CPP.Il2CppObjectBaseToPtr(ap);
            if (ptr == IntPtr.Zero) return;

            if (Sessions.TryGetValue(ptr, out var existing))
            {
                existing.InManualOverride = true;
                existing.HasScanned = false;
                existing.LastSteerCmd = existing.LastTargetSpeed = 0f;
                existing.LastShieldDistance = float.PositiveInfinity;
                if (VisualTelemetry.Active && VisualTelemetry.AutopilotPtr == ptr)
                {
                    VisualTelemetry.InManualOverride = true;
                    VisualTelemetry.LastUpdateTime = Time.time;
                }
            }
        }

        /// <summary>
        /// 原版 FixedUpdate 在玩家松手恢复自动的同一帧可能内联发起 StartPlan（早于 TryDrive 执行）；
        /// 若检测到刚从手动接管切回，自动放行此次重算替换并清理远离旧堵点的历史惩罚格。
        /// </summary>
        internal static void NotifyStartPlanFromVanilla(VehicleAutopilot ap, bool hasGoal, Vector2 goalPos, Vector2 startPos)
        {
            if (ap == null || !hasGoal) return;
            IntPtr ptr = IL2CPP.Il2CppObjectBaseToPtr(ap);
            if (ptr == IntPtr.Zero || !Sessions.TryGetValue(ptr, out var session)) return;

            bool recentManual = session.InManualOverride ||
                                (session.Active && (Time.time - session.LastDriveTime) > 0.25f);
            if (!recentManual) return;

            RecordReplanRequest(new Vec2(goalPos.x, goalPos.y), forceReplace: true);
            if (session.Brain != null && ap.penaltyCells != null && ap.penaltyCells.Count > 0)
            {
                Vec2 jam = session.Brain.JammedPosition;
                if ((new Vec2(startPos.x, startPos.y) - jam).LengthSquared > 100f)
                    ap.penaltyCells.Clear();
            }
        }

        internal static void Cleanup(VehicleAutopilot ap, bool removeEntry)
        {
            if (ap == null) return;
            IntPtr ptr = IL2CPP.Il2CppObjectBaseToPtr(ap);
            if (ptr == IntPtr.Zero) return;

            if (Sessions.TryGetValue(ptr, out var existing) && existing.Active)
                ClearActiveRouteSnapshot();

            if (VisualTelemetry.AutopilotPtr == ptr)
            {
                VisualTelemetry.Clear();
                AutopilotOverlay.HideImmediate();
            }

            if (removeEntry)
            {
                Sessions.Remove(ptr);
                lock (DestLock)
                {
                    TrackedDestinations.Remove(ptr);
                }
                return;
            }

            if (existing != null)
            {
                existing.Active = false;
                existing.HasScanned = false;
                existing.CoreRoute = null;
                existing.RoutePtr = IntPtr.Zero;
                existing.HasGoal = false;
                existing.LastSteerCmd = existing.LastTargetSpeed = 0;
                existing.LastShieldDistance = float.PositiveInfinity;
            }
        }

        internal static bool TryDrive(VehicleAutopilot ap)
        {
            if (ap == null) return false;

            try
            {
                var veh = ap.vehicle;
                var handler = veh != null ? veh.vehicleCollisionHandler : null;
                var rb = veh != null ? veh.m_rigidbody : null;
                var route = ap.route;
                if (veh == null || handler == null || rb == null || route == null ||
                    route.points == null || route.points.Count < 2)
                {
                    return false;
                }

                SyncTowedTrailerRigidbodies(veh);

                IntPtr apPtr = IL2CPP.Il2CppObjectBaseToPtr(ap);
                if (apPtr == IntPtr.Zero) return false;

                if (!Sessions.TryGetValue(apPtr, out var session))
                {
                    session = new DriveSession();
                    Sessions[apPtr] = session;
                }

                bool verbose = Plugin.VerboseLog != null && Plugin.VerboseLog.Value;
                long driveStartTicks = verbose ? Stopwatch.GetTimestamp() : 0L;

                float now = Time.time;
                float dt = Mathf.Clamp(Time.fixedDeltaTime, 0.005f, 0.05f);

                Vector3 p3 = handler.transform.position;
                Vec2 pos = new Vec2(p3.x, p3.y);

                Vector3 r3 = handler.transform.right;
                Vector2 fwd2 = new Vector2(r3.x, r3.y);
                if (fwd2.sqrMagnitude > 1e-6f) fwd2.Normalize();
                else fwd2 = Vector2.right;

                float headingRad = MathF.Atan2(fwd2.y, fwd2.x);
                float signedFwdSpeed = Vector2.Dot(rb.velocity, fwd2);

                // 游戏侧 steeringFloat 与 slewedSteer 为顺时针右转为正，内核统一使用逆时针左转为正。
                float coreSlewedSteer = Mathf.Clamp(-veh.slewedSteer, -1f, 1f);
                Pose2D pose = new Pose2D(pos, headingRad, signedFwdSpeed, coreSlewedSteer);

                if (session.Brain == null)
                    InitializeBrain(session, ap, veh, Mathf.Max(2f, ResolveVehicleTopSpeed(veh, ap)));
                float topSpeed = session.Spec.MaxSpeed;

                IntPtr routePtr = IL2CPP.Il2CppObjectBaseToPtr(route);

                Vector2 destUnity;
                if (!TryGetDestination(ap, out destUnity))
                {
                    if (session.HasGoal && routePtr == session.RoutePtr)
                        destUnity = new Vector2(session.Goal.X, session.Goal.Y);
                    else
                        destUnity = route.destination;
                }
                Vec2 destCore = new Vec2(destUnity.x, destUnity.y);

                if (!session.HasGoal || (destCore - session.Goal).LengthSquared > 1.0f)
                {
                    session.Brain.SetDestination(destCore);
                    session.Goal = destCore;
                    session.HasGoal = true;
                    session.RoutePtr = IntPtr.Zero;
                    session.RouteVersion = -1;
                    session.RouteCount = 0;
                    session.HasScanned = false;
                    session.RecentUTurnCount = 0;
                    session.ProgressSinceUTurnM = 0f;
                    session.LastUTurnTime = -100f;
                }

                bool routeChanged =
                    routePtr != session.RoutePtr ||
                    route.version != session.RouteVersion ||
                    route.Count != session.RouteCount ||
                    session.CoreRoute == null;

                if (routeChanged)
                {
                    float estSec = ConsumePlannedDuration(destCore, route.Count, out bool allowBreakableCrossing, out bool isPartial, out long plannedWorldRev);
                    AutopilotRouteData coreRoute = ConvertRoute(route, estSec, allowBreakableCrossing);
                    if (coreRoute == null) return false;

                    // 同目标行驶中重算若触发 180° 折返，记录折返防抖计数以逐级抬高再次掉头门槛，杜绝死胡同/密林两头往返震荡
                    if (session.CoreRoute != null && session.Active)
                    {
                        Vec2 newChord = coreRoute.PointAt(MathF.Min(18f, coreRoute.Length * 0.5f)) - pos;
                        bool reversed = newChord.LengthSquared > 9f &&
                            Vec2.Dot(new Vec2(fwd2.x, fwd2.y), newChord.Normalized) < -0.35f;
                        if (reversed)
                        {
                            session.RecentUTurnCount = (now - session.LastUTurnTime) <= 60f
                                ? Math.Min(3, session.RecentUTurnCount + 1)
                                : 1;
                            session.LastUTurnTime = now;
                            session.ProgressSinceUTurnM = 0f;
                        }
                    }

                    session.CoreRoute = coreRoute;
                    session.ActiveRouteIsPartial = isPartial;
                    // 若后台寻路期间有新区块刚落盘/加载，保留旧版本号以便巡航首帧立刻复核受影响段
                    session.LastWorldCheckRevision = plannedWorldRev > 0 ? plannedWorldRev : -1;
                    session.LastWorldCheckCheckedToS = plannedWorldRev > 0 ? coreRoute.Length : -1f;
                    session.Brain.InstallRoute(coreRoute, coreRoute.Goal, pose);
                    session.RoutePtr = routePtr;
                    session.RouteVersion = route.version;
                    session.RouteCount = route.Count;
                    session.InManualOverride = false;
                    ClearForceReplace();
                }
                else if (session.InManualOverride || (session.Active && (now - session.LastDriveTime) > 0.25f))
                {
                    // 原版 FixedUpdate 会在松手恢复时内联清标志而不一定调用 OnResumeFromManual，
                    // 此处统一捕获手动接管恢复：清掉旧揉库状态，一旦偏离原路或改向立即无停顿后台重算。
                    bool explicitRelease = session.InManualOverride;
                    session.InManualOverride = false;
                    if (explicitRelease || (now - session.LastDriveTime) > 0.45f ||
                        (pos - session.LastDrivePos).LengthSquared > 2.25f)
                    {
                        HandleManualInterventionCore(ap, session, pose, destCore, fwd2);
                    }
                }

                session.LastDriveTime = now;
                session.LastDrivePos = pos;

                bool inManeuver = session.Brain.State == DriveState.LocalManeuver;
                float rescanInterval = inManeuver ? 0.12f : 0.25f;
                SafetyShieldResult preShield = EvaluateSafetyShield(pose, session.Spec, rb,
                    session.LastSteerCmd, session.LastTargetSpeed, session.Brain.AllowBreakableEscape);
                bool closerHit = preShield.HitDetected && preShield.FreeDistM < session.LastShieldDistance - 0.25f;
                if (!session.HasScanned ||
                    (pos - session.LastScanPos).LengthSquared >= DefaultMoveRescanDistM * DefaultMoveRescanDistM ||
                    (now - session.LastScanTime) >= rescanInterval ||
                    closerHit && now - session.LastScanTime >= 0.08f)
                {
                    long scanStartTicks = verbose ? Stopwatch.GetTimestamp() : 0L;
                    ScanLocalFineGrid(session.FineGrid, pos, rb, pose.Speed);
                    if (verbose)
                    {
                        float scanMs = (float)((Stopwatch.GetTimestamp() - scanStartTicks) * 1000.0 / Stopwatch.Frequency);
                        if (scanMs > session.MaxScanMsInWindow) session.MaxScanMsInWindow = scanMs;
                    }
                    session.HasScanned = true;
                    session.LastScanPos = pos;
                    session.LastScanTime = now;
                    session.LastShieldDistance = preShield.HitDetected ? preShield.FreeDistM : float.PositiveInfinity;
                }

                DriveCommand cmd = session.Brain.Update(pose, session.FineGrid, dt, preShield, replanPending: ap.planTask != null, roadGrid: GlobalOptimalPlanner.CurrentGrid);

                if (session.RecentUTurnCount > 0)
                {
                    if (signedFwdSpeed > 1.0f)
                        session.ProgressSinceUTurnM += signedFwdSpeed * dt;
                    if ((now - session.LastUTurnTime) > 45f && session.ProgressSinceUTurnM > 80f)
                    {
                        session.RecentUTurnCount = 0;
                        session.ProgressSinceUTurnM = 0f;
                    }
                }

                // 保持原版路线索引与进度同步，确保小地图和 HUD 剩余距离显示准确。
                ap.routeIndex = route.Project(new Vector2(pos.X, pos.Y), ap.routeIndex, 6, 60, out _, out float projS);
                ap.routeS = projS;
                UpdateActiveRouteSnapshot(destCore, session.CoreRoute, session.Brain.RouteProgress,
                    new Vec2(fwd2.x, fwd2.y),
                    session.Brain.IsOffRoute || (session.Brain.ForwardPathBlocked && session.Brain.State != DriveState.Cruising),
                    session.RecentUTurnCount,
                    session.ActiveRouteIsPartial);

                // FixedUpdate 在 CurrentState == Recovering 时会强制跳转原版 UpdateRecovery，因此始终保持 Driving。
                ap.CurrentState = VehicleAutopilot.State.Driving;
                ap.controlling = true;

                if (cmd.Arrived)
                {
                    HoldStopped(veh);
                    ClearActiveRouteSnapshot();
                    session.CoreRoute = null;
                    session.Active = false;
                    if (VisualTelemetry.AutopilotPtr == apPtr)
                    {
                        VisualTelemetry.Clear();
                        AutopilotOverlay.HideImmediate();
                    }
                    Plugin.LogVerbose($"[Drive] Arrived at ({pos.X:F1},{pos.Y:F1})");
                    ap.Arrive();
                    return true;
                }

                if (cmd.Failed)
                {
                    HoldStopped(veh);
                    ClearActiveRouteSnapshot();
                    session.CoreRoute = null;
                    session.Active = false;
                    if (VisualTelemetry.AutopilotPtr == apPtr)
                    {
                        VisualTelemetry.Clear();
                        AutopilotOverlay.HideImmediate();
                    }
                    Plugin.LogVerbose($"[Drive] Failed at ({pos.X:F1},{pos.Y:F1})");
                    ap.Fail(VanillaUnreachableTextId);
                    return true;
                }

                if (cmd.RequestGlobalReplan)
                {
                    if (ap.planTask == null)
                    {
                        if (cmd.ShouldPenalizeJam && ap.penaltyCells != null)
                        {
                            Vec2 jam = session.Brain.JammedPosition;
                            Vector2 jam2 = new Vector2(jam.X, jam.Y);
                            int cellIdx = AutopilotRoutePlanner.CellIndexOf(jam2);
                            if (cellIdx >= 0) ap.penaltyCells.Add(cellIdx);
                            // 同步标记前格 3.5m；同一受阻袋口连续第 2 次以上失败时同步补标左右 4m 与前方 7m，
                            // 让全局规划一次绕离密林死袋口，杜绝在 6m 内原地连环重算扭动。
                            int aheadIdx = AutopilotRoutePlanner.CellIndexOf(jam2 + fwd2 * 3.5f);
                            if (aheadIdx >= 0 && aheadIdx != cellIdx) ap.penaltyCells.Add(aheadIdx);
                            if (session.Brain.JamSeverity >= 2)
                            {
                                Vector2 left2 = new Vector2(-fwd2.y, fwd2.x);
                                int lIdx = AutopilotRoutePlanner.CellIndexOf(jam2 + left2 * 4.0f);
                                int rIdx = AutopilotRoutePlanner.CellIndexOf(jam2 - left2 * 4.0f);
                                int farIdx = AutopilotRoutePlanner.CellIndexOf(jam2 + fwd2 * 7.0f);
                                if (lIdx >= 0) ap.penaltyCells.Add(lIdx);
                                if (rIdx >= 0) ap.penaltyCells.Add(rIdx);
                                if (farIdx >= 0) ap.penaltyCells.Add(farIdx);
                            }
                        }
                        LivePhysicsScanner.InvalidateLatestMap();
                        RecordReplanRequest(destCore, cmd.ShouldPenalizeJam || session.Brain.IsOffRoute);
                        WorldKnowledgeCache.EnsureInitialized();
                        if (Plugin.VerboseLog != null && Plugin.VerboseLog.Value)
                            Plugin.LogVerbose($"[Drive] Requesting global replan near {session.Brain.JammedPosition} (penalize={cmd.ShouldPenalizeJam})");
                        ap.nextBackgroundReplanTime = 0f;
                        ap.StartBackgroundReplan();
                    }
                }
                else if (session.Brain.State == DriveState.Cruising &&
                         !session.Brain.IsOffRoute &&
                         ap.planTask == null &&
                         session.CoreRoute != null)
                {
                    bool triggeredWorldReplan = CheckForwardWorldHardRadar(ap, session, destCore);
                    if (!triggeredWorldReplan &&
                        MathF.Abs(pose.Speed) >= 1.5f &&
                        (session.CoreRoute.Length - session.Brain.RouteProgress) > 18f)
                    {
                        // 前方 16–56m 已加载区块物理预检雷达：整条横截面无绕行通道时在巡航中后台提前重算
                        CheckForwardRouteRadar(ap, session, pos, destCore, rb, now);
                    }
                }

                float targetSpeed = cmd.TargetSpeed;
                bool emergencyBrake = cmd.EmergencyBrake;
                bool shieldCapped = false;
                bool isHumanYield = preShield.IsHuman;
                float shieldFreeDist = preShield.HitDetected ? preShield.FreeDistM : float.PositiveInfinity;
                bool unreadyCapped = false;
                if (MathF.Abs(targetSpeed) >= 0.20f && (cmd.DebugState == DriveState.LocalManeuver || preShield.HitDetected ||
                    MathF.Abs(cmd.SteerCmd - session.LastSteerCmd) > 0.12f ||
                    targetSpeed * session.LastTargetSpeed <= 0))
                {
                    SafetyShieldResult verified = EvaluateSafetyShield(pose, session.Spec, rb,
                        cmd.SteerCmd, targetSpeed, cmd.AllowBreakable);
                    if (verified.HitDetected)
                    {
                        isHumanYield |= verified.IsHuman;
                        if (verified.FreeDistM < shieldFreeDist) shieldFreeDist = verified.FreeDistM;
                        float nextSpd = verified.IsHuman ? 0 :
                            MathF.CopySign(MathF.Min(MathF.Abs(targetSpeed), verified.MaxSafeSpeed), targetSpeed);
                        bool realShieldCap = verified.EmergencyBrake || verified.FreeDistM < 5.5f ||
                            MathF.Abs(nextSpd) < MathF.Abs(targetSpeed) - 0.65f;
                        if (realShieldCap)
                            shieldCapped = true;
                        targetSpeed = nextSpd;
                        emergencyBrake |= verified.EmergencyBrake;
                    }
                }
                float unreadyCap = Plugin.UnreadyChunkSpeed != null
                    ? Math.Clamp(Plugin.UnreadyChunkSpeed.Value, 4f, 16f)
                    : Math.Max(4f, ap.unreadyChunkSpeed);
                if (targetSpeed > unreadyCap)
                {
                    var mapCtrl = MapController.instance;
                    if (mapCtrl != null)
                    {
                        Vector2 p2 = new Vector2(pos.X, pos.Y);
                        if (!mapCtrl.IsChunkReadyForPhysics(p2 + fwd2 * 16f) ||
                            !mapCtrl.IsChunkReadyForPhysics(p2 + fwd2 * 28f))
                        {
                            targetSpeed = unreadyCap;
                            unreadyCapped = true;
                        }
                    }
                }

                float gameSteer = Mathf.Clamp(-cmd.SteerCmd, -1f, 1f);
                ap.steerOut = gameSteer;
                veh.steeringFloat = gameSteer;

                ApplyLongitudinalCommand(veh, targetSpeed, signedFwdSpeed, topSpeed, emergencyBrake);

                ap.lastTargetSpeed = targetSpeed;
                ap.speedLimit = StateLabels[(int)cmd.DebugState];
                session.LastSteerCmd = cmd.SteerCmd;
                if (MathF.Abs(cmd.TargetSpeed) >= 0.2f) session.LastTargetSpeed = cmd.TargetSpeed;
                session.Active = true;

                UpdateVisualTelemetry(
                    apPtr, ap, veh, session, pos, headingRad, pose.SlewedSteer, signedFwdSpeed, targetSpeed, topSpeed,
                    cmd, shieldCapped, emergencyBrake, isHumanYield, shieldFreeDist, unreadyCapped,
                    ap.planTask != null, now);

                if (verbose)
                {
                    float driveMs = (float)((Stopwatch.GetTimestamp() - driveStartTicks) * 1000.0 / Stopwatch.Frequency);
                    if (driveMs > session.MaxDriveMsInWindow) session.MaxDriveMsInWindow = driveMs;
                    if ((now - session.LastLogTime) >= 1.5f)
                    {
                        session.LastLogTime = now;
                        Plugin.LogVerbose(
                            $"[Drive] state={cmd.DebugState}, pos=({pos.X:F0},{pos.Y:F0}), spd={signedFwdSpeed:F1}->{targetSpeed:F1} [{(shieldCapped ? "PostShield" : cmd.CapReason.ToString())}{(emergencyBrake ? "+EBRK" : "")}], " +
                            $"steer={gameSteer:F2}, off={session.Brain.OffRouteDistance:F1}m, obs={session.FineGrid.ObstacleCount}+{session.FineGrid.StampedCount}, " +
                            $"brainS={session.Brain.RouteProgress:F0}, apS={ap.routeS:F0}/{route.Length:F0}, maxMs={session.MaxDriveMsInWindow:F1}/{session.MaxScanMsInWindow:F1}");
                        session.MaxDriveMsInWindow = 0f;
                        session.MaxScanMsInWindow = 0f;
                    }
                }

                return true;
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("drive", ex);
                return false;
            }
        }

        internal static void OnResumeFromManual(VehicleAutopilot ap)
        {
            if (ap == null || !ap.HasLocalDriver()) return;
            try
            {
                IntPtr apPtr = IL2CPP.Il2CppObjectBaseToPtr(ap);
                if (apPtr == IntPtr.Zero || !Sessions.TryGetValue(apPtr, out var session)) return;
                if (session.Brain == null || session.CoreRoute == null) return;

                var veh = ap.vehicle;
                var handler = veh?.vehicleCollisionHandler;
                var rb = veh?.m_rigidbody;
                if (handler == null || rb == null) return;

                Vector3 p3 = handler.transform.position;
                Vector3 r3 = handler.transform.right;
                Vector2 fwd2 = new Vector2(r3.x, r3.y);
                if (fwd2.sqrMagnitude > 1e-6f) fwd2.Normalize();
                else fwd2 = Vector2.right;

                Pose2D pose = new Pose2D(
                    new Vec2(p3.x, p3.y),
                    MathF.Atan2(fwd2.y, fwd2.x),
                    Vector2.Dot(rb.velocity, fwd2),
                    Mathf.Clamp(-veh.slewedSteer, -1f, 1f));

                if (!TryGetDestination(ap, out Vector2 destUnity))
                    destUnity = new Vector2(session.Goal.X, session.Goal.Y);

                HandleManualInterventionCore(ap, session, pose, new Vec2(destUnity.x, destUnity.y), fwd2);
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("resume_from_manual", ex);
            }
        }

        private static readonly float[] RadarSideOffsetsM = { -4.8f, -3.2f, -1.6f, 1.6f, 3.2f, 4.8f };
        private static readonly float[] RadarOffroadSideOffsetsM = { -8.0f, -6.4f, -4.8f, -3.2f, -1.6f, 1.6f, 3.2f, 4.8f, 6.4f, 8.0f };

        private static void HandleManualInterventionCore(
            VehicleAutopilot ap,
            DriveSession session,
            Pose2D pose,
            Vec2 destCore,
            Vector2 fwd2)
        {
            Vec2 prevJam = session.Brain.JammedPosition;
            session.Brain.OnManualIntervention(pose);
            session.HasScanned = false;
            session.InManualOverride = false;

            if (ap.penaltyCells != null && ap.penaltyCells.Count > 0 &&
                (pose.Pos - prevJam).LengthSquared > 100f)
            {
                ap.penaltyCells.Clear();
            }
            session.RecentUTurnCount = 0;
            session.ProgressSinceUTurnM = 0f;

            bool divergedHeading = false;
            if (session.CoreRoute != null)
            {
                Vec2 routeTan = session.CoreRoute.TangentAt(session.Brain.RouteProgress);
                divergedHeading = Vec2.Dot(new Vec2(fwd2.x, fwd2.y), routeTan) < 0.65f;
            }

            if (session.Brain.OffRouteDistance > 5.0f || divergedHeading)
            {
                RecordReplanRequest(destCore, forceReplace: true);
                if (ap.planTask == null)
                {
                    LivePhysicsScanner.InvalidateLatestMap();
                    WorldKnowledgeCache.EnsureInitialized();
                    if (Plugin.VerboseLog != null && Plugin.VerboseLog.Value)
                        Plugin.LogVerbose($"[ManualResume] GPS auto-reroute triggered (off={session.Brain.OffRouteDistance:F1}m, headingDiv={divergedHeading}, spd={pose.Speed:F1}).");
                    ap.nextBackgroundReplanTime = 0f;
                    ap.StartBackgroundReplan();
                }
            }
        }

        /// <summary>
        /// 当世界静态缓存出现新加载区块或大门状态变更（Revision 递增），或车辆驶入当前版本尚未复核的远端路段时，
        /// 增量复核前方 12–112m 路线截面是否撞上新揭露的建筑/实墙：每版本每段仅扫描一次、不写入动态惩罚格，
        /// 既保证 112m 外先落盘的建筑在驶近时必然被发现，又不引发重复扫描或连环重算。
        /// </summary>
        private static bool CheckForwardWorldHardRadar(VehicleAutopilot ap, DriveSession session, Vec2 destCore)
        {
            var coreRoute = session.CoreRoute;
            float progress = session.Brain.RouteProgress;
            float windowEndS = MathF.Min(coreRoute.Length - 6f, progress + 112f);
            long curRev = WorldKnowledgeCache.CurrentRevision;

            bool revChanged = curRev != session.LastWorldCheckRevision;
            if (!revChanged && windowEndS <= session.LastWorldCheckCheckedToS + 8f)
                return false;

            WorldKnowledgeSnapshot worldSnap = WorldKnowledgeCache.TryGetSnapshot();
            if (worldSnap == null)
            {
                session.LastWorldCheckRevision = curRev;
                session.LastWorldCheckCheckedToS = coreRoute.Length;
                return false;
            }

            if (worldSnap.Revision != session.LastWorldCheckRevision)
            {
                session.LastWorldCheckRevision = worldSnap.Revision;
                session.LastWorldCheckCheckedToS = -1f;
            }

            // 回退 4m 重叠避免野外双连格判定跨窗漏报
            float startS = session.LastWorldCheckCheckedToS > 0f
                ? MathF.Max(progress + 12f, session.LastWorldCheckCheckedToS - 4f)
                : progress + 12f;
            float endS = windowEndS;
            if (endS <= startS)
            {
                session.LastWorldCheckCheckedToS = MathF.Max(session.LastWorldCheckCheckedToS, endS);
                return false;
            }

            session.LastWorldCheckCheckedToS = endS;

            if (!GlobalOptimalCore.IsRouteBlockedByWorldHard(
                coreRoute, startS, endS, worldSnap, GlobalOptimalPlanner.CurrentGrid,
                out float blockedDist, out Vec2 blockedPos))
                return false;

            LivePhysicsScanner.InvalidateLatestMap();
            RecordReplanRequest(destCore, forceReplace: true);
            WorldKnowledgeCache.EnsureInitialized();
            if (Plugin.VerboseLog != null && Plugin.VerboseLog.Value)
                Plugin.LogVerbose($"[WorldRadar] Newly indexed solid structure blocks route {(startS + blockedDist) - progress:F0}m ahead at ({blockedPos.X:F0},{blockedPos.Y:F0}) (rev={worldSnap.Revision}); launching non-blocking replan.");
            ap.nextBackgroundReplanTime = 0f;
            ap.StartBackgroundReplan();
            return true;
        }

        private static void CheckForwardRouteRadar(
            VehicleAutopilot ap,
            DriveSession session,
            Vec2 pos,
            Vec2 destCore,
            Rigidbody2D selfRb,
            float now)
        {
            if ((now - session.LastRadarCheckTime) < 0.30f &&
                (pos - session.LastRadarCheckPos).LengthSquared < 100f)
                return;
            if (session.LastRadarReplanTime > -50f &&
                ((now - session.LastRadarReplanTime) < 3.0f ||
                 (pos - session.LastRadarReplanPos).LengthSquared < 324f))
                return;

            var mapCtrl = MapController.instance;
            if (mapCtrl == null) return;

            session.LastRadarCheckTime = now;
            session.LastRadarCheckPos = pos;

            var coreRoute = session.CoreRoute;
            float startS = session.Brain.RouteProgress + 16f;
            // 将雷达前视收拢至 56m（严格落在 ±72m LiveScan 窗内并留出 >=16m 纵深余量），
            // 确保触发重算时实时扫描已看清障碍两侧与后方，避免卡在 72m 窗边只看到墙头而反复绕边撞墙。
            float endS = MathF.Min(coreRoute.Length - 12f, session.Brain.RouteProgress + 56f);
            if (endS <= startS) return;

            EnsureObstacleFilter();
            s_radarHits ??= new Il2CppReferenceArray<Collider2D>(16);

            // 公路保持 ±4.8m 窄截面单站秒报以提前绕开残骸堆/路障；
            // 野外树林与 LocalPath 同步扩展至 ±8.0m 宽截面，且需连续两站均无通车缝才判定为真堵死（墙体/密林墙），
            // 彻底消除普通稀疏林地里 2–3 棵错开树木触发误重算导致的路线跳变与绕远。
            Vector2 roadProbeSize = new Vector2(2.2f, session.Spec.Width + 0.25f);
            Vector2 offroadProbeSize = new Vector2(1.8f, session.Spec.Width + 0.25f);
            int offroadStreak = 0;

            for (float s = startS; s <= endS; s += 4.0f)
            {
                Vec2 pt = coreRoute.PointAt(s);
                Vector2 ptU = new Vector2(pt.X, pt.Y);
                if (!mapCtrl.IsChunkReadyForPhysics(ptU))
                {
                    offroadStreak = 0;
                    continue;
                }

                bool isOffroad = coreRoute.TierAt(s) == 0;
                Vector2 probeSize = isOffroad ? offroadProbeSize : roadProbeSize;
                float[] sideOffsets = isOffroad ? RadarOffroadSideOffsetsM : RadarSideOffsetsM;

                Vec2 tan = coreRoute.TangentAt(s);
                float angleDeg = MathF.Atan2(tan.Y, tan.X) / VehicleModel.DegToRad;

                if (!IsHardBlockedAtRadarProbe(ptU, probeSize, angleDeg, selfRb))
                {
                    offroadStreak = 0;
                    continue;
                }

                Vec2 left = tan.Left;
                bool hasClearLane = false;
                for (int k = 0; k < sideOffsets.Length; k++)
                {
                    float lat = sideOffsets[k];
                    Vector2 sidePt = new Vector2(pt.X + left.X * lat, pt.Y + left.Y * lat);
                    if (!IsHardBlockedAtRadarProbe(sidePt, probeSize, angleDeg, selfRb))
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

                {
                    session.LastRadarReplanTime = now;
                    session.LastRadarReplanPos = pos;
                    if (ap.penaltyCells != null)
                    {
                        // 雷达已逐一验证整条横截面均无通车缝，同步封堵横向 3 格（约 10m 宽），
                        // 杜绝只封中心单格导致规划器 2.5 秒后仅横移 4m 再次撞上同一面墙/密林。
                        int cellIdx = AutopilotRoutePlanner.CellIndexOf(ptU);
                        if (cellIdx >= 0 && !ap.penaltyCells.Contains(cellIdx))
                            ap.penaltyCells.Add(cellIdx);
                        Vector2 leftU = new Vector2(left.X, left.Y);
                        int leftIdx = AutopilotRoutePlanner.CellIndexOf(ptU + leftU * 3.8f);
                        if (leftIdx >= 0 && !ap.penaltyCells.Contains(leftIdx))
                            ap.penaltyCells.Add(leftIdx);
                        int rightIdx = AutopilotRoutePlanner.CellIndexOf(ptU - leftU * 3.8f);
                        if (rightIdx >= 0 && !ap.penaltyCells.Contains(rightIdx))
                            ap.penaltyCells.Add(rightIdx);
                    }
                    LivePhysicsScanner.InvalidateLatestMap();
                    RecordReplanRequest(destCore, forceReplace: true);
                    WorldKnowledgeCache.EnsureInitialized();
                    if (Plugin.VerboseLog != null && Plugin.VerboseLog.Value)
                        Plugin.LogVerbose($"[Radar] Corridor fully blocked {s - session.Brain.RouteProgress:F0}m ahead at ({pt.X:F0},{pt.Y:F0}) (offroad={isOffroad}); launching non-blocking replan.");
                    ap.nextBackgroundReplanTime = 0f;
                    ap.StartBackgroundReplan();
                    return;
                }
            }
        }

        private static bool IsHardBlockedAtRadarProbe(Vector2 pt, Vector2 boxSize, float angleDeg, Rigidbody2D selfRb)
        {
            int count = Physics2D.OverlapBox(pt, boxSize, angleDeg, s_obstacleFilter, s_radarHits);
            int limit = Math.Min(count, s_radarHits.Length);
            if (limit <= 0) return false;

            IntPtr arrStart = s_getArrayStartPointer != null ? s_getArrayStartPointer(s_radarHits) : IntPtr.Zero;
            for (int i = 0; i < limit; i++)
            {
                IntPtr colPtr = arrStart != IntPtr.Zero ? Marshal.ReadIntPtr(arrStart, i * IntPtr.Size) : IntPtr.Zero;
                if (colPtr != IntPtr.Zero && StaticColliderCache.TryGetValue(colPtr, out var cached))
                {
                    if (cached.Kind == StaticGeomKind.Ignore || cached.Kind == StaticGeomKind.Zombie)
                        continue;
                    if (cached.IsHard)
                        return true;
                    continue;
                }

                Collider2D col = s_radarHits[i];
                if (col == null || col.isTrigger) continue;
                if (colPtr == IntPtr.Zero) colPtr = IL2CPP.Il2CppObjectBaseToPtr(col);
                Rigidbody2D hitRb = col.attachedRigidbody;
                if (IsSelfOrTowedRb(hitRb, selfRb)) continue;

                GameObject go = col.gameObject;
                int layer = go != null ? go.layer : -1;
                if (layer == 9 || layer == 10) continue;

                if (hitRb == null)
                {
                    bool canCache = colPtr != IntPtr.Zero && !IsLikelyMovableStaticName(go != null ? go.name : null);
                    var rec = BuildAndCacheStaticRecord(colPtr, col, selfRb, canCache);
                    if (rec.Kind != StaticGeomKind.Ignore && rec.IsHard)
                        return true;
                }
                else
                {
                    if (!AutopilotSensors.IsHard(col, selfRb)) continue;
                    var terrain = col.GetComponentInParent<TerrainObject>();
                    if (terrain != null && terrain.attr != null && ModCompat.IsVanillaFlimsyProp(terrain.attr))
                        continue;
                    return true;
                }
            }
            return false;
        }

        internal static void PopulateLiveDownsampler(
            LiveGridDownsampler downsampler,
            Vector2 center,
            float scanSizeM,
            Rigidbody2D selfRb)
        {
            Vec2 centerCore = new Vec2(center.x, center.y);
            if (!s_hasStaticCacheOrigin ||
                (centerCore - s_staticCacheOrigin).LengthSquared > 96f * 96f ||
                StaticColliderCache.Count >= MaxStaticColliderCache)
            {
                StaticColliderCache.Clear();
                s_staticCacheOrigin = centerCore;
                s_hasStaticCacheOrigin = true;
            }

            EnsureObstacleFilter();
            s_broadHits ??= new Il2CppReferenceArray<Collider2D>(4096);

            int hitCount = Physics2D.OverlapBox(
                center,
                new Vector2(scanSizeM, scanSizeM),
                0f,
                s_obstacleFilter,
                s_broadHits);

            int limit = Math.Min(hitCount, s_broadHits.Length);
            bool ignoreZombies = Plugin.IgnoreZombies == null || Plugin.IgnoreZombies.Value;
            IntPtr arrStart = s_getArrayStartPointer != null ? s_getArrayStartPointer(s_broadHits) : IntPtr.Zero;

            for (int i = 0; i < limit; i++)
            {
                IntPtr colPtr = arrStart != IntPtr.Zero ? Marshal.ReadIntPtr(arrStart, i * IntPtr.Size) : IntPtr.Zero;
                if (colPtr != IntPtr.Zero && StaticColliderCache.TryGetValue(colPtr, out var cached))
                {
                    if (cached.Kind == StaticGeomKind.Ignore) continue;
                    if (cached.Kind == StaticGeomKind.Zombie)
                    {
                        if (ignoreZombies) continue;
                        if (TryExtractPrimitiveBox(cached.KeepAliveRef, false, out ObstacleBox zBox))
                            downsampler.StampBox(zBox, isStructural: false, isStatic: false);
                        continue;
                    }
                    if (cached.Kind == StaticGeomKind.Box)
                    {
                        downsampler.StampBox(cached.Box, cached.IsStructural, cached.Remember);
                        continue;
                    }
                    RasterizeComplexIntoDownsampler(downsampler, cached.KeepAliveRef, cached.Remember);
                    continue;
                }

                Collider2D col = s_broadHits[i];
                if (col == null) continue;
                if (colPtr == IntPtr.Zero) colPtr = IL2CPP.Il2CppObjectBaseToPtr(col);
                if (col.isTrigger) continue;

                Rigidbody2D hitRb = col.attachedRigidbody;
                if (IsSelfOrTowedRb(hitRb, selfRb)) continue;

                GameObject go = col.gameObject;
                int layer = go != null ? go.layer : -1;
                bool isCharLayer = layer == 9 || layer == 10;
                bool isDynamic = isCharLayer || hitRb != null;

                if (!isDynamic)
                {
                    bool canCache = colPtr != IntPtr.Zero && !IsLikelyMovableStaticName(go != null ? go.name : null);
                    var rec = BuildAndCacheStaticRecord(colPtr, col, selfRb, canCache);
                    if (rec.Kind == StaticGeomKind.Ignore) continue;
                    if (rec.Kind == StaticGeomKind.Box)
                    {
                        downsampler.StampBox(rec.Box, rec.IsStructural, rec.Remember);
                        continue;
                    }
                    RasterizeComplexIntoDownsampler(downsampler, col, rec.Remember);
                    continue;
                }

                if (isCharLayer)
                {
                    if (!AutopilotSensors.IsHard(col, selfRb)) continue;
                    var ch = col.GetComponentInParent<BasicCharacterController>();
                    bool isHuman = ch != null && ch.TryCast<HumanCharacterController>() != null;
                    if (!isHuman)
                    {
                        if (colPtr != IntPtr.Zero && StaticColliderCache.Count < MaxStaticColliderCache)
                            StaticColliderCache[colPtr] = new StaticColliderRecord(col, StaticGeomKind.Zombie, false, false, false, false, default);
                        if (ignoreZombies) continue;
                    }
                    if (TryExtractPrimitiveBox(col, true, out ObstacleBox cBox))
                        downsampler.StampBox(cBox, isStructural: isHuman, isStatic: false);
                    continue;
                }

                if (!AutopilotSensors.IsHard(col, selfRb)) continue;
                if (TryExtractPrimitiveBox(col, true, out ObstacleBox dBox))
                {
                    bool isStruct = LiveGridDownsampler.IsStructuralDimensions(dBox.HalfSize.X * 2f, dBox.HalfSize.Y * 2f);
                    downsampler.StampBox(dBox, isStructural: isStruct, isStatic: false);
                }
                else
                {
                    RasterizeComplexIntoDownsampler(downsampler, col, isStatic: false);
                }
            }
        }

        private static void RasterizeComplexIntoDownsampler(LiveGridDownsampler downsampler, Collider2D col, bool isStatic)
        {
            int originX = downsampler.OriginX;
            int originY = downsampler.OriginY;
            int side = downsampler.FineSide;
            float winMinX = originX - 2f;
            float winMaxX = originX + side + 2f;
            float winMinY = originY - 2f;
            float winMaxY = originY + side + 2f;

            int shapeCount = 0;
            try
            {
                s_shapeBounds ??= new Il2CppSystem.Collections.Generic.List<Bounds>(128);
                s_shapeBounds.Clear();
                col.GetShapeBounds(s_shapeBounds, true, true);
                shapeCount = s_shapeBounds.Count;
            }
            catch
            {
                shapeCount = 0;
            }

            if (shapeCount > 0)
            {
                for (int k = 0; k < shapeCount; k++)
                {
                    Bounds sb = s_shapeBounds[k];
                    if (sb.max.x < originX || sb.min.x > originX + side ||
                        sb.max.y < originY || sb.min.y > originY + side)
                        continue;

                    float x0 = MathF.Max(winMinX, sb.min.x);
                    float x1 = MathF.Min(winMaxX, sb.max.x);
                    float y0 = MathF.Max(winMinY, sb.min.y);
                    float y1 = MathF.Min(winMaxY, sb.max.y);
                    float sx = x1 - x0;
                    float sy = y1 - y0;

                    if (sx <= 4.5f || sy <= 4.5f)
                    {
                        float bw = MathF.Max(0.12f, sx);
                        float bh = MathF.Max(0.12f, sy);
                        downsampler.StampBox(
                            new ObstacleBox(new Vec2((x0 + x1) * 0.5f, (y0 + y1) * 0.5f), new Vec2(bw, bh), 0f, true),
                            isStructural: true,
                            isStatic: isStatic);
                    }
                    else
                    {
                        StampDownsamplerRegionClosestPoint(downsampler, col, x0, x1, y0, y1, isStatic);
                    }
                }
                return;
            }

            Bounds b = col.bounds;
            StampDownsamplerRegionClosestPoint(downsampler, col, b.min.x, b.max.x, b.min.y, b.max.y, isStatic);
        }

        private static void StampDownsamplerRegionClosestPoint(
            LiveGridDownsampler downsampler,
            Collider2D col,
            float minWX,
            float maxWX,
            float minWY,
            float maxWY,
            bool isStatic)
        {
            int minX = Math.Max(downsampler.OriginX, (int)MathF.Floor(minWX));
            int minY = Math.Max(downsampler.OriginY, (int)MathF.Floor(minWY));
            int maxX = Math.Min(downsampler.OriginX + downsampler.FineSide - 1, (int)MathF.Floor(maxWX));
            int maxY = Math.Min(downsampler.OriginY + downsampler.FineSide - 1, (int)MathF.Floor(maxWY));
            if (maxX < minX || maxY < minY) return;

            int spanX = maxX - minX + 1;
            int spanY = maxY - minY + 1;
            if (spanX >= 6 && spanY >= 6)
            {
                for (int wy4 = minY; wy4 <= maxY; wy4 += 4)
                {
                    int endY4 = Math.Min(maxY, wy4 + 3);
                    for (int wx4 = minX; wx4 <= maxX; wx4 += 4)
                    {
                        int endX4 = Math.Min(maxX, wx4 + 3);
                        Vector2 c4 = new Vector2(wx4 + 2.0f, wy4 + 2.0f);
                        Vector2 cp4 = col.ClosestPoint(c4);
                        float dx4 = cp4.x - c4.x;
                        float dy4 = cp4.y - c4.y;
                        if (dx4 * dx4 + dy4 * dy4 > 2.90f * 2.90f) continue;

                        for (int wy = wy4; wy <= endY4; wy += 2)
                        {
                            int endY = Math.Min(endY4, wy + 1);
                            for (int wx = wx4; wx <= endX4; wx += 2)
                            {
                                int endX = Math.Min(endX4, wx + 1);
                                Vector2 c2 = new Vector2(wx + 1.0f, wy + 1.0f);
                                Vector2 cp2 = col.ClosestPoint(c2);
                                float dx2 = cp2.x - c2.x;
                                float dy2 = cp2.y - c2.y;
                                if (dx2 * dx2 + dy2 * dy2 > 1.55f * 1.55f) continue;

                                for (int sy = wy; sy <= endY; sy++)
                                for (int sx = wx; sx <= endX; sx++)
                                {
                                    if (downsampler.IsTileStructural(sx, sy)) continue;
                                    Vector2 sample = new Vector2(sx + 0.5f, sy + 0.5f);
                                    Vector2 cp = col.ClosestPoint(sample);
                                    if (MathF.Abs(cp.x - sample.x) <= 0.45f && MathF.Abs(cp.y - sample.y) <= 0.45f)
                                        downsampler.StampTile(sx, sy, isStructural: true, isStatic: isStatic);
                                }
                            }
                        }
                    }
                }
                return;
            }

            for (int wy = minY; wy <= maxY; wy++)
            for (int wx = minX; wx <= maxX; wx++)
            {
                if (downsampler.IsTileStructural(wx, wy)) continue;
                Vector2 sample = new Vector2(wx + 0.5f, wy + 0.5f);
                Vector2 cp = col.ClosestPoint(sample);
                if (MathF.Abs(cp.x - sample.x) <= 0.45f && MathF.Abs(cp.y - sample.y) <= 0.45f)
                    downsampler.StampTile(wx, wy, isStructural: true, isStatic: isStatic);
            }
        }

        internal static float ResolveVehicleTopSpeed(BasicVehicle veh, VehicleAutopilot ap)
        {
            var engine = veh != null ? veh.engine : null;
            if (engine != null)
            {
                var em = engine.TryCast<ElectricMotor>();
                if (em != null && em.topSpeed > 2f)
                    return em.topSpeed;

                var kart = engine.TryCast<KartCombustionEngine>();
                if (kart != null && kart.topSpeed > 2f)
                    return kart.topSpeed;

                if (engine.UsesGearedCarTuning)
                {
                    float geared = engine.GearedTopSpeed;
                    if (geared > 2f)
                        return geared;
                }
            }

            if (veh != null && veh.maxLinearSpeed > 2f)
                return veh.maxLinearSpeed;

            return 22f;
        }

        private static void InitializeBrain(DriveSession session, VehicleAutopilot ap, BasicVehicle veh, float topSpeed)
        {
            Vector2 vSize = veh.vehicleSize;
            float len = vSize.x > 1.0f ? vSize.x : 4.5f;
            float width = vSize.y > 0.8f ? vSize.y : 2.1f;
            float rawWb = ap.wheelBase > 0.8f ? ap.wheelBase : len * 0.62f;
            float wb = Math.Clamp(rawWb, len * 0.45f, len * 0.72f);
            float maxSteerDeg = veh.steeringAngle > 5f ? veh.steeringAngle : 30f;
            float slew = veh.steerSlewPerSecond > 0.1f ? veh.steerSlewPerSecond : 30f;

            float hw = Plugin.HighwayCruiseSpeed != null ? Plugin.HighwayCruiseSpeed.Value : Math.Max(8f, ap.cruiseHighway);
            float sec = Plugin.SecondaryCruiseSpeed != null ? Plugin.SecondaryCruiseSpeed.Value : Math.Max(7f, ap.cruiseSecondary);
            hw = Math.Max(hw, sec);
            float dirt = Plugin.DirtCruiseSpeed != null ? Plugin.DirtCruiseSpeed.Value : Math.Max(6f, ap.cruiseDirt);
            float field = Plugin.FieldCruiseSpeed != null ? Plugin.FieldCruiseSpeed.Value : Math.Max(4f, ap.cruiseField);
            float lat = Plugin.LateralAccel != null ? Plugin.LateralAccel.Value : Math.Max(2f, ap.lateralAccel);
            float arr = ap.arriveRadius > 0.8f ? ap.arriveRadius : 2.5f;
            float nearArr = Plugin.SmartNearbyArriveRadius != null ? Plugin.SmartNearbyArriveRadius.Value : 24f;

            var engine = veh.engine;
            bool isElectric = engine != null && engine.TryCast<ElectricMotor>() != null;
            float accel = isElectric ? 6.55f : 6.0f;
            var spec = new VehicleSpec(len, width, wb, maxSteerDeg, slew, topSpeed, accel);
            float street = MathF.Max(4f, sec - 1.5f);
            var cfg = new DriveConfig
            {
                HighwaySpeed = Math.Min(hw, topSpeed),
                SecondarySpeed = Math.Min(sec, topSpeed),
                StreetSpeed = Math.Min(street, topSpeed),
                DirtSpeed = Math.Min(dirt, topSpeed),
                FieldSpeed = Math.Min(field, topSpeed),
                LateralAcceleration = lat,
                ArrivalRadius = arr,
                NearbyArrivalRadius = nearArr
            };

            Plugin.LogVerbose(
                $"[Drive] Brain initialized: topSpeed={topSpeed:F1}, hwy={cfg.HighwaySpeed:F1}, " +
                $"sec={cfg.SecondarySpeed:F1}, dirt={cfg.DirtSpeed:F1}, field={cfg.FieldSpeed:F1}, size={len:F2}x{width:F2}");

            session.Spec = spec;
            s_sharedHybrid ??= new LocalHybridAStar();
            session.Brain = new DriveBrain(spec, cfg, s_sharedHybrid)
            {
                // 单次脱困混合 A* 搜索时间上限 22ms（小于单个 30Hz 物理帧），兼顾复杂三点掉头与主线程流畅度
                ManeuverSearchBudgetMs = 28.0f
            };
            session.RoutePtr = IntPtr.Zero;
            session.HasGoal = false;
        }

        private static AutopilotRouteData ConvertRoute(AutopilotRoute route, float estimatedSeconds = 0f, bool allowBreakableCrossing = false)
        {
            var pts = route.points;
            var tiers = route.tier;
            int n = pts.Count;
            if (n < 2) return null;

            int tierCount = tiers != null ? tiers.Count : 0;
            var outPts = new List<Vec2>(n);
            var outTiers = new List<byte>(n);

            for (int i = 0; i < n; i++)
            {
                Vector2 p = pts[i];
                Vec2 vp = new Vec2(p.x, p.y);
                byte t = i < tierCount ? tiers[i] : (byte)0;

                if (outPts.Count > 0 && i < n - 1 && (vp - outPts[outPts.Count - 1]).LengthSquared < 0.0025f)
                    continue;

                outPts.Add(vp);
                outTiers.Add(t);
            }

            if (outPts.Count < 2) return null;
            return new AutopilotRouteData(outPts.ToArray(), outTiers.ToArray(), estimatedSeconds, allowBreakableCrossing);
        }

        private static void EnsureObstacleFilter()
        {
            if (s_shieldHits != null) return;
            s_shieldHits = new Il2CppSystem.Collections.Generic.List<RaycastHit2D>(16);
            s_obstacleFilter = new ContactFilter2D { useLayerMask = true, useTriggers = false };
            s_obstacleFilter.SetLayerMask(AutopilotSensors.SolidMask | AutopilotSensors.CharacterMask);
        }

        private static SafetyShieldResult EvaluateSafetyShield(Pose2D pose, VehicleSpec spec, Rigidbody2D selfRb,
            float steerCmd, float targetSpeed, bool allowBreakable)
        {
            EnsureObstacleFilter();
            float sign = MathF.Abs(pose.Speed) >= 0.15f ? MathF.Sign(pose.Speed) : targetSpeed < 0 ? -1f : 1f;
            bool tightManeuver = MathF.Abs(pose.Speed) < 3.0f && MathF.Abs(steerCmd) > 0.20f;
            float horizon = tightManeuver ? MathF.Min(VehicleModel.ShieldHorizon(pose.Speed), 3.0f) : VehicleModel.ShieldHorizon(pose.Speed);
            Vec2 forward = Vec2.FromAngle(pose.HeadingRad);
            var size = new Vector2(spec.Length * 0.96f, tightManeuver ? spec.Width + 0.06f : spec.Width + 0.14f);
            SafetyShieldResult coarse = CastShield(pose.Pos, pose.HeadingRad, forward * sign, horizon, size, selfRb, allowBreakable);
            float curvature = VehicleModel.Curvature(spec, pose.Speed, steerCmd);
            if ((!coarse.HitDetected && (MathF.Abs(pose.Speed) < 1.8f || MathF.Abs(curvature * horizon) < 0.55f)) ||
                (MathF.Abs(steerCmd) <= 0.05f && MathF.Abs(pose.SlewedSteer) <= 0.05f) ||
                MathF.Abs(curvature * horizon) < 0.035f)
                return coarse;

            // 直扫命中后沿真实前轮过渡曲线分四段弦复核，避免瞬间切换舵角指令掩盖前轮尚未转过时的真实碰撞风险。
            float rear = VehicleModel.RearAxleOffset(spec, pose.Speed);
            float speedRef = MathF.Max(1.5f, MathF.Abs(pose.Speed));
            Pose2D start = pose;
            float step = horizon / 4f;
            for (int index = 0; index < 4; index++)
            {
                float segMidDist = (index + 0.5f) * step;
                float sweptSteer = VehicleModel.Slew(pose.SlewedSteer, steerCmd, spec, segMidDist / speedRef);
                float segCurv = VehicleModel.Curvature(spec, pose.Speed, sweptSteer);
                Pose2D end = VehicleModel.StepArc(start.Pos, start.HeadingRad, sign * step,
                    segCurv, rearAxleOffset: rear);
                Vec2 chord = end.Pos - start.Pos;
                float distance = chord.Length;
                float midHeading = start.HeadingRad + 0.5f * VehicleModel.WrapAngle(end.HeadingRad - start.HeadingRad);
                var hit = CastShield(start.Pos, midHeading, chord / MathF.Max(distance, 0.001f), distance, size,
                    selfRb, allowBreakable);
                if (hit.HitDetected)
                    return SafetyShieldResult.FromHit(index * step + step * hit.FreeDistM / MathF.Max(distance, 0.001f),
                        hit.IsHard, hit.IsHuman);
                start = end;
            }
            return new SafetyShieldResult(true, false, false, false, float.PositiveInfinity, float.PositiveInfinity, false);
        }

        private static SafetyShieldResult CastShield(Vec2 origin, float heading, Vec2 direction, float distance,
            Vector2 size, Rigidbody2D selfRb, bool allowBreakable)
        {
            s_shieldHits.Clear();
            int count = Physics2D.BoxCast(new Vector2(origin.X, origin.Y), size, heading / VehicleModel.DegToRad,
                new Vector2(direction.X, direction.Y), s_obstacleFilter, s_shieldHits, distance);
            float nearest = float.PositiveInfinity;
            bool hard = false, human = false;
            int limit = Math.Min(count, s_shieldHits.Count);
            for (int index = 0; index < limit; index++)
            {
                RaycastHit2D hit = s_shieldHits[index];
                Collider2D collider = hit.collider;
                if (hit.distance > nearest || collider == null) continue;
                IntPtr colPtr = IL2CPP.Il2CppObjectBaseToPtr(collider);
                bool isHuman = false, isHard = true;
                if (colPtr != IntPtr.Zero && StaticColliderCache.TryGetValue(colPtr, out var cachedStatic))
                {
                    if (cachedStatic.Kind == StaticGeomKind.Ignore) continue;
                    if (cachedStatic.Kind == StaticGeomKind.Zombie)
                    {
                        if (Plugin.IgnoreZombies.Value) continue;
                        isHard = false;
                    }
                    else
                    {
                        isHard = cachedStatic.IsHard;
                        if (!isHard && (allowBreakable || !Plugin.AvoidFlimsyProps.Value)) continue;
                    }
                }
                else
                {
                    if (collider.isTrigger) continue;
                    Rigidbody2D hitRb = collider.attachedRigidbody;
                    if (IsSelfOrTowedRb(hitRb, selfRb)) continue;
                    int layer = collider.gameObject.layer;
                    if (layer is 9 or 10)
                    {
                        if (!AutopilotSensors.IsHard(collider, selfRb)) continue;
                        isHuman = collider.GetComponentInParent<HumanCharacterController>() != null;
                        if (!isHuman && Plugin.IgnoreZombies.Value) continue;
                    }
                    else if (hitRb == null)
                    {
                        bool canCache = colPtr != IntPtr.Zero && !IsLikelyMovableStaticName(collider.gameObject.name);
                        var rec = BuildAndCacheStaticRecord(colPtr, collider, selfRb, canCache);
                        if (rec.Kind == StaticGeomKind.Ignore) continue;
                        isHard = rec.IsHard;
                        if (!isHard && (allowBreakable || !Plugin.AvoidFlimsyProps.Value)) continue;
                    }
                    else
                    {
                        if (!AutopilotSensors.IsHard(collider, selfRb)) continue;
                        var terrain = collider.GetComponentInParent<TerrainObject>();
                        isHard = terrain == null || terrain.attr == null || !ModCompat.IsVanillaFlimsyProp(terrain.attr);
                        if (!isHard && (allowBreakable || !Plugin.AvoidFlimsyProps.Value)) continue;
                    }
                }
                if (hit.distance == nearest && human && !isHuman) continue;
                nearest = hit.distance;
                hard = isHard;
                human = isHuman;
            }
            return float.IsFinite(nearest) ? SafetyShieldResult.FromHit(nearest, hard, human) :
                new SafetyShieldResult(true, false, false, false, float.PositiveInfinity, float.PositiveInfinity, false);
        }

        private static void ScanLocalFineGrid(LocalFineGrid grid, Vec2 pos, Rigidbody2D selfRb, float speedMps)
        {
            int originX = (int)MathF.Floor(pos.X) - (LocalFineGrid.Size / 2);
            int originY = (int)MathF.Floor(pos.Y) - (LocalFineGrid.Size / 2);
            grid.BeginWindow(originX, originY);

            // 车辆驶离缓存原点 > 96m 或表满时整批释放旧区块包装，兼顾零泄漏与窗口内零包装热路径
            if (!s_hasStaticCacheOrigin ||
                (pos - s_staticCacheOrigin).LengthSquared > 96f * 96f ||
                StaticColliderCache.Count >= MaxStaticColliderCache)
            {
                StaticColliderCache.Clear();
                s_staticCacheOrigin = pos;
                s_hasStaticCacheOrigin = true;
            }

            EnsureObstacleFilter();
            s_broadHits ??= new Il2CppReferenceArray<Collider2D>(4096);

            // 局部物理扫描统一默认 ±38m（完整覆盖 40m LocalPath 前瞻，避免公路/林区切换处窗口跳变），高速车（>16 m/s）进一步扩至 ±42m
            float scanHalf = Math.Clamp(BroadScanSizeM * 0.5f + MathF.Max(0f, MathF.Abs(speedMps) - 16.0f) * 1.5f,
                BroadScanSizeM * 0.5f, 42f);
            float scanSize = scanHalf * 2f;
            int hitCount = Physics2D.OverlapBox(
                new Vector2(pos.X, pos.Y),
                new Vector2(scanSize, scanSize),
                0f,
                s_obstacleFilter,
                s_broadHits);

            int limit = Math.Min(hitCount, s_broadHits.Length);
            bool avoidFlimsy = Plugin.AvoidFlimsyProps == null || Plugin.AvoidFlimsyProps.Value;
            bool ignoreZombies = Plugin.IgnoreZombies == null || Plugin.IgnoreZombies.Value;
            IntPtr arrStart = s_getArrayStartPointer != null ? s_getArrayStartPointer(s_broadHits) : IntPtr.Zero;

            for (int i = 0; i < limit; i++)
            {
                IntPtr colPtr = arrStart != IntPtr.Zero
                    ? Marshal.ReadIntPtr(arrStart, i * IntPtr.Size)
                    : IntPtr.Zero;

                // 热路径：直接按原生指针命中静态几何/丧尸忽略缓存，完全跳过 s_broadHits[i]/gameObject/transform/TryCast 托管包装分配与终结器争用
                if (colPtr != IntPtr.Zero && StaticColliderCache.TryGetValue(colPtr, out var cached))
                {
                    if (cached.Kind == StaticGeomKind.Ignore) continue;
                    if (cached.Kind == StaticGeomKind.Zombie)
                    {
                        if (ignoreZombies) continue;
                        if (TryExtractPrimitiveBox(cached.KeepAliveRef, false, out ObstacleBox zBox))
                            grid.AddObstacle(zBox, false);
                        continue;
                    }
                    if (cached.IsFlimsy && !avoidFlimsy) continue;
                    if (cached.Kind == StaticGeomKind.Box)
                    {
                        grid.AddObstacle(cached.Box, cached.Remember);
                        continue;
                    }
                    RasterizeComplexCollider(grid, cached.KeepAliveRef, originX, originY, cached.IsHard, cached.Remember);
                    continue;
                }

                Collider2D col = s_broadHits[i];
                if (col == null) continue;
                if (colPtr == IntPtr.Zero) colPtr = IL2CPP.Il2CppObjectBaseToPtr(col);
                if (col.isTrigger) continue;

                Rigidbody2D hitRb = col.attachedRigidbody;
                if (IsSelfOrTowedRb(hitRb, selfRb)) continue;

                GameObject go = col.gameObject;
                int layer = go != null ? go.layer : -1;
                bool isCharLayer = layer == 9 || layer == 10;
                bool isDynamic = isCharLayer || hitRb != null;

                if (!isDynamic)
                {
                    bool canCache = colPtr != IntPtr.Zero && !IsLikelyMovableStaticName(go != null ? go.name : null);
                    var rec = BuildAndCacheStaticRecord(colPtr, col, selfRb, canCache);
                    if (rec.Kind == StaticGeomKind.Ignore) continue;
                    if (rec.IsFlimsy && !avoidFlimsy) continue;
                    if (rec.Kind == StaticGeomKind.Box)
                    {
                        grid.AddObstacle(rec.Box, rec.Remember);
                        continue;
                    }
                    RasterizeComplexCollider(grid, col, originX, originY, rec.IsHard, rec.Remember);
                    continue;
                }

                bool hard;
                if (isCharLayer)
                {
                    if (!AutopilotSensors.IsHard(col, selfRb)) continue;
                    var ch = col.GetComponentInParent<BasicCharacterController>();
                    if (ch != null && ch.TryCast<HumanCharacterController>() != null)
                    {
                        hard = true;
                    }
                    else
                    {
                        if (colPtr != IntPtr.Zero && StaticColliderCache.Count < MaxStaticColliderCache)
                            StaticColliderCache[colPtr] = new StaticColliderRecord(col, StaticGeomKind.Zombie, false, false, false, false, default);
                        if (ignoreZombies) continue;
                        hard = false;
                    }
                }
                else
                {
                    if (!AutopilotSensors.IsHard(col, selfRb)) continue;
                    var terrain = col.GetComponentInParent<TerrainObject>();
                    if (terrain != null && terrain.attr != null && ModCompat.IsVanillaFlimsyProp(terrain.attr))
                    {
                        if (!avoidFlimsy) continue;
                        hard = false;
                    }
                    else
                    {
                        hard = true;
                    }
                }

                if (TryExtractPrimitiveBox(col, hard, out ObstacleBox dynBox))
                    grid.AddObstacle(dynBox, false);
                else
                    RasterizeComplexCollider(grid, col, originX, originY, hard, false);
            }

            grid.FinalizeClearanceField();
        }

        private static void RasterizeComplexCollider(
            LocalFineGrid grid,
            Collider2D col,
            int originX,
            int originY,
            bool hard,
            bool remember)
        {
            float winMinX = originX - 2f;
            float winMaxX = originX + LocalFineGrid.Size + 2f;
            float winMinY = originY - 2f;
            float winMaxY = originY + LocalFineGrid.Size + 2f;
            byte cellFlag = (byte)(hard ? 2 : 1);

            int shapeCount = 0;
            try
            {
                s_shapeBounds ??= new Il2CppSystem.Collections.Generic.List<Bounds>(128);
                s_shapeBounds.Clear();
                col.GetShapeBounds(s_shapeBounds, true, true);
                shapeCount = s_shapeBounds.Count;
            }
            catch
            {
                shapeCount = 0;
            }

            if (shapeCount > 0)
            {
                for (int k = 0; k < shapeCount; k++)
                {
                    Bounds sb = s_shapeBounds[k];
                    if (sb.max.x < originX || sb.min.x > originX + LocalFineGrid.Size ||
                        sb.max.y < originY || sb.min.y > originY + LocalFineGrid.Size)
                    {
                        continue;
                    }

                    float x0 = MathF.Max(winMinX, sb.min.x);
                    float x1 = MathF.Min(winMaxX, sb.max.x);
                    float y0 = MathF.Max(winMinY, sb.min.y);
                    float y1 = MathF.Min(winMaxY, sb.max.y);
                    float sx = x1 - x0;
                    float sy = y1 - y0;

                    if (sx <= 4.5f || sy <= 4.5f)
                    {
                        float bw = MathF.Max(0.12f, sx);
                        float bh = MathF.Max(0.12f, sy);
                        grid.AddObstacle(
                            new ObstacleBox(new Vec2((x0 + x1) * 0.5f, (y0 + y1) * 0.5f), new Vec2(bw, bh), 0f, hard),
                            remember);
                    }
                    else
                    {
                        StampColliderRegionClosestPoint(grid, col, originX, originY, x0, x1, y0, y1, cellFlag, remember);
                    }
                }
                return;
            }

            Bounds b = col.bounds;
            StampColliderRegionClosestPoint(grid, col, originX, originY, b.min.x, b.max.x, b.min.y, b.max.y, cellFlag, remember);
        }

        private static void StampColliderRegionClosestPoint(
            LocalFineGrid grid,
            Collider2D col,
            int originX,
            int originY,
            float minWX,
            float maxWX,
            float minWY,
            float maxWY,
            byte cellFlag,
            bool remember)
        {
            int margin = LocalFineGrid.Size / 2 - 28;
            int minX = Math.Max(originX + margin, (int)MathF.Floor(minWX));
            int minY = Math.Max(originY + margin, (int)MathF.Floor(minWY));
            int maxX = Math.Min(originX + LocalFineGrid.Size - margin - 1, (int)MathF.Floor(maxWX));
            int maxY = Math.Min(originY + LocalFineGrid.Size - margin - 1, (int)MathF.Floor(maxWY));
            if (maxX < minX || maxY < minY) return;

            bool skipAlreadyStamped = remember && cellFlag >= 2;
            int spanX = maxX - minX + 1;
            int spanY = maxY - minY + 1;

            // 大区域（>= 6x6m）使用 4m -> 2m -> 1m 层级 ClosestPoint 粗筛：
            // 4x4 块中心距碰撞体 > 2.90m（> 2*sqrt(2)）或 2x2 块中心 > 1.55m（> sqrt(2)）时块内格必定空旷，
            // 数学上严格零漏检 0.5m 薄墙，同时将超大湖岸/多边形/建筑碰撞体首次入窗耗时再砍一档。
            if (spanX >= 6 && spanY >= 6)
            {
                bool use4m = spanX >= 10 && spanY >= 10;
                if (use4m)
                {
                    for (int wy4 = minY; wy4 <= maxY; wy4 += 4)
                    {
                        int endY4 = Math.Min(maxY, wy4 + 3);
                        for (int wx4 = minX; wx4 <= maxX; wx4 += 4)
                        {
                            int endX4 = Math.Min(maxX, wx4 + 3);
                            Vector2 c4 = new Vector2(wx4 + 2.0f, wy4 + 2.0f);
                            Vector2 cp4 = col.ClosestPoint(c4);
                            float dx4 = cp4.x - c4.x;
                            float dy4 = cp4.y - c4.y;
                            if (dx4 * dx4 + dy4 * dy4 > 2.90f * 2.90f)
                                continue;

                            for (int wy = wy4; wy <= endY4; wy += 2)
                            {
                                int endY = Math.Min(endY4, wy + 1);
                                for (int wx = wx4; wx <= endX4; wx += 2)
                                {
                                    int endX = Math.Min(endX4, wx + 1);
                                    Stamp2x2BlockClosestPoint(grid, col, wx, wy, endX, endY, cellFlag, remember, skipAlreadyStamped);
                                }
                            }
                        }
                    }
                    return;
                }

                for (int wy = minY; wy <= maxY; wy += 2)
                {
                    int endY = Math.Min(maxY, wy + 1);
                    for (int wx = minX; wx <= maxX; wx += 2)
                    {
                        int endX = Math.Min(maxX, wx + 1);
                        Stamp2x2BlockClosestPoint(grid, col, wx, wy, endX, endY, cellFlag, remember, skipAlreadyStamped);
                    }
                }
                return;
            }

            for (int wy = minY; wy <= maxY; wy++)
            {
                for (int wx = minX; wx <= maxX; wx++)
                {
                    if (skipAlreadyStamped && grid.IsCellStampedHard(wx, wy))
                        continue;
                    Vector2 sample = new Vector2(wx + 0.5f, wy + 0.5f);
                    Vector2 cp = col.ClosestPoint(sample);
                    if (MathF.Abs(cp.x - sample.x) <= 0.50f && MathF.Abs(cp.y - sample.y) <= 0.50f)
                        grid.StampCell(wx, wy, cellFlag, remember);
                }
            }
        }

        private static void Stamp2x2BlockClosestPoint(
            LocalFineGrid grid,
            Collider2D col,
            int wx,
            int wy,
            int endX,
            int endY,
            byte cellFlag,
            bool remember,
            bool skipAlreadyStamped)
        {
            if (skipAlreadyStamped)
            {
                bool allStamped = true;
                for (int sy = wy; sy <= endY && allStamped; sy++)
                for (int sx = wx; sx <= endX; sx++)
                    if (!grid.IsCellStampedHard(sx, sy)) { allStamped = false; break; }
                if (allStamped) return;
            }

            Vector2 blockCenter = new Vector2(wx + 1.0f, wy + 1.0f);
            Vector2 blockCp = col.ClosestPoint(blockCenter);
            float bdx = blockCp.x - blockCenter.x;
            float bdy = blockCp.y - blockCenter.y;
            if (bdx * bdx + bdy * bdy > 1.55f * 1.55f)
                return;

            for (int sy = wy; sy <= endY; sy++)
            {
                for (int sx = wx; sx <= endX; sx++)
                {
                    if (skipAlreadyStamped && grid.IsCellStampedHard(sx, sy))
                        continue;
                    Vector2 sample = new Vector2(sx + 0.5f, sy + 0.5f);
                    Vector2 cp = col.ClosestPoint(sample);
                    if (MathF.Abs(cp.x - sample.x) <= 0.50f && MathF.Abs(cp.y - sample.y) <= 0.50f)
                        grid.StampCell(sx, sy, cellFlag, remember);
                }
            }
        }

        private static void ApplyLongitudinalCommand(
            BasicVehicle veh,
            float targetSpeed,
            float signedFwdSpeed,
            float topSpeed,
            bool emergencyBrake)
        {
            if (emergencyBrake || MathF.Abs(targetSpeed) < 0.20f)
            {
                ApplyServiceBrake(veh, signedFwdSpeed, 1.0f);
                return;
            }

            if (targetSpeed <= -0.20f)
            {
                if (signedFwdSpeed > 0.22f)
                {
                    ApplyServiceBrake(veh, signedFwdSpeed, 0.85f);
                    return;
                }

                float revTarget = -targetSpeed;
                float revSpd = -signedFwdSpeed;
                if (revSpd < revTarget - 0.08f)
                {
                    veh.handbrakeInputFrame = Time.frameCount - 10;
                    veh.accelerationFloat = -1f;
                }
                else if (revSpd > revTarget + 0.18f)
                {
                    float brakeStrength = Mathf.Clamp((revSpd - revTarget) * 0.75f, 0.40f, 1.0f);
                    ApplyServiceBrake(veh, signedFwdSpeed, brakeStrength);
                }
                else
                {
                    veh.handbrakeInputFrame = Time.frameCount - 10;
                    veh.accelerationFloat = 0f;
                }
                return;
            }

            if (signedFwdSpeed < -0.22f)
            {
                ApplyServiceBrake(veh, signedFwdSpeed, 0.85f);
                return;
            }

            // 目标速度贴近载具极速且未超限时持续满油门，避免齿轮发动机与电动车高车速带切 PWM 抖动；
            // 巡航段优先保油与自然滚阻滑行，仅在明显超速或临弯制动需求下介入四轮行车制动。
            if (targetSpeed >= topSpeed - 0.25f && signedFwdSpeed <= topSpeed + 0.6f)
            {
                veh.handbrakeInputFrame = Time.frameCount - 10;
                veh.accelerationFloat = 1f;
                return;
            }

            float holdMargin = targetSpeed < 3.5f ? -0.05f : 0.08f;
            float brakeThresh = targetSpeed < 3.5f ? 0.28f : Math.Clamp(0.25f + 0.06f * signedFwdSpeed, 0.28f, 0.85f);
            if (signedFwdSpeed < targetSpeed + holdMargin)
            {
                veh.handbrakeInputFrame = Time.frameCount - 10;
                veh.accelerationFloat = 1f;
            }
            else if (signedFwdSpeed > targetSpeed + brakeThresh)
            {
                float brakeStrength = Mathf.Clamp((signedFwdSpeed - targetSpeed) * 0.65f, 0.35f, 1.0f);
                ApplyServiceBrake(veh, signedFwdSpeed, brakeStrength);
            }
            else
            {
                veh.handbrakeInputFrame = Time.frameCount - 10;
                veh.accelerationFloat = 0f;
            }
        }

        private static void ApplyServiceBrake(BasicVehicle veh, float signedFwdSpeed, float brakeStrength)
        {
            float absSpeed = MathF.Abs(signedFwdSpeed);
            bool gearMatchesVelocity =
                (signedFwdSpeed > 0f && !veh.isReversing) ||
                (signedFwdSpeed < 0f && veh.isReversing);

            // BasicVehicle.Break() 在 speed < 1.0 m/s 时会主动切挡，且 Tire.Break() 按 isReversing 决定制动方向；
            // 仅在速度 > 1.25 m/s 且挡位与车速同向时调用四轮比例制动，调用后立即归零 accelerationFloat 避免触发驱动。
            if (absSpeed > 1.25f && gearMatchesVelocity)
            {
                veh.accelerationFloat = Mathf.Clamp(brakeStrength, 0.15f, 1.0f);
                veh.Break();
                veh.accelerationFloat = 0f;
                veh.handbrakeInputFrame = Time.frameCount - 10;
                return;
            }

            veh.accelerationFloat = 0f;
            veh.handbrakeInputFrame = Time.frameCount;
        }

        private static void HoldStopped(BasicVehicle veh)
        {
            veh.accelerationFloat = 0f;
            veh.steeringFloat = 0f;
            veh.handbrakeInputFrame = Time.frameCount;
        }

        /// <summary>
        /// 原位填充世界空间科幻 AR 导航与顶部 AI 状态面板所需的只读遥测快照（零堆分配）。
        /// </summary>
        private static void UpdateVisualTelemetry(
            IntPtr apPtr,
            VehicleAutopilot ap,
            BasicVehicle veh,
            DriveSession session,
            Vec2 pos,
            float headingRad,
            float slewedSteer,
            float currentSpeed,
            float targetSpeed,
            float topSpeed,
            DriveCommand cmd,
            bool shieldCapped,
            bool emergencyBrake,
            bool isHumanYield,
            float shieldFreeDist,
            bool unreadyCapped,
            bool replanPending,
            float now)
        {
            bool wantAr = Plugin.EnableWorldRouteAR == null || Plugin.EnableWorldRouteAR.Value;
            bool wantHud = Plugin.EnableAiStatusHud == null || Plugin.EnableAiStatusHud.Value;
            if (!wantAr && !wantHud)
            {
                if (VisualTelemetry.Active) VisualTelemetry.Clear();
                return;
            }

            var brain = session.Brain;
            var coreRoute = session.CoreRoute;
            var snap = VisualTelemetry;

            snap.Active = true;
            snap.HasRoute = coreRoute != null;
            snap.AutopilotPtr = apPtr;
            snap.AutopilotRef = ap;
            snap.VehicleRef = veh;
            snap.VehiclePos = pos;
            snap.HeadingRad = headingRad;
            snap.VehicleLength = session.Spec.Length;
            snap.VehicleWidth = session.Spec.Width;
            snap.CurrentSpeedMps = currentSpeed;
            snap.TargetSpeedMps = targetSpeed;
            snap.TopSpeedMps = topSpeed;
            snap.SteerCmd = cmd.SteerCmd;
            snap.State = cmd.DebugState;
            snap.CapReason = cmd.CapReason;
            snap.ShieldCapped = shieldCapped;
            snap.EmergencyBrake = emergencyBrake;
            snap.IsHumanYield = isHumanYield;
            snap.ShieldFreeDistM = shieldFreeDist;
            snap.UnreadyChunkCapped = unreadyCapped;
            snap.AllowBreakableEscape = brain.AllowBreakableEscape || cmd.AllowBreakable;
            snap.IsFenceRunup = brain.IsFenceRunupActive;
            snap.IsFenceRamBoost = brain.IsFenceRamBoostActive;
            snap.ReplanPending = replanPending;
            snap.InManualOverride = false;
            snap.LastRadarReplanTime = session.LastRadarReplanTime;
            snap.OffRouteDistanceM = brain.OffRouteDistance;
            snap.MinClearanceM = brain.CorridorMinClearanceM;
            snap.LastUpdateTime = now;
            snap.RouteVersion = session.RouteVersion;

            float progress = brain.RouteProgress;
            if (coreRoute != null)
            {
                snap.TotalRouteLengthM = coreRoute.Length;
                snap.RemainingDistanceM = MathF.Max(0f, coreRoute.Length - progress);
                snap.RoadTier = coreRoute.TierAt(progress);
                snap.Goal = coreRoute.Goal;

                // Pass 2 规划的 EstimatedSeconds 可能包含 +600s 虚拟绕障惩罚，不能直接拿来算界面预计耗时；
                // 仅当规划耗时落在真实行车合理速度区间（>= 3.8 m/s）内时按比例估算，否则按当前路况巡航速平滑估算 ETA。
                float maxRealisticSec = coreRoute.Length / 3.8f + 15f;
                if (coreRoute.EstimatedSeconds > 1f && coreRoute.Length > 1f && coreRoute.EstimatedSeconds <= maxRealisticSec)
                {
                    float frac = Math.Clamp(snap.RemainingDistanceM / coreRoute.Length, 0f, 1f);
                    snap.EstimatedRemainingSec = coreRoute.EstimatedSeconds * frac;
                }
                else
                {
                    float estSpd = MathF.Max(5.0f, MathF.Min(topSpeed, snap.RoadTier >= 2 ? 10.5f : 7.8f));
                    snap.EstimatedRemainingSec = snap.RemainingDistanceM / estSpd;
                }
            }
            else
            {
                snap.TotalRouteLengthM = 0f;
                snap.RemainingDistanceM = 0f;
                snap.RoadTier = 0;
                snap.Goal = session.Goal;
                snap.EstimatedRemainingSec = 0f;
            }

            // 填充当前实时局部轨迹（破栏倒车助跑 / 混合 A* 揉库 / 40m 平滑避障走廊）
            int localCount = 0;
            float maxOffset = 0f;
            bool reversingPath = false;

            bool maneuverSuppressGlobalAhead = false;
            bool visualStoppedByObstacle = false;
            if (snap.IsFenceRunup)
            {
                reversingPath = true;
                Vec2 back = -Vec2.FromAngle(headingRad);
                for (int k = 0; k < 6; k++)
                    snap.LocalPoints[localCount++] = pos + back * (k * 1.0f);
            }
            else if (brain.ActiveManeuver != null && brain.ActiveManeuver.Points != null && brain.ActiveManeuver.Points.Count >= 2)
            {
                var mp = brain.ActiveManeuver;
                reversingPath = brain.IsManeuverReversing;
                int secIdx = Math.Clamp(brain.ActiveManeuverSection, 0, mp.Sections.Length - 1);
                maneuverSuppressGlobalAhead = secIdx + 1 < mp.Sections.Length;
                var secRoute = mp.Sections[secIdx];
                if (secRoute != null && secRoute.Length > 0.05f)
                {
                    // 仅按当前单调进度从车位向前采样剩余掉头/绕行轨迹，避免在回环掉头后半段把已开过的上半圈重新连回车身
                    float rearLen = (mp.RearSections != null && secIdx < mp.RearSections.Length && mp.RearSections[secIdx] != null)
                        ? mp.RearSections[secIdx].Length
                        : secRoute.Length;
                    float frac = rearLen > 0.1f ? Math.Clamp(brain.ActiveManeuverProgress / rearLen, 0f, 1f) : 0f;
                    float startS = frac * secRoute.Length;
                    float remSec = MathF.Max(0f, secRoute.Length - startS);
                    snap.LocalPoints[localCount++] = pos;
                    if (remSec > 0.25f)
                    {
                        int sampleSteps = Math.Clamp((int)MathF.Ceiling(remSec / 1.25f), 1, snap.LocalPoints.Length - 1);
                        for (int i = 1; i <= sampleSteps && localCount < snap.LocalPoints.Length; i++)
                        {
                            float s = startS + remSec * i / sampleSteps;
                            snap.LocalPoints[localCount++] = secRoute.PointAt(s);
                        }
                    }
                    else
                    {
                        snap.LocalPoints[localCount++] = secRoute.Goal;
                    }
                }
            }
            else
            {
                ReadOnlySpan<float> cOff = brain.CorridorOffsets;
                for (int i = 0; i < cOff.Length; i++)
                {
                    float a = MathF.Abs(cOff[i]);
                    if (a > maxOffset) maxOffset = a;
                }
                Pose2D visualPose = new Pose2D(pos, headingRad, currentSpeed, slewedSteer);
                localCount = brain.BuildVisualTrajectory(visualPose, cmd, session.FineGrid, snap.LocalPoints, out visualStoppedByObstacle);
                if (localCount < 2 && !visualStoppedByObstacle)
                {
                    ReadOnlySpan<Vec2> cPts = brain.CorridorPoints;
                    int cn = Math.Min(cPts.Length, snap.LocalPoints.Length);
                    for (int i = 0; i < cn; i++)
                        snap.LocalPoints[localCount++] = cPts[i];
                }
                if (localCount < 2 && !brain.ForwardPathBlocked && !visualStoppedByObstacle && coreRoute != null && snap.RemainingDistanceM > 1.5f)
                {
                    localCount = 0;
                    float span = MathF.Min(36f, snap.RemainingDistanceM);
                    int steps = Math.Clamp((int)MathF.Ceiling(span / 2.5f) + 1, 2, 20);
                    for (int i = 0; i < steps; i++)
                        snap.LocalPoints[localCount++] = coreRoute.PointAt(progress + span * i / (steps - 1));
                }
            }

            snap.LocalPointCount = localCount;
            snap.CorridorMaxOffsetM = maxOffset;
            snap.IsReversingPath = reversingPath;

            // 填充 40m 走廊之后的远景全局路线预告：
            // 1. 局部走廊或前向物理弧已检测到阻断时严禁继续向外画穿墙线；
            // 2. 用三次 Hermite 缓动将 40m 走廊末端的横向绕障偏移在 24m 内 C1 平滑回中到全局路线，
            //    同时对延伸段每个采样点校验精细物理网与静态世界硬结构，在任意实墙/建筑前干净截断。
            int aheadCount = 0;
            if (wantAr && coreRoute != null && !reversingPath && !maneuverSuppressGlobalAhead &&
                !brain.ForwardPathBlocked && !visualStoppedByObstacle && snap.RemainingDistanceM > 6f)
            {
                float startAheadS = progress;
                Vec2 endOffsetVec = default;
                Vec2 prevPt = pos;
                if (localCount >= 2)
                {
                    Vec2 endPt = snap.LocalPoints[localCount - 1];
                    prevPt = endPt;
                    RouteProjection endProj = coreRoute.Project(endPt, progress, MathF.Min(coreRoute.Length, progress + LocalPath.Horizon + 14f));
                    startAheadS = MathF.Max(progress, endProj.S);
                    endOffsetVec = endPt - endProj.Pos;
                }

                float remAfter = coreRoute.Length - startAheadS;
                if (remAfter > 2.5f)
                {
                    WorldKnowledgeSnapshot worldSnap = WorldKnowledgeCache.TryGetSnapshot();
                    GlobalPlanGrid planGrid = GlobalOptimalPlanner.CurrentGrid;
                    LocalFineGrid fineGrid = session.FineGrid;
                    float extLen = MathF.Min(48f, remAfter);
                    float blendSpan = MathF.Min(24f, MathF.Max(10f, extLen * 0.65f));
                    int extSteps = Math.Clamp((int)MathF.Ceiling(extLen / 2.4f) + 1, 2, snap.GlobalAheadPoints.Length);
                    for (int i = 1; i < extSteps && aheadCount < snap.GlobalAheadPoints.Length; i++)
                    {
                        float d = extLen * i / (extSteps - 1);
                        float s = startAheadS + d;
                        float u = Math.Clamp(d / blendSpan, 0f, 1f);
                        // 三次 Hermite 衰减 w(0)=1, w'(0)=0, w(1)=0, w'(1)=0，保证连接点位置与切线连续
                        float w = (1f - u) * (1f - u) * (1f + 2f * u);
                        Vec2 basePt = coreRoute.PointAt(s);
                        Vec2 candPt = basePt + endOffsetVec * w;
                        Vec2 segDir = candPt - prevPt;
                        if (segDir.LengthSquared > 0.04f) segDir = segDir.Normalized;
                        else segDir = coreRoute.TangentAt(s);

                        Vec2 midPt = (prevPt + candPt) * 0.5f;
                        if (fineGrid != null && fineGrid.Contains(candPt))
                        {
                            float mh = fineGrid.QueryFootprintClearance(candPt, segDir, session.Spec, out _);
                            float midClear = fineGrid.Contains(midPt)
                                ? fineGrid.QueryFootprintClearance(midPt, segDir, session.Spec, out _)
                                : mh;
                            if (mh < 0.25f || midClear < 0.25f)
                            {
                                Vec2 baseDir = coreRoute.TangentAt(s);
                                Vec2 baseMid = (prevPt + basePt) * 0.5f;
                                if (w > 0.01f && fineGrid.Contains(basePt) &&
                                    fineGrid.QueryFootprintClearance(basePt, baseDir, session.Spec, out _) >= 0.25f &&
                                    (!fineGrid.Contains(baseMid) || fineGrid.QueryFootprintClearance(baseMid, baseDir, session.Spec, out _) >= 0.25f))
                                    candPt = basePt;
                                else
                                    break;
                            }
                        }
                        else if (worldSnap != null && GlobalOptimalCore.IsWorldHardSegmentBlocked(prevPt, candPt, worldSnap, planGrid))
                        {
                            if (w > 0.01f && !GlobalOptimalCore.IsWorldHardSegmentBlocked(prevPt, basePt, worldSnap, planGrid))
                                candPt = basePt;
                            else
                                break;
                        }

                        snap.GlobalAheadPoints[aheadCount++] = candPt;
                        prevPt = candPt;
                    }
                }
            }
            snap.GlobalAheadCount = aheadCount;
        }

        internal static void DumpNearbyColliders(BasicVehicle veh)
        {
            try
            {
                var handler = veh != null ? veh.vehicleCollisionHandler : null;
                if (handler == null) return;

                var selfRb = veh.m_rigidbody;
                SyncTowedTrailerRigidbodies(veh);
                Vector3 p3 = handler.transform.position;
                Vector3 r3 = handler.transform.right;
                float headingDeg = MathF.Atan2(r3.y, r3.x) * (180f / MathF.PI);
                Vector2 vSize = veh.vehicleSize;

                if (s_broadHits == null)
                    s_broadHits = new Il2CppReferenceArray<Collider2D>(2048);

                var filter = new ContactFilter2D
                {
                    useLayerMask = true,
                    useTriggers = false
                };
                filter.SetLayerMask(AutopilotSensors.SolidMask);

                int hitCount = Physics2D.OverlapBox(
                    new Vector2(p3.x, p3.y),
                    new Vector2(144f, 144f),
                    0f,
                    filter,
                    s_broadHits);

                if (hitCount >= s_broadHits.Length && s_broadHits.Length < 4096)
                {
                    s_broadHits = new Il2CppReferenceArray<Collider2D>(4096);
                    hitCount = Physics2D.OverlapBox(
                        new Vector2(p3.x, p3.y),
                        new Vector2(144f, 144f),
                        0f,
                        filter,
                        s_broadHits);
                }

                int limit = Math.Min(hitCount, s_broadHits.Length);
                var sb = new StringBuilder(16384);
                var inv = CultureInfo.InvariantCulture;
                sb.AppendLine("{");
                sb.AppendFormat(inv, "  \"vehicle\": {{ \"name\": \"{0}\", \"x\": {1:F3}, \"y\": {2:F3}, \"headingDeg\": {3:F2}, \"w\": {4:F2}, \"h\": {5:F2} }},\n",
                    EscapeJson(veh.gameObject != null ? veh.gameObject.name : ""),
                    p3.x, p3.y, headingDeg, vSize.x, vSize.y);
                sb.AppendLine("  \"colliders\": [");

                int written = 0;
                for (int i = 0; i < limit; i++)
                {
                    Collider2D col = s_broadHits[i];
                    if (col == null || col.isTrigger) continue;
                    if (IsSelfOrTowedRb(col.attachedRigidbody, selfRb)) continue;

                    int layer = col.gameObject != null ? col.gameObject.layer : -1;
                    bool isCharLayer = layer == 9 || layer == 10;
                    var terrain = isCharLayer ? null : col.GetComponentInParent<TerrainObject>();
                    bool isFlimsy = terrain != null && terrain.attr != null && ModCompat.IsVanillaFlimsyProp(terrain.attr);
                    bool isHard = AutopilotSensors.IsHard(col, selfRb) && !isFlimsy;
                    string terrainName = terrain != null && terrain.attr != null ? (terrain.attr.name ?? "") : "";

                    Transform tf = col.transform;
                    Vector3 lossy = tf.lossyScale;
                    Vector3 right3 = tf.right;
                    float angDeg = MathF.Atan2(right3.y, right3.x) * (180f / MathF.PI);

                    string colType = col.GetIl2CppType().Name;
                    float cx, cy, sx, sy;

                    BoxCollider2D box = col.TryCast<BoxCollider2D>();
                    if (box != null)
                    {
                        Vector3 wc = tf.TransformPoint(new Vector3(box.offset.x, box.offset.y, 0f));
                        cx = wc.x; cy = wc.y;
                        sx = MathF.Abs(box.size.x * lossy.x);
                        sy = MathF.Abs(box.size.y * lossy.y);
                    }
                    else
                    {
                        CapsuleCollider2D cap = col.TryCast<CapsuleCollider2D>();
                        if (cap != null)
                        {
                            Vector3 wc = tf.TransformPoint(new Vector3(cap.offset.x, cap.offset.y, 0f));
                            cx = wc.x; cy = wc.y;
                            sx = MathF.Abs(cap.size.x * lossy.x);
                            sy = MathF.Abs(cap.size.y * lossy.y);
                        }
                        else
                        {
                            CircleCollider2D circle = col.TryCast<CircleCollider2D>();
                            if (circle != null)
                            {
                                Vector3 wc = tf.TransformPoint(new Vector3(circle.offset.x, circle.offset.y, 0f));
                                cx = wc.x; cy = wc.y;
                                float d = circle.radius * 2f * MathF.Max(MathF.Abs(lossy.x), MathF.Abs(lossy.y));
                                sx = d; sy = d;
                            }
                            else
                            {
                                Bounds b = col.bounds;
                                cx = b.center.x; cy = b.center.y;
                                sx = b.size.x; sy = b.size.y;
                                angDeg = 0f;
                            }
                        }
                    }

                    if (written > 0) sb.AppendLine(",");
                    sb.AppendFormat(inv,
                        "    {{ \"name\": \"{0}\", \"type\": \"{1}\", \"layer\": {2}, \"x\": {3:F3}, \"y\": {4:F3}, \"w\": {5:F3}, \"h\": {6:F3}, \"angleDeg\": {7:F2}, \"isHard\": {8}, \"isFlimsy\": {9}, \"terrain\": \"{10}\" }}",
                        EscapeJson(col.gameObject != null ? col.gameObject.name : ""),
                        EscapeJson(colType),
                        layer, cx, cy, sx, sy, angDeg,
                        isHard ? "true" : "false",
                        isFlimsy ? "true" : "false",
                        EscapeJson(terrainName));
                    written++;
                }

                sb.AppendLine();
                sb.AppendLine("  ]");
                sb.AppendLine("}");

                string dir = Path.GetDirectoryName(typeof(Plugin).Assembly.Location) ?? ".";
                string outPath = Path.Combine(dir, "debug_colliders.json");
                File.WriteAllText(outPath, sb.ToString(), Encoding.UTF8);
                Plugin.Logs?.LogInfo($"[DebugColliderDump] Dumped {written} collider(s) around ({p3.x:F1}, {p3.y:F1}) -> {outPath}");
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("debug_collider_dump", ex);
            }
        }

        private static string EscapeJson(string s)
        {
            if (string.IsNullOrEmpty(s)) return "";
            return s.Replace("\\", "\\\\").Replace("\"", "\\\"").Replace("\r", " ").Replace("\n", " ");
        }
    }
}
