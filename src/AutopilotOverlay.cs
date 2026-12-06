using System;
using UnityEngine;
using UnityEngine.UI;
using ZedZone.BetterAutopilot.Core;

namespace ZedZone.BetterAutopilot
{
    /// <summary>
    /// 自动驾驶只读科幻可视化层：
    /// 1. 世界空间 AR 路径投影（渲染在 FX_BG 层，贴合路面且位于车身下方）：双层霓虹走廊光带 + 沿行驶方向丝滑流动的 3x 超采样双折线科幻箭头 + 近终点全息信标环；
    /// 2. 屏幕顶部紧凑科幻 AI 状态面板（纯 uGUI 零射线拦截）：实时呈现 AI 决策状态徽章、当前→目标车速、剩余里程与预计耗时、路况/净空/护盾归因与 F8 快捷显隐。
    /// 全程仅消费 UnityAutopilotBridge.VisualTelemetry 只读快照，零每帧堆分配，零介入驾驶或寻路算法。
    /// </summary>
    internal static class AutopilotOverlay
    {
        private const int ChevronPoolSize = 32;
        private const float ChevronSpacingM = 2.75f;
        private const float ChevronWorldSize = 1.68f;

        // 统一科幻霓虹主题色板（随 AI 实时决策状态平滑切换）
        private static readonly Color ColCruise = new Color(0.22f, 0.91f, 1.00f, 1f);      // #38E8FF 全息青蓝（正常巡航）
        private static readonly Color ColPace = new Color(1.00f, 0.76f, 0.28f, 1f);        // #FFC248 琥珀金（弯道/窄隙/区块控速）
        private static readonly Color ColBreakable = new Color(1.00f, 0.53f, 0.19f, 1f);   // #FF8630 炽橙（可破坏护栏助跑/穿越）
        private static readonly Color ColManeuver = new Color(0.73f, 0.49f, 1.00f, 1f);    // #BA7EFF 霓虹紫（倒车脱困/低速掉头绕行）
        private static readonly Color ColShield = new Color(1.00f, 0.34f, 0.38f, 1f);      // #FF5662 警示珊瑚红（安全护盾/礼让行人/急刹）
        private static readonly Color ColReplan = new Color(0.40f, 0.73f, 1.00f, 1f);      // #66BAFF 脉冲天蓝（后台重算/偏航滑行/手动接管）

        private static readonly Color HudTextPrimary = new Color(0.95f, 0.97f, 1.00f, 1f);
        private static readonly Color HudTextDetail = new Color(0.86f, 0.92f, 0.98f, 0.98f);
        private static readonly Color HudTextMuted = new Color(0.68f, 0.78f, 0.89f, 0.95f);
        private static readonly Color HudTextHint = new Color(0.55f, 0.67f, 0.80f, 0.72f);

        private enum VisualMode : byte
        {
            Cruise,
            Highway,
            ForestWeave,
            CurvePace,
            TightGap,
            ChunkWait,
            ShieldBrake,
            YieldHuman,
            FenceRunup,
            FenceBreach,
            ManeuverReverse,
            ManeuverForward,
            Replanning,
            Approaching,
            ManualOverride
        }

        // 世界空间对象池
        private static GameObject s_worldRoot;
        private static Material s_arMaterial;
        private static Texture2D s_chevronTex;
        private static Sprite s_chevronSprite;
        private static Texture2D s_beaconTex;
        private static Sprite s_beaconSprite;
        private static LineRenderer s_bloomLine;
        private static LineRenderer s_coreLine;
        private static SpriteRenderer[] s_chevrons;
        private static Transform[] s_chevronTfs;
        private static SpriteRenderer s_beacon;
        private static Transform s_beaconTf;
        private static int s_arSortingLayerId;
        private static bool s_worldVisible;

        // 顶部 AI 状态面板 uGUI 单例
        private static GameObject s_hudCanvasGo;
        private static GameObject s_hudCardGo;
        private static CanvasGroup s_hudGroup;
        private static Texture2D s_hudCardTex;
        private static Sprite s_hudCardSprite;
        private static Texture2D s_pillTex;
        private static Sprite s_pillSprite;
        private static Image s_cardBgImg;
        private static Image s_topAccentImg;
        private static Image s_accentBarImg;
        private static Image s_badgeBgImg;
        private static Outline s_badgeOutline;
        private static Text s_badgeText;
        private static Text s_detailText;
        private static Text s_speedText;
        private static Text s_etaText;
        private static Text s_telemetryText;
        private static Text s_hotkeyText;
        private static bool s_hudVisible;

        // 动画与节流状态
        private static bool s_userHidden;
        private static float s_flowPhase;
        private static float s_lastFrameTime = -1f;
        private static Color s_smoothedColor = ColCruise;
        private static bool s_hasSmoothedColor;
        private static float s_lastHudRefreshTime = -10f;
        private static VisualMode s_lastHudMode = (VisualMode)255;
        private static string s_lastBadgeStr;
        private static string s_lastDetailStr;
        private static string s_lastSpeedStr;
        private static string s_lastEtaStr;
        private static string s_lastTelemetryStr;
        private static string s_lastHotkeyStr;
        private static bool s_loggedSortInfo;

        // 零分配路径重采样与防抖平滑缓冲区（合并 40m 精确避障走廊 + C1 平滑远景预告，并按当前屏幕可见范围裁切）
        private static readonly Vec2[] s_rawPts = new Vec2[100];
        private static readonly float[] s_rawArc = new float[100];
        private static readonly Vec2[] s_resampledPts = new Vec2[68];
        private static readonly float[] s_resampledArc = new float[68];
        private static readonly Vec2[] s_smoothPts = new Vec2[68];
        private static readonly Vec2[] s_prevSmoothPts = new Vec2[68];
        private static int s_smoothCount;
        private static bool s_smoothWasManeuver;
        private static int s_smoothRouteVersion = -1;
        private static float s_localCorridorArcLen;

        internal static void TickFrame()
        {
            try
            {
                var snap = UnityAutopilotBridge.VisualTelemetry;
                if (!snap.Active)
                {
                    if (s_worldVisible || s_hudVisible) HideImmediate();
                    return;
                }

                // 校验本地自动驾驶是否仍处于激活且本地玩家在车内（避免下车、切场景或外部关掉自驾后残留）
                var ap = snap.AutopilotRef;
                var veh = snap.VehicleRef;
                float now = Time.time;
                bool stale = snap.InManualOverride
                    ? (now - snap.LastUpdateTime > 30f)
                    : (now - snap.LastUpdateTime > 0.65f);

                if (stale || ap == null || veh == null || !ap.isActiveAndEnabled || !ap.IsEnabled || !ap.HasLocalDriver())
                {
                    UnityAutopilotBridge.ClearVisualTelemetry();
                    HideImmediate();
                    return;
                }

                // 检测快捷显隐按键（默认 F8）
                KeyCode toggleKey = Plugin.ToggleVisualsKey != null ? Plugin.ToggleVisualsKey.Value : KeyCode.F8;
                if (toggleKey != KeyCode.None && GameInputManager.GetKeyDown(toggleKey))
                {
                    s_userHidden = !s_userHidden;
                    if (s_userHidden)
                    {
                        HideImmediate();
                        Plugin.Notify("科幻导航叠加层：已隐藏", "Autopilot AR Overlay: Hidden");
                        return;
                    }
                    Plugin.Notify("科幻导航叠加层：已开启", "Autopilot AR Overlay: Visible");
                }

                if (s_userHidden)
                {
                    if (s_worldVisible || s_hudVisible) HideImmediate();
                    return;
                }

                bool wantAr = Plugin.EnableWorldRouteAR == null || Plugin.EnableWorldRouteAR.Value;
                bool wantHud = Plugin.EnableAiStatusHud == null || Plugin.EnableAiStatusHud.Value;
                if (!wantAr && !wantHud)
                {
                    if (s_worldVisible || s_hudVisible) HideImmediate();
                    return;
                }

                float opacity = Plugin.OverlayOpacity != null ? Math.Clamp(Plugin.OverlayOpacity.Value, 0.25f, 1.0f) : 0.85f;
                float dt = s_lastFrameTime >= 0f ? Math.Clamp(now - s_lastFrameTime, 0f, 0.1f) : 0.016f;
                s_lastFrameTime = now;

                VisualMode mode = ClassifyMode(snap, now);
                Color targetColor = ResolveModeColor(mode);
                if (!s_hasSmoothedColor)
                {
                    s_smoothedColor = targetColor;
                    s_hasSmoothedColor = true;
                }
                else
                {
                    s_smoothedColor = Color.Lerp(s_smoothedColor, targetColor, Math.Clamp(dt * 8.5f, 0f, 1f));
                }

                // 读取当前渲染帧的车辆平滑世界位置，消除 30Hz 物理步与高刷屏幕之间的微抖
                Vec2 livePos = snap.VehiclePos;
                float worldZ = 0f;
                var handler = veh.vehicleCollisionHandler;
                if (handler != null)
                {
                    Vector3 vp = handler.transform.position;
                    livePos = new Vec2(vp.x, vp.y);
                    worldZ = vp.z;
                }

                if (wantAr)
                    UpdateWorldAR(snap, veh, livePos, worldZ, mode, s_smoothedColor, opacity, dt, now);
                else if (s_worldVisible)
                    HideWorldAR();

                if (wantHud)
                    UpdateStatusHud(snap, mode, s_smoothedColor, opacity, now);
                else if (s_hudVisible)
                    HideStatusHud();
            }
            catch (Exception ex)
            {
                Plugin.LogOnce("overlay_tick", ex);
            }
        }

        internal static void HideImmediate()
        {
            HideWorldAR();
            HideStatusHud();
            s_hasSmoothedColor = false;
            s_smoothCount = 0;
            s_lastHudMode = (VisualMode)255;
        }

        internal static void CleanupOnUnload()
        {
            HideImmediate();

            DestroySafe(ref s_worldRoot);
            s_bloomLine = null;
            s_coreLine = null;
            s_chevrons = null;
            s_chevronTfs = null;
            s_beacon = null;
            s_beaconTf = null;

            DestroySafe(ref s_hudCanvasGo);
            s_hudCardGo = null;
            s_hudGroup = null;
            s_cardBgImg = null;
            s_topAccentImg = null;
            s_accentBarImg = null;
            s_badgeBgImg = null;
            s_badgeOutline = null;
            s_badgeText = null;
            s_detailText = null;
            s_speedText = null;
            s_etaText = null;
            s_telemetryText = null;
            s_hotkeyText = null;

            DestroySafe(ref s_arMaterial);
            DestroySafe(ref s_chevronSprite);
            DestroySafe(ref s_chevronTex);
            DestroySafe(ref s_beaconSprite);
            DestroySafe(ref s_beaconTex);
            DestroySafe(ref s_hudCardSprite);
            DestroySafe(ref s_hudCardTex);
            DestroySafe(ref s_pillSprite);
            DestroySafe(ref s_pillTex);
        }

        private static void DestroySafe<T>(ref T obj) where T : UnityEngine.Object
        {
            if (obj != null)
            {
                try { UnityEngine.Object.Destroy(obj); } catch { }
                obj = null;
            }
        }

        // =====================================================================
        // 1. 状态归因与配色映射
        // =====================================================================

        private static VisualMode ClassifyMode(UnityAutopilotBridge.VisualTelemetrySnapshot snap, float now)
        {
            if (snap.InManualOverride) return VisualMode.ManualOverride;
            if (snap.IsHumanYield) return VisualMode.YieldHuman;
            if (snap.IsFenceRunup) return VisualMode.FenceRunup;
            if (snap.AllowBreakableEscape || snap.IsFenceRamBoost)
                return VisualMode.FenceBreach;
            if (snap.State == DriveState.LocalManeuver)
                return snap.IsReversingPath ? VisualMode.ManeuverReverse : VisualMode.ManeuverForward;
            if (snap.EmergencyBrake || snap.ShieldCapped || snap.CapReason == SpeedCapReason.Shield ||
                snap.CapReason == SpeedCapReason.EmergencyBrake)
                return VisualMode.ShieldBrake;
            if (snap.ReplanPending || snap.State == DriveState.GlobalReplan ||
                (snap.LastRadarReplanTime > -50f && now - snap.LastRadarReplanTime < 2.4f))
                return VisualMode.Replanning;
            if (snap.UnreadyChunkCapped) return VisualMode.ChunkWait;
            if (snap.CapReason == SpeedCapReason.Arrival || (snap.HasRoute && snap.RemainingDistanceM < 18f))
                return VisualMode.Approaching;

            // 底层 SpeedProfile 已按实车纵向制动死区（-0.80 / -0.30 m/s）与双瓶颈双向滞回（±0.70 m/s）输出真实控速归因，
            // 直接如实映射，不再用硬切 94% 边界二次截断制造界面来回闪跳。
            if (snap.CapReason == SpeedCapReason.Curvature || snap.CapReason == SpeedCapReason.HeadingAlign)
                return VisualMode.CurvePace;
            if (snap.CapReason == SpeedCapReason.StationClearance ||
                snap.CapReason == SpeedCapReason.HairpinClearance ||
                snap.CapReason == SpeedCapReason.TightGapSpiral ||
                snap.CapReason == SpeedCapReason.CorridorBlocked ||
                snap.CapReason == SpeedCapReason.AltSteerCap)
                return VisualMode.TightGap;
            if (snap.RoadTier == 0 && snap.CorridorMaxOffsetM >= 1.1f)
                return VisualMode.ForestWeave;
            if (snap.RoadTier >= 3)
                return VisualMode.Highway;
            return VisualMode.Cruise;
        }

        private static Color ResolveModeColor(VisualMode mode) => mode switch
        {
            VisualMode.YieldHuman => ColShield,
            VisualMode.ShieldBrake => ColShield,
            VisualMode.FenceRunup => ColBreakable,
            VisualMode.FenceBreach => ColBreakable,
            VisualMode.ManeuverReverse => ColManeuver,
            VisualMode.ManeuverForward => ColManeuver,
            VisualMode.Replanning => ColReplan,
            VisualMode.ManualOverride => ColReplan,
            VisualMode.CurvePace => ColPace,
            VisualMode.TightGap => ColPace,
            VisualMode.ChunkWait => ColPace,
            _ => ColCruise
        };

        // =====================================================================
        // 2. 世界空间科幻 AR 引导箭头与全息光带
        // =====================================================================

        private static void EnsureWorldObjects(BasicVehicle veh)
        {
            if (s_worldRoot != null && s_chevrons != null && s_bloomLine != null && s_coreLine != null)
                return;

            // 渲染在 FX_BG 层顶部（sortingOrder 30000+）：
            // 位于地面、公路、积雪斑块与地表贴花之上，同时严格位于车辆、丧尸、树木、电线杆与建筑（Character / Roof）之下，
            // 让科幻引导线像真实路面投影一样贴合地面，不再浮在人物和障碍物最顶层。
            int fxBgId = SortingLayer.NameToID("FX_BG");
            int surfaceId = SortingLayer.NameToID("Surface");
            s_arSortingLayerId = SortingLayer.IsValid(fxBgId)
                ? fxBgId
                : (SortingLayer.IsValid(surfaceId) ? surfaceId : 0);

            if (!s_loggedSortInfo && Plugin.VerboseLog != null && Plugin.VerboseLog.Value)
            {
                s_loggedSortInfo = true;
                string vehLayer = "unknown";
                int vehOrder = 0;
                try
                {
                    var mr = veh != null ? (veh.vehicleQuadRenderer ?? veh.vehicleMeshRenderer) : null;
                    if (mr != null)
                    {
                        vehLayer = mr.sortingLayerName ?? mr.sortingLayerID.ToString();
                        vehOrder = mr.sortingOrder;
                    }
                }
                catch { }
                Plugin.LogVerbose($"[Overlay] World AR layer='{SortingLayer.IDToName(s_arSortingLayerId)}' (id={s_arSortingLayerId}), vehicleLayer='{vehLayer}' (order={vehOrder})");
            }

            if (s_arMaterial == null)
            {
                Shader sh = Shader.Find("Sprites/Default") ?? Shader.Find("UI/Default");
                s_arMaterial = new Material(sh);
                s_arMaterial.color = Color.white;
                UnityEngine.Object.DontDestroyOnLoad(s_arMaterial);
            }

            EnsureChevronSprite();
            EnsureBeaconSprite();

            s_worldRoot = new GameObject("BetterAutopilot_WorldAR");
            UnityEngine.Object.DontDestroyOnLoad(s_worldRoot);

            s_bloomLine = CreateLine("CorridorBloom", 1.65f, 0.92f, 30000);
            s_coreLine = CreateLine("CorridorCore", 0.22f, 0.12f, 30004);

            s_chevrons = new SpriteRenderer[ChevronPoolSize];
            s_chevronTfs = new Transform[ChevronPoolSize];
            for (int i = 0; i < ChevronPoolSize; i++)
            {
                var go = new GameObject("AR_Chevron_" + i);
                go.transform.SetParent(s_worldRoot.transform, false);
                var sr = go.AddComponent<SpriteRenderer>();
                sr.sprite = s_chevronSprite;
                sr.sharedMaterial = s_arMaterial;
                sr.sortingLayerID = s_arSortingLayerId;
                sr.sortingOrder = 30008;
                sr.enabled = false;
                s_chevrons[i] = sr;
                s_chevronTfs[i] = go.transform;
            }

            var beaconGo = new GameObject("AR_GoalBeacon");
            beaconGo.transform.SetParent(s_worldRoot.transform, false);
            s_beacon = beaconGo.AddComponent<SpriteRenderer>();
            s_beacon.sprite = s_beaconSprite;
            s_beacon.sharedMaterial = s_arMaterial;
            s_beacon.sortingLayerID = s_arSortingLayerId;
            s_beacon.sortingOrder = 30012;
            s_beacon.enabled = false;
            s_beaconTf = beaconGo.transform;
        }

        private static LineRenderer CreateLine(string name, float startW, float endW, int sortOrder)
        {
            var go = new GameObject(name);
            go.transform.SetParent(s_worldRoot.transform, false);
            var lr = go.AddComponent<LineRenderer>();
            lr.useWorldSpace = true;
            lr.sharedMaterial = s_arMaterial;
            lr.startWidth = startW;
            lr.endWidth = endW;
            lr.numCornerVertices = 4;
            lr.numCapVertices = 4;
            lr.sortingLayerID = s_arSortingLayerId;
            lr.sortingOrder = sortOrder;
            lr.positionCount = 0;
            lr.enabled = false;
            return lr;
        }

        private static void UpdateWorldAR(
            UnityAutopilotBridge.VisualTelemetrySnapshot snap,
            BasicVehicle veh,
            Vec2 livePos,
            float worldZ,
            VisualMode mode,
            Color baseColor,
            float opacity,
            float dt,
            float now)
        {
            EnsureWorldObjects(veh);
            s_worldVisible = true;

            float alphaScale = snap.InManualOverride ? opacity * 0.42f : opacity;
            float pulse = mode == VisualMode.Replanning || mode == VisualMode.ShieldBrake || mode == VisualMode.YieldHuman
                ? (0.76f + 0.24f * MathF.Sin(now * 7.5f))
                : 1.0f;
            float effAlpha = alphaScale * pulse;

            // 构建统一平滑折线（40m 局部避障走廊 + C1 Hermite 远景平滑延伸，按屏幕可视视野裁切 + 时间防抖平滑）
            int ptCount = BuildSmoothedVisiblePolyline(snap, livePos, dt);
            float totalArc = ptCount >= 2 ? s_resampledArc[ptCount - 1] : 0f;
            float noseStart = Math.Clamp(snap.VehicleLength * 0.25f, 0.95f, 1.55f);

            // 1. 一体化双层全息光带（从车头/车尾保险杠外沿顺滑延伸至屏幕边界，无突变接缝、不遮车身）
            if (ptCount >= 2 && totalArc >= noseStart + 1.0f)
            {
                SamplePolyline(ptCount, noseStart, out Vec2 nosePt, out _);
                int firstAfterNose = 1;
                while (firstAfterNose < ptCount && s_resampledArc[firstAfterNose] <= noseStart + 0.25f)
                    firstAfterNose++;
                int linePts = 1 + (ptCount - firstAfterNose);

                if (linePts >= 2)
                {
                    s_bloomLine.enabled = true;
                    s_bloomLine.startColor = WithAlpha(baseColor, 0.21f * effAlpha);
                    s_bloomLine.endColor = WithAlpha(baseColor, 0.0f);
                    s_bloomLine.positionCount = linePts;

                    s_coreLine.enabled = true;
                    s_coreLine.startColor = WithAlpha(Lighten(baseColor, 0.35f), 0.62f * effAlpha);
                    s_coreLine.endColor = WithAlpha(baseColor, 0.0f);
                    s_coreLine.positionCount = linePts;

                    Vector3 startV = new Vector3(nosePt.X, nosePt.Y, worldZ);
                    s_bloomLine.SetPosition(0, startV);
                    s_coreLine.SetPosition(0, startV);
                    for (int i = firstAfterNose; i < ptCount; i++)
                    {
                        int dst = 1 + (i - firstAfterNose);
                        Vector3 p = new Vector3(s_resampledPts[i].X, s_resampledPts[i].Y, worldZ);
                        s_bloomLine.SetPosition(dst, p);
                        s_coreLine.SetPosition(dst, p);
                    }
                }
                else
                {
                    s_bloomLine.enabled = false;
                    s_coreLine.enabled = false;
                }
            }
            else
            {
                s_bloomLine.enabled = false;
                s_coreLine.enabled = false;
            }

            // 2. 沿整条屏幕可见路径丝滑流动的双折线科幻引导箭头（40m 精避障段满亮，超出 40m 的远景平滑过渡渐隐）
            float flowSpd = Math.Clamp(MathF.Abs(snap.CurrentSpeedMps) * 0.55f + 4.4f, 4.4f, 12.0f);
            s_flowPhase = (s_flowPhase + dt * flowSpd) % ChevronSpacingM;

            float bumperOffset = Math.Clamp(snap.VehicleLength * 0.52f + 0.40f, 2.0f, 3.3f);
            int used = 0;

            if (ptCount >= 2 && totalArc > bumperOffset + 0.6f)
            {
                float firstD = bumperOffset + s_flowPhase;
                float fadeEndSpan = MathF.Min(11.0f, MathF.Max(4.0f, totalArc * 0.28f));
                float scaleFactor = snap.IsReversingPath ? ChevronWorldSize * 0.88f : ChevronWorldSize;
                float localArcCap = s_localCorridorArcLen > 4f ? s_localCorridorArcLen : totalArc;

                for (float d = firstD; d < totalArc - 0.4f && used < ChevronPoolSize; d += ChevronSpacingM)
                {
                    SamplePolyline(ptCount, d, out Vec2 pos, out Vec2 tangent);
                    float fadeIn = SmoothStep(bumperOffset, bumperOffset + 2.0f, d);
                    float fadeOut = 1f - SmoothStep(totalArc - fadeEndSpan, totalArc, d);
                    // 超出 40m 精确避障走廊后平滑柔淡（0.52 透明度），既视觉连贯又隐式区分精避障段与宏观延伸段
                    float horizonSoft = d > localArcCap
                        ? (1f - 0.48f * SmoothStep(localArcCap, localArcCap + 10f, d))
                        : 1f;
                    float wave = 0.80f + 0.20f * MathF.Sin(d * 0.44f - now * 5.6f);
                    float a = 0.94f * effAlpha * fadeIn * fadeOut * horizonSoft * wave;
                    if (a <= 0.02f) continue;

                    float angleDeg = MathF.Atan2(tangent.Y, tangent.X) * (180f / MathF.PI);
                    Transform tf = s_chevronTfs[used];
                    tf.position = new Vector3(pos.X, pos.Y, worldZ);
                    tf.rotation = Quaternion.Euler(0f, 0f, angleDeg);
                    float s = scaleFactor * (0.94f + 0.08f * wave) * (0.86f + 0.14f * horizonSoft);
                    tf.localScale = new Vector3(s, s, 1f);

                    SpriteRenderer sr = s_chevrons[used];
                    sr.color = WithAlpha(Lighten(baseColor, 0.20f * wave), a);
                    sr.enabled = true;
                    used++;
                }
            }

            for (int i = used; i < ChevronPoolSize; i++)
            {
                if (s_chevrons[i].enabled)
                    s_chevrons[i].enabled = false;
            }

            // 4. 接近目的地（<= 95m）时在终点地面投影旋转呼吸全息目标环
            if (snap.HasRoute && snap.RemainingDistanceM <= 95f)
            {
                float prox = 1f - SmoothStep(65f, 95f, snap.RemainingDistanceM);
                float breath = 1f + 0.09f * MathF.Sin(now * 3.4f);
                float ringSize = 3.55f * breath;
                s_beaconTf.position = new Vector3(snap.Goal.X, snap.Goal.Y, worldZ);
                s_beaconTf.rotation = Quaternion.Euler(0f, 0f, -now * 36f);
                s_beaconTf.localScale = new Vector3(ringSize, ringSize, 1f);
                s_beacon.color = WithAlpha(Lighten(baseColor, 0.22f), 0.88f * effAlpha * Math.Clamp(prox, 0.30f, 1f));
                s_beacon.enabled = true;
            }
            else if (s_beacon != null && s_beacon.enabled)
            {
                s_beacon.enabled = false;
            }
        }

        /// <summary>
        /// 合并 40m 局部走廊与 C1 平滑远景预告，按当前主相机可见视口裁切，
        /// 并对巡航走廊做轻量弧长指数滤波，消除 30Hz 网格离散重算带来的轻微帧间抖动。
        /// </summary>
        private static int BuildSmoothedVisiblePolyline(UnityAutopilotBridge.VisualTelemetrySnapshot snap, Vec2 livePos, float dt)
        {
            int srcCount = snap.LocalPointCount;
            if (srcCount < 2)
            {
                s_smoothCount = 0;
                return 0;
            }

            // 计算主相机当前世界可见范围（四周留 5m 余量，保证在屏幕边缘外平滑淡出，不浪费屏幕外绘制）
            bool hasCamBounds = false;
            float camMinX = 0f, camMaxX = 0f, camMinY = 0f, camMaxY = 0f;
            try
            {
                Camera cam = Camera.main;
                if (cam != null && cam.orthographic)
                {
                    Vector3 cp = cam.transform.position;
                    float halfH = cam.orthographicSize + 5.0f;
                    float halfW = cam.orthographicSize * MathF.Max(1.0f, cam.aspect) + 5.0f;
                    camMinX = cp.x - halfW;
                    camMaxX = cp.x + halfW;
                    camMinY = cp.y - halfH;
                    camMaxY = cp.y + halfH;
                    hasCamBounds = true;
                }
            }
            catch { }

            bool isManeuverPath = snap.State == DriveState.LocalManeuver || snap.IsFenceRunup;
            int startIdx = 0;
            if (isManeuverPath)
            {
                // 局部掉头/倒车助跑轨迹已按单调弧长进度裁剪，直接跳过起点重复点顺序向前绘制，防止回环掉头误吸回已驶过路段
                startIdx = 1;
            }
            else
            {
                int bestIdx = 0;
                float bestD2 = float.PositiveInfinity;
                int searchLimit = Math.Min(srcCount, 8);
                for (int i = 0; i < searchLimit; i++)
                {
                    float d2 = (snap.LocalPoints[i] - livePos).LengthSquared;
                    if (d2 < bestD2)
                    {
                        bestD2 = d2;
                        bestIdx = i;
                    }
                }
                startIdx = bestIdx;
                if (startIdx + 1 < srcCount)
                {
                    Vec2 seg = snap.LocalPoints[startIdx + 1] - snap.LocalPoints[startIdx];
                    if (Vec2.Dot(livePos - snap.LocalPoints[startIdx], seg) > 0f)
                        startIdx++;
                }
            }

            int rawCount = 0;
            s_rawPts[rawCount] = livePos;
            s_rawArc[rawCount] = 0f;
            rawCount++;

            float acc = 0f;
            bool clipped = false;
            for (int i = startIdx; i < srcCount && rawCount < s_rawPts.Length; i++)
            {
                Vec2 pt = snap.LocalPoints[i];
                float d = (pt - s_rawPts[rawCount - 1]).Length;
                if (d < 0.25f) continue;
                acc += d;
                s_rawPts[rawCount] = pt;
                s_rawArc[rawCount] = acc;
                rawCount++;
                if (hasCamBounds && rawCount >= 4 &&
                    (pt.X < camMinX || pt.X > camMaxX || pt.Y < camMinY || pt.Y > camMaxY))
                {
                    clipped = true;
                    break;
                }
            }

            s_localCorridorArcLen = acc;

            // 若 40m 走廊尚未触达屏幕边界，则无缝续接 C1 平滑远景预告段直至屏幕外缘
            if (!clipped && !snap.IsReversingPath && snap.GlobalAheadCount > 0)
            {
                for (int i = 0; i < snap.GlobalAheadCount && rawCount < s_rawPts.Length; i++)
                {
                    Vec2 pt = snap.GlobalAheadPoints[i];
                    float d = (pt - s_rawPts[rawCount - 1]).Length;
                    if (d < 0.30f) continue;
                    acc += d;
                    s_rawPts[rawCount] = pt;
                    s_rawArc[rawCount] = acc;
                    rawCount++;
                    if (hasCamBounds &&
                        (pt.X < camMinX || pt.X > camMaxX || pt.Y < camMinY || pt.Y > camMaxY))
                        break;
                }
            }

            if (rawCount < 2 || acc < 0.5f)
            {
                s_smoothCount = 0;
                return 0;
            }

            // 按等弧长（1.8m）均匀重采样，使相邻帧的顶点序号语义稳定，便于做防抖指数滤波
            const float stepM = 1.8f;
            int targetCount = Math.Clamp((int)MathF.Ceiling(acc / stepM) + 1, 2, s_resampledPts.Length);
            int rawIdx = 0;
            for (int i = 0; i < targetCount; i++)
            {
                float targetD = i == targetCount - 1 ? acc : MathF.Min(acc, i * stepM);
                while (rawIdx + 1 < rawCount - 1 && s_rawArc[rawIdx + 1] < targetD)
                    rawIdx++;
                float a0 = s_rawArc[rawIdx];
                float a1 = s_rawArc[rawIdx + 1];
                float t = Math.Clamp((targetD - a0) / MathF.Max(1e-4f, a1 - a0), 0f, 1f);
                s_resampledPts[i] = Vec2.Lerp(s_rawPts[rawIdx], s_rawPts[rawIdx + 1], t);
                s_resampledArc[i] = targetD;
            }

            bool isManeuver = snap.State == DriveState.LocalManeuver || snap.IsFenceRunup;
            bool snapReset = isManeuver ||
                             s_smoothWasManeuver != isManeuver ||
                             s_smoothRouteVersion != snap.RouteVersion ||
                             s_smoothCount < 2 ||
                             (s_smoothPts[0] - s_resampledPts[0]).LengthSquared > 9.0f;
            s_smoothWasManeuver = isManeuver;
            s_smoothRouteVersion = snap.RouteVersion;

            if (snapReset)
            {
                for (int i = 0; i < targetCount; i++)
                    s_smoothPts[i] = s_resampledPts[i];
                s_smoothCount = targetCount;
                return targetCount;
            }

            // 按世界空间最近点对应关系做纯横向防抖滤波：
            // 当底层世界承诺轨迹静止在路面时，新帧采样点直接落在旧折线上（距离=0），车辆高速前进零纵向滞后、零弯道向后拖拽变形；
            // 仅当远端新障碍引发横向微调（< 1.8m）时才顺滑过渡，大改道/绕侧切换立即跟随。
            int prevCount = s_smoothCount;
            for (int i = 0; i < prevCount; i++)
                s_prevSmoothPts[i] = s_smoothPts[i];

            // 仅对小于 0.65m 的微小横向抖动做平滑插值，跨障碍切侧或重算切换直接贴齐已校验折线，避免插值中途划过墙面
            float blend = Math.Clamp(dt * 14.0f, 0.14f, 0.50f);
            s_smoothPts[0] = s_resampledPts[0];
            int prevSegHint = 0;
            for (int i = 1; i < targetCount; i++)
            {
                Vec2 tgt = s_resampledPts[i];
                if (TryProjectOntoPrevPolyline(tgt, prevCount, ref prevSegHint, out Vec2 prevWorldPt, out float distSq) &&
                    distSq < 0.65f * 0.65f)
                {
                    s_smoothPts[i] = distSq < 0.0004f ? tgt : Vec2.Lerp(prevWorldPt, tgt, blend);
                }
                else
                {
                    s_smoothPts[i] = tgt;
                }
            }
            s_smoothCount = targetCount;

            // 回填平滑后的顶点与精确弧长表
            s_resampledPts[0] = s_smoothPts[0];
            s_resampledArc[0] = 0f;
            float smoothAcc = 0f;
            for (int i = 1; i < targetCount; i++)
            {
                s_resampledPts[i] = s_smoothPts[i];
                smoothAcc += (s_resampledPts[i] - s_resampledPts[i - 1]).Length;
                s_resampledArc[i] = smoothAcc;
            }
            return targetCount;
        }

        private static bool TryProjectOntoPrevPolyline(Vec2 pt, int prevCount, ref int segHint, out Vec2 closest, out float bestDistSq)
        {
            closest = pt;
            bestDistSq = float.PositiveInfinity;
            if (prevCount < 2) return false;
            int start = Math.Max(0, segHint - 2);
            int end = Math.Min(prevCount - 2, segHint + 8);
            int bestSeg = segHint;
            for (int s = start; s <= end; s++)
            {
                Vec2 a = s_prevSmoothPts[s];
                Vec2 ab = s_prevSmoothPts[s + 1] - a;
                float abLenSq = ab.LengthSquared;
                float t = abLenSq > 1e-6f ? Math.Clamp(Vec2.Dot(pt - a, ab) / abLenSq, 0f, 1f) : 0f;
                Vec2 proj = a + ab * t;
                float d2 = (pt - proj).LengthSquared;
                if (d2 < bestDistSq)
                {
                    bestDistSq = d2;
                    closest = proj;
                    bestSeg = s;
                }
            }
            segHint = bestSeg;
            return float.IsFinite(bestDistSq);
        }

        private static void SamplePolyline(int count, float targetArc, out Vec2 pos, out Vec2 tangent)
        {
            int idx = 0;
            while (idx + 1 < count - 1 && s_resampledArc[idx + 1] < targetArc)
                idx++;

            float a0 = s_resampledArc[idx];
            float a1 = s_resampledArc[idx + 1];
            float len = MathF.Max(1e-4f, a1 - a0);
            float t = Math.Clamp((targetArc - a0) / len, 0f, 1f);

            Vec2 p0 = s_resampledPts[idx];
            Vec2 p1 = s_resampledPts[idx + 1];
            pos = Vec2.Lerp(p0, p1, t);

            // 用跨节点前后弦向平滑切线方向，避免小折点导致箭头朝向轻微抖动
            Vec2 prev = idx > 0 ? s_resampledPts[idx - 1] : p0;
            Vec2 next = idx + 2 < count ? s_resampledPts[idx + 2] : p1;
            Vec2 dir = (p1 - p0).Normalized;
            Vec2 smoothDir = (next - prev).Normalized;
            if (smoothDir.LengthSquared > 0.25f && Vec2.Dot(dir, smoothDir) > 0.5f)
                tangent = (dir * 0.65f + smoothDir * 0.35f).Normalized;
            else
                tangent = dir.LengthSquared > 1e-6f ? dir : new Vec2(1f, 0f);
        }

        private static void HideWorldAR()
        {
            s_worldVisible = false;
            if (s_bloomLine != null) s_bloomLine.enabled = false;
            if (s_coreLine != null) s_coreLine.enabled = false;
            if (s_beacon != null) s_beacon.enabled = false;
            if (s_chevrons != null)
            {
                for (int i = 0; i < s_chevrons.Length; i++)
                {
                    if (s_chevrons[i] != null && s_chevrons[i].enabled)
                        s_chevrons[i].enabled = false;
                }
            }
        }

        // =====================================================================
        // 3. 顶部紧凑科幻 AI 状态面板（纯 uGUI，零射线阻挡）
        // =====================================================================

        private static void EnsureStatusHud()
        {
            if (s_hudCanvasGo != null && s_hudCardGo != null && s_badgeText != null)
                return;

            EnsureHudSprites();
            Font uiFont = ResolveUiFont();

            s_hudCanvasGo = new GameObject("BetterAutopilot_HudCanvas");
            UnityEngine.Object.DontDestroyOnLoad(s_hudCanvasGo);

            var canvas = s_hudCanvasGo.AddComponent<Canvas>();
            canvas.renderMode = RenderMode.ScreenSpaceOverlay;
            canvas.sortingOrder = 50;

            var scaler = s_hudCanvasGo.AddComponent<CanvasScaler>();
            scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
            scaler.referenceResolution = new Vector2(1920f, 1080f);
            scaler.screenMatchMode = CanvasScaler.ScreenMatchMode.MatchWidthOrHeight;
            scaler.matchWidthOrHeight = 0.5f;

            // 刻意不挂 GraphicRaycaster，且所有子控件 raycastTarget = false，保证 100% 鼠标穿透
            s_hudCardGo = new GameObject("TelemetryCard");
            var cardRt = s_hudCardGo.AddComponent<RectTransform>();
            cardRt.SetParent(s_hudCanvasGo.transform, false);
            cardRt.anchorMin = new Vector2(0.5f, 1f);
            cardRt.anchorMax = new Vector2(0.5f, 1f);
            cardRt.pivot = new Vector2(0.5f, 1f);
            cardRt.anchoredPosition = new Vector2(0f, -14f);
            cardRt.sizeDelta = new Vector2(560f, 62f);

            s_hudGroup = s_hudCardGo.AddComponent<CanvasGroup>();
            s_hudGroup.interactable = false;
            s_hudGroup.blocksRaycasts = false;

            s_cardBgImg = s_hudCardGo.AddComponent<Image>();
            s_cardBgImg.sprite = s_hudCardSprite;
            s_cardBgImg.type = Image.Type.Sliced;
            s_cardBgImg.color = Color.white;
            s_cardBgImg.raycastTarget = false;

            // 顶部极细科幻流光边线
            var topBarGo = new GameObject("TopAccentLine");
            var topBarRt = topBarGo.AddComponent<RectTransform>();
            topBarRt.SetParent(cardRt, false);
            topBarRt.anchorMin = new Vector2(0f, 1f);
            topBarRt.anchorMax = new Vector2(1f, 1f);
            topBarRt.pivot = new Vector2(0.5f, 1f);
            topBarRt.offsetMin = new Vector2(12f, -2f);
            topBarRt.offsetMax = new Vector2(-12f, 0f);
            s_topAccentImg = topBarGo.AddComponent<Image>();
            s_topAccentImg.color = WithAlpha(ColCruise, 0.55f);
            s_topAccentImg.raycastTarget = false;

            // 左侧状态流光竖条
            var accentGo = new GameObject("AccentBar");
            var accentRt = accentGo.AddComponent<RectTransform>();
            accentRt.SetParent(cardRt, false);
            accentRt.anchorMin = new Vector2(0f, 0f);
            accentRt.anchorMax = new Vector2(0f, 1f);
            accentRt.pivot = new Vector2(0f, 0.5f);
            accentRt.anchoredPosition = new Vector2(6f, 0f);
            accentRt.sizeDelta = new Vector2(4f, -16f);
            s_accentBarImg = accentGo.AddComponent<Image>();
            s_accentBarImg.color = ColCruise;
            s_accentBarImg.raycastTarget = false;

            // 顶部主行：状态徽章胶囊
            var badgeGo = new GameObject("StateBadge");
            var badgeRt = badgeGo.AddComponent<RectTransform>();
            badgeRt.SetParent(cardRt, false);
            badgeRt.anchorMin = new Vector2(0f, 1f);
            badgeRt.anchorMax = new Vector2(0f, 1f);
            badgeRt.pivot = new Vector2(0f, 1f);
            badgeRt.anchoredPosition = new Vector2(18f, -8f);
            badgeRt.sizeDelta = new Vector2(118f, 22f);
            s_badgeBgImg = badgeGo.AddComponent<Image>();
            s_badgeBgImg.sprite = s_pillSprite;
            s_badgeBgImg.type = Image.Type.Sliced;
            s_badgeBgImg.color = new Color(0.10f, 0.26f, 0.34f, 0.90f);
            s_badgeBgImg.raycastTarget = false;
            s_badgeOutline = badgeGo.AddComponent<Outline>();
            s_badgeOutline.effectColor = WithAlpha(ColCruise, 0.55f);
            s_badgeOutline.effectDistance = new Vector2(1f, -1f);

            s_badgeText = CreateText(badgeRt, "BadgeLabel", uiFont, 13, FontStyle.Bold, TextAnchor.MiddleCenter, ColCruise,
                Vector2.zero, Vector2.one, Vector2.zero, Vector2.zero);

            // 顶部中栏：AI 实时决策摘要
            s_detailText = CreateText(cardRt, "DetailLabel", uiFont, 13, FontStyle.Normal, TextAnchor.MiddleLeft, HudTextDetail,
                new Vector2(0f, 1f), new Vector2(0f, 1f), new Vector2(144f, -30f), new Vector2(368f, -8f));

            // 顶部右栏：实时车速 → 目标车速
            s_speedText = CreateText(cardRt, "SpeedLabel", uiFont, 15, FontStyle.Bold, TextAnchor.MiddleRight, HudTextPrimary,
                new Vector2(0f, 1f), new Vector2(1f, 1f), new Vector2(372f, -31f), new Vector2(-14f, -7f));
            s_speedText.supportRichText = true;

            // 中部极细科技分隔线
            var divGo = new GameObject("Divider");
            var divRt = divGo.AddComponent<RectTransform>();
            divRt.SetParent(cardRt, false);
            divRt.anchorMin = new Vector2(0f, 1f);
            divRt.anchorMax = new Vector2(1f, 1f);
            divRt.pivot = new Vector2(0.5f, 1f);
            divRt.offsetMin = new Vector2(18f, -34f);
            divRt.offsetMax = new Vector2(-14f, -33f);
            var divImg = divGo.AddComponent<Image>();
            divImg.color = new Color(0.55f, 0.74f, 0.90f, 0.16f);
            divImg.raycastTarget = false;

            // 底部左栏：剩余距离与预计耗时
            s_etaText = CreateText(cardRt, "EtaLabel", uiFont, 12, FontStyle.Normal, TextAnchor.MiddleLeft, HudTextMuted,
                new Vector2(0f, 0f), new Vector2(0f, 0f), new Vector2(18f, 7f), new Vector2(288f, 25f));

            // 底部中右栏：净空 / 偏航 / 护盾辅助遥测
            s_telemetryText = CreateText(cardRt, "SubTelemetry", uiFont, 12, FontStyle.Normal, TextAnchor.MiddleRight, HudTextMuted,
                new Vector2(0f, 0f), new Vector2(1f, 0f), new Vector2(290f, 7f), new Vector2(-58f, 25f));

            // 底部最右微弱快捷键提示
            s_hotkeyText = CreateText(cardRt, "HotkeyHint", uiFont, 11, FontStyle.Normal, TextAnchor.MiddleRight, HudTextHint,
                new Vector2(1f, 0f), new Vector2(1f, 0f), new Vector2(-54f, 7f), new Vector2(-14f, 25f));

            s_hudCardGo.SetActive(false);
        }

        private static Text CreateText(
            Transform parent,
            string name,
            Font font,
            int fontSize,
            FontStyle style,
            TextAnchor alignment,
            Color color,
            Vector2 anchorMin,
            Vector2 anchorMax,
            Vector2 offsetMin,
            Vector2 offsetMax)
        {
            var go = new GameObject(name);
            var rt = go.AddComponent<RectTransform>();
            rt.SetParent(parent, false);
            rt.anchorMin = anchorMin;
            rt.anchorMax = anchorMax;
            rt.offsetMin = offsetMin;
            rt.offsetMax = offsetMax;

            var txt = go.AddComponent<Text>();
            if (font != null) txt.font = font;
            txt.fontSize = fontSize;
            txt.fontStyle = style;
            txt.alignment = alignment;
            txt.color = color;
            txt.horizontalOverflow = HorizontalWrapMode.Overflow;
            txt.verticalOverflow = VerticalWrapMode.Truncate;
            txt.raycastTarget = false;
            return txt;
        }

        private static void UpdateStatusHud(
            UnityAutopilotBridge.VisualTelemetrySnapshot snap,
            VisualMode mode,
            Color accentColor,
            float opacity,
            float now)
        {
            EnsureStatusHud();

            if (!s_hudCardGo.activeSelf)
                s_hudCardGo.SetActive(true);
            s_hudVisible = true;

            if (s_hudGroup != null)
                s_hudGroup.alpha = Math.Clamp(opacity + 0.10f, 0.35f, 1.0f);

            // 颜色平滑跟随 AI 状态
            s_accentBarImg.color = accentColor;
            if (s_topAccentImg != null)
                s_topAccentImg.color = WithAlpha(accentColor, 0.50f);
            s_badgeBgImg.color = new Color(accentColor.r * 0.24f, accentColor.g * 0.24f, accentColor.b * 0.24f, 0.88f);
            if (s_badgeOutline != null)
                s_badgeOutline.effectColor = WithAlpha(accentColor, 0.62f);
            s_badgeText.color = Lighten(accentColor, 0.22f);

            // 文本格式化按 10Hz 节流（状态切换时立即刷新），避免高频字符串 GC
            if (mode == s_lastHudMode && (now - s_lastHudRefreshTime) < 0.10f)
                return;
            s_lastHudRefreshTime = now;
            s_lastHudMode = mode;

            bool zh = Plugin.IsChinese();
            string badge = FormatBadge(mode, zh);
            SetTextIfChanged(s_badgeText, badge, ref s_lastBadgeStr);

            string detail = FormatDetail(snap, mode, zh);
            SetTextIfChanged(s_detailText, detail, ref s_lastDetailStr);

            float speedScale = ResolveDisplaySpeedScale();
            int curDisp = (int)MathF.Round(MathF.Abs(snap.CurrentSpeedMps) * speedScale, MidpointRounding.AwayFromZero);
            int tgtDisp = (int)MathF.Round(MathF.Abs(snap.TargetSpeedMps) * speedScale, MidpointRounding.AwayFromZero);
            string hexAccent = ColorToHex(Lighten(accentColor, 0.16f));
            string revMark = snap.TargetSpeedMps < -0.15f ? "R " : string.Empty;
            string spdStr = snap.InManualOverride
                ? $"<color=#F2F8FF>{curDisp}</color> <size=11><color=#8BA1B8>km/h</color></size>"
                : $"<color=#F2F8FF>{curDisp}</color> <color=#6D8299>→</color> <color=#{hexAccent}>{revMark}{tgtDisp}</color> <size=11><color=#8BA1B8>km/h</color></size>";
            SetTextIfChanged(s_speedText, spdStr, ref s_lastSpeedStr);

            string etaStr = FormatRemainingAndEta(snap, zh);
            SetTextIfChanged(s_etaText, etaStr, ref s_lastEtaStr);

            string subStr = FormatSubTelemetry(snap, zh);
            SetTextIfChanged(s_telemetryText, subStr, ref s_lastTelemetryStr);

            KeyCode key = Plugin.ToggleVisualsKey != null ? Plugin.ToggleVisualsKey.Value : KeyCode.F8;
            string hkStr = key != KeyCode.None ? "[" + key + "]" : string.Empty;
            SetTextIfChanged(s_hotkeyText, hkStr, ref s_lastHotkeyStr);
        }

        private static void HideStatusHud()
        {
            s_hudVisible = false;
            if (s_hudCardGo != null && s_hudCardGo.activeSelf)
                s_hudCardGo.SetActive(false);
        }

        /// <summary>
        /// 对齐原版 DrivingPanel.SyncCompactSpeedText 的表显换算（m/s * 3.6 * compactSpeedDisplayScale，原版约 5.4 倍），
        /// 确保顶部 AI 状态面板与车内仪表盘 KM/H 读数完全一致。
        /// </summary>
        private static float ResolveDisplaySpeedScale()
        {
            try
            {
                float s = DrivingPanel.compactSpeedDisplayScale;
                if (s > 0.5f && s < 6f)
                    return 3.6f * s;
            }
            catch { }
            return 3.6f * 1.5f;
        }

        private static string FormatBadge(VisualMode mode, bool zh) => mode switch
        {
            VisualMode.Highway => zh ? "高速巡航" : "HIGHWAY",
            VisualMode.ForestWeave => zh ? "林间绕障" : "FOREST WEAVE",
            VisualMode.CurvePace => zh ? "弯道控速" : "CURVE PACE",
            VisualMode.TightGap => zh ? "窄隙控速" : "TIGHT GAP",
            VisualMode.ChunkWait => zh ? "区块缓冲" : "CHUNK WAIT",
            VisualMode.ShieldBrake => zh ? "护盾制动" : "SHIELD BRAKE",
            VisualMode.YieldHuman => zh ? "礼让行人" : "YIELD HUMAN",
            VisualMode.FenceRunup => zh ? "破栏助跑" : "FENCE RUN-UP",
            VisualMode.FenceBreach => zh ? "穿越围栏" : "BREACH FENCE",
            VisualMode.ManeuverReverse => zh ? "倒车脱困" : "REVERSING",
            VisualMode.ManeuverForward => zh ? "掉头绕行" : "MANEUVER",
            VisualMode.Replanning => zh ? "后台重算" : "REPLANNING",
            VisualMode.Approaching => zh ? "即将抵达" : "APPROACHING",
            VisualMode.ManualOverride => zh ? "手动接管" : "MANUAL",
            _ => zh ? "自动巡航" : "CRUISING"
        };

        private static string FormatDetail(UnityAutopilotBridge.VisualTelemetrySnapshot snap, VisualMode mode, bool zh)
        {
            string road = FormatRoadTier(snap.RoadTier, zh);
            return mode switch
            {
                VisualMode.ManualOverride => zh ? "松开方向键后自动恢复导航" : "Release keys to resume AI",
                VisualMode.YieldHuman => zh ? "前方发现幸存者 · 暂停礼让" : "Human ahead · Holding safely",
                VisualMode.FenceRunup => zh ? "自动直退拉开助跑距离" : "Reversing to build breach speed",
                VisualMode.FenceBreach => zh ? "可破坏围栏捷径 · 定向冲破" : "Breaching breakable fence shortcut",
                VisualMode.ManeuverReverse => zh ? "局部混合 A* 规划倒车脱困" : "Hybrid A* reverse recovery",
                VisualMode.ManeuverForward => zh ? "局部混合 A* 调整车头朝向" : "Hybrid A* heading recovery",
                VisualMode.Replanning => zh ? "动态路况更新 · 无停顿重算中" : "Live rerouting in background",
                VisualMode.ShieldBrake => float.IsFinite(snap.ShieldFreeDistM)
                    ? (zh ? $"安全护盾触发 · 前方 {snap.ShieldFreeDistM:0.0}m" : $"Safety shield · {snap.ShieldFreeDistM:0.0}m clear")
                    : (zh ? "安全护盾触发 · 主动减速" : "Safety shield active"),
                VisualMode.ChunkWait => zh ? "前方地图物理加载中 · 缓冲限速" : "Streaming ahead chunks",
                VisualMode.CurvePace => zh ? $"{road} · 按曲率平滑过弯" : $"{road} · Curvature speed cap",
                VisualMode.TightGap => zh ? $"{road} · 窄净空谨慎通行" : $"{road} · Tight clearance cap",
                VisualMode.ForestWeave => zh ? $"野外林区 · 平滑绕树 +{snap.CorridorMaxOffsetM:0.0}m" : $"Forest · Weaving +{snap.CorridorMaxOffsetM:0.0}m",
                VisualMode.Approaching => zh ? "进入终点减速包络 · 平稳停靠" : "Smooth arrival deceleration",
                VisualMode.Highway => zh ? $"{road} · 平滑高速巡航" : $"{road} · Smooth highway cruise",
                _ => zh ? $"{road} · 平滑巡航中" : $"{road} · Smooth cruising"
            };
        }

        private static string FormatRoadTier(byte tier, bool zh) => tier switch
        {
            3 => zh ? "主干公路" : "Highway",
            2 => zh ? "城镇公路" : "Secondary",
            4 => zh ? "城区街道" : "Street",
            1 => zh ? "乡间土路" : "Dirt Road",
            _ => zh ? "野外林区" : "Off-Road"
        };

        private static string FormatRemainingAndEta(UnityAutopilotBridge.VisualTelemetrySnapshot snap, bool zh)
        {
            if (!snap.HasRoute)
                return zh ? "正在规划路径..." : "Computing route...";

            float dist = snap.RemainingDistanceM;
            string distStr = dist >= 1000f ? $"{dist / 1000f:0.00} km" : $"{dist:0} m";

            int sec = Math.Max(0, (int)MathF.Round(snap.EstimatedRemainingSec));
            string etaStr;
            if (sec >= 60)
                etaStr = zh ? $"{sec / 60}分{sec % 60:00}秒" : $"{sec / 60}m {sec % 60:00}s";
            else
                etaStr = zh ? $"{sec}秒" : $"{sec}s";

            return zh ? $"剩余 {distStr} · 约 {etaStr}" : $"REM {distStr} · ETA {etaStr}";
        }

        private static string FormatSubTelemetry(UnityAutopilotBridge.VisualTelemetrySnapshot snap, bool zh)
        {
            if (snap.ShieldCapped && float.IsFinite(snap.ShieldFreeDistM))
                return zh ? $"护盾 {snap.ShieldFreeDistM:0.0}m" : $"Shield {snap.ShieldFreeDistM:0.0}m";

            if (snap.MinClearanceM < 4.5f)
            {
                float clr = MathF.Max(0f, snap.MinClearanceM);
                return zh ? $"净空 {clr:0.0}m · 偏航 {snap.OffRouteDistanceM:0.0}m" : $"Clr {clr:0.0}m · Off {snap.OffRouteDistanceM:0.0}m";
            }

            if (snap.OffRouteDistanceM >= 1.2f)
                return zh ? $"偏航 {snap.OffRouteDistanceM:0.0}m" : $"Off-route {snap.OffRouteDistanceM:0.0}m";

            int steerPct = (int)MathF.Round(MathF.Abs(snap.SteerCmd) * 100f);
            string steerDir = snap.SteerCmd > 0.08f ? (zh ? "左" : "L") : (snap.SteerCmd < -0.08f ? (zh ? "右" : "R") : (zh ? "直" : "C"));
            return zh ? $"舵向 {steerDir}{steerPct}%" : $"Steer {steerDir}{steerPct}%";
        }

        private static void SetTextIfChanged(Text target, string value, ref string cache)
        {
            if (target == null || string.Equals(cache, value, StringComparison.Ordinal)) return;
            cache = value;
            target.text = value;
        }

        private static Font ResolveUiFont()
        {
            try
            {
                var gc = GameController.instance;
                if (gc != null)
                {
                    if (gc.defaultFont != null) return gc.defaultFont;
                    if (gc.arialFont != null) return gc.arialFont;
                }
            }
            catch { }

            return Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf")
                   ?? Resources.GetBuiltinResource<Font>("Arial.ttf");
        }

        // =====================================================================
        // 4. 程序化 3x 抗锯齿贴图生成（纯 SetPixel，零外部资源依赖与零 ABI 隐患）
        // =====================================================================

        /// <summary>
        /// 生成 128x128 朝向 +X 的科幻双折线发光箭头（»）：主折翼清晰锐利 + 尾翼回声 + 柔和外发光，纯白底色供运行时按状态染色。
        /// </summary>
        private static void EnsureChevronSprite()
        {
            if (s_chevronSprite != null) return;

            const int size = 128;
            var tex = new Texture2D(size, size, TextureFormat.RGBA32, false);
            tex.filterMode = FilterMode.Bilinear;
            tex.wrapMode = TextureWrapMode.Clamp;

            for (int y = 0; y < size; y++)
            {
                float v = ((y + 0.5f) / size) * 2f - 1f;
                float av = MathF.Abs(v);
                for (int x = 0; x < size; x++)
                {
                    float u = ((x + 0.5f) / size) * 2f - 1f;

                    // 主前翼折线（尖端在 +0.58，翼展 ±0.74）
                    float dMain = ChevronSignedDist(u, av, apexU: 0.58f, slope: 0.86f, halfThick: 0.135f, maxWingV: 0.74f);
                    float mainCore = SmoothStep(0.032f, -0.020f, dMain);
                    float mainGlow = 0.42f * MathF.Exp(-(MathF.Max(0f, dMain) * MathF.Max(0f, dMain)) / 0.022f)
                                     * SmoothStep(0.92f, 0.55f, av);

                    // 副尾翼回声折线（尖端在 -0.06，翼展 ±0.54）
                    float dEcho = ChevronSignedDist(u, av, apexU: -0.06f, slope: 0.86f, halfThick: 0.085f, maxWingV: 0.54f);
                    float echoCore = 0.68f * SmoothStep(0.030f, -0.018f, dEcho);
                    float echoGlow = 0.24f * MathF.Exp(-(MathF.Max(0f, dEcho) * MathF.Max(0f, dEcho)) / 0.018f)
                                     * SmoothStep(0.75f, 0.40f, av);

                    // 边缘柔切，防止最外一圈像素产生硬切边
                    float edgeFade = SmoothStep(0.98f, 0.84f, MathF.Max(MathF.Abs(u), av));
                    float alpha = Math.Clamp((MathF.Max(mainCore, echoCore) + mainGlow + echoGlow * 0.7f) * edgeFade, 0f, 1f);
                    tex.SetPixel(x, y, new Color(1f, 1f, 1f, alpha));
                }
            }

            tex.Apply(false, false);
            UnityEngine.Object.DontDestroyOnLoad(tex);
            s_chevronTex = tex;
            s_chevronSprite = Sprite.Create(tex, new Rect(0, 0, size, size), new Vector2(0.5f, 0.5f), size);
            UnityEngine.Object.DontDestroyOnLoad(s_chevronSprite);
        }

        private static float ChevronSignedDist(float u, float av, float apexU, float slope, float halfThick, float maxWingV)
        {
            float spineU = apexU - slope * av;
            // 越靠翼尖越纤细，呈现出凌厉的科幻箭头轮廓
            float taper = 1f - 0.42f * Math.Clamp(av / MathF.Max(0.1f, maxWingV), 0f, 1f);
            float du = MathF.Abs(u - spineU) - halfThick * taper;
            float dv = av - maxWingV;
            float outX = MathF.Max(du, 0f);
            float outY = MathF.Max(dv, 0f);
            float outside = MathF.Sqrt(outX * outX + outY * outY);
            float inside = MathF.Min(MathF.Max(du, dv), 0f);
            return outside + inside;
        }

        /// <summary>
        /// 生成 128x128 全息分段目标环贴图（近终点时贴地旋转呼吸提示）。
        /// </summary>
        private static void EnsureBeaconSprite()
        {
            if (s_beaconSprite != null) return;

            const int size = 128;
            var tex = new Texture2D(size, size, TextureFormat.RGBA32, false);
            tex.filterMode = FilterMode.Bilinear;
            tex.wrapMode = TextureWrapMode.Clamp;

            for (int y = 0; y < size; y++)
            {
                float v = ((y + 0.5f) / size) * 2f - 1f;
                for (int x = 0; x < size; x++)
                {
                    float u = ((x + 0.5f) / size) * 2f - 1f;
                    float r = MathF.Sqrt(u * u + v * v);
                    float ang = MathF.Atan2(v, u);
                    float seg = MathF.Abs(MathF.Sin(ang * 2f)); // 4 段全息外环
                    float segMask = SmoothStep(0.18f, 0.34f, seg);

                    float outerRing = SmoothStep(0.055f, 0.015f, MathF.Abs(r - 0.76f)) * segMask;
                    float innerRing = 0.65f * SmoothStep(0.032f, 0.010f, MathF.Abs(r - 0.44f));
                    float centerDot = 0.75f * SmoothStep(0.14f, 0.05f, r);
                    float halo = 0.25f * MathF.Exp(-((r - 0.76f) * (r - 0.76f)) / 0.015f) * segMask
                                 + 0.14f * MathF.Exp(-(r * r) / 0.14f);

                    float alpha = Math.Clamp((MathF.Max(outerRing, MathF.Max(innerRing, centerDot)) + halo) * SmoothStep(0.98f, 0.88f, r), 0f, 1f);
                    tex.SetPixel(x, y, new Color(1f, 1f, 1f, alpha));
                }
            }

            tex.Apply(false, false);
            UnityEngine.Object.DontDestroyOnLoad(tex);
            s_beaconTex = tex;
            s_beaconSprite = Sprite.Create(tex, new Rect(0, 0, size, size), new Vector2(0.5f, 0.5f), size);
            UnityEngine.Object.DontDestroyOnLoad(s_beaconSprite);
        }

        private static void EnsureHudSprites()
        {
            if (s_hudCardSprite == null)
            {
                const int size = 96;
                const float radius = 12f;
                var tex = new Texture2D(size, size, TextureFormat.RGBA32, false);
                tex.filterMode = FilterMode.Bilinear;
                tex.wrapMode = TextureWrapMode.Clamp;

                for (int y = 0; y < size; y++)
                {
                    float v = y + 0.5f;
                    float dv = MathF.Min(v, size - v);
                    float topRatio = v / size;
                    for (int x = 0; x < size; x++)
                    {
                        float u = x + 0.5f;
                        float du = MathF.Min(u, size - u);

                        float qx = MathF.Max(radius - du, 0f);
                        float qy = MathF.Max(radius - dv, 0f);
                        float dIn = (qx == 0f && qy == 0f)
                            ? MathF.Min(du, dv)
                            : (radius - MathF.Sqrt(qx * qx + qy * qy));

                        float cov = SmoothStep(-0.6f, 0.6f, dIn);
                        if (cov <= 0.001f)
                        {
                            tex.SetPixel(x, y, Color.clear);
                            continue;
                        }

                        // 深邃半透明磨砂底色 + 顶部微弱玻璃高光 + 1.5px 银蓝科幻细边
                        float border = 1f - SmoothStep(1.0f, 2.3f, dIn);
                        float sheen = 0.055f * SmoothStep(0.45f, 1.0f, topRatio);
                        float r = 0.045f + sheen + border * 0.24f;
                        float g = 0.070f + sheen * 1.15f + border * 0.42f;
                        float b = 0.115f + sheen * 1.35f + border * 0.52f;
                        float a = (0.84f + border * 0.12f) * cov;
                        tex.SetPixel(x, y, new Color(r, g, b, a));
                    }
                }

                tex.Apply(false, false);
                UnityEngine.Object.DontDestroyOnLoad(tex);
                s_hudCardTex = tex;
                s_hudCardSprite = Sprite.Create(
                    tex, new Rect(0, 0, size, size), new Vector2(0.5f, 0.5f), 100f,
                    0u, SpriteMeshType.FullRect, new Vector4(24f, 24f, 24f, 24f));
                UnityEngine.Object.DontDestroyOnLoad(s_hudCardSprite);
            }

            if (s_pillSprite == null)
            {
                const int size = 48;
                const float radius = 10f;
                var tex = new Texture2D(size, size, TextureFormat.RGBA32, false);
                tex.filterMode = FilterMode.Bilinear;
                tex.wrapMode = TextureWrapMode.Clamp;

                for (int y = 0; y < size; y++)
                {
                    float dv = MathF.Min(y + 0.5f, size - (y + 0.5f));
                    for (int x = 0; x < size; x++)
                    {
                        float du = MathF.Min(x + 0.5f, size - (x + 0.5f));
                        float qx = MathF.Max(radius - du, 0f);
                        float qy = MathF.Max(radius - dv, 0f);
                        float dIn = (qx == 0f && qy == 0f)
                            ? MathF.Min(du, dv)
                            : (radius - MathF.Sqrt(qx * qx + qy * qy));
                        float cov = SmoothStep(-0.6f, 0.6f, dIn);
                        tex.SetPixel(x, y, new Color(1f, 1f, 1f, cov));
                    }
                }

                tex.Apply(false, false);
                UnityEngine.Object.DontDestroyOnLoad(tex);
                s_pillTex = tex;
                s_pillSprite = Sprite.Create(
                    tex, new Rect(0, 0, size, size), new Vector2(0.5f, 0.5f), 100f,
                    0u, SpriteMeshType.FullRect, new Vector4(12f, 12f, 12f, 12f));
                UnityEngine.Object.DontDestroyOnLoad(s_pillSprite);
            }
        }

        private static float SmoothStep(float edge0, float edge1, float x)
        {
            float t = Math.Clamp((x - edge0) / (edge1 - edge0), 0f, 1f);
            return t * t * (3f - 2f * t);
        }

        private static Color WithAlpha(Color c, float a) => new Color(c.r, c.g, c.b, Math.Clamp(a, 0f, 1f));

        private static Color Lighten(Color c, float amt) => new Color(
            Math.Clamp(c.r + (1f - c.r) * amt, 0f, 1f),
            Math.Clamp(c.g + (1f - c.g) * amt, 0f, 1f),
            Math.Clamp(c.b + (1f - c.b) * amt, 0f, 1f),
            c.a);

        private static string ColorToHex(Color c)
        {
            int r = Math.Clamp((int)MathF.Round(c.r * 255f), 0, 255);
            int g = Math.Clamp((int)MathF.Round(c.g * 255f), 0, 255);
            int b = Math.Clamp((int)MathF.Round(c.b * 255f), 0, 255);
            return $"{r:X2}{g:X2}{b:X2}";
        }
    }
}
