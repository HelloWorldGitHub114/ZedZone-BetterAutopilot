using System;

namespace ZedZone.BetterAutopilot.Core;

/// <summary>
/// 摩擦圆耦合前后向时间最优速度规划器（TOPP）：
/// 1. 按平滑走廊逐站真实曲率与净空裕度计算每站最高安全车速（宽弯释放更高轮胎侧向抓地力，窄弯保持稳妥裕度）；
/// 2. 区分“直道并行路边护栏”与“弯心贴障”，避免直路旁有护栏就被误限死到 4–5 m/s；
/// 3. 自远端向车头做逆向制动积分（计入转弯-制动摩擦圆耦合），使车辆在入弯前尽可能保持满油门，延迟到最优制动点才平稳降速。
/// </summary>
public static class SpeedProfile
{
    public static (float TargetSpeed, bool EmergencyBrake, SpeedCapReason Reason) Evaluate(DriveConfig config, VehicleSpec spec,
        AutopilotRouteData route, float progress, LocalPath path, float remDist, SafetyShieldResult shield = default,
        SpeedCapReason prevReason = SpeedCapReason.None)
    {
        float roadLimit = MathF.Min(config.RoadSpeed(route.TierAt(progress)), spec.MaxSpeed);
        float curvMin = roadLimit;
        float clearMin = roadLimit;
        float hairpinMin = roadLimit;
        float blockedMin = roadLimit;
        float arrivalMin = roadLimit;

        float horizon = MathF.Min(route.Length - progress, LocalPath.Horizon + 24f);
        float baseBrake = MathF.Min(VehicleModel.BrakeDeceleration * 0.80f, MathF.Max(config.PlanningBrake, 4.45f));
        float nearBend = path.IsBlocked ? 0.12f : 0f;
        bool hairpinAhead = false;
        Vec2 curTan = route.TangentAt(progress);

        // 按车辆制动包络（极速）与车身扫掠长度动态计算侧向摩擦圆冗余：
        // 短车身且极速 <=11.5 m/s 的敏捷车型制动距仅 ~10m、扫掠余量大，在已预测畅通且两侧宽裕的平缓弯道可安全释放至 7.40 m/s²（约 90% 轮胎极限），
        // 尽量不在林间/公路平缓弯降速；长车身重卡与 15–20 m/s 高速车自动保留 7.05 m/s² 稳妥冗余。
        float speedReserve = Math.Clamp((spec.MaxSpeed - 11.5f) / 3.0f, 0f, 1f);
        float sizeReserve = Math.Clamp((spec.Length - 4.6f) / 1.0f, 0f, 1f);
        float reserve = MathF.Max(speedReserve, sizeReserve);
        float maxLatCap = 7.40f - 0.35f * reserve;
        float opennessSpan = 0.52f + 0.30f * reserve;
        float openBonusMax = 0.54f - 0.10f * reserve;

        // 1. 走廊覆盖范围内的逐站物理包络（使用连续平滑走廊曲率与精确净空）
        for (int station = 1; station < path.PointCount; station++)
        {
            float ahead = path.DistanceAt(station);
            float gap = path.ClearanceAt(station);
            float curv = path.CurvatureAt(station);
            float localBend = MathF.Max(curv, path.MaxCurvatureInWindow(ahead - 3f, ahead + 3f));
            if (ahead <= 28f) nearBend = MathF.Max(nearBend, localBend);
            if (ahead <= 36f && Vec2.Dot(curTan, route.TangentAt(progress + ahead)) < -0.35f)
                hairpinAhead = true;

            // 1a. 曲率速度上限：宽缓弯利用实测轮胎 8.2 m/s² 极限，敏捷车在预测畅通且净空充足的弯道最高释放至 7.40 m/s²；急窄弯保留稳妥裕度
            if (curv >= 0.018f)
            {
                float openness = Math.Clamp((gap - 0.34f) / opennessSpan, 0f, 1f);
                float sharpness = Math.Clamp((curv - 0.08f) / 0.10f, 0f, 1f);
                float bonusScale = !path.IsBlocked ? openBonusMax : 0.44f;
                float effLat = MathF.Min(maxLatCap, config.LateralAcceleration * (0.94f + bonusScale * openness * (1f - 0.36f * sharpness)));
                float cornerV2 = effLat / curv;
                float turnUsage = Math.Clamp(effLat / 8.2f, 0f, 0.88f - 0.02f * reserve);
                float decel = baseBrake * (1f - 0.30f * turnUsage);
                float allowedV2 = cornerV2 + 2f * decel * MathF.Max(0f, ahead - 1.50f);
                float cand = MathF.Sqrt(MathF.Max(0f, allowedV2));
                if (cand < curvMin) curvMin = cand;
            }

            // 1b. 窄净空速度上限：仅在宽阔主干公路（Tier>=3）直道减少无故净空降速，城镇街道/土路/密林与急弯窄门保留完整安全裕度
            byte stationTier = route.TierAt(progress + ahead);
            bool offroadStation = stationTier == 0;
            bool hwyStation = stationTier >= 3;
            float bendOnset = (hwyStation ? 0.028f : 0.025f) - (hwyStation ? 0.006f : 0.003f) * reserve;
            float bendFactor = Math.Clamp((localBend - bendOnset) / 0.055f, 0f, 1f);
            if (path.IsBlocked) bendFactor = MathF.Max(bendFactor, 0.75f);
            float gapThresh = (offroadStation ? 0.35f : 0.42f) + (offroadStation ? 0.24f : 0.26f) * bendFactor;
            if (gap < gapThresh)
            {
                float agility = 1f - reserve;
                float straightBoost = (hwyStation ? 0.65f : (offroadStation ? 0.40f : 0.20f)) * agility;
                float baseSpd = (offroadStation ? 7.9f + straightBoost : 6.8f + straightBoost)
                    - (offroadStation ? 4.0f + straightBoost : 3.6f + straightBoost) * bendFactor;
                float spanSpd = 6.2f - (offroadStation ? 1.3f : 1.5f) * bendFactor;
                float passSpeed = baseSpd + spanSpd * Math.Clamp(gap / gapThresh, 0f, 1f);
                float decel = baseBrake * (0.92f - 0.30f * bendFactor);
                float allowedV2 = passSpeed * passSpeed + 2f * decel * MathF.Max(0f, ahead - 2.0f);
                float cand = MathF.Sqrt(MathF.Max(0f, allowedV2));
                if (cand < clearMin) clearMin = cand;
            }
        }

        // 2. 走廊视距之外（34m..58m）的宏观弯道提前制动预判（保障高速 16–20 m/s 车入急弯不甩出）
        float beyondStart = MathF.Max(4f, path.PointCount > 0 ? path.DistanceAt(path.PointCount - 1) + 2f : 4f);
        for (float ahead = beyondStart; ahead <= horizon; ahead += 2.5f)
        {
            if (ahead <= 38f && Vec2.Dot(curTan, route.TangentAt(progress + ahead)) < -0.35f)
                hairpinAhead = true;
            float span = (progress + ahead >= 3.5f && progress + ahead + 3.5f <= route.Length) ? 3.5f : 2.5f;
            float routeCurv = LocalPath.Curvature(route.PointAt(progress + ahead - span),
                route.PointAt(progress + ahead), route.PointAt(progress + ahead + span));
            if (routeCurv < 0.024f) continue;
            float effLat = MathF.Min(6.5f, config.LateralAcceleration * 1.24f);
            float allowedV2 = effLat / routeCurv + 2f * baseBrake * MathF.Max(0f, ahead - 1.8f);
            float cand = MathF.Sqrt(MathF.Max(0f, allowedV2));
            if (cand < curvMin) curvMin = cand;
        }

        // 大角度发卡回转（>110° 反向折返）且近处极窄时保留保守兜底，防止车尾甩墙
        if (hairpinAhead && path.MinClearanceAheadM < 0.56f)
        {
            float cand = 3.2f + 4.8f * Math.Clamp(path.MinClearanceAheadM / 0.56f, 0f, 1f);
            if (cand < hairpinMin) hairpinMin = cand;
        }

        if (path.IsBlocked)
        {
            float cand = MathF.Sqrt(2f * (baseBrake * 0.82f) * MathF.Max(0f, path.FirstBlockedDistM - 2.15f));
            if (cand < blockedMin) blockedMin = cand;
        }

        // 终点平顺刹停包络：留出二值油门到行车制动的切换缓冲，避免冲过终点后再倒车找位
        float arrivalCap = remDist <= config.ArrivalRadius * 0.62f ? 0f :
            MathF.Sqrt(2f * (baseBrake * 0.72f) * MathF.Max(0f, remDist - 1.05f));
        if (arrivalCap < arrivalMin) arrivalMin = arrivalCap;

        // 严格取所有物理包络的真实最小值保证零碰撞，同时对“曲率限速 vs 窄净空限速”引入双向滞回死区（±0.70 m/s），
        // 避免同一窄弯入弯过程中两条制动包络曲线仅差零点几 m/s 时来回交替抢占瓶颈归因。
        float target = roadLimit;
        SpeedCapReason baseReason = target < spec.MaxSpeed - 0.05f ? SpeedCapReason.RoadCap : SpeedCapReason.None;
        SpeedCapReason reason = baseReason;

        bool curvActive = curvMin < roadLimit - 0.05f;
        bool clearActive = clearMin < roadLimit - 0.05f;
        if (curvActive && clearActive)
        {
            target = MathF.Min(curvMin, clearMin);
            if (prevReason == SpeedCapReason.StationClearance)
                reason = curvMin < clearMin - 0.70f ? SpeedCapReason.Curvature : SpeedCapReason.StationClearance;
            else
                reason = clearMin < curvMin - 0.70f ? SpeedCapReason.StationClearance : SpeedCapReason.Curvature;
        }
        else if (curvActive)
        {
            target = curvMin;
            reason = SpeedCapReason.Curvature;
        }
        else if (clearActive)
        {
            target = clearMin;
            reason = SpeedCapReason.StationClearance;
        }

        // 与车辆真实纵向松油/制动门限对齐：微小的 <0.75 m/s 弯道/净空波动并不会触发实车制动，
        // 仅在真正进入明显减速区间（低于巡航上限 0.80 m/s，退出需回升至 0.30 m/s 以内）时报告控速瓶颈。
        if (reason == SpeedCapReason.Curvature || reason == SpeedCapReason.StationClearance)
        {
            bool wasPacing = prevReason == SpeedCapReason.Curvature || prevReason == SpeedCapReason.StationClearance;
            float paceDropThresh = wasPacing ? 0.30f : 0.80f;
            if (roadLimit - target < paceDropThresh)
                reason = baseReason;
        }

        if (hairpinMin < target) { target = hairpinMin; reason = SpeedCapReason.HairpinClearance; }
        if (blockedMin < target) { target = blockedMin; reason = SpeedCapReason.CorridorBlocked; }
        if (arrivalMin < target) { target = arrivalMin; reason = SpeedCapReason.Arrival; }

        if (shield.HitDetected && shield.MaxSafeSpeed < target)
        {
            bool realShieldBrake = shield.EmergencyBrake || shield.FreeDistM < 5.5f || shield.MaxSafeSpeed < target - 0.65f;
            target = shield.MaxSafeSpeed;
            if (realShieldBrake)
                reason = SpeedCapReason.Shield;
            else if (reason == SpeedCapReason.None || reason == SpeedCapReason.RoadCap)
                reason = SpeedCapReason.StationClearance;
        }
        return (target, shield.HitDetected && shield.EmergencyBrake, reason);
    }
}
