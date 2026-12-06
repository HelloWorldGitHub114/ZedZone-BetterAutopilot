using System;
using HarmonyLib;
using UnityEngine;

namespace ZedZone.BetterAutopilot;

[HarmonyPatch(typeof(VehicleAutopilot), nameof(VehicleAutopilot.SetDestination), typeof(Vector2))]
internal static class Patch_VehicleAutopilot_SetDestination
{
    [HarmonyPrefix]
    private static void Prefix(VehicleAutopilot __instance, Vector2 world) =>
        UnityAutopilotBridge.RecordDestination(__instance, world);
}

[HarmonyPatch(typeof(VehicleAutopilot), nameof(VehicleAutopilot.ClearDestination))]
internal static class Patch_VehicleAutopilot_ClearDestination
{
    [HarmonyPostfix]
    private static void Postfix(VehicleAutopilot __instance) => UnityAutopilotBridge.Cleanup(__instance, true);
}

[HarmonyPatch(typeof(VehicleAutopilot), nameof(VehicleAutopilot.Drive))]
internal static class Patch_VehicleAutopilot_Drive
{
    [HarmonyPrefix]
    private static bool Prefix(VehicleAutopilot __instance) =>
        __instance == null || !__instance.HasLocalDriver() || !UnityAutopilotBridge.TryDrive(__instance);
}

[HarmonyPatch(typeof(VehicleAutopilot), nameof(VehicleAutopilot.OnResumeFromManual))]
internal static class Patch_VehicleAutopilot_OnResumeFromManual
{
    [HarmonyPostfix]
    private static void Postfix(VehicleAutopilot __instance) => UnityAutopilotBridge.OnResumeFromManual(__instance);
}

[HarmonyPatch(typeof(VehicleAutopilot), nameof(VehicleAutopilot.ReleaseControl))]
internal static class Patch_VehicleAutopilot_ReleaseControl
{
    [HarmonyPostfix]
    private static void Postfix(VehicleAutopilot __instance) => UnityAutopilotBridge.OnManualRelease(__instance);
}

[HarmonyPatch(typeof(VehicleAutopilot), nameof(VehicleAutopilot.OnDisable))]
internal static class Patch_VehicleAutopilot_OnDisable
{
    [HarmonyPrefix]
    private static void Prefix(VehicleAutopilot __instance) => UnityAutopilotBridge.Cleanup(__instance, true);
}

[HarmonyPatch(typeof(VehicleAutopilot), nameof(VehicleAutopilot.Fail), typeof(int))]
internal static class Patch_VehicleAutopilot_Fail_Log
{
    [HarmonyPrefix]
    private static void Prefix(VehicleAutopilot __instance, int textId)
    {
        if (Plugin.VerboseLog.Value && __instance != null)
            Plugin.LogVerbose($"[Fail] textId=0x{textId:X}, state={__instance.CurrentState}, limit={__instance.speedLimit}");
    }
}

[HarmonyPatch(typeof(BasicVehicle), nameof(BasicVehicle.Update))]
internal static class Patch_BasicVehicle_Update_DebugDump
{
    private static int lastVisualFrame = -1;
    private static int lastDumpFrame = -1;

    [HarmonyPostfix]
    private static void Postfix(BasicVehicle __instance)
    {
        if (__instance == null) return;

        // 每渲染帧仅刷新一次世界空间科幻路径箭头与顶部 AI 状态面板，保证 60-144Hz 丝滑流动且零重复开销
        int frame = Time.frameCount;
        if (lastVisualFrame != frame)
        {
            lastVisualFrame = frame;
            AutopilotOverlay.TickFrame();
        }

        if (!Plugin.EnableDebugColliderDump.Value || lastDumpFrame == frame ||
            !GameInputManager.GetKeyDown(KeyCode.F9)) return;
        var autopilot = __instance.GetComponent<VehicleAutopilot>();
        if (autopilot == null || !autopilot.HasLocalDriver()) return;
        lastDumpFrame = frame;
        UnityAutopilotBridge.DumpNearbyColliders(__instance);
    }
}

[HarmonyPatch(typeof(DrivingPanel), nameof(DrivingPanel.ClosePanel))]
internal static class Patch_DrivingPanel_ClosePanel_Overlay
{
    [HarmonyPostfix]
    private static void Postfix()
    {
        UnityAutopilotBridge.ClearVisualTelemetry();
        AutopilotOverlay.HideImmediate();
    }
}
