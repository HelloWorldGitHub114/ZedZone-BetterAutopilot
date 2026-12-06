using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json;
using BepInEx;
using BepInEx.Logging;
using BepInEx.Unity.IL2CPP;
using HarmonyLib;
using Il2CppInterop.Runtime.Injection;
using UnityEngine;

namespace ZedZone.AutopilotLab
{
    internal sealed class LabTestSpec
    {
        public string Id { get; set; } = "";
        public float StartX { get; set; }
        public float StartY { get; set; }
        public float HeadingDeg { get; set; }
        public float GoalX { get; set; }
        public float GoalY { get; set; }
        public float TimeLimitSec { get; set; } = 25f;
        public bool WaitGoalChunkReady { get; set; } = true;
        public List<float> ScreenshotTimesSec { get; set; } = new List<float>();
    }

    internal sealed class LabJobConfig
    {
        public string RunId { get; set; } = "";
        public string Mode { get; set; } = "vanilla";
        public string OutputDir { get; set; } = "";
        public string SaveFilePath { get; set; } = "";
        public string CharacterId { get; set; } = "";
        public bool MuteAudio { get; set; } = true;
        public bool RunSystemId { get; set; } = true;
        public int PreferredVehicleId { get; set; } = 13;
        public bool ForceSpawnPreferredVehicle { get; set; } = false;
        public bool InstallUniversalChip { get; set; } = false;
        public float WatchdogTimeoutSec { get; set; } = 210f;
        public List<LabTestSpec> Tests { get; set; } = new List<LabTestSpec>();
    }

    /// <summary>
    /// 仅用于开发期真机自动化评测与系统辨识的独立观测插件；
    /// 当插件旁不存在 job.json 时完全保持静默，不挂任何钩子或组件。
    /// </summary>
    [BepInPlugin("zedzone.autopilotlab", "Autopilot Lab", "0.1.0")]
    public sealed class LabPlugin : BasePlugin
    {
        internal static ManualLogSource Logs { get; private set; }
        internal static LabJobConfig ActiveJob { get; private set; }
        private static GameObject s_driverGo;

        public override void Load()
        {
            Logs = Log;

            string asmDir = Path.GetDirectoryName(typeof(LabPlugin).Assembly.Location) ?? ".";
            string jobPath = Path.Combine(asmDir, "job.json");
            if (!File.Exists(jobPath))
            {
                Logs.LogInfo("AutopilotLab loaded in inert mode (no job.json found).");
                return;
            }

            try
            {
                string json = File.ReadAllText(jobPath);
                var opts = new JsonSerializerOptions { PropertyNameCaseInsensitive = true };
                ActiveJob = JsonSerializer.Deserialize<LabJobConfig>(json, opts);
                if (ActiveJob == null || string.IsNullOrWhiteSpace(ActiveJob.OutputDir))
                {
                    Logs.LogError("AutopilotLab job.json is invalid or missing OutputDir.");
                    return;
                }

                Directory.CreateDirectory(ActiveJob.OutputDir);

                var harmony = new Harmony("zedzone.autopilotlab");
                LabSafetyPatches.Apply(harmony);

                ClassInjector.RegisterTypeInIl2Cpp<LabDriver>();
                s_driverGo = new GameObject("AutopilotLabDriver");
                s_driverGo.hideFlags = HideFlags.HideAndDontSave;
                UnityEngine.Object.DontDestroyOnLoad(s_driverGo);
                s_driverGo.AddComponent<LabDriver>();
                try { Application.runInBackground = true; } catch { }

                Logs.LogInfo($"AutopilotLab armed: runId={ActiveJob.RunId}, mode={ActiveJob.Mode}, tests={ActiveJob.Tests.Count}");
            }
            catch (Exception ex)
            {
                Logs.LogError($"AutopilotLab failed to initialize: {ex}");
            }
        }
    }
}
