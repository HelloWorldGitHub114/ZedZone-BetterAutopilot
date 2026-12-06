using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using HarmonyLib;
using Il2CppInterop.Runtime;
using Il2CppInterop.Runtime.InteropTypes.Arrays;
using UnityEngine;
using ZedZone.Net;

namespace ZedZone.AutopilotLab
{
    internal sealed class LabShapeDump
    {
        public string TestId { get; set; } = "";
        public List<LabShapeEntry> Shapes { get; set; } = new List<LabShapeEntry>();
    }

    internal sealed class LabShapeEntry
    {
        public int InstanceId { get; set; }
        public string Name { get; set; } = "";
        public int Layer { get; set; }
        public bool IsChar { get; set; }
        public bool IsHard { get; set; }
        public bool IsBreakable { get; set; }
        public float MinX { get; set; }
        public float MinY { get; set; }
        public float MaxX { get; set; }
        public float MaxY { get; set; }
    }

    internal sealed class LabSystemIdResult
    {
        public bool Success { get; set; }
        public int VehicleId { get; set; }
        public string VehicleName { get; set; } = "";
        public bool IsElectric { get; set; }
        public string EngineType { get; set; } = "";
        public float DeclaredMotorTopSpeed { get; set; }
        public float VehicleLength { get; set; }
        public float VehicleWidth { get; set; }
        public float SteeringAngleDeg { get; set; }
        public float SteerSlewPerSecond { get; set; }
        public float WheelBase { get; set; }
        public float MeasuredTopSpeed { get; set; }
        public float Accel0To5 { get; set; }
        public float Accel5To10 { get; set; }
        public float CoastDecel { get; set; }
        public float BrakeDecel { get; set; }
        public float BrakeStopDistanceM { get; set; }
        public float BrakeStopStartSpeed { get; set; }
        public float MeasuredTurnRadiusAt5 { get; set; }
        public float MeasuredYawRateAtMaxSteer { get; set; }
        public float MeasuredSteerSlewRate { get; set; }
    }

    internal sealed class LabTestResult
    {
        public string Id { get; set; } = "";
        public string Status { get; set; } = "PENDING";
        public string Outcome { get; set; } = "";
        public float StartX { get; set; }
        public float StartY { get; set; }
        public float GoalX { get; set; }
        public float GoalY { get; set; }
        public float EndX { get; set; }
        public float EndY { get; set; }
        public float FinalDistToGoal { get; set; }
        public float ElapsedSec { get; set; }
        public int FixedTicks { get; set; }
        public int RenderFrames { get; set; }
        public float DistanceTraveledM { get; set; }
        public float AvgSpeed { get; set; }
        public float MaxSpeed { get; set; }
        public float ThrottleOnPct { get; set; }
        public float CoastPct { get; set; }
        public float BrakePct { get; set; }
        public float DetourRatio { get; set; }
        public int ReplanCount { get; set; }
        public float SteadyStraightAvgSpeed { get; set; }
        public float PctAbove95ManualTop { get; set; }
        public float SteerDeltaRateP95 { get; set; }
        public float LateralAccelP95 { get; set; }
        public int LowSpeedGearReversals { get; set; }
        public int HardWallHits { get; set; }
        public int TerrainHits { get; set; }
        public int ScrapeContacts { get; set; }
        public int HumanHits { get; set; }
        public int ZombieHits { get; set; }
        public int SelfDamageEvents { get; set; }
        public float BodyworkHpLoss { get; set; }
        public float HpLoss { get; set; }
        public float FrameMsP50 { get; set; }
        public float FrameMsP95 { get; set; }
        public float FrameMsP99 { get; set; }
        public float FrameMsMax { get; set; }
        public int FramesOver33Ms { get; set; }
        public float UnreadyAheadPct { get; set; }
        public float ZeroObsPct { get; set; }
        public int ObsSamples { get; set; }
        public List<LabCollisionEvent> Events { get; set; } = new List<LabCollisionEvent>();
    }

    internal sealed class LabReport
    {
        public string RunId { get; set; } = "";
        public string Mode { get; set; } = "";
        public string Status { get; set; } = "RUNNING";
        public string Notes { get; set; } = "";
        public bool BetterAutopilotLoaded { get; set; }
        public float TimeScale { get; set; }
        public float FixedDeltaTime { get; set; }
        public string GameVersion { get; set; } = "";
        public List<string> PluginHashes { get; set; } = new List<string>();
        public LabSystemIdResult SystemId { get; set; }
        public List<LabTestResult> Tests { get; set; } = new List<LabTestResult>();
    }

    /// <summary>
    /// 实机 1x 自动化评测状态机：负责无感进入存档、乘车、系统辨识（T0）与 4 场景基准测试（T1-T4）。
    /// </summary>
    public sealed class LabDriver : MonoBehaviour
    {
        internal static bool IsJobActive => LabPlugin.ActiveJob != null && !s_finished;

        private enum Phase
        {
            WaitMenu = 0,
            EnteringWorld = 1,
            WaitWorldReady = 2,
            BoardVehicle = 3,
            SysIdPrepare = 4,
            SysIdWaitChunks = 5,
            SysIdSettle = 6,
            SysIdRun = 7,
            TestPrepare = 8,
            TestWaitChunks = 9,
            TestSettle = 10,
            TestRun = 11,
            FinishAndExit = 12
        }

        private enum SysSubPhase
        {
            FullThrottle = 0,
            Brake = 1,
            CoastPrep = 2,
            Coast = 3,
            TurnPrep = 4,
            TurnHold = 5
        }

        private static bool s_finished;
        private readonly Stopwatch _jobWatch = Stopwatch.StartNew();
        private readonly LabReport _report = new LabReport();
        private readonly List<string> _telemetryBuffer = new List<string>(4096);
        private readonly List<LabShapeDump> _shapeDumps = new List<LabShapeDump>();
        private readonly List<float> _frameTimesMs = new List<float>(4096);
        private readonly List<float> _steerRates = new List<float>(4096);
        private readonly List<float> _latAccels = new List<float>(4096);

        private Phase _phase = Phase.WaitMenu;
        private int _enterAttempts;
        private float _phaseStartedWallSec;
        private float _lastLogWallSec;
        private float _lastBoardDiagWallSec;
        private bool _boardSpawnTried;

        private BasicVehicle _veh;
        private VehicleAutopilot _ap;
        private HumanCharacterController _player;
        private Rigidbody2D _rb;
        private bool _rbSameTransform;

        // T0 系统辨识临时累加器
        private SysSubPhase _sysSub;
        private float _sysClock;
        private float _sysSubClock;
        private float _sysTopSpeedSum;
        private int _sysTopSpeedCount;
        private float _tAt5, _tAt10;
        private bool _got0, _got5, _got10;
        private float _t0Vel;
        private float _coastV0, _coastDt;
        private float _brakeV0, _brakePosX, _brakePosY, _brakeDt;
        private float _turnSumYawRate, _turnSumSpeed, _turnMaxSteerRate, _prevSlewedSteer;
        private int _turnSamples;
        private float _prevHeadingRad;
        private readonly LabSystemIdResult _sysResult = new LabSystemIdResult();

        // T1-T4 单测运行时状态
        private int _testIdx;
        private LabTestSpec _curSpec;
        private LabTestResult _curResult;
        private int _testTicks;
        private float _testElapsed;
        private float _startTotalHp;
        private float _startBodyworkHp;
        private float _prevX, _prevY;
        private bool _hasPrevPos;
        private float _prevFwdSpeed;
        private int _lastMotionSign;
        private float _stoppedHoldSec;
        private int _steadySumCount;
        private float _steadySumSpeed;
        private int _straightSamples;
        private int _above95Samples;
        private int _throttleTicks;
        private int _coastTicks;
        private int _brakeTicks;
        private IntPtr _lastRoutePtr;
        private int _lastRouteVer;
        private int _routeInstalls;
        private int _unreadyTicks;
        private int _obsSamples;
        private int _zeroObsSamples;
        private int _lastObsCount;
        private int _nextShotIdx;

        private Il2CppReferenceArray<Collider2D> _shapeHits;
        private Il2CppSystem.Collections.Generic.List<Bounds> _shapeBounds;

        public LabDriver(IntPtr ptr) : base(ptr) { }

        private void Awake()
        {
            DontDestroyOnLoad(gameObject);
            if (LabPlugin.ActiveJob != null)
            {
                Application.runInBackground = true;
                _report.RunId = LabPlugin.ActiveJob.RunId;
                _report.Mode = LabPlugin.ActiveJob.Mode;
                _report.GameVersion = Application.version ?? "";
                _report.TimeScale = 1f;
                _report.FixedDeltaTime = Time.fixedDeltaTime;
                CollectPluginHashes();
                LabPlugin.Logs?.LogInfo($"AutopilotLab LabDriver.Awake ok: runInBackground={Application.runInBackground}");
            }
        }

        private void Update()
        {
            if (s_finished || LabPlugin.ActiveJob == null) return;

            try
            {
                var job = LabPlugin.ActiveJob;
                Application.runInBackground = true;
                SteamCloudManager.suppressForQA = true;
                if (_phase >= Phase.BoardVehicle)
                {
                    if (MathF.Abs(Time.timeScale - 1f) > 1e-4f)
                        Time.timeScale = 1f;
                    if (Time.fixedDeltaTime < 0.02f)
                        Time.fixedDeltaTime = 1f / 30f;
                    _report.FixedDeltaTime = Time.fixedDeltaTime;
                    DismissBlockingPopups();
                }
                if (job.MuteAudio)
                    AudioListener.volume = 0f;

                float wallSec = (float)_jobWatch.Elapsed.TotalSeconds;
                if (wallSec > job.WatchdogTimeoutSec && _phase != Phase.FinishAndExit)
                {
                    LabPlugin.Logs?.LogError($"AutopilotLab watchdog timeout after {wallSec:F1}s in phase {_phase}");
                    _report.Status = "WATCHDOG_ABORT";
                    _report.Notes = $"Watchdog timeout in phase {_phase}";
                    FlushAndExit(1);
                    return;
                }

                if (_player != null)
                    _player.hp = _player.FullHP;

                if (_phase == Phase.TestRun && _curResult != null)
                {
                    float frameMs = Time.unscaledDeltaTime * 1000f;
                    _frameTimesMs.Add(frameMs);
                    _curResult.RenderFrames++;
                    if (frameMs > 33.333f)
                        _curResult.FramesOver33Ms++;

                    if (_curSpec != null && _curSpec.ScreenshotTimesSec != null &&
                        _nextShotIdx < _curSpec.ScreenshotTimesSec.Count &&
                        _testElapsed >= _curSpec.ScreenshotTimesSec[_nextShotIdx])
                    {
                        float tMark = _curSpec.ScreenshotTimesSec[_nextShotIdx];
                        _nextShotIdx++;
                        string shotDir = Path.Combine(job.OutputDir, "shots");
                        Directory.CreateDirectory(shotDir);
                        string pngPath = Path.Combine(shotDir, $"{_curSpec.Id}_t{tMark:00.0}s.png");
                        try
                        {
                            ScreenCapture.CaptureScreenshot(pngPath);
                            LabPlugin.Logs?.LogInfo($"[Shot] Captured -> {pngPath}");
                        }
                        catch (Exception sx)
                        {
                            LabPlugin.Logs?.LogWarning($"[Shot] Capture failed: {sx.Message}");
                        }
                    }
                }

                TickStateMachine(wallSec);
            }
            catch (Exception ex)
            {
                LabPlugin.Logs?.LogError($"AutopilotLab Update exception: {ex}");
                _report.Status = "EXCEPTION";
                _report.Notes = ex.ToString();
                FlushAndExit(2);
            }
        }

        private void FixedUpdate()
        {
            if (s_finished || LabPlugin.ActiveJob == null) return;

            try
            {
                if (_phase == Phase.SysIdSettle || _phase == Phase.TestSettle)
                {
                    HoldVehicleZero();
                    return;
                }

                if (_phase == Phase.SysIdRun)
                {
                    TickSysIdFixed(Time.fixedDeltaTime);
                    return;
                }

                if (_phase == Phase.TestRun)
                {
                    TickTestFixed(Time.fixedDeltaTime);
                }
            }
            catch (Exception ex)
            {
                LabPlugin.Logs?.LogError($"AutopilotLab FixedUpdate exception: {ex}");
                _report.Status = "EXCEPTION";
                _report.Notes = ex.ToString();
                FlushAndExit(2);
            }
        }

        private void TickStateMachine(float wallSec)
        {
            var job = LabPlugin.ActiveJob;

            switch (_phase)
            {
                case Phase.WaitMenu:
                {
                    if (GameController.instance != null && GameController.instance.playerCharacter != null)
                    {
                        SetPhase(Phase.WaitWorldReady, wallSec);
                        break;
                    }
                    if (GameDataManager.instance == null) break;
                    if (wallSec < 3.0f) break;

                    TryEnterConfiguredSave(wallSec);
                    break;
                }

                case Phase.EnteringWorld:
                {
                    if (GameController.instance != null && GameController.instance.playerCharacter != null)
                    {
                        SetPhase(Phase.WaitWorldReady, wallSec);
                        break;
                    }
                    if (wallSec - _phaseStartedWallSec > 30f)
                    {
                        if (_enterAttempts < 2)
                            TryEnterConfiguredSave(wallSec);
                        else
                            AbortWithError("Timed out waiting for world entry.");
                    }
                    break;
                }

                case Phase.WaitWorldReady:
                {
                    var gc = GameController.instance;
                    var mc = MapController.instance;
                    if (gc != null && gc.playerCharacter != null && mc != null && mc.IsTerrainStreamingReady())
                    {
                        _player = gc.playerCharacter;
                        SetPhase(Phase.BoardVehicle, wallSec);
                    }
                    else if (wallSec - _phaseStartedWallSec > 60f)
                    {
                        AbortWithError("Timed out waiting for terrain streaming ready.");
                    }
                    break;
                }

                case Phase.BoardVehicle:
                {
                    if (TryFindAndBoardVehicle(wallSec))
                    {
                        _testIdx = 0;
                        SetPhase(job.RunSystemId ? Phase.SysIdPrepare : Phase.TestPrepare, wallSec);
                    }
                    else if (wallSec - _phaseStartedWallSec > 25f)
                    {
                        AbortWithError("Could not find or board target vehicle.");
                    }
                    break;
                }

                case Phase.SysIdPrepare:
                {
                    var spec = new LabTestSpec
                    {
                        Id = "t0_sysid",
                        StartX = -35.0f,
                        StartY = -284.8f,
                        HeadingDeg = 0.0f,
                        GoalX = 46.0f,
                        GoalY = -284.8f,
                        TimeLimitSec = 14f,
                        WaitGoalChunkReady = true
                    };
                    PrepareVehicleAt(spec, enableAutopilot: false);
                    SetPhase(Phase.SysIdWaitChunks, wallSec);
                    break;
                }

                case Phase.SysIdWaitChunks:
                {
                    if (WaitChunksFor(new Vector2(-35.0f, -284.8f), new Vector2(46.0f, -284.8f), true, wallSec))
                    {
                        SetPhase(Phase.SysIdSettle, wallSec);
                    }
                    break;
                }

                case Phase.SysIdSettle:
                {
                    if (wallSec - _phaseStartedWallSec >= 0.8f && Time.fixedDeltaTime >= 0.02f && MathF.Abs(Time.timeScale - 1f) < 0.01f)
                    {
                        InitSysIdRun();
                        SetPhase(Phase.SysIdRun, wallSec);
                    }
                    break;
                }

                case Phase.SysIdRun:
                {
                    if (_sysResult.Success || _sysClock > 22f)
                    {
                        HoldVehicleZero();
                        _report.SystemId = _sysResult;
                        LabPlugin.Logs?.LogInfo(
                            $"[SysId] veh={_sysResult.VehicleName}(id={_sysResult.VehicleId}) vMax={_sysResult.MeasuredTopSpeed:F2} " +
                            $"a0_5={_sysResult.Accel0To5:F2} a5_10={_sysResult.Accel5To10:F2} coast={_sysResult.CoastDecel:F2} " +
                            $"brake={_sysResult.BrakeDecel:F2} stopDist={_sysResult.BrakeStopDistanceM:F2}m R5={_sysResult.MeasuredTurnRadiusAt5:F2}m");
                        _testIdx = 0;
                        SetPhase(Phase.TestPrepare, wallSec);
                    }
                    break;
                }

                case Phase.TestPrepare:
                {
                    if (_testIdx >= job.Tests.Count)
                    {
                        _report.Status = "COMPLETED";
                        SetPhase(Phase.FinishAndExit, wallSec);
                        break;
                    }

                    _curSpec = job.Tests[_testIdx];
                    PrepareVehicleAt(_curSpec, enableAutopilot: true);
                    SetPhase(Phase.TestWaitChunks, wallSec);
                    break;
                }

                case Phase.TestWaitChunks:
                {
                    var start = new Vector2(_curSpec.StartX, _curSpec.StartY);
                    var goal = new Vector2(_curSpec.GoalX, _curSpec.GoalY);
                    if (WaitChunksFor(start, goal, _curSpec.WaitGoalChunkReady, wallSec))
                    {
                        SetPhase(Phase.TestSettle, wallSec);
                    }
                    break;
                }

                case Phase.TestSettle:
                {
                    if (wallSec - _phaseStartedWallSec >= 0.8f && Time.fixedDeltaTime >= 0.02f && MathF.Abs(Time.timeScale - 1f) < 0.01f)
                    {
                        StartCurrentTest();
                        SetPhase(Phase.TestRun, wallSec);
                    }
                    break;
                }

                case Phase.TestRun:
                {
                    if (wallSec - _lastLogWallSec >= 3.0f && _curResult != null)
                    {
                        _lastLogWallSec = wallSec;
                        Vector2 p = GetVehiclePos();
                        var mc = MapController.instance;
                        var gc = GameController.instance;
                        int chunks = mc != null && mc.currentChunkList != null ? mc.currentChunkList.Count : -1;
                        Vector3 pp = _player != null ? _player.transform.position : Vector3.zero;
                        bool sp = gc != null && gc.isSoftPaused;
                        LabPlugin.Logs?.LogInfo(
                            $"[{_curSpec.Id}] t={_testElapsed:F1}/{_curSpec.TimeLimitSec:F0}s pos=({p.x:F1},{p.y:F1}) " +
                            $"plr=({pp.x:F0},{pp.y:F0}) spd={_prevFwdSpeed:F1} dist={_curResult.FinalDistToGoal:F1}m " +
                            $"chunks={chunks} obs={_lastObsCount} sp={(sp ? 1 : 0)} state={_ap.CurrentState}");
                    }
                    break;
                }

                case Phase.FinishAndExit:
                {
                    FlushAndExit(0);
                    break;
                }
            }
        }

        private void DismissBlockingPopups()
        {
            try
            {
                var hint = HintInformationPanel._instance;
                if (hint != null && hint.gameObject != null && hint.gameObject.activeInHierarchy)
                {
                    hint.ClosePanel();
                    LabPlugin.Logs?.LogInfo("[LabSafety] Dismissed HintInformationPanel.");
                }
            }
            catch { }

            try
            {
                var info = CommonInfomationPanel._instance;
                if (info != null && info.gameObject != null && info.gameObject.activeInHierarchy)
                {
                    info.ClosePanel();
                    LabPlugin.Logs?.LogInfo("[LabSafety] Dismissed CommonInfomationPanel.");
                }
            }
            catch { }
        }

        private int CountNearbySolidColliders(Vector2 pos)
        {
            try
            {
                _shapeHits ??= new Il2CppReferenceArray<Collider2D>(2048);
                var filter = new ContactFilter2D { useLayerMask = true, useTriggers = false };
                filter.SetLayerMask(AutopilotSensors.SolidMask);
                int hitCount = Physics2D.OverlapBox(pos, new Vector2(64f, 64f), 0f, filter, _shapeHits);
                int count = 0;
                int limit = Math.Min(hitCount, _shapeHits.Length);
                for (int i = 0; i < limit; i++)
                {
                    var col = _shapeHits[i];
                    if (col == null || col.isTrigger) continue;
                    if (_rb != null && col.attachedRigidbody == _rb) continue;
                    count++;
                }
                return count;
            }
            catch
            {
                return -1;
            }
        }

        private void SetPhase(Phase next, float wallSec)
        {
            _phase = next;
            _phaseStartedWallSec = wallSec;
            _lastLogWallSec = wallSec;
        }

        private void TryEnterConfiguredSave(float wallSec)
        {
            var job = LabPlugin.ActiveJob;
            _enterAttempts++;
            string savePath = job.SaveFilePath;
            if (string.IsNullOrEmpty(savePath) || !File.Exists(savePath))
            {
                AbortWithError($"SaveFilePath missing: {savePath}");
                return;
            }

            var gdm = GameDataManager.instance;
            var world = gdm.LoadGameDataFromPath(savePath);
            if (world == null)
            {
                AbortWithError($"LoadGameDataFromPath returned null for {savePath}");
                return;
            }

            string charId = job.CharacterId;
            if (!world.isStoryMode && !string.IsNullOrEmpty(charId))
            {
                NetCharacterSave.selectedProfile = charId;
                NetCharacterSave.pendingSeedCharacter = null;
                CharacterSource src = WorldEntry.ResolveSnapshotCharacterSource(world, charId);
                bool entered = WorldEntry.Enter(world, charId, src, false, false);
                LabPlugin.Logs?.LogInfo($"AutopilotLab WorldEntry.Enter(char={charId}, src={src}) => {entered}");
                if (entered)
                    SetPhase(Phase.EnteringWorld, wallSec);
            }
            else
            {
                bool entered = WorldEntry.Enter(world, null, CharacterSource.Snapshot, false, false);
                LabPlugin.Logs?.LogInfo($"AutopilotLab WorldEntry.Enter(story) => {entered}");
                if (entered)
                    SetPhase(Phase.EnteringWorld, wallSec);
            }
        }

        private bool TryFindAndBoardVehicle(float wallSec)
        {
            if (_player == null) return false;
            var vehicles = UnityEngine.Object.FindObjectsOfType<BasicVehicle>();
            int vehCount = vehicles != null ? vehicles.Length : 0;
            int prefId = LabPlugin.ActiveJob.PreferredVehicleId;
            float elapsed = wallSec - _phaseStartedWallSec;

            if (wallSec - _lastBoardDiagWallSec >= 3.0f)
            {
                _lastBoardDiagWallSec = wallSec;
                Vector3 pp = _player.transform.position;
                LabPlugin.Logs?.LogInfo($"[BoardDiag] t={elapsed:F1}s player=({pp.x:F1},{pp.y:F1}) vehicles={vehCount} prefId={prefId} spawnTried={_boardSpawnTried}");
                for (int i = 0; i < vehCount && i < 6; i++)
                {
                    var v = vehicles[i];
                    if (v == null) continue;
                    Vector3 vp = v.vehicleCollisionHandler != null ? v.vehicleCollisionHandler.transform.position : v.transform.position;
                    int vid = v.vehicleData != null ? v.vehicleData.vehicleId : -1;
                    LabPlugin.Logs?.LogInfo($"  veh[{i}]: name={v.gameObject?.name} id={vid} elec={v.isElectric} pos=({vp.x:F1},{vp.y:F1}) hasRb={v.m_rigidbody != null}");
                }
            }

            if (vehCount == 0)
            {
                if (!_boardSpawnTried && elapsed >= 2.5f)
                {
                    _boardSpawnTried = true;
                    int spawnId = prefId > 0 ? prefId : 1;
                    try
                    {
                        var cmdMgr = CommandLineManager.instance;
                        LabPlugin.Logs?.LogInfo($"[BoardDiag] No loaded vehicle; executing 'addvehicle {spawnId}' (cmdMgr={cmdMgr != null})");
                        cmdMgr?.ExecuteCommandLine($"addvehicle {spawnId}");
                    }
                    catch (Exception ex)
                    {
                        LabPlugin.Logs?.LogWarning($"[BoardDiag] addvehicle failed: {ex.Message}");
                    }
                }
                return false;
            }

            bool forceSpawn = LabPlugin.ActiveJob.ForceSpawnPreferredVehicle && prefId > 0;
            bool installChip = LabPlugin.ActiveJob.InstallUniversalChip;

            BasicVehicle best = null;
            float bestDistSq = float.PositiveInfinity;
            Vector3 playerPos = _player.transform.position;
            for (int i = 0; i < vehCount; i++)
            {
                var v = vehicles[i];
                if (v == null || v.m_rigidbody == null) continue;
                int vid = v.vehicleData != null ? v.vehicleData.vehicleId : -1;
                if (forceSpawn)
                {
                    if (vid != prefId) continue;
                    best = v;
                    break;
                }
                if (v.autopilot == null) continue;
                if (v.driverCharacterController == _player)
                {
                    best = v;
                    break;
                }
                if (prefId > 0 && vid == prefId)
                {
                    best = v;
                    break;
                }
                Vector3 vp = v.vehicleCollisionHandler != null ? v.vehicleCollisionHandler.transform.position : v.transform.position;
                float dSq = (vp.x - playerPos.x) * (vp.x - playerPos.x) + (vp.y - playerPos.y) * (vp.y - playerPos.y);
                if (best == null || (v.isElectric && !best.isElectric) || (v.isElectric == best.isElectric && dSq < bestDistSq))
                {
                    best = v;
                    bestDistSq = dSq;
                }
            }

            if (best == null)
            {
                if (forceSpawn && !_boardSpawnTried && elapsed >= 1.5f)
                {
                    _boardSpawnTried = true;
                    try
                    {
                        LabPlugin.Logs?.LogInfo($"[BoardDiag] Force-spawning preferred vehicle: 'addvehicle {prefId}'");
                        CommandLineManager.instance?.ExecuteCommandLine($"addvehicle {prefId}");
                    }
                    catch (Exception ex)
                    {
                        LabPlugin.Logs?.LogWarning($"[BoardDiag] Force addvehicle {prefId} failed: {ex.Message}");
                    }
                }
                return false;
            }

            if (installChip && best.autopilot == null)
            {
                TryInstallUniversalAutopilotChip(best);
                if (best.autopilot == null) return false;
            }

            if (best.driverCharacterController != _player)
            {
                if (_player.drivingVehicle != null && _player.drivingVehicle != best)
                {
                    try { _player.GetOutVehicle(); } catch { }
                    return false;
                }
                if (elapsed >= 6.0f && !_boardSpawnTried)
                {
                    _boardSpawnTried = true;
                    int spawnId = prefId > 0 ? prefId : 1;
                    try
                    {
                        LabPlugin.Logs?.LogInfo($"[BoardDiag] Could not board existing vehicle; spawning 'addvehicle {spawnId}'");
                        CommandLineManager.instance?.ExecuteCommandLine($"addvehicle {spawnId}");
                    }
                    catch (Exception ex)
                    {
                        LabPlugin.Logs?.LogWarning($"[BoardDiag] addvehicle fallback failed: {ex.Message}");
                    }
                }
                if (elapsed < 0.5f || (int)(elapsed * 2f) != (int)((elapsed - Time.deltaTime) * 2f))
                {
                    Transform hTf0 = best.vehicleCollisionHandler != null ? best.vehicleCollisionHandler.transform : best.transform;
                    Vector3 vp = hTf0.position;
                    if ((vp - _player.transform.position).sqrMagnitude > 9f)
                        _player.transform.position = new Vector3(vp.x, vp.y - 1.8f, _player.transform.position.z);
                    best.PlayerGetInVehicle(null);
                }
                return false;
            }

            _veh = best;
            _rb = best.m_rigidbody;
            _ap = best.autopilot;
            if (_ap == null || _rb == null || best.vehicleCollisionHandler == null)
                return false;

            _rbSameTransform = _rb.transform == _veh.transform;
            if (_veh.vehicleData != null)
                _veh.vehicleData.autopilotOff = false;

            var eng = _veh.engine;
            if (eng != null && !eng.engineRunningFlag)
                _veh.StartEngine();

            LogVehicleDiagnostics("PreRepair");
            RepairAndTopUpVehicle();
            LogVehicleDiagnostics("PostRepair");
            PopulateVehicleMetadata();

            LabSafetyPatches.TrackedHandlerPtr = IL2CPP.Il2CppObjectBaseToPtr(_veh.vehicleCollisionHandler);
            LabSafetyPatches.TrackedSelfRbPtr = IL2CPP.Il2CppObjectBaseToPtr(_rb);

            Transform hTf = _veh.vehicleCollisionHandler.transform;
            LabPlugin.Logs?.LogInfo(
                $"Boarded vehicle: {_sysResult.VehicleName} id={_sysResult.VehicleId}, electric={_sysResult.IsElectric}, " +
                $"engine={_sysResult.EngineType}, motorTop={_sysResult.DeclaredMotorTopSpeed:F2}, rbSameTf={_rbSameTransform}, " +
                $"vehPos={_veh.transform.position}, vehRot={_veh.transform.rotation}, handlerPos={hTf.position}, handlerEuler={hTf.eulerAngles}, rbType={_rb.bodyType}");
            return true;
        }

        private void PopulateVehicleMetadata()
        {
            _sysResult.VehicleName = _veh.gameObject != null ? _veh.gameObject.name : "";
            _sysResult.VehicleId = _veh.vehicleData != null ? _veh.vehicleData.vehicleId : -1;
            _sysResult.IsElectric = _veh.isElectric;
            _sysResult.VehicleLength = _veh.vehicleSize.x;
            _sysResult.VehicleWidth = _veh.vehicleSize.y;
            _sysResult.SteeringAngleDeg = _veh.steeringAngle;
            _sysResult.SteerSlewPerSecond = _veh.steerSlewPerSecond;
            _sysResult.WheelBase = _ap.wheelBase;

            var eng = _veh.engine;
            if (eng != null)
            {
                _sysResult.EngineType = eng.GetIl2CppType().Name;
                var em = eng.TryCast<ElectricMotor>();
                if (em != null) _sysResult.DeclaredMotorTopSpeed = em.topSpeed;
                else _sysResult.DeclaredMotorTopSpeed = eng.UsesGearedCarTuning ? eng.GearedTopSpeed : _veh.maxLinearSpeed;
            }
        }

        private static bool IsTirePartType(VehiclePartType t)
        {
            return t == VehiclePartType.Tire_FrontLeft || t == VehiclePartType.Tire_FrontRight ||
                   t == VehiclePartType.Tire_RearLeft || t == VehiclePartType.Tire_RearRight;
        }

        private void LogVehicleDiagnostics(string tag)
        {
            if (_veh == null || _rb == null) return;
            var eng = _veh.engine;
            int tireCnt = _veh.tireList != null ? _veh.tireList.Count : 0;
            int drvCnt = _veh.drivingTireList != null ? _veh.drivingTireList.Count : 0;
            int strCnt = _veh.steeringTireList != null ? _veh.steeringTireList.Count : 0;

            string engInfo = eng == null
                ? "null"
                : $"gear={eng.gearIndex} rpm={eng.rpm:F0}/{eng.maxRpm:F0} maxTq={eng.maxTorque:F1} t2f={Engine.torque2ForceFactor:F3} ratio={eng.transmissionRatio:F2} rollFac={eng.RollingDragFactor:F3}";

            LabPlugin.Logs?.LogInfo(
                $"[VehDiag:{tag}] rbMass={_rb.mass:F1} com={_rb.centerOfMass} inertia={_rb.inertia:F1} vehMass={_veh.vehicleMass:F1} " +
                $"tires={tireCnt} drv={drvCnt} steer={strCnt} | eng=({engInfo})");

            var vd = _veh.vehicleData;
            if (vd != null && vd.vehiclePartDatas != null)
            {
                var sb = new StringBuilder();
                for (int i = 0; i < vd.vehiclePartDatas.Count; i++)
                {
                    var p = vd.vehiclePartDatas[i];
                    if (p == null) continue;
                    if (sb.Length > 0) sb.Append("; ");
                    sb.Append($"{p.vehiclePartType}:{p.hp:F1}/{p.maxhp:F1}(item={(p.partItem != null ? 1 : 0)})");
                }
                LabPlugin.Logs?.LogInfo($"[VehDiag:{tag}] parts=[{sb}]");
            }

            if (_veh.tireList != null)
            {
                for (int i = 0; i < _veh.tireList.Count; i++)
                {
                    var t = _veh.tireList[i];
                    if (t == null) continue;
                    bool inDrv = false;
                    if (_veh.drivingTireList != null)
                    {
                        for (int j = 0; j < _veh.drivingTireList.Count; j++)
                        {
                            if (_veh.drivingTireList[j] == t) { inDrv = true; break; }
                        }
                    }
                    LabPlugin.Logs?.LogInfo(
                        $"[VehDiag:{tag}] tire[{i}] name={t.gameObject.name} part={t.partType} active={t.gameObject.activeSelf} " +
                        $"rear={t.isRearTire} lock={t.isLocked} drv={inDrv} pressW={t.pressingWeight:F2} " +
                        $"defDrag={t.defaultTerrainDrag:F3} coefRoll={t.coefficient_rolling:F3} rollPerSpd={t.RollingDragPerSpeed:F3} " +
                        $"locPos={t.transform.localPosition} worldPos={t.tirePosition} fwd={t.tireForward}");
                }
            }
        }

        private void RepairAndTopUpVehicle()
        {
            var vd = _veh != null ? _veh.vehicleData : null;
            if (vd == null || vd.vehiclePartDatas == null) return;

            ItemData donorTireItem = null;
            for (int i = 0; i < vd.vehiclePartDatas.Count; i++)
            {
                var part = vd.vehiclePartDatas[i];
                if (part != null && IsTirePartType(part.vehiclePartType) && part.partItem != null)
                {
                    donorTireItem = part.partItem;
                    break;
                }
            }

            var anomalies = new List<string>();
            for (int i = 0; i < vd.vehiclePartDatas.Count; i++)
            {
                var part = vd.vehiclePartDatas[i];
                if (part == null) continue;
                part.hp = part.maxhp;
                if (IsTirePartType(part.vehiclePartType) && part.partItem == null)
                {
                    anomalies.Add($"{part.vehiclePartType}:partItem=null");
                    if (donorTireItem != null)
                        part.partItem = donorTireItem;
                }
                if (part.IsBatteryPowerManaged())
                    part.SetBatteryPower(part.GetBatteryCapacity());
                else if (vd.vehicleFuelTankSize > 0f && part.vehiclePartType == VehiclePartType.FuelTank)
                    part.fuel = vd.vehicleFuelTankSize;
            }

            if (_veh.tireList != null)
            {
                for (int i = 0; i < _veh.tireList.Count; i++)
                {
                    var t = _veh.tireList[i];
                    if (t != null && !t.gameObject.activeSelf)
                    {
                        anomalies.Add($"tire[{i}]({t.partType}):active=false");
                        t.gameObject.SetActive(true);
                    }
                }
            }

            if (anomalies.Count > 0 && string.IsNullOrEmpty(_report.Notes))
                _report.Notes = "PreRepairAnomalies: " + string.Join(", ", anomalies);
        }

        private float ReadTotalVehicleHp()
        {
            var vd = _veh != null ? _veh.vehicleData : null;
            if (vd == null || vd.vehiclePartDatas == null) return 0f;
            float sum = 0f;
            for (int i = 0; i < vd.vehiclePartDatas.Count; i++)
            {
                var p = vd.vehiclePartDatas[i];
                if (p != null) sum += p.hp;
            }
            return sum;
        }

        private float ReadBodyworkHp()
        {
            return _veh != null && _veh.bodyworkData != null ? _veh.bodyworkData.hp : 0f;
        }

        [Il2CppInterop.Runtime.Attributes.HideFromIl2Cpp]
        private void PrepareVehicleAt(LabTestSpec spec, bool enableAutopilot)
        {
            LabSafetyPatches.RefereeArmed = false;
            LabSafetyPatches.ResetRefereeCounters();

            _ap.ClearDestination();
            _ap.CancelPlan();
            _ap.ReleaseControl();
            _ap.SetEnabled(enableAutopilot);

            HoldVehicleZero();
            TeleportVehicle(spec.StartX, spec.StartY, spec.HeadingDeg);
            RepairAndTopUpVehicle();
        }

        private void TeleportVehicle(float x, float y, float headingDeg)
        {
            // BasicVehicle 根节点的 transform 是离屏 3D 车模/相机舞台，带有固定的 2.5D 等距旋转，绝对不可改动其 position 或 rotation；
            // 物理位姿由 vehicleCollisionHandler / Rigidbody2D 承载，视觉车模朝向由 SetVehicleEularZ 同步。
            Transform handlerTf = _veh.vehicleCollisionHandler != null ? _veh.vehicleCollisionHandler.transform : _rb.transform;
            handlerTf.SetPositionAndRotation(new Vector3(x, y, handlerTf.position.z), Quaternion.Euler(0f, 0f, headingDeg));

            _rb.position = new Vector2(x, y);
            _rb.rotation = headingDeg;
            _rb.velocity = Vector2.zero;
            _rb.angularVelocity = 0f;

            _veh.SetVehicleEularZ(headingDeg);
            _veh.NetSnapVisualToHandler();
            _veh.lastSanePosition = new Vector3(x, y, 0f);
            _veh.lastSanePositionInit = true;
            if (_player != null)
                _player.transform.position = new Vector3(x, y, _player.transform.position.z);

            Physics2D.SyncTransforms();
            _veh.MoveLayerChunkData();
            MapController.instance?.RefreshChunks(true);
            if (_veh.engine != null && !_veh.engine.engineRunningFlag)
            {
                try { _veh.StartEngine(); } catch { }
            }
            if (_veh.engine != null && _veh.engine.gearIndex == 0)
                _veh.engine.ShiftToGear(1);
        }

        [Il2CppInterop.Runtime.Attributes.HideFromIl2Cpp]
        private void TryInstallUniversalAutopilotChip(BasicVehicle veh)
        {
            try
            {
                if (veh == null || veh.vehicleData == null || veh.vehicleData.vehiclePartDatas == null) return;
                var parts = veh.vehicleData.vehiclePartDatas;
                bool hasChip = false;
                for (int i = 0; i < parts.Count; i++)
                {
                    var p = parts[i];
                    if (p != null && (int)p.vehiclePartType == 20 && p.partItem != null && p.partItem.itemId == 1800003100)
                    {
                        hasChip = true;
                        break;
                    }
                }
                if (!hasChip)
                {
                    var im = ItemManager.instance;
                    var attr = im != null ? im.GetItemAttrById(1800003100) : null;
                    if (attr == null)
                    {
                        LabPlugin.Logs?.LogWarning("[ChipLab] ItemAttr 1800003100 not registered yet.");
                        return;
                    }
                    var chipItem = im.GetRandomDataByAttr(attr, true);
                    var chipPart = new VehiclePartData
                    {
                        vehiclePartType = (VehiclePartType)20,
                        hp = 100f,
                        maxhp = 100f,
                        batteryPowerMigratedFlag20260804 = true,
                        partItem = chipItem
                    };
                    parts.Add(chipPart);
                }
                veh.vehicleData.autopilotOff = false;
                var ensureMethod = AccessTools.Method("SuperAutocar.UniversalPlugin:EnsureChipAutopilot");
                if (ensureMethod != null)
                    ensureMethod.Invoke(null, new object[] { veh });
                float gearedTop = veh.engine != null && veh.engine.UsesGearedCarTuning ? veh.engine.GearedTopSpeed : veh.maxLinearSpeed;
                LabPlugin.Logs?.LogInfo(
                    $"[ChipLab] Installed chip 1800003100 on Vehicle{veh.vehicleData.vehicleId}: autopilot={(veh.autopilot != null)}, " +
                    $"size={veh.vehicleSize}, gearedTop={gearedTop:F2}, maxLin={veh.maxLinearSpeed:F2}, steerDeg={veh.steeringAngle:F1}");
            }
            catch (Exception ex)
            {
                LabPlugin.Logs?.LogError($"[ChipLab] Failed to install universal chip: {ex}");
            }
        }

        private void HoldVehicleZero()
        {
            if (_veh == null || _rb == null) return;
            _veh.accelerationFloat = 0f;
            _veh.steeringFloat = 0f;
            _veh.slewedSteer = 0f;
            _veh.handbrakeInputFrame = Time.frameCount;
            _rb.velocity = Vector2.zero;
            _rb.angularVelocity = 0f;
        }

        private bool WaitChunksFor(Vector2 start, Vector2 goal, bool waitGoal, float wallSec)
        {
            var mc = MapController.instance;
            if (mc == null) return false;

            if (wallSec - _phaseStartedWallSec > 18f)
            {
                LabPlugin.Logs?.LogWarning($"Chunk wait timed out at 18s (startReady={mc.IsChunkReadyForPhysics(start)})");
                return true;
            }

            Vector2 mid = (start + goal) * 0.5f;
            if (!mc.IsChunkReadyForPhysics(start)) return false;
            if (waitGoal && (!mc.IsChunkReadyForPhysics(mid) || !mc.IsChunkReadyForPhysics(goal)))
                return false;
            return true;
        }

        private Vector2 GetVehiclePos()
        {
            if (_veh.vehicleCollisionHandler != null)
            {
                Vector3 p = _veh.vehicleCollisionHandler.transform.position;
                return new Vector2(p.x, p.y);
            }
            return _rb.position;
        }

        private float GetSignedForwardSpeed(out Vector2 fwd, out float headingRad)
        {
            Transform tf = _veh.vehicleCollisionHandler != null ? _veh.vehicleCollisionHandler.transform : _rb.transform;
            Vector3 r3 = tf.right;
            fwd = new Vector2(r3.x, r3.y);
            if (fwd.sqrMagnitude > 1e-6f) fwd.Normalize();
            else fwd = Vector2.right;
            headingRad = MathF.Atan2(fwd.y, fwd.x);
            return Vector2.Dot(_rb.velocity, fwd);
        }

        private void InitSysIdRun()
        {
            _sysSub = SysSubPhase.FullThrottle;
            _sysClock = 0f;
            _sysSubClock = 0f;
            _sysTopSpeedSum = 0f;
            _sysTopSpeedCount = 0;
            _got0 = _got5 = _got10 = false;
            _t0Vel = _tAt5 = _tAt10 = 0f;
            _coastV0 = _coastDt = 0f;
            _brakeV0 = _brakeDt = _brakePosX = _brakePosY = 0f;
            _turnSumYawRate = _turnSumSpeed = _turnMaxSteerRate = 0f;
            _turnSamples = 0;
            _prevSlewedSteer = _veh.slewedSteer;
            GetSignedForwardSpeed(out _, out _prevHeadingRad);
            LabSafetyPatches.CurrentTick = 0;

            string tireDiag = "no-tire";
            if (_veh.tireList != null && _veh.tireList.Count > 0 && _veh.tireList[0] != null)
            {
                var t0 = _veh.tireList[0];
                float tireHp = t0.tireData != null ? t0.tireData.hp : -1f;
                tireDiag = $"fwd={t0.tireForward} right={t0.tireRight} tDrag={t0.terrainDrag:F3} exDrag={t0.extraTerrainDrag:F3} ocean={t0.isInOcean} lock={t0.isLocked} hp={tireHp:F1}";
            }
            LabPlugin.Logs?.LogInfo(
                $"[SysIdStart] gear={_veh.engine?.gearIndex} rev={_veh.isReversing} spdFac={BasicVehicle.vehicleSpeedFactor:F2} " +
                $"unreadyCreep={BasicVehicle.unreadyChunkCreepSpeed:F2} fixedDt={Time.fixedDeltaTime:F4} | tire0=({tireDiag})");
        }

        private void TickSysIdFixed(float dt)
        {
            _sysClock += dt;
            _sysSubClock += dt;
            LabSafetyPatches.CurrentTick++;

            float spd = GetSignedForwardSpeed(out _, out float headingRad);
            Vector2 pos = GetVehiclePos();

            switch (_sysSub)
            {
                case SysSubPhase.FullThrottle:
                {
                    _veh.handbrakeInputFrame = Time.frameCount - 10;
                    _veh.accelerationFloat = 1f;
                    _veh.steeringFloat = 0f;

                    if (!_got0 && spd > 0.2f) { _got0 = true; _t0Vel = _sysSubClock; }
                    if (_got0 && !_got5 && spd >= 5.0f) { _got5 = true; _tAt5 = _sysSubClock; }
                    if (_got5 && !_got10 && spd >= 10.0f) { _got10 = true; _tAt10 = _sysSubClock; }
                    if (_sysSubClock >= 2.8f) { _sysTopSpeedSum += spd; _sysTopSpeedCount++; }

                    if (_sysSubClock >= 4.2f)
                    {
                        _sysResult.MeasuredTopSpeed = _sysTopSpeedCount > 0 ? _sysTopSpeedSum / _sysTopSpeedCount : spd;
                        if (_got0 && _got5 && _tAt5 > _t0Vel)
                            _sysResult.Accel0To5 = (5.0f - 0.2f) / (_tAt5 - _t0Vel);
                        if (_got5 && _got10 && _tAt10 > _tAt5)
                            _sysResult.Accel5To10 = 5.0f / (_tAt10 - _tAt5);

                        _brakeV0 = spd;
                        _brakePosX = pos.x;
                        _brakePosY = pos.y;
                        _brakeDt = 0f;
                        _sysSub = SysSubPhase.Brake;
                        _sysSubClock = 0f;
                    }
                    break;
                }

                case SysSubPhase.Brake:
                {
                    _veh.accelerationFloat = 0f;
                    _veh.steeringFloat = 0f;
                    _veh.handbrakeInputFrame = Time.frameCount;
                    _brakeDt += dt;
                    if (spd <= 0.15f || _sysSubClock >= 4.0f)
                    {
                        _sysResult.BrakeStartSpeedSafeSet(_brakeV0, pos, _brakePosX, _brakePosY, _brakeDt, spd);
                        TeleportVehicle(-35.0f, -284.8f, 0.0f);
                        HoldVehicleZero();
                        _sysSub = SysSubPhase.CoastPrep;
                        _sysSubClock = 0f;
                    }
                    break;
                }

                case SysSubPhase.CoastPrep:
                {
                    _veh.handbrakeInputFrame = Time.frameCount - 10;
                    _veh.accelerationFloat = 1f;
                    _veh.steeringFloat = 0f;
                    if (spd >= 8.0f || _sysSubClock >= 2.5f)
                    {
                        _coastV0 = spd;
                        _coastDt = 0f;
                        _sysSub = SysSubPhase.Coast;
                        _sysSubClock = 0f;
                    }
                    break;
                }

                case SysSubPhase.Coast:
                {
                    _veh.handbrakeInputFrame = Time.frameCount - 10;
                    _veh.accelerationFloat = 0f;
                    _veh.steeringFloat = 0f;
                    _coastDt += dt;
                    if (_sysSubClock >= 1.2f)
                    {
                        _sysResult.CoastDecel = (_coastV0 - spd) / MathF.Max(0.1f, _coastDt);
                        TeleportVehicle(-35.0f, -284.8f, 0.0f);
                        HoldVehicleZero();
                        _sysSub = SysSubPhase.TurnPrep;
                        _sysSubClock = 0f;
                    }
                    break;
                }

                case SysSubPhase.TurnPrep:
                {
                    _veh.handbrakeInputFrame = Time.frameCount - 10;
                    _veh.accelerationFloat = spd < 5.0f ? 1f : 0f;
                    _veh.steeringFloat = 0f;
                    if (spd >= 4.8f || _sysSubClock >= 2.2f)
                    {
                        _sysSub = SysSubPhase.TurnHold;
                        _sysSubClock = 0f;
                        _prevHeadingRad = headingRad;
                        _prevSlewedSteer = _veh.slewedSteer;
                    }
                    break;
                }

                case SysSubPhase.TurnHold:
                {
                    _veh.handbrakeInputFrame = Time.frameCount - 10;
                    _veh.accelerationFloat = spd < 5.2f ? 1f : 0f;
                    _veh.steeringFloat = 1f;

                    float dSteerRate = MathF.Abs(_veh.slewedSteer - _prevSlewedSteer) / dt;
                    _prevSlewedSteer = _veh.slewedSteer;
                    if (dSteerRate > _turnMaxSteerRate) _turnMaxSteerRate = dSteerRate;

                    float dPsi = WrapAngleRad(headingRad - _prevHeadingRad);
                    _prevHeadingRad = headingRad;
                    if (MathF.Abs(_veh.slewedSteer) > 0.85f && spd > 2.5f)
                    {
                        _turnSumYawRate += MathF.Abs(dPsi) / dt;
                        _turnSumSpeed += spd;
                        _turnSamples++;
                    }

                    if (_sysSubClock >= 1.6f)
                    {
                        _sysResult.MeasuredSteerSlewRate = _turnMaxSteerRate;
                        if (_turnSamples > 0)
                        {
                            float omega = _turnSumYawRate / _turnSamples;
                            float v = _turnSumSpeed / _turnSamples;
                            _sysResult.MeasuredYawRateAtMaxSteer = omega;
                            _sysResult.MeasuredTurnRadiusAt5 = omega > 0.05f ? v / omega : 0f;
                        }
                        _sysResult.Success = true;
                    }
                    break;
                }
            }

            AppendTelemetry("t0_sysid", _sysClock, pos, headingRad, spd, _veh.slewedSteer, _veh.steeringFloat,
                _veh.accelerationFloat, _veh.isHandbrakeEngaged, _ap.CurrentState.ToString(), 0f, 0f, true);
        }

        private void StartCurrentTest()
        {
            _curResult = new LabTestResult
            {
                Id = _curSpec.Id,
                StartX = _curSpec.StartX,
                StartY = _curSpec.StartY,
                GoalX = _curSpec.GoalX,
                GoalY = _curSpec.GoalY
            };
            _testTicks = 0;
            _testElapsed = 0f;
            _hasPrevPos = false;
            _prevFwdSpeed = 0f;
            _lastMotionSign = 0;
            _stoppedHoldSec = 0f;
            _steadySumCount = 0;
            _steadySumSpeed = 0f;
            _straightSamples = 0;
            _above95Samples = 0;
            _throttleTicks = 0;
            _coastTicks = 0;
            _brakeTicks = 0;
            _lastRoutePtr = IntPtr.Zero;
            _lastRouteVer = -1;
            _routeInstalls = 0;
            _unreadyTicks = 0;
            _obsSamples = 0;
            _zeroObsSamples = 0;
            _nextShotIdx = 0;
            _lastObsCount = CountNearbySolidColliders(GetVehiclePos());
            _frameTimesMs.Clear();
            _steerRates.Clear();
            _latAccels.Clear();
            _prevSlewedSteer = _veh.slewedSteer;
            GetSignedForwardSpeed(out _, out _prevHeadingRad);

            _startTotalHp = ReadTotalVehicleHp();
            _startBodyworkHp = ReadBodyworkHp();
            LabSafetyPatches.ResetRefereeCounters();
            LabSafetyPatches.CurrentTick = 0;
            LabSafetyPatches.RefereeArmed = true;

            CaptureShapesAround(_curSpec.Id, new Vector2((_curSpec.StartX + _curSpec.GoalX) * 0.5f, (_curSpec.StartY + _curSpec.GoalY) * 0.5f));

            _ap.SetEnabled(true);
            _ap.SetDestination(new Vector2(_curSpec.GoalX, _curSpec.GoalY));
        }

        private void TickTestFixed(float dt)
        {
            _testTicks++;
            _testElapsed += dt;
            LabSafetyPatches.CurrentTick = _testTicks;

            Vector2 pos = GetVehiclePos();
            float fwdSpeed = GetSignedForwardSpeed(out Vector2 fwd, out float headingRad);
            float absSpeed = MathF.Abs(fwdSpeed);

            if (_hasPrevPos)
                _curResult.DistanceTraveledM += Vector2.Distance(pos, new Vector2(_prevX, _prevY));
            _prevX = pos.x;
            _prevY = pos.y;
            _hasPrevPos = true;

            if (absSpeed > _curResult.MaxSpeed)
                _curResult.MaxSpeed = absSpeed;

            float steerDeltaRate = MathF.Abs(_veh.slewedSteer - _prevSlewedSteer) / dt;
            _prevSlewedSteer = _veh.slewedSteer;
            _steerRates.Add(steerDeltaRate);

            float dPsi = WrapAngleRad(headingRad - _prevHeadingRad);
            _prevHeadingRad = headingRad;
            _latAccels.Add(MathF.Abs(fwdSpeed * (dPsi / dt)));

            if (absSpeed < 3.5f)
            {
                int sign = fwdSpeed > 0.25f ? 1 : (fwdSpeed < -0.25f ? -1 : 0);
                if (sign != 0)
                {
                    if (_lastMotionSign != 0 && sign != _lastMotionSign)
                        _curResult.LowSpeedGearReversals++;
                    _lastMotionSign = sign;
                }
            }
            else
            {
                _lastMotionSign = fwdSpeed > 0f ? 1 : -1;
            }

            float routeTotal = MathF.Max(1f, Vector2.Distance(new Vector2(_curSpec.StartX, _curSpec.StartY), new Vector2(_curSpec.GoalX, _curSpec.GoalY)));
            float progFrac = Vector2.Distance(new Vector2(_curSpec.StartX, _curSpec.StartY), pos) / routeTotal;
            if (progFrac >= 0.20f && progFrac <= 0.80f && _curSpec.Id == "t1_straight_stop")
            {
                _straightSamples++;
                float bench95 = (_sysResult.MeasuredTopSpeed > 2f ? _sysResult.MeasuredTopSpeed : 11f) * 0.95f;
                if (fwdSpeed >= bench95) _above95Samples++;
                _steadySumSpeed += fwdSpeed;
                _steadySumCount++;
            }

            if (_veh.accelerationFloat > 0.5f) _throttleTicks++;
            else if (_veh.isHandbrakeEngaged || (_ap.lastTargetSpeed < fwdSpeed - 0.45f && fwdSpeed > 1.25f) || _ap.lastTargetSpeed < 0.2f) _brakeTicks++;
            else _coastTicks++;

            var curRoute = _ap.route;
            if (curRoute != null)
            {
                IntPtr rp = IL2CPP.Il2CppObjectBaseToPtr(curRoute);
                int rv = curRoute.version;
                if (rp != _lastRoutePtr || rv != _lastRouteVer)
                {
                    _lastRoutePtr = rp;
                    _lastRouteVer = rv;
                    _routeInstalls++;
                }
            }

            bool aheadReady = MapController.instance != null && MapController.instance.IsChunkReadyForPhysics(pos + fwd * 20f);
            if (!aheadReady) _unreadyTicks++;
            if ((_testTicks % 45) == 1)
            {
                int obsCnt = CountNearbySolidColliders(pos);
                if (obsCnt >= 0)
                {
                    _lastObsCount = obsCnt;
                    _obsSamples++;
                    if (obsCnt == 0) _zeroObsSamples++;
                }
            }
            AppendTelemetry(_curSpec.Id, _testElapsed, pos, headingRad, fwdSpeed, _veh.slewedSteer, _veh.steeringFloat,
                _veh.accelerationFloat, _veh.isHandbrakeEngaged, _ap.CurrentState.ToString(), _ap.lastTargetSpeed, _ap.routeS, aheadReady);

            float distToGoal = Vector2.Distance(pos, new Vector2(_curSpec.GoalX, _curSpec.GoalY));
            _curResult.EndX = pos.x;
            _curResult.EndY = pos.y;
            _curResult.FinalDistToGoal = distToGoal;
            _curResult.FixedTicks = _testTicks;
            _curResult.ElapsedSec = _testElapsed;
            _prevFwdSpeed = fwdSpeed;

            var st = _ap.CurrentState;
            if (distToGoal <= 4.0f && absSpeed < 0.6f)
            {
                _stoppedHoldSec += dt;
                if (_stoppedHoldSec >= 0.5f || st == VehicleAutopilot.State.Arrived || st == VehicleAutopilot.State.Standby || st == VehicleAutopilot.State.Off)
                {
                    FinishCurrentTest("ARRIVED");
                    return;
                }
            }
            else if (_testElapsed >= 3.0f && absSpeed < 0.25f &&
                     (st == VehicleAutopilot.State.Arrived || st == VehicleAutopilot.State.Failed || st == VehicleAutopilot.State.Standby || st == VehicleAutopilot.State.Off))
            {
                _stoppedHoldSec += dt;
                if (_stoppedHoldSec >= 1.5f)
                {
                    FinishCurrentTest(distToGoal <= 26f ? "NEAR_STOP" : "FAILED_STOP");
                    return;
                }
            }
            else
            {
                _stoppedHoldSec = 0f;
            }

            if (_testElapsed >= _curSpec.TimeLimitSec)
            {
                FinishCurrentTest("TIMEOUT");
            }
        }

        private void FinishCurrentTest(string outcome)
        {
            LabSafetyPatches.RefereeArmed = false;
            _ap.ClearDestination();
            _ap.CancelPlan();
            _ap.ReleaseControl();
            HoldVehicleZero();

            int totTicks = Math.Max(1, _testTicks);
            _curResult.UnreadyAheadPct = 100f * _unreadyTicks / totTicks;
            _curResult.ObsSamples = _obsSamples;
            _curResult.ZeroObsPct = _obsSamples > 0 ? (100f * _zeroObsSamples / _obsSamples) : 0f;
            bool invalidEmptyChunks = _curResult.UnreadyAheadPct > 25f || _curResult.ZeroObsPct > 25f;
            if (invalidEmptyChunks && outcome == "ARRIVED")
                outcome = "INVALID_EMPTY_CHUNKS";

            _curResult.Outcome = outcome;
            _curResult.Status = outcome == "ARRIVED" ? "PASS" : "FAIL";
            _curResult.AvgSpeed = _curResult.ElapsedSec > 0.1f ? _curResult.DistanceTraveledM / _curResult.ElapsedSec : 0f;
            _curResult.ThrottleOnPct = 100f * _throttleTicks / totTicks;
            _curResult.CoastPct = 100f * _coastTicks / totTicks;
            _curResult.BrakePct = 100f * _brakeTicks / totTicks;
            float directDist = MathF.Max(1f, Vector2.Distance(new Vector2(_curSpec.StartX, _curSpec.StartY), new Vector2(_curSpec.GoalX, _curSpec.GoalY)));
            _curResult.DetourRatio = _curResult.DistanceTraveledM / directDist;
            _curResult.ReplanCount = Math.Max(0, _routeInstalls - 1);
            _curResult.SteadyStraightAvgSpeed = _steadySumCount > 0 ? _steadySumSpeed / _steadySumCount : 0f;
            _curResult.PctAbove95ManualTop = _straightSamples > 0 ? (100f * _above95Samples / _straightSamples) : 0f;
            _curResult.SteerDeltaRateP95 = Percentile(_steerRates, 0.95f);
            _curResult.LateralAccelP95 = Percentile(_latAccels, 0.95f);
            _curResult.FrameMsP50 = Percentile(_frameTimesMs, 0.50f);
            _curResult.FrameMsP95 = Percentile(_frameTimesMs, 0.95f);
            _curResult.FrameMsP99 = Percentile(_frameTimesMs, 0.99f);
            _curResult.FrameMsMax = Percentile(_frameTimesMs, 1.00f);

            _curResult.HardWallHits = LabSafetyPatches.HardWallHits;
            _curResult.TerrainHits = LabSafetyPatches.TerrainHits;
            _curResult.ScrapeContacts = LabSafetyPatches.ScrapeContacts;
            _curResult.HumanHits = LabSafetyPatches.HumanHits;
            _curResult.ZombieHits = LabSafetyPatches.ZombieHits;
            _curResult.SelfDamageEvents = LabSafetyPatches.SelfDamageEvents;
            _curResult.BodyworkHpLoss = MathF.Max(0f, _startBodyworkHp - ReadBodyworkHp());
            _curResult.HpLoss = MathF.Max(0f, _startTotalHp - ReadTotalVehicleHp());
            _curResult.Events = LabSafetyPatches.SnapshotEvents();

            _report.Tests.Add(_curResult);
            LabPlugin.Logs?.LogInfo(
                $"Finished [{_curSpec.Id}] => {outcome}, distGoal={_curResult.FinalDistToGoal:F1}m, " +
                $"trav={_curResult.DistanceTraveledM:F1}m, avgSpd={_curResult.AvgSpeed:F2}, " +
                $"wall={_curResult.HardWallHits}, terrain={_curResult.TerrainHits}, contact={_curResult.ScrapeContacts}, " +
                $"bodyHpLoss={_curResult.BodyworkHpLoss:F1}, totHpLoss={_curResult.HpLoss:F1}, wiggle={_curResult.LowSpeedGearReversals}, " +
                $"unready={_curResult.UnreadyAheadPct:F1}%, zeroObs={_curResult.ZeroObsPct:F1}%, p95={_curResult.FrameMsP95:F2}ms");

            _testIdx++;
            SetPhase(Phase.TestPrepare, (float)_jobWatch.Elapsed.TotalSeconds);
        }

        private void CaptureShapesAround(string testId, Vector2 center)
        {
            try
            {
                _shapeHits ??= new Il2CppReferenceArray<Collider2D>(2048);
                _shapeBounds ??= new Il2CppSystem.Collections.Generic.List<Bounds>(64);

                var filter = new ContactFilter2D { useLayerMask = true, useTriggers = false };
                filter.SetLayerMask(AutopilotSensors.SolidMask | AutopilotSensors.CharacterMask);
                int hitCount = Physics2D.OverlapBox(center, new Vector2(144f, 144f), 0f, filter, _shapeHits);

                var dump = new LabShapeDump { TestId = testId };
                var seen = new HashSet<int>();
                int limit = Math.Min(hitCount, _shapeHits.Length);
                for (int i = 0; i < limit; i++)
                {
                    var col = _shapeHits[i];
                    if (col == null || col.isTrigger) continue;
                    if (_rb != null && col.attachedRigidbody == _rb) continue;
                    int id = col.GetInstanceID();
                    if (!seen.Add(id)) continue;

                    int layer = col.gameObject != null ? col.gameObject.layer : -1;
                    bool isChar = layer == 9 || layer == 10;
                    var terrain = isChar ? null : col.GetComponentInParent<TerrainObject>();
                    bool breakable = terrain != null && terrain.attr != null && AutopilotSensors.IsFlimsyProp(terrain.attr);
                    bool isHard = AutopilotSensors.IsHard(col, _rb) && !breakable;
                    string objName = terrain != null && terrain.attr != null && !string.IsNullOrEmpty(terrain.attr.name)
                        ? terrain.attr.name
                        : (col.gameObject != null ? (col.gameObject.name ?? "") : "");

                    _shapeBounds.Clear();
                    int sbCount = 0;
                    try
                    {
                        col.GetShapeBounds(_shapeBounds, true, true);
                        sbCount = _shapeBounds.Count;
                    }
                    catch { sbCount = 0; }

                    if (sbCount > 0)
                    {
                        for (int k = 0; k < sbCount; k++)
                        {
                            Bounds b = _shapeBounds[k];
                            dump.Shapes.Add(new LabShapeEntry
                            {
                                InstanceId = id,
                                Name = objName,
                                Layer = layer,
                                IsChar = isChar,
                                IsHard = isHard,
                                IsBreakable = breakable,
                                MinX = b.min.x,
                                MinY = b.min.y,
                                MaxX = b.max.x,
                                MaxY = b.max.y
                            });
                        }
                    }
                    else
                    {
                        Bounds b = col.bounds;
                        dump.Shapes.Add(new LabShapeEntry
                        {
                            InstanceId = id,
                            Name = objName,
                            Layer = layer,
                            IsChar = isChar,
                            IsHard = isHard,
                            IsBreakable = breakable,
                            MinX = b.min.x,
                            MinY = b.min.y,
                            MaxX = b.max.x,
                            MaxY = b.max.y
                        });
                    }
                }
                _shapeDumps.Add(dump);
            }
            catch (Exception ex)
            {
                LabPlugin.Logs?.LogWarning($"CaptureShapesAround failed: {ex.Message}");
            }
        }

        private void AppendTelemetry(string id, float tSec, Vector2 pos, float headingRad, float fwdSpeed,
            float slewedSteer, float steerCmd, float accelCmd, bool handbrake, string apState,
            float lastTargetSpeed, float routeS, bool aheadReady)
        {
            var inv = CultureInfo.InvariantCulture;
            _telemetryBuffer.Add(string.Format(inv,
                "{{\"id\":\"{0}\",\"t\":{1:F3},\"x\":{2:F3},\"y\":{3:F3},\"deg\":{4:F2},\"vx\":{5:F3},\"vy\":{6:F3},\"spd\":{7:F3},\"sSteer\":{8:F3},\"cSteer\":{9:F3},\"cAcc\":{10:F2},\"hb\":{11},\"st\":\"{12}\",\"tgt\":{13:F2},\"s\":{14:F2},\"rdy\":{15}}}",
                id, tSec, pos.x, pos.y, headingRad * (180f / MathF.PI), _rb.velocity.x, _rb.velocity.y,
                fwdSpeed, slewedSteer, steerCmd, accelCmd, handbrake ? 1 : 0, apState, lastTargetSpeed, routeS, aheadReady ? 1 : 0));
        }

        private void CollectPluginHashes()
        {
            foreach (var asm in AppDomain.CurrentDomain.GetAssemblies())
            {
                try
                {
                    string name = asm.GetName().Name ?? "";
                    if (name.Contains("BetterAutopilot", StringComparison.OrdinalIgnoreCase))
                        _report.BetterAutopilotLoaded = true;
                    string loc = asm.Location;
                    if (string.IsNullOrEmpty(loc) || !File.Exists(loc)) continue;
                    if (loc.Contains("\\Mods\\", StringComparison.OrdinalIgnoreCase) || loc.Contains("\\plugins\\", StringComparison.OrdinalIgnoreCase))
                    {
                        using var sha = SHA256.Create();
                        byte[] bytes = File.ReadAllBytes(loc);
                        string hash = Convert.ToHexString(sha.ComputeHash(bytes));
                        _report.PluginHashes.Add($"{Path.GetFileName(loc)}={hash}");
                    }
                }
                catch { }
            }
        }

        private void AbortWithError(string message)
        {
            LabPlugin.Logs?.LogError($"AutopilotLab abort: {message}");
            _report.Status = "FAILED";
            _report.Notes = message;
            FlushAndExit(1);
        }

        private void FlushAndExit(int exitCode)
        {
            if (s_finished) return;
            s_finished = true;
            LabSafetyPatches.RefereeArmed = false;

            try
            {
                string outDir = LabPlugin.ActiveJob.OutputDir;
                var jsonOpts = new JsonSerializerOptions { WriteIndented = true };
                var utf8NoBom = new UTF8Encoding(false);
                File.WriteAllText(Path.Combine(outDir, "report.json"), JsonSerializer.Serialize(_report, jsonOpts), utf8NoBom);
                File.WriteAllLines(Path.Combine(outDir, "telemetry.jsonl"), _telemetryBuffer, utf8NoBom);
                File.WriteAllText(Path.Combine(outDir, "shapes.json"), JsonSerializer.Serialize(_shapeDumps, jsonOpts), utf8NoBom);
            }
            catch (Exception ex)
            {
                LabPlugin.Logs?.LogError($"Failed to write lab output: {ex}");
            }

            try
            {
                CharacterArchive.AbortSessionNoWrite();
            }
            catch { }

            LabPlugin.Logs?.LogInfo($"AutopilotLab exiting cleanly with code={exitCode}.");
            Environment.Exit(exitCode);
        }

        private static float WrapAngleRad(float rad)
        {
            while (rad > MathF.PI) rad -= MathF.PI * 2f;
            while (rad < -MathF.PI) rad += MathF.PI * 2f;
            return rad;
        }

        private static float Percentile(List<float> values, float p)
        {
            if (values == null || values.Count == 0) return 0f;
            var sorted = new List<float>(values);
            sorted.Sort();
            int idx = Math.Clamp((int)MathF.Ceiling(p * sorted.Count) - 1, 0, sorted.Count - 1);
            return sorted[idx];
        }
    }

    internal static class LabSysIdExtensions
    {
        public static void BrakeStartSpeedSafeSet(this LabSystemIdResult r, float v0, Vector2 endPos, float startX, float startY, float dt, float endSpd)
        {
            r.BrakeStopStartSpeed = v0;
            r.BrakeStopDistanceM = Vector2.Distance(endPos, new Vector2(startX, startY));
            r.BrakeDecel = dt > 0.05f ? MathF.Max(0f, (v0 - endSpd) / dt) : 0f;
        }
    }
}
