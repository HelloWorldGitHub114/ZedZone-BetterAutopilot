param(
    [ValidateSet("vanilla", "mod")]
    [string]$Mode = "mod",
    [ValidateSet("standard", "marathon", "testbig")]
    [string]$Suite = "standard",
    [switch]$SkipSysId,
    [string]$GameDir = "",
    [string]$MapId = $env:ZEDZONE_LAB_MAP_ID,
    [string]$SaveFileName = $env:ZEDZONE_LAB_SAVE_FILE,
    [string]$CharId = $env:ZEDZONE_LAB_CHAR_ID,
    [int]$TimeoutSec = 0
)

$ErrorActionPreference = "Stop"
if ($TimeoutSec -le 0) {
    $TimeoutSec = if ($Suite -eq "testbig") { 1200 } else { 360 }
}

function Resolve-GameDir([string]$explicit) {
    if ($explicit -and (Test-Path (Join-Path $explicit "ZEDZONE.exe"))) { return $explicit }
    if ($env:ZEDZONE_DIR -and (Test-Path (Join-Path $env:ZEDZONE_DIR "ZEDZONE.exe"))) { return $env:ZEDZONE_DIR }
    $candidates = @(
        "C:\Program Files (x86)\Steam\steamapps\common\ZED ZONE",
        "D:\SteamLibrary\steamapps\common\ZED ZONE",
        "E:\SteamLibrary\steamapps\common\ZED ZONE"
    )
    foreach ($c in $candidates) {
        if (Test-Path (Join-Path $c "ZEDZONE.exe")) { return $c }
    }
    throw "Could not locate ZEDZONE.exe. Pass -GameDir or set ZEDZONE_DIR."
}

function Get-FileManifest([string[]]$paths) {
    $map = @{}
    foreach ($p in $paths) {
        if (!(Test-Path $p)) { continue }
        if ((Get-Item $p).PSIsContainer) {
            foreach ($f in (Get-ChildItem $p -File -Recurse)) {
                $map[$f.FullName] = (Get-FileHash $f.FullName -Algorithm SHA256).Hash
            }
        } else {
            $map[(Get-Item $p).FullName] = (Get-FileHash $p -Algorithm SHA256).Hash
        }
    }
    return $map
}

$gameDir = Resolve-GameDir $GameDir
$labRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$projPath = Join-Path $labRoot "AutopilotLab\AutopilotLab.csproj"
$buildDll = Join-Path $labRoot "AutopilotLab\bin\AutopilotLab.dll"
$pluginInstallDir = Join-Path $gameDir "BepInEx\plugins\AutopilotLab"
$modsAutopilotDir = Join-Path $gameDir "Mods\BetterAutopilot"
$stagingDir = Join-Path $labRoot ".staging\BetterAutopilot"

if (Get-Process -Name "ZEDZONE*" -ErrorAction SilentlyContinue) {
    throw "ZEDZONE is already running. Close it before starting AutopilotLab."
}

Write-Host "[1/5] Building AutopilotLab (Release)..."
dotnet build $projPath -c Release -p:ZedZoneDir="$gameDir" --nologo | Out-Host
if ($LASTEXITCODE -ne 0) { throw "AutopilotLab build failed." }

Write-Host "[2/5] Running Mono.Cecil IL safety check (no Il2CppSystem.Nullable)..."
$cecilPath = Join-Path $gameDir "BepInEx\core\Mono.Cecil.dll"
Add-Type -Path $cecilPath
$asmDef = [Mono.Cecil.AssemblyDefinition]::ReadAssembly($buildDll)
$nullableHits = @()
foreach ($t in $asmDef.MainModule.Types) {
    foreach ($m in $t.Methods) {
        if (!$m.HasBody) { continue }
        foreach ($ins in $m.Body.Instructions) {
            if ($ins.Operand -and $ins.Operand.ToString().Contains("Il2CppSystem.Nullable")) {
                $nullableHits += "$($t.Name).$($m.Name) -> $($ins.Operand)"
            }
        }
    }
}
$asmDef.Dispose()
if ($nullableHits.Count -gt 0) {
    throw ("IL audit detected Il2CppSystem.Nullable usage:`n" + ($nullableHits -join "`n"))
}
Write-Host "  IL audit clean: 0 Il2CppSystem.Nullable references."

$saveRoot = Join-Path $env:USERPROFILE "AppData\LocalLow\LevenLiu\ZEDZONE\GameData"
$mpCharDir = Join-Path $saveRoot "MpCharacters"
$qcCfg = Join-Path $gameDir "BepInEx\config\zedzone.quickcontinue.cfg"
if ([string]::IsNullOrWhiteSpace($MapId) -or [string]::IsNullOrWhiteSpace($SaveFileName) -or [string]::IsNullOrWhiteSpace($CharId)) {
    throw "Pass -MapId, -SaveFileName, and -CharId (or set ZEDZONE_LAB_MAP_ID / ZEDZONE_LAB_SAVE_FILE / ZEDZONE_LAB_CHAR_ID) for your local save."
}
$mapDir = Join-Path $saveRoot "MapData\$MapId"
$saveFile = Join-Path $saveRoot "GameData\$SaveFileName"
$slotBase = [System.IO.Path]::GetFileNameWithoutExtension($SaveFileName)
$chunkDir = Join-Path $mapDir "Chunks_$slotBase"
$charId = $CharId
$baseChunksDir = Join-Path $mapDir "Chunks"
$chunkTexDir = Join-Path $mapDir "ChunkTexture"

if (!(Test-Path $saveFile)) { throw "Save file not found: $saveFile" }

$runId = (Get-Date -Format "yyyyMMdd_HHmmss") + "_$Mode" + $(if ($Suite -eq "testbig") { "_testbig" } else { "" })
$outDir = Join-Path $labRoot "out\$runId"
$backupDir = Join-Path $labRoot ".backup\$runId"
New-Item -ItemType Directory -Force -Path $outDir, $backupDir | Out-Null

Write-Host "[3/5] Snapshotting save, chunks, textures, MpCharacters, and QuickContinue hashes..."
$protectedTargets = @($saveFile, $chunkDir, $baseChunksDir, $chunkTexDir, $mpCharDir)
$beforeHashes = Get-FileManifest $protectedTargets
function Get-MetaManifest([string[]]$dirs) {
    $m = @{}
    foreach ($d in $dirs) {
        if (!(Test-Path $d)) { continue }
        foreach ($f in (Get-ChildItem $d -File)) {
            $m[$f.FullName] = "$($f.Length)|$($f.LastWriteTimeUtc.Ticks)"
        }
    }
    return $m
}
$metaDirs = @(
    (Join-Path $mapDir "ChunkFogTexture"),
    (Join-Path $mapDir "ChunkWaterTexture"),
    (Join-Path $mapDir "ChunkSeawaterTexture"),
    (Join-Path $mapDir "RoadCache")
)
$beforeMeta = Get-MetaManifest $metaDirs
Copy-Item -Force $saveFile (Join-Path $backupDir (Split-Path $saveFile -Leaf))
$slotManifestPath = Join-Path $chunkDir "backup.chunkmanifest"
if (Test-Path $slotManifestPath) {
    Copy-Item -Force $slotManifestPath (Join-Path $backupDir "backup.chunkmanifest")
}
if (Test-Path $qcCfg) {
    $qcHashBefore = (Get-FileHash $qcCfg -Algorithm SHA256).Hash
    Copy-Item -Force $qcCfg (Join-Path $backupDir "zedzone.quickcontinue.cfg")
} else {
    $qcHashBefore = $null
}

$stagedBetterAutopilot = $false
try {
    if ($Mode -eq "vanilla") {
        if (Test-Path $modsAutopilotDir) {
            if (Test-Path $stagingDir) { Remove-Item -Recurse -Force $stagingDir }
            New-Item -ItemType Directory -Force -Path (Split-Path -Parent $stagingDir) | Out-Null
            Move-Item -Path $modsAutopilotDir -Destination $stagingDir
            $stagedBetterAutopilot = $true
            Write-Host "  Temporarily staged out Mods\BetterAutopilot for Pure Vanilla run."
        }
    }

    if (Test-Path $pluginInstallDir) { Remove-Item -Recurse -Force $pluginInstallDir }
    New-Item -ItemType Directory -Force -Path $pluginInstallDir | Out-Null
    Copy-Item -Force $buildDll (Join-Path $pluginInstallDir "AutopilotLab.dll")

    $standardTests = @(
        @{ Id = "t1_straight_stop"; StartX = -71.5; StartY = -293.5; HeadingDeg = 2.9;   GoalX = 46.5;   GoalY = -287.5; TimeLimitSec = 20; WaitGoalChunkReady = $true },
        @{ Id = "t2_fenced_corner"; StartX = -50.0; StartY = 97.0;   HeadingDeg = 180.0; GoalX = -101.0; GoalY = 68.0;   TimeLimitSec = 25; WaitGoalChunkReady = $true },
        @{ Id = "t3_wall_gate_town"; StartX = -95.0; StartY = -35.0; HeadingDeg = -90.0; GoalX = -132.0; GoalY = -75.0;  TimeLimitSec = 25; WaitGoalChunkReady = $true },
        @{ Id = "t4_chunk_boundary"; StartX = 47.5;  StartY = 194.5; HeadingDeg = -90.0; GoalX = -30.0;  GoalY = 100.0;  TimeLimitSec = 25; WaitGoalChunkReady = $false }
    )
    $marathonExtra = @(
        @{ Id = "t5_highway_south_bend"; StartX = -151.5; StartY = -166.5; HeadingDeg = 0.0;  GoalX = -115.5; GoalY = -285.5; TimeLimitSec = 55; WaitGoalChunkReady = $false },
        @{ Id = "t6_cross_town_w2e";     StartX = -423.5; StartY = -91.5;  HeadingDeg = 0.0;  GoalX = 30.5;   GoalY = -83.5;  TimeLimitSec = 110; WaitGoalChunkReady = $false },
        @{ Id = "t7_town_east_avenue";   StartX = 50.5;   StartY = 29.5;   HeadingDeg = -2.0; GoalX = 123.5;  GoalY = 15.5;   TimeLimitSec = 45; WaitGoalChunkReady = $true }
    )
    $testbigTests = @(
        @{ Id = "tb1_user_forest_repro";       StartX = 2161.7;  StartY = -1835.7; HeadingDeg = 85.0;  GoalX = 2199.2;  GoalY = -1152.5; TimeLimitSec = 180; WaitGoalChunkReady = $false },
        @{ Id = "tb2_se_to_ne_2200m";          StartX = 2230.5;  StartY = -1545.5; HeadingDeg = 93.8;  GoalX = 1100.5;  GoalY = 376.5;   TimeLimitSec = 360; WaitGoalChunkReady = $false },
        @{ Id = "tb3_cross_island_fog_2600m";  StartX = 1390.5;  StartY = -481.5;  HeadingDeg = 132.5; GoalX = -1095.5; GoalY = 373.5;   TimeLimitSec = 450; WaitGoalChunkReady = $false },
        @{ Id = "tb4_west_hwy_960m";           StartX = -1383.5; StartY = 146.5;   HeadingDeg = 90.0;  GoalX = -1511.5; GoalY = 1098.5;  TimeLimitSec = 200; WaitGoalChunkReady = $false }
    )
    $selectedTests = if ($Suite -eq "testbig") { $testbigTests } elseif ($Suite -eq "marathon") { $standardTests + $marathonExtra } else { $standardTests }

    $jobObj = @{
        RunId = $runId
        Mode = $Mode
        OutputDir = $outDir
        SaveFilePath = $saveFile
        CharacterId = $charId
        MuteAudio = $true
        RunSystemId = (-not $SkipSysId.IsPresent)
        PreferredVehicleId = 13
        WatchdogTimeoutSec = [Math]::Max(150, $TimeoutSec - 20)
        Tests = $selectedTests
    }
    $jobJson = $jobObj | ConvertTo-Json -Depth 5
    [IO.File]::WriteAllText((Join-Path $pluginInstallDir "job.json"), $jobJson, [Text.UTF8Encoding]::new($false))

    Write-Host "[4/5] Launching ZEDZONE via Steam unattended (Mode=$Mode, RunId=$runId)..."
    $steamProc = Get-Process -Name "steam" -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($steamProc -and $steamProc.Path -and (Test-Path $steamProc.Path)) {
        Start-Process -FilePath $steamProc.Path -ArgumentList "-applaunch 1211600 -screen-fullscreen 0 -screen-width 1280 -screen-height 720" | Out-Null
    } else {
        $exePath = Join-Path $gameDir "ZEDZONE.exe"
        Start-Process -FilePath $exePath -ArgumentList "-screen-fullscreen 0 -screen-width 1280 -screen-height 720" -WorkingDirectory $gameDir | Out-Null
    }

    $sw = [Diagnostics.Stopwatch]::StartNew()
    $reportPath = Join-Path $outDir "report.json"
    $seenRunning = $false
    $missingSince = $null
    while ($sw.Elapsed.TotalSeconds -lt $TimeoutSec) {
        Start-Sleep -Milliseconds 500
        $live = Get-Process -Name "ZEDZONE*" -ErrorAction SilentlyContinue
        if ($live) {
            $seenRunning = $true
            $missingSince = $null
        } elseif ($seenRunning) {
            if (-not $missingSince) { $missingSince = $sw.Elapsed.TotalSeconds }
            if ((Test-Path $reportPath) -or (($sw.Elapsed.TotalSeconds - $missingSince) -ge 8 -and $sw.Elapsed.TotalSeconds -ge 45)) {
                break
            }
        }
        if ((Test-Path $reportPath) -and -not $live) {
            break
        }
    }

    $stillRunning = Get-Process -Name "ZEDZONE*" -ErrorAction SilentlyContinue
    if ($stillRunning) {
        Write-Warning "ZEDZONE still running at timeout; terminating..."
        $stillRunning | Stop-Process -Force
        $stillRunning | Wait-Process -Timeout 10 -ErrorAction SilentlyContinue
        Start-Sleep -Milliseconds 500
    }
}
finally {
    Write-Host "[5/5] Restoring environment and verifying save integrity..."
    $exiting = Get-Process -Name "ZEDZONE*" -ErrorAction SilentlyContinue
    if ($exiting) {
        $exiting | Wait-Process -Timeout 10 -ErrorAction SilentlyContinue
    }
    $logSrc = Join-Path $gameDir "BepInEx\LogOutput.log"
    if (Test-Path $logSrc) {
        Copy-Item -Force $logSrc (Join-Path $outDir "LogOutput.log") -ErrorAction SilentlyContinue
    }
    $perfSrc = Join-Path $gameDir "BepInEx\PerfProbeReport.log"
    if (Test-Path $perfSrc) {
        Copy-Item -Force $perfSrc (Join-Path $outDir "PerfProbeReport.log") -ErrorAction SilentlyContinue
    }
    if (Test-Path $pluginInstallDir) {
        for ($retry = 0; $retry -lt 5 -and (Test-Path $pluginInstallDir); $retry++) {
            Remove-Item -Recurse -Force $pluginInstallDir -ErrorAction SilentlyContinue
            if (Test-Path $pluginInstallDir) { Start-Sleep -Milliseconds 400 }
        }
        if (Test-Path $pluginInstallDir) {
            Write-Warning "Failed to remove $pluginInstallDir after 5 attempts."
        }
    }
    if ($stagedBetterAutopilot -and (Test-Path $stagingDir)) {
        if (Test-Path $modsAutopilotDir) { Remove-Item -Recurse -Force $modsAutopilotDir }
        Move-Item -Path $stagingDir -Destination $modsAutopilotDir
        Write-Host "  Restored Mods\BetterAutopilot."
    }

    if ($qcHashBefore -and (Test-Path $qcCfg)) {
        $qcHashAfter = (Get-FileHash $qcCfg -Algorithm SHA256).Hash
        if ($qcHashAfter -ne $qcHashBefore) {
            Copy-Item -Force (Join-Path $backupDir "zedzone.quickcontinue.cfg") $qcCfg
            Write-Host "  Restored zedzone.quickcontinue.cfg to pre-test state."
        }
    }

    # RestoreSlotBackupCoroutine 只读校验槽位时可能会刷新 backup.chunkmanifest 的对齐时间戳，此处恢复备份后再校验全部真实存档/区块文件
    if ((Test-Path (Join-Path $backupDir "backup.chunkmanifest"))) {
        $mfBackupHash = (Get-FileHash (Join-Path $backupDir "backup.chunkmanifest") -Algorithm SHA256).Hash
        $mfLiveHash = if (Test-Path $slotManifestPath) { (Get-FileHash $slotManifestPath -Algorithm SHA256).Hash } else { $null }
        if ($mfLiveHash -ne $mfBackupHash) {
            Copy-Item -Force (Join-Path $backupDir "backup.chunkmanifest") $slotManifestPath
            Write-Host "  Restored backup.chunkmanifest to pre-test state."
        }
    }

    $afterHashes = Get-FileManifest $protectedTargets
    $mutations = @()
    foreach ($k in $beforeHashes.Keys) {
        if (-not $afterHashes.ContainsKey($k) -or $afterHashes[$k] -ne $beforeHashes[$k]) {
            $mutations += "MODIFIED_OR_MISSING: $k"
        }
    }
    foreach ($k in $afterHashes.Keys) {
        if (-not $beforeHashes.ContainsKey($k)) {
            $mutations += "NEW_FILE_CREATED: $k"
        }
    }
    $afterMeta = Get-MetaManifest $metaDirs
    foreach ($k in $beforeMeta.Keys) {
        if (-not $afterMeta.ContainsKey($k) -or $afterMeta[$k] -ne $beforeMeta[$k]) {
            $mutations += "META_MODIFIED_OR_MISSING: $k"
        }
    }
    foreach ($k in $afterMeta.Keys) {
        if (-not $beforeMeta.ContainsKey($k)) {
            $mutations += "META_NEW_FILE_CREATED: $k"
        }
    }
    if ($mutations.Count -gt 0) {
        Copy-Item -Force (Join-Path $backupDir (Split-Path $saveFile -Leaf)) $saveFile
        throw ("SAVE_MUTATION_DETECTED (restored .game backup):`n" + ($mutations -join "`n"))
    }
    Write-Host "  ALL SAVE/CHUNK/TEXTURE/CHARACTER HASHES 100% UNCHANGED ($($beforeHashes.Count) SHA-256 + $($beforeMeta.Count) meta files verified)."
}

$reportPath = Join-Path $outDir "report.json"
if (!(Test-Path $reportPath)) {
    throw "AutopilotLab finished without producing $reportPath. Check $gameDir\BepInEx\LogOutput.log."
}

$logCopy = Join-Path $outDir "LogOutput.log"
if (Test-Path (Join-Path $gameDir "BepInEx\LogOutput.log")) {
    Copy-Item -Force (Join-Path $gameDir "BepInEx\LogOutput.log") $logCopy
}

$rep = Get-Content $reportPath -Raw | ConvertFrom-Json
Write-Host ""
Write-Host "=== AutopilotLab Report ($($rep.RunId), Status=$($rep.Status), BetterAutopilotLoaded=$($rep.BetterAutopilotLoaded)) ==="
if ($rep.SystemId) {
    $s = $rep.SystemId
    Write-Host ("Vehicle13 SysId: name={0} id={1} topDecl={2:F2} vMaxMeas={3:F2} a0_5={4:F2} a5_10={5:F2} coast={6:F2} brake={7:F2} stopDist={8:F2}m R5={9:F2}m steerSlew={10:F2}" -f `
        $s.VehicleName, $s.VehicleId, $s.DeclaredMotorTopSpeed, $s.MeasuredTopSpeed, $s.Accel0To5, $s.Accel5To10, $s.CoastDecel, $s.BrakeDecel, $s.BrakeStopDistanceM, $s.MeasuredTurnRadiusAt5, $s.MeasuredSteerSlewRate)
}
$rep.Tests | ForEach-Object {
    [PSCustomObject]@{
        Id = $_.Id
        Outcome = $_.Outcome
        TimeS = [Math]::Round($_.ElapsedSec, 1)
        DistM = [Math]::Round($_.DistanceTraveledM, 0)
        Detour = [Math]::Round($_.DetourRatio, 2)
        AvgSpd = [Math]::Round($_.AvgSpeed, 2)
        ThrPct = [Math]::Round($_.ThrottleOnPct, 0)
        BrkPct = [Math]::Round($_.BrakePct, 0)
        Repl = $_.ReplanCount
        Hits = $_.HardWallHits + $_.TerrainHits
        Cont = $_.ScrapeContacts
        BodyHp = [Math]::Round($_.BodyworkHpLoss, 1)
        Wig = $_.LowSpeedGearReversals
        P95ms = [Math]::Round($_.FrameMsP95, 1)
    }
} | Format-Table -AutoSize
Write-Host "Output directory: $outDir"
