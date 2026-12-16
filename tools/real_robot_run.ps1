<#
.SYNOPSIS
    One-command stop, optional driver/odom reset, launch, and auto-start for the dual real-robot setup.

.DESCRIPTION
    Windows PowerShell 5.1 compatible orchestration script that runs robot operations in parallel:
      1. Stops all EdgeAI / Nav2 / SLAM / rosbag process groups on both robots simultaneously.
      2. Optionally resets organizer hardware drivers (robot_start.sh --all in tmux 'r1') to zero /odom.
      3. Launches side:=edge on $EdgeHost (default: grumpy), waits briefly, and launches robot_1 & robot_2 in parallel.
      4. Polls competition_operator.py start until Stage 1 starts (unless -NoAutoStart).

.EXAMPLE
    .\tools\real_robot_run.ps1
    Stops old runs, resets Bashful's drivers/odom (keeps Grumpy's intact), launches edge+robots, and auto-starts Task 1.

.EXAMPLE
    .\tools\real_robot_run.ps1 -ResetDrivers both
    Resets both Bashful and Grumpy drivers/odom (use after Stage 2/3 when both robots moved).

.EXAMPLE
    .\tools\real_robot_run.ps1 -StopOnly
    Cleanly stops all team ROS nodes on both robots without touching organizer hardware drivers.
#>
[CmdletBinding()]
param(
    [ValidateSet('none', 'bashful', 'grumpy', 'both')]
    [string]$ResetDrivers = 'bashful',
    [switch]$StopOnly,
    [switch]$NoAutoStart,
    [string]$ArenaFile = 'arenas/test_arena.yaml',
    [string]$RunMode = 'development',
    [string]$EdgeHost = 'grumpy',
    [string]$Robot1Host = 'bashful',
    [string]$Robot2Host = 'grumpy',
    [int]$ReadyTimeoutSec = 65
)

$ErrorActionPreference = 'Stop'

function ConvertTo-Base64Unix {
    param([Parameter(Mandatory = $true)][string]$ScriptText)
    $unixText = $ScriptText -replace "`r`n", "`n"
    return [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($unixText))
}

function Invoke-RemoteBash {
    param(
        [Parameter(Mandatory = $true)][string]$TargetHost,
        [Parameter(Mandatory = $true)][string]$ScriptText
    )
    $b64 = ConvertTo-Base64Unix -ScriptText $ScriptText
    $output = & ssh -o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=5 $TargetHost "echo $b64 | base64 -d | bash" 2>&1
    $exitCode = $LASTEXITCODE
    if ($output) {
        $output | ForEach-Object { Write-Host "[$TargetHost] $_" }
    }
    if ($exitCode -ne 0) {
        throw "Remote command on '$TargetHost' exited with code $exitCode."
    }
}

function Start-RemoteBashJob {
    param(
        [Parameter(Mandatory = $true)][string]$Label,
        [Parameter(Mandatory = $true)][string]$TargetHost,
        [Parameter(Mandatory = $true)][string]$ScriptText
    )
    $b64 = ConvertTo-Base64Unix -ScriptText $ScriptText
    return Start-Job -Name $Label -ArgumentList $TargetHost, $b64 -ScriptBlock {
        param($h, $b)
        $out = & ssh -o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=5 $h "echo $b | base64 -d | bash" 2>&1
        $code = $LASTEXITCODE
        if ($out) {
            $out | ForEach-Object { Write-Output "[$h] $_" }
        }
        if ($code -ne 0) {
            throw "Remote command on '$h' exited with code $code."
        }
    }
}

function Wait-AndReportJobs {
    param([Parameter(Mandatory = $true)][array]$Jobs)
    if (-not $Jobs -or $Jobs.Count -eq 0) { return }
    Wait-Job -Job $Jobs | Out-Null
    $failed = @()
    foreach ($job in $Jobs) {
        $lines = Receive-Job -Job $job -ErrorAction SilentlyContinue
        foreach ($line in $lines) {
            Write-Host $line
        }
        if ($job.State -ne 'Completed') {
            $reason = ''
            if ($job.ChildJobs.Count -gt 0 -and $job.ChildJobs[0].JobStateInfo.Reason) {
                $reason = $job.ChildJobs[0].JobStateInfo.Reason.Message
            }
            $failed += "$($job.Name): $($job.State) $reason"
        }
        Remove-Job -Job $job -Force -ErrorAction SilentlyContinue
    }
    if ($failed.Count -gt 0) {
        throw ("Parallel step failed:`n" + ($failed -join "`n"))
    }
}

function Get-UniqueHosts {
    param([string[]]$Hosts)
    $seen = @{}
    $list = @()
    foreach ($h in $Hosts) {
        if ($h -and -not $seen.ContainsKey($h)) {
            $seen[$h] = $true
            $list += $h
        }
    }
    return $list
}

# --- 1. Parallel Stop (~3 s) ---
$stopScript = @'
set -e
mkdir -p ~/edgeai_robot_ws/log
cd ~/edgeai_robot_ws

for f in log/*.pgid; do
  [ -f "$f" ] || continue
  pgid=$(tr -d '[:space:]' < "$f" || true)
  if [ -n "$pgid" ]; then
    kill -TERM "-$pgid" 2>/dev/null || true
  fi
done
sleep 1.5
for f in log/*.pgid; do
  [ -f "$f" ] || continue
  pgid=$(tr -d '[:space:]' < "$f" || true)
  if [ -n "$pgid" ]; then
    kill -KILL "-$pgid" 2>/dev/null || true
  fi
  rm -f "$f"
done

PATTERN='edgeai_robot_ws.*(edgeai_|nav2|slam_toolbox|ros2 bag|task1\.launch|ros2-daemon)'
if pgrep -f "$PATTERN" >/dev/null 2>&1; then
  pkill -TERM -f "$PATTERN" 2>/dev/null || true
  sleep 1
  pkill -KILL -f "$PATTERN" 2>/dev/null || true
fi

if pgrep -af 'edgeai_robot_ws.*(edgeai_|nav2|slam_toolbox|task1\.launch)' >/dev/null 2>&1; then
  echo "ERROR: residual EdgeAI processes remain"
  pgrep -af 'edgeai_robot_ws.*(edgeai_|nav2|slam_toolbox|task1\.launch)'
  exit 1
fi
echo "STOP_OK"
'@

$allHosts = Get-UniqueHosts -Hosts @($Robot1Host, $Robot2Host, $EdgeHost)
Write-Host "==> [1/4] Stopping EdgeAI stacks in parallel on: $($allHosts -join ', ')"
$stopJobs = @()
foreach ($h in $allHosts) {
    $stopJobs += Start-RemoteBashJob -Label "stop-$h" -TargetHost $h -ScriptText $stopScript
}
Wait-AndReportJobs -Jobs $stopJobs

if ($StopOnly) {
    Write-Host "Stopped all EdgeAI stacks (-StopOnly). Done."
    exit 0
}

# --- 2. Parallel Driver Reset (~10 s) ---
$driverTargets = @()
switch ($ResetDrivers) {
    'bashful' { $driverTargets = @($Robot1Host) }
    'grumpy'  { $driverTargets = @($Robot2Host) }
    'both'    { $driverTargets = Get-UniqueHosts -Hosts @($Robot1Host, $Robot2Host) }
    'none'    { $driverTargets = @() }
}

if ($driverTargets.Count -gt 0) {
    $resetDriverScript = @'
set -e
export PATH="$HOME/.pixi/bin:$PATH"
unset CONDA_OVERRIDE_CUDA

if command -v tmux >/dev/null 2>&1 && tmux has-session -t r1 2>/dev/null; then
  tmux send-keys -t r1 C-c || true
fi
pkill -TERM -f 'robot_start\.sh' 2>/dev/null || true

for _ in $(seq 1 16); do
  if ! pgrep -f 'robot_start\.sh|odometry_node\.py|velocity_adapter\.py' >/dev/null 2>&1; then
    break
  fi
  sleep 0.5
done

if pgrep -f 'robot_start\.sh|odometry_node\.py|velocity_adapter\.py|rplidar_node|realsense2_camera_node' >/dev/null 2>&1; then
  pkill -KILL -f 'robot_start\.sh|odometry_node\.py|velocity_adapter\.py|rplidar_node|realsense2_camera_node' 2>/dev/null || true
  sleep 0.5
fi
if command -v tmux >/dev/null 2>&1 && tmux has-session -t r1 2>/dev/null; then
  tmux kill-session -t r1 || true
fi

tmux new-session -d -s r1 -c ~/robot_startup 'export PATH="$HOME/.pixi/bin:$PATH"; unset CONDA_OVERRIDE_CUDA; ./robot_start.sh --all'

for _ in $(seq 1 30); do
  if pgrep -f 'odometry_node\.py' >/dev/null 2>&1 \
     && pgrep -f 'velocity_adapter\.py' >/dev/null 2>&1 \
     && pgrep -f 'rplidar_node' >/dev/null 2>&1 \
     && pgrep -f 'realsense2_camera_node' >/dev/null 2>&1; then
    echo "DRIVERS_READY"
    exit 0
  fi
  sleep 0.5
done

echo "ERROR: organizer drivers did not all come up within 15s"
pgrep -af 'odometry_node|velocity_adapter|rplidar_node|realsense2_camera_node' || true
exit 1
'@
    Write-Host "==> [2/4] Resetting organizer drivers (/odom zero) on: $($driverTargets -join ', ')"
    $driverJobs = @()
    foreach ($h in $driverTargets) {
        $driverJobs += Start-RemoteBashJob -Label "reset-$h" -TargetHost $h -ScriptText $resetDriverScript
    }
    Wait-AndReportJobs -Jobs $driverJobs
} else {
    Write-Host "==> [2/4] Skipping driver reset (-ResetDrivers none)"
}

# --- 3. Launch Edge & Robots ---
$runId = "run-" + (Get-Date).ToUniversalTime().ToString("yyyyMMddTHHmmssZ") + "-" + ([guid]::NewGuid().ToString("N").Substring(0, 8).ToLowerInvariant())
Write-Host "==> [3/4] Launching run_id=$runId (edge=$EdgeHost, robot_1=$Robot1Host, robot_2=$Robot2Host)"

$edgeLaunchScript = @"
set -e
export PATH="`$HOME/.pixi/bin:`$PATH"
unset CONDA_OVERRIDE_CUDA
cd ~/edgeai_robot_ws
mkdir -p log
printf '%s\n' '$runId' > log/current_run_id
eval "`$(pixi shell-hook -s bash)"
source ros_env.sh >/dev/null
setsid ros2 launch edgeai_system_manager task1.launch.py \
  run_id:=$runId simulation:=false run_mode:=$RunMode \
  scenario:=midterm rescue:=frozen arena_file:=$ArenaFile \
  side:=edge > log/edge_latest.log 2>&1 < /dev/null &
pid=`$!
echo "`$pid" > log/edge_latest.pgid
sleep 1
kill -0 "`$pid"
echo "EDGE_LAUNCHED pid=`$pid"
"@
Invoke-RemoteBash -TargetHost $EdgeHost -ScriptText $edgeLaunchScript

Start-Sleep -Seconds 4

function New-RobotLaunchScript {
    param([string]$RobotName, [string]$LogName)
    return @"
set -e
export PATH="`$HOME/.pixi/bin:`$PATH"
unset CONDA_OVERRIDE_CUDA
cd ~/edgeai_robot_ws
mkdir -p log
eval "`$(pixi shell-hook -s bash)"
source ros_env.sh >/dev/null
setsid ros2 launch edgeai_system_manager task1.launch.py \
  run_id:=$runId simulation:=false run_mode:=$RunMode \
  scenario:=midterm rescue:=frozen arena_file:=$ArenaFile \
  side:=robots robot:=$RobotName hardware:=organizer > log/${LogName}.log 2>&1 < /dev/null &
pid=`$!
echo "`$pid" > log/${LogName}.pgid
sleep 1
kill -0 "`$pid"
echo "ROBOT_LAUNCHED $RobotName pid=`$pid"
"@
}

$r1Job = Start-RemoteBashJob -Label "launch-robot1" -TargetHost $Robot1Host -ScriptText (New-RobotLaunchScript -RobotName 'robot_1' -LogName 'robot1_latest')
$r2Job = Start-RemoteBashJob -Label "launch-robot2" -TargetHost $Robot2Host -ScriptText (New-RobotLaunchScript -RobotName 'robot_2' -LogName 'robot2_latest')
Wait-AndReportJobs -Jobs @($r1Job, $r2Job)

# --- 4. Wait Ready & Auto-Start ---
if (-not $NoAutoStart) {
    Write-Host "==> [4/4] Waiting up to ${ReadyTimeoutSec}s for readiness and starting Task 1..."
    $autoStartScript = @"
set -e
export PATH="`$HOME/.pixi/bin:`$PATH"
unset CONDA_OVERRIDE_CUDA
cd ~/edgeai_robot_ws
eval "`$(pixi shell-hook -s bash)"
source ros_env.sh >/dev/null

deadline=`$((SECONDS + $ReadyTimeoutSec))
last_out=""
while [ "`$SECONDS" -lt "`$deadline" ]; do
  set +e
  out=`$(python3 tools/competition_operator.py --run-id '$runId' start 2>&1)
  rc=`$?
  set -e
  if [ "`$rc" -eq 0 ]; then
    echo "START_OK"
    echo "`$out"
    exit 0
  fi
  last_out="`$out"
  sleep 3
done
echo "ERROR: start timed out after ${ReadyTimeoutSec}s"
echo "`$last_out"
exit 1
"@
    Invoke-RemoteBash -TargetHost $EdgeHost -ScriptText $autoStartScript
} else {
    Write-Host "==> [4/4] Skipping auto-start (-NoAutoStart)."
}

Write-Host ""
Write-Host "=== Run Launched ==="
Write-Host "run_id : $runId"
Write-Host "logs   : ${EdgeHost}:~/edgeai_robot_ws/log/edge_latest.log | ${Robot1Host}:log/robot1_latest.log | ${Robot2Host}:log/robot2_latest.log"
Write-Host "next   : python3 tools/competition_operator.py --run-id $runId status | finalize | task2a | task2b | finish | export --stage <1|2|3>"
