# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

<#
.SYNOPSIS
    Start (or stop) the DES1.2 simulation together with its ROS 2 client.

.DESCRIPTION
    1. Starts Docker Desktop if its engine is not running.
    2. Starts the ROS 2 client container (Zenoh router on localhost:7447).
    3. Launches the Isaac Lab simulation with ROS 2 control (run_poses.py --ros2) in its own console window.
    4. Waits until the simulation's ROS 2 node is up.
    5. Opens the eye-camera viewer (rqt_image_view) and the keyboard teleop window.

    Run with -Stop to close everything again.

.EXAMPLE
    .\scripts\DES1.2_proj\start_des12.ps1

.EXAMPLE
    .\scripts\DES1.2_proj\start_des12.ps1 -Headless -NoTeleop

.EXAMPLE
    .\scripts\DES1.2_proj\start_des12.ps1 -Stop
#>
# PositionalBinding off: a stray argument such as '--Stop' must not end up in -SimArgs
[CmdletBinding(PositionalBinding = $false)]
param(
    # Run the simulation without the Kit window (faster; watch the camera through rqt).
    [switch]$Headless,
    # Do not open the camera viewer window.
    [switch]$NoCamera,
    # Do not open the keyboard teleop window.
    [switch]$NoTeleop,
    # Rebuild the client Docker image before starting.
    [switch]$Rebuild,
    # Stop the simulation, the client windows and the container, then exit.
    [switch]$Stop,
    # Extra arguments passed to run_poses.py, e.g. -SimArgs '--camera_rate','10'
    [string[]]$SimArgs = @(),
    # Seconds to wait for the simulation's ROS 2 node to come up.
    [int]$SimTimeout = 420,
    # Catches unrecognized arguments (reported below).
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$UnknownArgs = @()
)

$ErrorActionPreference = 'Stop'

if ($UnknownArgs.Count -gt 0) {
    throw ("Unknown argument(s): $($UnknownArgs -join ' '). PowerShell switches use a single dash, e.g. -Stop or " +
        "-Headless. Pass run_poses.py arguments with -SimArgs, e.g. -SimArgs '--camera_rate','10'.")
}

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$ComposeFile = Join-Path $PSScriptRoot 'ros2_client\docker-compose.yml'
$Container = 'des12-ros'
$DockerDesktopExe = 'C:\Program Files\Docker\Docker\Docker Desktop.exe'

function Write-Step([string]$Message) { Write-Host "==> $Message" -ForegroundColor Cyan }

function Get-SimProcesses {
    # python.exe processes running run_poses.py (uv starts a launcher and an interpreter process)
    @(Get-CimInstance Win32_Process -Filter "Name='python.exe'" |
        Where-Object { $_.CommandLine -match 'run_poses\.py' })
}

function Stop-SimProcesses {
    $procs = Get-SimProcesses
    foreach ($p in $procs) {
        Write-Host "    stopping simulation process $($p.ProcessId)"
        Stop-Process -Id $p.ProcessId -Force -ErrorAction SilentlyContinue
    }
    return $procs.Count
}

# Native commands below redirect stderr. In Windows PowerShell 5.1 that turns stderr lines into error records, which
# 'Stop' would make fatal, so these helpers use 'Continue' locally and check $LASTEXITCODE instead.

function Test-DockerEngine {
    $ErrorActionPreference = 'Continue'
    # 'docker info --format' exits 0 even when the engine is down; 'docker version' does not
    $server = & docker version --format '{{.Server.Version}}' 2>$null
    return ($LASTEXITCODE -eq 0 -and "$server".Trim() -ne '')
}

function Test-ContainerRunning {
    $ErrorActionPreference = 'Continue'
    $state = & docker inspect -f '{{.State.Running}}' $Container 2>$null
    return ($LASTEXITCODE -eq 0 -and $state -eq 'true')
}

function Test-TcpPort([string]$HostName, [int]$Port) {
    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $connect = $client.BeginConnect($HostName, $Port, $null, $null)
        if (-not $connect.AsyncWaitHandle.WaitOne(1000)) { return $false }
        $client.EndConnect($connect)
        return $true
    } catch {
        return $false
    } finally {
        $client.Close()
    }
}

function Invoke-InContainer([string]$Command) {
    # run a bash command with the ROS 2 environment sourced; returns its stdout
    $ErrorActionPreference = 'Continue'
    & docker exec $Container bash -c "source /opt/ros/jazzy/setup.bash && $Command" 2>$null
}

function Invoke-Docker {
    # run docker with its output (stdout and the stderr progress lines) shown as plain text; returns the exit code
    $ErrorActionPreference = 'Continue'
    & docker @args 2>&1 | ForEach-Object { Write-Host "    $_" }
    return $LASTEXITCODE
}

function Stop-ClientWindows {
    $ErrorActionPreference = 'Continue'
    if (Test-ContainerRunning) {
        # the [x] bracket keeps pkill from matching its own command line
        & docker exec $Container bash -c 'pkill -f rqt_image_vie[w]; pkill -f des12_teleop[.]py' 2>$null | Out-Null
    }
}

Push-Location $RepoRoot
try {
    # ------------------------------------------------------------------ stop
    if ($Stop) {
        Write-Step 'Stopping the simulation'
        if ((Stop-SimProcesses) -eq 0) { Write-Host '    no simulation running' }
        if (Test-DockerEngine) {
            Write-Step 'Closing the camera viewer and teleop windows'
            Stop-ClientWindows
            Write-Step 'Stopping the ROS 2 client container'
            Invoke-Docker compose -f $ComposeFile down | Out-Null
        } else {
            Write-Host '    Docker engine is not running; nothing else to stop'
        }
        Write-Step 'Stopped.'
        return
    }

    # ------------------------------------------------------------------ docker
    Write-Step 'Checking the Docker engine'
    if (-not (Test-DockerEngine)) {
        if (-not (Test-Path $DockerDesktopExe)) { throw "Docker Desktop not found at '$DockerDesktopExe'." }
        Write-Host '    starting Docker Desktop...'
        Start-Process -FilePath $DockerDesktopExe | Out-Null
        $deadline = (Get-Date).AddSeconds(180)
        while (-not (Test-DockerEngine)) {
            if ((Get-Date) -gt $deadline) { throw 'Docker engine did not start within 180 s.' }
            Start-Sleep -Seconds 3
        }
    }
    Write-Host '    Docker engine is running'

    # ------------------------------------------------------------------ stale sims
    $stale = Get-SimProcesses
    if ($stale.Count -gt 0) {
        # a second simulation would publish on the same ROS 2 topics and fight over the robot
        Write-Step 'Stopping a simulation that is already running'
        Stop-SimProcesses | Out-Null
    }

    # ------------------------------------------------------------------ container
    # the TWIST2 client container publishes the same router port (7447)
    $ErrorActionPreference = 'Continue'
    $twist2 = & docker ps -q --filter 'name=^twist2-ros$' 2>$null
    $ErrorActionPreference = 'Stop'
    if ("$twist2".Trim() -ne '') {
        Write-Step 'Stopping the TWIST2 client container (it uses the same port 7447)'
        Invoke-Docker stop twist2-ros | Out-Null
    }

    Write-Step 'Starting the ROS 2 client container (Zenoh router)'
    $composeArgs = @('compose', '-f', $ComposeFile, 'up', '-d')
    if ($Rebuild) { $composeArgs += '--build' }
    if ((Invoke-Docker @composeArgs) -ne 0) { throw 'docker compose up failed.' }
    Stop-ClientWindows  # close viewer/teleop windows left over from an earlier session

    $deadline = (Get-Date).AddSeconds(30)
    while (-not (Test-TcpPort '127.0.0.1' 7447)) {
        if ((Get-Date) -gt $deadline) { throw 'Zenoh router is not reachable on localhost:7447.' }
        Start-Sleep -Seconds 1
    }
    Write-Host '    router reachable on localhost:7447'

    # ------------------------------------------------------------------ simulation
    Write-Step 'Launching the simulation (its log opens in a separate console window)'
    $runArgs = @('run', 'python', 'scripts/DES1.2_proj/run_poses.py', '--ros2')
    if (-not $Headless) { $runArgs += @('--viz', 'kit') }
    $runArgs += $SimArgs
    Start-Process -FilePath 'uv' -ArgumentList $runArgs -WorkingDirectory $RepoRoot | Out-Null

    Write-Step "Waiting for the simulation's ROS 2 node (up to $SimTimeout s; first start can take a few minutes)"
    $deadline = (Get-Date).AddSeconds($SimTimeout)
    $started = Get-Date
    while ($true) {
        $nodes = Invoke-InContainer 'timeout 10 ros2 node list'
        if ($nodes -match 'des12_sim') { break }
        if ((Get-Date) -gt $deadline) { throw "The simulation's ROS 2 node did not come up within $SimTimeout s. Check its console window." }
        if (((Get-Date) - $started).TotalSeconds -gt 30 -and (Get-SimProcesses).Count -eq 0) {
            throw 'The simulation exited during startup. Check its console window for the error.'
        }
        Start-Sleep -Seconds 5
    }
    Write-Host ('    simulation ready after {0:N0} s' -f ((Get-Date) - $started).TotalSeconds)

    # ------------------------------------------------------------------ client windows
    if (-not $NoCamera) {
        Write-Step 'Opening the eye-camera viewer'
        Start-Process -FilePath 'docker' -ArgumentList @('exec', $Container, 'des12-camera') -WindowStyle Minimized | Out-Null
    }
    if (-not $NoTeleop) {
        Write-Step 'Opening the keyboard teleop'
        Start-Process -FilePath 'docker' -ArgumentList @('exec', $Container, 'des12-teleop') -WindowStyle Minimized | Out-Null
    }

    Write-Host ''
    Write-Host 'DES1.2 is running.' -ForegroundColor Green
    if (-not $NoTeleop) { Write-Host '  Teleop: click the "DES1.2 teleop" window, then W/S pitch, A/D yaw, Q/E roll, +/- speed, Space stop.' }
    if (-not $NoCamera) { Write-Host '  Camera: rqt_image_view shows /des12/eye/image_raw (pick it in the dropdown if blank).' }
    Write-Host "  ROS 2 shell: docker exec -it $Container bash"
    Write-Host "  Stop everything: .\scripts\DES1.2_proj\start_des12.ps1 -Stop"
} finally {
    Pop-Location
}
