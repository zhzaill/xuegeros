[CmdletBinding()]
param(
    [Parameter(Position = 0)]
    [ValidateSet(
        'help',
        'status',
        'start-vm',
        'ensure-network',
        'start-agent',
        'stop-agent',
        'agent-log',
        'start-bringup',
        'start-camera',
        'start-mapping',
        'start-nav2',
        'mapping-status',
        'map-image',
        'battery',
        'check-forwarding',
        'snapshot'
    )]
    [string]$Action = 'help',

    [string]$CameraUrl = $env:XUEGEROS_CAMERA_URL,
    [switch]$Json
)

$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

$cfg = [pscustomobject]@{
    ServerHost          = $env:XUEGEROS_SERVER_HOST
    ServerUser          = $env:XUEGEROS_SERVER_USER
    ServerKeyPath       = $env:XUEGEROS_SERVER_KEY
    # Pin Windows OpenSSH by default. Git Bash's MSYS ssh runs ProxyCommand via
    # sh -c, which eats the backslashes in unquoted key paths
    # (C:\Users\...\.ssh\id_loopros -> C:Users...sshid_loopros).
    SshPath             = $(if ($env:XUEGEROS_SSH_PATH) { $env:XUEGEROS_SSH_PATH } elseif (Test-Path 'C:\WINDOWS\System32\OpenSSH\ssh.exe') { 'C:\WINDOWS\System32\OpenSSH\ssh.exe' } else { 'ssh.exe' })
    VmrunPath           = $env:XUEGEROS_VMRUN_PATH
    VmxPath             = $env:XUEGEROS_VMX_PATH
    GuestIp             = $env:XUEGEROS_GUEST_IP
    GuestKeyPath        = $env:XUEGEROS_GUEST_KEY
    GuestRuntimeUser    = $env:XUEGEROS_GUEST_RUNTIME_USER
    GuestWorkspace      = $env:XUEGEROS_GUEST_WORKSPACE
    AgentBinary         = $env:XUEGEROS_AGENT_BINARY
    AgentLibraryPath    = $env:XUEGEROS_AGENT_LIBRARY_PATH
    AgentLog            = $env:XUEGEROS_AGENT_LOG
}

function Show-Help {
    @'
xuegeros.ps1 - Xuegeros VM, ROS2, camera, and mapping operations

Required environment variables:
  XUEGEROS_SERVER_HOST
  XUEGEROS_SERVER_USER
  XUEGEROS_SERVER_KEY
  XUEGEROS_VMRUN_PATH
  XUEGEROS_VMX_PATH
  XUEGEROS_GUEST_IP
  XUEGEROS_GUEST_KEY_PATH
  XUEGEROS_GUEST_RUNTIME_USER
  XUEGEROS_GUEST_WORKSPACE
  XUEGEROS_AGENT_BINARY
  XUEGEROS_AGENT_LIBRARY_PATH
  XUEGEROS_AGENT_LOG

Optional:
  XUEGEROS_SSH_PATH
  XUEGEROS_CAMERA_URL

This CLI is a maintenance and observation tool. It cannot publish /cmd_vel.
Physical motion belongs to the separate Tool Gateway.

Actions:
  help                 Show this help.
  status               Show VM, Agent, network, process, and log status.
  start-vm             Start the VM and verify the exact VMX appears in vmrun list.
  ensure-network       Bring up ens33 and obtain DHCP if needed.
  start-agent          Start micro-ROS Agent on UDP 8888.
  stop-agent           Stop the micro-ROS Agent process.
  agent-log            Print the last 200 Agent log lines.
  start-bringup        Start xuegecar_bringup.
  start-camera         Start xuegecar_camera with the configured camera URL.
  start-mapping        Start slam_gmapping only.
  start-nav2           Start pure Navigation2 without Gmapping.
  mapping-status       Inspect ROS topics, /scan rate, /map, and TF.
  check-forwarding     Check host UDP listeners on 8888 and 8889.
  snapshot             Capture one JPEG frame from the HTTP MJPEG stream.

Examples:
  . .\config\xuegeros.env.ps1
  .\tools\xuegeros.ps1 status
  .\tools\xuegeros.ps1 start-vm
  .\tools\xuegeros.ps1 ensure-network
  .\tools\xuegeros.ps1 start-agent
  .\tools\xuegeros.ps1 start-camera
  .\tools\xuegeros.ps1 mapping-status
  .\tools\xuegeros.ps1 snapshot
'@
}

function Assert-RuntimeConfiguration {
    param([switch]$RequireGuestAccess)

    $required = [ordered]@{
        XUEGEROS_SERVER_HOST       = $cfg.ServerHost
        XUEGEROS_SERVER_USER       = $cfg.ServerUser
        XUEGEROS_SERVER_KEY        = $cfg.ServerKeyPath
        XUEGEROS_VMRUN_PATH        = $cfg.VmrunPath
        XUEGEROS_VMX_PATH          = $cfg.VmxPath
    }
    if ($RequireGuestAccess) {
        $required.XUEGEROS_GUEST_IP = $cfg.GuestIp
        $required.XUEGEROS_GUEST_KEY = $cfg.GuestKeyPath
        $required.XUEGEROS_GUEST_RUNTIME_USER = $cfg.GuestRuntimeUser
        $required.XUEGEROS_GUEST_WORKSPACE = $cfg.GuestWorkspace
        $required.XUEGEROS_AGENT_BINARY = $cfg.AgentBinary
        $required.XUEGEROS_AGENT_LIBRARY_PATH = $cfg.AgentLibraryPath
        $required.XUEGEROS_AGENT_LOG = $cfg.AgentLog
    }

    $missing = @($required.GetEnumerator() | Where-Object { -not $_.Value } | ForEach-Object { $_.Key })
    if ($missing.Count -gt 0) {
        throw "Missing configuration: $($missing -join ', '). Dot-source config\xuegeros.env.ps1 first."
    }

    if (-not (Test-Path -LiteralPath $cfg.ServerKeyPath)) {
        throw "Server SSH key not found: $($cfg.ServerKeyPath)"
    }
    if ($RequireGuestAccess -and -not (Test-Path -LiteralPath $cfg.GuestKeyPath)) {
        throw "Guest SSH key not found: $($cfg.GuestKeyPath)"
    }
}

function Expand-GuestTemplate {
    param([Parameter(Mandatory)][string]$Template)

    $result = $Template
    $result = $result.Replace('{{WORKSPACE}}', $cfg.GuestWorkspace)
    $result = $result.Replace('{{RUNTIME_USER}}', $cfg.GuestRuntimeUser)
    $result = $result.Replace('{{AGENT_BINARY}}', $cfg.AgentBinary)
    $result = $result.Replace('{{AGENT_LIBRARY_PATH}}', $cfg.AgentLibraryPath)
    $result = $result.Replace('{{AGENT_LOG}}', $cfg.AgentLog)
    return $result
}

function Invoke-RemotePowerShell {
    param(
        [Parameter(Mandatory)][string]$Script,
        [switch]$AllowNonZeroExit
    )

    # Windows command lines are capped at ~8191 characters. Compress the
    # payload before base64 so operational scripts remain well below that
    # boundary as they grow.
    $scriptBytes = [Text.Encoding]::UTF8.GetBytes($Script)
    $compressedStream = [IO.MemoryStream]::new()
    $deflate = [IO.Compression.DeflateStream]::new(
        $compressedStream,
        [IO.Compression.CompressionMode]::Compress,
        $true
    )
    $deflate.Write($scriptBytes, 0, $scriptBytes.Length)
    $deflate.Dispose()
    $payload = [Convert]::ToBase64String($compressedStream.ToArray())
    $compressedStream.Dispose()
    $commandTemplate = @'
powershell -NoProfile -Command "$p='{{PAYLOAD}}';$x=[Convert]::FromBase64String($p);$m=[IO.MemoryStream]::new([byte[]]$x);$d=[IO.Compression.DeflateStream]::new($m,[IO.Compression.CompressionMode]::Decompress);$r=[IO.StreamReader]::new($d,[Text.Encoding]::UTF8);$s=$r.ReadToEnd();$r.Dispose();[ScriptBlock]::Create($s).Invoke()"
'@
    $remoteCommand = $commandTemplate.Replace('{{PAYLOAD}}', $payload).Trim()
    $sshArgs = @(
        '-n',
        '-o', 'BatchMode=yes',
        '-o', 'ConnectTimeout=20',
        '-o', 'StrictHostKeyChecking=yes',
        '-i', $cfg.ServerKeyPath,
        "$($cfg.ServerUser)@$($cfg.ServerHost)",
        $remoteCommand
    )

    $output = & $cfg.SshPath @sshArgs 2>&1
    $exitCode = $LASTEXITCODE
    if ($exitCode -ne 0 -and -not $AllowNonZeroExit) {
        throw "Remote command failed with exit code $exitCode`n$($output -join "`n")"
    }
    return ($output -join "`n").Trim()
}

function Expand-RemoteTemplate {
    param([Parameter(Mandatory)][string]$Template)

    $result = $Template
    $result = $result.Replace('{{VMRUN}}', $cfg.VmrunPath)
    $result = $result.Replace('{{VMX}}', $cfg.VmxPath)
    return $result
}

function ConvertFrom-RemoteBase64Json {
    param([Parameter(Mandatory)][string]$EncodedJson)

    $json = [Text.Encoding]::UTF8.GetString([Convert]::FromBase64String($EncodedJson.Trim()))
    return $json | ConvertFrom-Json
}

function Invoke-GuestBash {
    param([Parameter(Mandatory)][string]$Bash)

    $normalized = $Bash -replace "`r`n", "`n"
    $payload = "export LANG=C.UTF-8`nexport LC_ALL=C.UTF-8`nset +e`n$normalized`nexit 0`n"
    $payloadB64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($payload))

    $id = [guid]::NewGuid().ToString('N')
    $guestScript = "/tmp/xuegeros-$id.sh"
    $guestCommand = "base64 -d > $guestScript <<< '$payloadB64'; bash $guestScript"
    $proxyCommand = @(
        $cfg.SshPath,
        '-i', $cfg.ServerKeyPath,
        '-o', 'BatchMode=yes',
        '-o', 'StrictHostKeyChecking=yes',
        '-W', '%h:%p',
        "$($cfg.ServerUser)@$($cfg.ServerHost)"
    ) -join ' '
    $sshArgs = @(
        '-n',
        '-o', 'BatchMode=yes',
        '-o', 'ConnectTimeout=20',
        '-o', 'StrictHostKeyChecking=yes',
        '-o', "ProxyCommand=$proxyCommand",
        '-i', $cfg.GuestKeyPath,
        "root@$($cfg.GuestIp)",
        $guestCommand
    )
    $output = & $cfg.SshPath @sshArgs 2>&1
    $exitCode = $LASTEXITCODE
    if ($exitCode -ne 0) {
        throw "Guest command failed with exit code $exitCode`n$($output -join "`n")"
    }
    return ($output -join "`n").Trim()
}

function Get-VmStatus {
    $remote = Expand-RemoteTemplate @'
$ErrorActionPreference = 'SilentlyContinue'
$vmrun = '{{VMRUN}}'
$vmx = '{{VMX}}'
$result = [ordered]@{}
$vmList = @(& $vmrun list 2>&1)
$vmListText = ($vmList -join "`n")
$countMatch = [regex]::Match($vmListText, 'Total running VMs:\s*(\d+)')
$result.vmCount = if ($countMatch.Success) { [int]$countMatch.Groups[1].Value } else { $null }
$result.vmRunning = $result.vmCount -gt 0
$result.vmPath = $vmx
$result.toolsState = ((& $vmrun checkToolsState $vmx 2>&1) -join "`n").Trim()
$result.udpEndpoints = @(
    Get-NetUDPEndpoint -LocalPort 8888,8889 -ErrorAction SilentlyContinue |
        Select-Object LocalAddress, LocalPort, OwningProcess
)
$json = $result | ConvertTo-Json -Depth 6 -Compress
[Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($json))
'@
    $encodedJson = Invoke-RemotePowerShell -Script $remote
    return ConvertFrom-RemoteBase64Json -EncodedJson $encodedJson
}

function Start-VmDetached {
    $remote = Expand-RemoteTemplate @'
$ErrorActionPreference = 'Stop'
$vmrun = '{{VMRUN}}'
$vmx = '{{VMX}}'
$timeoutSeconds = 45

function Normalize-VmPath {
    param([string]$Path)
    if ([string]::IsNullOrWhiteSpace($Path)) { return '' }
    $trimmed = $Path.Trim().Trim('"')
    try {
        return [IO.Path]::GetFullPath($trimmed).TrimEnd([char[]]@('\', '/'))
    } catch {
        return $trimmed.TrimEnd([char[]]@('\', '/'))
    }
}

function Get-RunningVms {
    $lines = @(& $vmrun list 2>&1)
    $exitCode = $LASTEXITCODE
    if ($exitCode -ne 0) {
        throw "vmrun list failed with exit code $exitCode`: $($lines -join ' ')"
    }
    $count = $null
    $paths = @()
    foreach ($line in $lines) {
        $text = ([string]$line).Trim()
        $countMatch = [regex]::Match($text, '^Total running VMs:\s*(\d+)')
        if ($countMatch.Success) {
            $count = [int]$countMatch.Groups[1].Value
        } elseif ($text) {
            $paths += $text
        }
    }
    if ($null -eq $count) { $count = $paths.Count }
    $targetPath = Normalize-VmPath $vmx
    $targetFile = [IO.Path]::GetFileName($vmx)
    $fullPathMatches = @($paths | Where-Object {
        [string]::Equals(
            (Normalize-VmPath $_),
            $targetPath,
            [StringComparison]::OrdinalIgnoreCase
        )
    })
    $filenameMatches = @($paths | Where-Object {
        [string]::Equals(
            [IO.Path]::GetFileName($_),
            $targetFile,
            [StringComparison]::OrdinalIgnoreCase
        )
    })
    [pscustomobject]@{
        Count = $count
        Paths = $paths
        Raw = $lines
        FullPathMatch = $fullPathMatches.Count -gt 0
        FilenameMatchCount = $filenameMatches.Count
        ContainsTarget = $fullPathMatches.Count -gt 0 -or $filenameMatches.Count -eq 1
    }
}

function Get-VmwareProcessPaths {
    @(
        Get-CimInstance Win32_Process -ErrorAction SilentlyContinue |
            Where-Object { $_.Name -match '^vmware-vmx(\.exe)?$' } |
            ForEach-Object {
                $commandLine = [string]$_.CommandLine
                $path = $null
                if ($commandLine -match '"([A-Za-z]:\\[^"]+\.vmx)"') {
                    $path = $Matches[1]
                } elseif ($commandLine -match '([A-Za-z]:\\\S+\.vmx)') {
                    $path = $Matches[1]
                }
                [pscustomobject]@{
                    ProcessId = [int]$_.ProcessId
                    VmxPath = $path
                    CommandLine = $commandLine
                }
            }
    )
}

function Find-TargetVmwareProcess {
    param($ListSnapshot)
    $targetPath = Normalize-VmPath $vmx
    $processes = @(Get-VmwareProcessPaths)
    $match = @($processes | Where-Object {
        $_.VmxPath -and [string]::Equals(
            (Normalize-VmPath $_.VmxPath),
            $targetPath,
            [StringComparison]::OrdinalIgnoreCase
        )
    }) | Select-Object -First 1
    [pscustomobject]@{
        Processes = $processes
        Matched = $null -ne $match
        Process = $match
        ObservationSource = if ($ListSnapshot.FullPathMatch) {
            'vmrun_list_path'
        } elseif ($ListSnapshot.FilenameMatchCount -eq 1 -and $null -ne $match) {
            'vmrun_list_filename+process_commandline'
        } else {
            $null
        }
    }
}

$result = [ordered]@{
    ok = $false
    error = $null
    message = $null
    started = $false
    startRequested = $false
    observedRunning = $false
    vmRunning = $false
    vmPath = $vmx
    vmxExists = $false
    startProcessId = $null
    startExitCode = $null
    startOutput = $null
    vmwareProcessId = $null
    observationSource = $null
    runningVmCount = $null
    toolsState = $null
}

try {
    $result.vmxExists = Test-Path -LiteralPath $vmx -PathType Leaf
    if (-not $result.vmxExists) {
        $drive = [IO.Path]::GetPathRoot($vmx)
        $result.error = 'vmx_missing'
        $result.message = if ($drive -and -not (Test-Path -LiteralPath $drive)) {
            "VM drive is unavailable: $drive; expected vmx: $vmx"
        } else {
            "VMX file does not exist: $vmx"
        }
    } else {
        $before = Get-RunningVms
        $result.runningVmCount = $before.Count
        $beforeProcess = Find-TargetVmwareProcess -ListSnapshot $before
        if ($beforeProcess.ObservationSource) {
            $result.ok = $true
            $result.observedRunning = $true
            $result.vmRunning = $true
            $result.vmwareProcessId = if ($beforeProcess.Process) { $beforeProcess.Process.ProcessId } else { $null }
            $result.observationSource = $beforeProcess.ObservationSource
            $result.message = 'VM was already running'
        } else {
            $runId = [guid]::NewGuid().ToString('N')
            $launchLog = Join-Path $env:TEMP "xuegeros-vm-start-$runId.log"
            $vmrunLiteral = $vmrun.Replace("'", "''")
            $vmxLiteral = $vmx.Replace("'", "''")
            $logLiteral = $launchLog.Replace("'", "''")
            $launchScript = @"
`$ErrorActionPreference = 'Stop'
& '$vmrunLiteral' -T ws start '$vmxLiteral' nogui *> '$logLiteral'
"@
            $encodedLaunch = [Convert]::ToBase64String([Text.Encoding]::Unicode.GetBytes($launchScript))
            $commandLine = "powershell.exe -NoProfile -WindowStyle Hidden -EncodedCommand $encodedLaunch"
            $created = Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments @{ CommandLine = $commandLine }
            if ($created.ReturnValue -ne 0) {
                $result.error = 'vmrun_launch_failed'
                $result.message = "Win32_Process.Create failed with $($created.ReturnValue)"
            } else {
            try {
                $result.startRequested = $true
                $result.startProcessId = [int]$created.ProcessId
                $deadline = [DateTime]::UtcNow.AddSeconds($timeoutSeconds)
                do {
                    Start-Sleep -Seconds 1
                    $observed = Get-RunningVms
                    $result.runningVmCount = $observed.Count
                    $processObservation = Find-TargetVmwareProcess -ListSnapshot $observed
                    if ($observed.ContainsTarget -and $processObservation.Matched) {
                        $result.ok = $true
                        $result.started = $true
                        $result.observedRunning = $true
                        $result.vmRunning = $true
                        $result.vmwareProcessId = $processObservation.Process.ProcessId
                        $result.observationSource = $processObservation.ObservationSource
                        $result.message = 'VM start observed in vmrun list'
                        break
                    }
                } while ([DateTime]::UtcNow -lt $deadline)

                if (-not $result.observedRunning) {
                    $result.startOutput = if (Test-Path -LiteralPath $launchLog) {
                        (Get-Content -LiteralPath $launchLog -Raw).Trim()
                    } else {
                        'vmrun launcher produced no log'
                    }
                    $result.error = 'vm_start_not_observed'
                    $result.message = "vmrun start was requested, but the target VMX was not confirmed by vmrun list and the VMware process within $timeoutSeconds seconds"
                }
            } catch {
                $result.error = 'vmrun_start_failed'
                $result.message = $_.Exception.Message
            }
            }
        }
    }

    if ($result.observedRunning) {
        $toolsOutput = @(& $vmrun checkToolsState $vmx 2>&1)
        $result.toolsState = ($toolsOutput -join "`n").Trim()
    }
} catch {
    $result.error = if ($result.error) { $result.error } else { 'vm_start_error' }
    $result.message = $_.Exception.Message
}
$json = $result | ConvertTo-Json -Depth 5 -Compress
[Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($json))
'@
    $encodedJson = Invoke-RemotePowerShell -Script $remote
    $result = ConvertFrom-RemoteBase64Json -EncodedJson $encodedJson
    if (-not $result.ok) {
        $details = @($result.message)
        if ($null -ne $result.startExitCode) {
            $details += "exit=$($result.startExitCode)"
        }
        if (-not [string]::IsNullOrWhiteSpace([string]$result.startOutput)) {
            $details += ([string]$result.startOutput).Trim()
        }
        throw "start-vm failed [$($result.error)]: $($details -join '; ')"
    }
    return $result
}

function Get-GuestStatus {
    $script = Expand-GuestTemplate @'
echo "TIME"
date
echo "NETWORK"
ip -4 -o addr show ens33 2>&1 || true
echo "PROCESSES"
pgrep -af 'micro_ros_agent|slam_gmapping|gmapping|nav2|bringup|camsense|ldlidar|xuegecar_camera|http_video_publisher' || true
echo "UDP"
ss -lunp 2>&1 | grep -E '8888|8889' || true
echo "AGENT_LOG"
tail -n 20 {{AGENT_LOG}} 2>&1 | sed -r 's/\x1B\[[0-9;]*[mK]//g' || true
'@
    return Invoke-GuestBash -Bash $script
}

function Ensure-GuestNetwork {
    return Invoke-GuestBash @'
echo "BEFORE"
ip -4 -o addr show ens33 2>&1 || true
if ! ip -4 addr show ens33 2>/dev/null | grep -q 'inet '; then
    ip link set ens33 up
    dhclient ens33
fi
echo "AFTER"
ip -4 -o addr show ens33 2>&1 || true
ip route 2>&1 || true
ping -c 1 -W 2 192.168.253.2 2>&1 || true
'@
}

function Start-MicroRosAgent {
    $script = Expand-GuestTemplate @'
BIN='{{AGENT_BINARY}}'
AGENT_LOG='{{AGENT_LOG}}'
LIB='{{AGENT_LIBRARY_PATH}}'
mkdir -p "$(dirname "$AGENT_LOG")"
if pgrep -x micro_ros_agent >/dev/null; then
    echo "agent_already_running"
else
    runuser -u {{RUNTIME_USER}} -- nohup env LD_LIBRARY_PATH="$LIB" "$BIN" udp4 --port 8888 -v6 > "$AGENT_LOG" 2>&1 &
    sleep 4
fi
echo "PROCESSES"
pgrep -af micro_ros_agent || true
echo "UDP"
ss -lunp 2>&1 | grep 8888 || true
echo "LOG"
tail -n 30 "$AGENT_LOG" 2>&1 | sed -r 's/\x1B\[[0-9;]*[mK]//g' || true
'@
    return Invoke-GuestBash -Bash $script
}

function Stop-MicroRosAgent {
    return Invoke-GuestBash @'
pkill -x micro_ros_agent 2>/dev/null || true
sleep 1
echo "PROCESSES"
pgrep -af micro_ros_agent || true
echo "UDP"
ss -lunp 2>&1 | grep 8888 || true
'@
}

function Get-AgentLog {
    $script = Expand-GuestTemplate @'
tail -n 200 {{AGENT_LOG}} 2>&1 | sed -r 's/\x1B\[[0-9;]*[mK]//g' || true
'@
    return Invoke-GuestBash -Bash $script
}

function Start-GuestRosLaunch {
    param(
        [Parameter(Mandatory)][string]$Name,
        [Parameter(Mandatory)][string]$LaunchArguments
    )

    $launcherPath = "/tmp/xuegeros-$Name-launcher.sh"
    $logPath = "$($cfg.GuestWorkspace)/log/$Name.log"
    $launcherContent = @"
#!/bin/bash
source /opt/ros/humble/setup.bash
source $($cfg.GuestWorkspace)/install/setup.bash
cd $($cfg.GuestWorkspace)
exec ros2 launch $LaunchArguments
"@
    $launcherB64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes(($launcherContent -replace "`r`n", "`n")))

    $template = @'
mkdir -p '{{WORKSPACE}}/log'
if pgrep -f '[r]os2 launch {{LAUNCH_ARGUMENTS}}' >/dev/null; then
    echo "launch_already_running"
else
    base64 -d > '{{LAUNCHER_PATH}}' <<< '{{LAUNCHER_B64}}'
    chmod +x '{{LAUNCHER_PATH}}'
    chown {{RUNTIME_USER}}:{{RUNTIME_USER}} '{{LAUNCHER_PATH}}'
    runuser -u {{RUNTIME_USER}} -- nohup '{{LAUNCHER_PATH}}' > '{{LOG_PATH}}' 2>&1 &
    sleep 5
fi
echo "PROCESSES"
pgrep -af '{{LAUNCH_ARGUMENTS}}' || true
echo "LOG"
tail -n 60 '{{LOG_PATH}}' 2>&1 || true
'@
    $script = Expand-GuestTemplate($template)
    $script = $script.Replace('{{LAUNCH_ARGUMENTS}}', $LaunchArguments)
    $script = $script.Replace('{{LAUNCHER_PATH}}', $launcherPath)
    $script = $script.Replace('{{LAUNCHER_B64}}', $launcherB64)
    $script = $script.Replace('{{LOG_PATH}}', $logPath)

    return Invoke-GuestBash -Bash $script
}

function Get-MappingStatus {
    # $Attempt exists for one reason: a single 5 s window on this 2-vCPU guest
    # sometimes receives no map->odom TF at all even though gmapping published
    # it continuously (measured 2026-11-20: a 30 s timeline probe saw 18.9 Hz
    # with a 64 ms worst gap, while ~1 in 3 of these windows saw zero). The
    # second window is only spent when TF evidence is missing, and both windows
    # must miss before the readiness gate reports it missing - so a real TF
    # outage still fails closed.
    param([int]$Attempt = 1)

    $checkerPath = "/tmp/xuegeros-mapping-status-$([guid]::NewGuid().ToString('N')).sh"
    $checkerContent = @"
#!/bin/bash
source /opt/ros/humble/setup.bash
source $($cfg.GuestWorkspace)/install/setup.bash
cd $($cfg.GuestWorkspace)
echo "PROCESSES"
pgrep -x slam_gmapping || true
echo "PROBE_JSON"
# One rclpy process replaces every `ros2 topic hz` / `info` / `echo` / tf2_echo
# call. The CLI probes cost ~31% of one core for 8 s each and leave
# /_ros2cli_* nodes in the ROS graph; this probe only subscribes and reads the
# in-process graph cache (measured 2026-11-13).
timeout 15 python3 - <<'PY'
import json, math, time
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry, OccupancyGrid
    from tf2_msgs.msg import TFMessage
except Exception as exc:
    print('PROBE_JSON=' + json.dumps({'error': str(exc)[:160]}))
    raise SystemExit(0)

WINDOW_S = 5.0

class Probe(Node):
    def __init__(self):
        super().__init__('xuegeros_mapping_probe')
        self.seen = {}
        self.scan = None
        self.map_width = None
        self.map_height = None
        self.map_to_odom_tf = False
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', lambda msg: self.hit('odom', msg.header.stamp), qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 10)

    def hit(self, name, stamp):
        now = time.monotonic()
        stamp_ns = Time.from_msg(stamp).nanoseconds
        entry = self.seen.get(name)
        if entry is None:
            self.seen[name] = {'count': 1, 'first': now, 'last': now,
                               'first_stamp': stamp_ns, 'stamp': stamp_ns}
        else:
            entry['count'] += 1
            entry['last'] = now
            entry['stamp'] = stamp_ns

    def on_map(self, message):
        self.map_width = int(message.info.width)
        self.map_height = int(message.info.height)
        self.hit('map', message.header.stamp)

    def on_scan(self, message):
        self.scan = message
        self.hit('scan', message.header.stamp)

    def scan_sample(self):
        scan = self.scan
        if scan is None:
            return None
        nearest = [None] * 12
        valid = 0
        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
                continue
            angle = math.degrees(scan.angle_min + index * scan.angle_increment)
            sector = int(((angle + 180.0) % 360.0) // 30.0)
            if nearest[sector] is None or distance < nearest[sector]:
                nearest[sector] = distance
            valid += 1
        return {
            'frame_id': scan.header.frame_id,
            'stamp': {'sec': scan.header.stamp.sec, 'nanosec': scan.header.stamp.nanosec},
            'sample_count': len(scan.ranges),
            'valid_count': valid,
            'sectors': [{'center_deg': -165 + i * 30, 'min_m': round(d, 3) if d is not None else None}
                        for i, d in enumerate(nearest)],
        }

    def on_tf(self, message):
        for transform in message.transforms:
            if transform.header.frame_id.lstrip('/') == 'map' and transform.child_frame_id.lstrip('/') == 'odom':
                self.map_to_odom_tf = True
                self.hit('tf', transform.header.stamp)
                return

def publisher_count(node, topic):
    try:
        return len(node.get_publishers_info_by_topic(topic))
    except Exception:
        return None

rclpy.init()
node = Probe()
end = time.monotonic() + WINDOW_S
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
now = time.monotonic()
now_ros_ns = node.get_clock().now().nanoseconds
result = {'window_s': round(WINDOW_S, 2), 'topics': {}, 'tf': {}, 'map_size': {}}
for name in ('scan', 'odom', 'map', 'tf'):
    entry = node.seen.get(name)
    info = {'count': 0, 'rate_hz': None, 'age_s': None, 'publishers': publisher_count(node, '/' + name)}
    if entry is not None:
        info['count'] = entry['count']
        span = entry['last'] - entry['first']
        if entry['count'] >= 2 and span > 0:
            info['rate_hz'] = round((entry['count'] - 1) / span, 3)
        if entry['stamp'] > 0:
            source_age = (now_ros_ns - entry['stamp']) / 1_000_000_000.0
            if name == 'tf' and -0.1 <= source_age < 0:
                source_age = 0.0
            # The MCU clock is not a stable reference: the micro-ROS session can
            # be established before systemd-timesyncd steps the guest clock
            # (measured +1.7 s on stamps, 2026-11-20 13:18) and a session
            # rebuild can move it ~10 s the other way (measured -11.7 s,
            # 13:55:16). Such an offset makes a stamp-based age useless: when it
            # is negative it can never grow, and when it is large the data still
            # arrives now. So decide by how fast the source stamp itself
            # advances across this window: a source that keeps up with the wall
            # clock has a clock offset only, while a frozen publisher re-sends
            # one stamp and keeps its real age. A single sample cannot tell, so
            # it keeps the conservative max().
            advancing = entry['count'] >= 2 and (entry['last'] - entry['first']) > 0 and (
                (entry['stamp'] - entry['first_stamp']) / 1_000_000_000.0
                >= 0.5 * (entry['last'] - entry['first'])
            )
            if advancing:
                arrival_age = now - entry['last']
                info['age_s'] = round(arrival_age, 3)
                # Separate a clock offset from the sample's own age: with the
                # clocks agreeing, a stamp is as old as the arrival age plus
                # transport latency, so the offset is arrival_age - source_age.
                # Positive means the source clock leads the ROS clock.
                offset = arrival_age - source_age
                if abs(offset) > 0.25:
                    info['source_skew_s'] = round(offset, 3)
            else:
                info['age_s'] = round(max(now - entry['last'], source_age), 3)
    result['topics'][name] = info
result['tf'] = {'map_to_odom': node.map_to_odom_tf}
result['scan_sample'] = node.scan_sample()
result['map_size'] = {'width': node.map_width, 'height': node.map_height}
print('PROBE_JSON=' + json.dumps(result, separators=(',', ':')))
node.destroy_node()
rclpy.shutdown()
PY
"@
    $checkerB64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes(($checkerContent -replace "`r`n", "`n")))
    $template = @'
base64 -d > '{{CHECKER_PATH}}' <<< '{{CHECKER_B64}}'
chmod +x '{{CHECKER_PATH}}'
chown {{RUNTIME_USER}}:{{RUNTIME_USER}} '{{CHECKER_PATH}}'
runuser -u {{RUNTIME_USER}} -- bash '{{CHECKER_PATH}}'
'@
    $script = Expand-GuestTemplate($template)
    $script = $script.Replace('{{CHECKER_PATH}}', $checkerPath)
    $script = $script.Replace('{{CHECKER_B64}}', $checkerB64)
    $raw = Invoke-GuestBash -Bash $script
    $probe = $null
    $probeMatch = [regex]::Match($raw, 'PROBE_JSON=(\{[^\r\n]+\})')
    if ($probeMatch.Success) {
        try { $probe = $probeMatch.Groups[1].Value | ConvertFrom-Json } catch { $probe = $null }
    }
    $scanRate = if ($probe) { $probe.topics.scan.rate_hz } else { $null }
    $mapRate = if ($probe) { $probe.topics.map.rate_hz } else { $null }
    $scanPublishers = if ($probe) { $probe.topics.scan.publishers } else { $null }
    $mapPublishers = if ($probe) { $probe.topics.map.publishers } else { $null }
    $tfPublishers = if ($probe) { $probe.topics.tf.publishers } else { $null }
    $freshness = $null
    if ($probe) {
        $freshness = [pscustomobject]@{
            scan_age_s = $probe.topics.scan.age_s
            odom_age_s = $probe.topics.odom.age_s
            map_age_s = $probe.topics.map.age_s
            tf_age_s = $probe.topics.tf.age_s
            scan_skew_s = $probe.topics.scan.source_skew_s
            odom_skew_s = $probe.topics.odom.source_skew_s
            map_skew_s = $probe.topics.map.source_skew_s
            tf_skew_s = $probe.topics.tf.source_skew_s
        }
    }
    $scanPresent = ($null -ne $scanPublishers -and [int]$scanPublishers -ge 1) -or
        ($probe -and $null -ne $probe.topics.scan.age_s)
    $mapPresent = ($null -ne $mapPublishers -and [int]$mapPublishers -ge 1) -or
        ($probe -and $null -ne $probe.topics.map.age_s)
    $tfPresent = ($null -ne $tfPublishers -and [int]$tfPublishers -ge 1) -or
        ($probe -and $null -ne $probe.topics.tf.age_s)
    $gmappingRunning = ($raw -match '(?m)^\s*\d+\s*$')
    $mapOdomPresent = ($probe -and $probe.tf.map_to_odom -eq $true)
    $scanRateObserved = ($null -ne $scanRate)
    $mapRateObserved = ($null -ne $mapRate)
    # Only retry on missing TF evidence, never on stale ages: a stale age is a
    # measurement, while a missing transform can also be a lost window.
    if (-not $mapOdomPresent -and $Attempt -lt 2 -and $scanPresent -and $mapPresent -and $gmappingRunning) {
        Write-Verbose 'map->odom missing in the first window; sampling a second window'
        return Get-MappingStatus -Attempt ($Attempt + 1)
    }
    $probeWindow = if ($probe) { $probe.window_s } else { $null }
    [pscustomobject]@{
        observed_at = (Get-Date).ToUniversalTime().ToString('o')
        scan_present = $scanPresent
        scan_rate_observed = $scanRateObserved
        scan_rate_hz = $scanRate
        scan_publishers = $scanPublishers
        scan_sample = if ($probe) { $probe.scan_sample } else { $null }
        map_present = $mapPresent
        map_rate_observed = $mapRateObserved
        map_rate_hz = $mapRate
        map_publishers = $mapPublishers
        tf_present = $tfPresent
        map_to_odom_tf = $mapOdomPresent
        freshness = $freshness
        probe_window_s = $probeWindow
        probe_attempts = $Attempt
        gmapping_running = $gmappingRunning
        mapping_healthy = (
            $scanPresent -and $scanRateObserved -and
            $mapPresent -and $mapRateObserved -and
            $tfPresent -and $mapOdomPresent -and $gmappingRunning
        )
        blockers = @(
            if (-not $scanPresent) { 'scan_missing' }
            if (-not $scanRateObserved) { 'scan_not_updating' }
            if (-not $mapPresent) { 'map_missing' }
            if (-not $mapRateObserved) { 'map_not_updating' }
            if (-not $tfPresent) { 'tf_topic_missing' }
            if (-not $mapOdomPresent) { 'map_to_odom_tf_missing' }
            if (-not $gmappingRunning) { 'gmapping_not_running' }
        )
        raw = $raw
    }
}

function Start-Mapping {
    $agent = Start-MicroRosAgent
    $bringup = Start-GuestRosLaunch -Name 'bringup' -LaunchArguments 'xuegecar_bringup xuegecar_bringup.launch.py'
    $probe = Expand-GuestTemplate @'
source /opt/ros/humble/setup.bash
source {{WORKSPACE}}/install/setup.bash
cd {{WORKSPACE}}
echo "SCAN_INFO"
timeout 8 ros2 topic info -v /scan 2>&1 || true
echo "SCAN_SAMPLE"
timeout 8 ros2 topic echo /scan --once 2>&1 || true
'@
    $raw = Invoke-GuestBash -Bash $probe
    $scanHasPublisher = ($raw -match '(?s)SCAN_INFO.*?Publisher count: [1-9]')
    $scanHasMessage = ($raw -match '(?s)SCAN_SAMPLE.*?(?:header:|ranges:|angle_min:)')
    if (-not ($scanHasPublisher -and $scanHasMessage)) {
        return [pscustomobject]@{
            ok = $false
            started = $false
            error = 'scan_not_ready'
            blockers = @(
                if (-not $scanHasPublisher) { 'scan_publisher_missing' }
                if (-not $scanHasMessage) { 'scan_message_missing' }
            )
            agent = $agent
            bringup = $bringup
            raw = $raw
        }
    }

    $mappingStart = Start-GuestRosLaunch -Name 'mapping' -LaunchArguments 'slam_gmapping slam_gmapping.launch.py'
    $mappingStatus = Get-MappingStatus
    return [pscustomobject]@{
        ok = [bool]$mappingStatus.mapping_healthy
        started = $true
        agent = $agent
        bringup = $bringup
        mapping_start = $mappingStart
        mapping = $mappingStatus
    }
}

function Get-BatteryStatus {
    # /battery_state is published BEST_EFFORT, so a default RELIABLE subscriber
    # receives nothing at all. Subscribe explicitly with BEST_EFFORT.
    $probe = @'
import json, sys, time
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import BatteryState
except Exception as exc:
    print("XUEGEROS_BATTERY " + json.dumps({"ok": False, "error": "import_failed"}))
    sys.exit(0)
rclpy.init()
node = Node("xuegeros_battery_probe")
qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)
seen = {}
node.create_subscription(BatteryState, "/battery_state",
                         lambda m: seen.update(
                             v=float(m.voltage),
                             p=float(m.percentage),
                             stamp=float(m.header.stamp.sec) + float(m.header.stamp.nanosec) / 1e9,
                         ), qos)
deadline = time.time() + 8.0
while time.time() < deadline and "v" not in seen:
    rclpy.spin_once(node, timeout_sec=0.2)
rclpy.shutdown()
if "v" in seen:
    print("XUEGEROS_BATTERY " + json.dumps({"ok": True, "voltage": round(seen["v"], 3),
                                            "percentage": round(seen["p"], 4),
                                            "source_stamp": seen.get("stamp")}))
else:
    print("XUEGEROS_BATTERY " + json.dumps({"ok": False, "error": "no_battery_message"}))
'@
    $probeB64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes(($probe -replace "`r`n", "`n")))
    $path = "/tmp/xuegeros-battery-$([guid]::NewGuid().ToString('N')).py"
    $template = @'
base64 -d > '{{PATH}}' <<< '{{B64}}'
chown {{RUNTIME_USER}}:{{RUNTIME_USER}} '{{PATH}}'
runuser -u {{RUNTIME_USER}} -- bash -c 'source /opt/ros/humble/setup.bash && python3 {{PATH}}'
rm -f '{{PATH}}'
'@
    $script = Expand-GuestTemplate($template)
    $script = $script.Replace('{{PATH}}', $path)
    $script = $script.Replace('{{B64}}', $probeB64)
    $raw = Invoke-GuestBash -Bash $script
    $parsed = $null
    foreach ($line in ($raw -split "`n")) {
        $trimmed = $line.Trim()
        if ($trimmed.StartsWith('XUEGEROS_BATTERY ')) {
            $json = $trimmed.Substring('XUEGEROS_BATTERY '.Length)
            try { $parsed = $json | ConvertFrom-Json } catch { $parsed = $null }
        }
    }
    if ($null -ne $parsed -and $parsed.ok) {
        return [pscustomobject]@{
            observed_at = (Get-Date).ToUniversalTime().ToString('o')
            available   = $true
            voltage     = $parsed.voltage
            percentage  = $parsed.percentage
        }
    }
    return [pscustomobject]@{
        observed_at = (Get-Date).ToUniversalTime().ToString('o')
        available   = $false
        error       = $(if ($parsed) { $parsed.error } else { 'probe_failed' })
    }
}

function Get-ForwardingStatus {
    $remote = Expand-RemoteTemplate @'
$ErrorActionPreference = 'SilentlyContinue'
$result = [ordered]@{}
$result.udpEndpoints = @(
    Get-NetUDPEndpoint -LocalPort 8888,8889 -ErrorAction SilentlyContinue |
        Select-Object LocalAddress, LocalPort, OwningProcess
)
$result.firewallRule = Get-NetFirewallRule -DisplayName 'Codex micro-ROS Agent UDP' -ErrorAction SilentlyContinue |
    Select-Object DisplayName, Enabled, Direction, Action, Profile
$json = $result | ConvertTo-Json -Depth 6 -Compress
[Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($json))
'@
    $encodedJson = Invoke-RemotePowerShell -Script $remote
    return ConvertFrom-RemoteBase64Json -EncodedJson $encodedJson
}

function Save-CameraSnapshot {
    $uri = [uri]$CameraUrl
    if ($uri.Scheme -notin @('http', 'https')) {
        throw "Unsupported camera URL: $CameraUrl"
    }

    $tmpDir = Join-Path $PSScriptRoot '..\tmp'
    New-Item -ItemType Directory -Force -Path $tmpDir | Out-Null
    $stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
    $streamPath = Join-Path $tmpDir "camera-stream-$stamp.mjpeg"
    $framePath = Join-Path $tmpDir "camera-snapshot-$stamp.jpg"

    & curl.exe --max-time 4 -sS $CameraUrl -o $streamPath 2>$null
    if (-not (Test-Path -LiteralPath $streamPath)) {
        throw "Camera stream did not produce data: $CameraUrl"
    }

    $bytes = [IO.File]::ReadAllBytes($streamPath)
    $start = -1
    for ($i = 0; $i -lt $bytes.Length - 2; $i++) {
        if ($bytes[$i] -eq 0xFF -and $bytes[$i + 1] -eq 0xD8 -and $bytes[$i + 2] -eq 0xFF) {
            $start = $i
            break
        }
    }

    $end = -1
    if ($start -ge 0) {
        for ($i = $start + 2; $i -lt $bytes.Length - 1; $i++) {
            if ($bytes[$i] -eq 0xFF -and $bytes[$i + 1] -eq 0xD9) {
                $end = $i + 1
                break
            }
        }
    }

    if ($start -lt 0 -or $end -le $start) {
        throw "No complete JPEG frame found; received $($bytes.Length) bytes."
    }

    $frame = New-Object byte[] ($end - $start + 1)
    [Array]::Copy($bytes, $start, $frame, 0, $frame.Length)
    [IO.File]::WriteAllBytes($framePath, $frame)
    Remove-Item -LiteralPath $streamPath -Force
    return [pscustomobject]@{
        cameraUrl = $CameraUrl
        snapshot = (Resolve-Path -LiteralPath $framePath).Path
        bytes = $frame.Length
    }
}

try {
    if ($Action -eq 'help') {
        Show-Help
        return
    }

    if ($Action -ne 'snapshot') {
        $guestActions = @(
            'status',
            'ensure-network',
            'start-agent',
            'stop-agent',
            'agent-log',
            'start-bringup',
            'start-camera',
            'start-mapping',
            'start-nav2',
            'mapping-status',
            'map-image',
            'battery'
        )
        Assert-RuntimeConfiguration -RequireGuestAccess:($Action -in $guestActions)
    }

function Get-MapImage {
    # Render the live /map occupancy grid to a PNG **on the guest**, then return
    # a small JSON envelope carrying the base64 image plus the geometry.
    #
    # The rendering lives on the guest because that is where ROS, numpy and PIL
    # already are; shipping the raw 384x384 int8 grid to the host would just
    # move the same work across a slower link. Output is a few KB of PNG for a
    # typically small explored area.
    $script = "$($cfg.GuestWorkspace)/tools/guest_map_png.py"
    $bash = @"
set +e
if [ ! -f '$script' ]; then
    echo '{"ok":false,"error":"guest_map_script_missing","path":"$script"}'
    exit 0
fi
runuser -u $($cfg.GuestRuntimeUser) -- bash -lc "source /opt/ros/humble/setup.bash 2>/dev/null; source $($cfg.GuestWorkspace)/install/setup.bash 2>/dev/null; timeout 30 python3 '$script' 2>/dev/null"
"@
    $text = Invoke-GuestBash -Bash $bash

    # ROS sourcing can emit warnings before the payload; take the last line that
    # parses as a JSON object so a stray warning cannot break the caller.
    $jsonLine = $null
    foreach ($line in ($text -split "`n")) {
        $trimmed = $line.Trim()
        if ($trimmed.StartsWith('{') -and $trimmed.EndsWith('}')) {
            try {
                $candidate = $trimmed | ConvertFrom-Json
                if ($null -ne $candidate.ok) { $jsonLine = $trimmed }
            } catch { }
        }
    }
    if (-not $jsonLine) {
        throw "map-image produced no JSON payload`n$text"
    }
    return ($jsonLine | ConvertFrom-Json)
}

    $result = switch ($Action) {
        'status' {
            $vm = Get-VmStatus
            $guest = Get-GuestStatus
            [pscustomobject]@{
                host = $vm
                guest = $guest
            }
        }
        'start-vm' { Start-VmDetached }
        'ensure-network' { Ensure-GuestNetwork }
        'start-agent' { Start-MicroRosAgent }
        'stop-agent' { Stop-MicroRosAgent }
        'agent-log' { Get-AgentLog }
        'start-bringup' {
            Start-GuestRosLaunch -Name 'bringup' -LaunchArguments 'xuegecar_bringup xuegecar_bringup.launch.py'
        }
        'start-camera' {
            Start-GuestRosLaunch -Name 'camera' -LaunchArguments "xuegecar_camera http_video_publisher.launch.py url:=$CameraUrl"
        }
        'start-mapping' { Start-Mapping }
        'start-nav2' {
            Start-GuestRosLaunch -Name 'nav2' -LaunchArguments 'xuegecar_navigation2 navigation2.launch.py'
        }
        'mapping-status' { Get-MappingStatus }
        'map-image' { Get-MapImage }
        'battery' { Get-BatteryStatus }
        'check-forwarding' { Get-ForwardingStatus }
        'snapshot' { Save-CameraSnapshot }
    }

    if ($Json) {
        $result | ConvertTo-Json -Depth 10
    } else {
        if ($result -is [string]) {
            $result
        } elseif ($result -is [pscustomobject] -and $Action -eq 'status') {
            '=== HOST ==='
            $result.host | Format-List
            '=== GUEST ==='
            $result.guest
        } elseif ($result -is [pscustomobject] -and $Action -eq 'mapping-status') {
            $result.raw
        } elseif ($result -is [pscustomobject] -and $Action -eq 'start-mapping') {
            $result | ConvertTo-Json -Depth 10
        } else {
            $result | Format-List
        }
    }
} catch {
    if ($Json) {
        [ordered]@{
            ok = $false
            error = 'action_failed'
            message = $_.Exception.Message
        } | ConvertTo-Json -Compress
        exit 1
    }
    Write-Error $_.Exception.Message
    exit 1
}
