$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot '..\config\xuegeros.env.ps1')

$ssh = 'C:/Windows/System32/OpenSSH/ssh.exe'
$serverKey = $env:XUEGEROS_SERVER_KEY -replace '\\', '/'
$proxy = '{0} -i "{1}" -o BatchMode=yes -o StrictHostKeyChecking=yes -o ConnectTimeout=8 -W %h:%p {2}@{3}' -f `
    $ssh, $serverKey, $env:XUEGEROS_SERVER_USER, $env:XUEGEROS_SERVER_HOST
$sshArgs = @(
    '-N', '-L', '127.0.0.1:18201:127.0.0.1:18201',
    '-o', 'ExitOnForwardFailure=yes', '-o', 'BatchMode=yes',
    '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=12',
    '-o', 'ServerAliveInterval=15', '-o', 'ServerAliveCountMax=3',
    '-o', "ProxyCommand=$proxy", '-i', $env:XUEGEROS_GUEST_KEY,
    "$($env:XUEGEROS_GUEST_RUNTIME_USER)@$($env:XUEGEROS_GUEST_IP)"
)

while ($true) {
    & $ssh @sshArgs
    Start-Sleep -Seconds 5
}
