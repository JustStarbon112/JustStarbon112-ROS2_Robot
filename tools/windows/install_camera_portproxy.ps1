param(
    [string]$ListenAddress = '',
    [string]$WslSubnet = '',
    [string]$PiAddress = '192.168.137.67'
)

$ErrorActionPreference = 'Stop'
$GatewayFile = 'C:\Users\Admin\AppData\Local\Temp\mecanum_wsl_gateway.txt'
$TaskCopy = 'C:\ProgramData\Mecanum\install_camera_portproxy.ps1'

function Resolve-Gateway {
    param([string]$Explicit)
    if ($Explicit) { return $Explicit.Trim() }
    # WSL writes this file on every app start: current NAT gateway, valid after reboot.
    if (Test-Path -LiteralPath $GatewayFile) {
        $cached = (Get-Content -LiteralPath $GatewayFile -Raw -ErrorAction SilentlyContinue).Trim()
        if ($cached -match '^\d+\.\d+\.\d+\.\d+$') { return $cached }
    }
    # Fallback: ask WSL at run time (works when the user is already logged in).
    try {
        $route = (& wsl.exe -e ip -4 route show default 2>$null | Select-Object -First 1) -split '\s+'
        if ($route.Count -gt 2 -and $route[2] -match '^\d+\.\d+\.\d+\.\d+$') { return $route[2] }
    } catch { }
    throw 'Cannot determine WSL gateway; pass -ListenAddress explicitly.'
}

$ListenAddress = Resolve-Gateway -Explicit $ListenAddress
$octets = $ListenAddress.Split('.')
if (-not $WslSubnet) { $WslSubnet = '{0}.{1}.{2}.0/20' -f $octets[0], $octets[1], [int][math]::Floor([int]$octets[2] / 16) * 16 }
if (-not $PiAddress) { $PiAddress = '192.168.137.67' }

$identity = [Security.Principal.WindowsIdentity]::GetCurrent()
$principal = [Security.Principal.WindowsPrincipal]::new($identity)
$isAdmin = $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)

if (-not $isAdmin) {
    $argsLine = '-NoProfile -ExecutionPolicy Bypass -File "{0}" -ListenAddress {1} -WslSubnet {2} -PiAddress {3}' -f `
        $PSCommandPath, $ListenAddress, $WslSubnet, $PiAddress
    $elevated = Start-Process -FilePath 'powershell.exe' -Verb RunAs `
        -ArgumentList $argsLine -Wait -PassThru
    exit $elevated.ExitCode
}

# WSL NAT cannot route to the Pi's Wi-Fi subnet. Expose ONLY the camera port on
# the current WSL virtual gateway and forward it over Windows Wi-Fi to the Pi.
# Image traffic never uses DDS or the tunnel (AGENTS.md rule 2).
Set-Service -Name iphlpsvc -StartupType Automatic
Start-Service -Name iphlpsvc

# Delete stale 8080 portproxy rules left by previous NAT/mirror configurations.
$rules = & netsh.exe interface portproxy show v4tov4
foreach ($line in $rules) {
    $p = ($line -split '\s+') | Where-Object { $_ }
    if ($p.Count -lt 4 -or $p[1] -ne '8080') { continue }
    $old = $p[0]
    if ($old -eq $ListenAddress) { continue }
    & netsh.exe interface portproxy delete v4tov4 listenaddress=$old listenport=8080 protocol=tcp 2>$null | Out-Null
}

& netsh.exe interface portproxy delete v4tov4 listenaddress=$ListenAddress listenport=8080 protocol=tcp 2>$null | Out-Null
& netsh.exe interface portproxy add v4tov4 listenaddress=$ListenAddress listenport=8080 `
    connectaddress=$PiAddress connectport=8080 protocol=tcp
if ($LASTEXITCODE -ne 0) { throw 'Could not create the Windows camera port proxy.' }

# Verify AFTER add: netsh may exit 0 while the rule is still stale.
$verify = & netsh.exe interface portproxy show v4tov4 | Where-Object {
    $p = ($_ -split '\s+') | Where-Object { $_ }
    $p.Count -ge 4 -and $p[0] -eq $ListenAddress -and $p[1] -eq '8080' `
        -and $p[2] -eq $PiAddress -and $p[3] -eq '8080'
}
if (-not $verify) { throw "Verify failed: no rule ${ListenAddress}:8080 -> ${PiAddress}:8080 after add." }

Get-NetFirewallRule -Name 'MecanumCameraPortproxy' -ErrorAction SilentlyContinue | Remove-NetFirewallRule
New-NetFirewallRule -Name 'MecanumCameraPortproxy' -DisplayName 'Mecanum camera from WSL' `
    -Direction Inbound -Action Allow -Protocol TCP -LocalPort 8080 -LocalAddress $ListenAddress `
    -RemoteAddress $WslSubnet -Profile Any | Out-Null

# Windows 11 WSL also uses the Hyper-V firewall.
if (-not (Get-Command New-NetFirewallHyperVRule -ErrorAction SilentlyContinue)) {
    throw 'New-NetFirewallHyperVRule is unavailable; cannot allow WSL to reach the camera proxy.'
}
Remove-NetFirewallHyperVRule -Name 'MecanumCameraPortproxy' -ErrorAction SilentlyContinue
New-NetFirewallHyperVRule -Name 'MecanumCameraPortproxy' -DisplayName 'Mecanum camera port proxy' `
    -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -Protocol TCP -LocalPorts 8080 `
    -Action Allow | Out-Null

# Copy the script to ProgramData so the scheduled task rebinds with the new gateway after reboot.
$taskDir = Split-Path -Parent $TaskCopy
if (-not (Test-Path -LiteralPath $taskDir)) { New-Item -ItemType Directory -Path $taskDir -Force | Out-Null }
Copy-Item -LiteralPath $PSCommandPath -Destination $TaskCopy -Force

# SYSTEM task runs every 2 minutes: read GatewayFile, delete stale rule, add correct rule, fix firewall.
# Do not hardcode one address like the old version did (that caused timeout after NAT change).
$taskArgs = '-NoProfile -WindowStyle Hidden -ExecutionPolicy Bypass -NonInteractive -File "{0}"' -f $TaskCopy
$action = New-ScheduledTaskAction -Execute 'powershell.exe' -Argument $taskArgs
$trigger = New-ScheduledTaskTrigger -AtLogOn
$trigger.Repetition = (New-ScheduledTaskTrigger -Once -At (Get-Date) `
    -RepetitionInterval (New-TimeSpan -Minutes 2)).Repetition
$settings = New-ScheduledTaskSettingsSet -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries `
    -ExecutionTimeLimit (New-TimeSpan -Minutes 1)
Register-ScheduledTask -TaskName 'MecanumPortproxyRefresh' -Action $action -Trigger $trigger `
    -Settings $settings -RunLevel Highest -User 'SYSTEM' -Force | Out-Null

Write-Output "Camera proxy: ${ListenAddress}:8080 -> ${PiAddress}:8080; WSL subnet ${WslSubnet}"
Write-Output 'Scheduled task MecanumPortproxyRefresh: rebinds to current NAT gateway every 2 minutes.'
