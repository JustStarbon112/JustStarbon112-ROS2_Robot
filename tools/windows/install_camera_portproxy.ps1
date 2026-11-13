param(
    [Parameter(Mandatory = $true)][string]$ListenAddress,
    [Parameter(Mandatory = $true)][string]$WslSubnet,
    [Parameter(Mandatory = $true)][string]$PiAddress
)

$ErrorActionPreference = 'Stop'
$identity = [Security.Principal.WindowsIdentity]::GetCurrent()
$principal = [Security.Principal.WindowsPrincipal]::new($identity)
$isAdmin = $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)

if (-not $isAdmin) {
    $argsLine = "-NoProfile -ExecutionPolicy Bypass -File `"$PSCommandPath`" " +
        "-ListenAddress $ListenAddress -WslSubnet $WslSubnet -PiAddress $PiAddress"
    $elevated = Start-Process -FilePath 'powershell.exe' -Verb RunAs `
        -ArgumentList $argsLine -Wait -PassThru
    exit $elevated.ExitCode
}

# WSL NAT cannot route to the Pi's Wi-Fi subnet. Expose only the camera port
# on the WSL virtual gateway and forward it directly over Windows Wi-Fi to Pi.
Set-Service -Name iphlpsvc -StartupType Automatic
Start-Service -Name iphlpsvc

& netsh.exe interface portproxy delete v4tov4 `
    "listenaddress=$ListenAddress" listenport=8080 protocol=tcp 2>$null | Out-Null
& netsh.exe interface portproxy add v4tov4 `
    "listenaddress=$ListenAddress" listenport=8080 `
    "connectaddress=$PiAddress" connectport=8080 protocol=tcp
if ($LASTEXITCODE -ne 0) {
    throw 'Could not create the Windows camera port proxy.'
}

Get-NetFirewallRule -Name 'MecanumCameraPortproxy' -ErrorAction SilentlyContinue |
    Remove-NetFirewallRule
New-NetFirewallRule -Name 'MecanumCameraPortproxy' `
    -DisplayName 'Mecanum camera from WSL' -Direction Inbound -Action Allow `
    -Protocol TCP -LocalPort 8080 -LocalAddress $ListenAddress `
    -RemoteAddress $WslSubnet -Profile Any | Out-Null

# Windows 11 WSL uses the Hyper-V firewall in addition to Windows Defender Firewall.
if (-not (Get-Command New-NetFirewallHyperVRule -ErrorAction SilentlyContinue)) {
    throw 'New-NetFirewallHyperVRule is unavailable; cannot allow WSL to reach the camera proxy.'
}
Remove-NetFirewallHyperVRule -Name 'MecanumCameraPortproxy' -ErrorAction SilentlyContinue
New-NetFirewallHyperVRule -Name 'MecanumCameraPortproxy' `
    -DisplayName 'Mecanum camera port proxy' -Direction Inbound `
    -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' `
    -Protocol TCP -LocalPorts 8080 -Action Allow | Out-Null

Write-Output "Camera proxy: ${ListenAddress}:8080 -> ${PiAddress}:8080; WSL subnet ${WslSubnet}"
