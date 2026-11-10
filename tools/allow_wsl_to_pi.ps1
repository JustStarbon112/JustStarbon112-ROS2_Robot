# Mo mang cho WSL toi hotspot cua Raspberry Pi (192.168.137.0/24).
# Chay voi quyen admin (UAC).
$ErrorActionPreference = 'Continue'

# 1) Rule cho phep WSL (vEthernet) noi toi mang noi bo cua Pi
foreach ($dir in @('Inbound','Outbound')) {
    $name = "WSL to Pi hotspot ($dir)"
    if (-not (Get-NetFirewallRule -DisplayName $name -ErrorAction SilentlyContinue)) {
        New-NetFirewallRule -DisplayName $name -Direction $dir -Action Allow `
            -InterfaceType Any -RemoteAddress 192.168.137.0/24 -Profile Any | Out-Null
    }
}

# 2) Tat Hyper-V firewall cho may ao WSL (WSL khong duoc route noi bo)
$wslSettings = Get-NetFirewallHyperVVMSetting -PolicyStore ActiveStore -ErrorAction SilentlyContinue |
    Where-Object { $_.VMCreatorId -match 'WSL' -or $_.DisplayName -match 'WSL' }
foreach ($s in $wslSettings) {
    try {
        Set-NetFirewallHyperVVMSetting -Name $s.Name -DefaultInboundAction Allow `
            -DefaultOutboundAction Allow -ErrorAction Stop | Out-Null
        Write-Output "Hyper-V firewall allowed for: $($s.Name)"
    } catch {
        Write-Output "Hyper-V firewall skip ($($s.Name)): $($_.Exception.Message)"
    }
}

# 3) Bao loi thanh cong
$ok = $false
try {
    $rule = Get-NetFirewallRule -DisplayName "WSL to Pi hotspot (Outbound)" -ErrorAction Stop
    $ok = $true
} catch { $ok = $false }
Set-Content -Path 'C:\Windows\Temp\wsl_firewall_done.txt' -Value "rule=$ok"
Write-Output "DONE rule=$ok"
