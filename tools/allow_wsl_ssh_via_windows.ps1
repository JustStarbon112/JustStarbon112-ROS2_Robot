# Cho phep WSL di qua Windows' sshd de toi Raspberry Pi.
# Can quyen admin (UAC).
$ErrorActionPreference = 'Continue'

$src = 'C:\Windows\Temp\wsl_id_ed25519.pub'
$dst = 'C:\ProgramData\ssh\administrators_authorized_keys'

if (Test-Path $src) {
    Copy-Item $src $dst -Force
    Write-Output "copied key -> $dst"
} else {
    Write-Output "MISSING $src"
}

# ACL dung chuan cho administrators_authorized_keys (SID -1-5-32-544 la Administrators)
icacls $dst /inheritance:r | Out-Null
icacls $dst /grant '*S-1-5-32-544:F' | Out-Null
icacls $dst /grant '*S-1-5-18:F' | Out-Null
Write-Output "ACL:"
icacls $dst | ForEach-Object { Write-Output "  $_" }

# Khoi dong lai HNS de vong WSL NAT route lai ve mang noi bo cua Pi
try {
    Restart-Service hns -Force
    Write-Output "HNS restarted"
} catch {
    Write-Output "HNS restart failed: $($_.Exception.Message)"
}

Set-Content -Path 'C:\Windows\Temp\wsl_admin_done.txt' -Value "done $(Get-Date -Format o)"
Write-Output "DONE"
