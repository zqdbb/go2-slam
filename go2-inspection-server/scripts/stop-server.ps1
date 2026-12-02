param(
    [int]$Port = 8000,
    [switch]$KeepTailscaleServe
)

$ErrorActionPreference = "Stop"
$projectRoot = Split-Path -Parent $PSScriptRoot
$pidFile = Join-Path $projectRoot "data\runtime\server.pid"
$listener = Get-NetTCPConnection -LocalPort $Port -State Listen -ErrorAction SilentlyContinue |
    Where-Object { $_.LocalAddress -in @("127.0.0.1", "0.0.0.0", "::") } |
    Select-Object -First 1

if ($listener) {
    $process = Get-CimInstance Win32_Process -Filter "ProcessId=$($listener.OwningProcess)"
    if (-not $process -or $process.CommandLine -notmatch "go2_inspection_server\.app:app") {
        throw "Port $Port is owned by an unrelated process; refusing to stop it."
    }
    Stop-Process -Id $listener.OwningProcess
    Write-Output "Inspection API stopped (PID $($listener.OwningProcess))."
} else {
    Write-Output "No Inspection API listener found on port $Port."
}

Remove-Item -LiteralPath $pidFile -ErrorAction SilentlyContinue

if (-not $KeepTailscaleServe) {
    $tailscale = "C:\Program Files\Tailscale\tailscale.exe"
    if (Test-Path -LiteralPath $tailscale) {
        & $tailscale serve --tcp=$Port off | Out-Host
    }
}
