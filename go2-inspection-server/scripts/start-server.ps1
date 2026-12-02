param(
    [int]$Port = 8000,
    [switch]$NoTailscale
)

$ErrorActionPreference = "Stop"
$projectRoot = Split-Path -Parent $PSScriptRoot
$python = Join-Path $projectRoot ".venv\Scripts\python.exe"
if (-not (Test-Path -LiteralPath $python)) {
    $python = Join-Path (Split-Path -Parent $projectRoot) ".venv\Scripts\python.exe"
}
$runtimeDirectory = Join-Path $projectRoot "data\runtime"
$pidFile = Join-Path $runtimeDirectory "server.pid"

if (-not (Test-Path -LiteralPath $python)) {
    throw "Virtual environment not found. From the repository root run: python scripts/bootstrap.py"
}

$listener = Get-NetTCPConnection -LocalPort $Port -State Listen -ErrorAction SilentlyContinue |
    Where-Object { $_.LocalAddress -in @("127.0.0.1", "0.0.0.0", "::") } |
    Select-Object -First 1
if ($listener) {
    Write-Output "Inspection API is already listening on port $Port (PID $($listener.OwningProcess))."
    exit 0
}

New-Item -ItemType Directory -Path $runtimeDirectory -Force | Out-Null
$process = Start-Process `
    -FilePath $python `
    -ArgumentList @("-m", "uvicorn", "go2_inspection_server.app:app", "--host", "127.0.0.1", "--port", $Port) `
    -WorkingDirectory $projectRoot `
    -WindowStyle Hidden `
    -PassThru

$listener = $null
for ($attempt = 0; $attempt -lt 40; $attempt++) {
    Start-Sleep -Milliseconds 250
    $listener = Get-NetTCPConnection -LocalPort $Port -State Listen -ErrorAction SilentlyContinue |
        Where-Object { $_.LocalAddress -in @("127.0.0.1", "0.0.0.0", "::") } |
        Select-Object -First 1
    if ($listener) {
        break
    }
    if ($process.HasExited) {
        throw "Inspection API exited during startup (exit code $($process.ExitCode))."
    }
}

if (-not $listener) {
    Stop-Process -Id $process.Id -ErrorAction SilentlyContinue
    throw "Inspection API did not begin listening on port $Port."
}

Set-Content -LiteralPath $pidFile -Value $listener.OwningProcess -Encoding ascii

if (-not $NoTailscale) {
    $tailscale = "C:\Program Files\Tailscale\tailscale.exe"
    if (Test-Path -LiteralPath $tailscale) {
        & $tailscale serve --bg --tcp $Port "tcp://127.0.0.1:$Port" | Out-Host
    } else {
        Write-Warning "Tailscale CLI not found; the API is available only on this computer."
    }
}

$health = Invoke-RestMethod -Uri "http://127.0.0.1:$Port/health" -TimeoutSec 3
Write-Output "Inspection API started (PID $($listener.OwningProcess), health=$($health.status))."
