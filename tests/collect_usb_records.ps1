param(
    [string]$P1,
    [string]$P2,
    [string]$OutPath,
    [switch]$KeilBuild,
    [switch]$List
)
$ErrorActionPreference = 'Stop'
if ($List) {
    [System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object
    exit 0
}
if (-not $P1 -or -not $P2 -or -not $OutPath -or $P1 -eq $P2) {
    throw 'Provide distinct -P1 COMx -P2 COMy and a new -OutPath directory.'
}
$archivePath = [System.IO.Path]::GetFullPath($OutPath)
$capturePath = $archivePath + '-capture'
if ((Test-Path -LiteralPath $archivePath) -or (Test-Path -LiteralPath $capturePath)) {
    throw 'Output or capture directory already exists. Choose a new run name.'
}
[System.IO.Directory]::CreateDirectory($capturePath) | Out-Null

function Get-BoardRecord([string]$PortName, [int]$Role) {
    Write-Host "Waiting for P$Role on $PortName (up to 30 seconds)..."
    $port = New-Object System.IO.Ports.SerialPort $PortName,115200,None,8,One
    $port.DtrEnable = $false
    $port.RtsEnable = $false
    $port.Handshake = [System.IO.Ports.Handshake]::None
    $port.ReadTimeout = 200
    $port.WriteTimeout = 1000
    $bytes = New-Object byte[] 4431
    $received = 0
    $expected = 13
    $watch = [System.Diagnostics.Stopwatch]::StartNew()
    $lastRequest = -1000
    try {
        $port.Open()
        while ($received -lt $expected -and $watch.ElapsedMilliseconds -lt 30000) {
            if ($received -eq 0 -and $watch.ElapsedMilliseconds - $lastRequest -ge 1000) {
                $port.Write('D')
                $lastRequest = $watch.ElapsedMilliseconds
            }
            try {
                $amount = $port.Read($bytes, $received, $expected - $received)
                $received += $amount
                if ($received -eq 13 -and $expected -eq 13) {
                    $payload = ([long]$bytes[9] -shl 24) + ([long]$bytes[10] -shl 16) + ([long]$bytes[11] -shl 8) + $bytes[12]
                    if ($payload -notin @(2432, 2496, 4352, 4416)) { throw "Invalid record payload length $payload." }
                    $expected = [int]$payload + 15
                }
            } catch [System.TimeoutException] { }
        }
    } finally {
        if ($port.IsOpen) { $port.Close() }
        $port.Dispose()
        $saved = New-Object byte[] $received
        if ($received -gt 0) { [System.Array]::Copy($bytes, $saved, $received) }
        [System.IO.File]::WriteAllBytes((Join-Path $capturePath "p$Role-usb.packet"), $saved)
    }
    if ($received -ne $expected -or $expected -eq 13) { throw "P$Role incomplete export ($received bytes). Capture retained." }
    if ([System.Text.Encoding]::ASCII.GetString($bytes,0,8) -ne 'P2DUMP01' -or $bytes[8] -ne $Role) {
        throw "P$Role wrong port or export header. Capture retained."
    }
    Write-Host "P$Role captured from $PortName ($received bytes)."
}

$captureErrors = @()
try { Get-BoardRecord $P1 1 } catch { $captureErrors += "P1 $P1 - $($_.Exception.Message)" }
try { Get-BoardRecord $P2 2 } catch { $captureErrors += "P2 $P2 - $($_.Exception.Message)" }
if ($captureErrors.Count -gt 0) {
    foreach ($captureError in $captureErrors) { Write-Warning $captureError }
    throw "Incomplete board capture. Raw files retained in $capturePath"
}
$workspace = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$python = Join-Path $workspace 'secure_pid_hvac\.venv\Scripts\python.exe'
$buildMode = if ($KeilBuild) { '--keil-build' } else { '--test-build' }
& $python (Join-Path $PSScriptRoot 'archive_board_records.py') `
    --p1 (Join-Path $capturePath 'p1-usb.packet') `
    --p2 (Join-Path $capturePath 'p2-usb.packet') --out $archivePath $buildMode
exit $LASTEXITCODE
