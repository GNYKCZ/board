param(
    [Parameter(Mandatory=$true)][string]$Port,
    [Parameter(Mandatory=$true)][string]$OutPath,
    [switch]$LongRun
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'gateway_packet_reader.ps1')
$archivePath = [System.IO.Path]::GetFullPath($OutPath)
$capturePath = $archivePath + '-capture'
if ((Test-Path -LiteralPath $archivePath) -or (Test-Path -LiteralPath $capturePath)) {
    throw 'Output/capture directory exists. Choose a new run name.'
}
[System.IO.Directory]::CreateDirectory($capturePath) | Out-Null
$serial = New-Object System.IO.Ports.SerialPort $Port,115200,None,8,One
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.ReadTimeout = 200
$serial.WriteTimeout = 1000
$reader = New-GatewayPacketReader
$buffer = New-Object byte[] 256
$raw = New-Object 'System.Collections.Generic.List[byte]'
$watch = [System.Diagnostics.Stopwatch]::StartNew()
$lastRequest = -1000
$packetPath = Join-Path $capturePath 'g-original.packet'
try {
    $serial.Open()
    Write-Host "Waiting for frozen G records on $Port (up to 30 seconds)..."
    while ($reader.Received -lt $reader.Packet.Length -and $watch.ElapsedMilliseconds -lt 30000) {
        if ($reader.Received -eq 0 -and $watch.ElapsedMilliseconds - $lastRequest -ge 1000) {
            $serial.Write('D')
            $lastRequest = $watch.ElapsedMilliseconds
        }
        try {
            $amount = $serial.Read($buffer, 0, $buffer.Length)
            for ($i = 0; $i -lt $amount; $i++) { $raw.Add($buffer[$i]) }
            Add-GatewayPacketBytes $reader $buffer $amount
        }
        catch [System.TimeoutException] { }
    }
} finally {
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
    $saved = New-Object byte[] $reader.Received
    if ($reader.Received -gt 0) { [System.Array]::Copy($reader.Packet, $saved, $reader.Received) }
    [System.IO.File]::WriteAllBytes($packetPath, $saved)
    [System.IO.File]::WriteAllBytes((Join-Path $capturePath 'g-serial.raw'), $raw.ToArray())
}
if ($reader.Received -ne $reader.Packet.Length) { throw "Incomplete G export ($($reader.Received) bytes). Raw stream retained in $capturePath" }
$workspace = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$python = Join-Path $workspace 'secure_pid_hvac\.venv\Scripts\python.exe'
$sessionName = if ($LongRun) { 'three_session_long.json' } else { 'three_session.json' }
$sessionPath = Join-Path (Split-Path $PSScriptRoot -Parent) "Gateway\TEST\$sessionName"
& $python (Join-Path $PSScriptRoot 'archive_gateway_records.py') --packet $packetPath --out $archivePath --session $sessionPath
exit $LASTEXITCODE
