$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'gateway_packet_reader.ps1')
$folder = Join-Path $PSScriptRoot 'Build\console'
$expected = [System.IO.File]::ReadAllBytes((Join-Path $folder 'g-console.packet'))
$wire = [System.IO.File]::ReadAllBytes((Join-Path $folder 'g-console.raw'))
foreach ($chunk in @(1,3,7,64,256)) {
    $reader = New-GatewayPacketReader
    # Include interrupted magic-like text before the real console stream.
    $prefix = [System.Text.Encoding]::ASCII.GetBytes("G GDUM failed`r`n")
    Add-GatewayPacketBytes $reader $prefix $prefix.Length
    for ($offset=0; $offset -lt $wire.Length; $offset += $chunk) {
        $count = [Math]::Min($chunk,$wire.Length-$offset)
        $part = New-Object byte[] $count
        [System.Array]::Copy($wire,$offset,$part,0,$count)
        Add-GatewayPacketBytes $reader $part $count
    }
    if ($reader.Received -ne $expected.Length) { throw 'Incomplete synchronized packet' }
    for ($i=0; $i -lt $expected.Length; $i++) {
        if ($reader.Packet[$i] -ne $expected[$i]) { throw 'Text leaked into packet' }
    }
}
$partial = New-GatewayPacketReader
Add-GatewayPacketBytes $partial $expected 100
if ($partial.Received -ne 100) { throw 'Partial packet was falsely complete' }
Write-Host 'G actual PowerShell parser: ASCII prefix, split magic, variable chunks and partial packet passed'
