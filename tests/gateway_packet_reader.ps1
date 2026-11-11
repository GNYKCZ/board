# Incremental packet synchronizer. Text before the packet is retained separately.
function New-GatewayPacketReader {
    return [pscustomobject]@{
        Magic = [System.Text.Encoding]::ASCII.GetBytes('GDUMP001')
        Matched = 0
        Received = 0
        Packet = (New-Object byte[] 13)
    }
}
function Add-GatewayPacketBytes($State, [byte[]]$Bytes, [int]$Count) {
    for ($i = 0; $i -lt $Count -and $State.Received -lt $State.Packet.Length; $i++) {
        $value = $Bytes[$i]
        if ($State.Received -gt 0) {
            $State.Packet[$State.Received] = $value
            $State.Received++
            if ($State.Received -eq 13) {
                $payload = ([long]$State.Packet[9] -shl 24) + ([long]$State.Packet[10] -shl 16) + ([long]$State.Packet[11] -shl 8) + $State.Packet[12]
                if ($payload -notin @(2176,2240,2432)) { throw "Invalid G payload length $payload" }
                $packet = New-Object byte[] ($payload + 15)
                [System.Array]::Copy($State.Packet,$packet,13)
                $State.Packet = $packet
            }
        } else {
            if ($value -eq $State.Magic[$State.Matched]) { $State.Matched++ }
            elseif ($value -eq $State.Magic[0]) { $State.Matched = 1 }
            else { $State.Matched = 0 }
            if ($State.Matched -eq $State.Magic.Length) {
                [System.Array]::Copy($State.Magic, $State.Packet, $State.Magic.Length)
                $State.Received = $State.Magic.Length
            }
        }
    }
}
