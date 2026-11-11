# Last modified: 2026-11-07 13:12:34 UTC+8.
param(
    [string]$GPort = "COM16",
    [string]$MPort = "COM14",
    [string]$P1Port = "COM10",
    [string]$P2Port = "COM12",
    [int]$WaitSeconds = 120,
    [switch]$LongRun,
    [switch]$ExportOnly
)
$ErrorActionPreference = "Stop"
$runDir = Join-Path $PSScriptRoot ("runs\" + (Get-Date -Format "yyyyMMdd-HHmmss"))
New-Item -ItemType Directory -Path $runDir -Force | Out-Null
$ports = @{}
$mHexLength = if ($LongRun) { 2432 } else { 2368 }
$mDumpPattern = "(?m)(?<![0-9A-Fa-f])[0-9A-Fa-f]{$mHexLength}(?=\r?$)"
function Open-BoardPort([string]$name) {
    $p = [System.IO.Ports.SerialPort]::new($name, 115200, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $p.DtrEnable = $false
    $p.RtsEnable = $false
    $p.Handshake = [System.IO.Ports.Handshake]::None
    $p.ReadTimeout = 100
    $p.WriteTimeout = 1000
    $p.Open()
    Start-Sleep -Milliseconds 200
    return $p
}
function Read-Packet($port, [string]$magic, [string]$file) {
    $data = [System.Collections.Generic.List[byte]]::new()
    $watch = [Diagnostics.Stopwatch]::StartNew()
    $port.Write("D")
    $start = -1
    $expected = 0
    $retried = $false
    while ($watch.Elapsed.TotalSeconds -lt 8) {
        $available = $port.BytesToRead
        if (!$retried -and $data.Count -eq 0 -and $available -eq 0 -and $watch.Elapsed.TotalSeconds -ge 2) {
            $port.Write("D")
            $retried = $true
        }
        if ($available -gt 0) {
            $buffer = [byte[]]::new($available)
            $n = $port.Read($buffer, 0, $available)
            for ($i=0; $i -lt $n; $i++) { $data.Add($buffer[$i]) }
            $raw = $data.ToArray()
            if ($start -lt 0) {
                $start = [Text.Encoding]::ASCII.GetString($raw).IndexOf($magic, [StringComparison]::Ordinal)
            }
            if ($start -ge 0 -and $data.Count -ge $start+13) {
                $size = ([int]$raw[$start+9] -shl 24) -bor ([int]$raw[$start+10] -shl 16) -bor ([int]$raw[$start+11] -shl 8) -bor $raw[$start+12]
                if ($size -lt 1 -or $size -gt 8192) { throw "Invalid packet length from $($port.PortName)" }
                $expected = 13+$size+2
                if ($data.Count -ge $start+$expected) {
                    $packet = [byte[]]::new($expected)
                    [Array]::Copy($raw, $start, $packet, 0, $expected)
                    [IO.File]::WriteAllBytes($file, $packet)
                    return
                }
            }
        }
        Start-Sleep -Milliseconds 10
    }
    [IO.File]::WriteAllBytes($file+".partial", $data.ToArray())
    throw "No complete dump from $($port.PortName). Partial bytes preserved."
}
function Read-Timing($port, [string]$command, [string]$prefix, [string]$file) {
    $port.Write($command)
    $timer = [Diagnostics.Stopwatch]::StartNew()
    $data = ""
    $end = "(?m)^$prefix ROUND [^\r\n]*\r?\n"
    while ($timer.Elapsed.TotalSeconds -lt 2 -and $data -notmatch $end) {
        $data += $port.ReadExisting()
        Start-Sleep -Milliseconds 10
    }
    [IO.File]::WriteAllText($file, $data)
    if ($data -notmatch $end) { Write-Warning "Timing export incomplete from $($port.PortName). Check that the timing firmware is installed." }
    return $data
}
function Test-PreRoundFailure([string]$gateway, [string]$motor) {
    $gStart = [regex]::Match($gateway, '(?m)^GT START frozen=1 flags=\d+ session_hi=(\d+) session_lo=(\d+) seq=(\d+) ')
    $mStart = [regex]::Match($motor, '(?m)^MT START session_hi=(\d+) session_lo=(\d+) [^\r\n]*\bseen=1 start_seq=(\d+) ')
    return ($gStart.Success -and $mStart.Success -and
        $gStart.Groups[1].Value -eq $mStart.Groups[1].Value -and
        $gStart.Groups[2].Value -eq $mStart.Groups[2].Value -and
        $gStart.Groups[3].Value -eq $mStart.Groups[3].Value -and
        $gateway -match '(?m)^GT ROUND row=0 ' -and
        $motor -match '(?m)^MT ROUND row=0 [^\r\n]*\bfault=[1-9]\d* ')
}
try {
    $ports.G = Open-BoardPort $GPort
    $ports.M = Open-BoardPort $MPort
    $ports.P1 = Open-BoardPort $P1Port
    $ports.P2 = Open-BoardPort $P2Port
    Write-Host "Ports opened. ExportOnly=$ExportOnly. Files go to $runDir"
    $ports.G.Write("m")
    $readyNotices = 0
    $watch = [Diagnostics.Stopwatch]::StartNew()
    $text = ""
    $buttonStart = $false
    $runStarted = $false
    while (!$ExportOnly -and (($buttonStart -and !$runStarted) -or $watch.Elapsed.TotalSeconds -lt $WaitSeconds)) {
        $s = $ports.G.ReadExisting()
        if ($s) { $text += $s; Write-Host -NoNewline $s }
        if (!$buttonStart -and $text -match 'FOUR BOARDS READY; PRESS M KEY|IP570 DRIVE|MOTOR[^\r\n]*start=MKEY') {
            $buttonStart = $true
            Write-Host '请扶起摆杆后按 M 的 PA5 按键启动；运行中再次按下停止。'
        }
        if (!$runStarted -and $text -match 'REPLAY STARTED') {
            $runStarted = $true
            $watch.Restart()
        }
        $readyCount = ([regex]::Matches($text, 'FOUR BOARDS READY; SEND S|MOTOR[^\r\n]*ready=1')).Count
        if (!$buttonStart -and $readyCount -gt $readyNotices) {
            $readyNotices = $readyCount
            $answer = Read-Host "四板已准备好。输入 S 开始本轮，其他输入继续等待"
            if ($answer -ceq "S") { $ports.G.Write("S"); $watch.Restart() }
        }
        if ($text -match "(?m)^F \d+ |RUN COMPLETE: (PASS|FAIL)|G (PASS|FAIL) " -or
            ($buttonStart -and $text -match '(?ms)^G REPLAY STARTED[^\n]*\n.*?^G STARTUP RETRY')) { break }
        Start-Sleep -Milliseconds 50
    }
    [IO.File]::WriteAllText((Join-Path $runDir "g-console.txt"), $text)
    $ports.G.Write("m")
    Start-Sleep -Milliseconds 200
    [IO.File]::AppendAllText((Join-Path $runDir "g-console.txt"), $ports.G.ReadExisting())
    $preRoundFailure = $false
    if ($LongRun) {
        $gTiming = Read-Timing $ports.G 't' 'GT' (Join-Path $runDir "g-timing.txt")
        $mTiming = Read-Timing $ports.M 'T' 'MT' (Join-Path $runDir "m-timing.txt")
        $preRoundFailure = Test-PreRoundFailure $gTiming $mTiming
    }
    $missing = @()
    if ($preRoundFailure) {
        Write-Host "Matched G/M timing shows a fault before the first round. Saving startup diagnostics and the M dump."
    } else {
        foreach ($item in @(
            @{Port=$ports.G; Magic="GDUMP001"; File="g.packet"},
            @{Port=$ports.P1; Magic="P2DUMP01"; File="p1.packet"},
            @{Port=$ports.P2; Magic="P2DUMP01"; File="p2.packet"}
        )) {
            try { Read-Packet $item.Port $item.Magic (Join-Path $runDir $item.File) }
            catch { $missing += $item.Port.PortName; Write-Warning $_.Exception.Message }
        }
    }
    $ports.M.Write("D")
    $watch.Restart()
    $mtext = ""
    $mRetried = $false
    while ($watch.Elapsed.TotalSeconds -lt 8 -and $mtext -notmatch $mDumpPattern) {
        $mtext += $ports.M.ReadExisting()
        if (!$mRetried -and $mtext.Trim([char]0).Length -eq 0 -and $watch.Elapsed.TotalSeconds -ge 2) {
            $ports.M.Write("D")
            $mRetried = $true
        }
        Start-Sleep -Milliseconds 10
    }
    [IO.File]::WriteAllText((Join-Path $runDir "m-serial.txt"), $mtext)
    $mMatch = [regex]::Match($mtext, $mDumpPattern)
    if ($mMatch.Success) {
        [IO.File]::WriteAllText((Join-Path $runDir "m.txt"), $mMatch.Value + "`n")
    } else {
        [IO.File]::WriteAllText((Join-Path $runDir "m.txt"), $mtext)
        $missing += $ports.M.PortName
    }
    if ($LongRun -and $mMatch.Success) {
        $ports.M.Write("A")
        $watch.Restart()
        $adcText = ""
        while ($watch.Elapsed.TotalSeconds -lt 2 -and $adcText -notmatch '(?m)^ADC END\r?$') {
            $adcText += $ports.M.ReadExisting()
            Start-Sleep -Milliseconds 10
        }
        if ($adcText -match '(?m)^ADC15,') {
            [IO.File]::WriteAllText((Join-Path $runDir "m-adc.csv"), $adcText)
            if ($adcText -notmatch '(?m)^ADC END\r?$') { Write-Warning "M ADC export incomplete" }
        } else {
            Write-Warning "No ADC15 export from M. Check that M is running the ADC15 firmware."
        }
    }
    if ($missing.Count -gt 0) { throw "Incomplete export: $($missing -join ', '). Available data preserved in $runDir" }
    Write-Host "Captured $runDir"
} finally {
    foreach ($p in $ports.Values) { if ($p.IsOpen) { $p.Close() }; $p.Dispose() }
}
