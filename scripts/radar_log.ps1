# Record radar_zone output and print a summary.
#
# Dataset mode (Part 2 data collection):
#   powershell -ExecutionPolicy Bypass -File scripts\radar_log.ps1 -Class squat -Dist 1.2 -Subject A
#   -> test-data/dataset/squat_1.2m_A_t1_<time>.txt  (take number counts up automatically)
#   -> one row appended to test-data/dataset/manifest.csv
#
# Free mode (quick tests, same as before):
#   powershell -ExecutionPolicy Bypass -File scripts\radar_log.ps1 -Label empty -Seconds 30
#   -> test-data/<Label>_<time>.txt
#
# Each data line is prefixed with PC time in ms since recording started.
# Dataset files start with one "# key=value,..." metadata line.
# Keep this file ASCII-only: Windows PowerShell 5.1 reads BOM-less UTF-8 as the ANSI code page.
param(
    [string]$Port = 'COM9',
    [ValidateSet('empty', 'stand', 'squat', 'lie', 'fall', 'other')]
    [string]$Class,
    [double]$Dist = 1.2,          # person distance from radar, m
    [string]$Subject = 'A',       # who is in front of the radar (A/B/C...)
    [string]$Note = '',           # free text, e.g. "side lying"
    [string]$Label,               # free mode only
    [int]$Seconds = 60,
    [int]$Countdown = 10,         # seconds to walk over and get into position
    [int]$FallAt = 15             # class 'fall' only: second at which the screen says FALL NOW
)
# class 'fall': stand until FallAt (green STAND), then fall and stay down (red FALL NOW).
# A marker line "<ms>,M,cue_fall" is written at the cue. In any class, pressing SPACE while
# recording writes "<ms>,M,key" (a helper can mark the real moment of impact).
if ($Class -eq 'fall' -and -not $PSBoundParameters.ContainsKey('Seconds')) { $Seconds = 40 }
if ($Class -eq 'fall' -and $FallAt -ge $Seconds) { throw '-FallAt must be less than -Seconds.' }
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot

if ($Class) {
    $dir = Join-Path $root 'test-data\dataset'
    New-Item -ItemType Directory -Force $dir | Out-Null
    $stem = '{0}_{1}m_{2}' -f $Class, $Dist.ToString('0.0###', [Globalization.CultureInfo]::InvariantCulture), $Subject
    $take = @(Get-ChildItem $dir -Filter "${stem}_t*.txt" -ErrorAction SilentlyContinue).Count + 1
    $name = '{0}_t{1}' -f $stem, $take
} elseif ($Label) {
    $dir = Join-Path $root 'test-data'
    New-Item -ItemType Directory -Force $dir | Out-Null
    $name = $Label
} else {
    throw 'Give -Class (dataset mode) or -Label (free mode).'
}
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$file = Join-Path $dir ('{0}_{1}.txt' -f $name, $stamp)

# Whole-window colour cue, readable from across the room (no speaker needed):
#   yellow = get into position, green = recording (hold the pose), normal = done
$ui = $Host.UI.RawUI
$origBg = $ui.BackgroundColor
$origFg = $ui.ForegroundColor
function Show-Screen([string]$bg, [string]$big, [string]$small) {
    $ui.BackgroundColor = $bg
    $ui.ForegroundColor = 'Black'
    Clear-Host
    Write-Host "`n`n"
    Write-Host ("        " + $big)
    Write-Host "`n"
    Write-Host ("        " + $small)
}

$sp = New-Object System.IO.Ports.SerialPort $Port, 115200
$sp.ReadTimeout = 200
$sp.ReadBufferSize = 65536    # room for a few seconds of point data while the screen redraws
$sp.Open()
try {
    for ($i = $Countdown; $i -gt 0; $i--) {
        Show-Screen 'Yellow' ("GET READY   {0}" -f $i) ("next: {0}" -f $name)
        Start-Sleep -Milliseconds 1000
    }
    $null = $sp.ReadExisting()    # drop anything printed during the countdown
    try { while ([Console]::KeyAvailable) { $null = [Console]::ReadKey($true) } } catch { }

    $lines = New-Object System.Collections.Generic.List[string]
    $sw = [Diagnostics.Stopwatch]::StartNew()
    $buf = ''
    $shown = -1
    $frames = 0
    $cued = $false
    $marks = 0
    while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
        if ($Class -eq 'fall' -and -not $cued -and $sw.Elapsed.TotalSeconds -ge $FallAt) {
            $lines.Add(('{0},M,cue_fall' -f $sw.ElapsedMilliseconds))
            $cued = $true
            $shown = -1    # redraw now
        }
        try {
            while ([Console]::KeyAvailable) {
                if ([Console]::ReadKey($true).Key -eq 'Spacebar') {
                    $lines.Add(('{0},M,key' -f $sw.ElapsedMilliseconds))
                    $marks++
                    $shown = -1
                }
            }
        } catch { }    # no console attached (e.g. run from another tool): markers by key are skipped
        $buf += $sp.ReadExisting()
        $parts = $buf -split "[`r`n]+"    # AMB82 printf line endings are not always CR LF
        $buf = $parts[-1]
        foreach ($l in $parts[0..($parts.Length - 2)]) {
            if ($l) {
                $lines.Add(('{0},{1}' -f $sw.ElapsedMilliseconds, $l))
                if ($l.StartsWith('P,')) { $frames++ }
            }
        }
        $left = [int][Math]::Ceiling($Seconds - $sw.Elapsed.TotalSeconds)
        if ($left -ne $shown) {
            $info = '{0}   frames: {1}   key marks: {2}' -f $name, $frames, $marks
            if ($Class -eq 'fall' -and -not $cued) {
                $toFall = [int][Math]::Ceiling($FallAt - $sw.Elapsed.TotalSeconds)
                Show-Screen 'Green' ("STAND   fall in {0} s" -f $toFall) $info
            } elseif ($Class -eq 'fall') {
                Show-Screen 'Red' ("FALL NOW - stay down   {0} s left" -f $left) $info
            } else {
                Show-Screen 'Green' ("RECORDING   {0} s left" -f $left) $info
            }
            $shown = $left
        }
        Start-Sleep -Milliseconds 30
    }
} finally {
    $sp.Close()
    $ui.BackgroundColor = $origBg
    $ui.ForegroundColor = $origFg
    Clear-Host
}
Write-Host 'DONE'

if ($Class) {
    $fallCue = if ($Class -eq 'fall') { $FallAt } else { '' }
    $meta = '# class={0},dist={1},subject={2},take={3},seconds={4},start={5},fall_at={6},note={7}' -f `
        $Class, $Dist, $Subject, $take, $Seconds, $stamp, $fallCue, ($Note -replace ',', ';')
    $lines.Insert(0, $meta)
}
$lines | Set-Content -Path $file -Encoding utf8

$p = $lines | Where-Object { $_ -match '^\d+,P,' } | ForEach-Object {
    $f = $_.Split(',')
    [pscustomobject]@{ total = [int]$f[4]; zone = [int]$f[5]; moving = [int]$f[6]; nearest = [int]$f[7] }
}
$n = @($p).Count
if ($n -eq 0) {
    Write-Host "No P lines received (radar not running? press NRST, then RESET the AMB82). Saved $file"
    exit 1
}
$avgTotal = ($p | Measure-Object total -Average).Average
$avgZone = ($p | Measure-Object zone -Average).Average
$withZone = @($p | Where-Object { $_.zone -gt 0 }).Count
$withMoving = @($p | Where-Object { $_.moving -gt 0 }).Count
$near = @($p | Where-Object { $_.nearest -ge 0 } | ForEach-Object { $_.nearest } | Sort-Object)
$median = if ($near.Count) { $near[[int]($near.Count / 2)] } else { -1 }
$expected = $Seconds * 10    # 100 ms frames
'{0}: frames={1}/{2}  avg total={3:N1}  avg zone={4:N1}  frames with zone point={5:P0}  frames with moving zone point={6:P0}  median nearest={7} cm' -f `
    $name, $n, $expected, $avgTotal, $avgZone, ($withZone / $n), ($withMoving / $n), $median
if ($n -lt $expected * 0.9) { Write-Host 'WARNING: fewer frames than expected, check wiring.' }

if ($Class) {
    $manifest = Join-Path $dir 'manifest.csv'
    if (-not (Test-Path $manifest)) {
        'file,class,dist_m,subject,take,seconds,frames,avg_points,moving_frame_ratio,note' | Set-Content $manifest -Encoding utf8
    }
    '{0},{1},{2},{3},{4},{5},{6},{7:F1},{8:F2},{9}' -f (Split-Path $file -Leaf), $Class, $Dist, $Subject, $take, $Seconds, $n, `
        $avgTotal, ($withMoving / $n), ($Note -replace ',', ';') | Add-Content $manifest -Encoding utf8
}
Write-Host "Saved $file"
